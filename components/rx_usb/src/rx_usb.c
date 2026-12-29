#include "rx_usb.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "class/cdc/cdc_device.h"
#include "class/hid/hid_device.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_private/usb_phy.h"
#include "esp_system.h"
#include "esp32s3/rom/usb/chip_usb_dw_wrapper.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rx_hid.h"
#include "rx_uac1_internal.h"
#include "rx_usb_descriptors.h"
#include "sdkconfig.h"
#include "soc/rtc_cntl_reg.h"
#include "tusb.h"

#define RX_CDC_TX_RING_SIZE 4096u
#define RX_CDC_COMMAND_SIZE 48u

static const char *TAG = "rx_usb";
static rx_session_t *s_session;
static rx_hid_t s_hid;
static usb_phy_handle_t s_phy;
static volatile bool s_mounted;
static volatile bool s_safety_pending;
static volatile bool s_download_pending;
static TickType_t s_download_when;
static char s_serial[13];
static char s_cdc_command[RX_CDC_COMMAND_SIZE];
static uint8_t s_cdc_command_length;
static bool s_cdc_command_overflow;
static rx_usb_pair_hooks_t s_pair_hooks;

void rx_usb_set_pair_hooks(const rx_usb_pair_hooks_t *hooks)
{
    if (hooks != NULL) {
        s_pair_hooks = *hooks;
    } else {
        memset(&s_pair_hooks, 0, sizeof(s_pair_hooks));
    }
}

/* CDC 命令响应始终保留；仅 ESP_LOGx 的写入受 APP_DEBUG_ENABLE 控制。 */
static char s_cdc_tx_ring[RX_CDC_TX_RING_SIZE];
static uint16_t s_cdc_tx_read;
static uint16_t s_cdc_tx_write;
static uint16_t s_cdc_tx_count;
static uint32_t s_cdc_tx_dropped;
static portMUX_TYPE s_cdc_tx_mux = portMUX_INITIALIZER_UNLOCKED;

static bool time_reached(TickType_t now, TickType_t target);
static void enter_rom_download(void);

static bool cdc_queue_data(const char *data, size_t length)
{
    bool queued = true;
    portENTER_CRITICAL(&s_cdc_tx_mux);
    if (RX_CDC_TX_RING_SIZE - s_cdc_tx_count < length) {
        s_cdc_tx_dropped += (uint32_t)length;
        queued = false;
    } else {
        for (size_t i = 0; i < length; i++) {
            s_cdc_tx_ring[s_cdc_tx_write] = data[i];
            s_cdc_tx_write = (uint16_t)((s_cdc_tx_write + 1) % RX_CDC_TX_RING_SIZE);
            s_cdc_tx_count++;
        }
    }
    portEXIT_CRITICAL(&s_cdc_tx_mux);
    return queued;
}

static bool cdc_queue_response(const char *format, ...)
{
    char response[192];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(response, sizeof(response), format, args);
    va_end(args);
    if (length < 0) {
        return false;
    }
    if (length >= (int)sizeof(response)) {
        length = sizeof(response) - 1;
    }
    return cdc_queue_data(response, (size_t)length);
}

#if CONFIG_APP_DEBUG_ENABLE
static int cdc_log_vprintf(const char *format, va_list args)
{
    char message[256];
    int length = vsnprintf(message, sizeof(message), format, args);
    if (length < 0) {
        return 0;
    }
    if (length >= (int)sizeof(message)) {
        length = sizeof(message) - 1;
    }
    cdc_queue_data(message, (size_t)length);
    return length;
}
#endif

static bool cdc_tx_empty(void)
{
    portENTER_CRITICAL(&s_cdc_tx_mux);
    bool empty = s_cdc_tx_count == 0;
    portEXIT_CRITICAL(&s_cdc_tx_mux);
    return empty;
}

static void cdc_tx_task(void *arg)
{
    (void)arg;
#if CONFIG_APP_DEBUG_ENABLE
    bool was_connected = false;
    uint32_t reported_dropped = 0;
#endif
    char chunk[96];

    while (true) {
        bool connected = s_mounted;
#if CONFIG_APP_DEBUG_ENABLE
        if (connected && !was_connected) {
            static const char banner[] = "\r\nESP32 Agent CDC debug connected\r\n";
            tud_cdc_write(banner, sizeof(banner) - 1);
            tud_cdc_write_flush();
        }
        was_connected = connected;
#endif

        if (connected) {
            while (true) {
                portENTER_CRITICAL(&s_cdc_tx_mux);
                uint16_t count = s_cdc_tx_count;
                uint16_t read_pos = s_cdc_tx_read;
                uint16_t contiguous = (uint16_t)(RX_CDC_TX_RING_SIZE - read_pos);
                portEXIT_CRITICAL(&s_cdc_tx_mux);
                if (count == 0) {
                    break;
                }

                uint32_t available = tud_cdc_write_available();
                if (available == 0) {
                    break;
                }
                size_t length = count;
                if (length > contiguous) {
                    length = contiguous;
                }
                if (length > sizeof(chunk)) {
                    length = sizeof(chunk);
                }
                if (length > available) {
                    length = available;
                }

                portENTER_CRITICAL(&s_cdc_tx_mux);
                for (size_t i = 0; i < length; i++) {
                    chunk[i] = s_cdc_tx_ring[(read_pos + i) % RX_CDC_TX_RING_SIZE];
                }
                portEXIT_CRITICAL(&s_cdc_tx_mux);

                uint32_t written = tud_cdc_write(chunk, length);
                portENTER_CRITICAL(&s_cdc_tx_mux);
                s_cdc_tx_read = (uint16_t)((s_cdc_tx_read + written) % RX_CDC_TX_RING_SIZE);
                s_cdc_tx_count = (uint16_t)(s_cdc_tx_count - written);
                portEXIT_CRITICAL(&s_cdc_tx_mux);
                tud_cdc_write_flush();
                if (written < length) {
                    break;
                }
            }

#if CONFIG_APP_DEBUG_ENABLE
            if (s_cdc_tx_dropped != reported_dropped) {
                reported_dropped = s_cdc_tx_dropped;
                int length = snprintf(chunk, sizeof(chunk), "RX log_drop=%lu\r\n",
                                      (unsigned long)reported_dropped);
                if (length > 0) {
                    tud_cdc_write(chunk, (uint32_t)length);
                    tud_cdc_write_flush();
                }
            }
#endif
        }

        TickType_t now = xTaskGetTickCount();
        if (s_download_pending && time_reached(now, s_download_when) &&
            (cdc_tx_empty() || time_reached(now, s_download_when + pdMS_TO_TICKS(1000)))) {
            tud_cdc_write_flush();
            vTaskDelay(pdMS_TO_TICKS(20));
            enter_rom_download();
        }
        /* CONFIG_FREERTOS_HZ=100 makes pdMS_TO_TICKS(5) zero.  A zero delay
         * does not block this priority-3 CPU0 task, so app_main can remain
         * starved before it installs the pairing hooks.  Always block for a
         * real tick so the protocol task and CPU0 idle task can run. */
        vTaskDelay(1);
    }
}

static void usb_device_task(void *arg)
{
    (void)arg;
    while (true) {
        tud_task();
    }
}

static bool time_reached(TickType_t now, TickType_t target)
{
    return (int32_t)(now - target) >= 0;
}

static void process_cdc_command(void)
{
    s_cdc_command[s_cdc_command_length] = '\0';
    if (s_cdc_command_length == 0) {
        return;
    }

    if (strcmp(s_cdc_command, "PING") == 0) {
        cdc_queue_response("OK PONG\r\n");
    } else if (strcmp(s_cdc_command, "PAIR") == 0) {
        /* 协议 V1.8 §6.9.3.1：SAFE_RECOVERY 的唯一退出路径是上位机经现有
         * CDC `PAIR` 命令发起显式重新配对授权（60 s 窗口）。不新增命令。 */
        if (s_pair_hooks.open_pairing_window != NULL &&
            s_pair_hooks.open_pairing_window(s_pair_hooks.user, 60000u)) {
            cdc_queue_response("OK PAIR window=60000\r\n");
        } else {
            cdc_queue_response("ERR UNSUPPORTED\r\n");
        }
    } else if (strcmp(s_cdc_command, "DOWNLOAD") == 0) {
        cdc_queue_response("OK DOWNLOAD\r\n");
        s_download_when = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
        s_download_pending = true;
#if CONFIG_APP_POC_DIAG
    } else if (strncmp(s_cdc_command, "POC ", 4) == 0 &&
               s_pair_hooks.poc_command != NULL) {
        char reply[160];
        reply[0] = '\0';
        s_pair_hooks.poc_command(s_pair_hooks.user, s_cdc_command + 4, reply,
                                 sizeof(reply));
        cdc_queue_response("%s", reply[0] != '\0' ? reply : "ERR POC\r\n");
#endif
    } else if (strcmp(s_cdc_command, "STATS") == 0) {
        /* CDC 维护接口在 Debug/Release 均保留相同字段；SAFE_RECOVERY 状态
         * 按协议 V1.8 §6.9.3.1 CRC-R3 经现有 STATS 返回，不新增 CDC 命令。 */
        bool safe_recovery = false;
        bool journal_needed = false;
        if (s_pair_hooks.get_recovery_state != NULL) {
            s_pair_hooks.get_recovery_state(s_pair_hooks.user, &safe_recovery,
                                            &journal_needed);
        }
        uint8_t debug[16];
        uint32_t underruns;
        uint32_t overflows;
        rx_uac1_get_debug(debug);
        rx_uac1_audio_get_stats(&underruns, &overflows);
        extern uint32_t dwc2_get_wait_timeouts(void);
        extern uint32_t dwc2_get_iisoixfr(void);
        extern uint32_t dwc2_get_iso_giveup(void);
        cdc_queue_response(
            "OK STATS alt=%u ep=0x%02X queue=%u last_req=0x%02X setup=%lu alt1=%lu xfer=%lu underrun=%lu overflow=%lu dwc2_to=%lu rearm=%lu iiso=%lu giveup=%lu xfer_fail=%lu\r\n",
            debug[0], debug[1], debug[2], debug[3],
            (unsigned long)(debug[4] | ((uint32_t)debug[5] << 8) |
                            ((uint32_t)debug[6] << 16) | ((uint32_t)debug[7] << 24)),
            (unsigned long)(debug[8] | ((uint32_t)debug[9] << 8) |
                            ((uint32_t)debug[10] << 16) | ((uint32_t)debug[11] << 24)),
            (unsigned long)(debug[12] | ((uint32_t)debug[13] << 8) |
                            ((uint32_t)debug[14] << 16) | ((uint32_t)debug[15] << 24)),
            (unsigned long)underruns, (unsigned long)overflows,
            (unsigned long)dwc2_get_wait_timeouts(),
            (unsigned long)rx_uac1_get_rearm_count(),
            (unsigned long)dwc2_get_iisoixfr(),
            (unsigned long)dwc2_get_iso_giveup(),
            (unsigned long)rx_uac1_get_xfer_fail_count());
        cdc_queue_response("JOURNAL_RECOVERY_NEEDED=%u\r\nSAFE_RECOVERY=%u\r\n",
                           journal_needed ? 1u : 0u, safe_recovery ? 1u : 0u);
    } else {
        cdc_queue_response("ERR UNKNOWN\r\n");
    }
}

static void process_cdc_input(void)
{
    uint8_t input[64];
    if (!s_mounted || !tud_cdc_available()) {
        return;
    }
    uint32_t count = tud_cdc_read(input, sizeof(input));
    for (uint32_t i = 0; i < count; i++) {
        char ch = (char)input[i];
        if (ch == '\r' || ch == '\n') {
            if (s_cdc_command_length > 0 || s_cdc_command_overflow) {
                if (s_cdc_command_overflow) {
                    cdc_queue_response("ERR LINE_TOO_LONG\r\n");
                } else {
                    process_cdc_command();
                }
                s_cdc_command_length = 0;
                s_cdc_command_overflow = false;
            }
        } else if (s_cdc_command_length < RX_CDC_COMMAND_SIZE - 1) {
            s_cdc_command[s_cdc_command_length++] = ch;
        } else {
            s_cdc_command_overflow = true;
        }
    }
}

static void enter_rom_download(void)
{
    s_download_pending = false;

    /* 调用前 CDC 环形缓冲已排空并 flush 过，这里再留一点时间让主机收完 ACK。
       之后只做两件事：置 RTC 域的强制下载标志 + 软复位，ROM 会像冷上电一样
       重新初始化 DWC2 并以 303A:0009 枚举下载口。
       不要在复位前碰 USB 硬件：主动 tud_disconnect()、DWC2 核软复位、USB_WRAP
       模块复位、把 PHY 交还 USB-Serial/JTAG 都实测过，只会让复位后两个口都
       枚举不出来（设备直接从总线上消失）。
       也不能走 ROM 的 usb persist 路径（usb_dc_prepare_persist + USBDC_PERSIST_ENA），
       那要求主机已用与 ROM 相同的 cdcacm 描述符枚举过设备、复位后 ROM 不重新
       初始化 USB；本设备是 UAC1+HID+CDC 复合设备，描述符与 ROM 的 0009 不同。
       退出 ROM 下载模式的责任在主机侧：必须用 write-mem 清掉强制下载标志后
       做看门狗复位，不能用 esptool 默认的 hard_reset（见维护脚本注释）。 */
    vTaskDelay(pdMS_TO_TICKS(250));
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
}

esp_err_t rx_usb_init(rx_session_t *session)
{
    ESP_RETURN_ON_FALSE(session != NULL, ESP_ERR_INVALID_ARG, TAG, "session is NULL");
    ESP_RETURN_ON_FALSE(s_session == NULL, ESP_ERR_INVALID_STATE, TAG,
                        "USB already initialized");
    s_session = session;
    rx_hid_init(&s_hid);

    /* DOWNLOAD 命令写入的强制下载标志位于 RTC 域，软复位/看门狗复位后依然保留。
       APP 启动时清除，避免设备在异常复位后永久停在 ROM 下载模式。 */
    REG_CLR_BIT(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    chip_usb_set_persist_flags(0);

    uint8_t mac[6];
    ESP_RETURN_ON_ERROR(esp_efuse_mac_get_default(mac), TAG, "read MAC failed");
    snprintf(s_serial, sizeof(s_serial), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    usb_phy_config_t phy_config = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_INT,
        .otg_mode = USB_OTG_MODE_DEVICE,
    };
    ESP_RETURN_ON_ERROR(usb_new_phy(&phy_config, &s_phy), TAG, "USB PHY init failed");
    /* 官方 espressif/usb_device_uac 以 skip_tinyusb_init=true 接入工程已有的
     * USB PHY 与 TinyUSB 任务，仅注册麦克风 input_cb 与音频类驱动回调。 */
    ESP_RETURN_ON_ERROR(rx_uac1_adapter_init(), TAG, "UAC adapter init failed");
    ESP_RETURN_ON_FALSE(tusb_init(), ESP_FAIL, TAG, "TinyUSB init failed");
    /* tud_task() 是持续轮询循环。主任务固定在 CPU0；若 USB 任务不限核，
     * 它可能长期占用 CPU0 并饿死优先级较低的配对/链路主循环，而 CDC 仍看似存活。
     * USB 轮询固定在 CPU1，CDC TX 固定在 CPU0（自身每 5 ms 延时），保证主循环
     * 与 ESP-NOW/NVS 状态机始终有可调度的 CPU。 */
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(usb_device_task, "agent_usb", 6144,
                                                NULL, 5, NULL, 1) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "USB task create failed");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(cdc_tx_task, "agent_cdc_tx", 3072,
                                                NULL, 3, NULL, 0) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "CDC TX task create failed");
#if CONFIG_APP_DEBUG_ENABLE
    esp_log_set_vprintf(cdc_log_vprintf);
    ESP_LOGI(TAG, "UAC1/HID/CDC ready; build=%s %s", __DATE__, __TIME__);
#endif
    return ESP_OK;
}

bool rx_usb_is_mounted(void)
{
    return s_mounted;
}

bool rx_usb_is_audio_streaming(void)
{
    return rx_uac1_audio_is_streaming();
}

bool rx_usb_hid_ready(void)
{
    /* 这里表达的是「USB 已配置、HID 功能可用」的状态量，不是 TinyUSB 的
     * 瞬态发送忙标志。tud_hid_ready() 在键盘报告正在传输的 1 ms 内会返回
     * false（例如刚发完 PTT 左 Alt 按下报告时）；若把该瞬态当成 HID 未就绪，
     * 主循环会把 usb_ready=false 灌进 rx_session_set_ready()，立刻把正在
     * 进行的 PTT 会话 force_stop（ptt_active 清零）。结果 RX 既不再看门狗
     * 兜底，也把后续 ptt_stop 判成 STALE_STREAM，左 Alt 永远卡在按下状态。
     * tud_ready() 只在设备已配置时返回 true，不随端点忙闲抖动。 */
    return s_mounted && tud_ready();
}

void rx_usb_set_hid_policy(rx_hid_target_t target, rx_hid_platform_t platform)
{
    (void)rx_hid_set_policy(&s_hid, target, platform);
}

void rx_usb_process(void)
{
    if (s_safety_pending) {
        s_safety_pending = false;
        rx_usb_safety_stop(RX_SAFETY_USB_LOST);
    }
    if (!s_mounted || !tud_hid_ready()) {
        return;
    }

    rx_hid_report_t report;
    if (!rx_hid_peek_report(&s_hid, &report)) {
        return;
    }

    bool sent = false;
    if (report.type == RX_HID_REPORT_KEYBOARD) {
        uint8_t keys[6] = {report.keycode, 0, 0, 0, 0, 0};
        sent = tud_hid_keyboard_report(1, report.modifier,
                                       report.keycode ? keys : NULL);
    } else if (report.type == RX_HID_REPORT_MOUSE) {
        sent = tud_hid_mouse_report(2, report.buttons, report.x, report.y,
                                    report.wheel, 0);
    }
    if (sent) {
        rx_hid_commit_report(&s_hid);
    }
}

void rx_usb_on_session_event(const rx_session_event_t *event)
{
    if (event->type == RX_SESSION_EVENT_PTT_START) {
        rx_uac1_audio_set_active(true);
    } else if (event->type == RX_SESSION_EVENT_PTT_STOP ||
               event->type == RX_SESSION_EVENT_FORCE_STOP) {
        rx_uac1_audio_set_active(false);
    }
    rx_hid_handle_session(&s_hid, event);
}

void rx_usb_safety_stop(rx_session_safety_reason_t reason)
{
    rx_session_event_t event = {.type = RX_SESSION_EVENT_FORCE_STOP};
    if (s_session != NULL) {
        rx_session_force_stop(s_session, reason);
    }
    rx_usb_on_session_event(&event);
}

size_t rx_usb_audio_write_48k(const int16_t *samples, size_t sample_count)
{
    return rx_uac1_audio_write(samples, sample_count);
}

uint32_t rx_usb_get_iso_xfer_count(void)
{
    return rx_uac1_get_xfer_count();
}

void rx_usb_soft_reconnect(void)
{
    (void)tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(250));
    (void)tud_connect();
}

rx_usb_stats_t rx_usb_get_stats(void)
{
    rx_usb_stats_t stats;
    rx_uac1_audio_get_stats(&stats.audio_underrun_samples,
                            &stats.audio_overflow_samples);
    stats.hid_dropped_reports = s_hid.dropped_reports;
    return stats;
}

uint8_t const *tud_descriptor_device_cb(void)
{
    return rx_usb_device_descriptor;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return rx_usb_configuration_descriptor;
}

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return rx_usb_hid_report_descriptor;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t report_type,
                               uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)reqlen;
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)bufsize;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    static uint16_t descriptor[32];
    static const char *const strings[] = {
        NULL,
        "ESP32 Agent",
        "ESP32 Agent Receiver",
        s_serial,
        "ESP32 Agent Mic",
        "ESP32 Agent Mic Stream",
        "ESP32 Agent Control",
        "ESP32 Agent Debug",
    };

    size_t count;
    if (index == 0) {
        descriptor[1] = 0x0409;
        count = 1;
    } else {
        if (index >= sizeof(strings) / sizeof(strings[0])) {
            return NULL;
        }
        const char *text = strings[index];
        count = strlen(text);
        if (count > 31) {
            count = 31;
        }
        for (size_t i = 0; i < count; i++) {
            descriptor[i + 1] = (uint8_t)text[i];
        }
    }
    descriptor[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * count + 2));
    return descriptor;
}

void tud_cdc_rx_cb(uint8_t instance)
{
    (void)instance;
    process_cdc_input();
}

void tud_mount_cb(void)
{
    s_mounted = true;
    ESP_LOGI(TAG, "USB mounted");
}

void tud_umount_cb(void)
{
    s_mounted = false;
    s_safety_pending = true;
    ESP_LOGW(TAG, "USB unmounted; safety stop pending");
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    s_mounted = false;
    s_safety_pending = true;
}

void tud_resume_cb(void)
{
    s_mounted = true;
}
