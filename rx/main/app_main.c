/*
 * RX 接收器主程序：USB 复合设备（UAC1 + HID + CDC）+ ESP-NOW 业务链路。
 *
 * 结构：app_main 负责 NVS / Wi-Fi(ESP-NOW) / Bond 加载与 glue 接线，
 * 协议与业务状态机全部在纯 C 组件里（rx_link / rx_pair / rx_session /
 * 	rx_audio / rx_usb），主循环只做 tick 驱动与事件搬运。
 *
 * 安全默认：上电即 force_stop(BOOT)，背光与 PA 均置低。
 */

#include "rx_session.h"
#include "rx_usb.h"
#include "rx_link.h"
#include "rx_pair.h"
#include "rx_audio.h"
#include "rx_hid.h"
#include "poc_diag.h"
/* §CRC-R 恢复算法与 TX 侧同源（协议禁止第二套 journal 恢复逻辑）。 */
#include "tx_bond.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stddef.h>
#include <string.h>

#define RX_BACKLIGHT_GPIO GPIO_NUM_5
#define RX_PA_CTRL_GPIO GPIO_NUM_9

/* 首版 C_pc = C_DISCOVERY = 1，RX 永不主动离开该信道（协议 §6.8 S0）。 */
#define RX_CHANNEL_PC 1u
#define RX_FIRMWARE_VERSION 0x00010000u
/* At CONFIG_FREERTOS_HZ=100 a 5 ms delay rounds to zero ticks.  Use one real
 * tick so lower-priority work and the CPU0 idle task cannot be starved. */
#define RX_MAIN_TASK_DELAY_TICKS 1

/* 大对象一律静态分配，避免 app_main 启动栈溢出。 */
static rx_session_t s_session;
static rx_link_t s_link;
static rx_pair_t s_pair;
static rx_audio_t s_audio;

static uint8_t s_self_mac[AGENT_PROTOCOL_MAC_SIZE];

/* ---------------- NVS：Bond 持久化 ----------------
 * 此前 rx_pair_load_bond() 被以 (NULL, NULL) 调用，RX 每次重启都丢失 Bond，
 * 协议 V1.8 的 PVL / resp_* / §CRC-R 恢复全都无从谈起。这里补上真实读写。
 * 键：active / pending 两条 Bond 记录 + journal 恢复标志。 */
#define RX_NVS_NAMESPACE "rx_bond"
#define RX_NVS_KEY_ACTIVE "active"
#define RX_NVS_KEY_PENDING "pending"
#define RX_NVS_KEY_FLAGS "flags"
#define RX_NVS_KEY_JOURNAL "jrnl"

static nvs_handle_t s_nvs = 0;
/* 记录级 CRC 失败计数（§6.9.1.6 P0 / §CRC-R1），仅用于 CDC STATS 报告。
 * 真正的判定与恢复动作全部在 rx_pair_recover() 里，glue 只统计。 */
static uint32_t s_record_crc_fail;
/* 实板调度诊断：STATS 可读主循环进度，区分“USB 活着”与“协议主循环活着”。 */
static volatile uint32_t s_main_loop_count;
static volatile uint32_t s_main_last_ms;
static volatile uint8_t s_main_phase;

/* NVS 里的 Bond 记录带 CRC，读取时必须校验，不可信 ≠ 不存在。 */
static bool rx_nvs_read_bond(const char *key, rx_pair_bond_t *out)
{
    size_t size = sizeof(*out);
    if (s_nvs == 0 || key == NULL || out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    esp_err_t err = nvs_get_blob(s_nvs, key, out, &size);
    if (err != ESP_OK || size != sizeof(*out)) {
        return false;
    }
    /*
     * 协议 §6.9.3.1 CRC 分层处理表：「记录级不可信 ≠ 不存在」。
     * CRC 通过时才看 valid 位判空；CRC 失败的记录**字段值一律不可信，连 valid 位
     * 也不能信**，必须原样交给 rx_pair_recover() 走行 1/行 2 判定，
     * glue 不得在此丢弃、不得改写、不得复用槽位。
     */
    if (rx_pair_bond_crc_ok(out)) {
        return out->valid;
    }
    /* valid 位本身可能就是被损坏的那一位：强制置 true，否则
     * rx_pair_load_bond() 会把整条记录当空槽跳过，行 1/行 2 与 §CRC-R1
     * 的记录级前置门将永不可达。 */
    ESP_LOGW("rx_nvs", "bond record '%s' CRC mismatch, keep raw bytes for recovery",
             key);
    s_record_crc_fail++;
    out->valid = true;
    return true;
}

/* 落盘前必须重新封装记录级 CRC（§6.9.1.6 P0 的判定前提）。
 * rx_pair_bond_seal() 同时把 bond_verified 清零 —— 它是运行时标志，
 * 协议 §6.9.3 要求重启一律重置 false，持久化它只会制造 NVS/内存分叉。 */
static bool rx_nvs_write_bond(const char *key, const rx_pair_bond_t *record)
{
    rx_pair_bond_t sealed;
    if (s_nvs == 0 || key == NULL || record == NULL) {
        return false;
    }
    sealed = *record;
    rx_pair_bond_seal(&sealed);
    esp_err_t err = nvs_set_blob(s_nvs, key, &sealed, sizeof(sealed));
    if (err != ESP_OK) {
        ESP_LOGE("rx_nvs", "write %s failed: %s", key, esp_err_to_name(err));
        return false;
    }
    return true;
}

/* 擦除一个 Bond 槽位键（= 物理清除记录、回收槽位）。
 * 幂等：键本就不存在返回 ESP_OK —— §6.9.1.6 行 11 的续作会重复走到这里。 */
static esp_err_t rx_nvs_erase_key(const char *key)
{
    if (s_nvs == 0 || key == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = nvs_erase_key(s_nvs, key);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    return err;
}

static void rx_nvs_save_flags(void)
{
    if (s_nvs == 0) {
        return;
    }
    uint8_t flags = (uint8_t)((s_pair.safe_recovery ? 1u : 0u) |
                              (s_pair.journal_recovery_needed ? 2u : 0u) |
                              (s_pair.pending_persisted ? 4u : 0u));
    esp_err_t err = nvs_set_u8(s_nvs, RX_NVS_KEY_FLAGS, flags);
    if (err == ESP_OK) {
        err = nvs_commit(s_nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGE("rx_nvs", "flags save failed: %s", esp_err_to_name(err));
    }
}

static void rx_safe_gpio_init(void)
{
    gpio_config_t output_config = {
        .pin_bit_mask = (1ULL << RX_BACKLIGHT_GPIO) |
                        (1ULL << RX_PA_CTRL_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&output_config));
    ESP_ERROR_CHECK(gpio_set_level(RX_BACKLIGHT_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(RX_PA_CTRL_GPIO, 0));
}

/* ---------------- ESP-NOW 收发 ----------------
 * 协议 §6.9.1.8 动作 D 强制串行化：两个 esp_now 回调都只向队列投递事件，
 * 所有 rx_link 调用（含 bond_journal/NVS/peer 写入）统一在 app_main 单任务执行。
 */
#define RX_ESPNOW_PACKET_QUEUE_DEPTH 8u
#define RX_ESPNOW_SEND_QUEUE_DEPTH 8u
#define RX_ESPNOW_SEND_TRACK_DEPTH 8u

typedef struct {
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t data[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    uint16_t size;
    uint32_t ts_ms;
} rx_espnow_packet_event_t;

/* wifi_tx_info_t 不含应用层消息类型/sequence。发送前在主任务登记，回调仅按
 * des_addr 取同 MAC 最早的登记，再把完整关联信息复制到有界完成队列。 */
typedef struct {
    bool used;
    uint32_t token;
    uint8_t dst_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t message_type;
    uint32_t sequence;
} rx_espnow_send_track_t;

static portMUX_TYPE s_rx_event_mux = portMUX_INITIALIZER_UNLOCKED;
static rx_espnow_packet_event_t s_rx_packet_queue[RX_ESPNOW_PACKET_QUEUE_DEPTH];
static volatile uint8_t s_rx_packet_head;
static volatile uint8_t s_rx_packet_tail;
static volatile uint8_t s_rx_packet_count;
static volatile uint32_t s_rx_packet_drop_count;
static rx_link_send_done_event_t s_rx_send_done_queue[RX_ESPNOW_SEND_QUEUE_DEPTH];
static volatile uint8_t s_rx_send_done_head;
static volatile uint8_t s_rx_send_done_tail;
static volatile uint8_t s_rx_send_done_count;
static volatile uint32_t s_rx_send_done_drop_count;
static volatile uint32_t s_rx_send_done_unmatched_count;
static rx_espnow_send_track_t s_rx_send_tracks[RX_ESPNOW_SEND_TRACK_DEPTH];
static uint32_t s_rx_send_track_next_token;

/*
 * 接收回调。ESP-IDF v5.5 的 esp_now_recv_cb_t 第一个参数是
 * esp_now_recv_info_t*（含 src_addr 与 rx_ctrl），不是旧版的裸 MAC 指针。
 * 回调运行在 Wi-Fi 任务上下文：只拷贝包到环形队列，绝不调用 rx_link / NVS。
 */
static void rx_espnow_recv_cb(const esp_now_recv_info_t *info,
                              const uint8_t *data, int len)
{
    if (info == NULL || data == NULL || len <= 0 ||
        (size_t)len > AGENT_PROTOCOL_MAX_PACKET_SIZE) {
        return;
    }
    /* CRC-R3：SAFE_RECOVERY 期间不排队任何空口业务包。 */
    if (s_pair.safe_recovery) {
        return;
    }
    /* rx_ctrl 里带 rate/信道等信息；加密单播是否解密成功由 ESP-NOW 层保证，
     * 加密帧若 LMK 不匹配通常根本不上报（协议 §6.9.2 5c），
     * 这里按「收到即已解密」入队，非加密帧由 rx_link 按命令类型再判。 */
    portENTER_CRITICAL(&s_rx_event_mux);
    if (s_rx_packet_count < RX_ESPNOW_PACKET_QUEUE_DEPTH) {
        rx_espnow_packet_event_t *event =
            &s_rx_packet_queue[s_rx_packet_tail];
        memcpy(event->mac, info->src_addr, AGENT_PROTOCOL_MAC_SIZE);
        memcpy(event->data, data, (size_t)len);
        event->size = (uint16_t)len;
        event->ts_ms = esp_log_timestamp();
        poc_rx_on_recv_cb(info->src_addr, data, len, event->ts_ms);
        s_rx_packet_tail =
            (uint8_t)((s_rx_packet_tail + 1u) % RX_ESPNOW_PACKET_QUEUE_DEPTH);
        s_rx_packet_count++;
    } else {
        /* 队列满不在回调里调 rx_link（跨任务写 stats 会分叉），交给主循环记账。 */
        s_rx_packet_drop_count++;
    }
    portEXIT_CRITICAL(&s_rx_event_mux);
}

static uint32_t rx_send_track_register(const uint8_t dst_mac[6],
                                       const uint8_t *packet, size_t size)
{
    agent_packet_header_t header;
    agent_payload_view_t view;
    if (agent_protocol_decode(packet, size, &header, &view) != AGENT_PROTOCOL_OK) {
        return 0u;
    }

    uint32_t token = 0u;
    portENTER_CRITICAL(&s_rx_event_mux);
    for (size_t i = 0u; i < RX_ESPNOW_SEND_TRACK_DEPTH; ++i) {
        if (!s_rx_send_tracks[i].used) {
            s_rx_send_track_next_token++;
            if (s_rx_send_track_next_token == 0u) {
                s_rx_send_track_next_token = 1u;
            }
            token = s_rx_send_track_next_token;
            s_rx_send_tracks[i].used = true;
            s_rx_send_tracks[i].token = token;
            memcpy(s_rx_send_tracks[i].dst_mac, dst_mac, AGENT_PROTOCOL_MAC_SIZE);
            s_rx_send_tracks[i].message_type = header.message_type;
            s_rx_send_tracks[i].sequence = header.sequence;
            break;
        }
    }
    portEXIT_CRITICAL(&s_rx_event_mux);
    return token;
}

static void rx_send_track_revoke(uint32_t token)
{
    if (token == 0u) {
        return;
    }
    portENTER_CRITICAL(&s_rx_event_mux);
    for (size_t i = 0u; i < RX_ESPNOW_SEND_TRACK_DEPTH; ++i) {
        if (s_rx_send_tracks[i].used && s_rx_send_tracks[i].token == token) {
            s_rx_send_tracks[i].used = false;
            break;
        }
    }
    portEXIT_CRITICAL(&s_rx_event_mux);
}

static void rx_espnow_send_cb(const esp_now_send_info_t *info,
                              esp_now_send_status_t status)
{
    if (info == NULL || info->des_addr == NULL) {
        return;
    }
    /* 广播不登记单播 track；其完成事件不得污染 unmatched，也不得进入 R7/J0。 */
    static const uint8_t broadcast_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
    };
    if (memcmp(info->des_addr, broadcast_mac, AGENT_PROTOCOL_MAC_SIZE) == 0) {
        return;
    }

    rx_link_send_done_event_t event;
    memset(&event, 0, sizeof(event));
    memcpy(event.dst_mac, info->des_addr, AGENT_PROTOCOL_MAC_SIZE);
    event.success = (status == ESP_NOW_SEND_SUCCESS);
    event.ts_ms = esp_log_timestamp();

    portENTER_CRITICAL(&s_rx_event_mux);
    int found = -1;
    for (size_t i = 0u; i < RX_ESPNOW_SEND_TRACK_DEPTH; ++i) {
        if (s_rx_send_tracks[i].used &&
            memcmp(s_rx_send_tracks[i].dst_mac, info->des_addr,
                   AGENT_PROTOCOL_MAC_SIZE) == 0 &&
            (found < 0 ||
             (int32_t)(s_rx_send_tracks[i].token -
                       s_rx_send_tracks[found].token) < 0)) {
            found = (int)i;
        }
    }
    bool diag_unmatched = false;
    if (found < 0) {
#if CONFIG_APP_POC_DIAG
        if (poc_rx_consume_diag_send()) {
            /* 诊断探针不入业务完成队列，也不计入 unmatched；仅交 POC 钩子。 */
            diag_unmatched = true;
        } else {
            s_rx_send_done_unmatched_count++;
        }
#else
        /* 无登记事件不得被伪造成 R7/J0 成功完成。 */
        s_rx_send_done_unmatched_count++;
#endif
    } else {
        event.message_type = s_rx_send_tracks[found].message_type;
        event.sequence = s_rx_send_tracks[found].sequence;
        s_rx_send_tracks[found].used = false;

        if (s_rx_send_done_count < RX_ESPNOW_SEND_QUEUE_DEPTH) {
            s_rx_send_done_queue[s_rx_send_done_tail] = event;
            s_rx_send_done_tail =
                (uint8_t)((s_rx_send_done_tail + 1u) % RX_ESPNOW_SEND_QUEUE_DEPTH);
            s_rx_send_done_count++;
        } else {
            /* 溢出只记账；R7 依靠 100 ms 超时重试，不伪造完成事件。 */
            s_rx_send_done_drop_count++;
        }
    }
    portEXIT_CRITICAL(&s_rx_event_mux);
    /* 诊断探针不经 s_rx_send_tracks 登记；把未匹配回调仅交给 POC 诊断钩子，
     * 绝不进入 R7/J0 业务完成队列。 */
    if (diag_unmatched) {
        poc_rx_on_send_cb(info->des_addr, AGENT_MSG_PAIR_REQUEST, 0u,
                          event.success, event.ts_ms);
    } else {
        poc_rx_on_send_cb(info->des_addr, event.message_type, event.sequence,
                          event.success, event.ts_ms);
    }
}

/* 实板配对诊断：只输出公共头和显式安全字段，绝不转储负载或 LMK。 */
static const char *rx_trace_pair_state_name(rx_pair_state_t state)
{
    switch (state) {
    case RX_PAIR_STATE_IDLE: return "IDLE";
    case RX_PAIR_STATE_AWAIT_CONFIRM: return "AWAIT_CONFIRM";
    case RX_PAIR_STATE_COMMITTING: return "COMMITTING";
    case RX_PAIR_STATE_BONDED: return "BONDED";
    default: return "UNKNOWN";
    }
}

static bool rx_trace_message(uint8_t type)
{
    return type == AGENT_MSG_PAIR_ADVERTISE ||
           type == AGENT_MSG_PAIR_REQUEST ||
           type == AGENT_MSG_PAIR_RESPONSE ||
           type == AGENT_MSG_PAIR_CONFIRM ||
           type == AGENT_MSG_REBIND_REQUEST ||
           type == AGENT_MSG_LINK_REQUEST ||
           type == AGENT_MSG_LINK_ACK || type == AGENT_MSG_ACK;
}

static const char *rx_trace_message_name(uint8_t type)
{
    switch (type) {
    case AGENT_MSG_PAIR_ADVERTISE: return "PAIR_ADVERTISE";
    case AGENT_MSG_PAIR_REQUEST: return "PAIR_REQUEST";
    case AGENT_MSG_PAIR_RESPONSE: return "PAIR_RESPONSE";
    case AGENT_MSG_PAIR_CONFIRM: return "PAIR_CONFIRM";
    case AGENT_MSG_REBIND_REQUEST: return "REBIND_REQUEST";
    case AGENT_MSG_LINK_REQUEST: return "LINK_REQUEST";
    case AGENT_MSG_LINK_ACK: return "LINK_ACK";
    case AGENT_MSG_ACK: return "ACK";
    default: return "OTHER";
    }
}

static uint8_t rx_trace_packet(bool send, const uint8_t *data, size_t size,
                               esp_err_t send_err)
{
    agent_packet_header_t header;
    agent_payload_view_t view;
    if (agent_protocol_decode(data, size, &header, &view) != AGENT_PROTOCOL_OK) {
        ESP_LOGW("rx_trace", "%s decode_error len=%u", send ? "TX" : "RX",
                 (unsigned)size);
        return 0u;
    }
#if CONFIG_APP_POC_DIAG
    /* tx_nonce=0 的 POC 探针不产生 rx_trace，避免 CDC 日志环（4 KB）被打满
     * 导致 AIR 等测量结果行被丢弃。生产构建中该分支被编译掉。 */
    if (!send && poc_rx_is_probe_packet(data, size)) {
        return 0u;
    }
#endif
    if (!rx_trace_message(header.message_type)) {
        return 0u;
    }
    if (send) {
        ESP_LOGI("rx_trace", "TX %s seq=%lu ack=%lu flags=0x%04X session=%08lX len=%u rc=%s",
                 rx_trace_message_name(header.message_type),
                 (unsigned long)header.sequence, (unsigned long)header.ack,
                 (unsigned)header.flags, (unsigned long)header.session,
                 (unsigned)size, esp_err_to_name(send_err));
    } else {
        ESP_LOGI("rx_trace", "RX %s seq=%lu ack=%lu flags=0x%04X session=%08lX len=%u",
                 rx_trace_message_name(header.message_type),
                 (unsigned long)header.sequence, (unsigned long)header.ack,
                 (unsigned)header.flags, (unsigned long)header.session,
                 (unsigned)size);
    }

    /* pair_response 含 LMK，但这里只读取并打印 result/世代/信道/会话。 */
    if (header.message_type == AGENT_MSG_PAIR_RESPONSE) {
        agent_pair_response_payload_t response;
        if (agent_protocol_decode_pair_response(view.data, view.length,
                                                &response) == AGENT_PROTOCOL_OK) {
            ESP_LOGI("rx_trace", "  response result=%u gen=%u channel=%u link_session=%08lX",
                     (unsigned)response.result, (unsigned)response.bond_generation,
                     (unsigned)response.channel,
                     (unsigned long)response.link_session_id);
        }
    } else if (header.message_type == AGENT_MSG_LINK_REQUEST) {
        agent_link_request_payload_t request;
        if (agent_protocol_decode_link_request(view.data, view.length,
                                               &request) == AGENT_PROTOCOL_OK) {
            ESP_LOGI("rx_trace", "  link_req gen=%u channel=%u link_session=%08lX",
                     (unsigned)request.bond_generation, (unsigned)request.channel,
                     (unsigned long)request.link_session_id);
        }
    } else if (header.message_type == AGENT_MSG_LINK_ACK) {
        agent_link_ack_payload_t ack;
        if (agent_protocol_decode_link_ack(view.data, view.length, &ack) ==
            AGENT_PROTOCOL_OK) {
            ESP_LOGI("rx_trace", "  link_ack result=%u gen=%u channel=%u link_session=%08lX",
                     (unsigned)ack.result, (unsigned)ack.bond_generation,
                     (unsigned)ack.channel, (unsigned long)ack.link_session_id);
        }
    } else if (header.message_type == AGENT_MSG_ACK) {
        agent_ack_payload_t ack;
        if (agent_protocol_decode_ack(view.data, view.length, &ack) ==
            AGENT_PROTOCOL_OK) {
            ESP_LOGI("rx_trace", "  ack original=%s original_seq=%lu result=%u gen=%u",
                     rx_trace_message_name(ack.original_message_type),
                     (unsigned long)ack.original_sequence, (unsigned)ack.result,
                     (unsigned)ack.generation);
        }
    }
    return header.message_type;
}

/* app_main 单任务消费两个回调队列；返回值不再是回调里的处理结果。 */
static void rx_process_espnow_events(void)
{
    uint32_t drops;
    uint32_t done_drops;
    uint32_t unmatched;

    portENTER_CRITICAL(&s_rx_event_mux);
    drops = s_rx_packet_drop_count;
    s_rx_packet_drop_count = 0u;
    done_drops = s_rx_send_done_drop_count;
    s_rx_send_done_drop_count = 0u;
    unmatched = s_rx_send_done_unmatched_count;
    s_rx_send_done_unmatched_count = 0u;
    portEXIT_CRITICAL(&s_rx_event_mux);

    if (drops + done_drops > 0u) {
        rx_link_note_dropped(&s_link, drops + done_drops);
    }
    if (done_drops > 0u || unmatched > 0u) {
        ESP_LOGW("rx_trace", "send_done queue_drop=%lu unmatched=%lu",
                 (unsigned long)done_drops, (unsigned long)unmatched);
    }

    while (true) {
        rx_link_send_done_event_t done;
        bool have_done = false;
        portENTER_CRITICAL(&s_rx_event_mux);
        if (s_rx_send_done_count > 0u) {
            done = s_rx_send_done_queue[s_rx_send_done_head];
            s_rx_send_done_head =
                (uint8_t)((s_rx_send_done_head + 1u) % RX_ESPNOW_SEND_QUEUE_DEPTH);
            s_rx_send_done_count--;
            have_done = true;
        }
        portEXIT_CRITICAL(&s_rx_event_mux);
        if (!have_done) {
            break;
        }
        /* 周期 heartbeat/STATUS 只保留 5 秒汇总，避免逐包日志挤占主循环。 */
        if (done.message_type != AGENT_MSG_HEARTBEAT &&
            done.message_type != AGENT_MSG_STATUS) {
            ESP_LOGI("rx_trace", "send_done type=%s seq=%lu ok=%d",
                     rx_trace_message_name(done.message_type),
                     (unsigned long)done.sequence, (int)done.success);
        }
        rx_link_note_send_done(&s_link, &done);
    }

    while (true) {
        rx_espnow_packet_event_t event;
        bool have_event = false;
        portENTER_CRITICAL(&s_rx_event_mux);
        if (s_rx_packet_count > 0u) {
            event = s_rx_packet_queue[s_rx_packet_head];
            s_rx_packet_head =
                (uint8_t)((s_rx_packet_head + 1u) % RX_ESPNOW_PACKET_QUEUE_DEPTH);
            s_rx_packet_count--;
            have_event = true;
        }
        portEXIT_CRITICAL(&s_rx_event_mux);
        if (!have_event) {
            break;
        }
        if (s_pair.safe_recovery) {
            ESP_LOGW("rx_trace", "drop packet while SAFE_RECOVERY len=%u",
                     (unsigned)event.size);
            continue;
        }
        uint8_t traced_type = rx_trace_packet(false, event.data, event.size, ESP_OK);
        poc_rx_on_event_processed(event.mac, event.data, event.size, event.ts_ms);
#if CONFIG_APP_POC_DIAG
        /* POC-8 D_RB 故障注入：HOLD 窗口内丢弃 LINK_REQUEST，使 ACTIVE_UNVERIFIED
         * 无法完成 R12 验证，8 s 后按 R11 走 J2/J4 回滚。 */
        if (poc_rx_should_hold_link_request(event.data, event.size)) {
            ESP_LOGW("poc_rx", "diag hold drop LINK_REQUEST len=%u",
                     (unsigned)event.size);
            continue;
        }
#endif

        /* ESP-IDF 5.5.3 不提供可直接依赖的逐帧 encrypted 标志。这里只按当前
         * Peer 配置做保守分类：无/明文 Peer 仅允许明文 pair_request 继续；
         * confirm、建链和业务包必须命中 encrypt=true 的已注册 Peer。 */
        esp_now_peer_info_t peer;
        memset(&peer, 0, sizeof(peer));
        bool peer_known = esp_now_get_peer(event.mac, &peer) == ESP_OK;
        bool encrypted = peer_known && peer.encrypt;
        rx_link_rx_result_t rx_result =
            rx_link_handle_packet(&s_link, event.mac, encrypted, event.data,
                                  (size_t)event.size, event.ts_ms);
        if (traced_type != 0u) {
            ESP_LOGI("rx_trace",
                     "handled %s result=%d enc=%d peer=%d pair=%s bonded=%d gen=%u window=%d ready=%d session=%08lX req=%lu resp=%lu confirm=%lu",
                     rx_trace_message_name(traced_type), (int)rx_result,
                     (int)encrypted, (int)peer_known,
                     rx_trace_pair_state_name(s_pair.state),
                     (int)rx_pair_is_bonded(&s_pair),
                     (unsigned)rx_pair_bond_generation(&s_pair),
                     (int)rx_pair_window_is_open(&s_pair),
                     (int)rx_link_is_ready(&s_link),
                     (unsigned long)rx_link_session_id(&s_link),
                     (unsigned long)s_pair.pair_request_count,
                     (unsigned long)s_pair.pair_response_count,
                     (unsigned long)s_pair.pair_confirm_count);
        }
    }
}

/* 发送：协议要求的明文/加密模式必须与实际 Peer 配置一致，不一致即拒绝。
 * 唯一允许隐式添加明文 Peer 的是非 ACCEPT 的 pair_response 拒绝响应；
 * ACCEPT 必须先走 R5，绝不能在这里绕过候选状态机。 */
static bool rx_port_send_unicast(void *user, const uint8_t dst_mac[6],
                                 const uint8_t *packet, size_t size,
                                 bool encrypted)
{
    (void)user;
    if (dst_mac == NULL || packet == NULL || size == 0u) {
        return false;
    }

    bool plain_reject = false;
    agent_packet_header_t header;
    agent_payload_view_t view;
    memset(&header, 0, sizeof(header));
    memset(&view, 0, sizeof(view));
    if (!encrypted &&
        agent_protocol_decode(packet, size, &header, &view) == AGENT_PROTOCOL_OK &&
        header.message_type == AGENT_MSG_PAIR_RESPONSE) {
        agent_pair_response_payload_t response;
        plain_reject =
            agent_protocol_decode_pair_response(view.data, view.length, &response) ==
                AGENT_PROTOCOL_OK &&
            response.result != (uint8_t)AGENT_RESULT_ACCEPT;
    }

    if (esp_now_is_peer_exist(dst_mac)) {
        esp_now_peer_info_t peer;
        memset(&peer, 0, sizeof(peer));
        esp_err_t peer_err = esp_now_get_peer(dst_mac, &peer);
        if (peer_err != ESP_OK || (bool)peer.encrypt != encrypted) {
            ESP_LOGE("rx_trace", "unicast mode mismatch type=%u requested_enc=%d rc=%s",
                     (unsigned)header.message_type, (int)encrypted,
                     esp_err_to_name(peer_err));
            return false;
        }
    } else {
        if (encrypted || !plain_reject) {
            ESP_LOGE("rx_trace", "unicast rejected: peer missing type=%u enc=%d",
                     (unsigned)header.message_type, (int)encrypted);
            return false;
        }
        esp_now_peer_info_t peer;
        memset(&peer, 0, sizeof(peer));
        memcpy(peer.peer_addr, dst_mac, AGENT_PROTOCOL_MAC_SIZE);
        peer.channel = RX_CHANNEL_PC;
        peer.encrypt = false;
        peer.ifidx = WIFI_IF_STA;
        esp_err_t peer_err = esp_now_add_peer(&peer);
        if (peer_err != ESP_OK) {
            ESP_LOGE("rx_trace", "plain reject add_peer failed rc=%s",
                     esp_err_to_name(peer_err));
            return false;
        }
    }

    uint32_t track_token = rx_send_track_register(dst_mac, packet, size);
    if (track_token == 0u) {
        ESP_LOGE("rx_trace", "unicast tracking table full or packet invalid");
        return false;
    }
    esp_err_t send_err = esp_now_send(dst_mac, packet, size);
    if (send_err != ESP_OK) {
        rx_send_track_revoke(track_token);
    }
    (void)rx_trace_packet(true, packet, size, send_err);
    return send_err == ESP_OK;
}

static bool rx_port_send_broadcast(void *user, const uint8_t *packet, size_t size)
{
    static const uint8_t broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    (void)user;
    if (packet == NULL || size == 0u) {
        ESP_LOGE("rx_trace", "broadcast invalid argument len=%u", (unsigned)size);
        return false;
    }
    if (!esp_now_is_peer_exist(broadcast_mac)) {
        esp_now_peer_info_t peer;
        memset(&peer, 0, sizeof(peer));
        memcpy(peer.peer_addr, broadcast_mac, 6);
        peer.channel = RX_CHANNEL_PC;
        peer.encrypt = false;
        peer.ifidx = WIFI_IF_STA;
        esp_err_t peer_err = esp_now_add_peer(&peer);
        if (peer_err != ESP_OK) {
            ESP_LOGE("rx_trace", "broadcast add_peer failed channel=%u rc=%s",
                     (unsigned)RX_CHANNEL_PC, esp_err_to_name(peer_err));
            return false;
        }
        ESP_LOGI("rx_trace", "broadcast peer added channel=%u",
                 (unsigned)RX_CHANNEL_PC);
    }
    esp_err_t send_err = esp_now_send(broadcast_mac, packet, size);
    (void)rx_trace_packet(true, packet, size, send_err);
    return send_err == ESP_OK;
}

static void rx_port_on_session_event(void *user, const rx_session_event_t *event,
                                     const rx_session_decision_t *decision)
{
    (void)user;
    (void)decision;
    rx_usb_on_session_event(event);
}

static void rx_port_on_ptt_changed(void *user, bool active, uint32_t stream_id)
{
    (void)user;
    (void)stream_id;
    /* UAC 供数由 rx_usb 的 PTT 状态门控；这里只记录，实际音频帧经
     * rx_audio → rx_usb_audio_write_48k() 流入。 */
    ESP_LOGI("rx_ptt", "%s", active ? "START" : "STOP");
}

static void rx_port_on_force_stop(void *user, rx_session_safety_reason_t reason)
{
    (void)user;
    rx_usb_safety_stop(reason);
}

/* rx_link 校验通过 set_target_app 后，把目标应用/平台策略落到真正在用的
 * USB HID 实例（rx_usb.c 内部那一份）。没有这条转发，HID 策略永远停在
 * MIC_ONLY，BOOT 长按只会送麦克风音频而不会触发 WorkBuddy 语音快捷键。 */
static void rx_port_on_target_app(void *user, rx_hid_target_t target,
                                  rx_hid_platform_t platform)
{
    (void)user;
    rx_usb_set_hid_policy(target, platform);
    ESP_LOGI("rx_hid", "target_app target=%d platform=%d", (int)target,
             (int)platform);
}

/*
 * 执行 rx_pair 的副作用计划并回报结果。
 * 协议 §6.9.1 确定性换钥顺序：写 pending → nvs_commit → del_peer → add_peer。
 * nvs_commit() 失败时不得触碰 peer。
 */
static bool rx_port_on_pair_ops(void *user, const rx_pair_op_t *ops, size_t count)
{
    rx_pair_op_result_t result;
    const rx_pair_t *pair = (const rx_pair_t *)user;
    (void)pair;

    memset(&result, 0, sizeof(result));
    result.all_ok = true;
#if CONFIG_APP_POC_DIAG
    uint8_t plan_before = s_pair.plan_kind;
    uint64_t plan_t0_us = esp_timer_get_time();
#endif

    for (size_t i = 0; i < count; ++i) {
        esp_err_t err = ESP_OK;
        uint64_t poc_t0 = esp_timer_get_time();
        switch (ops[i]) {
        case RX_PAIR_OP_NVS_WRITE_PENDING:
            /* 协议 §6.9.1 ①：先把 pending 候选落盘，再 commit。 */
            err = rx_nvs_write_bond(RX_NVS_KEY_PENDING, &s_pair.pending)
                      ? ESP_OK
                      : ESP_FAIL;
            break;
        case RX_PAIR_OP_NVS_PROMOTE_ACTIVE:
            /* 注意执行顺序：rx_pair_apply_ops_result() 在本计划**之后**才在内存里
             * 提升 active，因此此刻 s_pair.active 仍是旧值，真正要持久化的是
             * s_pair.pending。slot2 键**不在这里擦**：紧随其后的
             * DEMOTE_ACTIVE 会把旧代 active 写进 slot2 作 ROLLBACK_BACKUP，
             * 无旧代时才由它擦键。此前在这里擦键导致 RX 的备份跨重启全丢，
             * J2 回滚与稳定态 ST-3/ST-4/ST-6 在 RX 侧一律不可达。 */
            {
                rx_pair_bond_t promoted = s_pair.pending;
                promoted.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
                promoted.erase_state = (uint8_t)TX_ERASE_KEEP;
                err = rx_nvs_write_bond(RX_NVS_KEY_ACTIVE, &promoted) ? ESP_OK
                                                                      : ESP_FAIL;
            }
            break;
        case RX_PAIR_OP_NVS_DEMOTE_ACTIVE: {
            /* J1 S2/S4：旧 slot0 → slot2(ROLLBACK_BACKUP, erase_state=KEEP)。
             * 与 PROMOTE_ACTIVE 同属一次 nvs_commit，保证「新代上位」与
             * 「旧代降级为备份」要么都落盘、要么都不落盘。 */
            if (!s_pair.active.valid) {
                err = rx_nvs_erase_key(RX_NVS_KEY_PENDING);
                break;
            }
            rx_pair_bond_t demoted = s_pair.active;
            demoted.role = (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP;
            demoted.erase_state = (uint8_t)TX_ERASE_KEEP;
            /* I5/I6：备份不再携带 pending_prev_gen。V1.8：记录级 resp_* 已
             * 废止，恢复上下文只在 journal.resp_ctx，无需（也不能）在备份
             * 记录上清零不存在的字段。 */
            demoted.prev_gen = 0u;
            err = rx_nvs_write_bond(RX_NVS_KEY_PENDING, &demoted) ? ESP_OK
                                                                  : ESP_FAIL;
            break;
        }
        case RX_PAIR_OP_NVS_PROMOTE_BACKUP: {
            /* 行 2 / 行 8：slot2(ROLLBACK_BACKUP) → slot0(ACTIVE_UNVERIFIED)，
             * 备份被消费后清空 slot2。V1.8：记录级 resp_* 已废止（恢复上下文
             * 只在 journal.resp_ctx），旧代提升不再清这三个字段。 */
            if (!s_pair.backup.valid) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }
            rx_pair_bond_t promoted = s_pair.backup;
            promoted.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
            promoted.erase_state = (uint8_t)TX_ERASE_KEEP;
            promoted.prev_gen = 0u;
            err = rx_nvs_write_bond(RX_NVS_KEY_ACTIVE, &promoted) ? ESP_OK
                                                                  : ESP_FAIL;
            if (err == ESP_OK) {
                err = rx_nvs_erase_key(RX_NVS_KEY_PENDING);
            }
            break;
        }
        case RX_PAIR_OP_NVS_MARK_PENDING_DELETE: {
            /* R7/R10：只标记当前 PENDING 候选，绝不能误选 J3 的旧备份。 */
            if (!s_pair.pending.valid) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }
            rx_pair_bond_t marked = s_pair.pending;
            marked.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
            err = rx_nvs_write_bond(RX_NVS_KEY_PENDING, &marked) ? ESP_OK
                                                                 : ESP_FAIL;
            break;
        }
        case RX_PAIR_OP_NVS_MARK_DELETE_PENDING: {
            /* J3 两阶段删除第 1 步：只处理 slot2 中的旧备份。 */
            rx_pair_bond_t marked = s_pair.backup.valid ? s_pair.backup
                                                        : s_pair.pending;
            if (!marked.valid) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }
            marked.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
            err = rx_nvs_write_bond(RX_NVS_KEY_PENDING, &marked) ? ESP_OK
                                                                 : ESP_FAIL;
            break;
        }
        case RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING: {
            /* J4 第 1 步：slot0 → DELETE_PENDING（可逆点）。 */
            if (!s_pair.active.valid) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }
            rx_pair_bond_t marked = s_pair.active;
            marked.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
            err = rx_nvs_write_bond(RX_NVS_KEY_ACTIVE, &marked) ? ESP_OK
                                                                : ESP_FAIL;
            break;
        }
        case RX_PAIR_OP_NVS_RECYCLE_SLOT2:
            /* 两阶段删除第 2 步（不可逆）：物理清除 slot2 并回收槽位。
             * 幂等：键本就不存在也算成功（行 11 续作会重复走到这里）。 */
            err = rx_nvs_erase_key(RX_NVS_KEY_PENDING);
            break;
        case RX_PAIR_OP_NVS_RECYCLE_ACTIVE:
            err = rx_nvs_erase_key(RX_NVS_KEY_ACTIVE);
            break;
        case RX_PAIR_OP_NVS_WRITE_ACTIVE:
            /* R12：只写回当前 ACTIVE_VERIFIED 的 slot0。rx_nvs_write_bond()
             * 会在持久化副本上重算 CRC 并清 bond_verified，运行时不被改动。 */
            if (!s_pair.active.valid ||
                s_pair.active.role != (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }
            err = rx_nvs_write_bond(RX_NVS_KEY_ACTIVE, &s_pair.active) ? ESP_OK
                                                                       : ESP_FAIL;
            break;
        case RX_PAIR_OP_NVS_CLEAR_JOURNAL:
            /* 掉电恢复前滚的 journal 清零（§6.9.1.6 行 4–10、§6.9.3.2 动作 E）。
             * 只改内存，**不得**在此单独 nvs_commit()：紧随其后的 NVS_COMMIT 会把
             * 「槽位推进」与「journal 清零」在同一次 commit 内原子落盘。若在此单独
             * commit，就重新制造出「记录已推进、journal 仍是旧步骤」的掉电窗口，
             * 行 4/5 会在每次重启时重跑指针交换、世代来回翻转。 */
            rx_pair_journal_clear(&s_pair);
            break;

        case RX_PAIR_OP_NVS_COMMIT:
            /* journal 与 Bond 记录必须在**同一次** commit 里原子落盘：
             * 否则可能出现「记录已推进而 journal 还是旧步骤」的掉电窗口，
             * 使恢复表误判事务进度。 */
            {
                esp_err_t jerr = nvs_set_blob(s_nvs, RX_NVS_KEY_JOURNAL,
                                              &s_pair.journal,
                                              sizeof(s_pair.journal));
                if (jerr != ESP_OK) {
                    err = jerr;
                    break;
                }
            }
            /* nvs_commit 失败时不得触碰 peer（§6.9.1 ②）。 */
            err = nvs_commit(s_nvs);
            break;
        case RX_PAIR_OP_ESPNOW_DEL_PEER: {
            /* 清理计划的 DEL 指向候选、ADD 指向旧 active；其余计划沿用核心
             * 对当前 recovery/plan 的判定，不能统一读 s_pair.active。 */
            const rx_pair_bond_t *target =
                rx_pair_peer_target_for_op(&s_pair, ops[i]);
            if (target != NULL && esp_now_is_peer_exist(target->mac)) {
                err = esp_now_del_peer(target->mac);
            }
            break;
        }
        case RX_PAIR_OP_ESPNOW_ADD_PEER:
        case RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER: {
            const rx_pair_bond_t *target =
                rx_pair_peer_target_for_op(&s_pair, ops[i]);
            if (target == NULL) {
                err = ESP_ERR_INVALID_ARG;
                break;
            }
            if (esp_now_is_peer_exist(target->mac)) {
                (void)esp_now_del_peer(target->mac);
            }
            esp_now_peer_info_t peer;
            memset(&peer, 0, sizeof(peer));
            memcpy(peer.peer_addr, target->mac, AGENT_PROTOCOL_MAC_SIZE);
            peer.channel = target->channel != 0u ? target->channel : RX_CHANNEL_PC;
            peer.ifidx = WIFI_IF_STA;
            peer.encrypt = (ops[i] == RX_PAIR_OP_ESPNOW_ADD_PEER);
            if (peer.encrypt) {
                memcpy(peer.lmk, target->lmk, AGENT_PROTOCOL_LMK_SIZE);
            }
            err = esp_now_add_peer(&peer);
            break;
        }
        case RX_PAIR_OP_NONE:
        default:
            /* 新 op 或损坏计划不得静默按成功跳过，否则核心状态会与真实
             * NVS/Peer 配置分叉。 */
            err = ESP_ERR_NOT_SUPPORTED;
            break;
        }
        poc_rx_on_op_timing((int)ops[i], poc_t0, esp_timer_get_time(), err);
        if (err == ESP_OK) {
            ESP_LOGI("rx_trace", "op=%d ok", (int)ops[i]);
        }
        if (err != ESP_OK) {
            result.all_ok = false;
            result.failed_op = ops[i];
            result.error_code = (int)err;
            ESP_LOGE("rx_trace", "op=%d failed rc=%s", (int)ops[i],
                     esp_err_to_name(err));
            break; /* 在第一个失败处停止 */
        }
    }

    rx_pair_apply_ops_result(&s_pair, &result);
#if CONFIG_APP_POC_DIAG
    uint64_t plan_t1_us = esp_timer_get_time();
#endif
    ESP_LOGI("rx_trace",
             "ops done count=%u all_ok=%d pair=%s bonded=%d gen=%u last_err=%u",
             (unsigned)count, (int)result.all_ok,
             rx_trace_pair_state_name(s_pair.state),
             (int)rx_pair_is_bonded(&s_pair),
             (unsigned)rx_pair_bond_generation(&s_pair),
             (unsigned)rx_pair_last_error(&s_pair));
#if CONFIG_APP_POC_DIAG
    /* POC-8 事务级打点：D_PVL_COMMIT（PVL/J0 与 R8/J1）与 D_RB 计划耗时。 */
    if (plan_before == (uint8_t)RX_PAIR_PLAN_PVL_COMMIT ||
        plan_before == (uint8_t)RX_PAIR_PLAN_KEY_SWITCH) {
        poc_rx_on_pvl_timing(plan_before == (uint8_t)RX_PAIR_PLAN_PVL_COMMIT
                                 ? 0
                                 : 1,
                             plan_t0_us, plan_t1_us, result.all_ok);
    } else if (plan_before == (uint8_t)RX_PAIR_PLAN_ROLLBACK_SWAP ||
               plan_before == (uint8_t)RX_PAIR_PLAN_DISCARD_ACTIVE) {
        poc_rx_on_rollback_plan_timing(
            plan_before == (uint8_t)RX_PAIR_PLAN_ROLLBACK_SWAP ? 2 : 4,
            plan_t0_us, plan_t1_us, result.all_ok);
    }
#endif
    return result.all_ok;
}

/* CDC `PAIR` 命令：SAFE_RECOVERY 的唯一退出路径（协议 V1.8 §6.9.3.1）。
 * 清除 safe_recovery 并开 60 s 配对窗口，不新增任何 CDC 命令。 */
static bool rx_cdc_open_pairing_window(void *user, uint32_t window_ms)
{
    (void)user;
    if (window_ms == 60000u) {
        rx_pair_authorize_repair(&s_pair);
        /* 清除后的标志必须落盘，否则重启又回到 SAFE_RECOVERY。 */
        rx_nvs_save_flags();
    } else {
        rx_pair_open_window(&s_pair, window_ms == 0u);
    }
    ESP_LOGI("rx_trace",
             "CDC PAIR window_ms=%u open=%d forever=%d pair=%s bonded=%d gen=%u safe=%d",
             (unsigned)window_ms, (int)rx_pair_window_is_open(&s_pair),
             (int)s_pair.window_forever, rx_trace_pair_state_name(s_pair.state),
             (int)rx_pair_is_bonded(&s_pair),
             (unsigned)rx_pair_bond_generation(&s_pair),
             (int)s_pair.safe_recovery);
    return true;
}

/* CDC `STATS` 的两行恢复状态：Release 构建同样输出。 */
static void rx_cdc_get_recovery_state(void *user, bool *safe_recovery,
                                      bool *journal_recovery_needed)
{
    (void)user;
    if (safe_recovery != NULL) {
        *safe_recovery = s_pair.safe_recovery;
    }
    if (journal_recovery_needed != NULL) {
        *journal_recovery_needed = s_pair.journal_recovery_needed;
    }
    ESP_LOGI("rx_trace",
             "main loop=%lu last=%lu phase=%u now=%lu window=%d adv_due=%d adv_last=%lu",
             (unsigned long)s_main_loop_count, (unsigned long)s_main_last_ms,
             (unsigned)s_main_phase, (unsigned long)esp_log_timestamp(),
             (int)s_pair.window_open, (int)s_pair.advertise_due,
             (unsigned long)s_pair.last_advertise_ms);
}

#if CONFIG_APP_POC_DIAG
static void rx_cdc_poc_command(void *user, const char *cmd, char *reply,
                               size_t reply_size)
{
    (void)user;
    poc_rx_handle_command(cmd, reply, reply_size);
}
#endif

static void rx_port_on_channel_request(void *user, uint8_t channel)
{
    (void)user;
    /* RX 永不离开 C_pc（协议 §6.8 S0）。信道请求只记录，不执行切换。 */
    ESP_LOGW("rx_link", "channel request %u ignored (C_pc fixed)", channel);
}

/* ---------------- rx_pair 产品路径依赖注入 ----------------
 * 纯 C 模块的 fallback 时钟/LCG 只供主机兜底；实板必须使用单调毫秒时钟和
 * ESP-IDF 硬件随机源，否则 60 s 窗口、1 s 广播周期及 LMK/session 生成均失真。 */
static uint32_t rx_pair_port_now_ms(void *user)
{
    (void)user;
    return esp_log_timestamp();
}

static uint32_t rx_pair_port_random32(void *user)
{
    (void)user;
    return esp_random();
}

static void rx_pair_port_fill_lmk(void *user,
                                  uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE])
{
    (void)user;
    if (lmk != NULL) {
        esp_fill_random(lmk, AGENT_PROTOCOL_LMK_SIZE);
    }
}

/* ---------------- 无线栈初始化 ---------------- */

static void rx_wireless_init(void)
{
    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(RX_CHANNEL_PC, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(rx_espnow_send_cb));

    ESP_ERROR_CHECK(esp_read_mac(s_self_mac, ESP_MAC_WIFI_STA));
    ESP_LOGI("rx_link", "self mac %02X:%02X:%02X:%02X:%02X:%02X channel=%u",
             s_self_mac[0], s_self_mac[1], s_self_mac[2], s_self_mac[3],
             s_self_mac[4], s_self_mac[5], RX_CHANNEL_PC);
}

void app_main(void)
{
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* NVS 分区被截断或版本变化：整区擦除后重新初始化。 */
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(nvs_err);
    }

    rx_safe_gpio_init();
    rx_session_init(&s_session);
    rx_session_force_stop(&s_session, RX_SAFETY_BOOT);

    ESP_ERROR_CHECK(nvs_open(RX_NVS_NAMESPACE, NVS_READWRITE, &s_nvs));

    /* 未绑定时自动开启常开配对窗口（协议 §6.9）。实板禁止走 fallback 时钟/LCG。 */
    rx_pair_hooks_t core_pair_hooks = {
        .now_ms = rx_pair_port_now_ms,
        .random32 = rx_pair_port_random32,
        .fill_lmk = rx_pair_port_fill_lmk,
        .user = NULL,
    };
    rx_pair_init(&s_pair, &core_pair_hooks);
    /* 从 NVS 读回 active/pending，而不是传 (NULL, NULL) 让 Bond 每次重启丢失。 */
    rx_pair_bond_t active_bond;
    rx_pair_bond_t pending_bond;
    bool have_active = rx_nvs_read_bond(RX_NVS_KEY_ACTIVE, &active_bond);
    bool have_pending = rx_nvs_read_bond(RX_NVS_KEY_PENDING, &pending_bond);
    rx_pair_load_bond(&s_pair, have_active ? &active_bond : NULL,
                      have_pending ? &pending_bond : NULL);

    /* 读回 bond_journal（V1.8 §6.9.1.6）。读不到视为全新空 journal；
     * 读到但 CRC 不符时由 rx_pair_recover() 按 §CRC-R 处理，不在此清除。 */
    {
        size_t jsize = sizeof(s_pair.journal);
        if (nvs_get_blob(s_nvs, RX_NVS_KEY_JOURNAL, &s_pair.journal, &jsize) ==
                ESP_OK &&
            jsize == sizeof(s_pair.journal)) {
            s_pair.journal.crc_valid =
                (tx_bond_journal_crc(&s_pair.journal) == s_pair.journal.journal_crc);
            if (!s_pair.journal.crc_valid) {
                ESP_LOGW("rx_pair", "journal CRC mismatch, enter CRC-R path");
            }
        } else {
            memset(&s_pair.journal, 0, sizeof(s_pair.journal));
            s_pair.journal.crc_valid = true;
        }
    }

    /* 恢复 SAFE_RECOVERY / journal 恢复标志（V1.8 §6.9.3.1）。
     * safe_recovery 一旦置位只能由 CDC PAIR 显式授权清除，不得自动清除。 */
    uint8_t flags = 0u;
    if (nvs_get_u8(s_nvs, RX_NVS_KEY_FLAGS, &flags) == ESP_OK) {
        s_pair.safe_recovery = (flags & 1u) != 0u;
        s_pair.journal_recovery_needed = (flags & 2u) != 0u;
    }
    /* §6.9.1.6 + §CRC-R：journal 与记录一起参与恢复，与 TX 侧同一套算法。
     * 判定不出唯一事务时进 SAFE_RECOVERY；判定结果决定前滚动作。 */
    tx_crc_r_result_t recovery = rx_pair_recover(&s_pair);
    if (recovery == TX_CRC_R_SAFE_RECOVERY || s_pair.safe_recovery) {
        /* CRC-R3：保留现场、停止配对与建链、peer 不切换。
         * 状态落盘，CDC STATS 输出两行（Release 同样输出）。 */
        s_pair.safe_recovery = true;
        rx_nvs_save_flags();
        rx_pair_close_window(&s_pair);
    }
    ESP_LOGI("rx_pair", "bond loaded active=%d pending=%d gen=%u safe=%d crc_r=%d",
             (int)have_active, (int)have_pending,
             have_active ? active_bond.generation : 0u,
             (int)s_pair.safe_recovery, (int)recovery);

    rx_link_config_t config;
    memset(&config, 0, sizeof(config));
    rx_wireless_init();

    /*
     * 执行 §6.9.1.6 的前滚落盘计划。必须放在 rx_wireless_init() 之后：
     * 计划里含 ESPNOW_DEL_PEER / ADD_PEER，esp_now 尚未初始化会直接失败。
     * 判定（rx_pair_recover）→ 计划（rx_pair_recovery_ops）→ 落盘（此处）
     * → 改内存槽位（rx_pair_apply_ops_result → recovery_apply_slots）四段分离。
     */
    {
        rx_pair_op_t recovery_ops[RX_PAIR_MAX_OPS];
        size_t recovery_op_count = 0;
        if (rx_pair_recovery_ops(&s_pair, recovery_ops, &recovery_op_count) &&
            recovery_op_count > 0u) {
            ESP_LOGI("rx_pair", "row=%u slot=%u executing %u recovery ops",
                     (unsigned)s_pair.recovery_row,
                     (unsigned)s_pair.recovery_slot,
                     (unsigned)recovery_op_count);
            (void)rx_port_on_pair_ops(&s_pair, recovery_ops, recovery_op_count);
        }
    }

    memcpy(config.self_mac, s_self_mac, AGENT_PROTOCOL_MAC_SIZE);
    config.channel = RX_CHANNEL_PC;
    config.firmware_version = RX_FIRMWARE_VERSION;
    config.capability_bitmap = AGENT_CAP_AIR_MOUSE_EPOCH_V1 |
                               AGENT_CAP_UNIFIED_ACK_V1 |
                               AGENT_CAP_AUDIO_PCM_16K_5MS |
                               AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_STATUS_V1;
    config.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;

    /* rx_pair 自己生成 pair_response，必须持有与 rx_link 相同的设备身份；
     * 否则响应会携带全零 MAC、空能力集和固件版本 0。 */
    memcpy(s_pair.self_mac, config.self_mac, AGENT_PROTOCOL_MAC_SIZE);
    s_pair.channel = config.channel;
    s_pair.firmware_version = config.firmware_version;
    s_pair.capability_bitmap = config.capability_bitmap;

    rx_link_port_t port;
    memset(&port, 0, sizeof(port));
    port.send_unicast = rx_port_send_unicast;
    port.send_broadcast = rx_port_send_broadcast;
    port.on_session_event = rx_port_on_session_event;
    port.on_ptt_changed = rx_port_on_ptt_changed;
    port.on_force_stop = rx_port_on_force_stop;
    port.on_pair_ops = rx_port_on_pair_ops;
    port.on_channel_request = rx_port_on_channel_request;
    port.on_target_app = rx_port_on_target_app;
    port.user = &s_pair;

    rx_link_init(&s_link, &config, &port);
    /* HID 实例归 rx_usb 所有：rx_link 只负责把 set_target_app 策略经
     * on_target_app 转发给 rx_usb，session 事件也只有 rx_usb 这一条消费路径，
     * 避免双实例导致“策略写到没人用的那一份、报告从不发出”。 */
    rx_link_attach(&s_link, &s_session, NULL, &s_audio, &s_pair);
    rx_link_on_bond_loaded(&s_link);

    ESP_ERROR_CHECK(rx_usb_init(&s_session));

    rx_usb_pair_hooks_t pair_hooks;
    memset(&pair_hooks, 0, sizeof(pair_hooks));
    pair_hooks.open_pairing_window = rx_cdc_open_pairing_window;
    pair_hooks.get_recovery_state = rx_cdc_get_recovery_state;
#if CONFIG_APP_POC_DIAG
    {
        uint8_t empty_mac[AGENT_PROTOCOL_MAC_SIZE] = {0};
        uint8_t empty_lmk[AGENT_PROTOCOL_LMK_SIZE] = {0};
        const uint8_t *diag_mac = s_pair.active.valid ? s_pair.active.mac : empty_mac;
        const uint8_t *diag_lmk = s_pair.active.valid ? s_pair.active.lmk : empty_lmk;
        poc_rx_init(diag_mac, diag_lmk,
                    s_pair.active.valid ? s_pair.active.channel : RX_CHANNEL_PC);
    }
    pair_hooks.poc_command = rx_cdc_poc_command;
#endif
    rx_usb_set_pair_hooks(&pair_hooks);

    ESP_LOGI("rx_app", "RX ready: UAC1/HID/CDC + ESP-NOW link");

    rx_pair_state_t trace_pair_state = s_pair.state;
    bool trace_bonded = rx_pair_is_bonded(&s_pair);
    uint32_t trace_generation = rx_pair_bond_generation(&s_pair);
    bool trace_window = rx_pair_window_is_open(&s_pair);
    bool trace_ready = rx_link_is_ready(&s_link);
    uint32_t trace_session = rx_link_session_id(&s_link);
    bool trace_verified = s_pair.active.valid && s_pair.active.bond_verified;
    uint32_t last_trace_ms = 0u;
    /* USB 就绪状态同步：未调用 rx_link_set_usb_state / set_pc_ready 时
     * session->usb_ready 恒为 false，ptt_start 会被拒绝为 USB_NOT_READY，
     * BOOT 长按根本无法进入 PTT。仅状态变化时下发，避免每轮重复 force_stop。 */
    bool last_usb_mounted = false;
    bool last_uac_streaming = false;
    bool last_hid_ready = false;
    uint32_t last_audio_pull_ms = 0u;
    ESP_LOGI("rx_trace",
             "state pair=%s bonded=%d gen=%u window=%d ready=%d session=%08lX safe=%d",
             rx_trace_pair_state_name(trace_pair_state), (int)trace_bonded,
             (unsigned)trace_generation, (int)trace_window, (int)trace_ready,
             (unsigned long)trace_session, (int)s_pair.safe_recovery);

    while (true) {
        uint32_t now = esp_log_timestamp();
        s_main_loop_count++;
        s_main_last_ms = now;
        s_main_phase = 1u;
        rx_usb_process();
        {
            bool usb_mounted = rx_usb_is_mounted();
            bool uac_streaming = rx_usb_is_audio_streaming();
            bool hid_ready = rx_usb_hid_ready();
            if (usb_mounted != last_usb_mounted ||
                uac_streaming != last_uac_streaming ||
                hid_ready != last_hid_ready) {
                last_usb_mounted = usb_mounted;
                last_uac_streaming = uac_streaming;
                last_hid_ready = hid_ready;
                rx_link_set_usb_state(&s_link, usb_mounted, false,
                                      uac_streaming, hid_ready);
                rx_link_set_pc_ready(&s_link, usb_mounted);
                ESP_LOGI("rx_usb",
                         "state mounted=%d uac=%d hid=%d",
                         (int)usb_mounted, (int)uac_streaming, (int)hid_ready);
            }
        }
        /* DWC2 ISO IN 停摆 / USB 整机掉线的软件自愈：连续 1.5s 无 ISO 传输
         * 或已挂载后掉线，则执行软重枚举（等效一次 USB 拔插，无需断电）。
         * 仅诊断计数与恢复条件，不改变 PTT/配对协议状态。 */
        {
            static bool ever_mounted = false;
            static uint32_t last_iso_xfer = 0u;
            static uint32_t last_iso_change_ms = 0u;
            static uint32_t lost_since_ms = 0u;
            if (last_usb_mounted) {
                ever_mounted = true;
            }
            uint32_t xfer_now = rx_usb_get_iso_xfer_count();
            if (xfer_now != last_iso_xfer) {
                last_iso_xfer = xfer_now;
                last_iso_change_ms = now;
                lost_since_ms = 0u;
            }
            if (last_iso_change_ms == 0u) {
                last_iso_change_ms = now;
            }
            bool need_recover = false;
            if (ever_mounted && last_uac_streaming &&
                (int32_t)(now - last_iso_change_ms) > 1500) {
                ESP_LOGW("rx_usb", "ISO stall >1500ms, soft reconnect");
                need_recover = true;
            }
            if (ever_mounted && !last_usb_mounted) {
                if (lost_since_ms == 0u) {
                    lost_since_ms = now;
                }
                if ((int32_t)(now - lost_since_ms) > 1500) {
                    ESP_LOGW("rx_usb", "USB lost, soft reconnect");
                    need_recover = true;
                }
            } else {
                lost_since_ms = 0u;
            }
            if (need_recover) {
                rx_usb_soft_reconnect();
                last_iso_change_ms = esp_log_timestamp();
                lost_since_ms = 0u;
            }
        }
        /* CRC-R3 第 3 条：SAFE_RECOVERY 期间停止一切配对、建链、Bond 事务与
         * 业务收发；peer 不切换。只保留 CDC（上位机需要用它读 STATS、发 PAIR）。 */
        if (s_pair.safe_recovery) {
            s_main_phase = 0u;
            vTaskDelay(RX_MAIN_TASK_DELAY_TICKS);
            continue;
        }
        /* 回调只投递；recv/send_done 全部在本任务串行消费，journal 写入不跨任务。 */
        s_main_phase = 2u;
        rx_process_espnow_events();
        s_main_phase = 3u;
#if CONFIG_APP_POC_DIAG
        uint32_t rollback_before = s_pair.rollback_count;
        uint32_t discard_before = s_pair.discard_count;
        uint64_t tick_t0_us = esp_timer_get_time();
#endif
        rx_link_tick_result_t tick = rx_link_tick(&s_link, now);
#if CONFIG_APP_POC_DIAG
        uint64_t tick_t1_us = esp_timer_get_time();
        if (s_pair.rollback_count != rollback_before) {
            poc_rx_on_rollback_timing(2, tick_t0_us, tick_t1_us, true);
        } else if (s_pair.discard_count != discard_before) {
            poc_rx_on_rollback_timing(4, tick_t0_us, tick_t1_us, true);
        }
#endif
        s_main_phase = 4u;

        /* PTT 音频供数：把空中 16kHz→48kHz 重采样后的数据按 USB 1ms 节奏
         * 写入 UAC1 ISO IN 环。主循环 10ms 一拍，一轮补齐经过的毫秒数（上限 10ms），
         * 长期平均速率与 48kHz 一致；非 PTT 或 UAC1 未 streaming 时不写。 */
        if (rx_audio_is_active(&s_audio) && rx_usb_is_audio_streaming()) {
            int32_t elapsed = (int32_t)(now - last_audio_pull_ms);
            uint32_t ms = (elapsed > 0) ? ((uint32_t)elapsed > 10u ? 10u
                                                                   : (uint32_t)elapsed)
                                        : 0u;
            if (ms > 0u) {
                int16_t out48k[10u * RX_AUDIO_USB_FRAME_SAMPLES];
                for (uint32_t i = 0u; i < ms; ++i) {
                    (void)rx_audio_pull(&s_audio,
                                        out48k + i * RX_AUDIO_USB_FRAME_SAMPLES,
                                        RX_AUDIO_USB_FRAME_SAMPLES);
                }
                (void)rx_usb_audio_write_48k(out48k,
                                             ms * RX_AUDIO_USB_FRAME_SAMPLES);
                last_audio_pull_ms = now;
            }
        } else {
            last_audio_pull_ms = now;
        }

        if (tick.advertise_requested) {
            ESP_LOGI("rx_trace",
                     "advertise tick sent=%d encode_fail=%d send_fail=%d seq=%lu pair_last=%lu link_last=%lu",
                     (int)tick.advertise_sent, (int)tick.advertise_encode_failed,
                     (int)tick.advertise_send_failed,
                     (unsigned long)s_pair.advertise_sequence,
                     (unsigned long)s_pair.last_advertise_ms,
                     (unsigned long)s_link.last_advertise_ms);
        }
        if (tick.link_lost || tick.ptt_watchdog_fired || tick.link_session_reset) {
            ESP_LOGW("rx_link", "lost=%d watchdog=%d session_reset=%d",
                     (int)tick.link_lost, (int)tick.ptt_watchdog_fired,
                     (int)tick.link_session_reset);
        }

        rx_pair_state_t current_pair_state = s_pair.state;
        bool current_bonded = rx_pair_is_bonded(&s_pair);
        uint32_t current_generation = rx_pair_bond_generation(&s_pair);
        bool current_window = rx_pair_window_is_open(&s_pair);
        bool current_ready = rx_link_is_ready(&s_link);
        uint32_t current_session = rx_link_session_id(&s_link);
        bool current_verified = s_pair.active.valid && s_pair.active.bond_verified;
        if (current_verified && !trace_verified) {
            /* R12 直接证据：只有当前 Bond 的首个合法业务包完整接受后才出现。 */
            ESP_LOGI("rx_link", "R12 VERIFIED gen=%u session=%08lX",
                     (unsigned)current_generation, (unsigned long)current_session);
        }
        trace_verified = current_verified;
        if (current_pair_state != trace_pair_state ||
            current_bonded != trace_bonded ||
            current_generation != trace_generation ||
            current_window != trace_window || current_ready != trace_ready ||
            current_session != trace_session) {
            ESP_LOGI("rx_trace",
                     "state %s->%s bonded=%d gen=%u window=%d ready=%d session=%08lX last_err=%u",
                     rx_trace_pair_state_name(trace_pair_state),
                     rx_trace_pair_state_name(current_pair_state),
                     (int)current_bonded, (unsigned)current_generation,
                     (int)current_window, (int)current_ready,
                     (unsigned long)current_session,
                     (unsigned)rx_pair_last_error(&s_pair));
            trace_pair_state = current_pair_state;
            trace_bonded = current_bonded;
            trace_generation = current_generation;
            trace_window = current_window;
            trace_ready = current_ready;
            trace_session = current_session;
        }
        if ((uint32_t)(now - last_trace_ms) >= 5000u) {
            rx_link_stats_t stats = rx_link_get_stats(&s_link);
            uint32_t tx_age = (current_ready && current_session != 0u)
                                  ? (uint32_t)(now - s_link.last_tx_packet_ms)
                                  : 0u;
            last_trace_ms = now;
            ESP_LOGI("rx_trace",
                     "snapshot pair=%s bonded=%d gen=%u window=%d ready=%d online=%d verified=%d session=%08lX req=%lu resp=%lu confirm=%lu link_req=%lu link_ack=%lu rx=%lu tx=%lu hb_tx=%lu hb_rx=%lu status_tx=%lu loss=%lu force_stop=%lu tx_age=%lu send_fail=%lu",
                     rx_trace_pair_state_name(s_pair.state),
                     (int)current_bonded, (unsigned)current_generation,
                     (int)current_window, (int)current_ready,
                     (int)rx_link_is_online(&s_link), (int)current_verified,
                     (unsigned long)current_session,
                     (unsigned long)s_pair.pair_request_count,
                     (unsigned long)s_pair.pair_response_count,
                     (unsigned long)s_pair.pair_confirm_count,
                     (unsigned long)stats.link_request_count,
                     (unsigned long)stats.link_ack_sent,
                     (unsigned long)stats.packets_received,
                     (unsigned long)stats.packets_sent,
                     (unsigned long)stats.heartbeat_sent,
                     (unsigned long)stats.heartbeat_received,
                     (unsigned long)stats.status_sent,
                     (unsigned long)stats.link_loss_fires,
                     (unsigned long)stats.force_stop_count,
                     (unsigned long)tx_age,
                     (unsigned long)stats.send_fail);
        }
        s_main_phase = 0u;
        vTaskDelay(RX_MAIN_TASK_DELAY_TICKS);
    }
}
