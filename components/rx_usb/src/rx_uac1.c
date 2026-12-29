#include "rx_uac1_internal.h"

#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"
#include "rx_usb_descriptors.h"
#include "sdkconfig.h"
#include "usb_device_uac.h"

/* 本文件把既有 48 kHz mono PCM16 音频环缓桥接到乐鑫官方
 * espressif/usb_device_uac 组件的 uac_input_cb_t。音频类协议、描述符与
 * ISO IN 端点状态机全部由 TinyUSB audio class + 官方组件负责，不再注册
 * 手写 usbd_class_driver_t，避免自定义 ISO IN 重排破坏 ESP32-S3 DWC2。 */

static const char *TAG = "uac_adapter";

#define RX_UAC1_EP_IN 0x81u
#define RX_UAC1_RING_SAMPLES 4800u
#define RX_UAC1_STREAM_TIMEOUT_TICKS pdMS_TO_TICKS(60u)

static int16_t s_audio_ring[RX_UAC1_RING_SAMPLES];
static uint16_t s_audio_read;
static uint16_t s_audio_write;
static uint16_t s_audio_count;
static bool s_audio_active;
static uint32_t s_audio_underruns;
static uint32_t s_audio_overflows;
static portMUX_TYPE s_audio_mux = portMUX_INITIALIZER_UNLOCKED;

static bool s_streaming;
static TickType_t s_last_input_tick;
static uint32_t s_input_cb_count;
static uint32_t s_alt1_count;
static uint32_t s_xfer_fail;
static uint8_t s_last_queue_result;

static void write_le32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

void rx_uac1_audio_clear(void)
{
    portENTER_CRITICAL(&s_audio_mux);
    s_audio_read = 0;
    s_audio_write = 0;
    s_audio_count = 0;
    portEXIT_CRITICAL(&s_audio_mux);
}

void rx_uac1_audio_set_active(bool active)
{
    portENTER_CRITICAL(&s_audio_mux);
    s_audio_active = active;
    s_audio_read = 0;
    s_audio_write = 0;
    s_audio_count = 0;
    portEXIT_CRITICAL(&s_audio_mux);
}

/* 官方组件仅在 mic_active（AS alt != 0）时调用 input_cb；因此以最近一次
 * input_cb 的时间戳判断流是否仍处于打开状态，alt=0 后 60 ms 内自动转 false。 */
bool rx_uac1_audio_is_streaming(void)
{
    return s_streaming &&
           ((int32_t)(xTaskGetTickCount() - s_last_input_tick) <
            RX_UAC1_STREAM_TIMEOUT_TICKS);
}

size_t rx_uac1_audio_write(const int16_t *samples, size_t sample_count)
{
    if (samples == NULL || sample_count == 0) {
        return 0;
    }

    portENTER_CRITICAL(&s_audio_mux);
    if (!s_audio_active) {
        portEXIT_CRITICAL(&s_audio_mux);
        return 0;
    }
    for (size_t i = 0; i < sample_count; i++) {
        if (s_audio_count == RX_UAC1_RING_SAMPLES) {
            s_audio_read = (uint16_t)((s_audio_read + 1) % RX_UAC1_RING_SAMPLES);
            s_audio_count--;
            s_audio_overflows++;
        }
        s_audio_ring[s_audio_write] = samples[i];
        s_audio_write = (uint16_t)((s_audio_write + 1) % RX_UAC1_RING_SAMPLES);
        s_audio_count++;
    }
    portEXIT_CRITICAL(&s_audio_mux);
    return sample_count;
}

void rx_uac1_audio_get_stats(uint32_t *underruns, uint32_t *overflows)
{
    portENTER_CRITICAL(&s_audio_mux);
    *underruns = s_audio_underruns;
    *overflows = s_audio_overflows;
    portEXIT_CRITICAL(&s_audio_mux);
}

void rx_uac1_get_debug(uint8_t out[16])
{
    memset(out, 0, 16);
    bool active = rx_uac1_audio_is_streaming();
    out[0] = active ? 1u : 0u;
    out[1] = active ? RX_UAC1_EP_IN : 0u;
    out[2] = s_last_queue_result;
    out[3] = active ? 0x0Bu : 0u; /* SET_INTERFACE */
    write_le32(out + 4, s_input_cb_count);
    write_le32(out + 8, s_alt1_count);
    write_le32(out + 12, s_input_cb_count);
}

/* 供 app_main 的 1.5 s ISO 停摆看门狗使用；官方组件每 MIC_INTERVAL_MS
 * 调用一次 input_cb，以此作为音频链路持续供数的心跳。 */
uint32_t rx_uac1_get_xfer_count(void)
{
    return s_input_cb_count;
}

uint32_t rx_uac1_get_xfer_fail_count(void)
{
    return s_xfer_fail;
}

uint32_t rx_uac1_get_rearm_count(void)
{
    return 0u;
}

/* 官方组件自行管理 ISO IN 端点，任务级补挂已不再需要。 */
void rx_uac1_maintain(uint8_t rhport)
{
    (void)rhport;
}

static esp_err_t rx_uac1_input_cb(uint8_t *buf, size_t len, size_t *bytes_read,
                                  void *cb_ctx)
{
    (void)cb_ctx;
    if (buf == NULL || bytes_read == NULL) {
        s_xfer_fail++;
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_streaming) {
        s_alt1_count++;
        s_last_queue_result = 1u;
        s_last_input_tick = xTaskGetTickCount();
        s_streaming = true;
    } else {
        s_last_input_tick = xTaskGetTickCount();
    }
    s_input_cb_count++;

    size_t samples = len / 2u;
    portENTER_CRITICAL(&s_audio_mux);
    for (size_t i = 0; i < samples; i++) {
        int16_t value = 0;
        if (s_audio_active && s_audio_count > 0) {
            value = s_audio_ring[s_audio_read];
            s_audio_read = (uint16_t)((s_audio_read + 1) % RX_UAC1_RING_SAMPLES);
            s_audio_count--;
        } else if (s_audio_active) {
            s_audio_underruns++;
        }
        buf[i * 2u] = (uint8_t)value;
        buf[i * 2u + 1u] = (uint8_t)((uint16_t)value >> 8);
    }
    portEXIT_CRITICAL(&s_audio_mux);

    *bytes_read = samples * 2u;
    return ESP_OK;
}

esp_err_t rx_uac1_adapter_init(void)
{
    uac_device_config_t config = {
        .skip_tinyusb_init = true,
        .output_cb = NULL,
        .input_cb = rx_uac1_input_cb,
        .set_mute_cb = NULL,
        .set_volume_cb = NULL,
        .cb_ctx = NULL,
#if CONFIG_USB_DEVICE_UAC_AS_PART
        .spk_itf_num = -1,
        .mic_itf_num = 1,
#endif
    };
    esp_err_t err = uac_device_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uac_device_init failed: %s", esp_err_to_name(err));
    }
    return err;
}
