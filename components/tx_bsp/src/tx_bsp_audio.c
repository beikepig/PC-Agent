/*
 * TX-BSP-AUDIO 实现：ES7210 双通道 ADC + I2S 采集。
 *
 * 硬件事实（硬件 V1.13 §5.1/§6）：
 *   I2S_MCLK = GPIO2、I2S_LRCK = GPIO38、I2S_DIN = GPIO39(MIC_SD)、
 *   I2S_BCLK = GPIO48；I2S_DOUT = GPIO47（ES8311 未启用，不接）。
 *   ES7210 挂在共享 I2C 总线（SCL = GPIO10、SDA = GPIO11），地址 0x40。
 *
 * 时钟关系：Fs = 16 kHz，MCLK = 256×Fs = 4.096 MHz，BCLK = Fs×16×2 = 512 kHz。
 *
 * 文档缺口声明：ES7210 的寄存器级初始化序列在协议/详设/硬件三份文档中均未
 * 给出（低功耗 §10 亦未给掉电/低功耗寄存器）。下列寄存器序列按器件公开数据
 * 手册的通用上电流程编写，**未经实板校准**，首版必须通过 tx_bsp_audio_selftest()
 * 验证时钟关系后才允许启用 PTT。
 */

#include "tx_bsp_audio.h"

#include <string.h>

#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ES7210 寄存器地址（ES7210 Datasheet Rev2.1 / espressif-es7210 一致）。
 * 注意：SDP 接口在 0x11/0x12、HPF 在 0x20~0x23、模拟/MIC 在 0x40~0x4C，
 * 不可与 0x00~0x0A 的数字时钟寄存器混用地址段。 */
#define ES7210_REG_RESET 0x00u
#define ES7210_REG_CLOCK_OFF 0x01u
#define ES7210_REG_MAINCLK 0x02u
#define ES7210_REG_LRCK_DIVH 0x04u
#define ES7210_REG_LRCK_DIVL 0x05u
#define ES7210_REG_POWER_DOWN 0x06u
#define ES7210_REG_OSR 0x07u
#define ES7210_REG_MODE_CONFIG 0x08u
#define ES7210_REG_TIME_CONTROL0 0x09u
#define ES7210_REG_TIME_CONTROL1 0x0Au
#define ES7210_REG_SDP_INTERFACE1 0x11u
#define ES7210_REG_SDP_INTERFACE2 0x12u
#define ES7210_REG_ADC34_HPF2 0x20u
#define ES7210_REG_ADC34_HPF1 0x21u
#define ES7210_REG_ADC12_HPF1 0x22u
#define ES7210_REG_ADC12_HPF2 0x23u
#define ES7210_REG_ANALOG 0x40u
#define ES7210_REG_MIC12_BIAS 0x41u
#define ES7210_REG_MIC34_BIAS 0x42u
#define ES7210_REG_MIC1_GAIN 0x43u
#define ES7210_REG_MIC2_GAIN 0x44u
#define ES7210_REG_MIC3_GAIN 0x45u
#define ES7210_REG_MIC4_GAIN 0x46u
#define ES7210_REG_MIC1_POWER 0x47u
#define ES7210_REG_MIC2_POWER 0x48u
#define ES7210_REG_MIC3_POWER 0x49u
#define ES7210_REG_MIC4_POWER 0x4Au
#define ES7210_REG_MIC12_POWER 0x4Bu
#define ES7210_REG_MIC34_POWER 0x4Cu

/* 16 kHz / MCLK=4.096MHz (256Fs) 官方系数：
 * adc_div=0x01, dll_bypass=0x01, doubler=0x01, osr=0x20, lrck_div=0x0100。
 * MAINCLK[7]=dll_bypass, MAINCLK[6]=doubler, MAINCLK[3:0]=adc_div => 0xC1。 */
#define ES7210_MAINCLK_16K_256FS 0xC1u
#define ES7210_OSR_16K_256FS 0x20u
#define ES7210_LRCK_DIVH_16K_256FS 0x01u
#define ES7210_LRCK_DIVL_16K_256FS 0x00u
/* MIC1/MIC2 PGA 增益：低 4bit 每档 3dB，8 = 24dB；bit4 = 增益装载使能。 */
#define ES7210_MIC_GAIN_VALUE 0x08u

static i2c_master_dev_handle_t s_codec = NULL;
static i2s_chan_handle_t s_rx_chan = NULL;
static tx_bsp_audio_frame_cb_t s_frame_cb = NULL;
static void *s_frame_user = NULL;
static TaskHandle_t s_audio_task = NULL;
static volatile bool s_running = false;
static uint32_t s_frames = 0u;
static uint32_t s_dropped = 0u;

static const char *TAG = "tx_audio_bsp";

/* ---------------- ES7210 寄存器读写 ---------------- */

static esp_err_t es7210_write(uint8_t reg, uint8_t value)
{
    uint8_t buffer[2] = {reg, value};
    if (s_codec == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_transmit(s_codec, buffer, sizeof(buffer), 50);
}

static esp_err_t es7210_read(uint8_t reg, uint8_t *value)
{
    if (s_codec == NULL || value == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_transmit_receive(s_codec, &reg, 1, value, 1, 50);
}

typedef struct {
    uint8_t reg;
    uint8_t value;
    const char *name;
} es7210_reg_write_t;

static esp_err_t es7210_write_sequence(const es7210_reg_write_t *seq,
                                       size_t count)
{
    esp_err_t err;
    for (size_t i = 0; i < count; ++i) {
        err = es7210_write(seq[i].reg, seq[i].value);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ES7210 %s (0x%02X) write failed: %s",
                     seq[i].name, seq[i].reg, esp_err_to_name(err));
            return err;
        }
    }
    return ESP_OK;
}

static esp_err_t es7210_update(uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t current = 0u;
    esp_err_t err = es7210_read(reg, &current);
    if (err != ESP_OK) {
        return err;
    }
    return es7210_write(reg, (uint8_t)((current & (uint8_t)~mask) |
                                       (value & mask)));
}

/*
 * ES7210 配置为 I2S 从机、16-bit、双通道 MIC1/MIC2、16 kHz（MCLK=4.096MHz）。
 * 顺序与寄存器值取自 ES7210 官方驱动序列（espressif/es7210 与 ESPHome 一致）：
 * 复位 → 从机模式 → 模拟偏置/HPF → SDP 格式 → 时钟系数 → MIC1/2 增益/使能 → 上电。
 * 调用前 I2S 主机 MCLK/BCLK/LRCK 必须已启动，否则从机时钟域无法锁定。
 * 每一步都检查返回值，任何一步失败都中止并返回错误。
 */
static esp_err_t es7210_configure(void)
{
    esp_err_t err;
    static const es7210_reg_write_t reset_seq[] = {
        {ES7210_REG_RESET, 0xFFu, "reset"},
        {ES7210_REG_RESET, 0x32u, "release_reset"},
        {ES7210_REG_CLOCK_OFF, 0x3Fu, "clock_off_init"},
        {ES7210_REG_TIME_CONTROL0, 0x30u, "time_control0"},
        {ES7210_REG_TIME_CONTROL1, 0x30u, "time_control1"},
        {ES7210_REG_ADC12_HPF2, 0x2Au, "adc12_hpf2"},
        {ES7210_REG_ADC12_HPF1, 0x0Au, "adc12_hpf1"},
        {ES7210_REG_ADC34_HPF2, 0x0Au, "adc34_hpf2"},
        {ES7210_REG_ADC34_HPF1, 0x2Au, "adc34_hpf1"},
    };
    static const es7210_reg_write_t analog_seq[] = {
        {ES7210_REG_ANALOG, 0xC3u, "analog_power"},
        {ES7210_REG_MIC12_BIAS, 0x70u, "mic12_bias"},
        {ES7210_REG_MIC34_BIAS, 0x70u, "mic34_bias"},
        {ES7210_REG_SDP_INTERFACE1, 0x60u, "sdp_16bit"},
        {ES7210_REG_SDP_INTERFACE2, 0x00u, "sdp_sdout1"},
        {ES7210_REG_MAINCLK, ES7210_MAINCLK_16K_256FS, "mainclk"},
        {ES7210_REG_OSR, ES7210_OSR_16K_256FS, "osr"},
        {ES7210_REG_LRCK_DIVH, ES7210_LRCK_DIVH_16K_256FS, "lrck_h"},
        {ES7210_REG_LRCK_DIVL, ES7210_LRCK_DIVL_16K_256FS, "lrck_l"},
    };
    static const es7210_reg_write_t power_on_seq[] = {
        {ES7210_REG_MIC1_POWER, 0x08u, "mic1_power"},
        {ES7210_REG_MIC2_POWER, 0x08u, "mic2_power"},
        {ES7210_REG_MIC3_POWER, 0x08u, "mic3_power"},
        {ES7210_REG_MIC4_POWER, 0x08u, "mic4_power"},
        {ES7210_REG_POWER_DOWN, 0x04u, "dll_power_down"},
        {ES7210_REG_MIC12_POWER, 0x0Fu, "mic12_pga_power"},
        {ES7210_REG_MIC34_POWER, 0x0Fu, "mic34_pga_power"},
        {ES7210_REG_RESET, 0x71u, "enable_csm"},
        {ES7210_REG_RESET, 0x41u, "enable_device"},
    };

    err = es7210_write_sequence(reset_seq, sizeof(reset_seq) / sizeof(reset_seq[0]));
    if (err != ESP_OK) {
        return err;
    }
    /* bit0 = master/slave，清零为从机（I2S 时钟由 ESP32 提供）。 */
    err = es7210_update(ES7210_REG_MODE_CONFIG, 0x01u, 0x00u);
    if (err != ESP_OK) {
        return err;
    }
    err = es7210_write_sequence(analog_seq, sizeof(analog_seq) / sizeof(analog_seq[0]));
    if (err != ESP_OK) {
        return err;
    }

    /* MIC1 / MIC2 增益与时钟域使能：CLOCK_OFF 清 0x0B 打开 MCLK/ANA12/ADC12_MCLK，
     * MIC12_POWER 写 0x00 打开 MICBIAS12/ADC12/PGA12，然后装载 PGA 增益。 */
    err = es7210_update(ES7210_REG_MIC1_GAIN, 0x10u, 0x00u);
    if (err != ESP_OK) {
        return err;
    }
    err = es7210_update(ES7210_REG_MIC2_GAIN, 0x10u, 0x00u);
    if (err != ESP_OK) {
        return err;
    }
    err = es7210_write(ES7210_REG_MIC12_POWER, 0xFFu);
    if (err != ESP_OK) {
        return err;
    }
    err = es7210_write(ES7210_REG_MIC34_POWER, 0xFFu);
    if (err != ESP_OK) {
        return err;
    }
    struct {
        uint8_t gain_reg;
        const char *name;
    } mics[] = {
        {ES7210_REG_MIC1_GAIN, "mic1_gain"},
        {ES7210_REG_MIC2_GAIN, "mic2_gain"},
    };
    for (size_t i = 0; i < sizeof(mics) / sizeof(mics[0]); ++i) {
        err = es7210_update(ES7210_REG_CLOCK_OFF, 0x0Bu, 0x00u);
        if (err != ESP_OK) {
            return err;
        }
        err = es7210_write(ES7210_REG_MIC12_POWER, 0x00u);
        if (err != ESP_OK) {
            return err;
        }
        err = es7210_update(mics[i].gain_reg, 0x10u, 0x10u);
        if (err != ESP_OK) {
            return err;
        }
        err = es7210_update(mics[i].gain_reg, 0x0Fu, ES7210_MIC_GAIN_VALUE);
        if (err != ESP_OK) {
            return err;
        }
    }

    return es7210_write_sequence(power_on_seq,
                                 sizeof(power_on_seq) / sizeof(power_on_seq[0]));
}

/* ES7210 低功耗：先关全部 ADC 时钟域，再进 power down（Datasheet Note 4：
 * 在输入时钟仍有效时完成寄存器低功耗设置，之后才停 MCLK/BCLK/LRCK）。 */
static esp_err_t es7210_low_power(void)
{
    esp_err_t err = es7210_write(ES7210_REG_CLOCK_OFF, 0x3Fu);
    if (err != ESP_OK) {
        return err;
    }
    return es7210_write(ES7210_REG_POWER_DOWN, 0xFFu);
}

/* ---------------- I2S 采集任务 ----------------
 * DMA 完成回调只搬运固定双通道块并通知本任务，不做业务处理。
 * 这里用阻塞式 i2s_channel_read() 让 DMA 语义由驱动保证，
 * 任务优先级应设为「高」（详设 §7.1 audio_task）。 */
static void audio_task_entry(void *arg)
{
    int16_t frame[TX_BSP_AUDIO_FRAME_SAMPLES * TX_BSP_AUDIO_FRAME_CHANNELS];
    (void)arg;

    while (s_running) {
        size_t bytes_read = 0u;
        esp_err_t err = i2s_channel_read(s_rx_chan, frame, sizeof(frame),
                                         &bytes_read, 100);
        if (err != ESP_OK) {
            continue;
        }
        if (bytes_read != sizeof(frame)) {
            /* 非整帧：丢弃并计数，避免把半帧当成有效音频。 */
            s_dropped++;
            continue;
        }
        s_frames++;
        if (s_frame_cb != NULL) {
            s_frame_cb(frame, TX_BSP_AUDIO_FRAME_SAMPLES, s_frame_user);
        }
    }
    s_audio_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t tx_bsp_audio_init(void *i2c_bus)
{
    if (i2c_bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_codec != NULL) {
        return ESP_OK; /* 幂等 */
    }

    i2c_device_config_t codec_config;
    memset(&codec_config, 0, sizeof(codec_config));
    codec_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    codec_config.device_address = TX_I2C_ADDR_ES7210;
    codec_config.scl_speed_hz = TX_I2C_FREQ_HZ;
    esp_err_t err = i2c_master_bus_add_device((i2c_master_bus_handle_t)i2c_bus,
                                              &codec_config, &s_codec);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ES7210 add device failed: %s", esp_err_to_name(err));
        s_codec = NULL;
        return err;
    }
    return ESP_OK;
}

esp_err_t tx_bsp_audio_start(tx_bsp_audio_frame_cb_t callback, void *user)
{
    esp_err_t err;

    if (s_running) {
        return ESP_ERR_INVALID_STATE; /* 重复启动必须被拒绝，保证停止幂等 */
    }
    if (s_codec == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_frame_cb = callback;
    s_frame_user = user;

    /* ① 建立 I2S RX channel 并先开启 MCLK/BCLK/LRCK：
     * ES7210 是从机，配置时钟系数与 MIC 使能前必须有稳定的外部 MCLK，
     * 否则内部 DLL 无法锁定、ADC 一直输出全 0。 */
    i2s_chan_config_t chan_config =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_config.dma_desc_num = 8;
    /* dma_frame_num 的单位是 I2S 槽位帧（本例 1 帧 = 左右 2 槽 = 4 B），
     * 80 帧 = 5 ms = 320 B，与一次 i2s_channel_read() 的帧长一致。 */
    chan_config.dma_frame_num = TX_BSP_AUDIO_FRAME_SAMPLES;
    err = i2s_new_channel(&chan_config, NULL, &s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel failed: %s", esp_err_to_name(err));
        (void)es7210_low_power();
        return err;
    }

    /* ③ MCLK/BCLK/LRCK 配置：Fs = 16 kHz，MCLK = 256×Fs。 */
    i2s_std_config_t std_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(TX_AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = TX_GPIO_I2S_MCLK,
            .bclk = TX_GPIO_I2S_BCLK,
            .ws = TX_GPIO_I2S_LRCK,
            .dout = I2S_GPIO_UNUSED, /* 首版不播放，DOUT 不接 */
            .din = TX_GPIO_I2S_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    std_config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    err = i2s_channel_init_std_mode(s_rx_chan, &std_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s std init failed: %s", esp_err_to_name(err));
        (void)i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        (void)es7210_low_power();
        return err;
    }

    /* ④ 启动 DMA 与音频时钟。 */
    err = i2s_channel_enable(s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s enable failed: %s", esp_err_to_name(err));
        (void)i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        return err;
    }

    /* ⑤ 时钟稳定后再配置 ES7210（16kHz 从机、MIC1/MIC2、24dB）。 */
    err = es7210_configure();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ES7210 configure failed: %s", esp_err_to_name(err));
        (void)i2s_channel_disable(s_rx_chan);
        (void)i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        return err;
    }

    s_running = true;
    BaseType_t created = xTaskCreate(audio_task_entry, "audio_task", 4096, NULL,
                                     (UBaseType_t)10, &s_audio_task);
    if (created != pdPASS) {
        s_running = false;
        (void)i2s_channel_disable(s_rx_chan);
        (void)i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        (void)es7210_low_power();
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "audio started fs=%u mclk=%lu", (unsigned)TX_AUDIO_SAMPLE_RATE,
             (unsigned long)(TX_AUDIO_SAMPLE_RATE * 256u));
    return ESP_OK;
}

esp_err_t tx_bsp_audio_stop(void)
{
    if (!s_running && s_rx_chan == NULL) {
        return ESP_OK; /* 重复停止只执行一次硬件关闭 */
    }

    /* ③ 停 I2S DMA：先停任务，再停 channel。 */
    s_running = false;
    if (s_audio_task != NULL) {
        /* 等任务自行退出，避免在读 DMA 中途释放通道。 */
        for (int i = 0; i < 50 && s_audio_task != NULL; ++i) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    if (s_rx_chan != NULL) {
        (void)i2s_channel_disable(s_rx_chan);
    }

    /* ⑤ ES7210 低功耗。 */
    esp_err_t err = es7210_low_power();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ES7210 low power failed: %s", esp_err_to_name(err));
    }

    /* ⑥ 停 MCLK/BCLK/LRCK 与 I2S channel：删 channel 即释放时钟与 GPIO。 */
    if (s_rx_chan != NULL) {
        (void)i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
    }
    s_frame_cb = NULL;
    s_frame_user = NULL;
    ESP_LOGI(TAG, "audio stopped frames=%u dropped=%u", (unsigned)s_frames,
             (unsigned)s_dropped);
    return err;
}

void tx_bsp_audio_deinit(void)
{
    (void)tx_bsp_audio_stop();
    if (s_codec != NULL) {
        (void)i2c_master_bus_rm_device(s_codec);
        s_codec = NULL;
    }
}

bool tx_bsp_audio_selftest(uint32_t timeout_ms)
{
    /* 自检判据：在超时窗口内至少收到 20 帧（= 100 ms 音频），
     * 说明 LRCK/BCLK/MCLK 关系正确、DMA 在正常供数。
     * 时钟的**绝对**精度仍需示波器实测，本函数只能证明数据面在流动。 */
    uint32_t start = s_frames;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        if (s_frames - start >= 20u) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

void tx_bsp_audio_get_stats(uint32_t *frames, uint32_t *dropped)
{
    if (frames != NULL) {
        *frames = s_frames;
    }
    if (dropped != NULL) {
        *dropped = s_dropped;
    }
}
