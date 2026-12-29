/*
 * TX-BSP-AUDIO：ES7210 双通道 ADC + I2S 采集的硬件接入层。
 *
 * 对应详设 V2.7 §15.8、硬件 V1.13 §5.1/§6：
 *   ES7210 双通道同步 16 kHz / 16-bit，BCLK 512 kHz，MCLK = 256×Fs = 4.096 MHz。
 *   原始双通道 5 ms = 80 samples × 2 ch × 2 B = 320 B；
 *   混合后 160 B，由 tx_audio.c 的 tx_audio_mix_mono() 完成。
 *
 * 本层只做硬件动作，不做业务判定。DMA 完成回调只搬运固定双通道块并
 * 通知 audio_task，不做业务处理（详设 §7.1 的实时性要求）。
 *
 * 重要限制（必须在文档与日志里保持可见）：
 *   ES7210 的寄存器级初始化序列在三份设计文档中均未给出，这里按器件公开
 *   数据手册的通用上电序列实现，**未经实板示波器/逻辑分析仪校准**。
 *   首次上电必须用 tx_bsp_audio_selftest() 验证 LRCK = 16 kHz、
 *   BCLK = 512 kHz、MCLK = 4.096 MHz 三个时钟关系，否则不得启用 PTT。
 */

#ifndef TX_BSP_AUDIO_H
#define TX_BSP_AUDIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "tx_board.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 每帧 5 ms、每通道 80 samples、双通道交错，共 160 个 int16 = 320 B。
 * I2S 配置为 16-bit STEREO（2 槽），与 tx_common.h 的
 * TX_AUDIO_ES7210_CHANNELS=2 / TX_AUDIO_RAW_FRAME_BYTES=320 保持一致。
 * 不得使用 TX_AUDIO_CHANNELS(=1，单声道混合输出通道数) 作为 DMA 原始帧槽位数，
 * 否则 i2s_channel_read 只读 160 B（2.5 ms），而回调按 320 B 读取会越界并把
 * 栈垃圾混入音频，同时采集速率翻倍。 */
#define TX_BSP_AUDIO_FRAME_SAMPLES TX_AUDIO_FRAME_SAMPLES
#define TX_BSP_AUDIO_FRAME_CHANNELS 2u
#define TX_BSP_AUDIO_FRAME_BYTES \
    (TX_BSP_AUDIO_FRAME_SAMPLES * TX_BSP_AUDIO_FRAME_CHANNELS * sizeof(int16_t))

/* I2S 接收回调：把一整帧双通道原始数据交给调用方。
 * 在 audio_task 上下文执行（由 rx_callback 仅做队列搬运），不得阻塞。 */
typedef void (*tx_bsp_audio_frame_cb_t)(const int16_t *interleaved,
                                        uint32_t samples_per_channel,
                                        void *user);

/* 初始化 I2C 侧的 ES7210 与 I2S 外设，但不启动 DMA。
 * i2c_bus 由主程序建立（新版 i2c_master 总线句柄）。 */
esp_err_t tx_bsp_audio_init(void *i2c_bus);

/* 启动采集：ES7210 上电 → I2S channel 建立 → MCLK/BCLK/LRCK 开启 → DMA 启动。 */
esp_err_t tx_bsp_audio_start(tx_bsp_audio_frame_cb_t callback, void *user);

/*
 * 停止采集，严格按详设 §15.8 的八步序列中属于硬件的三步：
 *   ③ 停 I2S DMA（保持 Codec 必需输出时钟）
 *   ⑤ ES7210 低功耗
 *   ⑥ 停 MCLK/BCLK/LRCK 与 I2S channel
 * 注意：不能只停 DMA 或只调「voice_close」等价物，必须连 channel 与时钟一起停。
 */
esp_err_t tx_bsp_audio_stop(void);

/* 反初始化：释放 I2S channel 与 ES7210 设备句柄。 */
void tx_bsp_audio_deinit(void);

/* 时钟与数据面自检：返回 true 表示 I2S 已在预期速率下收到数据。
 * 用于首次上电的 POC 验证，不能在未通过时启用 PTT。 */
bool tx_bsp_audio_selftest(uint32_t timeout_ms);

/* 统计：收到的帧数与丢弃数，供 CDC/日志上报。 */
void tx_bsp_audio_get_stats(uint32_t *frames, uint32_t *dropped);

#ifdef __cplusplus
}
#endif

#endif /* TX_BSP_AUDIO_H */
