#ifndef TX_AUDIO_H
#define TX_AUDIO_H

#include "tx_common.h"
#include "tx_link.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX-AUDIO：PTT 音频采集、单声道混合与帧打包（详设 §15.8，硬件 §5.1 / §6）。
 *
 * 纯 C，不含任何 ESP-IDF 头。ES7210 寄存器配置、I2S DMA、MCLK/BCLK/LRCK
 * 均由 glue（tx_bsp）负责；本模块只做数据面与状态机。
 *
 * 采集：ES7210 双通道同步 16 kHz / 16-bit，BCLK 512 kHz，MCLK = 256×Fs = 4.096 MHz，
 *   默认关闭两路 mic 偏置 / ADC / 时钟输出。
 *   DMA 完成回调只搬运固定双通道块并通知 audio_task，不做业务处理。
 * 混合：任务核对 mic_a / mic_b 槽位后
 *   mono = clamp((mic_a + mic_b) / 2, −32768, 32767)（32-bit 累加）。
 *   原始双通道 5 ms = 320 B → 混合后 160 B。
 *   PC 与 AI 不各自选择不同麦克风。
 * 打包：PC owner 每 5 ms 组成 80 samples / 160 B + 4 B 音频头 =
 *   严格 164 B 负载（payload_length == 164，整包 182 B），约 200 包/s；
 *   AI owner 累计 100 ms = 1600 samples / 3200 B。
 * 不逐音频帧刷新 LVGL，只发低频电平统计。
 *
 * 停止序列（详设 §15.8）：
 *   ① 禁止新 DMA 回调进业务队列 → ② 失效 session/stream →
 *   ③ 停 I2S DMA（保持 Codec 必需输出时钟）→ ④ 清空未发送 PCM →
 *   ⑤ ES7210 低功耗 → ⑥ 停 MCLK/BCLK/LRCK 与 I2S channel →
 *   ⑦ 释放 owner 与 Power lock → ⑧ 发布 AUDIO_STOPPED(reason)。
 *   重复停止只执行一次硬件关闭。
 *
 * 注意 bsp_audio_voice_close() 不保证停 I2S channel 与时钟，
 * 必须走 bsp_audio_deinit() 等价路径。
 *
 * PTT 音频看门狗 800 ms：链路 READY 但持续拿不到音频帧时强制停止。
 */

#define TX_AUDIO_RING_FRAMES 64u
#define TX_AUDIO_LEVEL_REPORT_MS 200u

typedef enum {
    TX_AUDIO_OWNER_NONE = 0,
    TX_AUDIO_OWNER_PC,
    TX_AUDIO_OWNER_AI,
} tx_audio_owner_t;

typedef enum {
    TX_AUDIO_STOP_NONE = 0,
    TX_AUDIO_STOP_USER_RELEASE,   /* ptt_stop：CRITICAL 优先级 */
    TX_AUDIO_STOP_LINK_LOST,
    TX_AUDIO_STOP_WATCHDOG,
    TX_AUDIO_STOP_SESSION_INVALID,
    TX_AUDIO_STOP_SLEEP,
    TX_AUDIO_STOP_ERROR,
} tx_audio_stop_reason_t;

typedef enum {
    TX_AUDIO_STATE_IDLE = 0,
    TX_AUDIO_STATE_STARTING,
    TX_AUDIO_STATE_RUNNING,
    TX_AUDIO_STATE_STOPPING,
    TX_AUDIO_STATE_ERROR,
} tx_audio_state_t;

typedef struct {
    tx_audio_state_t state;
    tx_audio_owner_t owner;
    tx_audio_stop_reason_t pending_stop_reason;

    /* 单声道 ring buffer，按帧存储（每帧 80 samples / 160 B） */
    uint8_t ring[TX_AUDIO_RING_FRAMES][TX_AUDIO_FRAME_BYTES];
    uint32_t ring_head;
    uint32_t ring_tail;
    uint32_t ring_count;

    /* stream / 序号 */
    uint32_t stream_id;
    uint32_t frames_sent;
    uint32_t frames_dropped;
    uint32_t ring_overflow_count;

    /* AI owner 累计缓冲 */
    uint8_t ai_chunk[TX_AUDIO_AI_CHUNK_BYTES];
    uint32_t ai_chunk_filled;

    /* 电平统计（低频上报，不逐帧刷新 UI） */
    int32_t peak_abs;
    int64_t sum_abs;
    uint32_t level_sample_count;
    uint32_t last_level_report_ms;
    uint16_t reported_level;

    /* 看门狗 */
    uint32_t last_frame_ms;
    /* 空中 5 ms 帧发送节拍基准：主循环实际 10 ms/拍，单拍可能要补发 2 帧，
     * 否则 5 ms 音频只发一半，RX 侧会 50% 欠载（5 ms 有声 / 5 ms 静音）。 */
    uint32_t last_send_ms;
    bool watchdog_armed;
    uint32_t watchdog_timeout_count;

    /* ptt_start 是否已被 RX ACCEPT（协议 §6.8 / §4.2）。
     * 未置位前**不得**发出任何 audio 实时帧。 */
    bool ptt_accepted;

    /* 幂等：重复停止只执行一次硬件关闭 */
    bool hw_stop_done;
    bool notify_stopped;

    /* 统计 */
    uint32_t start_count;
    uint32_t stop_count;
    uint32_t mix_count;
    int16_t mix_clip_high_count;
    int16_t mix_clip_low_count;
    uint16_t last_error;

    tx_hooks_t hooks;
} tx_audio_t;

void tx_audio_init(tx_audio_t *audio, const tx_hooks_t *hooks);

/*
 * PTT 按下：申请 owner，并向 RX 发出 ptt_start（协议 §6.8：**可靠请求**，
 * 负载 8 B，作用是「创建新 stream_id、关闭 AIR 门控并准备录音」）。
 * 若已有其他 owner 占用，返回 false（不抢占）。
 * 注：agent_air_error_t 无 BUSY / INTERNAL 枚举（那属于 agent_result_t），
 * 占用冲突暂记 AGENT_AIR_ERR_PROTOCOL_VALUE，待文档补专用错误码。
 *
 * ptt_start 发不出去（链路未 READY / 可靠序号耗尽 / outbox 满）时本次启动
 * 直接失败并回到 IDLE：RX 侧没有 stream，继续采集只会得到一串必然被丢弃的
 * audio 帧。
 *
 * 成功时把 start 事件交给 glue：glue 需要按顺序执行
 *   ES7210 上电 → I2S channel 建立 → MCLK/BCLK/LRCK 开启 → DMA 启动，
 * 本模块只置 STARTING，等 tx_audio_notify_hw_ready() 后进 RUNNING。
 * audio 帧要等 tx_audio_tick() 取到 ptt_start 的 ACCEPT 之后才发出。
 */
bool tx_audio_start(tx_audio_t *audio, tx_audio_owner_t owner, tx_link_t *link,
                    uint32_t now_ms, tx_outbox_t *outbox);

/* glue 完成硬件启动后回报。 */
void tx_audio_notify_hw_ready(tx_audio_t *audio, uint32_t now_ms);
void tx_audio_notify_hw_failed(tx_audio_t *audio, uint16_t error);

/*
 * DMA 回调搬运来的原始双通道块。samples_per_channel 必须 == 80（5 ms）。
 * interleaved 为 [L0,R0,L1,R1,...] 布局，共 320 B。
 * mic_a_is_left = true 表示槽位 A 在偶数下标；glue 必须核对实际槽位。
 * 返回写入 ring buffer 的帧数（0 或 1）。
 */
uint32_t tx_audio_feed_stereo(tx_audio_t *audio, const int16_t *interleaved,
                              uint32_t samples_per_channel, bool mic_a_is_left,
                              uint32_t now_ms);

/*
 * 周期推进：按 owner 组帧并写入 outbox。
 * PC owner：每帧 164 B 负载（4 B 音频头 + 160 B PCM），实时优先级，
 *   不占可靠窗口、不需要 ack。
 * AI owner：累计 100 ms = 3200 B 后一次性写出。
 * 同时处理 800 ms 音频看门狗与低频电平统计。
 */
void tx_audio_tick(tx_audio_t *audio, tx_link_t *link, uint32_t now_ms,
                   tx_outbox_t *outbox);

/*
 * 停止。按 §15.8 的八步序列推进；重复停止只执行一次硬件关闭。
 * ptt_stop 必须用 TX_PRIORITY_CRITICAL，可中止仍在等待的旧业务但不能删除自身。
 * 返回 true 表示本次调用触发了实际停止（首次），false 表示已在停止中或空闲。
 */
bool tx_audio_stop(tx_audio_t *audio, tx_audio_stop_reason_t reason,
                   tx_link_t *link, uint32_t now_ms, tx_outbox_t *outbox);

/* glue 完成硬件关闭（ES7210 低功耗 + 停时钟 + 停 I2S channel）后回报。 */
void tx_audio_notify_hw_stopped(tx_audio_t *audio, uint32_t now_ms);

/* 取走一次性 AUDIO_STOPPED 通知。 */
bool tx_audio_take_stopped_notify(tx_audio_t *audio,
                                  tx_audio_stop_reason_t *reason);

bool tx_audio_is_active(const tx_audio_t *audio);
tx_audio_owner_t tx_audio_owner(const tx_audio_t *audio);
uint16_t tx_audio_last_error(const tx_audio_t *audio);
uint16_t tx_audio_reported_level(const tx_audio_t *audio);

/* 休眠前调用：等价于 TX_AUDIO_STOP_SLEEP 并清空 ring buffer。 */
void tx_audio_prepare_sleep(tx_audio_t *audio, tx_link_t *link, uint32_t now_ms,
                            tx_outbox_t *outbox);

/* ---------------- 可独立测试的纯函数 ---------------- */

/*
 * mono = clamp((mic_a + mic_b) / 2, −32768, 32767)，32-bit 累加。
 * out 为 TX_AUDIO_FRAME_SAMPLES 个 int16；in 为交错双通道。
 * 返回被限幅的样本数（正数 = 上溢，负数 = 下溢，0 = 无限幅）。
 */
int32_t tx_audio_mix_mono(int16_t *out, const int16_t *interleaved,
                          uint32_t samples_per_channel, bool mic_a_is_left,
                          int32_t *peak_abs, int64_t *sum_abs);

/* 组 4 B 音频头 + 160 B PCM = 164 B 负载。返回负载长度，失败返回 0。 */
uint16_t tx_audio_build_payload(uint8_t *payload, uint16_t payload_capacity,
                                uint32_t stream_id, uint32_t frame_index,
                                uint16_t level, const int16_t *pcm,
                                uint32_t samples);

#ifdef __cplusplus
}
#endif

#endif /* TX_AUDIO_H */
