#ifndef RX_AUDIO_H
#define RX_AUDIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RX-AUDIO：接收音频流水线（详设 §5.5 / §15.23 / §16.22，协议 §6.12）。
 *
 * 本文件为纯 C，不依赖任何 ESP-IDF 头，可在主机测试与目标构建之间共享。
 *
 * 数据路径：
 *   空中 5ms 帧（80 samples @16kHz，payload_length 严格 164）
 *   → stream_id / sequence 校验（允许环绕，带符号差值比较）
 *   → 16kHz → 48kHz 重采样（整数 3 倍，线性插值，相位跨帧连续）
 *   → 短抖动环形缓冲（内部 SRAM，无动态分配）
 *   → USB 1ms 节奏取走 48 samples / 96 bytes
 *
 * 空闲、未建链或非当前 PTT stream 一律输出静音。
 */

/* 空中 5ms 帧的采样数（16kHz × 5ms） */
#define RX_AUDIO_FRAME_SAMPLES_16K 80u
/* 重采样后一帧的采样数（48kHz × 5ms） */
#define RX_AUDIO_FRAME_SAMPLES_48K 240u
/* USB 1ms 微帧的采样数（48kHz × 1ms） */
#define RX_AUDIO_USB_FRAME_SAMPLES 48u

/* 抖动缓冲容量：4 帧 = 20 ms，上限固定，不得无界增长 */
#define RX_AUDIO_JITTER_FRAMES 4u
#define RX_AUDIO_JITTER_CAPACITY (RX_AUDIO_JITTER_FRAMES * RX_AUDIO_FRAME_SAMPLES_48K)
/* 起播预缓冲：2 帧 = 10 ms，达到后才开始向 USB 供数 */
#define RX_AUDIO_PRIMING_FRAMES 2u

typedef enum {
    RX_AUDIO_OK = 0,
    RX_AUDIO_INACTIVE,       /* 未处于 PTT 会话，整帧丢弃 */
    RX_AUDIO_STREAM_MISMATCH, /* stream_id 与当前 PTT 会话不一致 */
    RX_AUDIO_LATE,           /* sequence 落后于已见最大值，迟到丢弃 */
    RX_AUDIO_INVALID,        /* 采样数不是 80，或指针为空 */
    RX_AUDIO_OVERRUN,        /* 抖动缓冲满，丢弃最旧帧后仍写入 */
} rx_audio_push_result_t;

typedef struct {
    uint32_t frames_received;      /* 通过 stream/sequence 校验并进入重采样的帧 */
    uint32_t late_dropped;         /* 迟到丢弃计数 */
    uint32_t stream_mismatch;      /* stream 不匹配丢弃计数 */
    uint32_t inactive_dropped;     /* 未激活时丢弃计数 */
    uint32_t invalid_dropped;      /* 长度/参数非法丢弃计数 */
    uint32_t sequence_gap;         /* 检测到的序号跳变次数（非 +1） */
    uint32_t overrun_dropped;      /* 抖动缓冲溢出丢弃的最旧帧数 */
    uint32_t underrun;             /* USB 取数时缓冲为空、补静音的次数 */
    uint32_t usb_frames;           /* 成功供出的 1ms USB 微帧数 */
    uint32_t resample_reset;       /* 重采样状态复位次数（PTT 启停） */
} rx_audio_stats_t;

typedef struct {
    bool active;
    uint32_t stream_id;
    /* sequence 采用带符号差值比较，允许环绕；have_sequence 为 false 时接受任意值 */
    bool have_sequence;
    uint32_t last_sequence;

    /* 48kHz 环形缓冲 */
    int16_t buffer[RX_AUDIO_JITTER_CAPACITY];
    uint16_t read_index;
    uint16_t write_index;
    uint16_t count;
    bool primed;

    /* 线性插值重采样状态：上一帧最后两个 16k 采样与相位累加器 */
    int16_t prev_sample;
    int16_t last_sample;
    uint32_t phase_num;   /* 相位分子，范围 [0, 3) × 65536 定点 */
    bool have_prev;

    rx_audio_stats_t stats;
} rx_audio_t;

void rx_audio_init(rx_audio_t *audio);

/* PTT 会话开始：复位缓冲、重采样状态与序号跟踪，绑定 stream_id。 */
void rx_audio_start(rx_audio_t *audio, uint32_t stream_id);

/* PTT 会话结束或强制停止：立即清空缓冲并停止供数（此后 pull 全静音）。 */
void rx_audio_stop(rx_audio_t *audio);

bool rx_audio_is_active(const rx_audio_t *audio);

/*
 * 写入一个空中 5ms 帧。samples 必须为 RX_AUDIO_FRAME_SAMPLES_16K。
 * 返回值只用于统计与日志，调用方不得因非 OK 而中断链路。
 */
rx_audio_push_result_t rx_audio_push(rx_audio_t *audio,
                                     uint32_t stream_id,
                                     uint32_t sequence,
                                     const int16_t *samples16k,
                                     size_t sample_count);

/*
 * 按 USB 1ms 节奏取走 samples 个 48kHz 采样（通常 48）。
 * 缓冲不足部分补 0（静音）并累加 underrun；未激活时全部补 0。
 * 返回实际从缓冲取出的采样数（<= sample_count）。
 */
size_t rx_audio_pull(rx_audio_t *audio, int16_t *out48k, size_t sample_count);

/* 当前缓冲中的 48kHz 采样数。 */
uint16_t rx_audio_buffered_samples(const rx_audio_t *audio);

rx_audio_stats_t rx_audio_get_stats(const rx_audio_t *audio);

#ifdef __cplusplus
}
#endif

#endif
