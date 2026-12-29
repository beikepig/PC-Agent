#include "rx_audio.h"

#include <string.h>

/*
 * RX-AUDIO 实现（详设 §5.5 / §15.23 / §16.22，协议 §6.12 / §4.2）。
 *
 * 本文件是纯 C，不包含任何 ESP-IDF 头，因此可以同时在目标构建与主机测试中编译。
 * 热路径（push/pull）不做任何动态内存分配，全部状态都在 rx_audio_t 内。
 */

/*
 * 定点相位约定：1 个 16k 采样 = 3 × 65536 相位单位（协议 §6.12 的标称 1:3）。
 * phase_num ∈ [0, 196608)，每输出 1 个 48k 采样固定推进 65536（= 1/3 个 16k 采样），
 * 溢出 196608 时相位回绕并把输入游标推进 1 个 16k 采样。
 * 一帧固定输出 240 个采样、消耗 80 个输入采样，240 × 65536 = 80 × 196608，
 * 因此相位在帧边界处自然闭合，phase_num 原样带到下一帧即实现“相位跨帧连续”。
 */
#define RX_AUDIO_PHASE_STEP 65536u
#define RX_AUDIO_PHASE_ONE_SAMPLE (3u * RX_AUDIO_PHASE_STEP)

/* 线性插值使用的历史深度：上一帧最后两个 16k 采样（prev_sample / last_sample）。 */
#define RX_AUDIO_HISTORY_SAMPLES 2

/* 起播预缓冲门限（采样数）：2 帧 = 10 ms。 */
#define RX_AUDIO_PRIMING_SAMPLES                                               \
    (RX_AUDIO_PRIMING_FRAMES * RX_AUDIO_FRAME_SAMPLES_48K)

/* 48kHz 环形缓冲：清空索引，并把缓冲体一并置零（详设 §15.23“默认全部填充静音”）。 */
static void ring_reset(rx_audio_t *audio)
{
    memset(audio->buffer, 0, sizeof(audio->buffer));
    audio->read_index = 0;
    audio->write_index = 0;
    audio->count = 0;
    audio->primed = false;
}

/*
 * 丢弃最旧的一帧（240 个 48k 采样）并计数。
 * 详设 §5.5：“迟到帧直接丢弃，不能通过不断扩大缓冲追赶”；
 * 缓冲上限固定为 RX_AUDIO_JITTER_FRAMES 帧，溢出时按帧粒度淘汰最旧数据（§15.23.6）。
 */
static void drop_oldest_frame(rx_audio_t *audio)
{
    uint16_t drop = (audio->count >= RX_AUDIO_FRAME_SAMPLES_48K)
                        ? (uint16_t)RX_AUDIO_FRAME_SAMPLES_48K
                        : audio->count;

    if (drop == 0u) {
        return;
    }
    audio->read_index =
        (uint16_t)((audio->read_index + drop) % RX_AUDIO_JITTER_CAPACITY);
    audio->count = (uint16_t)(audio->count - drop);
    audio->stats.overrun_dropped++;
}

static void ring_write(rx_audio_t *audio, const int16_t *samples, size_t count)
{
    size_t first = (size_t)RX_AUDIO_JITTER_CAPACITY - audio->write_index;

    if (first > count) {
        first = count;
    }
    memcpy(&audio->buffer[audio->write_index], samples, first * sizeof(int16_t));
    if (count > first) {
        memcpy(&audio->buffer[0], samples + first,
               (count - first) * sizeof(int16_t));
    }
    audio->write_index =
        (uint16_t)(((uint32_t)audio->write_index + (uint32_t)count) %
                   RX_AUDIO_JITTER_CAPACITY);
    audio->count = (uint16_t)(audio->count + (uint16_t)count);
}

static void ring_read(rx_audio_t *audio, int16_t *out, size_t count)
{
    size_t first = (size_t)RX_AUDIO_JITTER_CAPACITY - audio->read_index;

    if (first > count) {
        first = count;
    }
    memcpy(out, &audio->buffer[audio->read_index], first * sizeof(int16_t));
    if (count > first) {
        memcpy(out + first, &audio->buffer[0],
               (count - first) * sizeof(int16_t));
    }
    audio->read_index =
        (uint16_t)(((uint32_t)audio->read_index + (uint32_t)count) %
                   RX_AUDIO_JITTER_CAPACITY);
    audio->count = (uint16_t)(audio->count - (uint16_t)count);
}

/*
 * 取扩展输入序列中的一个采样：offset = -2 / -1 命中上一帧保留的历史，
 * 0..79 命中当前帧。这样帧边界的插值点永远有两个真实采样可用，
 * 不需要预知下一帧（零延迟前瞻），也不会跨帧产生台阶。
 */
static int32_t history_sample(const rx_audio_t *audio, const int16_t *frame16k,
                              int offset)
{
    if (offset == -RX_AUDIO_HISTORY_SAMPLES) {
        return (int32_t)audio->prev_sample;
    }
    if (offset == -1) {
        return (int32_t)audio->last_sample;
    }
    return (int32_t)frame16k[offset];
}

/*
 * 16kHz → 48kHz 线性插值重采样，结果直接写入抖动缓冲。
 *
 * 输入游标从 -RX_AUDIO_HISTORY_SAMPLES 起步、相位沿用 audio->phase_num，
 * 因此第 k 个输出对应输入位置 -2 + k/3（相对本帧首采样），最后一个输出落在
 * 位置 77 + 2/3；下一帧从位置 78 继续，步长严格 1/3，跨帧相位连续无跳变。
 * 帧尾把本帧最后两个采样存入 prev_sample / last_sample 供下一帧插值使用。
 */
static void resample_into_ring(rx_audio_t *audio, const int16_t *frame16k)
{
    int16_t up[RX_AUDIO_FRAME_SAMPLES_48K];
    uint32_t phase = audio->phase_num;
    int index = -RX_AUDIO_HISTORY_SAMPLES;
    size_t k;

    if (!audio->have_prev) {
        /* 会话首帧没有历史：按详设 §5.5“重采样状态在 PTT 开始/停止时复位”，
         * 用首采样填充历史，等价于起播前信号恒定，不会引入跨会话残留。 */
        audio->prev_sample = frame16k[0];
        audio->last_sample = frame16k[0];
        audio->have_prev = true;
    }

    for (k = 0; k < RX_AUDIO_FRAME_SAMPLES_48K; ++k) {
        int32_t low = history_sample(audio, frame16k, index);
        int32_t high = history_sample(audio, frame16k, index + 1);

        /* low + (high - low) × phase / 196608；phase < 196608 保证结果落在
         * [low, high] 区间内，不需要额外限幅。用 64 位中间量避免溢出。 */
        up[k] = (int16_t)(low + (int32_t)(((int64_t)(high - low) *
                                            (int64_t)phase) /
                                           (int64_t)RX_AUDIO_PHASE_ONE_SAMPLE));

        phase += RX_AUDIO_PHASE_STEP;
        if (phase >= RX_AUDIO_PHASE_ONE_SAMPLE) {
            phase -= RX_AUDIO_PHASE_ONE_SAMPLE;
            index++;
        }
    }

    /* 相位跨帧连续：不在帧边界强制归零，残差留给下一帧（§15.23.4 跨块状态）。 */
    audio->phase_num = phase;
    audio->prev_sample = frame16k[RX_AUDIO_FRAME_SAMPLES_16K - 2];
    audio->last_sample = frame16k[RX_AUDIO_FRAME_SAMPLES_16K - 1];

    ring_write(audio, up, RX_AUDIO_FRAME_SAMPLES_48K);
}

/* PTT 启停共用：复位重采样状态并计数（详设 §5.5 / §16.22“重置跨块状态，不跨 PTT 保留”）。 */
static void reset_resampler(rx_audio_t *audio)
{
    audio->prev_sample = 0;
    audio->last_sample = 0;
    audio->phase_num = 0;
    audio->have_prev = false;
    audio->stats.resample_reset++;
}

/* 复位空中序号基线：协议 §6.12“max_seen 在每次 ptt_start 被接受时重置”。 */
static void reset_sequence(rx_audio_t *audio)
{
    audio->have_sequence = false;
    audio->last_sequence = 0;
}

void rx_audio_init(rx_audio_t *audio)
{
    if (audio == NULL) {
        return;
    }
    memset(audio, 0, sizeof(*audio));
    ring_reset(audio);
}

void rx_audio_start(rx_audio_t *audio, uint32_t stream_id)
{
    if (audio == NULL) {
        return;
    }
    /*
     * 统计计数器跨会话累计（否则 resample_reset 无法表达“PTT 启停次数”），
     * 与 rx_hid_force_stop 保留 dropped 统计的做法一致；会话状态全部复位。
     */
    audio->active = true;
    audio->stream_id = stream_id;
    reset_sequence(audio);
    ring_reset(audio);
    reset_resampler(audio);
}

void rx_audio_stop(rx_audio_t *audio)
{
    if (audio == NULL) {
        return;
    }
    /* 详设 §15.23“停止与异常”：禁止新帧、清空队列、重置重采样，之后全静音。 */
    audio->active = false;
    audio->stream_id = 0;
    reset_sequence(audio);
    ring_reset(audio);
    reset_resampler(audio);
}

bool rx_audio_is_active(const rx_audio_t *audio)
{
    return (audio != NULL) && audio->active;
}

rx_audio_push_result_t rx_audio_push(rx_audio_t *audio,
                                     uint32_t stream_id,
                                     uint32_t sequence,
                                     const int16_t *samples16k,
                                     size_t sample_count)
{
    bool overrun = false;

    if (audio == NULL) {
        return RX_AUDIO_INVALID;
    }
    /*
     * 长度门：协议 §6.12 规定 audio 的 payload_length 严格等于 164
     * （4 B 头 + 160 B PCM），等价于 80 个 16k 采样；不等长一律整帧丢弃（§15.23.1）。
     */
    if (samples16k == NULL || sample_count != RX_AUDIO_FRAME_SAMPLES_16K) {
        audio->stats.invalid_dropped++;
        return RX_AUDIO_INVALID;
    }
    if (!audio->active) {
        audio->stats.inactive_dropped++;
        return RX_AUDIO_INACTIVE;
    }
    if (stream_id != audio->stream_id) {
        /* 详设 §5.5：非当前 PTT stream 一律丢弃并输出静音。 */
        audio->stats.stream_mismatch++;
        return RX_AUDIO_STREAM_MISMATCH;
    }

    /*
     * 序号校验：协议 §4.2 / §6.12 要求 audio 实时序号允许环绕，
     * 必须用带符号差值 (int32_t)(seq - max_seen) 判新旧，禁止无符号比较。
     * 差值 <= 0 同时覆盖迟到帧与重复帧，一律丢弃并计入 late_dropped；
     * 差值 > 1 记为一次序号跳变。缺口不插入额外采样：本实现让下一帧的插值
     * 历史直接落在最后一个成功接收帧的尾采样上（§15.23.3 的“插值隐藏”），
     * 从而在保持严格 1:3 节奏与 20 ms 缓冲上限的前提下桥接缺口。
     */
    if (audio->have_sequence) {
        int32_t delta = (int32_t)(sequence - audio->last_sequence);

        if (delta <= 0) {
            audio->stats.late_dropped++;
            return RX_AUDIO_LATE;
        }
        if (delta > 1) {
            audio->stats.sequence_gap++;
        }
    }
    audio->last_sequence = sequence;
    audio->have_sequence = true;
    audio->stats.frames_received++;

    /* 缓冲上限固定 4 帧：满时按帧淘汰最旧数据，绝不扩大缓冲追赶（§15.23.6）。 */
    while (audio->count + RX_AUDIO_FRAME_SAMPLES_48K > RX_AUDIO_JITTER_CAPACITY) {
        drop_oldest_frame(audio);
        overrun = true;
    }

    resample_into_ring(audio, samples16k);

    /* 起播预缓冲：累计到 2 帧（10 ms）后才开始向 USB 供数（§16.22“有足够有效数据”）。 */
    if (!audio->primed && audio->count >= RX_AUDIO_PRIMING_SAMPLES) {
        audio->primed = true;
    }
    return overrun ? RX_AUDIO_OVERRUN : RX_AUDIO_OK;
}

size_t rx_audio_pull(rx_audio_t *audio, int16_t *out48k, size_t sample_count)
{
    size_t taken;

    if (audio == NULL || out48k == NULL || sample_count == 0u) {
        return 0;
    }

    /*
     * 未激活或起播预缓冲未满：全部补静音且不累加 underrun。
     * 依据详设 §15.23.5“无数据则静音”与 §16.22 的 else 分支
     * “非 PTT / 数据不足 / stream 失效 → 静音 96 bytes”：起播阶段的静音是设计行为，
     * 不是缓冲事故，只有已开始供数后再缺数据才计 underrun。
     */
    if (!audio->active || !audio->primed) {
        memset(out48k, 0, sample_count * sizeof(int16_t));
        return 0;
    }

    taken = ((size_t)audio->count < sample_count) ? (size_t)audio->count
                                                  : sample_count;
    if (taken > 0u) {
        ring_read(audio, out48k, taken);
    }
    if (taken < sample_count) {
        /* 已 primed 却取不满：真实欠载，补静音并计数（§15.23.6）。 */
        memset(out48k + taken, 0, (sample_count - taken) * sizeof(int16_t));
        audio->stats.underrun++;
    } else {
        audio->stats.usb_frames++;
    }
    return taken;
}

uint16_t rx_audio_buffered_samples(const rx_audio_t *audio)
{
    return (audio != NULL) ? audio->count : 0u;
}

rx_audio_stats_t rx_audio_get_stats(const rx_audio_t *audio)
{
    rx_audio_stats_t stats;

    memset(&stats, 0, sizeof(stats));
    if (audio != NULL) {
        stats = audio->stats;
    }
    return stats;
}
