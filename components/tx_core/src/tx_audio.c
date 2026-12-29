/*
 * TX-AUDIO 实现：PTT 音频采集数据面、双通道混合、帧打包与停止序列
 * （详设 V2.7 §15.8，硬件 V1.13 §5.1/§6）。
 *
 * 纯 C，不含任何 ESP-IDF 头。ES7210 寄存器、I2S channel、MCLK/BCLK/LRCK、
 * DMA 启停全部由 glue（tx_bsp）执行，本模块只做数据面与状态机。
 */

#include "tx_audio.h"

#include <string.h>

/* 单声道混合：mono = clamp((mic_a + mic_b) / 2, −32768, 32767)。
 *
 * 除法舍入选择算术右移（sum >> 1），即向下取整。理由：右移在负数上行为确定
 * （GCC/Clang 均为算术右移），而 C 的整数除法是向零截断，二者在奇数负和时
 * 相差 1。向下取整对正负半轴完全对称，不会出现向零截断造成的直流偏置。
 * 因为 sum 已先除以 2，(mic_a + mic_b) / 2 的取值范围恰为 [−32768, 32767]，
 * 理论上不会溢出；限幅分支保留作为防御，正常情况下返回 0。
 */
int32_t tx_audio_mix_mono(int16_t *out, const int16_t *interleaved,
                          uint32_t samples_per_channel, bool mic_a_is_left,
                          int32_t *peak_abs, int64_t *sum_abs)
{
    int32_t clipped = 0;
    int32_t peak = 0;
    int64_t total = 0;
    uint32_t stride_a = mic_a_is_left ? 0u : 1u;
    uint32_t stride_b = mic_a_is_left ? 1u : 0u;

    if (out == NULL || interleaved == NULL ||
        samples_per_channel != TX_AUDIO_FRAME_SAMPLES) {
        return 0;
    }

    for (uint32_t i = 0; i < samples_per_channel; i++) {
        int32_t a = (int32_t)interleaved[(i * 2u) + stride_a];
        int32_t b = (int32_t)interleaved[(i * 2u) + stride_b];
        int32_t sum = a + b;          /* 32-bit 累加，最大 65534，不溢出 */
        int32_t mono = sum >> 1;      /* 算术右移 = 向下取整的 /2 */

        if (mono > 32767) {
            mono = 32767;
            clipped++;
        } else if (mono < -32768) {
            mono = -32768;
            clipped--;
        }
        out[i] = (int16_t)mono;

        int32_t magnitude = (mono < 0) ? -mono : mono; /* |−32768| 用 int32 存 */
        if (magnitude > peak) {
            peak = magnitude;
        }
        total += (int64_t)magnitude;
    }

    if (peak_abs != NULL) {
        *peak_abs = peak;
    }
    if (sum_abs != NULL) {
        *sum_abs = total;
    }
    return clipped;
}

/* 组空中负载：4 B 音频头（stream_id，小端）+ 160 B PCM = 严格 164 B。
 *
 * 文档口径说明：协议 §6.12 的音频固定头只有 stream_id 一个字段（4 B），
 * frame_index 与 level 不进空中包，只用于本地统计与 UI 电平显示。
 * 参数 frame_index / level 因此不参与序列化，保留在签名里供调用方传递上下文。
 */
uint16_t tx_audio_build_payload(uint8_t *payload, uint16_t payload_capacity,
                                uint32_t stream_id, uint32_t frame_index,
                                uint16_t level, const int16_t *pcm,
                                uint32_t samples)
{
    (void)frame_index;
    (void)level;

    if (payload == NULL || pcm == NULL ||
        samples != TX_AUDIO_FRAME_SAMPLES ||
        payload_capacity < AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE) {
        return 0u;
    }

    agent_audio_header_t header = { .stream_id = stream_id };
    if (agent_protocol_encode_audio_header(&header, payload) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    memcpy(payload + AGENT_PROTOCOL_AUDIO_HEADER_SIZE, pcm,
           TX_AUDIO_FRAME_BYTES);
    return (uint16_t)AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE;
}

void tx_audio_init(tx_audio_t *audio, const tx_hooks_t *hooks)
{
    if (audio == NULL) {
        return;
    }
    memset(audio, 0, sizeof(*audio));
    audio->state = TX_AUDIO_STATE_IDLE;
    audio->owner = TX_AUDIO_OWNER_NONE;
    if (hooks != NULL) {
        audio->hooks = *hooks;
    }
}

/* 从 hooks 取一个非零 stream_id；无随机源时退化为固定非零值。 */
static uint32_t audio_new_stream_id(tx_audio_t *audio)
{
    uint32_t id = 0u;
    if (audio->hooks.random32 != NULL) {
        id = audio->hooks.random32(audio->hooks.user);
    }
    if (id == 0u) {
        id = 1u;
    }
    return id;
}

/*
 * 组并发出 ptt_start（协议 §6.8：TX→RX 的**可靠请求**，负载 8 B，作用是
 * 「创建新 stream_id、关闭 AIR 门控并准备录音」；reason 固定 USER_PRESS，
 * RX 收到 reason != USER_PRESS 的 ptt_start 会回 ack(BAD_STATE)）。
 * 与 tx_audio_stop() 一样，必须走 agent_protocol_encode_ptt() 得到线序字节，
 * 不得把结构体指针直接当负载发出去。
 */
static bool audio_send_ptt_start(tx_audio_t *audio, tx_link_t *link,
                                 tx_outbox_t *outbox)
{
    agent_ptt_payload_t ptt;
    uint8_t payload[8];

    ptt.stream_id = audio->stream_id;
    /* 协议 §6.11：ptt_start.target 是本次会话的唯一权威目标，PTT 录音固定
     * MIC_ONLY（PC 与 AI 两个 owner 共用同一条录音通路）。 */
    ptt.target = AGENT_TARGET_MIC_ONLY;
    ptt.reason = AGENT_PTT_REASON_USER_PRESS;

    if (agent_protocol_encode_ptt(&ptt, payload) != AGENT_PROTOCOL_OK) {
        audio->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    if (!tx_link_send_reliable(link, AGENT_MSG_PTT_START, payload,
                               (uint16_t)sizeof(payload), TX_PRIORITY_CONTROL,
                               outbox)) {
        /* 链路未 READY / 可靠序号余量耗尽 / outbox 满：透传链路侧错误码。 */
        audio->last_error = tx_link_last_error(link);
        return false;
    }
    return true;
}

bool tx_audio_start(tx_audio_t *audio, tx_audio_owner_t owner, tx_link_t *link,
                    uint32_t now_ms, tx_outbox_t *outbox)
{
    if (audio == NULL || owner == TX_AUDIO_OWNER_NONE) {
        return false;
    }
    if (audio->state != TX_AUDIO_STATE_IDLE &&
        audio->state != TX_AUDIO_STATE_ERROR) {
        /* 已有 owner 占用，不抢占。
         * 文档缺口：agent_air_error_t 中没有 BUSY / INTERNAL 枚举值
         * （BUSY / INTERNAL 只存在于 agent_result_t，属响应结果而非空口错误码）。
         * 这里暂用 AGENT_AIR_ERR_PROTOCOL_VALUE 记录本地占用冲突，
         * 需要文档为「owner 占用」补一个专用空口错误码。 */
        audio->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    if (link == NULL || outbox == NULL) {
        audio->last_error = AGENT_AIR_ERR_LINK_LOSS;
        return false;
    }

    audio->owner = owner;
    audio->state = TX_AUDIO_STATE_STARTING;
    audio->stream_id = audio_new_stream_id(audio);
    audio->pending_stop_reason = TX_AUDIO_STOP_NONE;
    audio->hw_stop_done = false;
    audio->notify_stopped = false;
    audio->watchdog_armed = false;
    audio->ptt_accepted = false;
    audio->ring_head = 0u;
    audio->ring_tail = 0u;
    audio->ring_count = 0u;
    audio->ai_chunk_filled = 0u;
    audio->last_frame_ms = now_ms;
    audio->last_send_ms = now_ms;

    /* 先把 ptt_start 送上天：RX 没有对应 stream 时，后续 audio 帧全部会被
     * 丢弃，先启动硬件再补 ptt_start 只会白采一段音。 */
    tx_link_begin_ptt_session(link);
    if (!audio_send_ptt_start(audio, link, outbox)) {
        audio->state = TX_AUDIO_STATE_IDLE;
        audio->owner = TX_AUDIO_OWNER_NONE;
        audio->stream_id = 0u;
        return false;
    }
    audio->start_count++;
    /* glue 需按顺序执行：ES7210 上电 → I2S channel 建立 →
     * MCLK/BCLK/LRCK 开启 → DMA 启动，完成后调 tx_audio_notify_hw_ready()。 */
    return true;
}

void tx_audio_notify_hw_ready(tx_audio_t *audio, uint32_t now_ms)
{
    if (audio == NULL || audio->state != TX_AUDIO_STATE_STARTING) {
        return;
    }
    audio->state = TX_AUDIO_STATE_RUNNING;
    audio->last_frame_ms = now_ms;
    audio->last_level_report_ms = now_ms;
    audio->watchdog_armed = true;
}

void tx_audio_notify_hw_failed(tx_audio_t *audio, uint16_t error)
{
    if (audio == NULL) {
        return;
    }
    audio->state = TX_AUDIO_STATE_ERROR;
    audio->last_error = error;
    audio->owner = TX_AUDIO_OWNER_NONE;
    audio->stream_id = 0u;
    audio->watchdog_armed = false;
    audio->ptt_accepted = false;
    audio->ring_count = 0u;
}

uint32_t tx_audio_feed_stereo(tx_audio_t *audio, const int16_t *interleaved,
                              uint32_t samples_per_channel, bool mic_a_is_left,
                              uint32_t now_ms)
{
    int16_t mono[TX_AUDIO_FRAME_SAMPLES];
    int32_t peak = 0;
    int64_t total = 0;
    int32_t clipped;

    if (audio == NULL || interleaved == NULL ||
        samples_per_channel != TX_AUDIO_FRAME_SAMPLES) {
        return 0u;
    }
    /* 停止序列第 ① 步：禁止新 DMA 回调进业务队列。 */
    if (audio->state != TX_AUDIO_STATE_RUNNING) {
        return 0u;
    }

    clipped = tx_audio_mix_mono(mono, interleaved, samples_per_channel,
                                mic_a_is_left, &peak, &total);
    audio->mix_count++;
    if (clipped > 0) {
        audio->mix_clip_high_count = (int16_t)(audio->mix_clip_high_count + 1);
    } else if (clipped < 0) {
        audio->mix_clip_low_count = (int16_t)(audio->mix_clip_low_count + 1);
    }
    if (peak > audio->peak_abs) {
        audio->peak_abs = peak;
    }
    audio->sum_abs += total;
    audio->level_sample_count += samples_per_channel;
    audio->last_frame_ms = now_ms;

    if (audio->ring_count >= TX_AUDIO_RING_FRAMES) {
        /* ring 满：音频是实时流，丢弃最旧帧，新帧入队。 */
        audio->ring_tail = (audio->ring_tail + 1u) % TX_AUDIO_RING_FRAMES;
        audio->ring_count--;
        audio->ring_overflow_count++;
    }
    memcpy(audio->ring[audio->ring_head], mono, TX_AUDIO_FRAME_BYTES);
    audio->ring_head = (audio->ring_head + 1u) % TX_AUDIO_RING_FRAMES;
    audio->ring_count++;
    return 1u;
}

/* 把 164 B 负载编码成整包并压入 outbox。
 *
 * audio 是变长命令、固定头只有 4 B stream_id，flags 不需要 ACK_REQUEST，
 * 序号走实时序号空间，因此直接复用 tx_link_send_realtime() 即可，
 * 由它统一分配 realtime_sequence 并填 header.session。
 */
static bool audio_send_frame(tx_audio_t *audio, tx_link_t *link,
                             const uint8_t *frame, tx_outbox_t *outbox)
{
    uint8_t payload[AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE];
    uint16_t size = tx_audio_build_payload(payload, sizeof(payload),
                                           audio->stream_id, audio->frames_sent,
                                           audio->reported_level,
                                           (const int16_t *)frame,
                                           TX_AUDIO_FRAME_SAMPLES);
    if (size != AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE) {
        return false;
    }
    /* 实时优先级、不占可靠窗口、不需要 ack、不合并。 */
    return tx_link_send_realtime(link, AGENT_MSG_AUDIO, payload, size,
                                 TX_PRIORITY_REALTIME_AUDIO, outbox, false, 0u);
}

/* 低频电平上报：每 200 ms 更新一次，不逐音频帧刷新 LVGL。 */
static void audio_update_level(tx_audio_t *audio, uint32_t now_ms)
{
    if (tx_elapsed_ms(now_ms, audio->last_level_report_ms) <
        TX_AUDIO_LEVEL_REPORT_MS) {
        return;
    }
    audio->last_level_report_ms = now_ms;
    if (audio->level_sample_count != 0u) {
        /* 平均绝对值直接作为 0～32767 量程的电平，扩到 0～65535 用整数左移。 */
        int64_t average = audio->sum_abs / (int64_t)audio->level_sample_count;
        int64_t scaled = average * 2;
        if (scaled > 65535) {
            scaled = 65535;
        }
        if (scaled < 0) {
            scaled = 0;
        }
        audio->reported_level = (uint16_t)scaled;
    } else {
        audio->reported_level = 0u;
    }
    audio->peak_abs = 0;
    audio->sum_abs = 0;
    audio->level_sample_count = 0u;
}

void tx_audio_tick(tx_audio_t *audio, tx_link_t *link, uint32_t now_ms,
                   tx_outbox_t *outbox)
{
    if (audio == NULL) {
        return;
    }

    audio_update_level(audio, now_ms);

    /* PTT 音频看门狗 800 ms：链路 READY 但持续拿不到音频帧时强制停止。
     *
     * last_frame_ms 由音频采集任务在 tx_audio_feed_stereo() 内用其自身
     * 取样时刻刷新，可能比主循环顶部取样的 now_ms 晚几毫秒。直接无符号
     * 相减会下溢成 ~4.29e9 并立即误判超时，使 PTT 刚开始就被看门狗停掉
     * （stream_id 清零、audio 帧一帧不发、PTT_STOP 也不发）。因此把
     * 「last_frame_ms 在 now 之后」视为刚收到帧，年龄按 0 计。 */
    if (audio->watchdog_armed && audio->state == TX_AUDIO_STATE_RUNNING) {
        uint32_t frame_age = tx_elapsed_ms(now_ms, audio->last_frame_ms);
        if (frame_age >= UINT32_MAX / 2u) {
            frame_age = 0u;
        }
        if (frame_age >= TX_PTT_AUDIO_WATCHDOG_MS) {
            audio->watchdog_timeout_count++;
            (void)tx_audio_stop(audio, TX_AUDIO_STOP_WATCHDOG, link, now_ms,
                                outbox);
            return;
        }
    }

    if (audio->state != TX_AUDIO_STATE_RUNNING || link == NULL ||
        outbox == NULL) {
        return;
    }

    /* 轮询 ptt_start 的响应：被 ACCEPT 之前一帧 audio 都不发（协议 §6.8：
     * ptt_start 的作用就是让 RX「创建新 stream_id、关闭 AIR 门控并准备录音」，
     * RX 还没建 stream 时发出的帧必然被丢弃）。 */
    if (!audio->ptt_accepted) {
        tx_ptt_result_t result = tx_link_take_ptt_result(link);
        if (result == TX_PTT_RESULT_ACCEPTED) {
            audio->ptt_accepted = true;
            /* 协议 §6.8：PTT 音频看门狗 800 ms 从「ptt_start 被接受后」起算。 */
            audio->last_frame_ms = now_ms;
            /* 首拍允许补发最多 2 帧（10 ms 主循环下 DMA 已攒 2 帧）。 */
            audio->last_send_ms = now_ms - 2u * TX_AUDIO_FRAME_MS;
        } else if (result == TX_PTT_RESULT_REJECTED) {
            /* RX 明确拒绝：本次 PTT 会话不成立，按错误停止并释放 owner。 */
            audio->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
            (void)tx_audio_stop(audio, TX_AUDIO_STOP_ERROR, link, now_ms,
                                outbox);
            return;
        }
    }
    if (!audio->ptt_accepted) {
        /* 响应未到：帧留在 ring 里等下一次 tick，ring 满时由
         * tx_audio_feed_stereo() 丢最旧帧，不会阻塞采集任务。 */
        return;
    }

    /* 按真实经过时间决定本拍应发几帧（5 ms/帧）。TX 主循环受
     * CONFIG_FREERTOS_HZ=100 约束为 10 ms/拍，每拍需补发 2 帧才能维持
     * 200 包/s 的实时音频；5 ms/拍的主机测试仍为 1 帧/拍。
     * 上限 4 帧，避免长阻塞后突发灌满 ESP-NOW 队列。 */
    uint32_t send_elapsed = tx_elapsed_ms(now_ms, audio->last_send_ms);
    if (send_elapsed >= UINT32_MAX / 2u) {
        send_elapsed = 0u;
    }
    uint32_t due = send_elapsed / TX_AUDIO_FRAME_MS;
    if (due > 4u) {
        due = 4u;
        /* 长期停滞后重新同步，不保留无界欠账。 */
        audio->last_send_ms = now_ms - TX_AUDIO_FRAME_MS;
    } else if (due != 0u) {
        audio->last_send_ms += due * TX_AUDIO_FRAME_MS;
    }
    if (due == 0u || audio->ring_count == 0u) {
        return;
    }

    if (audio->owner == TX_AUDIO_OWNER_PC) {
        /* PC owner：每帧 5 ms，单拍按 due 补齐，约 200 包/s。 */
        for (uint32_t i = 0u; i < due && audio->ring_count != 0u; ++i) {
            uint32_t tail = audio->ring_tail;
            bool ok = audio_send_frame(audio, link, audio->ring[tail], outbox);
            audio->ring_tail = (tail + 1u) % TX_AUDIO_RING_FRAMES;
            audio->ring_count--;
            if (ok) {
                audio->frames_sent++;
            } else {
                /* 实时帧丢弃不重试。 */
                audio->frames_dropped++;
            }
        }
    } else if (audio->owner == TX_AUDIO_OWNER_AI) {
        /* AI owner：累计 100 ms = 1600 samples / 3200 B 后一次性写出。 */
        while (audio->ring_count != 0u) {
            uint32_t tail = audio->ring_tail;
            uint32_t space = TX_AUDIO_AI_CHUNK_BYTES - audio->ai_chunk_filled;
            if (space < TX_AUDIO_FRAME_BYTES) {
                break;
            }
            memcpy(audio->ai_chunk + audio->ai_chunk_filled,
                   audio->ring[tail], TX_AUDIO_FRAME_BYTES);
            audio->ai_chunk_filled += TX_AUDIO_FRAME_BYTES;
            audio->ring_tail = (tail + 1u) % TX_AUDIO_RING_FRAMES;
            audio->ring_count--;
        }
        if (audio->ai_chunk_filled >= TX_AUDIO_AI_CHUNK_BYTES) {
            /* 文档不可实现点：AI owner 的 100 ms 大块是 3200 B，而协议
             * AGENT_PROTOCOL_MAX_PAYLOAD_SIZE = 250 − 18 = 232 B，
             * 单包根本装不下。协议也没有 ai_audio_request 命令。
             * 因此 AI 路径在协议层扩展出分块命令之前只能按 PC 同样的
             * 164 B 实时帧逐帧发出，3200 B 聚合仅作为本地缓冲口径保留。 */
            for (uint32_t offset = 0u;
                 offset + TX_AUDIO_FRAME_BYTES <= audio->ai_chunk_filled;
                 offset += TX_AUDIO_FRAME_BYTES) {
                if (audio_send_frame(audio, link, audio->ai_chunk + offset,
                                     outbox)) {
                    audio->frames_sent++;
                } else {
                    audio->frames_dropped++;
                }
            }
            audio->ai_chunk_filled = 0u;
        }
    }
}

bool tx_audio_stop(tx_audio_t *audio, tx_audio_stop_reason_t reason,
                   tx_link_t *link, uint32_t now_ms, tx_outbox_t *outbox)
{
    agent_ptt_payload_t ptt;
    /* 协议 §6.11：ptt_start / ptt_stop 的负载固定 8 B（stream_id 4 +
     * target 2 + reason 2，一律小端线序）。**不得**把 agent_ptt_payload_t
     * 结构体指针直接当负载发出去：那样发出的是主机内存布局而非协议线序，
     * 且完全绕过 agent_protocol_encode_ptt() 的取值校验
     * （stream_id != 0、target/reason 必须在枚举内），非法值会原样上天。 */
    uint8_t ptt_payload[8];

    if (audio == NULL) {
        return false;
    }
    if (audio->state == TX_AUDIO_STATE_IDLE ||
        audio->state == TX_AUDIO_STATE_STOPPING) {
        /* 重复停止只执行一次硬件关闭。 */
        return false;
    }

    /* ptt_stop 必须在清空 ring buffer 之前发，且用 CRITICAL 优先级：
     * 可中止仍在等待的旧业务，但不能删除自身。
     * 判据是 ptt_accepted（RX 确实建了 stream）而不是 owner == PC：
     * 会话从未成立时发 ptt_stop 只会被 RX 回 BAD_STATE、白占一个可靠槽位；
     * 反过来 AI owner 的流也必须正常关闭，不能只靠 RX 的 800 ms 看门狗兜。 */
    if (link != NULL && outbox != NULL && audio->ptt_accepted &&
        audio->stream_id != 0u) {
        ptt.stream_id = audio->stream_id;
        ptt.target = AGENT_TARGET_MIC_ONLY;
        ptt.reason = (reason == TX_AUDIO_STOP_WATCHDOG)
                         ? AGENT_PTT_REASON_WATCHDOG_TIMEOUT
                         : (reason == TX_AUDIO_STOP_LINK_LOST)
                               ? AGENT_PTT_REASON_LINK_LOSS
                               : AGENT_PTT_REASON_USER_RELEASE;
        /* 编码失败（stream_id 为 0 或 target/reason 越界）就不发：发出一个
         * RX 必然拒收的坏包只会白占可靠窗口并重传 4 次。 */
        if (agent_protocol_encode_ptt(&ptt, ptt_payload) == AGENT_PROTOCOL_OK) {
            (void)tx_link_send_reliable(link, AGENT_MSG_PTT_STOP, ptt_payload,
                                        (uint16_t)sizeof(ptt_payload),
                                        TX_PRIORITY_CRITICAL, outbox);
        }
    }

    /* ① 禁止新 DMA 回调进业务队列（state 离开 RUNNING 即生效）。 */
    audio->state = TX_AUDIO_STATE_STOPPING;
    audio->pending_stop_reason = reason;
    /* ② 失效 session/stream。 */
    audio->stream_id = 0u;
    audio->watchdog_armed = false;
    audio->ptt_accepted = false;
    /* ④ 清空未发送 PCM（③⑤⑥ 为硬件动作，由 glue 执行）。 */
    audio->ring_head = 0u;
    audio->ring_tail = 0u;
    audio->ring_count = 0u;
    audio->ai_chunk_filled = 0u;
    audio->stop_count++;
    audio->last_frame_ms = now_ms;
    /* ⑦ 释放 owner 与 Power lock：owner 在 hw_stopped 时清空，
     *    Power lock 由 glue 收到 AUDIO_STOPPED 通知后调 tx_power_lock_release()。 */
    return true;
}

void tx_audio_notify_hw_stopped(tx_audio_t *audio, uint32_t now_ms)
{
    (void)now_ms;
    if (audio == NULL || audio->hw_stop_done) {
        return;
    }
    /* ③⑤⑥ 已由 glue 完成：停 I2S DMA、ES7210 低功耗、
     * 停 MCLK/BCLK/LRCK 与 I2S channel（走 bsp_audio_deinit() 等价路径）。 */
    audio->hw_stop_done = true;
    audio->owner = TX_AUDIO_OWNER_NONE;
    audio->state = TX_AUDIO_STATE_IDLE;
    /* ⑧ 发布 AUDIO_STOPPED(reason)。 */
    audio->notify_stopped = true;
}

bool tx_audio_take_stopped_notify(tx_audio_t *audio,
                                  tx_audio_stop_reason_t *reason)
{
    if (audio == NULL || !audio->notify_stopped) {
        return false;
    }
    audio->notify_stopped = false;
    if (reason != NULL) {
        *reason = audio->pending_stop_reason;
    }
    audio->pending_stop_reason = TX_AUDIO_STOP_NONE;
    return true;
}

bool tx_audio_is_active(const tx_audio_t *audio)
{
    if (audio == NULL) {
        return false;
    }
    return audio->state == TX_AUDIO_STATE_STARTING ||
           audio->state == TX_AUDIO_STATE_RUNNING ||
           audio->state == TX_AUDIO_STATE_STOPPING;
}

tx_audio_owner_t tx_audio_owner(const tx_audio_t *audio)
{
    if (audio == NULL) {
        return TX_AUDIO_OWNER_NONE;
    }
    return audio->owner;
}

uint16_t tx_audio_last_error(const tx_audio_t *audio)
{
    if (audio == NULL) {
        return 0u;
    }
    return audio->last_error;
}

uint16_t tx_audio_reported_level(const tx_audio_t *audio)
{
    if (audio == NULL) {
        return 0u;
    }
    return audio->reported_level;
}

void tx_audio_prepare_sleep(tx_audio_t *audio, tx_link_t *link, uint32_t now_ms,
                            tx_outbox_t *outbox)
{
    if (audio == NULL) {
        return;
    }
    if (audio->state == TX_AUDIO_STATE_RUNNING ||
        audio->state == TX_AUDIO_STATE_STARTING) {
        (void)tx_audio_stop(audio, TX_AUDIO_STOP_SLEEP, link, now_ms, outbox);
    }
    /* 休眠即离线：无论是否处于停止中，都清空未发送 PCM。 */
    audio->ring_head = 0u;
    audio->ring_tail = 0u;
    audio->ring_count = 0u;
    audio->ai_chunk_filled = 0u;
    audio->watchdog_armed = false;
}
