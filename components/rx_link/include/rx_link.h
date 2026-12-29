#ifndef RX_LINK_H
#define RX_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "agent_protocol.h"
#include "rx_audio.h"
#include "rx_hid.h"
#include "rx_pair.h"
#include "rx_session.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RX-LINK：USB 接收器侧的 ESP-NOW 业务链路核心（协议 §4/§5/§6.8/§6.11/§6.12，
 * 详设 §5.2/§15.18/§16.13/§16.16）。
 *
 * 本文件为纯 C，不依赖任何 ESP-IDF 头，可在主机测试与目标构建之间共享。
 * 收发字节、NVS、esp_now peer 操作全部通过 rx_link_port_t 回调注入。
 *
 * 职责：
 *  1. 收包校验顺序（协议 §5.3）与按命令分发；
 *  2. link_request → link_ack：RX 生成 link_session_id，两把去重键；
 *  3. 通用可靠事件的 64 项去重窗口 + **缓存完整响应包体逐字节重发**（§4.2/§4.1.1）；
 *  4. RX 可靠响应序号空间与实时（status）序号空间；
 *  5. status 组装：1000 ms 周期 + 触发式立即上报 + 100 ms 节流合并快照（§6.11）；
 *  6. 定时器：PTT 音频看门狗 800 ms、链路失联 1500 ms（§4.1.3）；
 *  7. 把 pair_* 命令转交 rx_pair，把业务事件转交 rx_session，
 *     并把 rx_session 的动作落到 rx_hid / rx_audio。
 */

/* 通用可靠事件去重窗口容量。协议 §4.2 的不等式要求 64 ÷ 峰值速率 > 400 ms，
 * 详设 §3.3.1 据此把可靠事件峰值上限锁在 160 Hz，改窗口必须同时改这两处。 */
#define RX_LINK_DEDUP_CAPACITY 64u
/* 协议 §4.2：缓存响应自成功发出时刻起保留 5 s；无符号时间差用于自然回绕。 */
#define RX_LINK_DEDUP_TTL_MS 5000u

/* 缓存响应包体上限：覆盖 ack(12)、ota_ack(16)、ota_status(20)、link_ack(28)。 */
#define RX_LINK_CACHED_RESPONSE_MAX (AGENT_PROTOCOL_HEADER_SIZE + 28u)

/* 协议 §4.1.3 强制数值，实机只允许收紧不允许放宽。 */
#define RX_LINK_ACK_BUDGET_MS 400u
#define RX_LINK_PTT_WATCHDOG_MS 800u
/* LINK_ACK 告知 TX 使用 500 ms；RX 自身按协议 §6.10.1 以 1000 ms 回发。 */
#define RX_LINK_HEARTBEAT_PERIOD_MS 500u
#define RX_LINK_RX_HEARTBEAT_PERIOD_MS 1000u
#define RX_LINK_LOSS_MS 1500u
/* 协议 §6.11：status 周期 1000 ms、触发式 100 ms 内最多一次。 */
#define RX_LINK_STATUS_PERIOD_MS 1000u
#define RX_LINK_STATUS_THROTTLE_MS 100u
/* 配对窗口到期后必须及时清零 pair_window_open 位并通知 TX。 */
#define RX_LINK_PAIR_ADVERTISE_PERIOD_MS 1000u

typedef enum {
    RX_LINK_RX_ACCEPTED = 0,     /* 已执行并（按需）生成响应 */
    RX_LINK_RX_REPLAYED,         /* 命中去重窗口，逐字节回放缓存响应 */
    RX_LINK_RX_DECODE_ERROR,     /* 长度/版本/命令/flags/负载长度非法 */
    RX_LINK_RX_NOT_BONDED,       /* 业务包源 MAC 不是已绑定 MAC */
    RX_LINK_RX_NOT_ENCRYPTED,    /* 业务包未走加密单播 */
    RX_LINK_RX_SESSION_MISMATCH, /* 公共头 session 与当前 link_session 不等 */
    RX_LINK_RX_REJECTED,         /* 业务层拒绝，已回非 ACCEPT 响应 */
    RX_LINK_RX_IGNORED,          /* 方向不对/非 RX 关心的命令，静默丢弃并计数 */
    RX_LINK_RX_AUDIO_LATE,       /* audio 迟到或 stream 不匹配，计入 dropped_packets */
    RX_LINK_RX_DROPPED,          /* 其他丢弃，计入 dropped_packets */
} rx_link_rx_result_t;

typedef struct {
    uint32_t packets_received;
    uint32_t packets_sent;
    uint32_t decode_error;
    uint32_t not_bonded;
    uint32_t not_encrypted;
    uint32_t session_mismatch;
    uint32_t dup_replay_count;      /* 命中窗口逐字节回放次数（本地统计，不上空口） */
    uint32_t audio_accepted;
    uint32_t audio_late;
    uint32_t dropped_packets;       /* 待上报计数，status 成功入队后清零 */
    uint32_t plc_frames;            /* 同上时间基准 */
    uint32_t status_sent;
    uint32_t status_throttled;      /* 被 100 ms 节流抑制、保留 pending 的次数 */
    uint32_t heartbeat_received;    /* 完整门禁通过后的 TX heartbeat */
    uint32_t heartbeat_sent;        /* 成功交给发送队列的 RX heartbeat */
    uint32_t link_request_count;
    uint32_t link_ack_sent;
    uint32_t ack_sent;
    uint32_t send_fail;
    uint32_t ptt_watchdog_fires;
    uint32_t link_loss_fires;
    uint32_t force_stop_count;
} rx_link_stats_t;

/* 平台注入点。全部回调都在 rx_link 的调用者上下文（非 ISR）执行。 */
typedef struct {
    /* 加密/明文单播发送；返回 true 表示已成功交给发送队列。 */
    bool (*send_unicast)(void *user,
                         const uint8_t dst_mac[6],
                         const uint8_t *packet,
                         size_t size,
                         bool encrypted);
    /* 广播发送（pair_advertise）。 */
    bool (*send_broadcast)(void *user, const uint8_t *packet, size_t size);
    /* rx_session 事件已应用，供 glue 同步 rx_usb_on_session_event 等。 */
    void (*on_session_event)(void *user,
                             const rx_session_event_t *event,
                             const rx_session_decision_t *decision);
    /* PTT 起止，供 glue 切换 UAC 供数与 rx_audio 启停。 */
    void (*on_ptt_changed)(void *user, bool active, uint32_t stream_id);
    /* 安全强制停止，供 glue 调用 rx_usb_safety_stop。 */
    void (*on_force_stop)(void *user, rx_session_safety_reason_t reason);
    /* rx_pair 产出的副作用计划（NVS / esp_now peer），由 glue 顺序执行。
     * V1.8 修正：原签名为 void 返回，导致 rx_pair_apply_ops_result() 永远拿不到
     * 执行结果、RX_PAIR_STATE_COMMITTING 进入后无任何路径离开（配对必然卡死）。
     * 现由本回调内部执行计划并回报 rx_pair_apply_ops_result()，返回 true 表示
     * 全部副作用成功、false 表示已在第一个失败处停止并完成回报。 */
    bool (*on_pair_ops)(void *user, const rx_pair_op_t *ops, size_t count);
    /* 请求 glue 切换 ESP-NOW 信道（建链信道对齐 S0–S6，RX 永不离开 C_pc）。 */
    void (*on_channel_request)(void *user, uint8_t channel);
    /* set_target_app 通过校验后通知 glue 更新 HID 目标应用/平台策略。
     * RX 实际 USB HID 实例归 rx_usb 所有，glue 需经 rx_usb_set_hid_policy()
     * 落到该实例；rx_link 自带的 link->hid 仅保留给主机测试与兼容。 */
    void (*on_target_app)(void *user, rx_hid_target_t target,
                          rx_hid_platform_t platform);
    void *user;
} rx_link_port_t;

typedef struct {
    uint8_t self_mac[AGENT_PROTOCOL_MAC_SIZE]; /* RX 自身 MAC，用于 pair_advertise 广播 */
    uint8_t channel;            /* RX 当前工作信道 C_pc */
    uint32_t firmware_version;
    uint16_t capability_bitmap; /* 必须是 AGENT_CAP_KNOWN_MASK 的子集 */
    uint8_t audio_format;       /* 首版固定 AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS */
} rx_link_config_t;

/* link_request 的 transaction 键缓存：(rx_mac, tx_nonce) -> 同一 link_session_id。 */
typedef struct {
    bool valid;
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t tx_nonce;
    uint32_t link_session_id;
    uint32_t started_ms;
} rx_link_txn_t;

/* 响应去重窗口项。协议 §4.2 的两类键不可混用：
 * - 通用可靠请求：(tx_mac, session, sequence)，tx_nonce 固定为 0；
 * - link_request：(tx_mac, tx_nonce, sequence)，session 固定为 0。
 * message_type 仍参与匹配，防止不同命令共享序号时误回放。 */
typedef struct {
    bool valid;
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t message_type;
    uint32_t session;
    uint32_t tx_nonce;
    uint32_t sequence;
    uint8_t packet[RX_LINK_CACHED_RESPONSE_MAX];
    size_t packet_size;
    uint32_t cached_at_ms;
} rx_link_dedup_entry_t;

typedef struct {
    rx_link_config_t config;
    rx_link_port_t port;

    /* 协作模块（由 glue 提供，生命周期归 glue） */
    rx_session_t *session;
    rx_hid_t *hid;
    rx_audio_t *audio;
    rx_pair_t *pair;

    /* 链路身份 */
    bool link_ready;
    uint32_t link_session_id;
    uint8_t peer_mac[AGENT_PROTOCOL_MAC_SIZE];
    bool have_peer_mac;
    /* 失联后仍按协议保留 ready/session；此标志单独表示当前在线状态。 */
    bool link_loss_latched;

    /* 序号空间：可靠响应与实时（status）分开，均从 1 起、不得为 0 */
    uint32_t reliable_sequence;
    uint32_t realtime_sequence;

    /* USB / PC 侧就绪状态，用于 link_ack 与 ack(USB_NOT_READY) */
    bool usb_configured;
    bool usb_suspended;
    bool uac_streaming;
    bool hid_ready;
    bool pc_ready;

    /* 去重与 transaction 缓存 */
    rx_link_txn_t txn;
    rx_link_dedup_entry_t dedup[RX_LINK_DEDUP_CAPACITY];
    uint8_t dedup_next;

    /* 定时器 */
    uint32_t now_ms;
    uint32_t last_tx_packet_ms;   /* 任何 TX 包都刷新，用于 1500 ms 失联判定 */
    uint32_t last_audio_ms;       /* 当前 PTT stream 的最后一帧 audio */
    uint32_t last_status_ms;
    uint32_t last_heartbeat_sent_ms; /* RX 自身 1000 ms heartbeat 调度 */
    uint32_t last_advertise_ms;
    bool status_timer_valid;      /* 区分 now=0 的真实尝试与尚未发送 */
    bool status_pending;          /* 被 100 ms 节流抑制或发送失败的状态变化 */
    uint32_t last_state_bitmap;
    uint16_t last_error;

    rx_link_stats_t stats;

    /* ---- R6/R7：PAIR_RESPONSE 在途关联与同 sequence 重试 ----
     * 仅 PEER_PLAIN 阶段跟踪；进入 PEER_CANDIDATE 后停止跟踪，R9 不实现。 */
    bool pair_response_tracking;
    bool pair_response_inflight;
    bool pair_response_retry_pending;
    uint8_t pair_response_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t pair_response_sequence;
    uint32_t pair_response_deadline_ms;
    uint8_t pair_response_retries;  /* 已执行的 retries，不含首次发送 */
    uint32_t pair_response_done_mismatch;

    /* J0/PVL：只有本次实际发送的 LINK_ACK 完成事件才能推进 S7。
     * SGL 与普通建链响应不设置该关联，因此不会误推进 journal。 */
    bool pvl_ack_inflight;
    uint8_t pvl_ack_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t pvl_ack_sequence;
    uint32_t pvl_ack_done_mismatch;
} rx_link_t;

void rx_link_init(rx_link_t *link,
                  const rx_link_config_t *config,
                  const rx_link_port_t *port);

/* 绑定协作模块；必须在 rx_link_init 之后、任何收包之前调用。 */
void rx_link_attach(rx_link_t *link,
                    rx_session_t *session,
                    rx_hid_t *hid,
                    rx_audio_t *audio,
                    rx_pair_t *pair);

/* Bond 加载完成：有 active Bond 则记录对端 MAC，允许加密业务链路。
 * 若掉电恢复命中 J0 行 5（S5B/S6/S7），同时按 journal.resp_ctx 恢复业务
 * session；S5B/S6 幂等重发一次 link_ack(ACCEPT)，匹配的真实发送完成事件
 * 到达后才前滚至 S7，S7 不重发。 */
void rx_link_on_bond_loaded(rx_link_t *link);

/* esp_now_send_cb 的目标侧入口。回调只投递该事件，app_main 单任务消费；
 * message_type/sequence 来自发送路径登记，而非从不含应用头的 wifi_tx_info_t
 * 猜测。R7 只接受与当前 PAIR_RESPONSE 的 MAC、类型、sequence 全匹配的事件。 */
typedef struct {
    uint8_t dst_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t message_type;
    uint32_t sequence;
    bool success;
    uint32_t ts_ms;                /* 真实回调时刻，作为 R7 的 t_resp_1 */
} rx_link_send_done_event_t;

void rx_link_note_send_done(rx_link_t *link,
                            const rx_link_send_done_event_t *event);

/* USB/UAC/HID 就绪状态变化；会触发一次 status。 */
void rx_link_set_usb_state(rx_link_t *link,
                           bool usb_configured,
                           bool usb_suspended,
                           bool uac_streaming,
                           bool hid_ready);

/* PC 侧（Agent/目标应用）就绪状态变化。 */
void rx_link_set_pc_ready(rx_link_t *link, bool pc_ready);

/* 供 status.dropped_packets / plc_frames 使用（协议 §6.11 计数语义）。 */
void rx_link_note_dropped(rx_link_t *link, uint32_t count);
void rx_link_note_plc(rx_link_t *link, uint32_t count);

/* 记录最近一次空口错误码（只能取 agent_air_error_t 的值）。 */
void rx_link_set_last_error(rx_link_t *link, uint16_t air_error);

/*
 * 收包总入口。encrypted 表示该帧是 ESP-NOW 用 LMK 解密成功的加密单播。
 * 校验顺序严格遵循协议 §5.3。
 */
rx_link_rx_result_t rx_link_handle_packet(rx_link_t *link,
                                          const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                          bool encrypted,
                                          const uint8_t *packet,
                                          size_t packet_size,
                                          uint32_t now_ms);

typedef struct {
    bool link_lost;                    /* 触发 force_stop_all(LINK_LOSS) */
    bool ptt_watchdog_fired;           /* 触发本地 PTT 停止 */
    bool status_sent;                  /* 本 tick 发出了 status */
    bool heartbeat_sent;               /* 本 tick 发出了 RX heartbeat */
    bool advertise_requested;          /* rx_pair 本 tick 请求发送 pair_advertise */
    bool advertise_sent;               /* 本 tick 成功把 pair_advertise 交给发送队列 */
    bool advertise_encode_failed;      /* 广播负载或公共头编码失败 */
    bool advertise_send_failed;        /* 无广播 port，或 port 拒绝发送 */
    bool link_session_reset;           /* 会话已失效，glue 需清 peer/停业务 */
} rx_link_tick_result_t;

/* 周期驱动，建议 5–10 ms 一次。 */
rx_link_tick_result_t rx_link_tick(rx_link_t *link, uint32_t now_ms);

/* 主动触发一次 status（状态位变化、force_stop、配对窗口开关等）。 */
bool rx_link_request_status(rx_link_t *link);

/* 当前 status 负载快照，便于 CDC STATS 与主机测试断言。 */
agent_status_payload_t rx_link_build_status(const rx_link_t *link);

bool rx_link_is_ready(const rx_link_t *link);
/* ready/session 可能按协议保留；online 只在未进入失联锁存时为真。 */
bool rx_link_is_online(const rx_link_t *link);
uint32_t rx_link_session_id(const rx_link_t *link);
rx_link_stats_t rx_link_get_stats(const rx_link_t *link);

/* 本地安全强制停止（OTA、USB 拔出、维护命令等），不发空中 ptt_stop。 */
void rx_link_force_stop(rx_link_t *link, rx_session_safety_reason_t reason);

#ifdef __cplusplus
}
#endif

#endif
