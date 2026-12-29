#ifndef TX_LINK_H
#define TX_LINK_H

#include "tx_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX-LINK：ESP-NOW 建链、可靠发送、心跳与链路看门狗
 * （协议 §4.2 / §6.7 / §6.8 / §6.10，详设 §4.6 / §15.9）。
 *
 * 纯 C，不含任何 ESP-IDF 头。esp_now peer/信道切换属副作用，
 * 以 tx_op_plan_t 产出，由 glue 执行后用 tx_op_result_t 回报。
 *
 * 建链 S0 ～ S6（详设 §15.9）：
 *   S0 本地信道 != C_pc → 先切到 C_pc，再发首个 link_request。
 *   S1 发 link_request（协议版本/能力/音频格式/AIR_MOUSE_EPOCH_V1、
 *      link_session_id = 记忆值或 0、新 tx_nonce、channel = TX 当前信道、
 *      bond_generation = 本端 active 世代）。
 *   S4 校验 ACCEPT → 采用新 session；若 link_ack.channel != 本地信道 →
 *      跟随切换并用新 tx_nonce 重发一次（最多 1 次），随后在 T_LINK_READY 内等待。
 *   S5 result != ACCEPT → 不采用 session、不切信道、不建会话。
 *      BUSY 可有限重试；BAD_STATE / USB_NOT_READY / AUTH_FAIL / INTERNAL
 *      不重试并上报。
 *   S6 T_ACK 耗尽 → 本次失败按退避重试、停留在 C_pc。
 *
 * session 由 RX 生成，TX 不得自行创建或改写。
 *
 * 心跳三参数不得混写：TX 发送 500 ms；RX 自身 1000 ms；RX 看门狗 1500 ms。
 * T_ACK(400 ms) 与 T_LINK_READY(1500 ms) 不得混用。
 */

/* sent_sequences[] 窗口（协议 §4.2 / §4.3 补充规则 5）：
 * ack 的判据是「落在本 transaction 的 sent_sequences[] **集合**内」，
 * 不是只比最后一次发出的 sequence —— pair_request / pair_confirm 一轮 4 次、
 * 共 3 轮 12 次，每次重发都用**新的递增 sequence** 且 12 个全部记入集合
 * （协议 §4.1.3），响应可能引用其中任意一个。
 * 因此窗口容量必须取全部场景的上限：link_request L1=4、L2=12、pair_confirm=12。 */
#define TX_LINK_SENT_WINDOW 12u

/* 可靠序号禁止环绕（协议 §4.2）：余量 < 100000 前必须重建链路，
 * 会话重建即重置序号空间。实时序号无此限制，允许环绕。 */
#define TX_RELIABLE_SEQ_REBUILD_MARGIN 100000u

/* RX 侧去重窗口 64 项；TX 侧接收去重用同一容量。 */
#define TX_LINK_DEDUP_WINDOW 64u

typedef struct {
    uint8_t self_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t peer_mac[AGENT_PROTOCOL_MAC_SIZE];
    bool peer_mac_valid;
    uint32_t bond_generation;   /* 已绑定恢复时由 TX-BOND active 记录提供 */
    uint16_t capability_bitmap;
    uint32_t firmware_version;
    uint8_t audio_format;
    uint8_t channel_pc;         /* 首版 = C_DISCOVERY = 1，不支持运行时变更 */
} tx_link_config_t;

typedef struct {
    bool valid;
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t sequence;
    uint32_t seen_at_ms;
} tx_link_dedup_entry_t;

/*
 * 本次 PTT 会话的 ptt_start 响应结果（协议 §6.8：ptt_start 是 TX→RX 的
 * **可靠请求**，作用是「创建新 stream_id、关闭 AIR 门控并准备录音」）。
 * TX 在拿到 ACCEPT 之前**不得**发出任何 audio 实时帧。
 */
typedef enum {
    TX_PTT_RESULT_NONE = 0,     /* 尚无 ptt_start 响应 */
    TX_PTT_RESULT_ACCEPTED,     /* RX 已接受，允许发 audio 帧 */
    TX_PTT_RESULT_REJECTED,     /* RX 拒绝（BAD_STATE 等），必须放弃本次 PTT */
} tx_ptt_result_t;

typedef struct {
    tx_link_state_t state;
    tx_link_config_t config;

    /* 会话与身份 */
    uint32_t link_session_id;       /* 由 RX 生成，TX 不得自行创建或改写 */
    uint32_t tx_nonce;
    uint8_t channel;                /* TX 当前信道 */
    uint32_t bond_generation;       /* 本端 active 世代 */
    uint32_t rx_bond_generation;    /* link_ack 回带的 RX 世代 */

    /* 序号空间 */
    uint32_t reliable_sequence;
    uint32_t realtime_sequence;
    /*
     * audio 实时序号是**独立**序号空间（协议 §4.2「序号环绕规则」表）：
     * 表中把 audio 与 mouse_move / status / heartbeat / ota_status /
     * pair_advertise 分成两行，audio 那行明确要求「每次 ptt_start 被接受时
     * 重置为 1」，其余实时消息那行没有重置要求。若共用 realtime_sequence，
     * 心跳与鼠标流会不断推进计数器，audio 首帧就不可能是 1，
     * RX 侧按「ptt_start 被接受即重置 max_seen」的乱序判定会把新音频流
     * 的首帧误判为旧帧丢弃。
     */
    uint32_t audio_sequence;
    uint32_t sent_sequences[TX_LINK_SENT_WINDOW];
    uint8_t sent_count;
    uint32_t acked_sequence;        /* 已确认的可靠序号水位 */

    /* 本次 PTT 会话的 ptt_start 响应，由 tx_link_take_ptt_result() 取走。 */
    tx_ptt_result_t ptt_result;

    /* 接收去重（协议 §4.2） */
    tx_link_dedup_entry_t dedup[TX_LINK_DEDUP_WINDOW];
    uint32_t dedup_next;

    /* S1 ～ S6 定时器 */
    uint32_t link_req_started_ms;
    uint8_t link_req_attempt;
    uint8_t link_req_attempt_limit;   /* L1 = 4，配对兜底期 = 12 */
    uint32_t last_link_req_ms;
    bool link_ready_armed;
    uint32_t link_ready_deadline_ms;

    /* S4 跟随切换信道后重发一次（最多 1 次） */
    bool channel_switch_retry_armed;
    uint8_t channel_switch_retry_used;
    uint8_t channel_switch_target;

    /* 心跳与看门狗。收包回调与主循环可能并发取样；分类时间戳用于定位失联边沿。 */
    uint32_t last_tx_heartbeat_ms;
    uint32_t last_rx_ms;
    uint32_t last_heartbeat_rx_ms;
    uint32_t last_status_rx_ms;
    uint32_t rx_time_inversion_count;
    uint8_t rx_link_quality;

    /* 最近一次 LINK_LOST 的非敏感现场快照。 */
    uint32_t last_loss_now_ms;
    uint32_t last_loss_rx_ms;
    uint32_t last_loss_rx_age_ms;
    uint32_t last_loss_heartbeat_rx_ms;
    uint32_t last_loss_status_rx_ms;

    /* 退避 */
    uint8_t backoff_step;
    uint32_t backoff_deadline_ms;

    /* 统计 */
    uint32_t link_request_count;
    uint32_t link_ack_accept_count;
    uint32_t link_ack_reject_count;
    uint32_t link_lost_count;
    uint32_t reconnect_count;
    uint32_t dup_rx_count;
    uint32_t stale_ack_count;
    /* 公共头 ack 不在 sent_sequences[] 集合内的丢弃次数（协议 §4.3 补充规则 5）。 */
    uint32_t ack_mismatch_count;
    uint32_t tx_fail_count;
    uint32_t heartbeat_tx_count;    /* 成功交给 outbox 的 TX heartbeat */
    uint32_t heartbeat_rx_count;    /* 完整门禁通过的 RX heartbeat */
    uint32_t status_rx_count;       /* 完整门禁通过的 RX status */
    /* 可靠序号余量耗尽、被迫重建链路的次数（协议 §4.2）。 */
    uint32_t sequence_rebuild_count;
    uint16_t last_error;

    /* LINK_LOST 时的一次性通知标志，供 glue 取走后清除 */
    bool notify_link_lost;
    bool notify_link_ready;

    tx_hooks_t hooks;
    uint32_t rng_state;
    uint32_t fallback_ms;
} tx_link_t;

typedef struct {
    bool link_ready_changed;    /* 本次 tick 内进入/离开 READY */
    bool link_lost_changed;
    bool heartbeat_sent;
} tx_link_tick_result_t;

void tx_link_init(tx_link_t *link, const tx_hooks_t *hooks);
void tx_link_configure(tx_link_t *link, const tx_link_config_t *config);

/* 设置对端 MAC 与 bond 世代（由 TX-PAIR / TX-BOND 提供）。 */
void tx_link_set_peer(tx_link_t *link,
                      const uint8_t peer_mac[AGENT_PROTOCOL_MAC_SIZE],
                      uint32_t bond_generation);
void tx_link_clear_peer(tx_link_t *link);

/*
 * 发起建链。session_hint = 记忆的 link_session_id，无记忆或休眠唤醒后必须为 0。
 * 内部先执行 S0（本地信道 != C_pc 时产出 TX_OP_ESPNOW_SET_CHANNEL），再进 S1。
 * attempt_limit 传 TX_LINK_REQ_ATTEMPTS_L1（常规）或 _L2（配对兜底期）。
 */
void tx_link_start(tx_link_t *link, uint32_t session_hint,
                   uint8_t attempt_limit, tx_outbox_t *outbox,
                   tx_op_plan_t *plan);

/* 主动停止：进入 STOPPING，清空序号与去重上下文。 */
void tx_link_stop(tx_link_t *link, tx_outbox_t *outbox);

tx_link_tick_result_t tx_link_tick(tx_link_t *link, tx_outbox_t *outbox,
                                   tx_op_plan_t *plan);

/*
 * 处理 link_ack。返回 true 表示已采用新 session（state → READY 或等待
 * T_LINK_READY）。plan 用于 S4 的跟随切换信道。
 *
 * 组合判定（协议 §6.9.1.9 四组合矩阵的 TX 视角）：TX 只负责校验 nonce 回显、
 * result、channel、bond_generation，不实现 SGL/SGL-e/SGL-u（那是 RX 侧动作）。
 */
bool tx_link_handle_link_ack(tx_link_t *link,
                             const agent_packet_header_t *header,
                             const agent_link_ack_payload_t *payload,
                             tx_outbox_t *outbox,
                             tx_op_plan_t *plan);

/* 处理 ack（协议 §6.7）：滑动可靠窗口。 */
void tx_link_handle_ack(tx_link_t *link,
                        const agent_packet_header_t *header,
                        const agent_ack_payload_t *payload);

/*
 * 开启一次 PTT 会话：清掉上一次遗留的 ptt_start 响应。
 * audio 实时序号空间的重置发生在 ptt_start 被 ACCEPT 的那一刻（协议 §4.2），
 * 不在这里。
 */
void tx_link_begin_ptt_session(tx_link_t *link);

/* 取走本次 PTT 会话的 ptt_start 响应，并复位为 TX_PTT_RESULT_NONE。 */
tx_ptt_result_t tx_link_take_ptt_result(tx_link_t *link);

/* 处理 heartbeat / status：刷新 last_rx_ms 与链路质量。 */
void tx_link_handle_heartbeat(tx_link_t *link,
                              const agent_packet_header_t *header,
                              const agent_heartbeat_payload_t *payload);
void tx_link_handle_status(tx_link_t *link,
                           const agent_packet_header_t *header,
                           const agent_status_payload_t *payload);

/* ---------------- 发送辅助 ---------------- */

/*
 * 可靠发送：分配 reliable_sequence、置 flags = RELIABLE | ACK_REQUEST、
 * 登记进 sent_sequences[]。返回 false 表示窗口满或编码失败。
 * 控制优先于音频；ptt_stop 与释放事件必须用 TX_PRIORITY_CRITICAL。
 */
bool tx_link_send_reliable(tx_link_t *link, uint8_t message_type,
                           const void *payload, uint16_t payload_size,
                           tx_priority_t priority, tx_outbox_t *outbox);

/*
 * 下发目标应用/平台策略（set_target_app，协议 §6.10，可靠请求）。
 * 仅链路 READY 且 session 非 0 时可用；payload.link_session_id 自动取当前
 * link_session_id，RX 会校验与自身 session 相等，不相等回 BAD_STATE。
 * target/platform 取 agent_protocol.h 的 AGENT_TARGET_* / AGENT_PLATFORM_*。
 */
bool tx_link_send_set_target_app(tx_link_t *link, uint8_t target,
                                 uint8_t platform, bool persist,
                                 tx_outbox_t *outbox);

/* 实时发送：mouse_move / audio / status，不占可靠窗口、不需要 ack。 */
bool tx_link_send_realtime(tx_link_t *link, uint8_t message_type,
                           const void *payload, uint16_t payload_size,
                           tx_priority_t priority, tx_outbox_t *outbox,
                           bool mergeable_move, uint32_t motion_epoch);

/* glue 发送完成后回报：true = esp_now_send() 返回 ESP_OK。 */
void tx_link_notify_send_result(tx_link_t *link, uint32_t sequence, bool ok);

/* ---------------- 查询 ---------------- */

bool tx_link_is_ready(const tx_link_t *link);
tx_link_state_t tx_link_state(const tx_link_t *link);
uint32_t tx_link_session(const tx_link_t *link);
uint16_t tx_link_last_error(const tx_link_t *link);
const char *tx_link_state_name(tx_link_state_t state);

/*
 * 协议 §4.2 / §4.3 补充规则 2、5：响应包的公共头 `ack` 必须落在本事务
 * outstanding 的 `sent_sequences[]` **集合**内。pair_request / pair_confirm
 * 一轮 4 次、共 12 次，每次重发都用新的递增 sequence 且全部记入集合，
 * 响应可能引用其中任意一个，因此判据是集合成员而非「最后一次发出的那个」。
 * 供 TX-PAIR 做 T1 第 ④ 项校验。
 */
bool tx_link_sent_contains(const tx_link_t *link, uint32_t sequence);

/* 取走并清除一次性通知标志。 */
bool tx_link_take_link_lost_notify(tx_link_t *link);
bool tx_link_take_link_ready_notify(tx_link_t *link);

/* ---------------- 低功耗：休眠三项清除 ---------------- */

/*
 * 协议 §6.10.1 / 低功耗 §7.2 第 4 条的三项清除：
 *   ① 当前生效 link_session_id 置 0；
 *   ② reconnect_session 置 0；
 *   ③ 旧去重/序号上下文（sent_sequences[]、tx_nonce 池、stream/ACK 序号、
 *      motion_epoch）全部作废。
 * 首版唯一路径：休眠即离线。
 */
void tx_link_clear_for_sleep(tx_link_t *link);

/*
 * LINK_LOST 后的重连成功必须生成新 session：不沿用旧序号、旧待 ACK 项、
 * 旧 AIR 活跃代次、旧实时队列。恢复后由用户重新按住激活。
 */
void tx_link_reset_for_reconnect(tx_link_t *link, tx_outbox_t *outbox);

/* 供 TX-AIR 使用：链路失效时失效当前 epoch。 */
void tx_link_invalidate_motion_epoch(tx_link_t *link);

#ifdef __cplusplus
}
#endif

#endif /* TX_LINK_H */
