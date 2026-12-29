#ifndef TX_PAIR_H
#define TX_PAIR_H

#include "tx_common.h"
#include "tx_bond.h"
#include "tx_link.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX-PAIR：配对事务 T1 ～ T9 与四级恢复 L1 ～ L4
 * （协议 §6.9 / §6.9.1.2 / §6.9.1.8 PVL / §6.9.3.2，详设 §15.10）。
 *
 * 纯 C，不含任何 ESP-IDF 头。NVS 与 esp_now peer 副作用经 tx_op_plan_t 产出。
 *
 * 时间轴原点：t0 = TX 发出首个 pair_confirm 的时刻。
 * 禁止把各定时器相对偏移相加当绝对时间轴。
 *
 * T1 收 pair_response 四项校验缺一不可：
 *   ① 源 MAC == 本次 rx_mac；
 *   ② 负载 tx_nonce 回显 == 本次值；
 *   ③ 公共头 flags == 0x0005；
 *   ④ 公共头 ack ∈ sent_sequences[]（V2.5 起为精确匹配本次事务发出的那个 sequence）。
 *   任一不符 → 丢弃并计数 pair_late_response_count、不进 T2。
 * T2 接受首个有效响应后关闭全部轮次。
 * T3 NVS 先行写 PENDING，nvs_commit()。
 * T4 确定性换钥：
 *   commit 失败 → 放弃 transaction、不碰 peer、上报 NVS_FAIL、保持旧 active；
 *   成功 → esp_now_del_peer(rx_mac) → esp_now_add_peer(rx_mac, encrypt, 新 LMK, C_pc)；
 *   中途失败 → 立即用旧配置恢复 peer 并标记 PENDING 废弃；
 *   恢复也失败 → 上报硬件错误并重启无线栈，不得停留在「peer 已删除」的裸态。
 * T5 发 pair_confirm 3 轮 × 4 次 = 12 次；轮起点 t0+0/600/1200 ms，各轮 100 ms × 4；
 *   T_PAIR_CONFIRM_TXN = 1600 ms。
 * T6 收 ack(ACCEPT, bond_generation = 同代) → PENDING → ACTIVE_UNVERIFIED，
 *   随后走首次加密建链验证（协议 §6.8 S0 ～ S6）。
 * T7 事务失败 → 兜底：在 T_PAIR_FALLBACK_LINK = 3000 ms 内用新 LMK 发 link_request，
 *   link_session_id 必须为 0（走 PVL）、新 tx_nonce，把 link_ack.bond_generation
 *   当兜底确认，不得写 pair_response 下发值。
 * T8 兜底 bond_generation == gen_candidate → 配对成功、TX 侧 bond_verified = true；
 *   != gen_candidate → 丢弃 PENDING、按 T4 逆序恢复 peer，两分支：
 *     有旧代（换绑，判据 backup_gen != 0）→ J2；
 *     无旧代（首次配对，判据用提交前的 pending_prev_gen == 0）→ J4。
 * T9 兜底也超时（L4）→ 回滚，分支与 T8 完全相同。
 *
 * V2.7 已废止「T8/T9 的无旧代分支由 J4 承载 Bond journal 事务」这一表述中
 * 关于「提交前过期回收/候选被拒/窗口超时」的部分：那些不是 Bond journal 事务，
 * 一律按非 journal 事务处理（擦 PENDING、pending_prev_gen ← 0、gen_candidate ← 0、
 * peer PEER_CANDIDATE → PEER_NONE），不写 bond_journal、不改 active_gen/backup_gen。
 *
 * L1 首轮 ack 未达 → 3 轮 × 4 次 = 12 次。
 * L2 12 次全失败 → 不丢弃 PENDING，用新 LMK 在兜底窗口发 link_request
 *   （session 必须 0、新 tx_nonce、走 PVL），发送时刻表
 *   1600/1700/1800/1900、2200/2300/2400/2500、2800/2900/3000/3100 ms。
 * L3 拿到 link_ack → 世代等于 PENDING 世代则成功，不等于则丢弃 PENDING 并换绑
 *   恢复旧 active（J2 承载）。
 * L4 也超时 → 区分有无旧代（提交后用 backup_gen != 0）。
 *
 * T_TX_ROLLBACK_RETRY：首次立即 + 每 1500 ms 一次，共 N 次，
 *   t_k = t0 + 4600 + 1500k；N = tx_rollback_retry_count(S)，名义 S = 600 → N = 7，
 *   T_RB_END = t0 + 13600。
 *   耗尽 N 次后 TX 不得宣告永久失败，转入指数退避的常规建链重试（协议 §6.8 S6）；
 *   该退避是后续兜底，不得反向用来证明 N 次已满足「回滚后至少两次」。
 */

typedef enum {
    TX_PAIR_STATE_IDLE = 0,
    TX_PAIR_STATE_REBIND_REQUEST,   /* 在线重绑：当前加密会话请求 RX 开窗 */
    TX_PAIR_STATE_SCAN,             /* 配对已授权：监听 pair_advertise */
    TX_PAIR_STATE_AWAIT_CONFIRM,    /* 候选观察中；唯一候选可自动确认，多候选等待用户 */
    TX_PAIR_STATE_PREPARING_PEER,   /* 已确认候选：DEL/ADD 明文 peer 副作用中 */
    TX_PAIR_STATE_REQUEST_SENT,     /* 已发 pair_request，等 pair_response（T1/T2） */
    TX_PAIR_STATE_RESPONSE_OK,      /* T2 接受首个有效响应 */
    TX_PAIR_STATE_COMMITTING,       /* T3 + T4：NVS 先行 + 确定性换钥 */
    TX_PAIR_STATE_PEER_RECOVERY,    /* T4 中途失败：逆序恢复 peer */
    TX_PAIR_STATE_PRECOMMIT_RECOVERY,/* 提升前失败：恢复旧 active peer 与旧建链 */
    TX_PAIR_STATE_CONFIRMING,       /* T5：3 轮 × 4 次 pair_confirm */
    TX_PAIR_STATE_WAIT_ACK,         /* T6：等 ack(ACCEPT, 同代) */
    /* 协议 §6.9 步骤 9：T6 提升完成后、首次加密建链验证尚未完成。
     * 此态下 PENDING 已是 ACTIVE_UNVERIFIED，但 **bond_verified 仍为 false**：
     * 它只能由本次往返拿到的 link_ack(ACCEPT, bond_generation=同代) 置位
     * （§6.9.1.3 非对称判据 / T8）。缺失该状态会让 purge 门控被提前满足。 */
    TX_PAIR_STATE_VERIFYING,
    TX_PAIR_STATE_FALLBACK_LINK,    /* T7 / L2：兜底 link_request */
    TX_PAIR_STATE_ROLLBACK,         /* T8 / T9 / L4：J2 或 J4 */
    TX_PAIR_STATE_ROLLBACK_RETRY,   /* T_TX_ROLLBACK_RETRY 重发旧代 link_request */
    TX_PAIR_STATE_VERIFIED,         /* T8 成功：bond_verified = true */
    TX_PAIR_STATE_FAILED,
    TX_PAIR_STATE_SAFE_RECOVERY,
} tx_pair_state_t;

typedef enum {
    TX_PAIR_PEER_NONE = 0,
    TX_PAIR_PEER_CANDIDATE,
    TX_PAIR_PEER_ACTIVE,
} tx_pair_peer_t;

typedef struct {
    tx_pair_state_t state;
    tx_pair_peer_t peer_state;

    /* 本次事务身份 */
    uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE];
    bool rx_mac_valid;
    uint32_t tx_nonce;
    uint32_t request_sequence;   /* 本次 pair_request 占用的可靠 sequence（T1 ④ 精确匹配） */
    uint32_t confirm_sequence;   /* 本次 pair_confirm 占用的可靠 sequence */
    uint32_t rebind_sequences[TX_LINK_REQ_ATTEMPTS_L1];
    uint8_t rebind_attempt_count;
    uint32_t rebind_started_ms;

    /* 候选发现策略。auto_single_candidate 由产品 glue 显式启用；
     * discovered_candidate_count 按 0/1/2 饱和计数，2 表示至少两个不同 MAC。
     * candidate_first_seen_ms 是首个候选的观察窗原点，不被重复广播刷新。 */
    bool auto_single_candidate;
    uint8_t discovered_candidate_count;
    uint32_t candidate_first_seen_ms;

    /* 提升前的旧链路保护。peer_modified 在首个 DEL/ADD 计划产出时即置位，
     * 因为 glue 可能在计划中途失败；recovery_report_failure=false 表示用户取消，
     * 恢复成功后回 IDLE 而不是 FAILED。 */
    bool business_suspended;
    bool peer_modified;
    bool recovery_report_failure;
    /* T8/T9 候选未提交回滚：丢弃 PENDING、恢复旧 active peer 后进入
     * T_TX_ROLLBACK_RETRY（而不是直接 FAILED）。有旧代时置位。 */
    bool recovery_to_rollback_retry;
    uint16_t recovery_error;

    /* 候选与世代 */
    uint32_t gen_candidate;
    uint8_t candidate_lmk[AGENT_PROTOCOL_LMK_SIZE];
    uint32_t pending_link_session;
    uint8_t channel_from_response;
    uint32_t pending_prev_gen;   /* 提交前的 active_gen，无则 0（I5） */

    /* 时间轴：t0 = TX 发出首个 pair_confirm 的时刻 */
    bool t0_valid;
    uint32_t t0_ms;
    uint32_t request_started_ms;
    uint8_t request_round;
    uint8_t request_attempt_in_round;
    uint32_t last_request_ms;
    uint8_t confirm_round;
    uint8_t confirm_attempt_in_round;
    uint32_t last_confirm_ms;
    /* 兜底期（T7/L2）的 12 次 link_request 由 tx_link 按 §4.1.3（3）时刻表
     * 自行驱动，TX-PAIR 只负责窗口终点判定，不再维护轮次计数。 */

    /* 回滚重试 */
    uint32_t rollback_start_ms;      /* t_rb：实际进入回滚的时刻，重试时刻表原点 */
    uint32_t rollback_retry_count;   /* N = tx_rollback_retry_count(S) */
    uint32_t rollback_s_ms;          /* S = D_PVL_COMMIT + D_RB */
    uint32_t rollback_retry_index;   /* k */
    uint32_t last_rollback_retry_ms;
    bool rollback_retry_exhausted;
    uint32_t rollback_gen;           /* 回滚后使用的旧代世代 */
    uint8_t rollback_lmk[AGENT_PROTOCOL_LMK_SIZE];
    bool rollback_lmk_valid;

    /* T8 结果 */
    bool bond_verified;
    tx_txn_kind_t rollback_kind;     /* 实际选用的 J2 或 J4 */

    /* 统计 */
    uint32_t pair_start_count;
    uint32_t pair_auto_confirm_count;
    uint32_t pair_success_count;
    uint32_t pair_fail_count;
    uint32_t pair_late_response_count;  /* T1 四项校验任一不符 */
    /* pair_response 通过 T1 全部校验、但 result != ACCEPT（候选被拒）的次数。
     * 与 pair_late_response_count 分开：后者只统计 T1 校验失败/迟到响应。 */
    uint32_t pair_reject_count;
    uint32_t pair_request_timeout_count;  /* L1：12 次 pair_request 全失败 */
    uint32_t pair_confirm_timeout_count;
    uint32_t pair_fallback_used_count;
    uint32_t pair_rollback_count;
    uint32_t peer_swap_recover_count;
    uint32_t stack_restart_count;
    uint16_t last_error;

    bool notify_success;
    bool notify_failure;

    tx_hooks_t hooks;
    uint32_t rng_state;
} tx_pair_t;

void tx_pair_init(tx_pair_t *pair, const tx_hooks_t *hooks);

/*
 * 用户授权进入配对。已绑定且 READY 时先经当前加密会话发送 rebind_request；
 * 其他情况暂停旧建链并进入 SCAN。旧 peer MAC 不会被当作已确认的新目标。
 */
void tx_pair_start(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                   tx_outbox_t *outbox);

/* 产品策略：启用后，首个候选经过 TX_PAIR_UNIQUE_WINDOW_MS 仍无其他 MAC，
 * 自动走与 tx_pair_confirm_target() 完全相同的明文 peer 准备路径。
 * 默认关闭；多候选始终保持人工确认。 */
void tx_pair_set_auto_single_candidate(tx_pair_t *pair, bool enabled);

/* 已指定目标仍进入候选状态；是否自动确认由上述产品策略决定。 */
void tx_pair_start_with_target(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                               const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE],
                               tx_outbox_t *outbox);

/* 用户确认 AWAIT_CONFIRM 中的候选：先产出 DEL/ADD 明文 peer 计划，
 * 计划成功结算后才发送首个 pair_request。 */
bool tx_pair_confirm_target(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                            tx_outbox_t *outbox, tx_op_plan_t *plan);

/* 取消提升前事务；若 peer 已被改动，先恢复旧 active peer，再恢复旧建链。 */
void tx_pair_cancel(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                    tx_outbox_t *outbox, tx_op_plan_t *plan);

tx_pair_state_t tx_pair_state(const tx_pair_t *pair);
bool tx_pair_is_busy(const tx_pair_t *pair);
uint16_t tx_pair_last_error(const tx_pair_t *pair);
bool tx_pair_take_success_notify(tx_pair_t *pair);
bool tx_pair_take_failure_notify(tx_pair_t *pair);

/*
 * 周期推进。内部处理 T5 的 3×4 发送表、T7/L2 的兜底时刻表、
 * T_TX_ROLLBACK_RETRY 的 t_k 时刻表，以及各级超时。
 * plan 用于产出 NVS/peer 副作用；outbox 用于产出发包。
 */
void tx_pair_tick(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                  tx_outbox_t *outbox, tx_op_plan_t *plan);

/* 收 pair_advertise：SCAN 锁定首个候选并进入 AWAIT_CONFIRM；AWAIT_CONFIRM
 * 继续监听不同 MAC，以区分唯一候选与多候选。这里不改 peer、不发请求；
 * 唯一候选由 tx_pair_tick() 在观察窗结束后自动确认。 */
void tx_pair_handle_advertise(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                              const agent_packet_header_t *header,
                              const agent_pair_advertise_payload_t *payload,
                              tx_outbox_t *outbox);

/* 收 pair_response：执行 T1 四项校验，通过后进 T2/T3/T4。 */
void tx_pair_handle_response(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                             const agent_packet_header_t *header,
                             const agent_pair_response_payload_t *payload,
                             const uint8_t source_mac[AGENT_PROTOCOL_MAC_SIZE],
                             tx_outbox_t *outbox, tx_op_plan_t *plan);

/* 收 ack：T6 判 bond_generation 是否等于 gen_candidate。 */
void tx_pair_handle_ack(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                        const agent_packet_header_t *header,
                        const agent_ack_payload_t *payload,
                        tx_outbox_t *outbox, tx_op_plan_t *plan);

/*
 * 收 link_ack：L3 兜底确认。
 * bond_generation == gen_candidate → 配对成功、bond_verified = true（T8）；
 * != gen_candidate → 丢弃 PENDING、按 T4 逆序恢复 peer（T8 失败分支）。
 */
void tx_pair_handle_link_ack(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                             const agent_packet_header_t *header,
                             const agent_link_ack_payload_t *payload,
                             tx_outbox_t *outbox, tx_op_plan_t *plan);

/* glue 执行完 plan 后回报。失败时按 T4 逆序恢复或上报硬件错误。 */
void tx_pair_apply_ops_result(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                              tx_outbox_t *outbox, const tx_op_result_t *result,
                              tx_op_plan_t *next_plan);

/*
 * T4 换钥失败的恢复：peer 恢复失败时必须重启无线栈，
 * 不得停留在「peer 已删除」的裸态。
 */
void tx_pair_recover_peer(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                          tx_op_plan_t *plan);

/*
 * 回滚重试次数与 S 的运行时配置。
 * 默认 S = TX_S_NOMINAL_MS(600) → N = 7。
 * S ≥ 5500 ms 时 tx_rollback_retry_count() 返回 0，本函数把状态置为
 * TX_PAIR_STATE_SAFE_RECOVERY 并置 last_error，因为该时间轴已不成立、
 * 必须重新设计，不得直接调大常量。
 */
void tx_pair_configure_rollback(tx_pair_t *pair, uint32_t s_ms);

#ifdef __cplusplus
}
#endif

#endif /* TX_PAIR_H */
