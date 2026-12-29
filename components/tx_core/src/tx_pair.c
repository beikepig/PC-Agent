/*
 * TX-PAIR 实现：配对事务 T1～T9 与四级恢复 L1～L4
 * （协议 V1.8 §6.9/§6.9.1.2/§6.9.1.8 PVL/§6.9.3.2，详设 V2.7 §15.10）。
 *
 * 纯 C，不含任何 ESP-IDF 头。NVS 与 esp_now peer 副作用经 tx_op_plan_t 产出，
 * 由 glue 顺序执行后用 tx_op_result_t 回报。
 *
 * 时间轴原点唯一定义：t0 = TX 发出首个 pair_confirm 的时刻。
 * 所有兜底与回滚时刻都相对 t0 计算，禁止把各定时器相对偏移相加当绝对时间轴。
 */

#include "tx_pair.h"

#include <string.h>

/* ---------------- 内部辅助 ---------------- */

static uint32_t pair_now(const tx_pair_t *pair)
{
    if (pair->hooks.now_ms != NULL) {
        return pair->hooks.now_ms(pair->hooks.user);
    }
    return 0u;
}

static uint32_t pair_next_nonce(tx_pair_t *pair)
{
    uint32_t nonce = 0u;
    if (pair->hooks.random32 != NULL) {
        nonce = pair->hooks.random32(pair->hooks.user);
    } else {
        nonce = tx_lcg_next(&pair->rng_state);
    }
    if (nonce == 0u) {
        nonce = tx_lcg_next(&pair->rng_state);
        if (nonce == 0u) {
            nonce = 1u;
        }
    }
    return nonce;
}

static void pair_plan_clear(tx_op_plan_t *plan)
{
    if (plan != NULL) {
        memset(plan, 0, sizeof(*plan));
    }
}

static void pair_set_state(tx_pair_t *pair, tx_pair_state_t state)
{
    pair->state = state;
}

static void pair_fail(tx_pair_t *pair, uint16_t error)
{
    pair->last_error = error;
    pair->pair_fail_count++;
    pair->notify_failure = true;
    pair_set_state(pair, TX_PAIR_STATE_FAILED);
}

static bool pair_mac_equal(const uint8_t *a, const uint8_t *b)
{
    return a != NULL && b != NULL &&
           tx_secure_equal(a, b, AGENT_PROTOCOL_MAC_SIZE);
}

/* 恢复旧 active 对应的易失链路配置。只有旧业务链路确实被配对暂停时，
 * 才重新发起常规建链；在线 rebind 等待用户确认期间的原 READY 会话不受影响。 */
static void pair_restore_old_link(tx_pair_t *pair, tx_bond_t *bond,
                                  tx_link_t *link, tx_outbox_t *outbox,
                                  tx_op_plan_t *plan)
{
    const tx_bond_record_t *active = tx_bond_active(bond);

    if (link == NULL) {
        return;
    }
    if (active != NULL) {
        tx_link_set_peer(link, active->mac, active->generation);
        if (pair->business_suspended) {
            tx_link_start(link, 0u, TX_LINK_REQ_ATTEMPTS_L1, outbox, plan);
        }
    } else {
        tx_link_clear_peer(link);
        tx_link_stop(link, outbox);
    }
    pair->business_suspended = false;
    pair->peer_modified = false;
    pair->peer_state = (active != NULL) ? TX_PAIR_PEER_ACTIVE
                                        : TX_PAIR_PEER_NONE;
}

static void pair_finish_precommit(tx_pair_t *pair, tx_bond_t *bond,
                                  tx_link_t *link, tx_outbox_t *outbox,
                                  tx_op_plan_t *plan)
{
    bool report_failure = pair->recovery_report_failure;
    uint16_t error = pair->recovery_error;
    bool to_rollback_retry = pair->recovery_to_rollback_retry;
    const tx_bond_record_t *active =
        (bond != NULL) ? tx_bond_active(bond) : NULL;

    if (to_rollback_retry && active != NULL) {
        /* T8/T9 未提交换绑回滚：peer 恢复为 active_gen 指向的世代（旧代），
         * 不立即启动常规建链；由 ROLLBACK_RETRY 的 t_k 时刻表首发旧代
         * link_request（T_TX_ROLLBACK_RETRY 首次立即）。 */
        if (link != NULL) {
            tx_link_set_peer(link, active->mac, active->generation);
        }
        pair->business_suspended = false;
        pair->peer_modified = false;
        pair->peer_state = TX_PAIR_PEER_ACTIVE;
    } else {
        pair_restore_old_link(pair, bond, link, outbox, plan);
    }
    if (bond != NULL && bond->gen_candidate == pair->gen_candidate) {
        bond->gen_candidate = 0u;
    }
    pair->pending_prev_gen = 0u;
    pair->pending_link_session = 0u;
    pair->channel_from_response = 0u;
    pair->gen_candidate = 0u;
    pair->rx_mac_valid = false;
    pair->discovered_candidate_count = 0u;
    pair->candidate_first_seen_ms = 0u;
    memset(pair->candidate_lmk, 0, sizeof(pair->candidate_lmk));
    pair->bond_verified = false;
    pair->recovery_to_rollback_retry = false;
    if (to_rollback_retry && active != NULL) {
        pair->last_error = AGENT_AIR_ERR_NONE;
        pair->rollback_retry_count = tx_rollback_retry_count(pair->rollback_s_ms);
        if (pair->rollback_retry_count == 0u) {
            pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
            pair_set_state(pair, TX_PAIR_STATE_SAFE_RECOVERY);
            return;
        }
        pair->rollback_retry_index = 0u;
        pair->rollback_retry_exhausted = false;
        pair_set_state(pair, TX_PAIR_STATE_ROLLBACK_RETRY);
        return;
    }
    if (report_failure) {
        pair_fail(pair, error);
    } else {
        pair->last_error = AGENT_AIR_ERR_NONE;
        pair_set_state(pair, TX_PAIR_STATE_IDLE);
    }
}

static void pair_precommit_safe_recovery(tx_pair_t *pair, uint16_t error)
{
    /* 清理失败时不得恢复旧链路并宣称成功：候选记录或 peer 的实际状态尚未
     * 收敛。保留错误与失败通知，等待显式恢复/重启后的 CRC-R 处理。 */
    pair_fail(pair, error);
    pair_set_state(pair, TX_PAIR_STATE_SAFE_RECOVERY);
}

static void pair_continue_precommit(tx_pair_t *pair, tx_bond_t *bond,
                                    tx_link_t *link, tx_outbox_t *outbox,
                                    tx_op_plan_t *plan)
{
    /* peer 已恢复（或从未修改）后，再逐段废弃尚未提升的 PENDING。
     * tx_bond_discard_pending() 第一次产出 DELETE_PENDING+COMMIT，成功结算后
     * 第二次产出 ERASED+COMMIT；不得把两段压成一次不可掉电区分的写操作。 */
    if (pair->gen_candidate != 0u) {
        if (!tx_bond_discard_pending(bond, pair->gen_candidate, plan)) {
            pair_precommit_safe_recovery(pair, AGENT_AIR_ERR_NVS_FAIL);
            return;
        }
        if (plan != NULL && plan->count != 0u) {
            pair_set_state(pair, TX_PAIR_STATE_PRECOMMIT_RECOVERY);
            return;
        }
    }
    pair_finish_precommit(pair, bond, link, outbox, plan);
}

static bool pair_candidate_record_present(const tx_pair_t *pair,
                                          const tx_bond_t *bond)
{
    if (pair == NULL || bond == NULL || pair->gen_candidate == 0u) {
        return false;
    }
    /* Include CRC-invalid slots: discard must reject them, not bypass recovery. */
    for (uint32_t i = 0u; i < TX_BOND_SLOTS; ++i) {
        if (bond->slots[i].present &&
            bond->slots[i].generation == pair->gen_candidate) {
            return true;
        }
    }
    return false;
}

static void pair_begin_precommit_recovery(tx_pair_t *pair, tx_bond_t *bond,
                                          tx_link_t *link, tx_outbox_t *outbox,
                                          tx_op_plan_t *plan, uint16_t error,
                                          bool report_failure)
{
    pair_plan_clear(plan);
    pair->recovery_error = error;
    pair->recovery_report_failure = report_failure;
    pair->last_error = error;

    if (!pair->peer_modified && !pair_candidate_record_present(pair, bond)) {
        /* 在线 rebind 没有 peer/PENDING 副作用时，原 READY 会话保持运行。 */
        pair_finish_precommit(pair, bond, link, outbox, plan);
        return;
    }

    /* 旧 active peer 与候选 NVS 记录均收敛前，旧链路必须保持停止。 */
    pair->business_suspended = true;
    tx_link_stop(link, outbox);
    pair_set_state(pair, TX_PAIR_STATE_PRECOMMIT_RECOVERY);
    if (pair->peer_modified) {
        tx_pair_recover_peer(pair, bond, link, plan);
        if (plan == NULL || plan->count == 0u) {
            pair->stack_restart_count++;
            pair_precommit_safe_recovery(pair, AGENT_AIR_ERR_AUTH_FAIL);
        }
        return;
    }
    pair_continue_precommit(pair, bond, link, outbox, plan);
}

static void pair_abort_precommit(tx_pair_t *pair, tx_bond_t *bond,
                                 tx_link_t *link, tx_outbox_t *outbox,
                                 tx_op_plan_t *plan, uint16_t error)
{
    pair_begin_precommit_recovery(pair, bond, link, outbox, plan, error, true);
}

/* 发送一次在线 rebind_request；ACK 必须匹配本次分配的可靠序号。 */
static bool pair_send_rebind(tx_pair_t *pair, tx_link_t *link,
                             tx_outbox_t *outbox)
{
    agent_rebind_request_payload_t payload;
    uint8_t encoded[4];
    uint32_t sequence;

    if (pair->rebind_attempt_count >= TX_LINK_REQ_ATTEMPTS_L1) {
        return false;
    }
    memset(&payload, 0, sizeof(payload));
    payload.reason = (uint8_t)AGENT_REBIND_REASON_USER_REQUEST;
    if (agent_protocol_encode_rebind_request(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    if (!tx_link_send_reliable(link, AGENT_MSG_REBIND_REQUEST, encoded,
                               (uint16_t)sizeof(encoded), TX_PRIORITY_CRITICAL,
                               outbox)) {
        return false;
    }
    sequence = link->reliable_sequence;
    pair->rebind_sequences[pair->rebind_attempt_count] = sequence;
    pair->rebind_attempt_count++;
    return true;
}

static bool pair_rebind_sequence_matches(const tx_pair_t *pair, uint32_t sequence)
{
    for (uint8_t i = 0u; i < pair->rebind_attempt_count; ++i) {
        if (pair->rebind_sequences[i] == sequence) {
            return true;
        }
    }
    return false;
}

/* 发送一次 pair_request，记录占用的可靠序号供 T1 ④ 精确匹配。 */
static bool pair_send_request(tx_pair_t *pair, tx_link_t *link,
                              tx_outbox_t *outbox)
{
    agent_pair_request_payload_t payload;
    uint8_t encoded[16];

    memset(&payload, 0, sizeof(payload));
    payload.tx_nonce = pair->tx_nonce;
    memcpy(payload.device_mac, link->config.self_mac, AGENT_PROTOCOL_MAC_SIZE);
    payload.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    payload.capability_bitmap = link->config.capability_bitmap;

    if (agent_protocol_encode_pair_request(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    if (!tx_link_send_reliable(link, AGENT_MSG_PAIR_REQUEST, encoded,
                               (uint16_t)sizeof(encoded), TX_PRIORITY_CRITICAL,
                               outbox)) {
        return false;
    }
    pair->request_sequence = link->reliable_sequence;
    return true;
}

/* 发送一次 pair_confirm（T5）。 */
static bool pair_send_confirm(tx_pair_t *pair, tx_link_t *link,
                              tx_outbox_t *outbox)
{
    agent_pair_confirm_payload_t payload;
    uint8_t encoded[8];

    memset(&payload, 0, sizeof(payload));
    payload.link_session_id = pair->pending_link_session;
    payload.tx_nonce = pair->tx_nonce;

    if (agent_protocol_encode_pair_confirm(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    if (!tx_link_send_reliable(link, AGENT_MSG_PAIR_CONFIRM, encoded,
                               (uint16_t)sizeof(encoded), TX_PRIORITY_CRITICAL,
                               outbox)) {
        return false;
    }
    pair->confirm_sequence = link->reliable_sequence;
    return true;
}

/*
 * 3 轮 × 4 次事务时刻表（协议 §4.1.3）：第 i 次发送（i 从 0 起，i == 已发送次数）
 * 落在 (i / 4) × 600 ms + (i % 4) × 100 ms，即
 *   0/100/200/300、600/700/800/900、1200/1300/1400/1500，共 12 次；
 * 末次在 1500 ms，再等一个 T_ACK 余量 100 ms → 1600 ms 判事务失败。
 * pair_request（原点＝发起配对）与 pair_confirm（原点＝t0）共用本表。
 *
 * 不得改用「round × 600 + attempt_in_round × 100」计算下一次时刻：
 * attempt_in_round 到 4 之后该式给出 round × 600 + 400，会把第 2/3 轮起点
 * 提前到 400/1000 ms，与协议的 600/1200 ms 不符。
 */
static uint32_t pair_schedule_offset_ms(uint32_t sent_count)
{
    return (sent_count / TX_PAIR_CONFIRM_PER_ROUND) * TX_PAIR_CONFIRM_ROUND_MS +
           (sent_count % TX_PAIR_CONFIRM_PER_ROUND) * TX_PAIR_CONFIRM_INTERVAL_MS;
}

/*
 * 兜底 link_request（L2）的 12 次发送时刻表由 tx_link 自己按
 * link_l2_schedule_offset_ms() 驱动（协议 §4.1.3（3）：1600/1700/1800/1900、
 * 2200/2300/2400/2500、2800/2900/3000/3100 ms，全部相对 t0）。
 * TX-PAIR 不得反复调用 tx_link_start() 来驱动它 —— 那会每次重置
 * reliable_sequence 与 sent_count，12 次全变成 sequence = 1，
 * sent_sequences[] 里永远只有一项，晚到的 link_ack 一律被拒。
 */

/* T3 + T4：NVS 先行写 PENDING，再确定性换钥。
 * 顺序固定：NVS_WRITE_PENDING → NVS_COMMIT → ESPNOW_DEL_PEER → ESPNOW_ADD_PEER。
 * commit 失败不得触碰 peer。 */
static void pair_begin_commit(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                              tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    pair_plan_clear(plan);
    pair->pending_prev_gen = tx_bond_active_generation(bond);
    pair->peer_state = TX_PAIR_PEER_CANDIDATE;
    pair_set_state(pair, TX_PAIR_STATE_COMMITTING);

    if (!tx_bond_write_pending(bond, pair->rx_mac, pair->candidate_lmk,
                               pair->pending_link_session, pair->gen_candidate,
                               pair->channel_from_response, plan)) {
        pair_abort_precommit(pair, bond, link, outbox, plan,
                             AGENT_AIR_ERR_NVS_FAIL);
        return;
    }
    /* tx_bond_write_pending 已写入 WRITE_PENDING → COMMIT；
     * 这里追加确定性换钥的两个 peer 副作用。 */
    if (plan == NULL || plan->count + 2u > TX_MAX_OPS) {
        /*
         * 计划装不下 DEL_PEER / ADD_PEER 时**不得**静默跳过后继续走 T5：
         * 那样 pair_confirm 会在 peer 仍持旧 LMK 的情况下加密发出，RX 必然
         * 解密失败（协议 §6.9 步骤 4 强制顺序）。按「首失败即停」处理。
         * 错误码：§10.1 把「op 计划溢出」列为码 8 TXN_PLAN_OVERFLOW，但
         * agent_protocol.h 的 agent_air_error_t 与 §10.1 的编号并不对应
         * （见一致性核对记录），这里取语义最接近的 QUEUE_OVERFLOW。
         */
        pair_abort_precommit(pair, bond, link, outbox, plan,
                             AGENT_AIR_ERR_QUEUE_OVERFLOW);
        return;
    }
    {
        tx_op_plan_entry_t *del = &plan->entries[plan->count];
        memset(del, 0, sizeof(*del));
        del->op = TX_OP_ESPNOW_DEL_PEER;
        del->generation = pair->gen_candidate;
        memcpy(del->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);
        plan->count++;

        tx_op_plan_entry_t *add = &plan->entries[plan->count];
        memset(add, 0, sizeof(*add));
        add->op = TX_OP_ESPNOW_ADD_PEER;
        add->generation = pair->gen_candidate;
        memcpy(add->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);
        add->lmk = pair->candidate_lmk;
        add->channel = pair->channel_from_response;
        plan->count++;
    }
    /*
     * 协议 §4.3：`pair_confirm` 的公共头 `session` 必须等于 `pair_response`
     * 下发的 `link_session_id`（非零），而 T5 经 tx_link_send_reliable() →
     * link_enqueue() 统一取 link->link_session_id。旧实现从不把该值写进
     * link，导致 pair_confirm 的公共头 session 恒为 0，RX 侧
     * 「公共头与负载 session 不一致 → 整包丢弃」的冗余校验会直接拒收。
     * 第 9 步的 tx_link_start(link, 0u, ...) 会再把它复位为 0。
     */
    if (link != NULL) {
        link->link_session_id = pair->pending_link_session;
    }
}

/* 进入 T7/L2 兜底：用新 LMK 发 link_request，session 必须为 0（走 PVL）。 */
static void pair_begin_fallback(tx_pair_t *pair, tx_link_t *link,
                                tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    pair->pair_fallback_used_count++;
    pair_set_state(pair, TX_PAIR_STATE_FALLBACK_LINK);
    /* link_session_id 必须为 0、新 tx_nonce；attempt_limit 用 L2 = 12。
     * 本调用发出兜底窗口的**第 1 次** link_request（t0+1600），其余 11 次
     * 由 tx_link_tick() 按 L2 时刻表续发，全程共用同一 tx_nonce 与序号空间。 */
    tx_link_start(link, 0u, TX_LINK_REQ_ATTEMPTS_L2, outbox, plan);
}

/* 回滚分派：候选已提交（T6/J1 后 active_gen == gen_candidate）→
 * backup_gen != 0 走 J2、backup_gen == 0 走 J4；候选未提交（T8/T9 的
 * FALLBACK_LINK 分支）→ 丢弃 PENDING、恢复旧 active peer，有旧代则进入
 * T_TX_ROLLBACK_RETRY，无旧代则回未绑定态（协议 §6.9.2 L3/L4）。 */
static void pair_begin_rollback(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                                tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    bool committed;

    pair_plan_clear(plan);
    pair->pair_rollback_count++;
    /* t_rb：回滚重试时刻表的原点。T9 分支此时为 t0+4600，T8 分支为实际收到
     * 世代不符 link_ack 的时刻（1600 ≤ t_rb ≤ 4600），二者不得混用 t0。 */
    pair->rollback_start_ms = pair_now(pair);

    committed = pair->gen_candidate != 0u &&
                tx_bond_active_generation(bond) == pair->gen_candidate;
    if (!committed) {
        pair->rollback_kind = TX_TXN_NONE;
        pair_set_state(pair, TX_PAIR_STATE_ROLLBACK);
        pair->recovery_to_rollback_retry = (pair->pending_prev_gen != 0u);
        pair_begin_precommit_recovery(pair, bond, link, outbox, plan,
                                      pair->pending_prev_gen != 0u
                                          ? AGENT_AIR_ERR_NONE
                                          : AGENT_AIR_ERR_AUTH_FAIL,
                                      pair->pending_prev_gen == 0u);
        return;
    }

    pair_set_state(pair, TX_PAIR_STATE_ROLLBACK);
    pair->rollback_kind = tx_bond_rollback(bond, plan);
    if (pair->rollback_kind == TX_TXN_NONE) {
        pair_fail(pair, AGENT_AIR_ERR_NVS_FAIL);
        return;
    }
    /* 回滚重试参数：N = tx_rollback_retry_count(S)。 */
    pair->rollback_retry_count = tx_rollback_retry_count(pair->rollback_s_ms);
    if (pair->rollback_retry_count == 0u) {
        /* S ≥ 5500 ms：本时间轴不成立，必须重新设计，不得直接调大常量。 */
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        pair_set_state(pair, TX_PAIR_STATE_SAFE_RECOVERY);
        return;
    }
    pair->rollback_retry_index = 0u;
    pair->rollback_retry_exhausted = false;
}

/* ---------------- 生命周期 ---------------- */

void tx_pair_init(tx_pair_t *pair, const tx_hooks_t *hooks)
{
    if (pair == NULL) {
        return;
    }
    memset(pair, 0, sizeof(*pair));
    pair->state = TX_PAIR_STATE_IDLE;
    pair->peer_state = TX_PAIR_PEER_NONE;
    pair->rollback_s_ms = TX_S_NOMINAL_MS;
    pair->rollback_retry_count = tx_rollback_retry_count(TX_S_NOMINAL_MS);
    if (hooks != NULL) {
        pair->hooks = *hooks;
    }
    pair->rng_state = 0x87654321u;
}

void tx_pair_start(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                   tx_outbox_t *outbox)
{
    if (pair == NULL || bond == NULL || link == NULL || outbox == NULL ||
        tx_pair_is_busy(pair)) {
        return;
    }

    /* 只清事务字段，统计、hooks 与持久化 Bond 全部保留。 */
    pair->pair_start_count++;
    pair->rx_mac_valid = false;
    pair->discovered_candidate_count = 0u;
    pair->candidate_first_seen_ms = 0u;
    pair->tx_nonce = pair_next_nonce(pair);
    pair->request_sequence = 0u;
    pair->confirm_sequence = 0u;
    pair->rebind_attempt_count = 0u;
    memset(pair->rebind_sequences, 0, sizeof(pair->rebind_sequences));
    pair->gen_candidate = tx_bond_active_generation(bond) + 1u;
    if (pair->gen_candidate == 0u) {
        pair->gen_candidate = 1u;
    }
    memset(pair->candidate_lmk, 0, sizeof(pair->candidate_lmk));
    pair->pending_link_session = 0u;
    pair->pending_prev_gen = 0u;
    pair->channel_from_response = 0u;
    pair->bond_verified = false;
    pair->notify_success = false;
    pair->notify_failure = false;
    pair->last_error = AGENT_AIR_ERR_NONE;
    pair->request_round = 0u;
    pair->request_attempt_in_round = 0u;
    pair->confirm_round = 0u;
    pair->confirm_attempt_in_round = 0u;
    pair->t0_valid = false;
    pair->rollback_s_ms = TX_S_NOMINAL_MS;
    pair->peer_state = TX_PAIR_PEER_NONE;
    pair->business_suspended = false;
    pair->peer_modified = false;
    pair->recovery_to_rollback_retry = false;
    pair->recovery_report_failure = false;
    pair->recovery_error = AGENT_AIR_ERR_NONE;

    if (tx_bond_is_bonded(bond) && tx_link_is_ready(link)) {
        /* 在线重绑：旧加密会话保持运行，先让 RX 开 60 s 配对窗。 */
        pair->rebind_started_ms = pair_now(pair);
        pair_set_state(pair, TX_PAIR_STATE_REBIND_REQUEST);
        if (!pair_send_rebind(pair, link, outbox)) {
            pair_fail(pair, AGENT_AIR_ERR_QUEUE_OVERFLOW);
        }
        return;
    }

    /* 离线/未绑定：旧 LINK_REQUEST/RETRY/BACKOFF 不得与发现事务并发。
     * 这里只清易失配置；旧 active Bond 与其 NVS 记录原样保留。 */
    pair->business_suspended = true;
    tx_link_stop(link, outbox);
    tx_link_clear_peer(link);
    pair->request_started_ms = pair_now(pair);
    pair_set_state(pair, TX_PAIR_STATE_SCAN);
}

void tx_pair_set_auto_single_candidate(tx_pair_t *pair, bool enabled)
{
    if (pair != NULL) {
        pair->auto_single_candidate = enabled;
    }
}

void tx_pair_start_with_target(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                               const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE],
                               tx_outbox_t *outbox)
{
    if (pair == NULL || rx_mac == NULL || link == NULL) {
        return;
    }
    tx_pair_start(pair, bond, link, outbox);
    if (pair->state == TX_PAIR_STATE_SCAN) {
        memcpy(pair->rx_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
        pair->rx_mac_valid = true;
        pair->discovered_candidate_count = 1u;
        pair->candidate_first_seen_ms = pair_now(pair);
        pair_set_state(pair, TX_PAIR_STATE_AWAIT_CONFIRM);
    }
}

bool tx_pair_confirm_target(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                            tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    const tx_bond_record_t *active;
    tx_op_plan_entry_t *entry;

    if (pair == NULL || bond == NULL || link == NULL || outbox == NULL ||
        plan == NULL || pair->state != TX_PAIR_STATE_AWAIT_CONFIRM ||
        !pair->rx_mac_valid) {
        return false;
    }

    pair_plan_clear(plan);
    pair->business_suspended = true;
    tx_link_stop(link, outbox);
    pair_set_state(pair, TX_PAIR_STATE_PREPARING_PEER);
    /* 必须在计划执行前置位：glue 可能只完成 DEL 就失败。 */
    pair->peer_modified = true;
    active = tx_bond_active(bond);

    /* 候选与旧 active 不同 MAC 时，两者分别处理；不得用候选 MAC 去“恢复”
     * 旧 peer，否则失败后会留下旧 peer 已删除、候选仍是明文的状态。 */
    if (active != NULL && !pair_mac_equal(active->mac, pair->rx_mac)) {
        if (plan->count >= TX_MAX_OPS) {
            goto overflow;
        }
        entry = &plan->entries[plan->count++];
        memset(entry, 0, sizeof(*entry));
        entry->op = TX_OP_ESPNOW_DEL_PEER;
        entry->generation = active->generation;
        memcpy(entry->mac, active->mac, AGENT_PROTOCOL_MAC_SIZE);
    }
    if (plan->count + 2u > TX_MAX_OPS) {
        goto overflow;
    }
    entry = &plan->entries[plan->count++];
    memset(entry, 0, sizeof(*entry));
    entry->op = TX_OP_ESPNOW_DEL_PEER;
    entry->generation = tx_bond_active_generation(bond);
    memcpy(entry->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);

    entry = &plan->entries[plan->count++];
    memset(entry, 0, sizeof(*entry));
    entry->op = TX_OP_ESPNOW_ADD_PEER;
    entry->generation = 0u;
    memcpy(entry->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    entry->channel = (link->config.channel_pc != 0u)
                         ? link->config.channel_pc
                         : TX_CHANNEL_DISCOVERY;
    entry->lmk = NULL; /* PAIR_REQUEST 的唯一合法 peer 形态。 */
    return true;

overflow:
    pair_abort_precommit(pair, bond, link, outbox, plan,
                         AGENT_AIR_ERR_QUEUE_OVERFLOW);
    return false;
}

void tx_pair_cancel(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                    tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    if (pair == NULL || bond == NULL || link == NULL || outbox == NULL) {
        return;
    }
    if (pair->state == TX_PAIR_STATE_VERIFIED ||
        pair->state == TX_PAIR_STATE_FAILED) {
        pair_set_state(pair, TX_PAIR_STATE_IDLE);
        return;
    }
    switch (pair->state) {
    case TX_PAIR_STATE_REBIND_REQUEST:
    case TX_PAIR_STATE_SCAN:
    case TX_PAIR_STATE_AWAIT_CONFIRM:
    case TX_PAIR_STATE_REQUEST_SENT:
        /* V2.7：提升前取消不写 Bond journal、不改 active/backup 指针。 */
        pair_begin_precommit_recovery(pair, bond, link, outbox, plan,
                                      AGENT_AIR_ERR_NONE, false);
        break;
    case TX_PAIR_STATE_PREPARING_PEER:
        /* 目标 glue 同步执行计划，正常不会在本状态穿插 UI 取消。
         * 若调用方确实取消，按同一恢复边界处理，不假定 DEL/ADD 尚未执行。 */
        pair_begin_precommit_recovery(pair, bond, link, outbox, plan,
                                      AGENT_AIR_ERR_NONE, false);
        break;
    default:
        /* T3 已开始或 T6 已提升后不能用非 journal 取消代替协议回滚。 */
        break;
    }
}

tx_pair_state_t tx_pair_state(const tx_pair_t *pair)
{
    if (pair == NULL) {
        return TX_PAIR_STATE_IDLE;
    }
    return pair->state;
}

bool tx_pair_is_busy(const tx_pair_t *pair)
{
    if (pair == NULL) {
        return false;
    }
    return pair->state != TX_PAIR_STATE_IDLE &&
           pair->state != TX_PAIR_STATE_VERIFIED &&
           pair->state != TX_PAIR_STATE_FAILED &&
           pair->state != TX_PAIR_STATE_SAFE_RECOVERY;
}

uint16_t tx_pair_last_error(const tx_pair_t *pair)
{
    if (pair == NULL) {
        return 0u;
    }
    return pair->last_error;
}

bool tx_pair_take_success_notify(tx_pair_t *pair)
{
    if (pair == NULL || !pair->notify_success) {
        return false;
    }
    pair->notify_success = false;
    return true;
}

bool tx_pair_take_failure_notify(tx_pair_t *pair)
{
    if (pair == NULL || !pair->notify_failure) {
        return false;
    }
    pair->notify_failure = false;
    return true;
}

/* ---------------- 周期推进 ---------------- */

void tx_pair_tick(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                  tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    if (pair == NULL) {
        return;
    }
    uint32_t now = pair_now(pair);

    switch (pair->state) {
    case TX_PAIR_STATE_REBIND_REQUEST: {
        uint32_t elapsed = tx_elapsed_ms(now, pair->rebind_started_ms);
        if (pair->rebind_attempt_count < TX_LINK_REQ_ATTEMPTS_L1) {
            if (elapsed >= (uint32_t)pair->rebind_attempt_count *
                               TX_LINK_REQ_INTERVAL_MS) {
                if (!pair_send_rebind(pair, link, outbox)) {
                    pair_fail(pair, AGENT_AIR_ERR_QUEUE_OVERFLOW);
                }
            }
        } else if (elapsed >= TX_T_ACK_MS) {
            /* 旧 READY 会话未被停止，失败只结束本次重绑授权请求。 */
            pair_fail(pair, AGENT_AIR_ERR_LINK_LOSS);
        }
        break;
    }

    case TX_PAIR_STATE_REQUEST_SENT: {
        /*
         * L1（协议 §4.1.3）：3 轮 × 4 次 = 12 次 pair_request，轮起点
         * request_started_ms + 0/600/1200 ms，各轮 100 ms × 4，
         * T_PAIR_REQUEST_TXN = 1600 ms 后放弃。
         * 旧实现按「距上次发送 ≥ 100 ms」累加：既没有轮起点结构，也没有事务
         * 总预算，tick 稍慢就会把 12 次拉长到远超 1600 ms，且超时计数器误用
         * pair_confirm_timeout_count。
         */
        uint32_t elapsed = tx_elapsed_ms(now, pair->request_started_ms);
        uint32_t sent =
            (uint32_t)pair->request_round * TX_PAIR_CONFIRM_PER_ROUND +
            (uint32_t)pair->request_attempt_in_round;

        if (sent >= TX_PAIR_CONFIRM_ROUNDS * TX_PAIR_CONFIRM_PER_ROUND) {
            /* 12 次已发完：等满事务预算仍无有效 pair_response 才放弃。
             * 此时尚未写 PENDING，直接失败即可。 */
            if (elapsed >= TX_T_PAIR_REQUEST_TXN_MS) {
                pair->pair_request_timeout_count++;
                pair_abort_precommit(pair, bond, link, outbox, plan,
                                     AGENT_AIR_ERR_LINK_LOSS);
            }
            break;
        }
        if (elapsed >= pair_schedule_offset_ms(sent)) {
            if (pair->request_attempt_in_round < TX_PAIR_CONFIRM_PER_ROUND) {
                pair->request_attempt_in_round++;
            } else {
                pair->request_round++;
                pair->request_attempt_in_round = 1u;
            }
            pair->last_request_ms = now;
            /* 每轮换新 sequence、tx_nonce 全程不变；12 个 sequence 全部由
             * tx_link_send_reliable() 登记进 sent_sequences[]（协议 §4.2）。 */
            (void)pair_send_request(pair, link, outbox);
        }
        break;
    }

    case TX_PAIR_STATE_CONFIRMING:
    case TX_PAIR_STATE_WAIT_ACK: {
        /* T5：3 轮 × 4 次，轮起点 t0+0/600/1200 ms，各轮 100 ms × 4。
         * 全部时刻相对 t0，按「已发送次数」查表，禁止用相对偏移累加。 */
        if (!pair->t0_valid) {
            break;
        }
        /* 方案 B：t0 已按 T_PAIR_CONFIRM_DELAY 后移，等待期内不得发 confirm。 */
        if ((int32_t)(now - pair->t0_ms) < 0) {
            break;
        }
        uint32_t elapsed = tx_elapsed_ms(now, pair->t0_ms);
        uint32_t sent =
            (uint32_t)pair->confirm_round * TX_PAIR_CONFIRM_PER_ROUND +
            (uint32_t)pair->confirm_attempt_in_round;

        if (sent >= TX_PAIR_CONFIRM_ROUNDS * TX_PAIR_CONFIRM_PER_ROUND) {
            /* L2：12 次已发完，等满 T_PAIR_CONFIRM_TXN 仍无 ack(ACCEPT)
             * → 不丢弃 PENDING，用新 LMK 发兜底 link_request。 */
            if (elapsed >= TX_T_PAIR_CONFIRM_TXN_MS) {
                pair->pair_confirm_timeout_count++;
                pair_begin_fallback(pair, link, outbox, plan);
            }
            break;
        }
        if (elapsed >= pair_schedule_offset_ms(sent)) {
            if (pair->confirm_attempt_in_round < TX_PAIR_CONFIRM_PER_ROUND) {
                pair->confirm_attempt_in_round++;
            } else {
                pair->confirm_round++;
                pair->confirm_attempt_in_round = 1u;
            }
            pair->last_confirm_ms = now;
            (void)pair_send_confirm(pair, link, outbox);
        }
        break;
    }

    case TX_PAIR_STATE_FALLBACK_LINK: {
        /*
         * T7/L2：兜底窗口 T_PAIR_FALLBACK_LINK(3000 ms) 自 T_PAIR_CONFIRM_TXN
         * 判定失败那一刻（t0+1600）起算，终点 t0 + 4600（协议 §4.1.3（3）
         * 时刻表「T_PAIR_FALLBACK_LINK 判定失败 → T9 = 4600」）。
         * 旧实现把「第 12 次发送时刻 3100」当成窗口终点，会在 t0+3100 就提前
         * 回滚，把 T9 的 t_rb 上界从 4600 削到 3100，§4.1.3（4）的
         * N_min(S) 覆盖证明整体失效。
         * 12 次 link_request 的发送由 tx_link_tick() 按 L2 时刻表驱动，
         * 本分支只负责窗口终点判定。
         */
        if (!pair->t0_valid) {
            break;
        }
        if (tx_elapsed_ms(now, pair->t0_ms) >= TX_T_FALLBACK_END_MS) {
            /* T9/L4：兜底也超时 → 回滚，分支与 T8 完全相同。 */
            pair_begin_rollback(pair, bond, link, outbox, plan);
        }
        break;
    }

    case TX_PAIR_STATE_ROLLBACK:
        /* J2/J4 的 NVS 副作用已由 tx_bond_rollback 写入 plan，
         * glue 执行后经 tx_pair_apply_ops_result() 推进到 ROLLBACK_RETRY。 */
        break;

    case TX_PAIR_STATE_ROLLBACK_RETRY: {
        /*
         * T_TX_ROLLBACK_RETRY：t_k = t_rb + 1500k（k = 0..N-1），首次立即，
         * T_RB_END = t_rb + 9000。t_rb 是**实际进入回滚**的时刻：T9 分支为
         * t0+4600，T8 分支为实际收到世代不符 link_ack 的时刻（1600 ≤ t_rb
         * ≤ 4600）。旧实现把 t_k 写成 4600 + 1500k 并与 t0 比较、T_RB_END 写死
         * t0+13600，等于强行套用 T9 分支的时间轴：T8 提前回滚时首次重试被
         * 推迟最多 3000 ms，「RX 回滚后至少还有两次 TX 重试可被解开」的覆盖
         * 证明不再成立。
         */
        if (pair->rollback_retry_exhausted) {
            break;
        }
        uint32_t elapsed = tx_elapsed_ms(now, pair->rollback_start_ms);
        if (elapsed >= TX_T_RB_SPAN_MS) {
            /* T_RB_END：收尾。耗尽后不得宣告永久失败，转常规建链的指数退避
             * 重试（协议 §6.8 S6）；该退避不得反向用来证明 N 次已满足
             * 「回滚后至少两次」。 */
            pair->rollback_retry_exhausted = true;
            pair_set_state(pair, TX_PAIR_STATE_IDLE);
            break;
        }
        if (elapsed >= TX_ROLLBACK_RETRY_PERIOD_MS * pair->rollback_retry_index) {
            pair->last_rollback_retry_ms = now;
            /* 用旧代 LMK 重发 link_request，session = 0；每次都是一个新的
             * L1 事务（1 轮 × 4 次），故允许重置序号空间与 tx_nonce。 */
            tx_link_start(link, 0u, TX_LINK_REQ_ATTEMPTS_L1, outbox, plan);
            pair->rollback_retry_index++;
            if (pair->rollback_retry_index >= pair->rollback_retry_count) {
                pair->rollback_retry_exhausted = true;
                pair_set_state(pair, TX_PAIR_STATE_IDLE);
            }
        }
        break;
    }

    case TX_PAIR_STATE_AWAIT_CONFIRM:
        if (pair->auto_single_candidate && pair->rx_mac_valid &&
            pair->discovered_candidate_count == 1u &&
            tx_elapsed_ms(now, pair->candidate_first_seen_ms) >=
                TX_PAIR_UNIQUE_WINDOW_MS) {
            /* 自动路径与人工 CONFIRM 完全同构：先成功安装明文 peer，
             * apply_ops_result 结算后才允许发送首个 PAIR_REQUEST。 */
            if (tx_pair_confirm_target(pair, bond, link, outbox, plan)) {
                pair->pair_auto_confirm_count++;
            }
        }
        break;

    case TX_PAIR_STATE_SCAN:
    case TX_PAIR_STATE_PREPARING_PEER:
    case TX_PAIR_STATE_PRECOMMIT_RECOVERY:
    case TX_PAIR_STATE_RESPONSE_OK:
    case TX_PAIR_STATE_COMMITTING:
    case TX_PAIR_STATE_PEER_RECOVERY:
    case TX_PAIR_STATE_VERIFYING:
        /* 第 9 步的重发由 tx_link_tick() 的 L1 时刻表驱动，本模块不重复计时；
         * 结果由 tx_pair_handle_link_ack() 按 T8 判定（协议 §6.9 步骤 9）。 */
    case TX_PAIR_STATE_IDLE:
    case TX_PAIR_STATE_VERIFIED:
    case TX_PAIR_STATE_FAILED:
    case TX_PAIR_STATE_SAFE_RECOVERY:
    default:
        break;
    }
}

/* ---------------- 接收处理 ---------------- */

void tx_pair_handle_advertise(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                              const agent_packet_header_t *header,
                              const agent_pair_advertise_payload_t *payload,
                              tx_outbox_t *outbox)
{
    if (pair == NULL || header == NULL || payload == NULL) {
        return;
    }
    if (pair->state == TX_PAIR_STATE_SCAN) {
        /* 首帧只锁定候选，不立即发请求。后续广播继续参与唯一性判定。 */
        memcpy(pair->rx_mac, payload->device_mac, AGENT_PROTOCOL_MAC_SIZE);
        pair->rx_mac_valid = true;
        pair->discovered_candidate_count = 1u;
        pair->candidate_first_seen_ms = pair_now(pair);
        pair_set_state(pair, TX_PAIR_STATE_AWAIT_CONFIRM);
    } else if (pair->state == TX_PAIR_STATE_AWAIT_CONFIRM &&
               pair->rx_mac_valid &&
               !pair_mac_equal(pair->rx_mac, payload->device_mac) &&
               pair->discovered_candidate_count < 2u) {
        /* 至少两个不同 MAC：取消唯一候选自动确认，保留第一个候选供人工确认。 */
        pair->discovered_candidate_count = 2u;
    } else if (pair->state != TX_PAIR_STATE_AWAIT_CONFIRM) {
        return;
    }
    /* 重复广播不得刷新观察窗；发现阶段始终不改 peer、不发 PAIR_REQUEST。 */
    (void)bond;
    (void)link;
    (void)outbox;
}

void tx_pair_handle_response(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                             const agent_packet_header_t *header,
                             const agent_pair_response_payload_t *payload,
                             const uint8_t source_mac[AGENT_PROTOCOL_MAC_SIZE],
                             tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    if (pair == NULL || header == NULL || payload == NULL ||
        source_mac == NULL || link == NULL) {
        return;
    }
    if (pair->state != TX_PAIR_STATE_REQUEST_SENT) {
        /*
         * 协议 §4.3 补充规则 2：`ack` 在集合内但事务已完成 → 计入
         * `pair_late_response_count` 后丢弃。旧实现直接 return 不计数，
         * 使「TX 已接受首个有效响应、后续轮次的 pair_response 仍在飞」这一
         * **必然发生**的场景完全无观测。
         * 判据：本次事务身份仍然有效（rx_mac 已知 + tx_nonce 非零）且负载
         * 回显的 tx_nonce 与本次一致 —— 三个条件缺一就不是「本次事务的迟到
         * 响应」，不得计数。
         */
        if (pair->rx_mac_valid && pair->tx_nonce != 0u &&
            payload->tx_nonce == pair->tx_nonce) {
            pair->pair_late_response_count++;
        }
        return;
    }

    /* T1 四项校验缺一不可。 */
    bool ok = true;
    /* ① 源 MAC == 本次 rx_mac。 */
    if (!pair->rx_mac_valid ||
        !tx_secure_equal(source_mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE)) {
        ok = false;
    }
    /* ② 负载 tx_nonce 回显 == 本次值。 */
    if (payload->tx_nonce != pair->tx_nonce) {
        ok = false;
    }
    /* ③ 公共头 flags == 0x0005（RELIABLE | ACK_RESPONSE）。 */
    if (header->flags != (AGENT_PROTOCOL_FLAG_RELIABLE |
                          AGENT_PROTOCOL_FLAG_ACK_RESPONSE)) {
        ok = false;
    }
    /* ④ 公共头 ack 落在本 transaction 的 sent_sequences[] **集合**内
     *    （协议 §4.2 / §4.3 补充规则 2、5）。pair_request 一轮 4 次、共 12 次，
     *    每次重发都用新的递增 sequence 且 12 个全部记入集合，响应可能引用
     *    其中任意一个 —— 旧实现只比 `request_sequence`（最后一次发出的值），
     *    会把前 11 帧引出的合法响应全部误判丢弃。 */
    if (!tx_link_sent_contains(link, header->ack)) {
        ok = false;
    }
    if (!ok) {
        pair->pair_late_response_count++;
        return; /* 丢弃，不进 T2 */
    }

    if (payload->result != AGENT_RESULT_ACCEPT) {
        /* 候选被拒：V2.7 起按非 journal 事务处理。
         * 注意不计入 pair_late_response_count —— T1 四项校验全部通过，
         * 这是一个**按时到达的合法拒绝**，不是迟到响应。 */
        pair->pair_reject_count++;
        pair_abort_precommit(pair, bond, link, outbox, plan,
                             AGENT_AIR_ERR_PROTOCOL_VALUE);
        return;
    }

    /* T2：接受首个有效响应后关闭全部轮次。 */
    memcpy(pair->candidate_lmk, payload->lmk, AGENT_PROTOCOL_LMK_SIZE);
    pair->pending_link_session = payload->link_session_id;
    pair->channel_from_response = payload->channel;
    pair->gen_candidate = payload->bond_generation;
    pair_set_state(pair, TX_PAIR_STATE_RESPONSE_OK);

    /* T3 + T4。 */
    pair_begin_commit(pair, bond, link, outbox, plan);
}

void tx_pair_handle_ack(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                        const agent_packet_header_t *header,
                        const agent_ack_payload_t *payload,
                        tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    if (pair == NULL || header == NULL || payload == NULL) {
        return;
    }
    if (pair->state == TX_PAIR_STATE_REBIND_REQUEST) {
        if (payload->original_message_type != AGENT_MSG_REBIND_REQUEST ||
            !pair_rebind_sequence_matches(pair, payload->original_sequence)) {
            return;
        }
        if (payload->result == AGENT_RESULT_ACCEPT &&
            payload->generation == tx_bond_active_generation(bond)) {
            /* RX 已开窗。发现阶段仍保持旧 READY 会话，直到用户确认目标。 */
            pair->rx_mac_valid = false;
            pair->request_started_ms = pair_now(pair);
            pair_set_state(pair, TX_PAIR_STATE_SCAN);
        } else {
            pair_fail(pair, AGENT_AIR_ERR_PROTOCOL_VALUE);
        }
        return;
    }
    if (pair->state != TX_PAIR_STATE_CONFIRMING &&
        pair->state != TX_PAIR_STATE_WAIT_ACK) {
        return;
    }
    /* 只认本次 pair_confirm 的 ack。 */
    if (payload->original_sequence != pair->confirm_sequence) {
        return;
    }

    /* T6：ack(ACCEPT, bond_generation = 同代) → PENDING → ACTIVE_UNVERIFIED。 */
    if (payload->result == AGENT_RESULT_ACCEPT &&
        payload->generation == pair->gen_candidate) {
        pair_plan_clear(plan);
        if (tx_bond_promote_candidate(bond, pair->gen_candidate, plan)) {
            /* V1.8：候选提交属 J1 `COMMIT_CANDIDATE`（止于 S5、无空口响应），
             * 记录级 resp_* 已随协议废止——T6 之后不再写 resp_*，
             * J0/resp_ctx 只存在于 RX 侧 PVL 路径（§6.9.1.8）。 */
            /* T6 只完成 ACTIVE_UNVERIFIED 提升，不产生成功计数或成功通知。
             * 二者统一延迟到同代 LINK_ACK(ACCEPT) 完成首次加密建链验证。 */
            pair->bond_verified = false;
            pair_set_state(pair, TX_PAIR_STATE_VERIFYING);
            /* 第 9 步：立即用新 LMK 发起一次完整 link_request / link_ack 往返，
             * `link_session_id` **必须为 0**（走首次建链路径）、tx_nonce 必须是
             * 新生成的值（协议 §6.9 步骤 9）。tx_link_start() 只追加自己的 op、
             * 不清空 plan，故上面 PROMOTE_ACTIVE 的计划得以保留。 */
            tx_link_start(link, 0u, TX_LINK_REQ_ATTEMPTS_L1, outbox, plan);
        } else {
            pair_fail(pair, AGENT_AIR_ERR_NVS_FAIL);
        }
        return;
    }

    /* ack 非 ACCEPT 或世代不符：转兜底。 */
    pair_begin_fallback(pair, link, outbox, plan);
}

void tx_pair_handle_link_ack(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                             const agent_packet_header_t *header,
                             const agent_link_ack_payload_t *payload,
                             tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    if (pair == NULL || header == NULL || payload == NULL) {
        return;
    }
    if (pair->state == TX_PAIR_STATE_IDLE ||
        pair->state == TX_PAIR_STATE_FAILED) {
        /*
         * 已绑定重启 / 断链重连（不经过配对流程）：§6.9.1.3 的 TX 判据与
         * 配对流程相同——校验 link_ack(ACCEPT) 且 bond_generation == 本端
         * active_gen → bond_verified = true（T8）。这是重启后重新满足
         * 「已验证」并允许 T_TX_PURGE_DELAY 到期后执行 J3 的唯一途径；
         * 重启后 bond_verified 一律为 false（tx_bond_load），不置位则旧备份
         * 永不回收、TX 两个槽位被占满后无法再换绑。
         * FAILED 态（如离线重绑被拒）也要接受同代 link_ack：失败页展示期间
         * 旧链路仍需靠 ack 完成重连并重新满足「已验证」，不得因页面停在
         * 失败提示而让旧 Bond 永久离线。配对状态本身不变，由用户 BACK
         * 或下次 tx_pair_start 清除。
         */
        if (payload->result == AGENT_RESULT_ACCEPT && bond != NULL &&
            payload->bond_generation != 0u &&
            payload->bond_generation == tx_bond_active_generation(bond)) {
            pair->bond_verified = true;
            tx_bond_set_verified(bond, payload->bond_generation, pair_now(pair));
        }
        return;
    }
    if (pair->state != TX_PAIR_STATE_FALLBACK_LINK &&
        pair->state != TX_PAIR_STATE_ROLLBACK_RETRY &&
        pair->state != TX_PAIR_STATE_VERIFYING) {
        return;
    }
    if (payload->result != AGENT_RESULT_ACCEPT) {
        return;
    }

    /*
     * 协议 §6.9 步骤 9 / §6.9.1.3 非对称判据 / T8：首次加密建链验证成功。
     * `link_ack(ACCEPT, bond_generation = 同代)` 是 bond_verified、成功计数与
     * 成功通知的唯一置位点；T6 的 Bond 提升本身不代表配对验证成功。
     */
    if (pair->state == TX_PAIR_STATE_VERIFYING) {
        if (payload->bond_generation == pair->gen_candidate) {
            pair->bond_verified = true;
            pair->pair_success_count++;
            pair->notify_success = true;
            tx_bond_set_verified(bond, pair->gen_candidate, pair_now(pair));
            pair_set_state(pair, TX_PAIR_STATE_VERIFIED);
        } else {
            /* 世代不符：按 T8 失败分支回滚（有旧代 → J2，无旧代 → J4）。 */
            pair_begin_rollback(pair, bond, link, outbox, plan);
        }
        return;
    }

    /* L3/T8：兜底把 link_ack.bond_generation 当兜底确认，
     * 不得写 pair_response 下发值。 */
    if (pair->state == TX_PAIR_STATE_FALLBACK_LINK) {
        if (payload->bond_generation == pair->gen_candidate) {
            pair->bond_verified = true;
            pair->pair_success_count++;
            pair->notify_success = true;
            tx_bond_set_verified(bond, pair->gen_candidate, pair_now(pair));
            pair_set_state(pair, TX_PAIR_STATE_VERIFIED);
        } else {
            /* T8 失败分支：候选尚未提交（仍在兜底期），丢弃 PENDING、按 T4
             * 逆序恢复旧 active peer；有旧代（pending_prev_gen != 0）进入
             * T_TX_ROLLBACK_RETRY，无旧代回未绑定态（协议 §6.9.2 L3）。 */
            pair_begin_rollback(pair, bond, link, outbox, plan);
        }
        return;
    }

    /* 回滚重试阶段拿到 ACCEPT：旧代链路恢复。 */
    pair_set_state(pair, TX_PAIR_STATE_IDLE);
    (void)outbox;
}

void tx_pair_apply_ops_result(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                              tx_outbox_t *outbox, const tx_op_result_t *result,
                              tx_op_plan_t *next_plan)
{
    if (pair == NULL || result == NULL) {
        return;
    }
    pair_plan_clear(next_plan);

    /* J2/J4 多步事务运行时推进：每段 plan 结算成功后推进到下一步，直到
     * tx_bond_txn_advance() 在终态置 txn_phase_in=false 并清零 journal。
     * 每步只产出一段计划（≤ TX_MAX_OPS），由 glue 的 tx_apply_op_plan()
     * 循环继续执行下一段。 */
    if (result->all_ok && bond != NULL && bond->txn_phase_in &&
        (pair->state == TX_PAIR_STATE_ROLLBACK ||
         pair->state == TX_PAIR_STATE_ROLLBACK_RETRY) &&
        (bond->journal.txn_kind == TX_TXN_ROLLBACK_SWAP ||
         bond->journal.txn_kind == TX_TXN_DISCARD_ACTIVE)) {
        tx_txn_step_t next = tx_bond_txn_next_step(bond);
        if (next != TX_TXN_S0_IDLE) {
            if (!tx_bond_txn_advance(bond, next, next_plan)) {
                pair_fail(pair, AGENT_AIR_ERR_NVS_FAIL);
            }
            return;
        }
    }

    if (result->all_ok) {
        switch (pair->state) {
        case TX_PAIR_STATE_PREPARING_PEER:
            /* 明文 peer 已真实安装，首个 PAIR_REQUEST 只能从这里产生。 */
            tx_link_set_peer(link, pair->rx_mac, tx_bond_active_generation(bond));
            pair->peer_state = TX_PAIR_PEER_CANDIDATE;
            pair->request_started_ms = pair_now(pair);
            pair->last_request_ms = pair->request_started_ms;
            pair->request_round = 0u;
            pair->request_attempt_in_round = 0u;
            pair_set_state(pair, TX_PAIR_STATE_REQUEST_SENT);
            if (pair_send_request(pair, link, outbox)) {
                pair->request_attempt_in_round = 1u;
            } else {
                pair_abort_precommit(pair, bond, link, outbox, next_plan,
                                     AGENT_AIR_ERR_QUEUE_OVERFLOW);
            }
            break;
        case TX_PAIR_STATE_PRECOMMIT_RECOVERY:
            if (pair->peer_modified) {
                pair->peer_modified = false;
                pair->peer_swap_recover_count++;
            }
            pair_continue_precommit(pair, bond, link, outbox, next_plan);
            break;
        case TX_PAIR_STATE_COMMITTING:
            /* T3+T4 全部成功 → T5。t0 = 发出首个 pair_confirm 的时刻；
             * 方案 B：收到首个有效 pair_response 后强制等待
             * T_PAIR_CONFIRM_DELAY(2500 ms) 再发首个加密 pair_confirm，
             * 保证 RX 已完成明文窗口结束后的候选 peer 切换。 */
            pair->t0_valid = true;
            pair->t0_ms = pair_now(pair) + TX_T_PAIR_CONFIRM_DELAY_MS;
            pair->confirm_round = 0u;
            pair->confirm_attempt_in_round = 0u;
            pair->last_confirm_ms = pair->t0_ms;
            pair->peer_state = TX_PAIR_PEER_ACTIVE;
            /* T3/T4 已全部成功，当前 ESP-NOW peer 与 PENDING 均属于候选世代。
             * 同步 TX-LINK 的世代后，T6 首次验证与 T7 兜底发出的
             * link_request.bond_generation 才能命中 RX 的 PVL/SGL 分流；
             * 失败路径不得提前执行本赋值，必须继续保留旧 active 世代。 */
            tx_link_set_peer(link, pair->rx_mac, pair->gen_candidate);
            pair_set_state(pair, TX_PAIR_STATE_CONFIRMING);
            break;
        case TX_PAIR_STATE_PEER_RECOVERY:
            /* T4 逆序恢复完成：旧 active 保持不变，同时恢复旧常规建链。 */
            pair->peer_modified = false;
            pair->peer_swap_recover_count++;
            pair->recovery_report_failure = true;
            pair->recovery_error = AGENT_AIR_ERR_NVS_FAIL;
            pair_continue_precommit(pair, bond, link, outbox, next_plan);
            break;
        case TX_PAIR_STATE_ROLLBACK: {
            /* J2/J4 已到终态：peer 一律切到 active_gen 指向的世代；
             * J4 无 active → 删除候选/新代 peer 并清 link peer。 */
            const tx_bond_record_t *active = tx_bond_active(bond);
            uint32_t channel = (link != NULL && link->config.channel_pc != 0u)
                                   ? link->config.channel_pc
                                   : TX_CHANNEL_DISCOVERY;

            if (active != NULL) {
                if (pair->rx_mac_valid &&
                    !pair_mac_equal(pair->rx_mac, active->mac) &&
                    next_plan->count < TX_MAX_OPS) {
                    tx_op_plan_entry_t *del =
                        &next_plan->entries[next_plan->count++];
                    memset(del, 0, sizeof(*del));
                    del->op = TX_OP_ESPNOW_DEL_PEER;
                    del->generation = pair->gen_candidate;
                    memcpy(del->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);
                }
                if (next_plan->count + 2u <= TX_MAX_OPS) {
                    tx_op_plan_entry_t *del =
                        &next_plan->entries[next_plan->count++];
                    memset(del, 0, sizeof(*del));
                    del->op = TX_OP_ESPNOW_DEL_PEER;
                    del->generation = active->generation;
                    memcpy(del->mac, active->mac, AGENT_PROTOCOL_MAC_SIZE);

                    tx_op_plan_entry_t *add =
                        &next_plan->entries[next_plan->count++];
                    memset(add, 0, sizeof(*add));
                    add->op = TX_OP_ESPNOW_ADD_PEER;
                    add->generation = active->generation;
                    add->channel = channel;
                    add->lmk = active->lmk;
                    memcpy(add->mac, active->mac, AGENT_PROTOCOL_MAC_SIZE);
                }
                tx_link_set_peer(link, active->mac, active->generation);
                pair->peer_state = TX_PAIR_PEER_ACTIVE;
            } else {
                if (pair->rx_mac_valid && next_plan->count < TX_MAX_OPS) {
                    tx_op_plan_entry_t *del =
                        &next_plan->entries[next_plan->count++];
                    memset(del, 0, sizeof(*del));
                    del->op = TX_OP_ESPNOW_DEL_PEER;
                    del->generation = pair->gen_candidate;
                    memcpy(del->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);
                }
                tx_link_clear_peer(link);
                pair->peer_state = TX_PAIR_PEER_NONE;
            }
            bond->bond_verified = false;
            pair->bond_verified = false;
            pair_set_state(pair, TX_PAIR_STATE_ROLLBACK_RETRY);
            pair->rollback_retry_index = 0u;
            break;
        }
        default:
            break;
        }
        return;
    }

    /* 失败处理。 */
    pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
    if (pair->state == TX_PAIR_STATE_PREPARING_PEER) {
        pair_abort_precommit(pair, bond, link, outbox, next_plan,
                             AGENT_AIR_ERR_AUTH_FAIL);
        return;
    }
    if ((pair->state == TX_PAIR_STATE_PRECOMMIT_RECOVERY ||
         pair->state == TX_PAIR_STATE_PEER_RECOVERY) &&
        pair->peer_modified) {
        /* 普通恢复也失败：重启无线栈后必须继续 DEL/ADD 旧 active peer，
         * 不能只重启后进入 FAILED。下一轮成功结算才恢复旧建链。 */
        pair->stack_restart_count++;
        tx_pair_recover_peer(pair, bond, link, next_plan);
        if (next_plan != NULL && next_plan->count < TX_MAX_OPS) {
            memmove(&next_plan->entries[1], &next_plan->entries[0],
                    next_plan->count * sizeof(next_plan->entries[0]));
            memset(&next_plan->entries[0], 0, sizeof(next_plan->entries[0]));
            next_plan->entries[0].op = TX_OP_ESPNOW_RESTART_STACK;
            next_plan->count++;
            pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        } else {
            pair_set_state(pair, TX_PAIR_STATE_SAFE_RECOVERY);
            pair->notify_failure = true;
        }
        return;
    }
    if (pair->state == TX_PAIR_STATE_PRECOMMIT_RECOVERY ||
        pair->state == TX_PAIR_STATE_PEER_RECOVERY) {
        /* NVS discard failed after peer recovery; do not restart wireless or resume. */
        pair_precommit_safe_recovery(pair, AGENT_AIR_ERR_NVS_FAIL);
        return;
    }
    if (pair->state == TX_PAIR_STATE_COMMITTING) {
        if (result->failed_op == TX_OP_NVS_COMMIT ||
            result->failed_op == TX_OP_NVS_WRITE_PENDING) {
            /* NVS 失败不得继续候选事务；明文 peer 仍需先恢复旧 active。 */
            pair_abort_precommit(pair, bond, link, outbox, next_plan,
                                 AGENT_AIR_ERR_NVS_FAIL);
            return;
        }
        /* peer 操作中途失败 → 立即用旧配置恢复 peer 并标记 PENDING 废弃。 */
        pair_set_state(pair, TX_PAIR_STATE_PEER_RECOVERY);
        tx_pair_recover_peer(pair, bond, link, next_plan);
        return;
    }
    if (pair->state == TX_PAIR_STATE_VERIFYING) {
        /*
         * T6 的 PROMOTE_ACTIVE / WRITE_RESP 计划落盘失败：本端 NVS 仍停在
         * PENDING，而 RX 已提升 active —— 正是协议 §6.9.2 不变式 3 明令禁止的
         * 「一端有 active Bond、另一端没有」的不可恢复态。走回滚（J2/J4）
         * 让双端收敛，不得只 pair_fail() 了事。
         */
        pair_begin_rollback(pair, bond, link, outbox, next_plan);
        return;
    }
    pair_fail(pair, AGENT_AIR_ERR_NVS_FAIL);
}

void tx_pair_recover_peer(tx_pair_t *pair, tx_bond_t *bond, tx_link_t *link,
                          tx_op_plan_t *plan)
{
    const tx_bond_record_t *active;
    tx_op_plan_entry_t *entry;

    pair_plan_clear(plan);
    if (pair == NULL || bond == NULL || plan == NULL) {
        return;
    }
    active = tx_bond_active(bond);

    /* 候选 peer 与旧 active peer 是两个独立目标。先清候选，再恢复旧 active；
     * MAC 相同时合并删除，避免无意义的双重删除。 */
    if (pair->rx_mac_valid) {
        if (plan->count >= TX_MAX_OPS) {
            return;
        }
        entry = &plan->entries[plan->count++];
        memset(entry, 0, sizeof(*entry));
        entry->op = TX_OP_ESPNOW_DEL_PEER;
        entry->generation = pair->gen_candidate;
        memcpy(entry->mac, pair->rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    }
    if (active == NULL) {
        /* 首次配对没有旧 active：删除候选后保持无 peer 的安全态。 */
        (void)link;
        return;
    }
    if (!pair_mac_equal(active->mac, pair->rx_mac)) {
        if (plan->count + 2u > TX_MAX_OPS) {
            return;
        }
        entry = &plan->entries[plan->count++];
        memset(entry, 0, sizeof(*entry));
        entry->op = TX_OP_ESPNOW_DEL_PEER;
        entry->generation = active->generation;
        memcpy(entry->mac, active->mac, AGENT_PROTOCOL_MAC_SIZE);
    } else if (plan->count >= TX_MAX_OPS) {
        return;
    }
    entry = &plan->entries[plan->count++];
    memset(entry, 0, sizeof(*entry));
    entry->op = TX_OP_ESPNOW_ADD_PEER;
    entry->generation = active->generation;
    /* TX 的 Bond 记录不保存逐代 channel；旧 peer 使用建链配置中的 C_pc。
     * 不能用 bond->channel_pc：T3 已可能把它更新成新候选的信道。 */
    entry->channel = (link != NULL && link->config.channel_pc != 0u)
                         ? link->config.channel_pc
                         : TX_CHANNEL_DISCOVERY;
    entry->lmk = active->lmk;
    memcpy(entry->mac, active->mac, AGENT_PROTOCOL_MAC_SIZE);
}

void tx_pair_configure_rollback(tx_pair_t *pair, uint32_t s_ms)
{
    if (pair == NULL) {
        return;
    }
    pair->rollback_s_ms = s_ms;
    pair->rollback_retry_count = tx_rollback_retry_count(s_ms);
    if (pair->rollback_retry_count == 0u) {
        /* S ≥ 5500 ms：时间轴不成立，禁止直接调大常量。 */
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        pair_set_state(pair, TX_PAIR_STATE_SAFE_RECOVERY);
    }
}
