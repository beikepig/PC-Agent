/*
 * rx_pair.c —— RX 配对（简化 LMK）与 Bond 管理，纯 C，无任何 ESP-IDF 依赖。
 *
 * 权威依据：
 *   协议 §4.1.1/§4.1.2/§4.1.3/§4.2/§4.3、§6.9（含 6.9.1/6.9.2/6.9.3）、§10.1、§11.2
 *   详设 §15.20（RX-PAIR 流程）、§16.19（RX-PAIR 状态机）、§16.26（Bond 时序）
 *
 * 本模块不直接执行 NVS / esp_now 副作用：只产出有序的 rx_pair_op_t 计划，
 * 由 glue 顺序执行、首个失败即停，再用 rx_pair_apply_ops_result() 回报，
 * 本模块据此推进或回滚（协议 §6.9.1）。
 */

#include "rx_pair.h"

#include <string.h>

/* 未结算计划的类型（RX_PAIR_PLAN_*）统一在 rx_pair.h 中定义，供 glue 诊断分型。 */

/* 公共头 flags 组合（协议 §4.3 表） */
#define RX_PAIR_FLAGS_REQUEST                                        \
    ((uint16_t)(AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST))
#define RX_PAIR_FLAGS_RESPONSE                                       \
    ((uint16_t)(AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE))

#define RX_PAIR_ACK_PAYLOAD_SIZE 12u
#define RX_PAIR_RESPONSE_PAYLOAD_SIZE 44u

/* 前向声明：定义在本文件后半（§6.9.1.6 恢复段），
 * rx_pair_apply_ops_result() 需要在计划结算成功后调用它改槽位。 */
static void recovery_apply_slots(rx_pair_t *pair);

/* ------------------------------------------------------------------ */
/* 时间与随机源                                                        */
/* ------------------------------------------------------------------ */

static uint32_t pair_now_ms(rx_pair_t *pair)
{
    if (pair->hooks.now_ms != NULL) {
        return pair->hooks.now_ms(pair->hooks.user);
    }
    /* 退化行为：未注入时钟时每次读取推进 1 ms，只保证不崩溃；glue 必须注入。 */
    pair->fallback_ms++;
    return pair->fallback_ms;
}

static uint32_t pair_random32(rx_pair_t *pair)
{
    if (pair->hooks.random32 != NULL) {
        return pair->hooks.random32(pair->hooks.user);
    }
    /* 退化 LCG：产品路径必须注入 esp_fill_random 等真随机源。 */
    pair->rng_state = pair->rng_state * 1664525u + 1013904223u;
    return pair->rng_state;
}

static void pair_fill_lmk(rx_pair_t *pair, uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE])
{
    size_t i;

    if (pair->hooks.fill_lmk != NULL) {
        pair->hooks.fill_lmk(pair->hooks.user, lmk);
    } else {
        for (i = 0; i + 4u <= AGENT_PROTOCOL_LMK_SIZE; i += 4u) {
            uint32_t value = pair_random32(pair);
            lmk[i] = (uint8_t)(value & 0xFFu);
            lmk[i + 1u] = (uint8_t)((value >> 8) & 0xFFu);
            lmk[i + 2u] = (uint8_t)((value >> 16) & 0xFFu);
            lmk[i + 3u] = (uint8_t)((value >> 24) & 0xFFu);
        }
    }
    /* §6.9：ACCEPT 时 lmk 必须非全 0（编码器也会拒绝全 0），此处兜底。 */
    for (i = 0; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        if (lmk[i] != 0u) {
            return;
        }
    }
    lmk[0] = 0xA5u;
}

/* 带符号差值比较，避免 uint32 回绕误判（协议 §4.2 序号空间规则同款口径） */
static bool time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

/* CRC-16/CCITT-FALSE（多项式 0x1021、初值 0xFFFF、不反射）。
 * 与 TX 侧 tx_common.c 的 tx_crc16_ccitt() 同一算法，用于记录级 CRC 与
 * journal 级 CRC 的兜底校验。本组件与 tx_core 相互独立，故在此自带一份，
 * 不跨组件引用。 */
static uint16_t pair_crc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000u) != 0u ? (uint16_t)((crc << 1) ^ 0x1021u)
                                        : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* V1.8 裁定：记录级 resp_crc 已废止——J0 响应恢复上下文唯一存放在
 * bond_journal.resp_ctx（tx_resp_ctx_t 五元组），完整性由 journal_crc 覆盖。
 * 本文件不再保留 pair_resp_crc()。 */

/*
 * 记录级 CRC（协议 §6.9.1.6 P0 行 1/行 2 的判定前提）。
 *
 * 不直接对结构体做 CRC：rx_pair_bond_t 含 bool/uint8/uint32 混排，编译器填充
 * 字节的内容不确定，同一逻辑记录在不同构建下会得到不同 CRC，掉电恢复会误判。
 * 因此按固定顺序序列化到扁平缓冲区再算 CRC。
 *
 * bond_verified **不入 CRC**：它是运行时标志（协议 §6.9.3），重启一律重置
 * false，把它持久化只会制造「NVS 说已验证、内存说未验证」的分叉。
 * rx_pair_bond_seal() 顺手把它清零，保证落盘内容里恒为 false。
 */
static void digest_u32(uint8_t *buf, size_t *n, uint32_t value)
{
    buf[(*n)++] = (uint8_t)(value & 0xFFu);
    buf[(*n)++] = (uint8_t)((value >> 8) & 0xFFu);
    buf[(*n)++] = (uint8_t)((value >> 16) & 0xFFu);
    buf[(*n)++] = (uint8_t)((value >> 24) & 0xFFu);
}

/* V1.8：digest_u16 原为 pair_resp_crc 的辅助函数，随记录级 resp_* 一并废止。 */

#define RX_PAIR_RECORD_DIGEST_SIZE 64u

static uint16_t pair_record_digest(const rx_pair_bond_t *record)
{
    uint8_t buf[RX_PAIR_RECORD_DIGEST_SIZE];
    size_t n = 0;

    if (record == NULL) {
        return 0u;
    }
    buf[n++] = (uint8_t)(record->valid ? 1u : 0u);
    buf[n++] = record->role;
    buf[n++] = record->erase_state;
    digest_u32(buf, &n, record->generation);
    digest_u32(buf, &n, record->prev_gen);
    memcpy(buf + n, record->lmk, AGENT_PROTOCOL_LMK_SIZE);
    n += AGENT_PROTOCOL_LMK_SIZE;
    memcpy(buf + n, record->mac, AGENT_PROTOCOL_MAC_SIZE);
    n += AGENT_PROTOCOL_MAC_SIZE;
    buf[n++] = record->channel;
    /* V1.8：记录级 resp_* 已废止，不再进入记录 CRC 输入 */
    return pair_crc16(buf, n);
}

uint16_t rx_pair_bond_record_crc(const rx_pair_bond_t *record)
{
    return pair_record_digest(record);
}

void rx_pair_bond_seal(rx_pair_bond_t *record)
{
    if (record == NULL) {
        return;
    }
    record->bond_verified = false;
    record->record_crc = pair_record_digest(record);
}

bool rx_pair_bond_crc_ok(const rx_pair_bond_t *record)
{
    if (record == NULL) {
        return false;
    }
    return pair_record_digest(record) == record->record_crc;
}

static bool mac_equal(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a, b, AGENT_PROTOCOL_MAC_SIZE) == 0;
}

/*
 * §4.3：RX 配对响应序号空间，独立于 rx_link 的业务可靠序号空间，
 * 由本模块独占维护；pair_response 与其后的 ack 共用该空间，
 * 每轮换新值、必须非零（绕过 0），新会话生效时由调用点重置为 1（§4.2）。
 */
static uint32_t next_response_sequence(rx_pair_t *pair)
{
    pair->response_sequence++;
    if (pair->response_sequence == 0u) {
        pair->response_sequence = 1u;
    }
    return pair->response_sequence;
}

/* ------------------------------------------------------------------ */
/* 窗口与候选                                                          */
/* ------------------------------------------------------------------ */

static void open_window_internal(rx_pair_t *pair, bool forever, uint32_t now)
{
    pair->window_open = true;
    pair->window_forever = forever;
    /* §4.1.3：未绑定常开（永不超时）；已绑定 60 s */
    pair->window_deadline_ms =
        forever ? RX_PAIR_WINDOW_FOREVER_MS : (now + RX_PAIR_WINDOW_REBIND_MS);
    /*
     * §4.2 / §4.3：pair_advertise 每次开窗广播序号从 1 重新计数。
     * 序号所有权在本模块：开窗即置 1，rx_link 只读该字段填公共头 sequence；
     * 之后每次 tick 判定“该发一帧”时递增到下一个值（见 rx_pair_tick）。
     */
    pair->advertise_sequence = 1u;
    pair->advertise_due = true;
    pair->last_advertise_ms = now;
}

static void close_window_internal(rx_pair_t *pair)
{
    if (!pair->window_open) {
        return;
    }
    pair->window_open = false;
    pair->window_forever = false;
    pair->window_deadline_ms = 0u;
    pair->advertise_sequence = 0u;
    pair->advertise_due = false;
    pair->window_close_count++;
    pair->window_plain_armed = false;
    pair->window_plain_deadline_ms = 0u;
}

/* 事务提交/回滚到终态后释放 transaction 身份（txn_valid/nonce/mac/lmk/session）。
 * 不触碰 pending/journal/resp 缓存——这些由提交路径自己处理；只清事务身份。
 * 若残留 txn_valid=true：后续换绑窗口的明文 peer 降级（rx_pair_arm_window_plain_peer
 * 与 rx_pair_window_plain_peer_ops 均以 !txn_valid 为门禁）会被永久拒绝，RX 即便
 * 开窗成功也保持加密 peer，TX 的明文 pair_request 被 ESP-NOW 层丢弃，1.6 s 后
 * 以 LINK_LOSS(13) 失败；只有等窗口 60 s 超时触发 drop_candidate 才恢复。 */
static void clear_txn_identity(rx_pair_t *pair)
{
    pair->txn_valid = false;
    pair->txn_nonce = 0u;
    pair->txn_link_session = 0u;
    pair->txn_generation = 0u;
    pair->txn_started_ms = 0u;
    memset(pair->txn_mac, 0, sizeof(pair->txn_mac));
    memset(pair->txn_lmk, 0, sizeof(pair->txn_lmk));
    pair->confirm_rounds_seen = 0u;
}

/*
 * 丢弃 pending 候选与 transaction 身份（协议 §6.9 节流 4、§6.9.2 L4）。
 * pending 槽同时被清空，rx_link 的密钥并行窗口（§6.9.1）随之关闭。
 */
static void drop_candidate(rx_pair_t *pair)
{
    pair->txn_valid = false;
    pair->txn_nonce = 0u;
    pair->txn_link_session = 0u;
    pair->txn_generation = 0u;
    pair->txn_started_ms = 0u;
    memset(pair->txn_mac, 0, sizeof(pair->txn_mac));
    memset(pair->txn_lmk, 0, sizeof(pair->txn_lmk));
    pair->confirm_rounds_seen = 0u;
    pair->resp_cache.valid = false;
    pair->resp_cache.packet_size = 0u;
    pair->pending_persisted = false;
    pair->candidate_abs_armed = false;
    pair->candidate_rel_armed = false;
    pair->candidate_abs_deadline_ms = 0u;
    pair->candidate_rel_deadline_ms = 0u;
    pair->candidate_cleanup_pending = false;
    pair->plain_window_armed = false;
    pair->plain_window_deadline_ms = 0u;
    pair->candidate_install_pending = false;
    /* V1.8：记录级 resp_* 已废止；候选丢弃时同时撤销 T_PV_TTL 运行态计时。
     * journal 的 resp_ctx 随下方 journal_clear_pending 的清零计划一并回收。 */
    pair->pv_armed = false;
    pair->pv_sent_at_ms = 0u;
    memset(&pair->pending, 0, sizeof(pair->pending));
    /* 事务被放弃：journal 必须清零，否则重启后会按残留中间态前滚一个已经被
     * 主动取消的配对事务。但**不得只清内存** —— 本函数不产出任何 op，清内存
     * 只会造出「内存说没有事务、NVS 说事务停在 S5B」的分叉，残留照样在 NVS 里。
     * 因此这里只置待落盘标志，由 glue 取 rx_pair_journal_flush_ops() 的
     * {CLEAR_JOURNAL, COMMIT} 计划把清零真正写进 NVS，成功后才清内存。 */
    if (pair->journal.txn_kind != (uint8_t)TX_TXN_NONE) {
        pair->journal_clear_pending = true;
    }
    if (pair->state == RX_PAIR_STATE_AWAIT_CONFIRM) {
        pair->state = RX_PAIR_STATE_IDLE;
    }
    /* §6.9.2 不变式 2：无 active Bond 时窗口关闭不是终态，必须回到常开 */
    if (!pair->active.valid && !pair->window_open) {
        open_window_internal(pair, true, pair_now_ms(pair));
    }
}

void rx_pair_request_candidate_cleanup(rx_pair_t *pair)
{
    if (pair == NULL) {
        return;
    }
    pair->candidate_abs_armed = false;
    pair->candidate_rel_armed = false;
    pair->plain_window_armed = false;
    pair->candidate_install_pending = false;
    pair->confirm_cache_valid = false;
    pair->confirm_ack_size = 0u;
    pair->state = RX_PAIR_STATE_IDLE;
    pair->commit_failed = true;
    if (!pair->pending.valid || !pair->pending_persisted) {
        /* R4 尚未提交成功：没有需要两阶段删除的持久化候选。 */
        drop_candidate(pair);
        return;
    }
    /* 保留 pending/txn 至清理计划成功；glue 需要候选 MAC、prev_gen 和 LMK。 */
    pair->candidate_cleanup_pending = true;
}

/* ------------------------------------------------------------------ */
/* 发包                                                                */
/* ------------------------------------------------------------------ */

/*
 * 构造 pair_response 整包（协议 §4.3 表 + §11.2 示例）。
 * cache=true 时把整包写入单轮响应去重缓存，供同 sequence 副本逐字节回放（§4.2）。
 */
static bool emit_pair_response(rx_pair_t *pair,
                               const agent_pair_response_payload_t *payload,
                               uint32_t ack_sequence,
                               bool cache,
                               uint8_t *out_packet,
                               size_t out_capacity,
                               size_t *out_size)
{
    uint8_t body[RX_PAIR_RESPONSE_PAYLOAD_SIZE];
    agent_packet_header_t header;

    if (agent_protocol_encode_pair_response(payload, body) != AGENT_PROTOCOL_OK) {
        *out_size = 0;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_RESPONSE;
    header.flags = RX_PAIR_FLAGS_RESPONSE;
    /* §4.3：ACCEPT → 公共头 session = 负载 link_session_id（新生成非零）；非 ACCEPT → 0 */
    header.session = (payload->result == (uint8_t)AGENT_RESULT_ACCEPT)
                         ? payload->link_session_id
                         : 0u;
    header.sequence = next_response_sequence(pair);
    header.ack = ack_sequence;
    header.payload_length = (uint16_t)RX_PAIR_RESPONSE_PAYLOAD_SIZE;
    if (agent_protocol_encode(&header, body, out_packet, out_capacity,
                              out_size) != AGENT_PROTOCOL_OK) {
        *out_size = 0;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    pair->pair_response_count++;
    if (cache && *out_size <= sizeof(pair->resp_cache.packet)) {
        pair->resp_cache.valid = true;
        pair->resp_cache.sequence = header.sequence;
        pair->resp_cache.packet_size = *out_size;
        pair->resp_cache.cached_at_ms = pair_now_ms(pair);
        memcpy(pair->resp_cache.packet, out_packet, *out_size);
    }
    return true;
}

/* 构造 ack 整包（§4.1.1：flags=0x0005、ack=本轮请求 sequence、sequence 非零） */
static bool emit_ack(rx_pair_t *pair,
                     uint8_t result,
                     uint8_t original_message_type,
                     uint32_t original_sequence,
                     uint32_t generation,
                     uint32_t session,
                     uint8_t *out_packet,
                     size_t out_capacity,
                     size_t *out_size)
{
    agent_ack_payload_t payload;
    uint8_t body[RX_PAIR_ACK_PAYLOAD_SIZE];
    agent_packet_header_t header;

    payload.result = result;
    payload.original_message_type = original_message_type;
    payload.original_sequence = original_sequence;
    payload.generation = generation;
    if (agent_protocol_encode_ack(&payload, body) != AGENT_PROTOCOL_OK) {
        *out_size = 0;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_ACK;
    header.flags = RX_PAIR_FLAGS_RESPONSE;
    header.session = session;
    header.sequence = next_response_sequence(pair);
    header.ack = original_sequence;
    header.payload_length = (uint16_t)RX_PAIR_ACK_PAYLOAD_SIZE;
    if (agent_protocol_encode(&header, body, out_packet, out_capacity,
                              out_size) != AGENT_PROTOCOL_OK) {
        *out_size = 0;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    return true;
}

/* 非 ACCEPT 的 pair_response：session/lmk/bond_generation 全 0，但 tx_nonce 必须回显（§4.3/§6.9） */
static void fill_reject_response(rx_pair_t *pair,
                                 uint8_t result,
                                 uint32_t tx_nonce,
                                 agent_pair_response_payload_t *out)
{
    memset(out, 0, sizeof(*out));
    out->result = result;
    out->channel = pair->channel;
    out->tx_nonce = tx_nonce;
    memcpy(out->device_mac, pair->self_mac, AGENT_PROTOCOL_MAC_SIZE);
    out->firmware_version = pair->firmware_version;
    /* §4.3 非 ACCEPT 行：bond_generation 为 0 */
    out->bond_generation = 0u;
}

static bool send_reject(rx_pair_t *pair,
                        uint8_t result,
                        uint32_t tx_nonce,
                        uint32_t ack_sequence,
                        uint8_t *out_packet,
                        size_t out_capacity,
                        size_t *out_size)
{
    agent_pair_response_payload_t response;

    pair->rejected_count++;
    fill_reject_response(pair, result, tx_nonce, &response);
    /* 拒绝响应不进单轮缓存：§4.2 的逐字节回放只服务于已执行的 transaction */
    return emit_pair_response(pair, &response, ack_sequence, false, out_packet,
                              out_capacity, out_size);
}

/* ------------------------------------------------------------------ */
/* 公共接口                                                            */
/* ------------------------------------------------------------------ */

void rx_pair_init(rx_pair_t *pair, const rx_pair_hooks_t *hooks)
{
    if (pair == NULL) {
        return;
    }
    memset(pair, 0, sizeof(*pair));
    if (hooks != NULL) {
        pair->hooks = *hooks;
    }
    pair->rng_state = 0x9E3779B9u;
    /* 设备身份由 glue 覆盖；默认值只保证编码器不因非法 channel 失败 */
    pair->channel = 1u;
    pair->capability_bitmap = 0u;
    pair->firmware_version = 0u;
    pair->state = RX_PAIR_STATE_IDLE;
    pair->last_error = (uint16_t)AGENT_AIR_ERR_NONE;
    /* init 后视为未绑定：pair_advertise 常开（协议 §6.9 窗口表） */
    open_window_internal(pair, true, pair_now_ms(pair));
}

void rx_pair_load_bond(rx_pair_t *pair,
                       const rx_pair_bond_t *slot0_or_null,
                       const rx_pair_bond_t *slot2_or_null)
{
    if (pair == NULL) {
        return;
    }
    memset(&pair->active, 0, sizeof(pair->active));
    if (slot0_or_null != NULL && slot0_or_null->valid) {
        pair->active = *slot0_or_null;
        pair->active.valid = true;
        /* §6.9.3 / §16.19 不变式 1：bond_verified 是运行时标志，重启一律 false */
        pair->active.bond_verified = false;
        /* role **不得**在加载时被降级。协议 §6.9.1.6 行 14 明确区分两种恢复
         * 分支：role == ACTIVE_UNVERIFIED → 以 t_uv' 重启 T_VERIFY_UNCONFIRMED；
         * role == ACTIVE_VERIFIED → 正常建链，重新满足 bond_verified 后才可 J3
         * 删备份。若在此把 VERIFIED 统一降为 UNVERIFIED，行 14 的第二分支与
         * 稳定态 ST-4/ST-5 将永不可达。bond_verified 是运行时标志（上一行已
         * 重置 false），它与 role 短暂不一致正是协议要求的语义。 */
        if (pair->active.erase_state == (uint8_t)TX_ERASE_NONE) {
            pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
        }
    }
    memset(&pair->pending, 0, sizeof(pair->pending));
    memset(&pair->backup, 0, sizeof(pair->backup));
    /*
     * slot2 按持久化的 role 分流：PENDING → pending，ROLLBACK_BACKUP → backup。
     * 原实现一律填 pending，使 J1 提升后保留的旧代备份跨重启即丢失，
     * 于是 J2 回滚、稳定态 ST-3/ST-4/ST-6、行 2 的回滚分支在 RX 侧全不可达。
     */
    pair->pending_persisted = false;
    if (slot2_or_null != NULL && slot2_or_null->valid) {
        if (slot2_or_null->role == (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP) {
            pair->backup = *slot2_or_null;
            pair->backup.valid = true;
            pair->backup.bond_verified = false;
            if (pair->backup.erase_state == (uint8_t)TX_ERASE_NONE) {
                pair->backup.erase_state = (uint8_t)TX_ERASE_KEEP;
            }
        } else {
            /*
             * pending 槽保留可读，供 rx_link 的密钥并行窗口使用（§6.9.1）。
             * 注意：Bond 记录里没有 link_session_id / tx_nonce，无法重建 transaction
             * 幂等键，因此这里不复活 txn（§6.9 掉电恢复规则 3 的“丢弃 pending”语义），
             * 迟到的 pair_confirm 会按 BAD_STATE 处理，候选到期由 tick 清理。
             */
            pair->pending = *slot2_or_null;
            pair->pending.valid = true;
            pair->pending.bond_verified = false;
            if (pair->pending.erase_state == (uint8_t)TX_ERASE_NONE) {
                pair->pending.erase_state = (uint8_t)TX_ERASE_KEEP;
            }
            /* V1.8 S5B：pending 槽能从 NVS 读回，即证明它曾经落盘。
             * 掉电恢复时据此区分「有 PENDING 记忆」与「无 PENDING 记忆」。 */
            pair->pending_persisted = true;
        }
    }
    /* T_TX_PURGE_DELAY 门控是运行时量，不持久化：重启后必须重新满足
     * bond_verified 才允许删备份（§6.9.1.6 行 9 的硬要求）。 */
    pair->verified_at_valid = false;
    pair->verified_at_ms = 0u;
    pair->purge_in_progress = false;
    pair->verify_timer_armed = false;
    pair->verify_deadline_ms = 0u;
    pair->recovery_row = 0u;
    /* V1.8：记录级 resp_* 已废止。J0 恢复上下文唯一来源是 journal.resp_ctx
     * （journal blob 由 glue 先于本函数装载）。T_PV_TTL 运行态计时一律在
     * rx_pair_recover() 命中行 5 时重新武装（起算点取恢复完成时刻——
     * 掉电时长不可知，按最保守口径再给 5 s 幂等重发窗口），此处复位。 */
    pair->pv_armed = false;
    pair->pv_sent_at_ms = 0u;
    pair->txn_valid = false;
    pair->resp_cache.valid = false;
    pair->confirm_cache_valid = false;
    pair->state = RX_PAIR_STATE_IDLE;
    pair->peer_state = RX_PAIR_PEER_NONE;
    pair->candidate_abs_armed = false;
    pair->candidate_rel_armed = false;
    pair->candidate_cleanup_pending = false;
    pair->plain_window_armed = false;
    pair->plain_window_deadline_ms = 0u;
    pair->candidate_install_pending = false;
    /* NVS 中的 role 是重启后的唯一持久化事实，不继承掉电前的待写回状态。 */
    pair->active_role_flush_pending = false;
    /* §6.9 窗口表：未绑定 → 常开；已绑定 → 默认关闭，需 CDC PAIR 或 rebind_request */
    close_window_internal(pair);
    if (!pair->active.valid) {
        open_window_internal(pair, true, pair_now_ms(pair));
    }
}

bool rx_pair_is_bonded(const rx_pair_t *pair)
{
    return pair != NULL && pair->active.valid;
}

bool rx_pair_window_is_open(const rx_pair_t *pair)
{
    return pair != NULL && pair->window_open;
}

const uint8_t *rx_pair_active_mac(const rx_pair_t *pair)
{
    if (pair == NULL || !pair->active.valid) {
        return NULL;
    }
    return pair->active.mac;
}

const uint8_t *rx_pair_active_lmk(const rx_pair_t *pair)
{
    if (pair == NULL || !pair->active.valid) {
        return NULL;
    }
    /* LMK 属敏感材料：只返回指针，禁止任何日志/CDC 输出 */
    return pair->active.lmk;
}

uint32_t rx_pair_bond_generation(const rx_pair_t *pair)
{
    if (pair == NULL || !pair->active.valid) {
        return 0u;
    }
    return pair->active.generation;
}

void rx_pair_authorize_repair(rx_pair_t *pair)
{
    if (pair == NULL) {
        return;
    }
    /* 唯一退出 SAFE_RECOVERY 的路径：上位机显式授权。
     * safe_recovery 不得在任何自动恢复流程中被清除。 */
    pair->safe_recovery = false;
    pair->journal_recovery_needed = false;
    open_window_internal(pair, false, pair_now_ms(pair));
}

void rx_pair_open_window(rx_pair_t *pair, bool forever)
{
    if (pair == NULL) {
        return;
    }
    open_window_internal(pair, forever, pair_now_ms(pair));
}

void rx_pair_close_window(rx_pair_t *pair)
{
    if (pair == NULL) {
        return;
    }
    close_window_internal(pair);
}

rx_pair_tick_result_t rx_pair_tick(rx_pair_t *pair)
{
    rx_pair_tick_result_t result;
    uint32_t now;

    result.send_advertise = false;
    result.window_closed = false;
    result.verify_expired = false;
    result.purge_backup_due = false;
    result.journal_flush_due = false;
    result.candidate_cleanup_due = false;
    result.candidate_install_due = false;
    result.active_role_flush_due = false;
    if (pair == NULL) {
        return result;
    }
    now = pair_now_ms(pair);

    /* §4.1.3 / §6.9：已绑定窗口 60 s 到期自动关闭；常开窗口永不超时 */
    if (pair->window_open && !pair->window_forever &&
        time_reached(now, pair->window_deadline_ms)) {
        close_window_internal(pair);
        result.window_closed = true;
        /* 已持久化候选不能直接抹内存：必须经两阶段删除并回退 Peer。 */
        if (pair->pending.valid && pair->pending_persisted) {
            rx_pair_request_candidate_cleanup(pair);
        } else {
            drop_candidate(pair);
        }
    }

    /* R10：相对窗口只从匹配的成功响应完成事件起算；绝对窗口自 R4 commit
     * 起算且不可刷新。COMMITTING/PVL 事务由 state!=AWAIT_CONFIRM 自然顺延，
     * 但 candidate_abs 仍作为不可越过的硬上限。 */
    if (pair->txn_valid && pair->pending.valid && !pair->candidate_cleanup_pending) {
        bool abs_expired = pair->candidate_abs_armed &&
                           time_reached(now, pair->candidate_abs_deadline_ms);
        bool rel_expired = pair->candidate_rel_armed &&
                           pair->state == RX_PAIR_STATE_AWAIT_CONFIRM &&
                           pair->peer_state == RX_PAIR_PEER_CANDIDATE &&
                           time_reached(now, pair->candidate_rel_deadline_ms);
        if (abs_expired || rel_expired) {
            rx_pair_request_candidate_cleanup(pair);
        }
    }
    /* 方案 B：T_PAIR_PLAIN_WINDOW 到期（且未被清理/提交打断）才允许切候选。 */
    if (pair->candidate_install_pending && !pair->candidate_cleanup_pending &&
        pair->txn_valid && pair->pending.valid &&
        pair->state == RX_PAIR_STATE_AWAIT_CONFIRM &&
        pair->peer_state == RX_PAIR_PEER_PLAIN && pair->plain_window_armed &&
        time_reached(now, pair->plain_window_deadline_ms)) {
        result.candidate_install_due = true;
    }
    if (pair->resp_cache.valid &&
        (uint32_t)(now - pair->resp_cache.cached_at_ms) >= RX_PAIR_TXN_CACHE_MS) {
        pair->resp_cache.valid = false;
        pair->resp_cache.packet_size = 0u;
    }

    /*
     * T_VERIFY_UNCONFIRMED = 8000 ms（协议 §6.9.1.6 行 4/5/10/14/16）。
     * 到期且 bond_verified 仍为 false → 回报 verify_expired，由 glue 按
     * backup_gen 二选一：backup_gen != 0 调 rx_pair_rollback_swap() 取 J2
     * 计划；backup_gen == 0 调 rx_pair_discard_active() 取 J4 计划执行。
     * 本模块不自行改动 active/backup 槽：J2/J4 的槽位迁移都是持久化副作用。
     * 定时器只触发一次（armed 清零），避免 glue 尚未执行完计划时重复回报。
     * bond_verified 已置位时直接撤销定时器 —— rx_pair_notify_link_verified()
     * 也会撤，此处兜底覆盖「置位早于恢复判定」的时序。
     */
    if (pair->verify_timer_armed) {
        if (pair->active.bond_verified) {
            pair->verify_timer_armed = false;
            pair->verify_deadline_ms = 0u;
        } else if (time_reached(now, pair->verify_deadline_ms)) {
            pair->verify_timer_armed = false;
            result.verify_expired = true;
        }
    }

    /*
     * V1.8 §6.9.3.1（4）清除点③：T_PV_TTL = 响应发出后 5 s。
     * 到期时若 R12 仍未置位（bond_verified==false）、journal 还是本 J0 的
     * {S5B,S6,S7}+resp_ctx（J2/J4 若已改写则 txn_kind 变化、自然不命中），
     * 继续保留 resp_ctx 无收益 → 置 journal_clear_pending，由 glue 取
     * {CLEAR_JOURNAL, COMMIT} 计划落盘。role=ACTIVE_UNVERIFIED 与
     * T_VERIFY_UNCONFIRMED 定时器**不受影响**，R11 仍按原时刻触发（行 9 注释）。
     * 清除点①（R12 置位）在 rx_pair_notify_link_verified() 直接置同一标志。
     */
    if (pair->pv_armed &&
        pair->journal.txn_kind == (uint8_t)TX_TXN_PVL_COMMIT &&
        (pair->journal.txn_step == (uint8_t)TX_TXN_S5B_RESP_ARMED ||
         pair->journal.txn_step == (uint8_t)TX_TXN_S6_RESP_SENT ||
         pair->journal.txn_step == (uint8_t)TX_TXN_S7_REGISTERED) &&
        !pair->active.bond_verified &&
        time_reached(now, pair->pv_sent_at_ms + RX_PAIR_T_PV_TTL_MS)) {
        pair->pv_armed = false;
        pair->pv_sent_at_ms = 0u;
        pair->journal_clear_pending = true;
    }

    /*
     * T_TX_PURGE_DELAY = 9000 ms（协议 §6.9.3.1 R12/T8，J3 唯一门控）。
     * 全部判据（有备份 / 未在删 / bond_verified / verified_at 起算 / 时延达标）
     * 集中在 rx_pair_purge_allowed()，此处只做周期询问，不重复实现。
     */
    if (rx_pair_purge_allowed(pair, NULL)) {
        result.purge_backup_due = true;
    }

    /*
     * 被放弃事务的 journal 清零待落盘（drop_candidate 只置标志，见其注释）。
     * glue 见到本项即调 rx_pair_journal_flush_ops() 取 {CLEAR_JOURNAL, COMMIT}。
     * 与 J4/J3 同轮到期时 glue 先执行 J4/J3：active 都保不住时清 journal 已无
     * 独立意义，且标志不会丢，下一轮 tick 继续回报直至落盘成功。
     */
    result.journal_flush_due = pair->journal_clear_pending;
    result.candidate_cleanup_due = pair->candidate_cleanup_pending;
    /* ACTIVE_VERIFIED 的角色写回与 journal 清零是两个独立持久化事实。
     * glue 每轮只执行一个计划，顺序为候选清理/J4 → 角色写回 → J3 → journal。 */
    result.active_role_flush_due = pair->active_role_flush_pending;

    /* §4.1.3：pair_advertise 仅在窗口开启期间发送，周期 ≤ 1000 ms（上限节流） */
    if (pair->window_open &&
        (pair->advertise_due ||
         (uint32_t)(now - pair->last_advertise_ms) >= RX_PAIR_ADVERTISE_PERIOD_MS)) {
        if (pair->advertise_due) {
            /* 开窗首帧直接用 open_window 重置好的 1，不递增 */
            pair->advertise_due = false;
        } else {
            /* §4.2：pair_advertise 实时序号允许环绕，每帧换新值 */
            pair->advertise_sequence++;
        }
        pair->last_advertise_ms = now;
        result.send_advertise = true;
    }
    return result;
}

bool rx_pair_handle_pair_request(rx_pair_t *pair,
                                 const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                 const agent_packet_header_t *header,
                                 const agent_pair_request_payload_t *payload,
                                 uint8_t *out_packet,
                                 size_t out_capacity,
                                 size_t *out_size,
                                 rx_pair_op_t *ops,
                                 size_t *op_count)
{
    uint32_t now;
    uint32_t generation;
    agent_pair_response_payload_t response;

    if (pair == NULL || src_mac == NULL || header == NULL || payload == NULL ||
        out_packet == NULL || out_size == NULL || op_count == NULL) {
        return false;
    }
    *out_size = 0;
    *op_count = 0;
    if (ops != NULL) {
        for (size_t i = 0; i < RX_PAIR_MAX_OPS; ++i) {
            ops[i] = RX_PAIR_OP_NONE;
        }
    }
    now = pair_now_ms(pair);
    pair->pair_request_count++;

    /* 详设 §15.20 步骤 2 + 协议 §4.3：flags==0x0003、sequence 非零、ack==0、session==0 */
    if (header->message_type != AGENT_MSG_PAIR_REQUEST ||
        header->flags != RX_PAIR_FLAGS_REQUEST || header->sequence == 0u ||
        header->ack != 0u || header->session != 0u) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_FLAGS;
        return false;
    }
    /* §6.9：tx_nonce 非零；为 0 属协议值非法，整包丢弃不响应 */
    if (payload->tx_nonce == 0u) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    /* 方案 B（§6.9.1.1 备选方案 B）：候选态不再回放明文响应（R9 已删除）；
     * 明文重发回放只发生在 t_R6 起的 T_PAIR_PLAIN_WINDOW(2000 ms) 内，
     * 彼时 peer 保持 PEER_PLAIN，走下方常规去重/重放路径。 */
    if (pair->peer_state == RX_PAIR_PEER_CANDIDATE) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_BOND_MISSING;
        return false;
    }
    /* 清理计划仍需要 pending/txn 中的 MAC、prev_gen 与 LMK。等待清理期间
     * 绝不能命中旧缓存或重建 ACCEPT，否则正在删除的候选会再次被使用。 */
    if (pair->candidate_cleanup_pending) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_BOND_MISSING;
        return false;
    }

    /*
     * 键一：单轮响应去重键 (rx_mac, tx_nonce, sequence) 命中 →
     * 逐字节回放首次执行时缓存的完整响应包（协议 §4.2 / §4.1.1）。
     * 回放的包体按构造即满足 §4.3 补充规则 2 的三项关联：负载 tx_nonce 回显 +
     * 公共头 ack 引用该轮 pair_request.sequence + 目的 MAC 为该 transaction 的
     * rx_mac（发包由 rx_link 负责），因此这里必须同时比对三项，不得只查 MAC + nonce。
     */
    if (pair->txn_valid && pair->resp_cache.valid &&
        mac_equal(pair->txn_mac, src_mac) &&
        pair->txn_nonce == payload->tx_nonce &&
        pair->resp_cache.sequence == header->sequence &&
        (uint32_t)(now - pair->resp_cache.cached_at_ms) < RX_PAIR_TXN_CACHE_MS &&
        pair->resp_cache.packet_size <= out_capacity) {
        memcpy(out_packet, pair->resp_cache.packet, pair->resp_cache.packet_size);
        *out_size = pair->resp_cache.packet_size;
        pair->dup_replay_count++;
        pair->pair_response_count++;
        return true;
    }

    /*
     * 键二：transaction 键 (rx_mac, tx_nonce) 命中但 sequence 是新一轮 →
     * 复用同一 pending candidate / LMK / 世代 / link_session_id，
     * **绝不重新生成密钥或世代**，只用新 sequence 重建公共头（协议 §4.2）。
     */
    if (pair->txn_valid && mac_equal(pair->txn_mac, src_mac) &&
        pair->txn_nonce == payload->tx_nonce) {
        memset(&response, 0, sizeof(response));
        response.result = (uint8_t)AGENT_RESULT_ACCEPT;
        response.channel = pair->channel;
        memcpy(response.lmk, pair->txn_lmk, AGENT_PROTOCOL_LMK_SIZE);
        response.link_session_id = pair->txn_link_session;
        response.tx_nonce = pair->txn_nonce;
        memcpy(response.device_mac, pair->self_mac, AGENT_PROTOCOL_MAC_SIZE);
        response.firmware_version = pair->firmware_version;
        response.bond_generation = pair->txn_generation;
        return emit_pair_response(pair, &response, header->sequence, true,
                                  out_packet, out_capacity, out_size);
    }

    /* ---- 以下为新 transaction（不同 tx_nonce 一律按新 transaction，协议 §4.2） ---- */

    /* 详设 §15.20 步骤 8：窗口未开（已绑定且未授权）→ pair_response(BAD_STATE) */
    if (!pair->window_open) {
        return send_reject(pair, (uint8_t)AGENT_RESULT_BAD_STATE, payload->tx_nonce,
                           header->sequence, out_packet, out_capacity, out_size);
    }
    /* §6.9 节流 1：同一时刻只允许一个 pending candidate，来自不同 MAC → BUSY */
    if (pair->pending.valid && !mac_equal(pair->pending.mac, src_mac)) {
        return send_reject(pair, (uint8_t)AGENT_RESULT_BUSY, payload->tx_nonce,
                           header->sequence, out_packet, out_capacity, out_size);
    }
    /* §6.9 节流 3：两个 transaction 之间强制 5 s 冷却 */
    if (pair->cooldown_armed && !time_reached(now, pair->pairing_busy_until_ms)) {
        return send_reject(pair, (uint8_t)AGENT_RESULT_BUSY, payload->tx_nonce,
                           header->sequence, out_packet, out_capacity, out_size);
    }
    /* 详设 §15.20 步骤 2 + §4.1.2：版本/能力不匹配 → BAD_STATE */
    if (payload->protocol_version != (uint16_t)AGENT_PROTOCOL_VERSION) {
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VERSION;
        return send_reject(pair, (uint8_t)AGENT_RESULT_BAD_STATE, payload->tx_nonce,
                           header->sequence, out_packet, out_capacity, out_size);
    }
    if ((payload->capability_bitmap & (uint16_t)AGENT_CAP_PAIR_LMK_V1) == 0u ||
        (payload->capability_bitmap & (uint16_t)~AGENT_CAP_KNOWN_MASK) != 0u) {
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return send_reject(pair, (uint8_t)AGENT_RESULT_BAD_STATE, payload->tx_nonce,
                           header->sequence, out_packet, out_capacity, out_size);
    }

    /*
     * §6.9 步骤 4：为本次 transaction 一次性新生成 LMK 与 link_session_id。
     *
     * V1.8（§6.9.1.9 S5B / PVL）：新 transaction 被接受时**必须先把 PENDING
     * 落盘再发 ACCEPT**，否则掉电后 RX 无 PENDING 记忆而 TX 已进入 J1 事务，
     * 双端 Bond 状态分叉。因此这里产出 NVS_WRITE_PENDING → NVS_COMMIT 计划，
     * 由调用方执行并回报成功后才允许发送 pair_response(ACCEPT)。
     * 密钥并行窗口（§6.9.1）仍由内存 pending 槽承载，NVS 只是它的持久化副本。
     */
    generation = pair->active.valid ? (pair->active.generation + 1u) : 1u;
    memset(&pair->pending, 0, sizeof(pair->pending));
    pair->pending_persisted = false;
    pair->candidate_abs_armed = false;
    pair->candidate_rel_armed = false;
    pair->candidate_cleanup_pending = false;
    pair->plain_window_armed = false;
    pair->plain_window_deadline_ms = 0u;
    pair->candidate_install_pending = false;
    pair->pending.valid = true;
    pair->pending.role = (uint8_t)TX_BOND_ROLE_PENDING;
    pair->pending.erase_state = (uint8_t)TX_ERASE_KEEP;
    pair->pending.bond_verified = false;
    memcpy(pair->pending.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair_fill_lmk(pair, pair->pending.lmk);
    pair->pending.generation = generation;
    /* I5：pending_prev_gen = 提交前的 active_gen。持久化后行 12/行 13 才能在
     * 重启后据此二分（0 → 回未绑定态；非 0 → peer 切旧代且不得改旧代 role）。 */
    pair->pending.prev_gen = pair->active.valid ? pair->active.generation : 0u;
    pair->pending.channel = pair->channel;
    rx_pair_bond_seal(&pair->pending);

    memset(&pair->txn_mac, 0, sizeof(pair->txn_mac));
    memcpy(pair->txn_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair->txn_valid = true;
    pair->txn_nonce = payload->tx_nonce;
    pair->txn_started_ms = now;
    pair->txn_generation = generation;
    memcpy(pair->txn_lmk, pair->pending.lmk, AGENT_PROTOCOL_LMK_SIZE);
    do {
        pair->txn_link_session = pair_random32(pair);
    } while (pair->txn_link_session == 0u);
    pair->confirm_rounds_seen = 0u;
    pair->state = RX_PAIR_STATE_AWAIT_CONFIRM;
    /* §6.9 节流 3：从本 transaction 起 5 s 内不接受新的 tx_nonce */
    pair->cooldown_armed = true;
    pair->pairing_busy_until_ms = now + RX_PAIR_COOLDOWN_MS;
    /*
     * §4.2 序号空间表：新 link_session_id 生效时，可靠序号空间（含响应）重置为 1。
     * 本 transaction 的 pair_response(ACCEPT) 是新会话的第一个响应包 → sequence=1，
     * 其后同 transaction 的新一轮响应与 pair_confirm 的 ack 依次递增，
     * 保证“每轮换新值且非零”（§4.3 pair_response 行、补充规则 5）。
     */
    pair->response_sequence = 0u;

    /* V1.8：ACCEPT 之前的落盘计划。ops 为 NULL 时无法保证持久化，
     * 宁可拒绝本次 transaction 也不让双端状态分叉。 */
    if (ops == NULL) {
        drop_candidate(pair);
        return false;
    }
    ops[0] = RX_PAIR_OP_NVS_WRITE_PENDING;
    ops[1] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 2u;
    pair->pending_write_count++;
    pair->plan_kind = RX_PAIR_PLAN_PERSIST_PENDING;
    /* V1.8 裁定：此处**不开** journal 事务。
     * pair_request 接受只产生 PENDING 候选（R4/T3 语义），事务从 R8 收到
     * pair_confirm 才以 J1 开始（PVL 的 J0 只由 link_request(session=0) 触发，
     * 见 rx_link 的 PVL/SGL 分支）。
     * 「PENDING 已落盘但 pair_confirm 未到」掉电时 journal=NONE，由
     * §6.9.1.6 行 12/13（P3）丢弃候选回到上一状态，天然收敛，无需前滚证据。 */

    memset(&response, 0, sizeof(response));
    response.result = (uint8_t)AGENT_RESULT_ACCEPT;
    response.channel = pair->channel;
    memcpy(response.lmk, pair->txn_lmk, AGENT_PROTOCOL_LMK_SIZE);
    response.link_session_id = pair->txn_link_session;
    response.tx_nonce = payload->tx_nonce;
    memcpy(response.device_mac, pair->self_mac, AGENT_PROTOCOL_MAC_SIZE);
    response.firmware_version = pair->firmware_version;
    response.bond_generation = generation;
    return emit_pair_response(pair, &response, header->sequence, true, out_packet,
                              out_capacity, out_size);
}

bool rx_pair_prepare_plain_peer(rx_pair_t *pair,
                                rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || op_count == NULL || !pair->txn_valid ||
        !pair->pending.valid || !pair->pending_persisted ||
        pair->state != RX_PAIR_STATE_AWAIT_CONFIRM) {
        return false;
    }
    if (pair->peer_state == RX_PAIR_PEER_PLAIN) {
        return true;
    }
    /* 方案 B：候选态不存在明文回放路径（R9 已删除）。 */
    if (pair->peer_state == RX_PAIR_PEER_CANDIDATE || ops == NULL) {
        return false;
    }
    ops[0] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    ops[1] = RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER;
    *op_count = 2u;
    pair->plan_kind = RX_PAIR_PLAN_PLAIN_PEER;
    return true;
}

void rx_pair_arm_window_plain_peer(rx_pair_t *pair, uint32_t now_ms, uint32_t delay_ms)
{
    if (pair == NULL || pair->safe_recovery || !pair->window_open ||
        pair->window_forever || !pair->active.valid) {
        return;
    }
    if (pair->state != RX_PAIR_STATE_IDLE || pair->txn_valid ||
        pair->pending.valid || pair->candidate_cleanup_pending ||
        pair->peer_state != RX_PAIR_PEER_ACTIVE || pair->window_plain_armed) {
        return;
    }
    pair->window_plain_armed = true;
    pair->window_plain_deadline_ms = now_ms + delay_ms;
}

bool rx_pair_window_plain_peer_ops(rx_pair_t *pair, uint32_t now_ms,
                                   rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL ||
        pair->safe_recovery || !pair->window_open || pair->window_forever ||
        !pair->active.valid || pair->state != RX_PAIR_STATE_IDLE ||
        pair->txn_valid || pair->pending.valid ||
        pair->candidate_cleanup_pending ||
        pair->peer_state != RX_PAIR_PEER_ACTIVE ||
        !pair->window_plain_armed ||
        !time_reached(now_ms, pair->window_plain_deadline_ms)) {
        return false;
    }
    /* 旧 active Bond 原样保留；只把同 MAC 的 ESP-NOW peer 降为明文，接收
     * 首个 pair_request。窗口内业务/status 由 rx_pair_plain_peer_active() 抑制。 */
    ops[0] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    ops[1] = RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER;
    *op_count = 2u;
    pair->plan_kind = RX_PAIR_PLAN_WINDOW_PLAIN_PEER;
    return true;
}

bool rx_pair_restore_active_peer_ops(rx_pair_t *pair,
                                     rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL ||
        pair->safe_recovery || pair->window_open || !pair->active.valid ||
        pair->state != RX_PAIR_STATE_IDLE || pair->txn_valid ||
        pair->pending.valid || pair->candidate_cleanup_pending ||
        pair->peer_state != RX_PAIR_PEER_PLAIN) {
        return false;
    }
    /* 换绑失败/取消/超时且无候选事务：恢复 active Bond 的加密 peer。 */
    ops[0] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    ops[1] = RX_PAIR_OP_ESPNOW_ADD_PEER;
    *op_count = 2u;
    pair->plan_kind = RX_PAIR_PLAN_WINDOW_RESTORE_PEER;
    return true;
}

bool rx_pair_plain_peer_active(const rx_pair_t *pair)
{
    return pair != NULL && pair->peer_state == RX_PAIR_PEER_PLAIN;
}

bool rx_pair_note_response_sent(rx_pair_t *pair, uint32_t t_resp_ms,
                                rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL || !pair->txn_valid ||
        !pair->pending.valid || !pair->pending_persisted ||
        pair->state != RX_PAIR_STATE_AWAIT_CONFIRM ||
        pair->peer_state != RX_PAIR_PEER_PLAIN ||
        pair->candidate_cleanup_pending) {
        return false;
    }
    if (pair->candidate_abs_armed &&
        time_reached(t_resp_ms, pair->candidate_abs_deadline_ms)) {
        rx_pair_request_candidate_cleanup(pair);
        return false;
    }
    /* t_resp_k（k≥1，含明文窗口内的重发回放）刷新相对候选窗口；绝对窗口不变。 */
    pair->candidate_rel_armed = true;
    pair->candidate_rel_deadline_ms = t_resp_ms + RX_PAIR_CANDIDATE_MS;
    /* 方案 B：首个成功回调开启确定性明文响应窗口，期间 peer 保持 PEER_PLAIN。 */
    if (!pair->plain_window_armed) {
        pair->plain_window_armed = true;
        pair->plain_window_deadline_ms = t_resp_ms + RX_PAIR_PLAIN_WINDOW_MS;
        pair->candidate_install_pending = true;
    }
    return true;
}

bool rx_pair_install_candidate(rx_pair_t *pair, uint32_t done_ms,
                               rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL || !pair->txn_valid ||
        !pair->pending.valid || !pair->pending_persisted ||
        pair->state != RX_PAIR_STATE_AWAIT_CONFIRM ||
        pair->peer_state != RX_PAIR_PEER_PLAIN ||
        pair->candidate_cleanup_pending) {
        return false;
    }
    if (pair->candidate_abs_armed &&
        time_reached(done_ms, pair->candidate_abs_deadline_ms)) {
        rx_pair_request_candidate_cleanup(pair);
        return false;
    }
    ops[0] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    ops[1] = RX_PAIR_OP_ESPNOW_ADD_PEER;
    *op_count = 2u;
    pair->plan_kind = RX_PAIR_PLAN_CANDIDATE_PEER;
    pair->candidate_install_pending = false;
    pair->plain_window_armed = false;
    /* 方案 B：相对候选窗口已在 t_resp_1 起算，这里不得把起点后移；
     * 仅当调用方未经过 note_response_sent（如主机测试直接调用）才起算。 */
    if (!pair->candidate_rel_armed) {
        pair->candidate_rel_armed = true;
        pair->candidate_rel_deadline_ms = done_ms + RX_PAIR_CANDIDATE_MS;
    }
    return true;
}

bool rx_pair_candidate_cleanup_ops(rx_pair_t *pair,
                                   rx_pair_op_t *ops, size_t *op_count)
{
    bool restore_active;

    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL ||
        !pair->candidate_cleanup_pending || !pair->pending.valid ||
        !pair->pending_persisted) {
        return false;
    }
    restore_active = pair->pending.prev_gen != 0u && pair->active.valid &&
                     pair->active.generation == pair->pending.prev_gen;
    if (pair->pending.prev_gen != 0u && !restore_active) {
        /* I5 指向的旧代不存在，不能猜一个 Peer 或世代继续运行。 */
        pair->last_error = AGENT_AIR_ERR_BOND_MISSING;
        return false;
    }

    /* MARK_DELETE + 清 J1 intent 先原子落盘，再物理回收 slot2。这样清理
     * 中途掉电不会把已取消的 J1 前滚；slot2 的 DELETE_PENDING 仍可幂等续删。 */
    ops[0] = RX_PAIR_OP_NVS_MARK_PENDING_DELETE;
    ops[1] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
    ops[2] = RX_PAIR_OP_NVS_COMMIT;
    ops[3] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
    ops[4] = RX_PAIR_OP_NVS_COMMIT;
    ops[5] = RX_PAIR_OP_ESPNOW_DEL_PEER; /* 删除候选 MAC 的实际 Peer */
    *op_count = 6u;
    if (restore_active) {
        ops[6] = RX_PAIR_OP_ESPNOW_ADD_PEER; /* 目标为 pending_prev_gen 旧代 */
        *op_count = 7u;
    }
    pair->pending.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
    pair->plan_kind = RX_PAIR_PLAN_CANDIDATE_CLEANUP;
    return true;
}

bool rx_pair_handle_pair_confirm(rx_pair_t *pair,
                                 const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                 const agent_packet_header_t *header,
                                 const agent_pair_confirm_payload_t *payload,
                                 uint8_t *out_packet,
                                 size_t out_capacity,
                                 size_t *out_size,
                                 rx_pair_op_t *ops,
                                 size_t *op_count)
{
    uint32_t generation;
    uint32_t session;

    if (pair == NULL || src_mac == NULL || header == NULL || payload == NULL ||
        out_packet == NULL || out_size == NULL || op_count == NULL) {
        return false;
    }
    *out_size = 0;
    *op_count = 0;

    /* §4.3：pair_confirm 是可靠请求，flags==0x0003、sequence 非零、ack==0 */
    if (header->message_type != AGENT_MSG_PAIR_CONFIRM ||
        header->flags != RX_PAIR_FLAGS_REQUEST || header->sequence == 0u ||
        header->ack != 0u) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_FLAGS;
        return false;
    }
    pair->pair_confirm_count++;
    /* §6.9：负载两字段都必须非零（解码器已校验，此处兜底） */
    if (payload->link_session_id == 0u || payload->tx_nonce == 0u) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    generation = pair->active.valid ? pair->active.generation : 0u;

    /*
     * 幂等键命中 (src_mac, link_session_id, tx_nonce)（协议 §4.2 / §6.9 步骤 7 /
     * §6.9.2 L1）：只回放缓存 ack，不重复提升 active、不重复写 NVS、不重复关窗。
     */
    if (pair->confirm_cache_valid &&
        mac_equal(pair->confirm_cache_mac, src_mac) &&
        pair->confirm_cache_session == payload->link_session_id &&
        pair->confirm_cache_nonce == payload->tx_nonce) {
        if (pair->confirm_cache_sequence == header->sequence &&
            pair->confirm_ack_size > 0u &&
            pair->confirm_ack_size <= out_capacity) {
            /* 同 sequence 副本 → 逐字节回放（§4.2） */
            memcpy(out_packet, pair->confirm_ack_packet, pair->confirm_ack_size);
            *out_size = pair->confirm_ack_size;
            pair->dup_replay_count++;
            return true;
        }
        /* 新一轮 sequence → 负载不变，仅公共头 ack/sequence 更新（§4.2） */
        session = (pair->confirm_cache_result == (uint8_t)AGENT_RESULT_ACCEPT)
                      ? pair->confirm_cache_session
                      : 0u;
        return emit_ack(pair, pair->confirm_cache_result, AGENT_MSG_PAIR_CONFIRM,
                        header->sequence, pair->confirm_cache_generation, session,
                        out_packet, out_capacity, out_size);
    }

    /* §4.3：公共头 session 必须等于 pair_response 下发值 */
    if (header->session != payload->link_session_id) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
        return emit_ack(pair, (uint8_t)AGENT_RESULT_AUTH_FAIL, AGENT_MSG_PAIR_CONFIRM,
                        header->sequence, generation, 0u, out_packet, out_capacity,
                        out_size);
    }

    /* 候选匹配：状态 + transaction 身份 + 源 MAC 三者一致才算“合法 pair_confirm” */
    if (pair->state != RX_PAIR_STATE_AWAIT_CONFIRM || !pair->txn_valid ||
        pair->peer_state != RX_PAIR_PEER_CANDIDATE ||
        pair->txn_link_session != payload->link_session_id ||
        pair->txn_nonce != payload->tx_nonce ||
        !mac_equal(pair->txn_mac, src_mac) || !pair->pending.valid) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_BOND_MISSING;
        return emit_ack(pair, (uint8_t)AGENT_RESULT_BAD_STATE, AGENT_MSG_PAIR_CONFIRM,
                        header->sequence, generation, 0u, out_packet, out_capacity,
                        out_size);
    }

    /*
     * 首次合法 pair_confirm：产出确定性换钥计划（协议 §6.9.1）。
     * glue 必须顺序执行、首个失败即停，成功后再发送本函数返回的 ack 包。
     */
    /*
     * V1.8 裁定（§6.9.3.2）：pair_confirm 接受 = **R8 / J1 COMMIT_CANDIDATE**。
     * - J1 止于 S5_DONE，**没有 S5B/S6/S7、没有 resp_ctx、没有空口 link_ack**
     *   （本函数回出的 ack 是对 pair_confirm 的应答，属 R6/R8 响应路径，
     *   不入 journal 事务范围）；
     * - 记录级 resp_* 已废止，此处不再写 pending.resp_*；
     * - I7（intent 首写）：journal intent 在任何 Bond 记录字段迁移之前落盘。
     *   glue 的每次 NVS_COMMIT 都先写 journal blob，因此下面的 ② COMMIT
     *   把 J1/S1 intent 与 pending 记录一并落盘，先于 ⑤⑥ 的槽位迁移，
     *   I7 成立。若在 ② 与 ⑧ 之间掉电，NVS 留下 kind=J1/step=S1，
     *   重启按 §6.9.1.6 行 6/7 前滚至 S5_DONE 后清零，**不得补发任何响应**。
     */
    if (ops == NULL) {
        pair->rejected_count++;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    rx_pair_journal_begin(pair, TX_TXN_COMMIT_CANDIDATE,
                          pair->txn_generation,
                          pair->active.valid ? pair->active.generation : 0u);

    /* R7 已经把实际 Peer 切到候选 LMK；R8 不得等 confirm 到达后才首次
     * 安装候选，也不再用 NVS 计划重复换钥。这里只执行 J1 的持久化提交。 */
    ops[0] = RX_PAIR_OP_NVS_WRITE_PENDING;   /* J1 intent 与候选复写 */
    ops[1] = RX_PAIR_OP_NVS_COMMIT;          /* intent 首写；失败不迁移槽位 */
    ops[2] = RX_PAIR_OP_NVS_PROMOTE_ACTIVE;
    ops[3] = RX_PAIR_OP_NVS_DEMOTE_ACTIVE;
    ops[4] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
    ops[5] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 6u;
    pair->plan_kind = RX_PAIR_PLAN_KEY_SWITCH;
    pair->pending_write_count++;
    pair->confirm_rounds_seen++;
    pair->state = RX_PAIR_STATE_COMMITTING;
    pair->commit_failed = false;

    if (!emit_ack(pair, (uint8_t)AGENT_RESULT_ACCEPT, AGENT_MSG_PAIR_CONFIRM,
                  header->sequence, pair->txn_generation, payload->link_session_id,
                  out_packet, out_capacity, out_size)) {
        *op_count = 0;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        pair->state = RX_PAIR_STATE_AWAIT_CONFIRM;
        /* J1 intent 尚未交给 glue，NVS 中不存在该 intent，可直接撤销内存态。 */
        rx_pair_journal_clear(pair);
        return false;
    }
    /* 缓存 ack 供幂等回放（§6.9 步骤 7） */
    if (*out_size <= sizeof(pair->confirm_ack_packet)) {
        memset(pair->confirm_cache_mac, 0, sizeof(pair->confirm_cache_mac));
        memcpy(pair->confirm_cache_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
        pair->confirm_cache_valid = true;
        pair->confirm_cache_session = payload->link_session_id;
        pair->confirm_cache_nonce = payload->tx_nonce;
        pair->confirm_cache_sequence = header->sequence;
        pair->confirm_cache_result = (uint8_t)AGENT_RESULT_ACCEPT;
        pair->confirm_cache_generation = pair->txn_generation;
        pair->confirm_ack_size = *out_size;
        memcpy(pair->confirm_ack_packet, out_packet, *out_size);
    }
    return true;
}

void rx_pair_apply_ops_result(rx_pair_t *pair, const rx_pair_op_result_t *result)
{
    if (pair == NULL || result == NULL) {
        return;
    }

    if (result->all_ok) {
        if (pair->plan_kind == RX_PAIR_PLAN_ACTIVE_ROLE_FLUSH) {
            /* 只有 WRITE_ACTIVE + COMMIT 都成功，才能确认角色已成为重启事实。
             * 运行时 bond_verified 保持原值；持久化副本由 glue 单独封存。 */
            pair->active_role_flush_pending = false;
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_PERSIST_PENDING) {
            /* 此计划只有 WRITE_PENDING + COMMIT，因此这里就是 R4 的提交完成点。
             * 此时仍未执行任何 Peer 操作；t_abs 从这里起算且之后绝不刷新。 */
            pair->pending_persisted = true;
            pair->candidate_abs_armed = true;
            pair->candidate_abs_deadline_ms = pair_now_ms(pair) +
                                              RX_PAIR_CANDIDATE_ABS_MS;
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_PLAIN_PEER) {
            pair->peer_state = RX_PAIR_PEER_PLAIN;
            pair->commit_failed = false;
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_WINDOW_PLAIN_PEER) {
            pair->peer_state = RX_PAIR_PEER_PLAIN;
            pair->window_plain_armed = false;
            pair->window_plain_deadline_ms = 0u;
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_WINDOW_RESTORE_PEER) {
            pair->peer_state = RX_PAIR_PEER_ACTIVE;
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_CANDIDATE_PEER) {
            /* 只有 DEL + ADD(候选 LMK) 都成功才进入 CANDIDATE；中途失败走清理。 */
            pair->peer_state = RX_PAIR_PEER_CANDIDATE;
            pair->commit_failed = false;
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_CANDIDATE_CLEANUP) {
            bool restore_active = pair->pending.prev_gen != 0u &&
                                  pair->active.valid &&
                                  pair->active.generation == pair->pending.prev_gen;
            drop_candidate(pair);
            pair->peer_state = restore_active ? RX_PAIR_PEER_ACTIVE
                                               : RX_PAIR_PEER_NONE;
            pair->state = RX_PAIR_STATE_IDLE;
            pair->commit_failed = false;
            pair->journal_clear_pending = false;
            if (restore_active) {
                close_window_internal(pair);
            } else if (!pair->window_open) {
                open_window_internal(pair, true, pair_now_ms(pair));
            }
            pair->plan_kind = RX_PAIR_PLAN_NONE;
            return;
        }
        if (pair->plan_kind == RX_PAIR_PLAN_KEY_SWITCH ||
            pair->plan_kind == RX_PAIR_PLAN_PVL_COMMIT) {
            /* §6.9 步骤 7：提升 active、保留上一代备份、立即关闭配对窗口。
             * J0（PVL）与 J1（confirm）的槽位迁移同构，共用本段。
             * 二者唯一差别在 journal 收尾：J1 清零、J0 推进到 S5_DONE 后保留
             * 等动作 A0 —— 见下方 plan_kind 分支。 */
            if (pair->active.valid) {
                pair->backup = pair->active;
                pair->backup.valid = true;
                pair->backup.role = (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP;
                pair->backup.erase_state = (uint8_t)TX_ERASE_KEEP;
                pair->backup.prev_gen = 0u;
                /* V1.8：记录级 resp_* 已废止，备份记录不再携带恢复上下文 */
                /* 备份自身的 bond_verified 不再有意义，统一按未验证处理 */
                pair->backup.bond_verified = false;
            } else {
                memset(&pair->backup, 0, sizeof(pair->backup));
            }
            pair->active = pair->pending;
            pair->active.valid = true;
            pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
            pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
            /* 新 active 尚未经过 R12，旧代可能遗留的角色写回请求不得误写到新代。 */
            pair->active_role_flush_pending = false;
            /* §6.9.3：pair_confirm/ack 不足以置位 bond_verified，必须等 link 往返 */
            pair->active.bond_verified = false;
            /* I6/I8：提升后本代成为唯一 active，备份世代另存于 slot2，
             * 二者世代号不同（I3）；pending 槽清空后不再持有 prev_gen。 */
            memset(&pair->pending, 0, sizeof(pair->pending));
            pair->pending_persisted = false;
            pair->promote_count++;
            pair->state = RX_PAIR_STATE_BONDED;
            pair->peer_state = RX_PAIR_PEER_ACTIVE;
            pair->candidate_abs_armed = false;
            pair->candidate_rel_armed = false;
            pair->candidate_cleanup_pending = false;
            pair->plain_window_armed = false;
            pair->plain_window_deadline_ms = 0u;
            pair->candidate_install_pending = false;
            pair->commit_failed = false;
            if (pair->plan_kind == RX_PAIR_PLAN_KEY_SWITCH) {
                /* V1.8 §6.9.3.2 J1 行：S5「journal 清零」——J1 止于 S5_DONE，
                 * 没有 S5B/S6/S7，不保留 resp_ctx（那是 J0 专属）。
                 * **落盘**清零由计划第 ⑦ 步 CLEAR_JOURNAL + 第 ⑧ 步 COMMIT 完成，
                 * 这一句只是与之保持内存一致的幂等兜底（顺序反了就是残留）。 */
                rx_pair_journal_clear(pair);
            } else {
                /* V1.8 §6.9.1.8 J0：S1～S5 槽位迁移已落盘，journal 推进到
                 * S5_DONE 但**不清零**——动作 A0 将由 rx_link 把 S5B + resp_ctx
                 * 写入同一 journal 并落盘，然后才允许 esp_now_send（I9）。
                 * 此处 journal 停在 S5_DONE，恰好命中掉电恢复行 4 的
                 * 「确定未发」分支（前滚、不发响应、等 TX 重发走 SGL）。 */
                rx_pair_journal_advance(pair, TX_TXN_S5_DONE);
            }
            pair->journal_clear_pending = false;
            pair->pv_armed = false;
            pair->pv_sent_at_ms = 0u;
            /* J1 提升后 T_VERIFY_UNCONFIRMED 重新起算：到期未验证即 J4。 */
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = pair_now_ms(pair) + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            /* §6.9 节流 5：配对成功立即关窗，不等 60 s 到期 */
            close_window_internal(pair);
            /* 事务已到终态：释放 transaction 身份，使后续换绑窗口能正常
             * arm 并执行明文 peer 降级（否则 txn_valid 残留会永久拦截）。 */
            clear_txn_identity(pair);
        } else if (pair->plan_kind == RX_PAIR_PLAN_DELETE_BACKUP) {
            /* §6.9.3.2 J3 第 2 步：擦除完成，备份槽释放，purge 门控复位 */
            memset(&pair->backup, 0, sizeof(pair->backup));
            pair->purge_in_progress = false;
        } else if (pair->plan_kind == RX_PAIR_PLAN_DISCARD_ACTIVE) {
            /* §6.9.3.2 J4 DISCARD_ACTIVE 已落盘：active_gen ← 0、peer = PEER_NONE */
            memset(&pair->active, 0, sizeof(pair->active));
            pair->active_role_flush_pending = false;
            /* 记录级 resp_* 已废止；active 被丢弃后 journal 若仍带旧 J0 的
             * resp_ctx 也已随计划中的 NVS 操作一并改写/清零（清除点②）。 */
            pair->pv_armed = false;
            pair->pv_sent_at_ms = 0u;
            pair->verified_at_valid = false;
            pair->verify_timer_armed = false;
            pair->purge_in_progress = false;
            pair->state = RX_PAIR_STATE_IDLE;
            pair->peer_state = RX_PAIR_PEER_NONE;
            pair->discard_count++;
            /* I6/I8：J4 只清 active_gen，backup_gen 逐字节不变。
             * RX 两槽模型下 slot2 已被 J1 用作新备份，J4 不得触碰它。 */
            clear_txn_identity(pair);
            open_window_internal(pair, true, pair_now_ms(pair));
        } else if (pair->plan_kind == RX_PAIR_PLAN_ROLLBACK_SWAP) {
            /* §6.9.1.1 R11 / §6.9.3.2 J2 已落盘：旧备份提升回 active，未验证的
             * 新代被删除；active_gen ← target_gen（旧代）、backup_gen ← 0
             * （I6 第二处）、journal 清零（终值 S5_DONE）。
             * bond_verified 保持 false；回 PAIR_CLOSED；**不得**重新武装
             * T_VERIFY_UNCONFIRMED —— 旧代此前已通过验证，此时 backup_gen 已为 0，
             * 若再起表，到期将误走 J4 把刚恢复的旧代也删掉。后续由 TX 用旧代
             * LMK 重新建链，R12 再置位 bond_verified。 */
            if (pair->backup.valid) {
                pair->active = pair->backup;
                pair->active.valid = true;
                pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
                pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
                pair->active.prev_gen = 0u;
                pair->active.bond_verified = false;
            } else {
                memset(&pair->active, 0, sizeof(pair->active));
            }
            memset(&pair->backup, 0, sizeof(pair->backup));
            memset(&pair->pending, 0, sizeof(pair->pending));
            pair->pending_persisted = false;
            pair->active_role_flush_pending = false;
            pair->candidate_abs_armed = false;
            pair->candidate_rel_armed = false;
            pair->candidate_cleanup_pending = false;
            pair->plain_window_armed = false;
            pair->plain_window_deadline_ms = 0u;
            pair->candidate_install_pending = false;
            pair->pv_armed = false;
            pair->pv_sent_at_ms = 0u;
            pair->verified_at_valid = false;
            pair->verify_timer_armed = false;
            pair->verify_deadline_ms = 0u;
            pair->purge_in_progress = false;
            pair->commit_failed = false;
            pair->journal_clear_pending = false;
            pair->state = RX_PAIR_STATE_BONDED;
            pair->peer_state = pair->active.valid ? RX_PAIR_PEER_ACTIVE
                                                  : RX_PAIR_PEER_NONE;
            rx_pair_journal_clear(pair);
            pair->rollback_count++;
            /* §6.9.1.1 R11：回 PAIR_CLOSED（不重开 60 s 换绑窗口） */
            close_window_internal(pair);
            clear_txn_identity(pair);
        } else if (pair->plan_kind == RX_PAIR_PLAN_RECOVERY) {
            /*
             * §6.9.1.6 前滚动作已成功持久化，现在才允许改槽位。
             * 判定（rx_pair_recover）→ 计划（rx_pair_recovery_ops）→ 落盘
             * （glue）→ 改槽位（recovery_apply_slots）严格四段分离：
             * 若在落盘前改内存槽位，一旦 NVS 失败就会出现「内存已改、NVS 未改」
             * 的分叉，重启后判定结果与现场不符。失败路径见下方 → SAFE_RECOVERY。
             */
            recovery_apply_slots(pair);
            pair->purge_in_progress = false;
        } else if (pair->plan_kind == RX_PAIR_PLAN_JOURNAL_FLUSH) {
            /* 被放弃事务的 journal 清零已落盘，现在才允许清内存并撤销标志。
             * glue 的 CLEAR_JOURNAL 已经清过一次，这里再清是幂等兜底：
             * 保证「标志撤销」与「内存清零」永远同时发生，不留半态。 */
            rx_pair_journal_clear(pair);
            pair->journal_clear_pending = false;
        }
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    /* ---- 失败：按 §6.9.1 回滚 ---- */
    pair->commit_failed = true;
    /* 已缓存的 ACCEPT ack 必须作废，否则幂等回放会把失败报成成功 */
    pair->confirm_cache_valid = false;
    pair->confirm_ack_size = 0u;

    if (pair->plan_kind == RX_PAIR_PLAN_ACTIVE_ROLE_FLUSH) {
        /* 角色尚未确认落盘：保留运行时 ACTIVE_VERIFIED/bond_verified，也保留
         * pending 供下一 tick 重试。若此前已写入但未提交，重启仍按旧角色保守恢复。 */
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        pair->active_role_flush_pending = true;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_RECOVERY) {
        /*
         * 掉电恢复的落盘失败：无法保证判定结果被持久化，再次重启会重复判定，
         * 存在双端世代分叉风险。按协议 §6.9.3.1 R3 的精神，唯一安全动作是
         * SAFE_RECOVERY（置持久化标志、保留现场、停业务、等 CDC PAIR 授权）。
         */
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        pair->recovery_action = TX_CRC_R_SAFE_RECOVERY;
        pair->safe_recovery = true;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_DISCARD_ACTIVE) {
        /* I7：① MARK_DELETE_PENDING 之后 ② RECYCLE 之前失败 → DELETE_PENDING
         * 已落盘，重启按行 11（P2）幂等续删。内存态不动，等下次 tick 重试。 */
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        pair->verify_timer_armed = true;
        pair->verify_deadline_ms = pair_now_ms(pair) + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_ROLLBACK_SWAP) {
        /* J2 落盘失败：内存槽位保持「未验证 active + 旧备份」原样，不得走
         * drop_candidate()/改 state —— 候选槽与本事务无关，旧备份必须保留。
         * 与 J4 失败一致，重新武装 T_VERIFY_UNCONFIRMED 以便下轮重试。 */
        pair->last_error = (result->failed_op == RX_PAIR_OP_NVS_COMMIT ||
                            result->failed_op == RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING ||
                            result->failed_op == RX_PAIR_OP_NVS_PROMOTE_BACKUP)
                               ? AGENT_AIR_ERR_NVS_FAIL
                               : AGENT_AIR_ERR_AUTH_FAIL;
        pair->nvs_fail_count++;
        pair->verify_timer_armed = true;
        pair->verify_deadline_ms = pair_now_ms(pair) + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_JOURNAL_FLUSH) {
        /* 清零没落盘 → 标志必须保留，下次 tick 重试；**不得**清内存 journal，
         * 否则又回到「内存干净、NVS 残留」的分叉。也不得走下面 drop_candidate()
         * 那条路：候选早已丢弃，此处失败与配对事务本身无关。 */
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        pair->journal_clear_pending = true;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_DELETE_BACKUP) {
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        /* §6.9.3：① 之后 ② 之前失败 → 保留 DELETE_PENDING 标记，重启/重试后继续 ②（幂等） */
        pair->purge_in_progress = false;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        if (pair->state == RX_PAIR_STATE_COMMITTING) {
            pair->state = RX_PAIR_STATE_BONDED;
        }
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_PLAIN_PEER ||
        pair->plan_kind == RX_PAIR_PLAN_CANDIDATE_PEER) {
        /* R4 已落盘，R5/R7 失败不能只清内存；保留候选身份供两阶段删除。 */
        pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        rx_pair_request_candidate_cleanup(pair);
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_WINDOW_PLAIN_PEER) {
        /* peer 切换失败：旧 active Bond 与内存状态不变，短暂退避后重试。 */
        pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        pair->window_plain_deadline_ms = pair_now_ms(pair) + 100u;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_WINDOW_RESTORE_PEER) {
        /* 恢复 active peer 失败：保持 PEER_PLAIN 记录，下轮 tick 继续重试。 */
        pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_CANDIDATE_CLEANUP) {
        /* 清理可幂等重试；即使失败发生在物理回收之后，重新标记并回收同一
         * slot2 也不会提升候选或改动旧 active。 */
        pair->last_error = (result->failed_op == RX_PAIR_OP_NVS_COMMIT ||
                            result->failed_op == RX_PAIR_OP_NVS_MARK_PENDING_DELETE ||
                            result->failed_op == RX_PAIR_OP_NVS_RECYCLE_SLOT2)
                               ? AGENT_AIR_ERR_NVS_FAIL
                               : AGENT_AIR_ERR_AUTH_FAIL;
        pair->candidate_cleanup_pending = true;
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_PERSIST_PENDING) {
        /* R4 计划不含 Peer 操作，失败时旧 Peer 配置保持原样。 */
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        drop_candidate(pair);
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (pair->plan_kind == RX_PAIR_PLAN_KEY_SWITCH ||
        pair->plan_kind == RX_PAIR_PLAN_PVL_COMMIT) {
        /* R8/J0 已建立候选 Peer。失败必须统一走 PENDING 删除、journal 清理
         * 和 pending_prev_gen 回退，不能留下“内存无候选、Peer 仍是候选”的分叉。 */
        if (result->failed_op == RX_PAIR_OP_NVS_WRITE_PENDING ||
            result->failed_op == RX_PAIR_OP_NVS_COMMIT) {
            pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
            pair->nvs_fail_count++;
        } else {
            pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        }
        rx_pair_request_candidate_cleanup(pair);
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    if (result->failed_op == RX_PAIR_OP_NVS_WRITE_PENDING ||
        result->failed_op == RX_PAIR_OP_NVS_COMMIT) {
        /*
         * §6.9.1 ②：NVS 失败 → 放弃本 transaction，**绝不触碰 peer**，
         * 上报空口错误码 16 NVS_FAIL（§10.1），active Bond 与备份保持不变。
         * 计划已在 COMMIT 处中止，DEL_PEER / ADD_PEER 从未执行。
         */
        pair->last_error = AGENT_AIR_ERR_NVS_FAIL;
        pair->nvs_fail_count++;
        pair->state = RX_PAIR_STATE_AWAIT_CONFIRM;
        drop_candidate(pair);
        pair->plan_kind = RX_PAIR_PLAN_NONE;
        return;
    }

    /*
     * §6.9.1 ③④：peer 操作失败 → glue 已用旧配置恢复 peer，并把 NVS 里的
     * pending 标废弃；本模块丢弃候选，active 与备份不变。
     * 说明：§10.1 的空口错误码表没有“esp_now peer 操作失败”专用码，
     * 这里复用 15 AUTH_FAIL（LMK 安装失败），属文档缺口，已在报告中提出。
     */
    pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
    pair->state = RX_PAIR_STATE_AWAIT_CONFIRM;
    drop_candidate(pair);
    pair->plan_kind = RX_PAIR_PLAN_NONE;
}

bool rx_pair_handle_rebind_request(rx_pair_t *pair,
                                   const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                   const agent_rebind_request_payload_t *payload,
                                   uint8_t *result_out)
{
    uint8_t result;

    if (pair == NULL || src_mac == NULL || payload == NULL || result_out == NULL) {
        return false;
    }
    /* §6.9：reason 只有 0/1/2，其余拒绝 */
    if (payload->reason > (uint8_t)AGENT_REBIND_REASON_FACTORY_RESET) {
        *result_out = (uint8_t)AGENT_RESULT_BAD_STATE;
        pair->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        pair->rejected_count++;
        return false;
    }
    /* 必须已绑定，且源 MAC 等于当前 active Bond 的 MAC（在线换绑只接受当前对端） */
    if (!pair->active.valid || !mac_equal(pair->active.mac, src_mac)) {
        *result_out = (uint8_t)AGENT_RESULT_AUTH_FAIL;
        pair->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        pair->rejected_count++;
        return false;
    }
    /* §6.9：等同 CDC PAIR 命令效果，开 60 s 窗口；已有 Bond 不立即清除 */
    result = (uint8_t)AGENT_RESULT_ACCEPT;
    *result_out = result;
    pair->rebind_count++;
    {
        uint32_t now = pair_now_ms(pair);
        open_window_internal(pair, false, now);
        /* 加密 ACK 由 rx_link 紧随本函数发出；延迟后再把 peer 降为 PEER_PLAIN，
         * 使 TX 的 2000 ms 自动确认等待后的首个明文 pair_request 可被接收。 */
        rx_pair_arm_window_plain_peer(pair, now, RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS);
    }
    return true;
}

/*
 * §6.9.3.1 R12/T8：本函数**只置位 bond_verified 并记录 verified_at_ms**。
 * 唯一调用入口是 rx_link 在业务包门禁（加密 + 绑定 MAC + 当前业务 session）
 * 全部通过之后：link_ack(ACCEPT) 发出本身**不算**验证成功。删除备份的时机
 * 由 rx_pair_tick() 在 T_TX_PURGE_DELAY 到期后回报，再经 rx_pair_purge_backup()
 * 产出两阶段计划。这样「重启后立即删备份」天然不可达：verified_at_* 不持久化，
 * 重启后必须再收到首个合法业务包才会重新起算。
 */
bool rx_pair_notify_link_verified(rx_pair_t *pair, uint32_t generation)
{
    if (pair == NULL) {
        return false;
    }
    /* §6.9.3 R12：判据是 link_ack 之后收到同一 bond_generation、同一业务
     * session 的合法 TX 包；入口门禁由 rx_link 完成，这里只校验世代一致。 */
    if (!pair->active.valid || pair->active.generation != generation) {
        return false;
    }
    pair->active.bond_verified = true;
    /* role 随之升级为 ACTIVE_VERIFIED（§6.9.3.1 ST-2 → ST-5 的唯一入口）。
     * 只有从 UNVERIFIED 跃迁时新增写回请求；已从 NVS 恢复为 VERIFIED 的重复
     * R12 不再产生写放大。若上次写回失败，pending 会保持到重试成功。 */
    if (pair->active.role != (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED) {
        pair->active_role_flush_pending = true;
    }
    pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED;
    if (!pair->verified_at_valid) {
        pair->verified_at_valid = true;
        pair->verified_at_ms = pair_now_ms(pair);
    }
    /* 验证成功即撤销 T_VERIFY_UNCONFIRMED：J4 不再有机会触发。 */
    pair->verify_timer_armed = false;
    pair->verify_deadline_ms = 0u;
    /* V1.8 §6.9.3.1（4）清除点①（R12 置位）：本 J0 的事务目的已达成，
     * journal（含 resp_ctx）必须重置为 NONE/S0_IDLE/0。
     * 只置 journal_clear_pending —— 清零要**落盘**（glue 的
     * {CLEAR_JOURNAL, COMMIT} 计划，由 tick 的 journal_flush_due 驱动），
     * 不得只改内存，否则重启后行 5 会拿旧 resp_ctx 重发一条已过时的
     * link_ack。若此刻 journal 已是 NONE（从未有 J0 或已被清除），
     * rx_pair_journal_flush_ops 仍会产出无害的清零计划，等价幂等。 */
    if (pair->journal.txn_kind == (uint8_t)TX_TXN_PVL_COMMIT) {
        pair->journal_clear_pending = true;
    }
    pair->pv_armed = false;
    pair->pv_sent_at_ms = 0u;
    /*
     * BONDED 是「换钥完成、等待 bond_verified 判据」的过渡态（见枚举注释）：
     * R12 置位后必须回到已绑定稳态 IDLE。否则 J1/J0 提交或 J2 回滚之后 RX
     * 永远停在 BONDED，而换绑窗口的明文 peer 降级（rx_pair_window_plain_peer_ops
     * 与 rx_pair_arm_window_plain_peer 均要求 state==IDLE）永远不生效——下次
     * 在线重绑时 RX 窗口开了、advertise 也发了，但 peer 仍是加密态，TX 的明文
     * pair_request 被 ESP-NOW 层丢弃，TX 1.6 s 后以 LINK_LOSS 失败。POC-8 的
     * J2 回滚后 RX 只能靠重启（load_bond 把 state 置 IDLE）才恢复，即此缺陷。
     */
    if (pair->state == RX_PAIR_STATE_BONDED) {
        pair->state = RX_PAIR_STATE_IDLE;
    }
    return true;
}

bool rx_pair_active_role_flush_ops(rx_pair_t *pair,
                                   rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    if (!pair->active_role_flush_pending) {
        return false;
    }
    /* active 换代或删除时 pending 会同步撤销；这里再守一道，禁止把旧代
     * 写回请求落到新的 UNVERIFIED 记录或空槽上。 */
    if (!pair->active.valid ||
        pair->active.role != (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    ops[0] = RX_PAIR_OP_NVS_WRITE_ACTIVE;
    ops[1] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 2u;
    pair->plan_kind = RX_PAIR_PLAN_ACTIVE_ROLE_FLUSH;
    return true;
}

/*
 * J3 唯一门控（协议 §6.9.3.1 R12/T8）。
 * 判据：新 Bond role ∈ {ACTIVE_UNVERIFIED, ACTIVE_VERIFIED} AND
 *       bond_verified == true AND now_ms − verified_at_ms ≥ T_TX_PURGE_DELAY。
 * 窗口内必须同时保留新旧两代 LMK 上下文（rx_link 的 dual-key 期）。
 */
bool rx_pair_purge_allowed(const rx_pair_t *pair, const char **blocked_reason)
{
    uint32_t now;

    if (pair == NULL) {
        if (blocked_reason != NULL) {
            *blocked_reason = "null";
        }
        return false;
    }
    if (!pair->backup.valid) {
        /* 首次配对无旧备份可删（详设 §16.19：VERIFIED --> LINK 无备份分支） */
        if (blocked_reason != NULL) {
            *blocked_reason = "no_backup";
        }
        return false;
    }
    if (pair->purge_in_progress) {
        if (blocked_reason != NULL) {
            *blocked_reason = "in_progress";
        }
        return false;
    }
    if (!pair->active.valid || !pair->active.bond_verified) {
        if (blocked_reason != NULL) {
            *blocked_reason = "not_verified";
        }
        return false;
    }
    if (!pair->verified_at_valid) {
        if (blocked_reason != NULL) {
            *blocked_reason = "not_verified";
        }
        return false;
    }
    now = pair_now_ms((rx_pair_t *)pair);
    if (!time_reached(now, pair->verified_at_ms + RX_PAIR_T_TX_PURGE_DELAY_MS)) {
        if (blocked_reason != NULL) {
            *blocked_reason = "purge_delay";
        }
        return false;
    }
    if (blocked_reason != NULL) {
        *blocked_reason = NULL;
    }
    return true;
}

bool rx_pair_purge_backup(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    const char *blocked = NULL;

    if (op_count != NULL) {
        *op_count = 0;
    }
    if (pair == NULL || !rx_pair_purge_allowed(pair, &blocked)) {
        return false;
    }
    if (ops != NULL && op_count != NULL) {
        /* §6.9.3.2 J3：① 置 DELETE_PENDING → commit（可逆点）→
         *               ② ERASED 并回收槽位 → commit（不可逆）。
         * ① 之后 ② 之前掉电，重启按行 11（P2）幂等续删。 */
        ops[0] = RX_PAIR_OP_NVS_MARK_DELETE_PENDING;
        ops[1] = RX_PAIR_OP_NVS_COMMIT;
        ops[2] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
        ops[3] = RX_PAIR_OP_NVS_COMMIT;
        *op_count = 4u;
    }
    pair->plan_kind = RX_PAIR_PLAN_DELETE_BACKUP;
    pair->purge_in_progress = true;
    /* ① 的“置 DELETE_PENDING”在计划里，内存标志同步置位，掉电后仍可按幂等继续 ② */
    pair->backup.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
    return true;
}

/*
 * ESPNOW_DEL_PEER / ESPNOW_ADD_PEER 的目标记录。
 *
 * 必须由本模块给出：rx_pair_apply_ops_result() 在整个计划执行**之后**才在内存里
 * 提升 active / 降级 backup，所以 glue 在跑 peer 操作时看到的槽位还是旧布局，
 * 自行推断必然选错世代（换钥期会注册旧代 LMK，行 8 回滚会注册新代 LMK）。
 * 返回 NULL 表示 peer = PEER_NONE，glue 不得注册任何 peer。
 */
const rx_pair_bond_t *rx_pair_peer_target(const rx_pair_t *pair)
{
    if (pair == NULL) {
        return NULL;
    }
    switch (pair->recovery_row) {
    case 1u:   /* 只回收损坏的 slot2，active_gen 不受影响 */
    case 9u:   /* J3 清备份，active_gen 不受影响 */
    case 13u:  /* 丢弃 PENDING，peer 切回 active_gen 指向的旧代 */
    case 14u:  /* 稳定态 ACTIVE_*，peer 切 active_gen */
        return pair->active.valid ? &pair->active : NULL;
    case 2u:   /* active 记录损坏：有备份则旧备份转 ACTIVE_UNVERIFIED，
                * 无备份则回未绑定态、只剩 del_peer（目标是那条损坏记录本身） */
    case 8u:   /* J2 回滚续作：peer 切回旧代 */
        if (pair->recovery_row == 8u && pair->recovery_swapped) {
            /* S4 已交换：slot0 就是旧代（回滚目标），slot2 是待清的「源」。
             * peer 必须切到 slot0，绝不能切到马上要被 RECYCLE_SLOT2 清掉的源记录。 */
            return pair->active.valid ? &pair->active : NULL;
        }
        if (pair->backup.valid) {
            return &pair->backup;
        }
        return pair->active.valid ? &pair->active : NULL;
    case 4u:   /* J0/J1 前滚：PENDING 提升为 active */
    case 5u:
    case 6u:
    case 7u:
        if (pair->recovery_swapped) {
            /* 指针已交换：target 就在 slot0。此时 pending 槽往往是空的（slot2 装的
             * 是旧代 ROLLBACK_BACKUP，已被 rx_pair_load_bond 分流到 backup），
             * 若仍按 pending 取目标会得到 NULL，ADD_PEER 直接失败并把整机推进
             * SAFE_RECOVERY。 */
            return pair->active.valid ? &pair->active : NULL;
        }
        return pair->pending.valid ? &pair->pending : NULL;
    case 10u:  /* J4：active_gen ← 0；计划里只有 DEL_PEER，目标是被丢弃的 active */
        return pair->active.valid ? &pair->active : NULL;
    case 12u:  /* 只有 PENDING、无 active → 回未绑定态；DEL_PEER 目标是该 PENDING */
        return pair->pending.valid ? &pair->pending : NULL;
    case 11u:  /* P2 续删：slot==1 时要 DEL_PEER(active)，slot==2 无 peer 操作 */
    case 15u:  /* P5 清残留槽位：计划内无 peer 操作，取 active 只为兜底 */
    case 3u:   /* journal CRC 损坏 → §CRC-R，peer 由 tx_bond_recover() 判定 */
        return pair->active.valid ? &pair->active : NULL;
    default:
        break;
    }
    /* 非恢复路径（正常换钥 / J4 定时器到期）：pending 优先，其次 active。 */
    if (pair->pending.valid) {
        return &pair->pending;
    }
    if (pair->active.valid) {
        return &pair->active;
    }
    return NULL;
}

const rx_pair_bond_t *rx_pair_peer_target_for_op(const rx_pair_t *pair,
                                                 rx_pair_op_t op)
{
    if (pair == NULL) {
        return NULL;
    }
    if (pair->plan_kind == RX_PAIR_PLAN_CANDIDATE_CLEANUP) {
        if (op == RX_PAIR_OP_ESPNOW_DEL_PEER) {
            return pair->pending.valid ? &pair->pending : NULL;
        }
        if (op == RX_PAIR_OP_ESPNOW_ADD_PEER) {
            return (pair->pending.prev_gen != 0u && pair->active.valid &&
                    pair->active.generation == pair->pending.prev_gen)
                       ? &pair->active
                       : NULL;
        }
    }
    if (pair->plan_kind == RX_PAIR_PLAN_WINDOW_PLAIN_PEER ||
        pair->plan_kind == RX_PAIR_PLAN_WINDOW_RESTORE_PEER) {
        return pair->active.valid ? &pair->active : NULL;
    }
    if ((pair->plan_kind == RX_PAIR_PLAN_PLAIN_PEER ||
         pair->plan_kind == RX_PAIR_PLAN_CANDIDATE_PEER) &&
        (op == RX_PAIR_OP_ESPNOW_DEL_PEER ||
         op == RX_PAIR_OP_ESPNOW_ADD_PEER ||
         op == RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER)) {
        return pair->pending.valid ? &pair->pending : NULL;
    }
    if (pair->plan_kind == RX_PAIR_PLAN_ROLLBACK_SWAP &&
        (op == RX_PAIR_OP_ESPNOW_DEL_PEER || op == RX_PAIR_OP_ESPNOW_ADD_PEER)) {
        /* J2 槽位迁移在 apply 之后才在内存生效：跑 peer 操作时 active 仍是
         * 待删除的新代，回滚目标（事务完成后 active_gen 指向的旧代）在 backup。
         * 若在此读 active 会把新代 LMK 注册进 peer，旧代 link_request 永远解不开。 */
        return pair->backup.valid ? &pair->backup
                                  : (pair->active.valid ? &pair->active : NULL);
    }
    return rx_pair_peer_target(pair);
}

/*
 * J4 DISCARD_ACTIVE（协议 §6.9.3.2）。
 * 触发条件唯一：T_VERIFY_UNCONFIRMED 到期、bond_verified 仍为 false，且
 * **backup_gen == 0**（首次配对，无可回滚备份；backup_gen != 0 时走 J2）。
 * **backup_gen 全程保持 0，不得改写（I6/I8）**；RX 两槽模型下 slot2 承载的
 * 是上一代 ROLLBACK_BACKUP，J4 只清 slot0，不得触碰 slot2。
 */
bool rx_pair_discard_active(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0;
    }
    if (pair == NULL || !pair->active.valid) {
        return false;
    }
    if (pair->active.role != (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED ||
        pair->active.bond_verified) {
        /* I8：J4 只清 ACTIVE_UNVERIFIED。重启后 bond_verified 按协议必为
         * false，必须同时检查持久化 role，不能让误调用删除 ACTIVE_VERIFIED。 */
        return false;
    }
    if (pair->backup.valid) {
        /* 提交后判据一律用 backup_gen：有旧备份必须走 J2 回滚旧代，
         * 不得走 J4 丢弃（J2/J4 由 backup_gen 唯一二选一，二者互斥）。 */
        return false;
    }
    /* 没有地方承载计划就什么都不改：plan_kind / erase_state / 定时器撤销都是
     * 不可逆的内存副作用，一旦置上而 op 计划从未交给 port.on_pair_ops 落盘，
     * 重启后 §6.9.1.6 P1 会看到「erase_state = DELETE_PENDING 但 NVS 里
     * 什么都没写」的自相矛盾现场。 */
    if (ops == NULL || op_count == NULL) {
        return false;
    }
    ops[0] = RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING;
    ops[1] = RX_PAIR_OP_NVS_COMMIT;
    ops[2] = RX_PAIR_OP_NVS_RECYCLE_ACTIVE;
    ops[3] = RX_PAIR_OP_NVS_COMMIT;
    ops[4] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    *op_count = 5u;
    pair->plan_kind = RX_PAIR_PLAN_DISCARD_ACTIVE;
    pair->active.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
    pair->verify_timer_armed = false;
    return true;
}

/*
 * J2 ROLLBACK_SWAP（协议 §6.9.1.1 R11 / §6.9.3.2）。
 * 触发条件唯一：T_VERIFY_UNCONFIRMED 到期、bond_verified 仍为 false，且
 * **backup_gen != 0**（存在 role=ROLLBACK_BACKUP 的旧代）。backup_gen == 0
 * 时返回 false，由 glue 改走 J4。事务方向仍为 forward-only：
 *   S1（intent 首写 + 源标记同一次 COMMIT 落盘）：journal=J2/S1，
 *      source=当前未验证 active（新代）、target=backup（旧代）；
 *      源记录 erase_state → DELETE_PENDING（可逆点）。
 *   S4：PROMOTE_BACKUP 把旧代写回 slot0（ACTIVE_UNVERIFIED、KEEP）并回收
 *      slot2（backup_gen ← 0，I6 第二处 / I8 第二处）。
 *   S5：CLEAR_JOURNAL + COMMIT 落盘终态（S5_DONE），peer 切到 active_gen
 *      指向的世代（旧代）。
 * 槽位迁移与 journal 写入在同一次 COMMIT 内原子落盘；掉电按恢复表行 8 前滚。
 */
bool rx_pair_rollback_swap(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0;
    }
    if (pair == NULL || !pair->active.valid || !pair->backup.valid) {
        return false;
    }
    /* 只回滚未验证的 active；已验证（R12 置位）不得回滚。 */
    if (pair->active.role != (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED ||
        pair->active.bond_verified) {
        return false;
    }
    /* I3：active 与 backup 不得是同一世代。 */
    if (pair->active.generation == pair->backup.generation) {
        return false;
    }
    if (ops == NULL || op_count == NULL) {
        return false;
    }
    rx_pair_journal_begin(pair, TX_TXN_ROLLBACK_SWAP,
                          pair->backup.generation, pair->active.generation);
    ops[0] = RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING;
    ops[1] = RX_PAIR_OP_NVS_COMMIT;
    ops[2] = RX_PAIR_OP_NVS_PROMOTE_BACKUP;
    ops[3] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
    ops[4] = RX_PAIR_OP_NVS_COMMIT;
    ops[5] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    ops[6] = RX_PAIR_OP_ESPNOW_ADD_PEER;
    *op_count = 7u;
    pair->plan_kind = RX_PAIR_PLAN_ROLLBACK_SWAP;
    pair->active.erase_state = (uint8_t)TX_ERASE_DELETE_PENDING;
    pair->verify_timer_armed = false;
    return true;
}

uint16_t rx_pair_last_error(const rx_pair_t *pair)
{
    if (pair == NULL) {
        return (uint16_t)AGENT_AIR_ERR_NONE;
    }
    return pair->last_error;
}

/* =====================================================================
 * bond_journal 与掉电恢复（协议 V1.8 §6.9.1.6 / §6.9.3.1）
 *
 * journal 只保证 NVS 一致性，**不代替空中重发**（协议 §6.9.1.6 强制原则句）。
 * 恢复判定固定优先级 P0(CRC) → P1(journal 中间态) → P2(待删) → P3(PENDING
 * 残留) → P4(稳定态) → P5(残留槽位)，先判先出、不得并列。
 * ===================================================================== */

void rx_pair_journal_begin(rx_pair_t *pair, tx_txn_kind_t kind,
                           uint32_t target_gen, uint32_t source_gen)
{
    if (pair == NULL) {
        return;
    }
    /* 新事务开启即覆盖旧 journal，待落盘的「清零」动作随之作废：
     * 若不清标志，flush 计划会把刚开始的事务 journal 抹掉。 */
    pair->journal_clear_pending = false;
    /* 起始值一律 S1_TARGET_WRITTEN，废止 S0_IDLE 作为事务起始值。 */
    pair->journal.txn_kind = (uint8_t)kind;
    pair->journal.txn_step = (uint8_t)TX_TXN_S1_TARGET_WRITTEN;
    pair->journal.target_gen = target_gen;
    pair->journal.source_gen = source_gen;
    pair->journal.crc_valid = true;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
}

void rx_pair_journal_advance(rx_pair_t *pair, tx_txn_step_t step)
{
    if (pair == NULL) {
        return;
    }
    /* txn_step 单调性：只允许前进，不得回退。 */
    if (step <= (tx_txn_step_t)pair->journal.txn_step) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return;
    }
    pair->journal.txn_step = (uint8_t)step;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
}

void rx_pair_journal_clear(rx_pair_t *pair)
{
    if (pair == NULL) {
        return;
    }
    /* 清零 journal（含 resp_ctx，memset 覆盖）。 */
    memset(&pair->journal, 0, sizeof(pair->journal));
    pair->journal.txn_step = (uint8_t)TX_TXN_S0_IDLE;
    pair->journal.crc_valid = true;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
}

bool rx_pair_journal_arm_resp(rx_pair_t *pair, const tx_resp_ctx_t *ctx)
{
    if (pair == NULL || ctx == NULL) {
        return false;
    }
    /* I9/动作 A0：只允许在 J0 且 step==S5_DONE 时武装；S5B/S6/S7 重复调用
     * 一律拒绝（txn_step 单调推进、不得回退，resp_ctx 也不得半途改写）。 */
    if (pair->journal.txn_kind != (uint8_t)TX_TXN_PVL_COMMIT ||
        pair->journal.txn_step != (uint8_t)TX_TXN_S5_DONE) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    /* link_session_id 必须非零（业务会话定义），且 ACK 必须是 ACCEPT。 */
    if (ctx->link_session_id == 0u ||
        ctx->result != (uint8_t)AGENT_RESULT_ACCEPT) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    /* resp_ctx 与 step=S5B 是同一次写入（同一次落盘）：先填 ctx，再推进
     * step 并重算 CRC，两步都在内存完成，由调用方紧随其后的 NVS_COMMIT 一次落盘。 */
    pair->journal.resp_ctx = *ctx;
    pair->journal.txn_step = (uint8_t)TX_TXN_S5B_RESP_ARMED;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
    /* 清除点③ T_PV_TTL 自响应发出（= S5B 落盘）时刻起算 5 s。 */
    pair->pv_armed = true;
    pair->pv_sent_at_ms = pair_now_ms(pair);
    return true;
}

bool rx_pair_journal_resp_armed(const rx_pair_t *pair)
{
    if (pair == NULL) {
        return false;
    }
    return pair->journal.txn_kind == (uint8_t)TX_TXN_PVL_COMMIT &&
           (pair->journal.txn_step == (uint8_t)TX_TXN_S5B_RESP_ARMED ||
            pair->journal.txn_step == (uint8_t)TX_TXN_S6_RESP_SENT ||
            pair->journal.txn_step == (uint8_t)TX_TXN_S7_REGISTERED);
}

const tx_resp_ctx_t *rx_pair_journal_resp_ctx(const rx_pair_t *pair)
{
    if (!rx_pair_journal_resp_armed(pair)) {
        return NULL;
    }
    return &pair->journal.resp_ctx;
}

/* =====================================================================
 * V1.8 §6.9.1.8 PVL/J0：前提交候选建链事务的 rx_link 编排 API
 *
 * PVL 的识别由 rx_link 在通用 session 校验之前完成，rx_pair 只提供：
 *   - 条件①③④的只读判定（②由 rx_link 的「candidate LMK 解密成功」给出）；
 *   - J0 事务的 journal + 槽位迁移计划（与 J1 同构，但 journal 不清零）；
 *   - 动作 A0/C/D 的 journal 推进与单步落盘计划。
 * 全部副作用仍由 glue 执行计划，rx_link 只在回报成功后发包/推进。
 * ===================================================================== */

bool rx_pair_pvl_match(const rx_pair_t *pair,
                       const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                       uint32_t gen_candidate)
{
    if (pair == NULL || src_mac == NULL) {
        return false;
    }
    /* 条件①：存在 role=PENDING 候选，且对端 MAC == 来源 MAC。
     * 条件③：bond_generation == PENDING 的 gen_candidate。
     * 条件②（candidate peer / LMK 解密）与④（session==0）由 rx_link 判定。 */
    return pair->pending.valid && pair->peer_state == RX_PAIR_PEER_CANDIDATE &&
           pair->pending.role == (uint8_t)TX_BOND_ROLE_PENDING &&
           memcmp(pair->pending.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE) == 0 &&
           pair->pending.generation == gen_candidate;
}

bool rx_pair_sgl_match(const rx_pair_t *pair,
                       const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                       uint32_t gen_active)
{
    if (pair == NULL || src_mac == NULL) {
        return false;
    }
    /* 条件①：来源 MAC == active 记录 peer_mac；
     * 条件③：bond_generation == gen_active 且 role ∈ {AU, AV}（PENDING 已不存在）。
     * 条件②（peer∈{CANDIDATE,ACTIVE}）与④（session==0）由 rx_link 判定。 */
    if (!pair->active.valid || pair->active.generation != gen_active ||
        memcmp(pair->active.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE) != 0) {
        return false;
    }
    return pair->active.role == (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED ||
           pair->active.role == (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED;
}

bool rx_pair_pvl_begin(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    /* 前置：必须有 PENDING 候选，且当前无进行中的其他事务（五者互斥）。
     * 注意 PVL 本身由 rx_link 在「通用 session 校验前」命中，此时 journal 可能
     * 仍是上一事务残留；若已有进行中的 J0（S1..S5），说明重入，直接拒绝。 */
    if (!pair->pending.valid ||
        pair->pending.role != (uint8_t)TX_BOND_ROLE_PENDING) {
        return false;
    }
    if (pair->journal.txn_kind == (uint8_t)TX_TXN_PVL_COMMIT &&
        pair->journal.txn_step >= (uint8_t)TX_TXN_S1_TARGET_WRITTEN) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    /* J0 intent 首写：source_gen = pending_prev_gen、target_gen = gen_candidate。
     * 与 J1 同构的六步计划（V1.8 步骤 1–6）：
     *   ① COMMIT        —— 落 journal=S1 intent（I7，先于任何槽位迁移）
     *   ② DEL_PEER      —— 删除候选 LMK 旧 peer（同 MAC 只一份）
     *   ③ ADD_PEER      —— 用候选 LMK 重新添加（peer 配置切 PEER_ACTIVE）
     *   ④ PROMOTE_ACTIVE—— slot2(PENDING) → slot0(ACTIVE_UNVERIFIED)
     *   ⑤ DEMOTE_ACTIVE —— 旧 slot0 → slot2(ROLLBACK_BACKUP)
     *   ⑥ COMMIT        —— 原子落盘槽位迁移
     * PENDING 已在 pair_request 阶段落盘，故无需 WRITE_PENDING。
     * **不含 CLEAR_JOURNAL**：J0 保留 journal 至三个清除点。 */
    rx_pair_journal_begin(pair, TX_TXN_PVL_COMMIT,
                          pair->pending.generation,
                          pair->pending.prev_gen);
    ops[0] = RX_PAIR_OP_NVS_COMMIT;
    ops[1] = RX_PAIR_OP_ESPNOW_DEL_PEER;
    ops[2] = RX_PAIR_OP_ESPNOW_ADD_PEER;
    ops[3] = RX_PAIR_OP_NVS_PROMOTE_ACTIVE;
    ops[4] = RX_PAIR_OP_NVS_DEMOTE_ACTIVE;
    ops[5] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 6u;
    pair->plan_kind = RX_PAIR_PLAN_PVL_COMMIT;
    pair->pending_write_count++;
    pair->state = RX_PAIR_STATE_COMMITTING;
    pair->commit_failed = false;
    return true;
}

bool rx_pair_pvl_arm_resp(rx_pair_t *pair, const tx_resp_ctx_t *ctx,
                          rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ctx == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    /* 复用动作 A0 的内存写入（S5_DONE → S5B + resp_ctx + 武装 T_PV_TTL），
     * 再产出一步 COMMIT 把 S5B + resp_ctx 原子落盘。 */
    if (!rx_pair_journal_arm_resp(pair, ctx)) {
        return false;
    }
    ops[0] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 1u;
    pair->plan_kind = RX_PAIR_PLAN_NONE; /* 单步 COMMIT，无需 apply 改槽位 */
    return true;
}

bool rx_pair_pvl_note_enqueued(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    /* 动作 C：只允许在 S5B_RESP_ARMED 推进（入队失败会保持 S5B，
     * 由 TX 重发命中 SGL 组合 2/4 重新走完整动作序）。 */
    if (pair->journal.txn_kind != (uint8_t)TX_TXN_PVL_COMMIT ||
        pair->journal.txn_step != (uint8_t)TX_TXN_S5B_RESP_ARMED) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    rx_pair_journal_advance(pair, TX_TXN_S6_RESP_SENT);
    ops[0] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 1u;
    pair->plan_kind = RX_PAIR_PLAN_NONE;
    return true;
}

bool rx_pair_pvl_note_sent(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0u;
    }
    if (pair == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    /* 动作 D：发送完成回调（无论成功失败）。单调推进：允许 S5B→S7（回调
     * 先于动作 C 返回时合并覆盖 S6）与 S6→S7 两种入口；不得对 NONE/S5 推进。 */
    if (pair->journal.txn_kind != (uint8_t)TX_TXN_PVL_COMMIT ||
        (pair->journal.txn_step != (uint8_t)TX_TXN_S5B_RESP_ARMED &&
         pair->journal.txn_step != (uint8_t)TX_TXN_S6_RESP_SENT)) {
        pair->last_error = (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    if (pair->journal.txn_step == (uint8_t)TX_TXN_S5B_RESP_ARMED) {
        /* 回调先于动作 C：S7 写入合并覆盖 S6（等价跳过），保持单调。 */
        rx_pair_journal_advance(pair, TX_TXN_S6_RESP_SENT);
    }
    rx_pair_journal_advance(pair, TX_TXN_S7_REGISTERED);
    ops[0] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 1u;
    pair->plan_kind = RX_PAIR_PLAN_NONE;
    return true;
}

bool rx_pair_journal_flush_ops(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0;
    }
    if (pair == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    if (!pair->journal_clear_pending) {
        return false; /* 没有待落盘的清零，不产出空计划 */
    }
    /* 两步计划：CLEAR_JOURNAL 只改内存，紧随的 COMMIT 才把它写进 NVS。
     * 二者不得拆开，也不得省略 COMMIT —— 省略就等于从来没清过。 */
    ops[0] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
    ops[1] = RX_PAIR_OP_NVS_COMMIT;
    *op_count = 2u;
    pair->plan_kind = RX_PAIR_PLAN_JOURNAL_FLUSH;
    return true;
}

/*
 * 把 rx_pair 的 active/pending/backup 三槽映射为 tx_bond_t 双槽视图，
 * 以便调用与 TX 侧**同一个** tx_bond_recover()。
 * 协议禁止第二套恢复逻辑，故这里只做视图映射、不做任何判定。
 *
 * crc_valid 直接取持久化的 record_crc 校验结果（glue 读回时已算好并存进
 * record_crc_fail 语义），不再硬编码 true —— 否则 §CRC-R1 的记录级前置门
 * 与 §6.9.1.6 行 1/行 2 永远不可达。
 */
static void pair_build_bond_view(const rx_pair_t *pair, tx_bond_t *view)
{
    memset(view, 0, sizeof(*view));
    tx_bond_init(view, NULL);

    if (pair->active.valid) {
        tx_bond_record_t *r = &view->slots[0];
        r->present = true;
        r->crc_valid = rx_pair_bond_crc_ok(&pair->active);
        r->role = (tx_bond_role_t)pair->active.role;
        r->erase_state = (tx_erase_state_t)pair->active.erase_state;
        r->generation = pair->active.generation;
        memcpy(r->mac, pair->active.mac, AGENT_PROTOCOL_MAC_SIZE);
        memcpy(r->lmk, pair->active.lmk, AGENT_PROTOCOL_LMK_SIZE);
        /* V1.8：记录级 resp_* 已废止，恢复上下文经 view->journal 传递 */
        if (r->erase_state != TX_ERASE_ERASED) {
            view->active_gen = pair->active.generation;
        }
    }
    if (pair->pending.valid || pair->backup.valid) {
        /* slot2 是 pending 与 backup 共用的物理槽，二者互斥（RX_PAIR_BOND_SLOTS 2） */
        const rx_pair_bond_t *src = pair->pending.valid ? &pair->pending
                                                        : &pair->backup;
        tx_bond_record_t *r = &view->slots[1];
        r->present = true;
        r->crc_valid = rx_pair_bond_crc_ok(src);
        r->role = (tx_bond_role_t)src->role;
        r->erase_state = (tx_erase_state_t)src->erase_state;
        r->generation = src->generation;
        r->prev_gen = src->prev_gen;
        memcpy(r->mac, src->mac, AGENT_PROTOCOL_MAC_SIZE);
        memcpy(r->lmk, src->lmk, AGENT_PROTOCOL_LMK_SIZE);
        /* V1.8：记录级 resp_* 已废止，恢复上下文经 view->journal 传递 */
        if (r->erase_state == TX_ERASE_ERASED) {
            /* 行 15：ERASED 的残留槽位不得参与 active_gen/backup_gen 解析 */
        } else if (r->role == TX_BOND_ROLE_ROLLBACK_BACKUP) {
            view->backup_gen = src->generation;
        }
    }
    view->journal = pair->journal;
}

/* 记录必需字段完整性（§6.9.1.6 P0：「或必需字段缺失」） */
static bool pair_record_fields_ok(const rx_pair_bond_t *record)
{
    size_t i;

    if (record == NULL || !record->valid) {
        return true; /* 空槽不算损坏 */
    }
    if (record->generation == 0u) {
        return false;
    }
    switch ((tx_bond_role_t)record->role) {
    case TX_BOND_ROLE_ACTIVE_UNVERIFIED:
    case TX_BOND_ROLE_ACTIVE_VERIFIED:
    case TX_BOND_ROLE_PENDING:
    case TX_BOND_ROLE_ROLLBACK_BACKUP:
        break;
    default:
        return false;
    }
    for (i = 0; i < AGENT_PROTOCOL_MAC_SIZE; ++i) {
        if (record->mac[i] != 0u) {
            return true;
        }
    }
    return false; /* MAC 全 0：必需字段缺失 */
}

/* 一条记录是否「损坏」= CRC 失败 或 必需字段缺失（§6.9.1.6 P0 命中条件） */
static bool pair_record_damaged(const rx_pair_bond_t *record)
{
    if (record == NULL || !record->valid) {
        return false;
    }
    if (!rx_pair_bond_crc_ok(record)) {
        return true;
    }
    return !pair_record_fields_ok(record);
}

/*
 * 十六行掉电恢复表的内存终态应用（协议 §6.9.1.6）。
 * 只在 rx_pair_apply_ops_result() 回报成功后调用：本模块不直接执行 NVS/peer
 * 副作用，判定与落盘严格分离，避免「内存已改、NVS 未改」的分叉。
 */
static void recovery_apply_slots(rx_pair_t *pair)
{
    switch (pair->recovery_row) {
    case 1u:  /* slot2 记录损坏：物理清除并回收槽位 */
    case 11u: /* P2：按 DELETE_PENDING 标记续删 */
        if (pair->recovery_slot == 2u) {
            memset(&pair->pending, 0, sizeof(pair->pending));
            memset(&pair->backup, 0, sizeof(pair->backup));
            pair->pending_persisted = false;
        } else {
            /* 续删的是 active 自身（行 11 slot0）：NVS 键已被 RECYCLE_ACTIVE 擦除，
             * 内存态必须同步清零，否则会出现「NVS 已删、内存仍认为 active 有效」的
             * 分裂状态 —— peer_target 会指向一条磁盘上已不存在的代。 */
            memset(&pair->active, 0, sizeof(pair->active));
            /* V1.8：记录级 resp_* 已废止，槽位清零无需再清 resp_* */
            pair->state = RX_PAIR_STATE_IDLE;
        }
        break;

    case 2u: /* active 记录损坏：回滚旧代备份，或回未绑定态 */
        if (pair->backup.valid) {
            pair->active = pair->backup;
            pair->active.valid = true;
            pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
            pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
            pair->active.bond_verified = false;
            memset(&pair->backup, 0, sizeof(pair->backup));
        } else {
            memset(&pair->active, 0, sizeof(pair->active));
        }
        break;

    case 4u:  /* J0 且 step∈{S1..S5}：确定未发 → 前滚至 S5_DONE，journal 保持 */
    case 5u:  /* J0 且 step∈{S5B,S6,S7}：按 journal resp_ctx 恢复同一 session */
    case 6u:  /* J1 S1..S3：前滚至 S5_DONE */
    case 7u:  /* J1 S4/S5：前滚至 S5_DONE */
        if (pair->recovery_swapped) {
            /* 指针已交换（S4_POINTERS_SWAPPED 已落盘）：slot0 就是 target_gen，
             * slot2 是已降级的旧代 ROLLBACK_BACKUP。
             * 此处**绝不得**再执行「active 降级 + pending 提升」——
             * 那会用旧代备份覆写 active_gen，使世代每次重启翻一代（target/source
             * 来回摆），同时把真正的旧代备份从 slot2 挤掉。
             * 内存终态：active/backup 原样保留、pending 清空。 */
            if (pair->active.valid) {
                pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
                pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
                pair->active.bond_verified = false;
            }
        } else {
            if (pair->active.valid) {
                pair->backup = pair->active;
                pair->backup.valid = true;
                pair->backup.role = (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP;
                pair->backup.erase_state = (uint8_t)TX_ERASE_KEEP;
                pair->backup.prev_gen = 0u;
                pair->backup.bond_verified = false;
            } else {
                memset(&pair->backup, 0, sizeof(pair->backup));
            }
            if (pair->pending.valid) {
                pair->active = pair->pending;
                pair->active.valid = true;
                pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
                pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
                pair->active.bond_verified = false;
            }
        }
        memset(&pair->pending, 0, sizeof(pair->pending));
        pair->pending_persisted = false;
        pair->state = RX_PAIR_STATE_BONDED;
        break;

    case 8u: /* J2 前滚：旧代备份重新成为 active */
        if (pair->recovery_swapped) {
            /* S4 已交换：slot0 已是旧代（回滚目标），slot2 是标了 ROLLBACK_BACKUP
             * 的「源」（失败的新代）。剩余步骤 = S5 清源（由 RECYCLE_SLOT2 落盘）。
             * 此处不得再执行 PROMOTE_BACKUP —— 那会把失败的新代重新扶回 active，
             * 等于把已经回滚成功的事务又反转回去。 */
            if (pair->active.valid) {
                pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
                pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
                pair->active.bond_verified = false;
            }
            memset(&pair->backup, 0, sizeof(pair->backup));
        } else if (pair->backup.valid) {
            pair->active = pair->backup;
            pair->active.valid = true;
            pair->active.role = (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED;
            pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
            pair->active.bond_verified = false;
            memset(&pair->backup, 0, sizeof(pair->backup));
        }
        break;

    case 9u: /* J3 前滚：完成 DELETE_PENDING → ERASED 并回收备份槽位 */
        memset(&pair->backup, 0, sizeof(pair->backup));
        pair->purge_in_progress = false;
        break;

    case 10u: /* J4 前滚：丢弃 ACTIVE_UNVERIFIED，active_gen ← 0 */
        memset(&pair->active, 0, sizeof(pair->active));
        pair->pv_armed = false;
        pair->pv_sent_at_ms = 0u;
        pair->state = RX_PAIR_STATE_IDLE;
        break;

    case 12u: /* P3：只有 PENDING 且 pending_prev_gen == 0 → 回未绑定态 */
    case 13u: /* P3：PENDING + 旧代 active → 丢弃 PENDING，peer 切旧代 */
        memset(&pair->pending, 0, sizeof(pair->pending));
        pair->pending_persisted = false;
        pair->state = RX_PAIR_STATE_IDLE;
        break;

    case 15u: /* P5：ERASED 残留槽位 → 物理清除，不得当有效 Bond */
        if (pair->recovery_slot == 1u) {
            memset(&pair->active, 0, sizeof(pair->active));
        } else {
            memset(&pair->pending, 0, sizeof(pair->pending));
            memset(&pair->backup, 0, sizeof(pair->backup));
            pair->pending_persisted = false;
        }
        break;

    default: /* 行 3（转 §CRC-R）、行 14：无槽位变更 */
        break;
    }
    /* 前滚完成后的 journal 处理，必须与 rx_pair_recovery_ops() **逐行一一对应**：
     *   行 1/2/3 —— **必须保留** journal：P0 优先且排他，本次重启只处理损坏记录，
     *     残留的 journal 中间态留待下次重启按 P1 前滚（协议 §6.9.1.6 的「两次
     *     重启收敛」），提前清零等于销毁前滚证据。
     *   行 4/5 —— **保留**（V1.8）：行 4 前滚只把 step 推进到 S5_DONE（判定时
     *     已写内存、随计划 COMMIT 落盘），等 TX 重发命中 SGL；行 5 的 resp_ctx
     *     就是重启后的恢复数据来源，清了就丢。两行计划均不含 CLEAR_JOURNAL。
     *   行 6–10 —— 前滚至终点即事务完成：J1/J2/J4 的 S5、J3 的 S4 都带
     *     CLEAR_JOURNAL + COMMIT，内存与 NVS 同步清零。
     *   行 11–15 —— 计划**不含** CLEAR_JOURNAL（命中这些行时 P1 必未命中，
     *     journal 本就是 NONE/S0_IDLE），所以内存也不得清：清了就是「内存干净、
     *     NVS 仍带旧 blob」的无谓分叉，与本函数「只在落盘成功后同步内存」的
     *     四段分离契约相悖。
     * 真正的落盘清零发生在计划里的 NVS_CLEAR_JOURNAL + NVS_COMMIT 组合，
     * 本行只是让内存与 NVS 保持一致。 */
    if (pair->recovery_row >= 6u && pair->recovery_row <= 10u) {
        rx_pair_journal_clear(pair);
    }

    /* 恢复计划已经完成实际 DEL/ADD_PEER（或明确回到无 Peer）。核心状态不得
     * 继续停留在 load_bond 的 PEER_NONE；候选计时与清理请求也只属于掉电前的
     * 易失事务，恢复收敛后一律撤销。 */
    pair->peer_state = pair->active.valid ? RX_PAIR_PEER_ACTIVE
                                          : RX_PAIR_PEER_NONE;
    pair->candidate_abs_armed = false;
    pair->candidate_rel_armed = false;
    pair->candidate_abs_deadline_ms = 0u;
    pair->candidate_rel_deadline_ms = 0u;
    pair->candidate_cleanup_pending = false;
    pair->plain_window_armed = false;
    pair->plain_window_deadline_ms = 0u;
    pair->candidate_install_pending = false;
}

/*
 * 协议 §6.9.1.6 十六行掉电恢复表 + §6.9.3.1 §CRC-R。
 *
 * 固定判定优先级、先判先出：
 *   P0(CRC 行 1–3) → P1(journal 中间态 行 4–10) → P2(待删 行 11) →
 *   P3(PENDING 残留 行 12–13) → P4(稳定态 行 14/16) → P5(残留槽位 行 15)
 *
 * 本函数**只判定 + 只改非槽位内存态**（窗口、定时器、safe_recovery、行号），
 * 槽位变更一律推迟到 rx_pair_apply_ops_result() 回报成功之后，由
 * recovery_apply_slots() 统一执行；落盘计划由 rx_pair_recovery_ops() 产出。
 */
tx_crc_r_result_t rx_pair_recover(rx_pair_t *pair)
{
    tx_bond_t view;
    tx_crc_r_result_t result;
    const rx_pair_bond_t *slot2;
    uint32_t now;

    if (pair == NULL) {
        return TX_CRC_R_SAFE_RECOVERY;
    }
    pair->recovery_action = (uint8_t)TX_CRC_R_OK;
    pair->recovery_row = 0u;
    pair->recovery_slot = 0u;
    pair->recovery_swapped = false;
    /* 上电重新判定：待落盘的清零标志一律作废。此刻 journal 是刚从 NVS 读回的
     * 真实现场，残留中间态由 P1（行 4–10）前滚并清零，不需要 flush 计划。 */
    pair->journal_clear_pending = false;
    /* 角色是否已验证只认本次从 NVS 读回的 record；待写回是易失调度状态。 */
    pair->active_role_flush_pending = false;
    pair->verify_timer_armed = false;
    pair->verify_deadline_ms = 0u;
    pair->verified_at_valid = false;
    pair->purge_in_progress = false;
    now = pair_now_ms(pair);

    /* §CRC-R3 第 6 条：safe_recovery 是持久化标志，连续重启/超时/心跳恢复
     * 一律不得自行清除；唯一退出路径是 CDC PAIR 的显式重新配对授权。 */
    if (pair->safe_recovery) {
        pair->recovery_action = (uint8_t)TX_CRC_R_SAFE_RECOVERY;
        pair->recovery_row = 3u;
        close_window_internal(pair);
        return TX_CRC_R_SAFE_RECOVERY;
    }

    slot2 = pair->pending.valid ? &pair->pending
                                : (pair->backup.valid ? &pair->backup : NULL);

    /* ---------------- P0 ---------------- */
    /* 行 3（V1.8 重写）：bond_journal.journal_crc 损坏 → §CRC-R0 四分支
     * 证据表。journal 字段一律不可读，绝不重建、绝不前滚，一律按记录
     * 自身字段收敛；①② 同时置持久化标志 journal_recovery_needed。 */
    pair_build_bond_view(pair, &view);
    if (!pair->journal.crc_valid) {
        pair->recovery_row = 3u;
        result = tx_bond_recover(&view);
        pair->safe_recovery = view.safe_recovery;
        pair->journal_recovery_needed = view.journal_recovery_needed;
        pair->recovery_action = (uint8_t)result;
        switch (result) {
        case TX_CRC_R_R0_POINTER_ROLLBACK:
            /* ① 指针违反 I1–I4 且有可用备份：等同第 2 行「有备份回滚」。
             * 复用行 2 的落盘计划（标删旧 active → 提升备份 → 切 peer）与
             * 终态（peer 切旧代、t_uv' 起 8 s、关窗）。 */
            pair->recovery_row = 2u;
            pair->recovery_slot = 1u;
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            close_window_internal(pair);
            return result;
        case TX_CRC_R_R0_POINTER_UNBIND:
            /* ① 无可用备份：等同第 2 行「回未绑定态」，回收悬空 active。 */
            pair->recovery_row = 2u;
            pair->recovery_slot = 1u;
            pair->verify_timer_armed = false;
            open_window_internal(pair, true, now);
            return result;
        case TX_CRC_R_R0_STABLE_UNVER:
            /* ② 指针完好且存在 ACTIVE_UNVERIFIED：按第 14 行 P4 收敛；
             * 伴存的 PENDING 按第 12–13 行先行丢弃（协议行 3② 明令）。
             * journal 已在 view 中归一为清零态，pair 侧同步清零并挂 flush
             * 计划；journal_recovery_needed 由上位机经 CDC 提示重新配对。 */
            if (pair->pending.valid) {
                pair->recovery_row = 13u;
                pair->recovery_slot = 2u;
            } else {
                pair->recovery_row = 14u;
                pair->recovery_slot = 1u;
            }
            rx_pair_journal_clear(pair);
            pair->journal_clear_pending = true;
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            close_window_internal(pair);
            return result;
        case TX_CRC_R_R0_PENDING_ONLY:
            /* ③ 无 active、仅一条 PENDING：按第 12 行丢弃 PENDING。 */
            pair->recovery_row = 12u;
            pair->recovery_slot = 2u;
            pair->verify_timer_armed = false;
            open_window_internal(pair, true, now);
            return result;
        case TX_CRC_R_R0_CLEARED_RESCAN:
            /* ④ 均不命中：journal 归零后按 P2–P5 继续判定。内存先行清零
             * 并挂 flush 计划（落盘清零与后续计划同批 commit）。 */
            rx_pair_journal_clear(pair);
            pair->journal_clear_pending = true;
            break;
        default:
            /* §CRC-R0 重扫后的 R2/J1 结果或 SAFE：沿旧映射走行号。 */
            break;
        }
        /* ④（均不命中）在 tx_bond_recover 内部已把 journal 归一为可信清零态
         * 并继续正常流程，返回的是重扫结果：矛盾证据一律 SAFE_RECOVERY，
         * R2 的 J* 前滚映射到对应行。 */
        if (pair->safe_recovery || result == TX_CRC_R_CONFLICT ||
            result == TX_CRC_R_ST6 || result == TX_CRC_R_AMBIGUOUS) {
            pair->safe_recovery = true;
            pair->recovery_row = 3u;
            close_window_internal(pair);
            return TX_CRC_R_SAFE_RECOVERY;
        }
        switch (result) {
        case TX_CRC_R_J4_RESUME:
            pair->recovery_row = 10u;
            pair->recovery_slot = 1u;
            open_window_internal(pair, true, now);
            return result;
        case TX_CRC_R_J3_RESUME:
            pair->recovery_row = 9u;
            pair->recovery_slot = 2u;
            close_window_internal(pair);
            return result;
        case TX_CRC_R_J2_RESUME:
            pair->recovery_row = 8u;
            pair->recovery_slot = 2u;
            close_window_internal(pair);
            return result;
        default:
            break;
        }
        /* ④ 重扫收敛（OK / STABLE_CONVERGE）：同步清零 pair 侧 journal 并挂
         * flush 计划，然后**继续走本函数自己的行 1/2 → P1–P5 判定机**——
         * 行号与落盘计划以判定机为准，「清零后按 P2–P5」正是协议行 3④ 的
         * 收尾要求。 */
        rx_pair_journal_clear(pair);
        pair->journal_clear_pending = true;
        pair->recovery_row = 0u;
    }

    /* 行 1 / 行 2：记录级 CRC 失败或必需字段缺失。
     * 损坏记录的字段值不可信 → 不得猜测语义、不得当作 KEEP 保留。 */
    if (pair_record_damaged(&pair->active)) {
        pair->record_crc_fail_count++;
        pair->recovery_row = 2u;
        pair->recovery_slot = 1u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;
        if (slot2 != NULL && !pair_record_damaged(slot2) &&
            slot2->role == (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP &&
            slot2->erase_state != (uint8_t)TX_ERASE_ERASED) {
            /* backup_gen != 0 → 回滚：旧备份转 ACTIVE_UNVERIFIED、peer 切 active_gen、
             * bond_verified=false、以 t_uv' 启动 T_VERIFY_UNCONFIRMED */
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            close_window_internal(pair);
        } else {
            /* backup_gen == 0 → 回未绑定态、pair_advertise 常开 */
            pair->verify_timer_armed = false;
            open_window_internal(pair, true, now);
        }
        return TX_CRC_R_OK;
    }
    if (slot2 != NULL && pair_record_damaged(slot2)) {
        /*
         * 行 1：损坏的**不是** active_gen 指向的记录 → 回收槽位，active_gen
         * 不受影响，正常建链。协议原文要求「随后按 P1–P5 继续判定」，但一次
         * 重启只能产出一个落盘计划（rx_pair_recovery_ops 的返回契约），
         * 且 P1 的判定会读取这条损坏记录的 resp_valid / generation —— 那正是
         * 行 1 明令禁止的「猜测损坏记录语义」。
         *
         * 裁定：P0 优先。本次重启只执行行 1 的槽位回收并直接返回；若现场还有
         * journal 中间态，留待下次重启按 P1 前滚（此时损坏记录已被物理清除，
         * P1 的判定证据是干净的）。协议 §6.9.1.6 已按本裁定回写变更记录。
         */
        pair->record_crc_fail_count++;
        pair->recovery_row = 1u;
        pair->recovery_slot = 2u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;
        if (pair->active.valid) {
            /* active_gen 不受影响：已绑定，关窗、正常建链 */
            pair->active.bond_verified = false;
            pair->verify_timer_armed = false;
            pair->verify_deadline_ms = 0u;
            close_window_internal(pair);
        } else {
            /* 现场只剩一条损坏记录 → 等价于无 Bond，回未绑定态、常开广播 */
            pair->verify_timer_armed = false;
            open_window_internal(pair, true, now);
        }
        return TX_CRC_R_OK;
    }

    /* ---------------- P1：journal 中间态（行 4–10） ---------------- */
    if (pair->journal.txn_kind != (uint8_t)TX_TXN_NONE &&
        pair->journal.txn_step != (uint8_t)TX_TXN_S0_IDLE) {
        uint8_t kind = pair->journal.txn_kind;
        uint8_t step = pair->journal.txn_step;
        /*
         * V1.8 裁定：行 4/5 的判据只有 journal.txn_step 一个维度（I9：
         * {S1..S5}=确定未发、{S5B,S6,S7}=可能已发），响应恢复上下文一律
         * 取自 journal.resp_ctx（随 journal_crc 一起校验），不再读取任何
         * 记录级 resp_*（该字段已废止）。
         * target 定位保留：recovery_swapped 仍由 target_gen 落在哪个槽决定。
         */
        const rx_pair_bond_t *target = NULL;
        if (pair->pending.valid &&
            pair->pending.generation == pair->journal.target_gen) {
            target = &pair->pending;
        } else if (pair->active.valid &&
                   pair->active.generation == pair->journal.target_gen) {
            target = &pair->active;
        }
        /* 指针是否已交换 = target 是否就落在 slot0（active_gen 已指向 target_gen）。
         * 行 4–8 的落盘计划与内存终态都由它分流，见 rx_pair_recovery_ops()。 */
        pair->recovery_swapped = (target == &pair->active);
        if ((kind == (uint8_t)TX_TXN_PVL_COMMIT ||
             kind == (uint8_t)TX_TXN_COMMIT_CANDIDATE) && target == NULL) {
            /* 前滚对象（target_gen 指向的那条记录）在 NVS 里根本不存在，无法判定
             * 该补齐哪一步。协议 §6.9.3.1 §CRC-R2 规定「判定不出唯一事务一律进入
             * SAFE_RECOVERY」，§6.9.1.6 行 1 也明令「不得猜测语义」，故此处**不得**
             * 回退成「随便挑一条记录」—— 那会用一条与本次事务无关的 PENDING 覆写
             * slot0。J2/J3/J4 的前滚对象是 slot2/slot0 自身，不靠 target_gen 定位。 */
            pair->safe_recovery = true;
            pair->recovery_action = (uint8_t)TX_CRC_R_SAFE_RECOVERY;
            pair->recovery_row = 3u;
            close_window_internal(pair);
            return TX_CRC_R_SAFE_RECOVERY;
        }
        /* 残留槽位一律是 slot2：行 4–9 的触发证据都是 slot2 里那条 PENDING /
         * ROLLBACK_BACKUP 记录（行 10 例外，残留的是 active 自身，下面覆盖为 1）。
         * 此前这里写 1，与行 8/9/12/13 的口径不一致，CDC 诊断字段会自相矛盾。 */
        pair->recovery_slot = 2u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;

        if (kind == (uint8_t)TX_TXN_PVL_COMMIT) {
            bool is_armed = (step == (uint8_t)TX_TXN_S5B_RESP_ARMED ||
                             step == (uint8_t)TX_TXN_S6_RESP_SENT ||
                             step == (uint8_t)TX_TXN_S7_REGISTERED);
            const tx_resp_ctx_t *rc = &pair->journal.resp_ctx;
            if (is_armed) {
                /* 行 5（V1.8 重写）：step ∈ {S5B,S6,S7} = 「响应可能已发」。
                 * 恢复数据唯一来源 = journal.resp_ctx（已随 journal_crc 校验）。
                 * ① resp_ctx.link_session_id 非零：S5B 与 resp_ctx 同一次写入的
                 *    强制约束，为 0 即证据不自洽 → 不得猜测，SAFE_RECOVERY；
                 * ② resp_ctx.gen（非零时）必须等于 target 记录世代：不一致说明
                 *    resp_ctx 与记录现场分叉 → SAFE_RECOVERY。
                 * 命中后由 rx_link 按 resp_ctx 恢复当前生效 session 并**幂等重发
                 * 一次 link_ack(ACCEPT)**（S7 不重发），成功后推进 S7；journal
                 * **保留**至清除点（§6.9.3.1（4）），计划不含 CLEAR_JOURNAL。
                 * T_PV_TTL（清除点③）自恢复完成时刻 t_uv' 重新起算。 */
                if (rc->link_session_id == 0u ||
                    (rc->gen != 0u && target != NULL &&
                     rc->gen != target->generation)) {
                    pair->safe_recovery = true;
                    pair->recovery_action = (uint8_t)TX_CRC_R_SAFE_RECOVERY;
                    pair->recovery_row = 5u;
                    close_window_internal(pair);
                    return TX_CRC_R_SAFE_RECOVERY;
                }
                pair->recovery_row = 5u;
                pair->pv_armed = true;
                pair->pv_sent_at_ms = now;
            } else if (rc->link_session_id == 0u) {
                /* 行 4：txn_step ∈ {S1..S5} = 响应确定未发（I9 保证，非假设）
                 * → 前滚补齐至 S5_DONE（完成 Bond 提交 + 全部本地收尾，含关窗）。
                 * V1.8：必须关窗（废止「不关窗」）；不得发送 link_ack、不得生成
                 * 业务 session、不得写 resp_ctx；journal **保持于 S5_DONE**——
                 * 判定时先在内存推进，由计划中紧随的 NVS_COMMIT 落盘（glue 的
                 * COMMIT 总是先写 journal blob），等 TX 重发命中 SGL 组合 2/4。 */
                pair->recovery_row = 4u;
                pair->journal.txn_step = (uint8_t)TX_TXN_S5_DONE;
                pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
            } else {
                /* {S1..S5}+resp_ctx 非零：与 I9「S5B 才允许写 resp_ctx」矛盾，
                 * 证据不自洽 → 不得猜测，一律 SAFE_RECOVERY。 */
                pair->safe_recovery = true;
                pair->recovery_action = (uint8_t)TX_CRC_R_SAFE_RECOVERY;
                pair->recovery_row = 5u;
                close_window_internal(pair);
                return TX_CRC_R_SAFE_RECOVERY;
            }
            /* 行 4/5 共同终态：peer 切 active_gen、关窗、bond_verified=false、
             * 以 t_uv' = 恢复完成时刻启动 T_VERIFY_UNCONFIRMED(8000 ms) */
            close_window_internal(pair);
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
        } else if (kind == (uint8_t)TX_TXN_COMMIT_CANDIDATE) {
            /* 行 6（S1,S2,S3）/ 行 7（S4,S5）：一律前滚至 S5_DONE 后清零。
             * **不得补发任何响应**：pair_response 属 R6，不属 R8/J1。 */
            if (step == (uint8_t)TX_TXN_S4_POINTERS_SWAPPED ||
                step == (uint8_t)TX_TXN_S5_DONE) {
                pair->recovery_row = 7u;
            } else {
                pair->recovery_row = 6u;
            }
            close_window_internal(pair);
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
        } else if (kind == (uint8_t)TX_TXN_ROLLBACK_SWAP) {
            /* 行 8：J2 是「回滚动作」，但其自身恢复一律前滚至 S5_DONE。
             * peer 切 active_gen（旧代）、回 PAIR_CLOSED、bond_verified=false。 */
            pair->recovery_row = 8u;
            pair->recovery_slot = 2u;
            close_window_internal(pair);
            pair->verify_timer_armed = false;
        } else if (kind == (uint8_t)TX_TXN_PURGE_BACKUP) {
            /* 行 9：完成 DELETE_PENDING → ERASED 并回收槽位；active_gen 不受影响。
             * bond_verified 一律重置 false；重启后不得立即删备份，必须重新满足
             * bond_verified == true（R12/T8）—— 由 verified_at_* 不持久化保证。 */
            pair->recovery_row = 9u;
            pair->recovery_slot = 2u;
            pair->verified_at_valid = false;
            /* 行 9/11/13/14 统一判据：T_VERIFY_UNCONFIRMED 只对**未验证**的
             * active 武装。role 是持久化字段、与 bond_verified 同批置位
             * （§6.9.3.1 R12：置位动作同时写 bond_verified = true 与
             * role = ACTIVE_VERIFIED），故一律以 role 为准；旧实现行 9/13
             * 无条件武装、行 11 用 !bond_verified、行 14 用 role，四种写法
             * 互相矛盾，已验证的 active 会被重新拖进 8000 ms 未确认窗口。 */
            if (pair->active.valid &&
                pair->active.role == (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED) {
                pair->verify_timer_armed = true;
                pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            }
        } else if (kind == (uint8_t)TX_TXN_DISCARD_ACTIVE) {
            /* 行 10：一律前滚至 S5_DONE —— 回收 active 槽位、active_gen = 0、
             * del_peer、PEER_NONE、开窗常开、backup_gen 全程保持 0（I6）。 */
            pair->recovery_row = 10u;
            pair->recovery_slot = 1u;
            pair->verify_timer_armed = false;
            open_window_internal(pair, true, now);
        } else {
            /* 未知 txn_kind：不得猜测，一律 SAFE_RECOVERY */
            pair->safe_recovery = true;
            pair->recovery_action = (uint8_t)TX_CRC_R_SAFE_RECOVERY;
            close_window_internal(pair);
            return TX_CRC_R_SAFE_RECOVERY;
        }
        return TX_CRC_R_OK;
    }
    /* 行 1 单独命中（无 journal 中间态）：直接返回，计划只回收 slot2。
     * 行 1 与 P1 同时命中时走不到这里 —— 上面行 1 的判定已按「P0 优先」
     * 直接 return，本次重启只回收 slot2，journal 中间态留待下次重启前滚。 */
    if (pair->recovery_row == 1u) {
        return TX_CRC_R_OK;
    }

    /* ---------------- P2：待删（行 11） ---------------- */
    if ((slot2 != NULL &&
         slot2->erase_state == (uint8_t)TX_ERASE_DELETE_PENDING) ||
        (pair->active.valid &&
         pair->active.erase_state == (uint8_t)TX_ERASE_DELETE_PENDING)) {
        bool active_marked = pair->active.valid &&
                             pair->active.erase_state == (uint8_t)TX_ERASE_DELETE_PENDING;
        pair->recovery_row = 11u;
        pair->recovery_slot = active_marked ? 1u : 2u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;
        if (active_marked) {
            /* active 槽被标记待删 = J4/行 2 的第 ① 步已落盘但第 ② 步未完成。
             * 「active 世代不受影响」在此不成立，按 I7 幂等续删并回未绑定态。 */
            open_window_internal(pair, true, now);
            pair->verify_timer_armed = false;
        } else {
            /* 备份槽续删：active 世代不受影响，正常建链（窗口不动）。
             * 判据与行 9/13/14 统一为 role，见上面 P1 行 9 处的说明。 */
            pair->verified_at_valid = false;
            if (pair->active.valid &&
                pair->active.role == (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED) {
                pair->verify_timer_armed = true;
                pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            }
        }
        return TX_CRC_R_OK;
    }

    /* ---------------- P3：PENDING 残留（行 12/13） ---------------- */
    if (pair->pending.valid) {
        /* I5：候选提交前判据一律用 pending_prev_gen，不得用 backup_gen */
        pair->recovery_row = (pair->pending.prev_gen == 0u) ? 12u : 13u;
        pair->recovery_slot = 2u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;
        pair->verify_timer_armed = false;
        if (pair->recovery_row == 12u) {
            /* 行 12：无 active → PEER_NONE、回未绑定态、pair_advertise 常开 */
            open_window_internal(pair, true, now);
        } else {
            /* 行 13：peer 切 active_gen 指向的旧代、回 PAIR_CLOSED；
             * **不得**改变旧代记录的 role、**不得**改变 active_gen/backup_gen */
            close_window_internal(pair);
            /* 判据与行 9/11/14 统一为 role，见上面 P1 行 9 处的说明。 */
            if (pair->active.valid &&
                pair->active.role == (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED) {
                pair->verify_timer_armed = true;
                pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
            }
        }
        return TX_CRC_R_OK;
    }

    /* ---------------- P4：稳定态（行 14） ----------------
     * V1.8 裁定：旧「行 16」（journal 已清 + active.resp_valid==1 → 恢复
     * resp_session_id）在 journal resp_ctx 模型下**不可达**——J0 事务完成后
     * journal 保留 kind=J0 / step=S7_REGISTERED + resp_ctx（动作 E），重启时
     * P1 的 {S5B,S6,S7} 分支（行 5）直接按 resp_ctx 恢复、不重发，journal
     * 已清（= 已命中三个清除点之一）即意味着 resp_ctx 不再有效，没有需要
     * 恢复的业务 session。响应恢复上下文的唯一来源是 journal，记录级
     * resp_* 已废止。 */
    if (pair->active.valid &&
        pair->active.erase_state != (uint8_t)TX_ERASE_ERASED) {
        /* 行 14：保留两者、peer 切 active_gen、bond_verified=false（一律重置）、关窗。 */
        pair->recovery_row = 14u;
        pair->recovery_slot = 1u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;
        close_window_internal(pair);
        if (pair->active.role == (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED) {
            /* ACTIVE_UNVERIFIED：以 t_uv' = 恢复完成时刻重启 8000 ms，
             * 不得沿用掉电前的剩余时长。 */
            pair->verify_timer_armed = true;
            pair->verify_deadline_ms = now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
        } else {
            /* ACTIVE_VERIFIED + 备份并存：正常建链，允许在重新满足
             * bond_verified == true 后按 J3 删备份，不得重启后立即删除。
             * verified_at_valid 已在上面复位 → T_TX_PURGE_DELAY 必须重新起算。 */
            pair->verify_timer_armed = false;
        }
        return TX_CRC_R_OK;
    }

    /* ---------------- P5：残留槽位（行 15） ---------------- */
    if ((slot2 != NULL && slot2->erase_state == (uint8_t)TX_ERASE_ERASED) ||
        (pair->active.valid &&
         pair->active.erase_state == (uint8_t)TX_ERASE_ERASED)) {
        bool active_residual = pair->active.valid &&
                               pair->active.erase_state == (uint8_t)TX_ERASE_ERASED;
        pair->recovery_row = 15u;
        pair->recovery_slot = active_residual ? 1u : 2u;
        pair->recovery_action = (uint8_t)TX_CRC_R_OK;
        /* 该记录已删除：回收槽位，不得当有效 Bond、不得参与指针解析 */
        open_window_internal(pair, true, now);
        pair->verify_timer_armed = false;
        return TX_CRC_R_OK;
    }

    /* 无 Bond 现场（ST-0）：常开窗口等待首次配对 */
    pair->recovery_row = 0u;
    pair->recovery_action = (uint8_t)TX_CRC_R_OK;
    open_window_internal(pair, true, now);
    return TX_CRC_R_OK;
}

/*
 * 把 recovery_row 翻译成有序落盘计划。返回 false = 该行无需 NVS/peer 副作用。
 *
 * 行 1/行 2/行 15 的「两阶段删除」在**损坏记录**上退化为单阶段物理清除：
 * 置 DELETE_PENDING 需要把记录重新序列化落盘，而损坏记录的字段值不可信、
 * 重新 seal 会把 CRC 修好从而销毁损坏证据。协议 §6.9.1.6 行 1 同时要求
 * 「不得猜测语义」，二者只能取物理清除。已在文档变更记录中标注。
 */
bool rx_pair_recovery_ops(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count)
{
    if (op_count != NULL) {
        *op_count = 0;
    }
    if (pair == NULL || ops == NULL || op_count == NULL) {
        return false;
    }
    if (pair->safe_recovery) {
        return false; /* 保留现场，不做任何改动 */
    }
    switch (pair->recovery_row) {
    case 1u: /* slot2 记录损坏 → 物理清除并回收槽位 */
        ops[0] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
        ops[1] = RX_PAIR_OP_NVS_COMMIT;
        *op_count = 2u;
        break;

    case 2u: /* active 记录损坏 → 回滚旧代，或回未绑定态 */
        if (pair->backup.valid) {
            ops[0] = RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING;
            ops[1] = RX_PAIR_OP_NVS_COMMIT;
            ops[2] = RX_PAIR_OP_NVS_PROMOTE_BACKUP;
            ops[3] = RX_PAIR_OP_NVS_COMMIT;
            ops[4] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[5] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 6u;
        } else {
            ops[0] = RX_PAIR_OP_NVS_RECYCLE_ACTIVE;
            ops[1] = RX_PAIR_OP_NVS_COMMIT;
            ops[2] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            *op_count = 3u;
        }
        break;

    case 4u:  /* J0 {S1..S5}：前滚至 S5_DONE，journal 保持于 S5_DONE（不清零） */
        if (pair->recovery_swapped) {
            /* S4 已落盘：slot 布局就是终态，只需把 journal.step=S5_DONE 持久化
             * （glue 的 COMMIT 先写 journal blob）。CLEAR_JOURNAL **不得**出现：
             * V1.8 行 4 要求 journal 保持在 S5_DONE 等 TX 重发命中 SGL 组合 2/4。 */
            ops[0] = RX_PAIR_OP_NVS_COMMIT;
            ops[1] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[2] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 3u;
        } else {
            ops[0] = RX_PAIR_OP_NVS_PROMOTE_ACTIVE;
            ops[1] = RX_PAIR_OP_NVS_DEMOTE_ACTIVE;
            ops[2] = RX_PAIR_OP_NVS_COMMIT;
            ops[3] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[4] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 5u;
        }
        break;

    case 5u: /* J0 {S5B,S6,S7}：按 journal resp_ctx 恢复，journal 保留至清除点。
             * 指针必已交换（S5B 蕴含 S4 已落盘），槽位无需迁移，NVS 无需写入
             * （journal 原样保留），计划只切 peer。重发 link_ack 由 rx_link 消费
             * rx_pair_journal_resp_ctx() 完成，不属本计划。 */
        ops[0] = RX_PAIR_OP_ESPNOW_DEL_PEER;
        ops[1] = RX_PAIR_OP_ESPNOW_ADD_PEER;
        *op_count = 2u;
        break;

    case 6u:
    case 7u: /* J1 前滚至 S5_DONE 后清零（J1 止于 S5，无 resp_ctx） */
        if (pair->recovery_swapped) {
            /* S4 已交换：slot0 已是 target_gen，剩余只有「S5_DONE + 清 journal」。
             * 计划里**不得**再出现 PROMOTE_ACTIVE/DEMOTE_ACTIVE，否则每次重启都会
             * 把 slot2 的旧代重新扶成 active，世代在 target/source 之间来回翻转。
             * CLEAR_JOURNAL 必须紧贴 COMMIT，让「槽位不变 + journal 清零」一次落盘。 */
            ops[0] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
            ops[1] = RX_PAIR_OP_NVS_COMMIT;
            ops[2] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[3] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 4u;
        } else {
            ops[0] = RX_PAIR_OP_NVS_PROMOTE_ACTIVE;
            ops[1] = RX_PAIR_OP_NVS_DEMOTE_ACTIVE;
            ops[2] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
            ops[3] = RX_PAIR_OP_NVS_COMMIT;
            ops[4] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[5] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 6u;
        }
        break;

    case 8u: /* J2 前滚：回滚到旧代 */
        if (pair->recovery_swapped) {
            /* S4 已交换：slot0 已是旧代（target_gen），slot2 是待清的「源」。
             * 剩余步骤 = S5 清源，故用 RECYCLE_SLOT2 而非 PROMOTE_BACKUP。 */
            ops[0] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
            ops[1] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
            ops[2] = RX_PAIR_OP_NVS_COMMIT;
            ops[3] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[4] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 5u;
        } else {
            ops[0] = RX_PAIR_OP_NVS_PROMOTE_BACKUP;
            ops[1] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
            ops[2] = RX_PAIR_OP_NVS_COMMIT;
            ops[3] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            ops[4] = RX_PAIR_OP_ESPNOW_ADD_PEER;
            *op_count = 5u;
        }
        break;

    case 9u:  /* J3 前滚：完成备份槽的 DELETE_PENDING → ERASED */
    case 11u: /* P2：按标记续删 */
        {
            /* 行 9 是 J3 的 journal 中间态，前滚完成必须清 journal；
             * 行 11 命中时 P1 必未命中（journal 已是 NONE/S0_IDLE），无需插
             * CLEAR_JOURNAL —— 插了也无害，但会让计划平白多两步。 */
            size_t n = 0u;
            if (pair->recovery_slot == 1u) {
                ops[n++] = RX_PAIR_OP_NVS_RECYCLE_ACTIVE;
                if (pair->recovery_row == 9u) {
                    ops[n++] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
                }
                ops[n++] = RX_PAIR_OP_NVS_COMMIT;
                ops[n++] = RX_PAIR_OP_ESPNOW_DEL_PEER;
            } else {
                ops[n++] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
                if (pair->recovery_row == 9u) {
                    ops[n++] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
                }
                ops[n++] = RX_PAIR_OP_NVS_COMMIT;
            }
            *op_count = n;
        }
        break;

    case 10u: /* J4 前滚：丢弃 active、active_gen ← 0、del_peer、开窗常开 */
        ops[0] = RX_PAIR_OP_NVS_RECYCLE_ACTIVE;
        ops[1] = RX_PAIR_OP_NVS_CLEAR_JOURNAL;
        ops[2] = RX_PAIR_OP_NVS_COMMIT;
        ops[3] = RX_PAIR_OP_ESPNOW_DEL_PEER;
        *op_count = 4u;
        break;

    case 12u: /* P3：无 active → 丢弃 PENDING + del_peer + 未绑定态 */
        ops[0] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
        ops[1] = RX_PAIR_OP_NVS_COMMIT;
        ops[2] = RX_PAIR_OP_ESPNOW_DEL_PEER;
        *op_count = 3u;
        break;

    case 13u: /* P3：有旧代 active → 只丢弃 PENDING，peer 切旧代 */
        ops[0] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
        ops[1] = RX_PAIR_OP_NVS_COMMIT;
        ops[2] = RX_PAIR_OP_ESPNOW_DEL_PEER;
        ops[3] = RX_PAIR_OP_ESPNOW_ADD_PEER;
        *op_count = 4u;
        break;

    case 14u: /* P4：只切 peer，Bond 记录一字不改
               * （旧行 16 已在 V1.8 journal resp_ctx 模型下不可达，见 rx_pair_recover） */
        ops[0] = RX_PAIR_OP_ESPNOW_DEL_PEER;
        ops[1] = RX_PAIR_OP_ESPNOW_ADD_PEER;
        *op_count = 2u;
        break;

    case 15u: /* P5：ERASED 残留槽位 → 物理清除 */
        if (pair->recovery_slot == 1u) {
            ops[0] = RX_PAIR_OP_NVS_RECYCLE_ACTIVE;
        } else {
            ops[0] = RX_PAIR_OP_NVS_RECYCLE_SLOT2;
        }
        ops[1] = RX_PAIR_OP_NVS_COMMIT;
        *op_count = 2u;
        break;

    default:
        return false;
    }
    pair->plan_kind = RX_PAIR_PLAN_RECOVERY;
    return true;
}
