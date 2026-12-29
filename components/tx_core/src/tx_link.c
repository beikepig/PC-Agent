/*
 * TX-LINK 实现：ESP-NOW 建链 S0～S6、可靠/实时发送、心跳与链路看门狗
 * （协议 V1.8 §4.2/§6.7/§6.8/§6.10，详设 V2.7 §4.6/§15.9）。
 *
 * 纯 C，不含任何 ESP-IDF 头。esp_now peer 与信道切换以 tx_op_plan_t 产出。
 *
 * 注意：tx_outbox_peek() 只在同级条目间按数组下标取最先者，而槽位会被复用，
 * 因此 outbox 在同级内不保证 FIFO。可靠序号靠 sent_sequences[] 精确匹配校验，
 * 不依赖出队顺序；这是本模块能承受该队列行为的前提。
 */

#include "tx_link.h"

#include <string.h>

static const char *const s_link_state_names[] = {
    "STOPPED", "INIT", "LINK_REQUEST", "READY",
    "BACKOFF", "RETRY", "LINK_LOST", "STOPPING",
};

/* ---------------- 内部辅助 ---------------- */

static uint32_t link_now(const tx_link_t *link)
{
    if (link->hooks.now_ms != NULL) {
        return link->hooks.now_ms(link->hooks.user);
    }
    return 0u;
}

static uint32_t link_next_nonce(tx_link_t *link)
{
    uint32_t nonce = 0u;
    if (link->hooks.random32 != NULL) {
        nonce = link->hooks.random32(link->hooks.user);
    } else {
        nonce = tx_lcg_next(&link->rng_state);
    }
    /* tx_nonce = 0 视为无记忆/首次建链，重取一次避免歧义。 */
    if (nonce == 0u) {
        nonce = tx_lcg_next(&link->rng_state);
        if (nonce == 0u) {
            nonce = 1u;
        }
    }
    return nonce;
}

static bool link_plan_push(tx_op_plan_t *plan, tx_op_t op, uint8_t channel)
{
    if (plan == NULL || plan->count >= TX_MAX_OPS) {
        return false;
    }
    tx_op_plan_entry_t *entry = &plan->entries[plan->count];
    memset(entry, 0, sizeof(*entry));
    entry->op = op;
    entry->channel = channel;
    plan->count++;
    return true;
}

/* ---------------- 序号分配 ---------------- */

/* 前向声明：link_mark_lost() 定义在下方「状态迁移」段。 */
static void link_mark_lost(tx_link_t *link);

/*
 * 可靠序号（协议 §4.1 / §4.2）：必须非零、**禁止环绕**；余量 < 100000 之前
 * 必须重建链路，会话重建即重置序号空间。
 *
 * 返回 0 表示余量已耗尽、本次**不得发送**：调用方必须把链路标记为失联并交给
 * glue 重建（重建路径经 tx_link_start() 复位 reliable_sequence）。
 * 旧实现无条件 `++` 后把 0 折回 1，等于允许环绕，与 §4.2 的硬口径冲突。
 */
static uint32_t link_next_reliable_sequence(tx_link_t *link)
{
    if (link->reliable_sequence >=
        (uint32_t)(UINT32_MAX - TX_RELIABLE_SEQ_REBUILD_MARGIN)) {
        link->sequence_rebuild_count++;
        link->last_error = AGENT_AIR_ERR_LINK_LOSS;
        link_mark_lost(link);
        return 0u;
    }
    link->reliable_sequence++;
    return link->reliable_sequence;
}

/*
 * 实时序号（协议 §4.2）：允许环绕，接收端一律用带符号差值比较新旧；
 * 仍跳过 0 只是为了不让「首帧序号 0」与 §4.3 的 0 哨兵语义混淆。
 */
static uint32_t link_next_realtime_sequence(tx_link_t *link)
{
    link->realtime_sequence++;
    if (link->realtime_sequence == 0u) {
        link->realtime_sequence = 1u;
    }
    return link->realtime_sequence;
}

/*
 * audio 实时序号（协议 §4.2「序号环绕规则」表第 2 行）：与
 * link_next_realtime_sequence() **相互独立**，允许环绕，且在 ptt_start 被
 * ACCEPT 时由 tx_link_handle_ack() 重置为 0，使本次会话首帧序号恰为 1。
 */
static uint32_t link_next_audio_sequence(tx_link_t *link)
{
    link->audio_sequence++;
    if (link->audio_sequence == 0u) {
        link->audio_sequence = 1u;
    }
    return link->audio_sequence;
}

/* 登记本次发出的可靠序号，供协议 §4.2 / §4.3 补充规则 5 的
 * 「ack ∈ sent_sequences[] **集合**」判定使用。 */
static void link_record_sent(tx_link_t *link, uint32_t sequence)
{
    if (link->sent_count < TX_LINK_SENT_WINDOW) {
        link->sent_sequences[link->sent_count] = sequence;
        link->sent_count++;
        return;
    }
    /* 窗口满：丢弃最旧项，保持最近 4 个。 */
    for (uint32_t i = 1u; i < TX_LINK_SENT_WINDOW; i++) {
        link->sent_sequences[i - 1u] = link->sent_sequences[i];
    }
    link->sent_sequences[TX_LINK_SENT_WINDOW - 1u] = sequence;
}

static bool link_sent_contains(const tx_link_t *link, uint32_t sequence)
{
    for (uint32_t i = 0; i < link->sent_count; i++) {
        if (link->sent_sequences[i] == sequence) {
            return true;
        }
    }
    return false;
}

/*
 * L2（配对兜底）link_request 的第 i 次重发时刻，i == 已发送次数，原点为
 * link_req_started_ms（协议 §4.1.3（3））：3 轮 × 4 次，轮起点 0/600/1200 ms，
 * 各轮 100 ms × 4 → 0/100/200/300、600/700/800/900、1200/1300/1400/1500。
 * 与 TX-PAIR 的 pair_schedule_offset_ms() 同构，常量同源（tx_common.h）。
 */
static uint32_t link_l2_schedule_offset_ms(uint8_t sent_count)
{
    uint32_t sent = sent_count;
    return (sent / TX_PAIR_CONFIRM_PER_ROUND) * TX_PAIR_CONFIRM_ROUND_MS +
           (sent % TX_PAIR_CONFIRM_PER_ROUND) * TX_PAIR_CONFIRM_INTERVAL_MS;
}

/* 编码并压入 outbox。priority 决定抢占与 sticky 语义。 */
static bool link_enqueue(tx_link_t *link, uint8_t message_type, uint16_t flags,
                         uint32_t sequence, const void *payload,
                         uint16_t payload_size, tx_priority_t priority,
                         tx_outbox_t *outbox, bool mergeable_move,
                         uint32_t motion_epoch)
{
    agent_packet_header_t header;
    tx_outbox_entry_t entry;

    if (link == NULL || outbox == NULL) {
        return false;
    }

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = message_type;
    header.flags = flags;
    header.session = link->link_session_id;
    header.sequence = sequence;
    /*
     * 协议 §4.3 补充规则 5：flags **不含** ACK_RESPONSE 的包（link_request /
     * pair_request / pair_confirm / heartbeat / 全部实时包）公共头 ack **必须为 0**；
     * RX 解码器 agent_protocol.c:286-291 对非 0 的 ack 一律回 ERR_FLAGS 整包丢弃。
     * 旧实现无条件填 link->acked_sequence，导致收到首个 ack 之后 TX 发出的
     * **每一个**请求包与实时包都被 RX 判为格式非法 —— 链路建起来后立刻哑火。
     */
    header.ack = ((flags & AGENT_PROTOCOL_FLAG_ACK_RESPONSE) != 0u)
                     ? link->acked_sequence
                     : 0u;
    header.payload_length = payload_size;

    memset(&entry, 0, sizeof(entry));
    if (agent_protocol_encode(&header, payload, entry.packet,
                              sizeof(entry.packet), &entry.size) !=
        AGENT_PROTOCOL_OK) {
        link->last_error = AGENT_AIR_ERR_PROTOCOL_LENGTH;
        return false;
    }
    entry.priority = priority;
    entry.message_type = message_type;
    entry.reliable = (flags & AGENT_PROTOCOL_FLAG_RELIABLE) != 0u;
    entry.sequence = sequence;
    entry.motion_epoch = motion_epoch;
    entry.mergeable_move = mergeable_move;
    /* CRITICAL 与可靠控制不允许被普通流量挤掉。 */
    entry.sticky = (priority == TX_PRIORITY_CRITICAL);

    if (!tx_outbox_push(outbox, &entry)) {
        link->tx_fail_count++;
        return false;
    }
    return true;
}

/* 构造并发送一次 link_request（S1）。 */
static bool link_send_request(tx_link_t *link, tx_outbox_t *outbox)
{
    agent_link_request_payload_t payload;

    memset(&payload, 0, sizeof(payload));
    payload.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    payload.capability_bitmap = link->config.capability_bitmap;
    payload.tx_nonce = link->tx_nonce;
    payload.link_session_id = link->link_session_id;
    payload.audio_format = link->config.audio_format;
    payload.channel = link->channel;
    payload.firmware_version = link->config.firmware_version;
    payload.bond_generation = link->bond_generation;

    link->link_request_count++;
    /*
     * 协议 §4.1.3：`link_request` 在 `T_ACK`(400 ms) 内重发，最多 L1=4 次，
     * 每次重发都使用**新的、递增的 sequence**，且必须把全部 sequence 记入
     * `sent_sequences[]`；§4.3 表还要求可靠序号**非零**。
     * 旧实现直接复用 `link->reliable_sequence`（init 后恒为 0、从不递增、
     * 从不登记），导致首包 sequence=0 被 RX 解码器按 ERR_VALUE 整包丢弃，
     * 且后续任何 `ack` 都因不在 sent_sequences[] 内被判 stale。
     */
    uint32_t sequence = link_next_reliable_sequence(link);
    if (sequence == 0u) {
        /* 序号空间余量耗尽：已置 LINK_LOSS，本次不得发送，交 glue 重建。 */
        return false;
    }
    if (!link_enqueue(link, AGENT_MSG_LINK_REQUEST,
                      AGENT_PROTOCOL_FLAG_RELIABLE |
                          AGENT_PROTOCOL_FLAG_ACK_REQUEST,
                      sequence, &payload, (uint16_t)sizeof(payload),
                      TX_PRIORITY_CONTROL, outbox, false, 0u)) {
        return false;
    }
    link_record_sent(link, sequence);
    return true;
}

static void link_enter_backoff(tx_link_t *link, uint32_t now_ms)
{
    uint32_t delay = TX_BACKOFF_BASE_MS;
    for (uint32_t i = 0; i < link->backoff_step && i < TX_BACKOFF_MAX_STEPS; i++) {
        if (delay >= TX_BACKOFF_MAX_MS / 2u) {
            delay = TX_BACKOFF_MAX_MS;
            break;
        }
        delay *= 2u;
    }
    if (delay > TX_BACKOFF_MAX_MS) {
        delay = TX_BACKOFF_MAX_MS;
    }
    link->backoff_deadline_ms = now_ms + delay;
    if (link->backoff_step < TX_BACKOFF_MAX_STEPS) {
        link->backoff_step++;
    }
    link->state = TX_LINK_BACKOFF;
}

static uint32_t link_rx_age_ms(tx_link_t *link, uint32_t now_ms)
{
    uint32_t age = tx_elapsed_ms(now_ms, link->last_rx_ms);
    /* ESP-NOW 收包回调可能在 tick 取样 now 之后、看门狗判断之前刷新
     * last_rx_ms。此时无符号差值会回绕成接近 UINT32_MAX 的“超大年龄”，
     * 必须把短暂的未来时间戳视为刚收到包，而不是误判 3000 ms 失联。 */
    if (age >= UINT32_MAX / 2u) {
        link->rx_time_inversion_count++;
        return 0u;
    }
    return age;
}

static void link_mark_lost(tx_link_t *link)
{
    if (link->state == TX_LINK_LINK_LOST) {
        return;
    }
    uint32_t loss_now = link_now(link);
    link->last_loss_now_ms = loss_now;
    link->last_loss_rx_ms = link->last_rx_ms;
    link->last_loss_rx_age_ms = link_rx_age_ms(link, loss_now);
    link->last_loss_heartbeat_rx_ms = link->last_heartbeat_rx_ms;
    link->last_loss_status_rx_ms = link->last_status_rx_ms;
    link->state = TX_LINK_LINK_LOST;
    link->link_lost_count++;
    link->notify_link_lost = true;
    link->last_error = AGENT_AIR_ERR_LINK_LOSS;
}

/* ---------------- 生命周期 ---------------- */

void tx_link_init(tx_link_t *link, const tx_hooks_t *hooks)
{
    if (link == NULL) {
        return;
    }
    memset(link, 0, sizeof(*link));
    link->state = TX_LINK_STOPPED;
    link->channel = TX_CHANNEL_PC_DEFAULT;
    link->config.channel_pc = TX_CHANNEL_PC_DEFAULT;
    link->config.capability_bitmap = AGENT_CAP_AIR_MOUSE_EPOCH_V1 |
                                     AGENT_CAP_UNIFIED_ACK_V1 |
                                     AGENT_CAP_AUDIO_PCM_16K_5MS |
                                     AGENT_CAP_PAIR_LMK_V1 |
                                     AGENT_CAP_STATUS_V1;
    link->config.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    if (hooks != NULL) {
        link->hooks = *hooks;
    }
    link->rng_state = 0x12345678u;
}

void tx_link_configure(tx_link_t *link, const tx_link_config_t *config)
{
    if (link == NULL || config == NULL) {
        return;
    }
    link->config = *config;
    link->bond_generation = config->bond_generation;
    if (config->peer_mac_valid) {
        tx_link_set_peer(link, config->peer_mac, config->bond_generation);
    }
}

void tx_link_set_peer(tx_link_t *link,
                      const uint8_t peer_mac[AGENT_PROTOCOL_MAC_SIZE],
                      uint32_t bond_generation)
{
    if (link == NULL || peer_mac == NULL) {
        return;
    }
    memcpy(link->config.peer_mac, peer_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->config.peer_mac_valid = true;
    link->bond_generation = bond_generation;
}

void tx_link_clear_peer(tx_link_t *link)
{
    if (link == NULL) {
        return;
    }
    memset(link->config.peer_mac, 0, AGENT_PROTOCOL_MAC_SIZE);
    link->config.peer_mac_valid = false;
    link->bond_generation = 0u;
    link->link_session_id = 0u;
}

void tx_link_start(tx_link_t *link, uint32_t session_hint,
                   uint8_t attempt_limit, tx_outbox_t *outbox,
                   tx_op_plan_t *plan)
{
    if (link == NULL) {
        return;
    }
    /*
     * plan 由**调用方拥有**：本函数只追加自己的 op（S0 的 SET_CHANNEL），
     * 不得清空 —— TX-PAIR 在 T6 会先追加 PROMOTE_ACTIVE 再调本函数
     * 发起第 9 步首次加密建链验证，清空会把已产出的 NVS 计划整批丢弃
     * （协议 §6.9 步骤 9）。需要全新计划的调用方自行把 plan->count 置 0。
     */
    link->link_session_id = session_hint;
    /* 协议 §4.2：会话重建即重置可靠序号空间。 */
    link->reliable_sequence = 0u;
    link->tx_nonce = link_next_nonce(link);
    link->link_req_attempt = 0u;
    link->link_req_attempt_limit = (attempt_limit != 0u)
                                       ? attempt_limit
                                       : TX_LINK_REQ_ATTEMPTS_L1;
    link->link_ready_armed = false;
    link->channel_switch_retry_armed = false;
    link->channel_switch_retry_used = 0u;
    link->backoff_step = 0u;
    link->sent_count = 0u;
    link->last_error = AGENT_AIR_ERR_NONE;
    link->notify_link_lost = false;
    link->notify_link_ready = false;
    link->last_rx_ms = link_now(link);
    link->last_tx_heartbeat_ms = link->last_rx_ms;
    link->last_heartbeat_rx_ms = 0u;
    link->last_status_rx_ms = 0u;
    link->link_req_started_ms = link->last_rx_ms;
    link->last_link_req_ms = link->last_rx_ms;

    /* S0：本地信道 != C_pc → 先切到 C_pc，再发首个 link_request。 */
    if (link->channel != link->config.channel_pc) {
        link->channel = link->config.channel_pc;
        (void)link_plan_push(plan, TX_OP_ESPNOW_SET_CHANNEL, link->channel);
    }

    link->state = TX_LINK_LINK_REQUEST;
    link->link_req_attempt = 1u;
    if (!link_send_request(link, outbox)) {
        link_enter_backoff(link, link->last_rx_ms);
    }
}

void tx_link_stop(tx_link_t *link, tx_outbox_t *outbox)
{
    if (link == NULL) {
        return;
    }
    link->state = TX_LINK_STOPPING;
    if (outbox != NULL) {
        tx_outbox_clear(outbox);
    }
    link->link_session_id = 0u;
    link->sent_count = 0u;
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;
    link->audio_sequence = 0u;
    link->ptt_result = TX_PTT_RESULT_NONE;
    link->link_ready_armed = false;
    link->state = TX_LINK_STOPPED;
}

static bool link_send_heartbeat(tx_link_t *link, tx_outbox_t *outbox,
                                uint32_t now_ms)
{
    agent_heartbeat_payload_t hb;
    memset(&hb, 0, sizeof(hb));
    hb.sender_role = AGENT_HEARTBEAT_SENDER_TX;
    hb.link_quality = link->rx_link_quality;
    hb.link_session_id = link->link_session_id;
    /* 编码/入队失败同样按 500 ms 周期节流，避免主循环高频重试。 */
    link->last_tx_heartbeat_ms = now_ms;
    if (!link_enqueue(link, AGENT_MSG_HEARTBEAT, 0u,
                      link_next_realtime_sequence(link), &hb,
                      (uint16_t)sizeof(hb), TX_PRIORITY_CONTROL, outbox,
                      false, 0u)) {
        return false;
    }
    link->heartbeat_tx_count++;
    return true;
}

/* ---------------- 周期推进 ---------------- */

tx_link_tick_result_t tx_link_tick(tx_link_t *link, tx_outbox_t *outbox,
                                   tx_op_plan_t *plan)
{
    tx_link_tick_result_t result = { false, false, false };

    if (link == NULL) {
        return result;
    }
    (void)plan;
    uint32_t now = link_now(link);
    bool was_ready = tx_link_is_ready(link);

    switch (link->state) {
    case TX_LINK_LINK_REQUEST:
    case TX_LINK_RETRY: {
        /*
         * link_request 重发调度（协议 §4.1.3）：
         *   L1（attempt_limit = 4）：T_ACK 预算内 1 轮 × 4 次，100 ms 间隔；
         *   L2（attempt_limit = 12，配对兜底事务）：3 轮 × 4 次，轮起点
         *     link_req_started_ms + 0/600/1200 ms，各轮 100 ms × 4，即
         *     0/100/200/300、600/700/800/900、1200/1300/1400/1500。
         * L2 的 12 次必须共用同一 tx_nonce、同一序号空间，12 个 sequence 全部
         * 登记进 sent_sequences[]（§4.2），因此调度权只能在本函数，
         * 不得由 TX-PAIR 反复调用 tx_link_start() 驱动。
         */
        bool req_due;
        if (link->link_req_attempt_limit == TX_LINK_REQ_ATTEMPTS_L2) {
            req_due = tx_elapsed_ms(now, link->link_req_started_ms) >=
                      link_l2_schedule_offset_ms(link->link_req_attempt);
        } else {
            /* T_ACK = 400 ms 内未收到 link_ack 则按 100 ms 间隔重发。 */
            req_due = tx_elapsed_ms(now, link->last_link_req_ms) >=
                      TX_LINK_REQ_INTERVAL_MS;
        }
        /* 有效 ACCEPT 已建立 T_LINK_READY 等待窗口时，常规重发计时必须失效；
         * 否则 100 ms 后会用已采用的非零 session 再发 LINK_REQUEST，误入 RX
         * 普通 USB/HID 门禁。未收到 ACK 的 L1/L2 重试不受此门禁影响。 */
        if (req_due && !link->link_ready_armed) {
            if (link->link_req_attempt < link->link_req_attempt_limit) {
                link->link_req_attempt++;
                link->last_link_req_ms = now;
                link->state = TX_LINK_RETRY;
                if (!link_send_request(link, outbox)) {
                    link_enter_backoff(link, now);
                }
            } else if (link->link_req_attempt_limit != TX_LINK_REQ_ATTEMPTS_L2) {
                /* S6：L1 的 T_ACK 预算耗尽，本次失败按退避重试，停留在 C_pc。
                 * L2 **不进退避**：退避会换新 tx_nonce（§4.2 明文禁止），
                 * 兜底窗口的终点由 TX-PAIR 按 t0 + T_FALLBACK_END 判 T9。 */
                link_enter_backoff(link, now);
            }
        }
        /* ACCEPT 已采用非零 session 后，T_LINK_READY 等待期也必须发送合法
         * 业务 heartbeat。RX 从 LINK_REQUEST ACCEPT 起即运行 1500 ms 看门狗，
         * 若 TX 等 1500 ms 后才发首包，会在 READY 提升前触发 RX 失联边沿。 */
        if (link->link_ready_armed && link->link_session_id != 0u &&
            tx_elapsed_ms(now, link->last_tx_heartbeat_ms) >=
                TX_HEARTBEAT_PERIOD_MS) {
            result.heartbeat_sent = link_send_heartbeat(link, outbox, now);
        }
        /* T_LINK_READY 窗口：收到 ACCEPT 后在该窗口内等待链路稳定。 */
        if (link->link_ready_armed &&
            tx_elapsed_ms(now, link->link_ready_deadline_ms) < UINT32_MAX / 2u) {
            link->link_ready_armed = false;
            link->state = TX_LINK_READY;
            link->notify_link_ready = true;
            link->backoff_step = 0u;
        }
        break;
    }

    case TX_LINK_READY:
        /* TX 心跳 500 ms。 */
        if (tx_elapsed_ms(now, link->last_tx_heartbeat_ms) >=
            TX_HEARTBEAT_PERIOD_MS) {
            result.heartbeat_sent = link_send_heartbeat(link, outbox, now);
        }
        /* TX 判 RX 失联 3000 ms（与 RX 自身看门狗 1500 ms 不是同一参数）。
         * 回调时间戳略晚于本次 tick 取样时不得因无符号回绕误超时。 */
        if (link_rx_age_ms(link, now) >= TX_LINK_LOSS_TIMEOUT_MS) {
            link_mark_lost(link);
        }
        break;

    case TX_LINK_BACKOFF:
        if (tx_elapsed_ms(now, link->backoff_deadline_ms) < UINT32_MAX / 2u) {
            link->state = TX_LINK_LINK_REQUEST;
            link->link_req_attempt = 1u;
            link->last_link_req_ms = now;
            link->tx_nonce = link_next_nonce(link);
            if (!link_send_request(link, outbox)) {
                link_enter_backoff(link, now);
            }
        }
        break;

    case TX_LINK_LINK_LOST:
    case TX_LINK_STOPPED:
    case TX_LINK_INIT:
    case TX_LINK_STOPPING:
    default:
        break;
    }

    bool now_ready = tx_link_is_ready(link);
    result.link_ready_changed = (now_ready != was_ready);
    result.link_lost_changed = link->notify_link_lost;
    return result;
}

/* ---------------- 接收处理 ---------------- */

bool tx_link_handle_link_ack(tx_link_t *link,
                             const agent_packet_header_t *header,
                             const agent_link_ack_payload_t *payload,
                             tx_outbox_t *outbox, tx_op_plan_t *plan)
{
    if (link == NULL || header == NULL || payload == NULL) {
        return false;
    }
    /*
     * plan 由**调用方拥有**，本函数只追加 S4 跟随切换信道的 op，不得清空
     * （理由同 tx_link_start）。
     */
    link->last_rx_ms = link_now(link);

    /* nonce 回显校验：任何 result 下都必须回显，不一致即为陈旧/伪造响应。 */
    if (payload->tx_nonce != link->tx_nonce) {
        link->stale_ack_count++;
        return false;
    }
    /*
     * 协议 §4.3 补充规则 2/5：`link_ack` 的公共头 `ack` 必须引用发出该请求的
     * 那一帧的 `sequence`，且落在本事务 outstanding 的 `sent_sequences[]`
     * **集合**内；不在集合内 → 丢弃并计数 `ack_mismatch_count`，不得只查
     * MAC + nonce 就接受。
     */
    if (!link_sent_contains(link, header->ack)) {
        link->ack_mismatch_count++;
        return false;
    }

    if (payload->result != AGENT_RESULT_ACCEPT) {
        /* S5：不采用 session、不切信道、不建会话；任何先前 ACCEPT 留下的
         * READY 等待窗口同时作废，避免退避结束后被陈旧定时器提升为 READY。 */
        link->link_ready_armed = false;
        link->link_ack_reject_count++;
        link->last_error = (payload->result == AGENT_RESULT_AUTH_FAIL)
                               ? AGENT_AIR_ERR_AUTH_FAIL
                               : AGENT_AIR_ERR_SESSION_MISMATCH;
        if (payload->result == AGENT_RESULT_BUSY) {
            /* BUSY 可有限重试。 */
            link_enter_backoff(link, link->last_rx_ms);
        } else {
            /* BAD_STATE / USB_NOT_READY / AUTH_FAIL / INTERNAL 不重试并上报。 */
            link->state = TX_LINK_STOPPED;
        }
        return false;
    }

    link->link_ack_accept_count++;
    link->rx_bond_generation = payload->bond_generation;

    /* S4：link_ack.channel != 本地信道 → 跟随切换并用新 tx_nonce 重发一次。 */
    if (payload->channel != link->channel &&
        link->channel_switch_retry_used == 0u) {
        /* S4 的立即单次重发优先于旧 ACCEPT 的等待窗口；只有第二次同信道
         * ACCEPT 才重新武装 T_LINK_READY。 */
        link->link_ready_armed = false;
        link->channel_switch_retry_used = 1u;
        link->channel_switch_target = payload->channel;
        link->channel = payload->channel;
        (void)link_plan_push(plan, TX_OP_ESPNOW_SET_CHANNEL, payload->channel);
        link->tx_nonce = link_next_nonce(link);
        link->link_req_attempt = 1u;
        link->last_link_req_ms = link->last_rx_ms;
        link->state = TX_LINK_RETRY;
        (void)link_send_request(link, outbox);
        return false;
    }

    /* session 由 RX 生成，TX 只采用、不创建、不改写。 */
    link->link_session_id = payload->link_session_id;
    link->link_ready_armed = true;
    link->link_ready_deadline_ms = link->last_rx_ms + TX_T_LINK_READY_MS;
    link->state = TX_LINK_LINK_REQUEST;
    return true;
}

void tx_link_handle_ack(tx_link_t *link,
                        const agent_packet_header_t *header,
                        const agent_ack_payload_t *payload)
{
    if (link == NULL || header == NULL || payload == NULL) {
        return;
    }
    link->last_rx_ms = link_now(link);

    /* T1：ack 必须精确匹配本次事务发出的那个 sequence。 */
    if (!link_sent_contains(link, payload->original_sequence)) {
        link->stale_ack_count++;
        return;
    }
    if (payload->result != AGENT_RESULT_ACCEPT) {
        link->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        /* ptt_start 被拒（协议 §6.11：RX 收到 reason != USER_PRESS 的
         * ptt_start 回 ack(BAD_STATE)）→ 本次 PTT 会话不成立，
         * TX-AUDIO 必须放弃，不能继续发 audio 帧。 */
        if (payload->original_message_type == AGENT_MSG_PTT_START) {
            link->ptt_result = TX_PTT_RESULT_REJECTED;
        }
        return;
    }
    link->acked_sequence = payload->original_sequence;
    if (payload->original_message_type == AGENT_MSG_PTT_START) {
        /* 协议 §4.2「序号环绕规则」表：audio 实时序号「每次 ptt_start
         * 被接受时重置为 1」。清零后 link_next_audio_sequence() 的首个
         * 返回值即 1，与 RX 侧「ptt_start 被接受即重置 max_seen」对齐。 */
        link->audio_sequence = 0u;
        link->ptt_result = TX_PTT_RESULT_ACCEPTED;
    }
}

void tx_link_begin_ptt_session(tx_link_t *link)
{
    if (link == NULL) {
        return;
    }
    link->ptt_result = TX_PTT_RESULT_NONE;
}

tx_ptt_result_t tx_link_take_ptt_result(tx_link_t *link)
{
    tx_ptt_result_t result;

    if (link == NULL) {
        return TX_PTT_RESULT_NONE;
    }
    result = link->ptt_result;
    link->ptt_result = TX_PTT_RESULT_NONE;
    return result;
}

void tx_link_handle_heartbeat(tx_link_t *link,
                              const agent_packet_header_t *header,
                              const agent_heartbeat_payload_t *payload)
{
    if (link == NULL || header == NULL || payload == NULL) {
        return;
    }
    /* 只有当前业务 session 的合法 RX 实时心跳才能刷新 TX 存活定时器。 */
    if (link->link_session_id == 0u ||
        header->message_type != AGENT_MSG_HEARTBEAT || header->flags != 0u ||
        header->ack != 0u || header->session != link->link_session_id ||
        payload->sender_role != (uint8_t)AGENT_HEARTBEAT_SENDER_RX ||
        payload->link_session_id != link->link_session_id) {
        return;
    }
    uint32_t received_at = link_now(link);
    link->last_rx_ms = received_at;
    link->last_heartbeat_rx_ms = received_at;
    link->rx_link_quality = payload->link_quality;
    link->heartbeat_rx_count++;
}

void tx_link_handle_status(tx_link_t *link,
                           const agent_packet_header_t *header,
                           const agent_status_payload_t *payload)
{
    if (link == NULL || header == NULL || payload == NULL) {
        return;
    }
    if (link->link_session_id == 0u || header->message_type != AGENT_MSG_STATUS ||
        header->flags != 0u || header->ack != 0u ||
        header->session != link->link_session_id ||
        payload->link_session_id != link->link_session_id) {
        return;
    }
    uint32_t received_at = link_now(link);
    link->last_rx_ms = received_at;
    link->last_status_rx_ms = received_at;
    link->status_rx_count++;
}

/* ---------------- 发送 ---------------- */

bool tx_link_send_reliable(tx_link_t *link, uint8_t message_type,
                           const void *payload, uint16_t payload_size,
                           tx_priority_t priority, tx_outbox_t *outbox)
{
    uint8_t encoded[AGENT_PROTOCOL_MAX_PAYLOAD_SIZE];
    const void *body = payload;
    uint16_t body_size = payload_size;

    if (link == NULL || outbox == NULL) {
        return false;
    }
    if (!tx_link_is_ready(link) && message_type != AGENT_MSG_LINK_REQUEST &&
        message_type != AGENT_MSG_PAIR_REQUEST &&
        message_type != AGENT_MSG_PAIR_CONFIRM) {
        /* 未建链时不发业务可靠包，避免污染对端去重窗口。 */
        return false;
    }

    /* 调用方传的是负载结构体而非线序字节时，这里只接受已编码的负载。
     * 结构化负载由各业务模块先用 agent_protocol_encode_*() 编码后传入；
     * 若传入的是结构体指针且大小与线序一致，则按字节直拷（全部为小端）。 */
    if (payload_size > sizeof(encoded)) {
        link->last_error = AGENT_AIR_ERR_PROTOCOL_LENGTH;
        return false;
    }
    if (payload != NULL && body_size != 0u) {
        memcpy(encoded, payload, body_size);
        body = encoded;
    }

    uint32_t sequence = link_next_reliable_sequence(link);
    if (sequence == 0u) {
        /* 协议 §4.2：可靠序号余量 < 100000 前必须重建链路，禁止环绕。 */
        return false;
    }

    if (!link_enqueue(link, message_type,
                      AGENT_PROTOCOL_FLAG_RELIABLE |
                          AGENT_PROTOCOL_FLAG_ACK_REQUEST,
                      sequence, body, body_size, priority, outbox, false, 0u)) {
        return false;
    }
    link_record_sent(link, sequence);
    return true;
}

bool tx_link_send_set_target_app(tx_link_t *link, uint8_t target,
                                 uint8_t platform, bool persist,
                                 tx_outbox_t *outbox)
{
    agent_set_target_app_payload_t payload;
    uint8_t encoded[8];

    if (link == NULL || outbox == NULL) {
        return false;
    }
    if (!tx_link_is_ready(link) || link->link_session_id == 0u) {
        link->last_error = AGENT_AIR_ERR_LINK_LOSS;
        return false;
    }
    memset(&payload, 0, sizeof(payload));
    payload.target = target;
    payload.platform = platform;
    payload.persist = persist ? 1u : 0u;
    payload.link_session_id = link->link_session_id;
    if (agent_protocol_encode_set_target_app(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        link->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    if (!tx_link_send_reliable(link, AGENT_MSG_SET_TARGET_APP, encoded,
                               (uint16_t)sizeof(encoded), TX_PRIORITY_CONTROL,
                               outbox)) {
        link->last_error = AGENT_AIR_ERR_QUEUE_OVERFLOW;
        return false;
    }
    return true;
}

bool tx_link_send_realtime(tx_link_t *link, uint8_t message_type,
                           const void *payload, uint16_t payload_size,
                           tx_priority_t priority, tx_outbox_t *outbox,
                           bool mergeable_move, uint32_t motion_epoch)
{
    if (link == NULL || outbox == NULL) {
        return false;
    }
    if (!tx_link_is_ready(link)) {
        return false;
    }
    /* 实时包不占可靠窗口、不需要 ack，flags = 0；序号允许环绕（协议 §4.2）。
     * audio 走独立序号空间，其余实时消息共用 realtime_sequence。 */
    uint32_t sequence = (message_type == AGENT_MSG_AUDIO)
                            ? link_next_audio_sequence(link)
                            : link_next_realtime_sequence(link);
    return link_enqueue(link, message_type, 0u, sequence, payload,
                        payload_size, priority, outbox, mergeable_move,
                        motion_epoch);
}

void tx_link_notify_send_result(tx_link_t *link, uint32_t sequence, bool ok)
{
    if (link == NULL) {
        return;
    }
    if (!ok) {
        link->tx_fail_count++;
        (void)sequence;
    }
}

/* ---------------- 查询 ---------------- */

bool tx_link_is_ready(const tx_link_t *link)
{
    return link != NULL && link->state == TX_LINK_READY;
}

tx_link_state_t tx_link_state(const tx_link_t *link)
{
    if (link == NULL) {
        return TX_LINK_STOPPED;
    }
    return link->state;
}

uint32_t tx_link_session(const tx_link_t *link)
{
    if (link == NULL) {
        return 0u;
    }
    return link->link_session_id;
}

uint16_t tx_link_last_error(const tx_link_t *link)
{
    if (link == NULL) {
        return 0u;
    }
    return link->last_error;
}

/* 协议 §4.2 / §4.3 补充规则 5：ack 是否落在 outstanding 的 sent_sequences[] 集合内。 */
bool tx_link_sent_contains(const tx_link_t *link, uint32_t sequence)
{
    return link_sent_contains(link, sequence);
}

const char *tx_link_state_name(tx_link_state_t state)
{
    size_t count = sizeof(s_link_state_names) / sizeof(s_link_state_names[0]);
    if ((size_t)state >= count) {
        return "UNKNOWN";
    }
    return s_link_state_names[state];
}

bool tx_link_take_link_lost_notify(tx_link_t *link)
{
    if (link == NULL || !link->notify_link_lost) {
        return false;
    }
    link->notify_link_lost = false;
    return true;
}

bool tx_link_take_link_ready_notify(tx_link_t *link)
{
    if (link == NULL || !link->notify_link_ready) {
        return false;
    }
    link->notify_link_ready = false;
    return true;
}

/* ---------------- 低功耗 ---------------- */

void tx_link_clear_for_sleep(tx_link_t *link)
{
    if (link == NULL) {
        return;
    }
    /* ① 当前生效 link_session_id 置 0。 */
    link->link_session_id = 0u;
    /* ② reconnect_session 置 0：首版无独立 reconnect_session 字段，
     *    记忆值由 link_session_id 承载，上一步已清零。 */
    /* ③ 旧去重/序号上下文全部作废。 */
    memset(link->sent_sequences, 0, sizeof(link->sent_sequences));
    link->sent_count = 0u;
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;
    link->audio_sequence = 0u;
    link->acked_sequence = 0u;
    link->ptt_result = TX_PTT_RESULT_NONE;
    link->tx_nonce = 0u;
    memset(link->dedup, 0, sizeof(link->dedup));
    link->dedup_next = 0u;
    link->link_ready_armed = false;
    link->state = TX_LINK_STOPPED;
    link->notify_link_ready = false;
    link->notify_link_lost = false;
}

void tx_link_reset_for_reconnect(tx_link_t *link, tx_outbox_t *outbox)
{
    if (link == NULL) {
        return;
    }
    /* 重连成功必须生成新 session：不沿用旧序号、旧待 ACK 项、
     * 旧 AIR 活跃代次、旧实时队列。恢复后由用户重新按住激活。 */
    if (outbox != NULL) {
        tx_outbox_clear(outbox);
    }
    link->link_session_id = 0u;
    link->sent_count = 0u;
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;
    link->audio_sequence = 0u;
    link->acked_sequence = 0u;
    link->ptt_result = TX_PTT_RESULT_NONE;
    link->tx_nonce = 0u;
    link->rx_bond_generation = 0u;
    link->rx_link_quality = 0u;
    link->link_ready_armed = false;
    link->channel_switch_retry_armed = false;
    link->channel_switch_retry_used = 0u;
    link->channel_switch_target = 0u;
    memset(link->dedup, 0, sizeof(link->dedup));
    link->dedup_next = 0u;
    link->reconnect_count++;
    link->notify_link_lost = false;
    tx_link_invalidate_motion_epoch(link);
}

void tx_link_invalidate_motion_epoch(tx_link_t *link)
{
    if (link == NULL) {
        return;
    }
    /* AIR 的 epoch 由 TX-AIR 自管，链路侧只需作废门控水位：
     * 这里清空去重与待确认窗口，强制 TX-AIR 重新走 ACTIVATE。 */
    link->sent_count = 0u;
    memset(link->sent_sequences, 0, sizeof(link->sent_sequences));
}
