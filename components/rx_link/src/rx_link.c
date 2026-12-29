/*
 * RX-LINK 实现：USB 接收器侧 ESP-NOW 业务链路核心。
 *
 * 权威依据：
 *   协议 V1.3 §4.1.1 响应模型、§4.1.2 result、§4.1.3 超时、§4.2 去重、
 *              §4.3 无业务会话控制包公共头规则表、§5.3 收包校验顺序、
 *              §6.8 建链、§6.11 status、§6.12 audio；
 *   详设 V2.2 §3.3.1 可靠事件速率上限、§5.2 RX-LINK、§15.18、§16.13。
 *
 * 本文件为纯 C，不依赖任何 ESP-IDF 头。
 */

#include "rx_link.h"

#include <string.h>

/* link_request transaction 键 (tx_mac, tx_nonce) 与响应缓存使用同一 5 s 时间窗。
 * 必须覆盖 TX 的完整 ACK 预算（400 ms）并留足余量；TX 换新 nonce 即开新 transaction。 */
#define RX_LINK_TXN_CACHE_MS RX_LINK_DEDUP_TTL_MS

/* 协议 §6.8：RX 首版能力与看门狗/心跳要求。 */
#define RX_LINK_PTT_WATCHDOG_FIELD RX_LINK_PTT_WATCHDOG_MS
#define RX_LINK_HEARTBEAT_FIELD RX_LINK_HEARTBEAT_PERIOD_MS

static uint32_t sat_u16(uint32_t value)
{
    return value > 0xFFFFu ? 0xFFFFu : value;
}

/* 协议 §4.2：可靠序号余量 < 100000 之前必须重建链路（新 link_session_id
 * 生效时序号空间重置为 1），**禁止环绕**。 */
#define RX_RELIABLE_SEQ_REBUILD_MARGIN 100000u

/* 实时序号（协议 §4.2）：允许环绕，只跳过 0 以免与 §4.3 的 0 哨兵语义混淆。 */
static uint32_t next_realtime_sequence(uint32_t *counter)
{
    uint32_t next = *counter + 1u;
    if (next == 0u) {
        next = 1u;
    }
    *counter = next;
    return next;
}

/*
 * 可靠序号（协议 §4.2）：**禁止环绕**。返回 0 表示余量已耗尽、本次不得发送，
 * 调用方必须放弃这一包；下一次 link_request 生成新 link_session_id 时，
 * 序号空间会在 fill_link_ack_accept() 里重置为 0，随即从 1 重新计数。
 * 旧实现把 UINT32_MAX + 1 折回 1，等于允许环绕，与 §4.2 的硬口径冲突，
 * 且折回后与 TX 侧「余量耗尽即判链路失联」的行为不对称。
 */
static uint32_t next_reliable_sequence(uint32_t *counter)
{
    if (*counter >= (uint32_t)(UINT32_MAX - RX_RELIABLE_SEQ_REBUILD_MARGIN)) {
        return 0u;
    }
    (*counter)++;
    return *counter;
}

static bool peer_mac_matches(const rx_link_t *link, const uint8_t mac[AGENT_PROTOCOL_MAC_SIZE])
{
    return link->have_peer_mac && memcmp(link->peer_mac, mac, AGENT_PROTOCOL_MAC_SIZE) == 0;
}

/* 周期业务包只能发往当前 active Bond 对应的 peer。J4 或恢复流程删除 active 后，
 * 易失的 have_peer_mac 不能单独继续充当发送授权。 */
static bool current_bond_peer_matches(const rx_link_t *link)
{
    const uint8_t *active_mac;
    if (link == NULL || !link->have_peer_mac || link->pair == NULL ||
        !rx_pair_is_bonded(link->pair)) {
        return false;
    }
    active_mac = rx_pair_active_mac(link->pair);
    return active_mac != NULL &&
           memcmp(link->peer_mac, active_mac, AGENT_PROTOCOL_MAC_SIZE) == 0;
}

static bool send_unicast(rx_link_t *link, const uint8_t *packet, size_t size, bool encrypted)
{
    if (link->port.send_unicast == NULL || !link->have_peer_mac) {
        link->stats.send_fail++;
        return false;
    }
    if (!link->port.send_unicast(link->port.user, link->peer_mac, packet, size, encrypted)) {
        link->stats.send_fail++;
        return false;
    }
    link->stats.packets_sent++;
    return true;
}

static bool send_to_mac(rx_link_t *link,
                        const uint8_t dst_mac[AGENT_PROTOCOL_MAC_SIZE],
                        const uint8_t *packet,
                        size_t size,
                        bool encrypted)
{
    if (link->port.send_unicast == NULL) {
        link->stats.send_fail++;
        return false;
    }
    if (!link->port.send_unicast(link->port.user, dst_mac, packet, size, encrypted)) {
        link->stats.send_fail++;
        return false;
    }
    link->stats.packets_sent++;
    return true;
}

/* ---------------------------------------------------------------- 去重窗口 */

static rx_link_dedup_entry_t *dedup_find(rx_link_t *link,
                                         const uint8_t mac[AGENT_PROTOCOL_MAC_SIZE],
                                         uint8_t message_type,
                                         uint32_t session,
                                         uint32_t tx_nonce,
                                         uint32_t sequence,
                                         uint32_t now_ms)
{
    for (size_t i = 0; i < RX_LINK_DEDUP_CAPACITY; i++) {
        rx_link_dedup_entry_t *entry = &link->dedup[i];
        if (!entry->valid || entry->message_type != message_type ||
            entry->session != session || entry->tx_nonce != tx_nonce ||
            entry->sequence != sequence ||
            memcmp(entry->mac, mac, AGENT_PROTOCOL_MAC_SIZE) != 0) {
            continue;
        }
        /* 无符号差值在 uint32_t 毫秒计数自然回绕后仍得到真实经过时间。
         * 过期项绝不能逐字节回放；继续扫描，允许同键的新响应生效。 */
        if ((uint32_t)(now_ms - entry->cached_at_ms) > RX_LINK_DEDUP_TTL_MS) {
            entry->valid = false;
            continue;
        }
        return entry;
    }
    return NULL;
}

static void dedup_store(rx_link_t *link,
                        const uint8_t mac[AGENT_PROTOCOL_MAC_SIZE],
                        uint8_t message_type,
                        uint32_t session,
                        uint32_t tx_nonce,
                        uint32_t sequence,
                        const uint8_t *packet,
                        size_t size,
                        uint32_t now_ms)
{
    if (size > RX_LINK_CACHED_RESPONSE_MAX) {
        /* 缓存装不下就无法逐字节回放；宁可丢缓存也不截断包体。 */
        return;
    }
    rx_link_dedup_entry_t *entry = &link->dedup[link->dedup_next];
    link->dedup_next = (uint8_t)((link->dedup_next + 1u) % RX_LINK_DEDUP_CAPACITY);
    entry->valid = true;
    memcpy(entry->mac, mac, AGENT_PROTOCOL_MAC_SIZE);
    entry->message_type = message_type;
    entry->session = session;
    entry->tx_nonce = tx_nonce;
    entry->sequence = sequence;
    entry->packet_size = size;
    entry->cached_at_ms = now_ms;
    memcpy(entry->packet, packet, size);
}

/* ------------------------------------------------------------ status 组装 */

static uint32_t compute_state_bitmap(const rx_link_t *link)
{
    uint32_t bitmap = 0;
    if (link->usb_configured) {
        bitmap |= AGENT_STATUS_USB_CONFIGURED;
    }
    if (link->usb_suspended) {
        bitmap |= AGENT_STATUS_USB_SUSPENDED;
    }
    if (link->uac_streaming) {
        bitmap |= AGENT_STATUS_UAC_STREAMING;
    }
    if (link->hid_ready) {
        bitmap |= AGENT_STATUS_HID_READY;
    }
    if (link->session != NULL) {
        if (link->session->ptt_active) {
            bitmap |= AGENT_STATUS_PTT_ACTIVE;
        }
        if (link->session->active_epoch != 0u &&
            link->session->active_epoch != AGENT_MOTION_EPOCH_RESERVED) {
            bitmap |= AGENT_STATUS_AIR_GATED_OPEN;
        }
        if (link->session->ota_active) {
            bitmap |= AGENT_STATUS_OTA_ACTIVE;
        }
    }
    if (link->pair != NULL && rx_pair_window_is_open(link->pair)) {
        bitmap |= AGENT_STATUS_PAIR_WINDOW_OPEN;
    }
    if (link->pair != NULL && rx_pair_is_bonded(link->pair)) {
        bitmap |= AGENT_STATUS_BOND_ACTIVE;
    }
    if (link->session != NULL && link->session->stop_reason != 0u) {
        bitmap |= AGENT_STATUS_FORCE_STOPPED;
    }
    return bitmap;
}

agent_status_payload_t rx_link_build_status(const rx_link_t *link)
{
    agent_status_payload_t status;
    memset(&status, 0, sizeof(status));
    uint32_t bitmap = compute_state_bitmap(link);
    status.state_bitmap = bitmap;
    status.link_session_id = link->link_session_id;
    status.last_error = link->last_error;
    status.dropped_packets = (uint16_t)sat_u16(link->stats.dropped_packets);
    status.plc_frames = (uint16_t)sat_u16(link->stats.plc_frames);
    if (link->session != NULL) {
        status.active_stream_id = link->session->ptt_active ? link->session->ptt_stream : 0u;
        /* §6.11：active_motion_epoch = 0 表示门控关闭。 */
        status.active_motion_epoch =
            (bitmap & AGENT_STATUS_AIR_GATED_OPEN) ? link->session->active_epoch : 0u;
    }
    return status;
}

static bool send_status_now(rx_link_t *link, uint32_t now_ms)
{
    if (!current_bond_peer_matches(link)) {
        /* 没有当前 Bond peer 就不是一次真实发送尝试，也不能计入空口发送失败。 */
        link->status_pending = true;
        return false;
    }
    /* 换绑窗口/配对事务中 peer 为 PEER_PLAIN：status 必须加密发送，
     * 此时不能降级成明文，也不能反复触发 mode mismatch。 */
    if (link->pair != NULL && rx_pair_plain_peer_active(link->pair)) {
        link->status_pending = true;
        return false;
    }

    /* §6.11 的 100 ms 节流约束覆盖编码/入队失败：每次真实尝试都推进时间基准，
     * 失败保留 pending 和计数，窗口结束后发送最新快照，禁止主循环高频重试。 */
    link->last_status_ms = now_ms;
    link->status_timer_valid = true;

    agent_status_payload_t status = rx_link_build_status(link);
    agent_packet_header_t header;
    memset(&header, 0, sizeof(header));
    header.version = AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_STATUS;
    /* §4.1：status 必须 flags=0、ack=0，不得伪装成可靠事件。 */
    header.flags = 0;
    header.session = link->link_session_id;
    header.sequence = next_realtime_sequence(&link->realtime_sequence);
    header.ack = 0;
    header.payload_length = 24u;

    /* 公共编解码器分两步：先按第 6 章布局写负载，再套 18 B 公共头。 */
    uint8_t payload[24];
    if (agent_protocol_encode_status(&status, payload) != AGENT_PROTOCOL_OK) {
        link->stats.send_fail++;
        link->status_pending = true;
        return false;
    }
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 24u];
    size_t size = 0;
    if (agent_protocol_encode(&header, payload, packet, sizeof(packet), &size) !=
        AGENT_PROTOCOL_OK) {
        link->stats.send_fail++;
        link->status_pending = true;
        return false;
    }
    if (!send_unicast(link, packet, size, true)) {
        /* §6.11：入队失败时 dropped_packets / plc_frames 不清零，下次合并上报。 */
        link->status_pending = true;
        return false;
    }
    link->stats.status_sent++;
    link->stats.dropped_packets = 0;
    link->stats.plc_frames = 0;
    link->status_pending = false;
    link->last_state_bitmap = status.state_bitmap;
    return true;
}

/* RX → TX heartbeat：实时、无 ACK、不重发，与 status 共用实时序号空间。 */
static bool send_heartbeat_now(rx_link_t *link, uint32_t now_ms)
{
    if (!link->link_ready || link->link_loss_latched ||
        !current_bond_peer_matches(link) || link->link_session_id == 0u) {
        return false;
    }
    if (link->pair != NULL && rx_pair_plain_peer_active(link->pair)) {
        return false;
    }
    /* 即使编码/入队失败也只按 1000 ms 周期重试，避免主循环高频重发。 */
    link->last_heartbeat_sent_ms = now_ms;

    agent_heartbeat_payload_t heartbeat;
    memset(&heartbeat, 0, sizeof(heartbeat));
    heartbeat.sender_role = AGENT_HEARTBEAT_SENDER_RX;
    heartbeat.link_quality = 0u; /* RX 首版无反向链路质量测量值。 */
    heartbeat.link_session_id = link->link_session_id;

    uint8_t payload[8];
    if (agent_protocol_encode_heartbeat(&heartbeat, payload) != AGENT_PROTOCOL_OK) {
        link->stats.send_fail++;
        return false;
    }
    agent_packet_header_t header;
    memset(&header, 0, sizeof(header));
    header.version = AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_HEARTBEAT;
    header.flags = 0u;
    header.session = link->link_session_id;
    header.sequence = next_realtime_sequence(&link->realtime_sequence);
    header.ack = 0u;
    header.payload_length = 8u;

    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 8u];
    size_t size = 0u;
    if (agent_protocol_encode(&header, payload, packet, sizeof(packet), &size) !=
        AGENT_PROTOCOL_OK) {
        link->stats.send_fail++;
        return false;
    }
    if (!send_unicast(link, packet, size, true)) {
        return false;
    }
    link->stats.heartbeat_sent++;
    return true;
}

bool rx_link_request_status(rx_link_t *link)
{
    uint32_t bitmap = compute_state_bitmap(link);
    bool changed = (bitmap != link->last_state_bitmap);
    if (!changed) {
        /* 调用方显式要求上报（force_stop、配对窗口开关等）也走这里。 */
        changed = true;
    }
    if (link->status_timer_valid &&
        link->now_ms - link->last_status_ms < RX_LINK_STATUS_THROTTLE_MS) {
        /* §6.11 节流语义：保留 pending 标志，窗口结束后发当前最新快照（合并语义）。 */
        link->status_pending = true;
        link->stats.status_throttled++;
        return false;
    }
    (void)changed;
    return send_status_now(link, link->now_ms);
}

/* --------------------------------------------------------------- 响应发送 */

static bool build_and_send_ack(rx_link_t *link,
                               const uint8_t dst_mac[AGENT_PROTOCOL_MAC_SIZE],
                               const agent_packet_header_t *request,
                               uint8_t result,
                               bool encrypted,
                               uint8_t *out_packet,
                               size_t out_capacity,
                               size_t *out_size)
{
    agent_ack_payload_t payload;
    memset(&payload, 0, sizeof(payload));
    payload.result = result;
    payload.original_message_type = request->message_type;
    payload.original_sequence = request->sequence;
    payload.generation = (link->pair != NULL) ? rx_pair_bond_generation(link->pair) : 0u;

    agent_packet_header_t header;
    memset(&header, 0, sizeof(header));
    header.version = AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_ACK;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    header.session = link->link_session_id;
    /* 协议 §4.2：可靠序号余量耗尽时不得发送，更不能环绕。 */
    header.sequence = next_reliable_sequence(&link->reliable_sequence);
    if (header.sequence == 0u) {
        return false;
    }
    /* §4.3 补充规则 5：ACK_RESPONSE 的 ack 必须非 0 且等于被响应请求的 sequence。 */
    header.ack = request->sequence;
    header.payload_length = 12u;

    uint8_t ack_payload_bytes[12];
    if (agent_protocol_encode_ack(&payload, ack_payload_bytes) != AGENT_PROTOCOL_OK) {
        return false;
    }
    size_t size = 0;
    if (agent_protocol_encode(&header, ack_payload_bytes, out_packet, out_capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    if (out_size != NULL) {
        *out_size = size;
    }
    link->stats.ack_sent++;
    return send_to_mac(link, dst_mac, out_packet, size, encrypted);
}

/* ------------------------------------------------------------- 业务事件应用 */

static uint8_t session_code_to_result(const rx_link_t *link, rx_session_code_t code)
{
    switch (code) {
    case RX_SESSION_ACCEPT:
        return AGENT_RESULT_ACCEPT;
    case RX_SESSION_DUPLICATE:
        /* rx_link 的窗口已先行拦截；走到这里说明窗口与 session 视图不一致，
         * 按首次结果回放语义处理，不得返回 result=5（协议 §4.1.2）。 */
        return AGENT_RESULT_ACCEPT;
    case RX_SESSION_STALE_SESSION:
        return AGENT_RESULT_BAD_STATE;
    case RX_SESSION_STALE_SEQUENCE:
    case RX_SESSION_STALE_STREAM:
    case RX_SESSION_STALE_EPOCH:
        return AGENT_RESULT_EXPIRED;
    case RX_SESSION_NOT_READY:
        return (!link->usb_configured || !link->hid_ready) ? AGENT_RESULT_USB_NOT_READY
                                                           : AGENT_RESULT_BAD_STATE;
    case RX_SESSION_BUSY:
        return AGENT_RESULT_BUSY;
    case RX_SESSION_INVALID:
    default:
        return AGENT_RESULT_BAD_STATE;
    }
}

static void apply_ptt_side_effects(rx_link_t *link,
                                   const rx_session_event_t *event,
                                   const rx_session_decision_t *decision)
{
    bool start = (decision->actions & RX_SESSION_ACTION_PTT_START) != 0u;
    bool stop = (decision->actions & RX_SESSION_ACTION_PTT_STOP) != 0u;
    if (!start && !stop) {
        return;
    }
    if (link->audio != NULL) {
        if (start) {
            rx_audio_start(link->audio, decision->stream_id != 0u ? decision->stream_id
                                                                  : event->stream_id);
        } else {
            rx_audio_stop(link->audio);
        }
    }
    link->last_audio_ms = link->now_ms;
    if (link->port.on_ptt_changed != NULL) {
        link->port.on_ptt_changed(link->port.user, start,
                                  start ? (decision->stream_id != 0u ? decision->stream_id
                                                                     : event->stream_id)
                                        : 0u);
    }
}

static void apply_session_actions(rx_link_t *link,
                                  const rx_session_event_t *event,
                                  const rx_session_decision_t *decision)
{
    if (link->hid != NULL) {
        rx_hid_handle_session(link->hid, event);
    }
    if (link->port.on_session_event != NULL) {
        link->port.on_session_event(link->port.user, event, decision);
    }
    apply_ptt_side_effects(link, event, decision);
    if ((decision->actions & RX_SESSION_ACTION_FORCE_STOP) != 0u &&
        link->port.on_force_stop != NULL) {
        link->port.on_force_stop(link->port.user, RX_SAFETY_ERROR);
    }
}

/* 新建业务会话会调用 rx_session_begin_link() 清零 session（含 pc_ready/usb_ready），
 * 而 USB/PC 就绪只在状态变化时经 rx_link_set_usb_state()/rx_link_set_pc_ready() 同步。
 * 实板上 RX 常先完成 USB 枚举、后收到 TX 重连的 link_request；若不在这里把 rx_link
 * 已记录的就绪状态补写回新 session，PTT_START 会被 session 判为 NOT_READY，而
 * session_code_to_result() 在 USB 已就绪时把 NOT_READY 映射为 BAD_STATE(result=2)，
 * 表现就是 BOOT 长按开始录音但 RX 拒绝 PTT 且无 HID 快捷键。 */
static void begin_link_session(rx_link_t *link, uint32_t session, bool air_capable)
{
    if (link->session == NULL) {
        return;
    }
    (void)rx_session_begin_link(link->session, session, air_capable);
    (void)rx_session_set_ready(link->session, link->pc_ready,
                               link->usb_configured && link->hid_ready);
}

static void fill_event_header(rx_session_event_t *event, const agent_packet_header_t *header)
{
    memset(event, 0, sizeof(*event));
    event->session = header->session;
    event->sequence = header->sequence;
}

/* ------------------------------------------------------------- link_request */

/* 只编码 link_ack 包、不发送。PVL 动作 A0 要求「先落盘 S5B+resp_ctx、
 * 落盘成功后再 esp_now_send」，故必须能把编码与发送拆成两步。 */
static bool encode_link_ack(rx_link_t *link,
                            const agent_packet_header_t *request,
                            const agent_link_ack_payload_t *ack_payload,
                            bool accepted,
                            uint8_t *out_packet,
                            size_t out_capacity,
                            size_t *out_size)
{
    agent_packet_header_t header;
    memset(&header, 0, sizeof(header));
    header.version = AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_LINK_ACK;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    /* §4.3：ACCEPT → 公共头 session = 负载 link_session_id = 新生成非零值；
     *       非 ACCEPT → 公共头与负载 session 均为 0。 */
    header.session = accepted ? ack_payload->link_session_id : 0u;
    /* 协议 §4.2：可靠序号余量耗尽时不得发送，更不能环绕。
     * ACCEPT 路径下 reliable_sequence 刚在 fill_link_ack_accept() 里重置为 0，
     * 这里必然返回 1，符合「新 link_session_id 生效时序号空间重置为 1」。 */
    header.sequence = next_reliable_sequence(&link->reliable_sequence);
    if (header.sequence == 0u) {
        return false;
    }
    header.ack = request->sequence;
    header.payload_length = 28u;

    uint8_t link_ack_bytes[28];
    if (agent_protocol_encode_link_ack(ack_payload, link_ack_bytes) != AGENT_PROTOCOL_OK) {
        return false;
    }
    size_t size = 0;
    if (agent_protocol_encode(&header, link_ack_bytes, out_packet, out_capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    *out_size = size;
    return true;
}

static bool build_link_ack(rx_link_t *link,
                           const uint8_t dst_mac[AGENT_PROTOCOL_MAC_SIZE],
                           const agent_packet_header_t *request,
                           const agent_link_request_payload_t *req_payload,
                           const agent_link_ack_payload_t *ack_payload,
                           bool accepted,
                           uint8_t *out_packet,
                           size_t out_capacity,
                           size_t *out_size)
{
    (void)req_payload;
    if (!encode_link_ack(link, request, ack_payload, accepted, out_packet, out_capacity,
                         out_size)) {
        return false;
    }
    link->stats.link_ack_sent++;
    return send_to_mac(link, dst_mac, out_packet, *out_size, true);
}

static void fill_link_ack_common(rx_link_t *link,
                                 const agent_link_request_payload_t *request,
                                 agent_link_ack_payload_t *out)
{
    memset(out, 0, sizeof(*out));
    /* §6.8：非 ACCEPT 时这些字段仍必须填 RX 的真实合法值。 */
    out->audio_format = request->audio_format;
    out->channel = link->config.channel;
    out->capability_bitmap = link->config.capability_bitmap;
    out->protocol_version = AGENT_PROTOCOL_VERSION;
    out->firmware_version = link->config.firmware_version;
    out->bond_generation = (link->pair != NULL) ? rx_pair_bond_generation(link->pair) : 0u;
    out->ptt_watchdog_ms = RX_LINK_PTT_WATCHDOG_FIELD;
    out->heartbeat_period_ms = RX_LINK_HEARTBEAT_FIELD;
    /* tx_nonce 在任何 result 下都必须逐字节回显。 */
    out->tx_nonce = request->tx_nonce;
}

/*
 * R12（§6.9.1.8(6) / §6.9.1.9(3) 第 6 条 / §6.9.3）：RX 发出 link_ack 之后，
 * 再收到首个「公共头 session == 当前业务 session、来自绑定 MAC、用 gen_active
 * 的 LMK 解密」的合法业务包，才允许置 bond_verified。本函数在 rx_link 的
 * 业务包门禁（加密 + MAC + session）全部通过之后调用；link_request 与 pair
 * 家族永远不调用它。
 */
static void note_rx_business_verified(rx_link_t *link)
{
    if (link->pair == NULL || !link->link_ready || link->link_session_id == 0u) {
        return;
    }
    (void)rx_pair_notify_link_verified(link->pair, rx_pair_bond_generation(link->pair));
}

/* J0 行 5 恢复重发：请求负载已不可得，按协议「响应负载可由 session +
 * generation + sequence 确定性重建」从 resp_ctx 与本地 RX 配置重建。 */
static void fill_recovery_link_ack(rx_link_t *link,
                                   const tx_resp_ctx_t *ctx,
                                   agent_link_ack_payload_t *out)
{
    memset(out, 0, sizeof(*out));
    out->result = ctx->result;
    out->link_session_id = ctx->link_session_id;
    out->tx_nonce = ctx->tx_nonce;
    out->bond_generation = ctx->gen;
    out->audio_format = link->config.audio_format;
    out->channel = link->config.channel;
    out->capability_bitmap = link->config.capability_bitmap;
    out->protocol_version = AGENT_PROTOCOL_VERSION;
    out->firmware_version = link->config.firmware_version;
    out->ptt_watchdog_ms = RX_LINK_PTT_WATCHDOG_FIELD;
    out->heartbeat_period_ms = RX_LINK_HEARTBEAT_FIELD;
}

/*
 * V1.8 §6.9.1.8 PVL（J0 PVL_COMMIT）：命中四条件后的完整动作序。
 * 由 handle_link_request 在通用 session 校验之前分流进来。
 *
 * 严格顺序（I9 发送武装不变量）：
 *   S1～S5 槽位迁移落盘 → 生成业务 session + A0 写 S5B/resp_ctx 落盘 →
 *   esp_now_send → 成功入队记 S6 + 登记两把去重键 → send_cb 记 S7。
 * 任一步落盘失败都不发包 / 不推进，让 TX 重发走 SGL 组合 2/4。
 */
static rx_link_rx_result_t handle_pvl_request(rx_link_t *link,
                                              const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                              const agent_packet_header_t *header,
                                              const agent_link_request_payload_t *request,
                                              agent_link_ack_payload_t *ack_payload)
{
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;

    /* ---- S1～S5：J0 槽位迁移（pending→active），落盘成功后才继续 ---- */
    if (!rx_pair_pvl_begin(link->pair, ops, &op_count) || op_count == 0u ||
        link->port.on_pair_ops == NULL ||
        !link->port.on_pair_ops(link->port.user, ops, op_count)) {
        link->stats.dropped_packets++;
        link->last_error = AGENT_AIR_ERR_NVS_FAIL;
        return RX_LINK_RX_DROPPED;
    }

    /* ---- 动作 A0：生成业务 session（非 0），构造完整 link_ack(ACCEPT) ----
     * bond_generation = gen_active（提升后的 active 世代，即 gen_candidate）。 */
    uint32_t session = link->link_session_id + 1u;
    if (session == 0u) {
        session = 1u;
    }
    ack_payload->result = (uint8_t)AGENT_RESULT_ACCEPT;
    ack_payload->link_session_id = session;
    ack_payload->bond_generation = rx_pair_bond_generation(link->pair);

    /* §4.2/§4.3：新业务会话的可靠序号空间从 0 起算，编码 ACK 时消费为 1。
     * 重置必须在 encode_link_ack() 之前，避免沿用上一会话接近耗尽的余量。 */
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;

    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 28u];
    size_t packet_size = 0u;
    if (!encode_link_ack(link, header, ack_payload, true, packet, sizeof(packet),
                         &packet_size)) {
        link->stats.dropped_packets++;
        return RX_LINK_RX_DROPPED;
    }

    /* I9：S5B + resp_ctx 落盘成功之前，绝不调用 esp_now_send。 */
    tx_resp_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.link_session_id = session;
    ctx.sequence = header->sequence;      /* 本请求的 sequence，重发时 ack 回显 */
    ctx.gen = ack_payload->bond_generation;
    ctx.result = (uint8_t)AGENT_RESULT_ACCEPT;
    ctx.tx_nonce = request->tx_nonce;
    op_count = 0u;
    if (!rx_pair_pvl_arm_resp(link->pair, &ctx, ops, &op_count) || op_count == 0u ||
        !link->port.on_pair_ops(link->port.user, ops, op_count)) {
        link->stats.dropped_packets++;
        link->last_error = AGENT_AIR_ERR_NVS_FAIL;
        return RX_LINK_RX_DROPPED;
    }

    /* ---- 链路生效：新 session 启用、peer 指向 TX ---- */
    bool air_capable = (request->capability_bitmap & AGENT_CAP_AIR_MOUSE_EPOCH_V1) != 0u;
    begin_link_session(link, session, air_capable);
    memcpy(link->peer_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->have_peer_mac = true;
    link->link_session_id = session;
    link->link_ready = true;
    link->link_loss_latched = false;
    link->last_heartbeat_sent_ms = link->now_ms;
    link->last_tx_packet_ms = link->now_ms;
    link->last_audio_ms = link->now_ms;
    link->last_error = AGENT_AIR_ERR_NONE;
    link->txn.valid = true;
    memcpy(link->txn.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->txn.tx_nonce = request->tx_nonce;
    link->txn.link_session_id = session;
    link->txn.started_ms = link->now_ms;

    /* ---- 动作 B：发送（S5B 已落盘） ----
     * 登记本次实际 LINK_ACK 的 MAC/sequence；动作 D 只由匹配的完成事件驱动。 */
    link->pvl_ack_inflight = true;
    memcpy(link->pvl_ack_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->pvl_ack_sequence = link->reliable_sequence;
    link->stats.link_ack_sent++;
    bool sent = send_to_mac(link, src_mac, packet, packet_size, true);

    if (sent) {
        /* ---- 动作 C：成功入队 → S6 落盘 + 登记两把去重键（同一次写入） ---- */
        dedup_store(link, src_mac, AGENT_MSG_LINK_REQUEST, 0u, request->tx_nonce,
                    header->sequence, packet, packet_size, link->now_ms);
        op_count = 0u;
        if (rx_pair_pvl_note_enqueued(link->pair, ops, &op_count) && op_count > 0u) {
            (void)link->port.on_pair_ops(link->port.user, ops, op_count);
        }
        /* 不在入队后直接到 S7；rx_link_note_send_done() 等待匹配的真实事件。 */
    } else {
        link->pvl_ack_inflight = false;
    }
    rx_link_request_status(link);
    return sent ? RX_LINK_RX_ACCEPTED : RX_LINK_RX_DROPPED;
}

/*
 * V1.8 §6.9.1.9 SGL：命中四条件后按动作 2 的 2×2 四组合矩阵处理。
 * SGL 幂等、**无 Bond NVS 副作用**、不重启 T_VERIFY_UNCONFIRMED、
 * 不置 bond_verified（唯一置位点仍是 R12）。
 */
static rx_link_rx_result_t handle_sgl_request(rx_link_t *link,
                                              const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                              const agent_packet_header_t *header,
                                              const agent_link_request_payload_t *request,
                                              agent_link_ack_payload_t *ack_payload)
{
    /* 组合矩阵第一维：tx_nonce 是否相同（同一 transaction 的重复请求）。 */
    bool same_nonce = link->txn.valid && link->txn.tx_nonce == request->tx_nonce &&
                      memcmp(link->txn.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE) == 0 &&
                      (link->now_ms - link->txn.started_ms) <= RX_LINK_TXN_CACHE_MS;
    /* 第二维：本地业务 session 是否仍有效。 */
    bool session_valid = link->link_ready && link->link_session_id != 0u;

    bool reuse_session = same_nonce && session_valid;
    uint32_t session;
    if (reuse_session) {
        /* 组合 1：沿用已生成的业务 session，逐字节回放缓存响应。 */
        session = link->txn.link_session_id;
        rx_link_dedup_entry_t *cached =
            dedup_find(link, src_mac, AGENT_MSG_LINK_REQUEST, 0u, request->tx_nonce,
                       header->sequence, link->now_ms);
        if (cached != NULL) {
            link->stats.dup_replay_count++;
            if (send_to_mac(link, src_mac, cached->packet, cached->packet_size, true)) {
                return RX_LINK_RX_REPLAYED;
            }
            return RX_LINK_RX_DROPPED;
        }
    } else {
        /* 组合 2/3/4：生成新业务 session。组合 3（不同 nonce + 仍有效）额外
         * 作废旧 session——RX 只维护一个当前生效 session，生成新值即取代旧值。 */
        session = link->link_session_id + 1u;
        if (session == 0u) {
            session = 1u;
        }
    }

    ack_payload->result = (uint8_t)AGENT_RESULT_ACCEPT;
    ack_payload->link_session_id = session;
    ack_payload->bond_generation = rx_pair_bond_generation(link->pair);

    /* 只有组合 2/3/4 才生成新 session：新会话生效前重置序号空间，
     * 编码 ACK 即消费可靠序号 1。组合 1 沿用旧 session，可靠序号必须续用。 */
    if (!reuse_session) {
        link->reliable_sequence = 0u;
        link->realtime_sequence = 0u;
    }

    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 28u];
    size_t packet_size = 0u;
    if (!encode_link_ack(link, header, ack_payload, true, packet, sizeof(packet),
                         &packet_size)) {
        link->stats.dropped_packets++;
        return RX_LINK_RX_DROPPED;
    }

    /* SGL 动作 1：确保 peer 为 PEER_ACTIVE（LMK 不变）。纯 C 模块不持有 peer
     * 配置本体；若仍为 PEER_CANDIDATE，glue 依据 rx_pair_peer_target() 切到
     * active 记录，此处只需保证链路身份指向 active 世代。 */
    bool air_capable = (request->capability_bitmap & AGENT_CAP_AIR_MOUSE_EPOCH_V1) != 0u;
    begin_link_session(link, session, air_capable);
    memcpy(link->peer_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->have_peer_mac = true;
    link->link_session_id = session;
    link->link_ready = true;
    link->link_loss_latched = false;
    link->last_heartbeat_sent_ms = link->now_ms;
    link->last_tx_packet_ms = link->now_ms;
    link->last_error = AGENT_AIR_ERR_NONE;
    link->txn.valid = true;
    memcpy(link->txn.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->txn.tx_nonce = request->tx_nonce;
    link->txn.link_session_id = session;
    link->txn.started_ms = link->now_ms;

    link->stats.link_ack_sent++;
    bool sent = send_to_mac(link, src_mac, packet, packet_size, true);
    if (sent) {
        /* 动作 4：登记两把去重键 + 缓存 TTL 自本次响应延长 5 s。 */
        dedup_store(link, src_mac, AGENT_MSG_LINK_REQUEST, 0u, request->tx_nonce,
                    header->sequence, packet, packet_size, link->now_ms);
        /* SGL 禁止项：不写 Bond journal、不关窗、不重启 T_VERIFY、不置 bond_verified。 */
    }
    rx_link_request_status(link);
    return sent ? RX_LINK_RX_ACCEPTED : RX_LINK_RX_DROPPED;
}

static rx_link_rx_result_t handle_link_request(rx_link_t *link,
                                               const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                               const agent_packet_header_t *header,
                                               const agent_payload_view_t *payload)
{
    agent_link_request_payload_t request;
    if (agent_protocol_decode_link_request(payload->data, payload->length, &request) !=
        AGENT_PROTOCOL_OK) {
        link->stats.decode_error++;
        return RX_LINK_RX_DECODE_ERROR;
    }
    link->stats.link_request_count++;

    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 28u];
    size_t packet_size = 0;
    agent_link_ack_payload_t ack_payload;
    fill_link_ack_common(link, &request, &ack_payload);

    /* §4.3：首次建链公共头 session=0；重连时公共头 session 必须等于负载
     * link_session_id，不等即回 link_ack(BAD_STATE)（两个 session 都为 0），
     * 绝不改发统一 ack。 */
    if (header->session != 0u && header->session != request.link_session_id) {
        ack_payload.result = AGENT_RESULT_BAD_STATE;
        ack_payload.link_session_id = 0u;
        /* §4.3：非 ACCEPT 时 link_ack 的可靠序号空间续用、不得为 0。 */
        build_link_ack(link, src_mac, header, &request, &ack_payload, false, packet,
                       sizeof(packet), &packet_size);
        link->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
        link->stats.session_mismatch++;
        rx_link_request_status(link);
        return RX_LINK_RX_REJECTED;
    }

    /* ------------------------------------------------------------------
     * V1.8 §6.8 S2 ②b PVL → ②c SGL 分流（仅在 session==0 时判定）。
     * 两个分支都在通用 session 校验之前；任一条命中即直接返回。
     * 条件②（候选 LMK 解密成功 / peer∈{CANDIDATE,ACTIVE}）由入口的
     * encrypted 门禁保证；tx_nonce 不参与识别（V1.7 正式定义）。
     * ------------------------------------------------------------------ */
    if (request.link_session_id == 0u && link->pair != NULL) {
        /* ②b PVL：存在 role=PENDING 候选 + 来源 MAC + gen_candidate 三者匹配。
         * 条件①的实现等价于「RX 尚未接受 pair_confirm」。 */
        if (rx_pair_pvl_match(link->pair, src_mac, request.bond_generation)) {
            return handle_pvl_request(link, src_mac, header, &request, &ack_payload);
        }
        /* ②c SGL：PENDING 已不存在、active 世代与请求匹配。
         * 覆盖 SGL-a~e（ACK 丢失 / 缓存过期 / 换 nonce / 重启 / 休眠唤醒）。 */
        if (rx_pair_sgl_match(link->pair, src_mac, request.bond_generation)) {
            return handle_sgl_request(link, src_mac, header, &request, &ack_payload);
        }
    }

    /* 通用路径（非零 session 重连 / 普通首次建链）：源 MAC 必须是已绑定对端。
     * 这条门禁从收包入口下移到这里，PVL/SGL 分支已在上面先行返回。 */
    if (!peer_mac_matches(link, src_mac)) {
        link->stats.not_bonded++;
        link->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        return RX_LINK_RX_NOT_BONDED;
    }

    /* 两把去重键之一：transaction 键 (rx_mac, tx_nonce)。
     * 命中即复用同一 link_session_id，只用新的公共头 sequence/ack 重建响应。 */
    bool txn_hit = link->txn.valid && link->txn.tx_nonce == request.tx_nonce &&
                   memcmp(link->txn.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE) == 0 &&
                   (link->now_ms - link->txn.started_ms) <= RX_LINK_TXN_CACHE_MS;

    /* 能力/版本/音频格式校验 */
    bool version_ok = (request.protocol_version == AGENT_PROTOCOL_VERSION);
    bool caps_ok = ((request.capability_bitmap & AGENT_CAP_KNOWN_MASK) ==
                    request.capability_bitmap);
    bool audio_ok = (request.audio_format == link->config.audio_format);
    if (!version_ok || !caps_ok || !audio_ok) {
        ack_payload.result = AGENT_RESULT_BAD_STATE;
        ack_payload.link_session_id = 0u;
        build_link_ack(link, src_mac, header, &request, &ack_payload, false, packet,
                       sizeof(packet), &packet_size);
        link->last_error = version_ok ? AGENT_AIR_ERR_PROTOCOL_VALUE
                                      : AGENT_AIR_ERR_PROTOCOL_VERSION;
        rx_link_request_status(link);
        return RX_LINK_RX_REJECTED;
    }

    if (!link->usb_configured || !link->hid_ready) {
        ack_payload.result = AGENT_RESULT_USB_NOT_READY;
        ack_payload.link_session_id = 0u;
        build_link_ack(link, src_mac, header, &request, &ack_payload, false, packet,
                       sizeof(packet), &packet_size);
        link->last_error = AGENT_AIR_ERR_USB_NOT_READY;
        rx_link_request_status(link);
        return RX_LINK_RX_REJECTED;
    }

    uint32_t new_session;
    if (txn_hit) {
        new_session = link->txn.link_session_id;
        link->stats.dup_replay_count++;
    } else {
        /* 生成新的非零 link_session_id。 */
        new_session = link->link_session_id + 1u;
        if (new_session == 0u) {
            new_session = 1u;
        }
    }

    ack_payload.result = AGENT_RESULT_ACCEPT;
    ack_payload.link_session_id = new_session;

    /* §4.3：link_ack(ACCEPT) 的可靠序号空间在新会话上从 1 重新计数。 */
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;

    bool air_capable = (request.capability_bitmap & AGENT_CAP_AIR_MOUSE_EPOCH_V1) != 0u;
    begin_link_session(link, new_session, air_capable);
    memcpy(link->peer_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->have_peer_mac = true;
    link->link_session_id = new_session;
    link->link_ready = true;
    link->link_loss_latched = false;
    link->last_heartbeat_sent_ms = link->now_ms;
    link->last_tx_packet_ms = link->now_ms;
    link->last_audio_ms = link->now_ms;
    link->last_error = AGENT_AIR_ERR_NONE;

    if (!txn_hit) {
        link->txn.valid = true;
        memcpy(link->txn.mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
        link->txn.tx_nonce = request.tx_nonce;
        link->txn.link_session_id = new_session;
        link->txn.started_ms = link->now_ms;
    }

    /* R12 不在这里置位：link_ack(ACCEPT) 只是「RX 已发出响应」，协议要求
     * 之后**再收到**首个携带该业务 session 的合法 TX 包才算验证成功。
     * 置位点已下移到 rx_link_handle_packet() 的业务包门禁之后。 */
    bool sent = build_link_ack(link, src_mac, header, &request, &ack_payload, true, packet,
                               sizeof(packet), &packet_size);
    rx_link_request_status(link);
    return sent ? RX_LINK_RX_ACCEPTED : RX_LINK_RX_DROPPED;
}

/* ------------------------------------------------------------- pair 家族转发 */

static bool link_time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void pair_response_stop_tracking(rx_link_t *link)
{
    link->pair_response_tracking = false;
    link->pair_response_inflight = false;
    link->pair_response_retry_pending = false;
    link->pair_response_sequence = 0u;
    link->pair_response_deadline_ms = 0u;
    link->pair_response_retries = 0u;
    memset(link->pair_response_mac, 0, sizeof(link->pair_response_mac));
}

/* 初次发送与 R7 retry 都读取同一份逐字节缓存；retry 不得重新编码或换 sequence。 */
static bool pair_response_send_cached(rx_link_t *link, uint32_t now_ms, bool retry)
{
    rx_pair_t *pair = link->pair;
    if (pair == NULL || !pair->resp_cache.valid ||
        pair->resp_cache.sequence != link->pair_response_sequence ||
        pair->peer_state != RX_PAIR_PEER_PLAIN ||
        pair->candidate_cleanup_pending) {
        return false;
    }
    if (retry) {
        if (link->pair_response_retries >= RX_PAIR_RESPONSE_MAX_RETRIES) {
            return false;
        }
        link->pair_response_retries++;
    }
    bool sent = send_to_mac(link, link->pair_response_mac,
                            pair->resp_cache.packet, pair->resp_cache.packet_size, false);
    link->pair_response_inflight = sent;
    link->pair_response_retry_pending = !sent;
    link->pair_response_deadline_ms = sent
                                          ? now_ms + RX_PAIR_RESPONSE_RETRY_MS
                                          : now_ms;
    return sent;
}

static rx_link_rx_result_t handle_pair_request(rx_link_t *link,
                                               const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                               const agent_packet_header_t *header,
                                               const agent_payload_view_t *payload,
                                               bool encrypted)
{
    /* §4.3：pair_request 是未加密单播；收到加密的 pair_request 属协议错误。 */
    if (encrypted) {
        link->stats.decode_error++;
        return RX_LINK_RX_DECODE_ERROR;
    }
    if (link->pair == NULL) {
        return RX_LINK_RX_IGNORED;
    }
    agent_pair_request_payload_t request;
    if (agent_protocol_decode_pair_request(payload->data, payload->length, &request) !=
        AGENT_PROTOCOL_OK) {
        link->stats.decode_error++;
        return RX_LINK_RX_DECODE_ERROR;
    }

    /* 同一时刻只允许一个 ACCEPT 响应在途。重复请求由 R7 的 100 ms 定时器
     * 驱动同 sequence 重发，不能在这里覆盖 resp_cache 或发送完成关联。 */
    if (link->pair_response_tracking) {
        return RX_LINK_RX_IGNORED;
    }

    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    bool send = rx_pair_handle_pair_request(link->pair, src_mac, header, &request,
                                            packet, sizeof(packet), &size, ops,
                                            &op_count);
    /* R4：新事务的 PENDING 必须先落盘；该计划不含任何 Peer 操作。 */
    if (op_count > 0u) {
        bool persisted = link->port.on_pair_ops != NULL &&
                         link->port.on_pair_ops(link->port.user, ops, op_count);
        if (!persisted) {
            link->stats.dropped_packets++;
            return RX_LINK_RX_REJECTED;
        }
    }
    if (!send) {
        return RX_LINK_RX_REJECTED;
    }

    agent_packet_header_t response_header;
    agent_payload_view_t response_view;
    agent_pair_response_payload_t response;
    if (agent_protocol_decode(packet, size, &response_header, &response_view) !=
            AGENT_PROTOCOL_OK ||
        agent_protocol_decode_pair_response(response_view.data, response_view.length,
                                            &response) != AGENT_PROTOCOL_OK) {
        link->stats.dropped_packets++;
        return RX_LINK_RX_DROPPED;
    }

    if (response.result != (uint8_t)AGENT_RESULT_ACCEPT) {
        /* 非 ACCEPT 的合法明文拒绝响应不建立候选，也不进入 R7 跟踪。 */
        if (!send_to_mac(link, src_mac, packet, size, false)) {
            return RX_LINK_RX_DROPPED;
        }
        return RX_LINK_RX_REJECTED;
    }

    /* R5：ACCEPT 发送前必须显式确认 PEER_PLAIN。禁止发送 glue 隐式加 Peer
     * 或在候选态切回明文；失败时由核心状态机请求统一候选清理。 */
    op_count = 0u;
    if (!rx_pair_prepare_plain_peer(link->pair, ops, &op_count) ||
        (op_count > 0u &&
         (link->port.on_pair_ops == NULL ||
          !link->port.on_pair_ops(link->port.user, ops, op_count)))) {
        link->stats.dropped_packets++;
        return RX_LINK_RX_REJECTED;
    }

    pair_response_stop_tracking(link);
    link->pair_response_tracking = true;
    memcpy(link->pair_response_mac, src_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->pair_response_sequence = response_header.sequence;

    /* R6：先登记关联，再发送缓存包体。立即入队失败也保留跟踪，由 tick 在
     * 剩余 retry 预算内重试；成功完成事件才允许进入 R7。 */
    bool sent = pair_response_send_cached(link, link->now_ms, false);
    rx_link_request_status(link);
    return sent ? RX_LINK_RX_ACCEPTED : RX_LINK_RX_DROPPED;
}

static rx_link_rx_result_t handle_pair_confirm(rx_link_t *link,
                                               const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                               const agent_packet_header_t *header,
                                               const agent_payload_view_t *payload,
                                               bool encrypted)
{
    /* §4.3 补充规则 3：pair_confirm 是配对流程中第一个加密包。 */
    if (!encrypted || link->pair == NULL) {
        link->stats.decode_error++;
        return RX_LINK_RX_DECODE_ERROR;
    }
    agent_pair_confirm_payload_t confirm;
    if (agent_protocol_decode_pair_confirm(payload->data, payload->length, &confirm) !=
        AGENT_PROTOCOL_OK) {
        link->stats.decode_error++;
        return RX_LINK_RX_DECODE_ERROR;
    }
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 12u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    bool send = rx_pair_handle_pair_confirm(link->pair, src_mac, header, &confirm, packet,
                                            sizeof(packet), &size, ops, &op_count);
    /* V1.8 §6.9.1.9 S5B：换钥的 PENDING/ACTIVE 变更同样必须先落盘、回报成功
     * 之后才能发 ACCEPT。旧实现丢弃 on_pair_ops() 的返回值，落盘失败也照发
     * ACCEPT —— TX 认为配对完成，RX 重启后却读不出这条 Bond，双方世代永久错位。
     * 与上面 handle_pair_request() 的口径保持一致：落盘失败就丢响应让 TX 重试。 */
    if (op_count > 0u) {
        bool persisted = false;
        if (link->port.on_pair_ops != NULL) {
            persisted = link->port.on_pair_ops(link->port.user, ops, op_count);
        }
        if (!persisted) {
            link->stats.dropped_packets++;
            return RX_LINK_RX_REJECTED;
        }
    }
    if (!send) {
        return RX_LINK_RX_REJECTED;
    }
    agent_packet_header_t ack_header;
    agent_payload_view_t ack_view;
    agent_ack_payload_t ack;
    if (agent_protocol_decode(packet, size, &ack_header, &ack_view) != AGENT_PROTOCOL_OK ||
        agent_protocol_decode_ack(ack_view.data, ack_view.length, &ack) !=
            AGENT_PROTOCOL_OK) {
        link->stats.dropped_packets++;
        return RX_LINK_RX_DROPPED;
    }
    /* ACCEPT 时候选已提交，ACK 走 active LMK；非 ACCEPT 只表示拒绝响应已处理，
     * 返回语义必须与 pair_request 一致，不能把 BAD_STATE 响应报成 ACCEPTED。 */
    if (!send_to_mac(link, src_mac, packet, size, true)) {
        return RX_LINK_RX_DROPPED;
    }
    if (ack.result == (uint8_t)AGENT_RESULT_ACCEPT && rx_pair_is_bonded(link->pair)) {
        const uint8_t *mac = rx_pair_active_mac(link->pair);
        if (mac != NULL) {
            memcpy(link->peer_mac, mac, AGENT_PROTOCOL_MAC_SIZE);
            link->have_peer_mac = true;
        }
    }
    rx_link_request_status(link);
    return ack.result == (uint8_t)AGENT_RESULT_ACCEPT ? RX_LINK_RX_ACCEPTED
                                                      : RX_LINK_RX_REJECTED;
}

/* --------------------------------------------------------------- 业务命令处理 */

static rx_link_rx_result_t handle_business(rx_link_t *link,
                                           const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                           const agent_packet_header_t *header,
                                           const agent_payload_view_t *payload)
{
    if (link->session == NULL) {
        return RX_LINK_RX_IGNORED;
    }

    rx_session_event_t event;
    fill_event_header(&event, header);
    bool needs_ack = true;
    uint8_t result = AGENT_RESULT_ACCEPT;

    switch (header->message_type) {
    case AGENT_MSG_HEARTBEAT: {
        agent_heartbeat_payload_t beat;
        if (agent_protocol_decode_heartbeat(payload->data, payload->length, &beat) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        /* 心跳只刷新失联定时器并校验会话，不产生 ack（协议 §6.10）。
         * RX 只接受 TX 角色；错误角色和错误负载 session 都不得推进 R12。 */
        if (beat.sender_role != (uint8_t)AGENT_HEARTBEAT_SENDER_TX) {
            link->stats.decode_error++;
            link->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
            return RX_LINK_RX_DECODE_ERROR;
        }
        if (beat.link_session_id != link->link_session_id) {
            link->stats.session_mismatch++;
            link->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
            rx_link_request_status(link);
            return RX_LINK_RX_SESSION_MISMATCH;
        }
        link->stats.heartbeat_received++;
        return RX_LINK_RX_ACCEPTED;
    }

    case AGENT_MSG_AIR_MOTION_CONTROL: {
        agent_air_control_payload_t control;
        if (agent_protocol_decode_air_control(payload->data, payload->length, &control) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        event.type = RX_SESSION_EVENT_AIR_CONTROL;
        event.motion_epoch = control.motion_epoch;
        event.air_mode = control.submode;
        event.control_state = control.state;
        break;
    }

    case AGENT_MSG_MOUSE_CLICK: {
        agent_mouse_click_payload_t click;
        if (agent_protocol_decode_mouse_click(payload->data, payload->length, &click) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        event.type = RX_SESSION_EVENT_MOUSE_CLICK;
        event.button = click.button;
        break;
    }

    case AGENT_MSG_MOUSE_SCROLL: {
        agent_mouse_scroll_payload_t scroll;
        if (agent_protocol_decode_mouse_scroll(payload->data, payload->length, &scroll) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        event.type = RX_SESSION_EVENT_MOUSE_SCROLL;
        event.steps = scroll.steps;
        event.source = scroll.source;
        event.motion_epoch = scroll.motion_epoch;
        break;
    }

    case AGENT_MSG_CONFIRM:
        event.type = RX_SESSION_EVENT_CONFIRM;
        break;

    case AGENT_MSG_CANCEL:
        event.type = RX_SESSION_EVENT_CANCEL;
        break;

    case AGENT_MSG_PTT_START:
    case AGENT_MSG_PTT_STOP: {
        agent_ptt_payload_t ptt;
        if (agent_protocol_decode_ptt(payload->data, payload->length, &ptt) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        event.type = (header->message_type == AGENT_MSG_PTT_START)
                         ? RX_SESSION_EVENT_PTT_START
                         : RX_SESSION_EVENT_PTT_STOP;
        event.stream_id = ptt.stream_id;
        event.target = ptt.target;
        event.reason = ptt.reason;
        break;
    }

    case AGENT_MSG_SET_TARGET_APP: {
        agent_set_target_app_payload_t target;
        if (agent_protocol_decode_set_target_app(payload->data, payload->length, &target) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        if (target.link_session_id != link->link_session_id) {
            result = AGENT_RESULT_BAD_STATE;
            link->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
            break;
        }
        /* 协议 §7.1 的 target 枚举与 rx_hid 的枚举顺序不同，必须显式映射。 */
        rx_hid_target_t hid_target = RX_HID_TARGET_MIC_ONLY;
        if (target.target == AGENT_TARGET_WORKBUDDY) {
            hid_target = RX_HID_TARGET_WORKBUDDY;
        } else if (target.target == AGENT_TARGET_TRAE) {
            hid_target = RX_HID_TARGET_TRAE;
        } else if (target.target != AGENT_TARGET_MIC_ONLY) {
            result = AGENT_RESULT_BAD_STATE;
            link->last_error = AGENT_AIR_ERR_TARGET_MISMATCH;
            break;
        }
        rx_hid_platform_t platform = RX_HID_PLATFORM_WINDOWS;
        if (target.platform == AGENT_PLATFORM_MACOS) {
            platform = RX_HID_PLATFORM_MACOS;
        } else if (target.platform == AGENT_PLATFORM_LINUX) {
            platform = RX_HID_PLATFORM_LINUX;
        } else if (target.platform != AGENT_PLATFORM_WINDOWS) {
            result = AGENT_RESULT_BAD_STATE;
            break;
        }
        if (link->hid != NULL) {
            rx_hid_set_policy(link->hid, hid_target, platform);
        }
        if (link->port.on_target_app != NULL) {
            link->port.on_target_app(link->port.user, hid_target, platform);
        }
        result = AGENT_RESULT_ACCEPT;
        needs_ack = true;
        /* set_target_app 不进入 rx_session 状态机，直接回 ack。 */
        uint8_t packet[RX_LINK_CACHED_RESPONSE_MAX];
        size_t size = 0;
        build_and_send_ack(link, src_mac, header, result, true, packet, sizeof(packet), &size);
        dedup_store(link, src_mac, header->message_type, header->session, 0u,
                    header->sequence, packet, size,
                    link->now_ms);
        return RX_LINK_RX_ACCEPTED;
    }

    case AGENT_MSG_REBIND_REQUEST: {
        agent_rebind_request_payload_t rebind;
        if (agent_protocol_decode_rebind_request(payload->data, payload->length, &rebind) !=
            AGENT_PROTOCOL_OK) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        uint8_t pair_result = AGENT_RESULT_BAD_STATE;
        bool opened = (link->pair != NULL) &&
                      rx_pair_handle_rebind_request(link->pair, src_mac, &rebind, &pair_result);
        result = opened ? AGENT_RESULT_ACCEPT : pair_result;
        if (opened) {
            rx_link_request_status(link);
        }
        uint8_t packet[RX_LINK_CACHED_RESPONSE_MAX];
        size_t size = 0;
        build_and_send_ack(link, src_mac, header, result, true, packet, sizeof(packet), &size);
        dedup_store(link, src_mac, header->message_type, header->session, 0u,
                    header->sequence, packet, size,
                    link->now_ms);
        return RX_LINK_RX_ACCEPTED;
    }

    case AGENT_MSG_OTA_BEGIN:
    case AGENT_MSG_OTA_CHUNK:
    case AGENT_MSG_OTA_END:
    case AGENT_MSG_OTA_ABORT:
    case AGENT_MSG_OTA_MANIFEST_CHUNK:
    case AGENT_MSG_OTA_CHANNEL_PREPARE:
    case AGENT_MSG_OTA_CHANNEL_RESTORE:
    case AGENT_MSG_OTA_STATUS_QUERY:
    case AGENT_MSG_REBOOT_ALLOWED:
        /* RX-OTA（M3）尚未接线：按协议 §4.1.2「非维护态收到 OTA」回 BAD_STATE，
         * 不进入任何 OTA 状态机，也不产生副作用。 */
        result = AGENT_RESULT_BAD_STATE;
        link->last_error = AGENT_AIR_ERR_NONE;
        needs_ack = true;
        {
            uint8_t packet[RX_LINK_CACHED_RESPONSE_MAX];
            size_t size = 0;
            build_and_send_ack(link, src_mac, header, result, true, packet, sizeof(packet),
                               &size);
            dedup_store(link, src_mac, header->message_type, header->session, 0u,
                    header->sequence, packet, size,
                        link->now_ms);
        }
        return RX_LINK_RX_REJECTED;

    default:
        return RX_LINK_RX_IGNORED;
    }

    (void)needs_ack;
    rx_session_decision_t decision = rx_session_handle(link->session, &event);
    if (decision.code == RX_SESSION_ACCEPT) {
        apply_session_actions(link, &event, &decision);
        result = AGENT_RESULT_ACCEPT;
    } else {
        result = session_code_to_result(link, decision.code);
        if (result == AGENT_RESULT_USB_NOT_READY) {
            link->last_error = AGENT_AIR_ERR_USB_NOT_READY;
        } else if (result == AGENT_RESULT_EXPIRED) {
            link->last_error = AGENT_AIR_ERR_SEQUENCE_STALE;
        }
    }

    uint8_t packet[RX_LINK_CACHED_RESPONSE_MAX];
    size_t size = 0;
    build_and_send_ack(link, src_mac, header, result, true, packet, sizeof(packet), &size);
    dedup_store(link, src_mac, header->message_type, header->session, 0u,
                    header->sequence, packet, size,
                link->now_ms);
    rx_link_request_status(link);
    return (result == AGENT_RESULT_ACCEPT) ? RX_LINK_RX_ACCEPTED : RX_LINK_RX_REJECTED;
}

/* ------------------------------------------------------------- 实时数据通路 */

static rx_link_rx_result_t handle_mouse_move(rx_link_t *link,
                                             const agent_packet_header_t *header,
                                             const agent_payload_view_t *payload)
{
    if (link->session == NULL) {
        return RX_LINK_RX_IGNORED;
    }
    agent_mouse_move_payload_t move;
    if (agent_protocol_decode_mouse_move(payload->data, payload->length, &move) !=
        AGENT_PROTOCOL_OK) {
        link->stats.decode_error++;
        return RX_LINK_RX_DECODE_ERROR;
    }
    rx_session_event_t event;
    fill_event_header(&event, header);
    event.type = RX_SESSION_EVENT_MOUSE_MOVE;
    event.dx = move.dx;
    event.dy = move.dy;
    event.source = move.source;
    event.motion_epoch = move.motion_epoch;

    rx_session_decision_t decision = rx_session_handle(link->session, &event);
    if (decision.code != RX_SESSION_ACCEPT) {
        link->stats.dropped_packets++;
        return RX_LINK_RX_DROPPED;
    }
    apply_session_actions(link, &event, &decision);
    return RX_LINK_RX_ACCEPTED;
}

static rx_link_rx_result_t handle_audio(rx_link_t *link,
                                        const agent_packet_header_t *header,
                                        const agent_payload_view_t *payload)
{
    /* §6.12：帧长严格固定 payload_length == 164，公共解码器已按长度表校验。 */
    agent_audio_header_t audio_header;
    if (agent_protocol_decode_audio_header(payload->data, payload->length, &audio_header) !=
        AGENT_PROTOCOL_OK) {
        link->stats.decode_error++;
        link->stats.dropped_packets++;
        return RX_LINK_RX_DECODE_ERROR;
    }
    if (link->session == NULL || !link->session->ptt_active ||
        link->session->ptt_stream != audio_header.stream_id) {
        link->stats.audio_late++;
        link->stats.dropped_packets++;
        return RX_LINK_RX_AUDIO_LATE;
    }
    link->last_audio_ms = link->now_ms;
    if (link->audio == NULL) {
        link->stats.audio_accepted++;
        return RX_LINK_RX_ACCEPTED;
    }
    const int16_t *samples = (const int16_t *)(const void *)(payload->data +
                                                             AGENT_PROTOCOL_AUDIO_HEADER_SIZE);
    rx_audio_push_result_t pushed =
        rx_audio_push(link->audio, audio_header.stream_id, header->sequence, samples,
                      AGENT_PROTOCOL_AUDIO_FRAME_SAMPLES);
    if (pushed == RX_AUDIO_OK) {
        link->stats.audio_accepted++;
        return RX_LINK_RX_ACCEPTED;
    }
    if (pushed == RX_AUDIO_LATE) {
        link->stats.audio_late++;
        return RX_LINK_RX_AUDIO_LATE;
    }
    link->stats.dropped_packets++;
    return RX_LINK_RX_AUDIO_LATE;
}

/* --------------------------------------------------------------- 收包总入口 */

rx_link_rx_result_t rx_link_handle_packet(rx_link_t *link,
                                          const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                          bool encrypted,
                                          const uint8_t *packet,
                                          size_t packet_size,
                                          uint32_t now_ms)
{
    if (link == NULL || src_mac == NULL || packet == NULL) {
        return RX_LINK_RX_DECODE_ERROR;
    }
    link->now_ms = now_ms;
    link->stats.packets_received++;

    agent_packet_header_t header;
    agent_payload_view_t payload;
    /* 校验顺序第 1 步：长度/版本/命令值/flags/固定负载长度/整包长度。 */
    int status = agent_protocol_decode(packet, packet_size, &header, &payload);
    if (status != AGENT_PROTOCOL_OK) {
        link->stats.decode_error++;
        link->stats.dropped_packets++;
        link->last_error = agent_air_error_from_status((agent_protocol_status_t)status);
        rx_link_request_status(link);
        return RX_LINK_RX_DECODE_ERROR;
    }

    /* 任何来自已绑定对端的合法公共头包都刷新 1500 ms 失联定时器
     * （心跳/可靠请求/音频均计），并解除上一次失联边沿锁存。 */
    if (peer_mac_matches(link, src_mac)) {
        link->last_tx_packet_ms = now_ms;
        link->link_loss_latched = false;
    }

    switch (header.message_type) {
    case AGENT_MSG_LINK_REQUEST:
        /* §6.8：link_request 走 LMK 加密单播。
         * V1.8：源 MAC 门禁下移到 handle_link_request —— PVL（前提交候选）与
         * SGL（已提交同代）的 MAC 判据分别是候选/active 记录的 peer_mac，
         * 不能一律要求「已绑定 MAC」，否则 PVL 会被入口 NOT_BONDED 挡掉。 */
        if (!encrypted) {
            link->stats.not_bonded++;
            link->last_error = AGENT_AIR_ERR_BOND_MISSING;
            return RX_LINK_RX_NOT_BONDED;
        }
        if (header.flags != (AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST) ||
            header.sequence == 0u || header.ack != 0u) {
            link->stats.decode_error++;
            return RX_LINK_RX_DECODE_ERROR;
        }
        return handle_link_request(link, src_mac, &header, &payload);

    case AGENT_MSG_PAIR_REQUEST:
        return handle_pair_request(link, src_mac, &header, &payload, encrypted);

    case AGENT_MSG_PAIR_CONFIRM:
        return handle_pair_confirm(link, src_mac, &header, &payload, encrypted);

    case AGENT_MSG_MOUSE_MOVE:
    case AGENT_MSG_AUDIO:
    case AGENT_MSG_HEARTBEAT:
    case AGENT_MSG_AIR_MOTION_CONTROL:
    case AGENT_MSG_MOUSE_CLICK:
    case AGENT_MSG_MOUSE_SCROLL:
    case AGENT_MSG_CONFIRM:
    case AGENT_MSG_CANCEL:
    case AGENT_MSG_PTT_START:
    case AGENT_MSG_PTT_STOP:
    case AGENT_MSG_SET_TARGET_APP:
    case AGENT_MSG_REBIND_REQUEST:
    case AGENT_MSG_OTA_BEGIN:
    case AGENT_MSG_OTA_CHUNK:
    case AGENT_MSG_OTA_END:
    case AGENT_MSG_OTA_ABORT:
    case AGENT_MSG_OTA_MANIFEST_CHUNK:
    case AGENT_MSG_OTA_CHANNEL_PREPARE:
    case AGENT_MSG_OTA_CHANNEL_RESTORE:
    case AGENT_MSG_OTA_STATUS_QUERY:
    case AGENT_MSG_REBOOT_ALLOWED:
        break;

    default:
        /* RX 不接收的 TX 方向命令（link_ack/pair_response/pair_advertise/ack/
         * status/ota_ack/ota_status/ota_channel_switch）：拒绝并计数，不猜测。 */
        link->stats.decode_error++;
        link->stats.dropped_packets++;
        return RX_LINK_RX_IGNORED;
    }

    /* 校验顺序第 2 步：业务包必须来自已绑定 MAC 且处于加密业务链路。 */
    if (!encrypted) {
        link->stats.not_encrypted++;
        link->stats.dropped_packets++;
        link->last_error = AGENT_AIR_ERR_AUTH_FAIL;
        return RX_LINK_RX_NOT_ENCRYPTED;
    }
    if (!peer_mac_matches(link, src_mac)) {
        link->stats.not_bonded++;
        link->stats.dropped_packets++;
        link->last_error = AGENT_AIR_ERR_BOND_MISSING;
        return RX_LINK_RX_NOT_BONDED;
    }

    if (header.message_type == AGENT_MSG_MOUSE_MOVE) {
        /* mouse_move 是实时消息（flags=0），不占用可靠窗口，也不要求已建链之外的
         * 额外门控；会话/epoch 判定交给 rx_session。 */
        if (!link->link_ready || header.session != link->link_session_id) {
            link->stats.session_mismatch++;
            link->stats.dropped_packets++;
            link->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
            return RX_LINK_RX_SESSION_MISMATCH;
        }
        rx_link_rx_result_t rx_result = handle_mouse_move(link, &header, &payload);
        if (rx_result == RX_LINK_RX_ACCEPTED) {
            note_rx_business_verified(link);
        }
        return rx_result;
    }

    if (header.message_type == AGENT_MSG_AUDIO) {
        if (!link->link_ready || header.session != link->link_session_id) {
            link->stats.session_mismatch++;
            link->stats.dropped_packets++;
            link->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
            return RX_LINK_RX_SESSION_MISMATCH;
        }
        rx_link_rx_result_t rx_result = handle_audio(link, &header, &payload);
        if (rx_result == RX_LINK_RX_ACCEPTED) {
            note_rx_business_verified(link);
        }
        return rx_result;
    }

    /* 其余可靠请求：公共头 session 必须非零且等于当前 link_session（协议 §3）。 */
    if (!link->link_ready || header.session == 0u ||
        header.session != link->link_session_id) {
        link->stats.session_mismatch++;
        link->stats.dropped_packets++;
        link->last_error = AGENT_AIR_ERR_SESSION_MISMATCH;
        /* 不回 ack：会话已失配，用 status 快照让 TX 自行重建链路。 */
        rx_link_request_status(link);
        return RX_LINK_RX_SESSION_MISMATCH;
    }
    if (!agent_protocol_is_reliable_message(header.message_type)) {
        rx_link_rx_result_t rx_result = handle_business(link, src_mac, &header, &payload);
        if (rx_result == RX_LINK_RX_ACCEPTED) {
            note_rx_business_verified(link);
        } else {
            link->stats.dropped_packets++;
        }
        return rx_result;
    }

    if (header.flags != (AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST) ||
        header.sequence == 0u || header.ack != 0u) {
        link->stats.decode_error++;
        link->stats.dropped_packets++;
        return RX_LINK_RX_DECODE_ERROR;
    }

    /* 校验顺序第 5 步之前的去重：命中即逐字节回放缓存响应，不产生新 result。 */
    rx_link_dedup_entry_t *hit =
        dedup_find(link, src_mac, header.message_type, header.session, 0u,
                   header.sequence, now_ms);
    if (hit != NULL) {
        link->stats.dup_replay_count++;
        send_to_mac(link, src_mac, hit->packet, hit->packet_size, true);
        return RX_LINK_RX_REPLAYED;
    }

    rx_link_rx_result_t rx_result = handle_business(link, src_mac, &header, &payload);
    if (rx_result == RX_LINK_RX_ACCEPTED) {
        note_rx_business_verified(link);
    }
    return rx_result;
}

/* ------------------------------------------------------------------- 定时器 */

/*
 * 本地安全强制停止（协议 §4.1.3）：释放全部鼠标按键、停止音频、关闭空中代次、
 * **不发空中 ptt_stop**，只通过本地 status 通知 TX。session 保留不回滚。
 */
static void do_force_stop(rx_link_t *link, rx_session_safety_reason_t reason)
{
    link->stats.force_stop_count++;
    /* last_error 只能取 agent_air_error_t 的值；OTA/USB/USER 触发的停止不改写它。 */
    if (reason == RX_SAFETY_WATCHDOG) {
        link->last_error = AGENT_AIR_ERR_PTT_WATCHDOG;
    } else if (reason == RX_SAFETY_LINK_LOST) {
        link->last_error = AGENT_AIR_ERR_LINK_LOSS;
    }
    if (link->session != NULL) {
        rx_session_force_stop(link->session, (uint32_t)reason);
    }
    if (link->hid != NULL) {
        rx_hid_force_stop(link->hid);
    }
    if (link->audio != NULL) {
        rx_audio_stop(link->audio);
    }
    if (link->port.on_ptt_changed != NULL) {
        link->port.on_ptt_changed(link->port.user, false, 0u);
    }
    if (link->port.on_force_stop != NULL) {
        link->port.on_force_stop(link->port.user, reason);
    }
    rx_link_request_status(link);
}

/* J4 已提交后，旧 active Bond 对应的全部易失业务上下文同时失效。
 * 不能只删除 ESP-NOW peer 而保留 have_peer_mac/session，否则周期包会继续发往
 * 已不存在的 peer；旧 transaction/dedup 也不得泄漏到下一次配对。 */
static void invalidate_bond_link(rx_link_t *link)
{
    bool had_session = link->link_ready || link->link_session_id != 0u ||
                       (link->session != NULL && link->session->link_valid);
    if (had_session) {
        do_force_stop(link, RX_SAFETY_ERROR);
    }

    pair_response_stop_tracking(link);
    link->link_ready = false;
    link->link_session_id = 0u;
    memset(link->peer_mac, 0, sizeof(link->peer_mac));
    link->have_peer_mac = false;
    link->link_loss_latched = false;
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;
    memset(&link->txn, 0, sizeof(link->txn));
    memset(link->dedup, 0, sizeof(link->dedup));
    link->dedup_next = 0u;
    link->last_tx_packet_ms = 0u;
    link->last_audio_ms = 0u;
    link->last_status_ms = 0u;
    link->last_heartbeat_sent_ms = 0u;
    link->status_timer_valid = false;
    link->status_pending = false;
    link->pvl_ack_inflight = false;
    memset(link->pvl_ack_mac, 0, sizeof(link->pvl_ack_mac));
    link->pvl_ack_sequence = 0u;
    if (link->session != NULL) {
        rx_session_init(link->session);
    }
    link->last_state_bitmap = compute_state_bitmap(link);
}

rx_link_tick_result_t rx_link_tick(rx_link_t *link, uint32_t now_ms)
{
    rx_link_tick_result_t result;
    memset(&result, 0, sizeof(result));
    if (link == NULL) {
        return result;
    }
    link->now_ms = now_ms;

    /* R7：失败回调或 100 ms 无成功回调时，逐字节重发同一缓存响应。
     * 初次发送不计 retry；三次实际 retry 都未完成才进入统一候选清理。 */
    if (link->pair_response_tracking &&
        (link->pair_response_inflight || link->pair_response_retry_pending) &&
        link_time_reached(now_ms, link->pair_response_deadline_ms)) {
        /* 在途发送超时也属于“100 ms 无成功回调”；先结束本次在途状态，
         * 再消耗一次 retry 预算。旧条件只检查 retry_pending，会永远卡住。 */
        link->pair_response_inflight = false;
        link->pair_response_retry_pending = true;
        if (link->pair_response_retries >= RX_PAIR_RESPONSE_MAX_RETRIES) {
            pair_response_stop_tracking(link);
            rx_pair_request_candidate_cleanup(link->pair);
        } else {
            uint8_t retries_before = link->pair_response_retries;
            bool sent = pair_response_send_cached(link, now_ms, true);
            if (!sent && (link->pair_response_retries == retries_before ||
                          link->pair_response_retries >= RX_PAIR_RESPONSE_MAX_RETRIES)) {
                /* 缓存/Peer 已失效，或最后一次 retry 入队失败：不再空转。 */
                pair_response_stop_tracking(link);
                rx_pair_request_candidate_cleanup(link->pair);
            }
        }
    }

    /* 配对窗口与广播由 rx_pair 推进；pair_advertise 走未加密广播。 */
    if (link->pair != NULL) {
        rx_pair_tick_result_t pair_tick = rx_pair_tick(link->pair);
        if (pair_tick.window_closed) {
            rx_link_request_status(link);
        }
        /* R7 耗尽 / R10 到期 / R5、R7、R8、J0 失败统一走候选清理。
         * 清理计划自身已包含 journal 清零，故本轮不再让 J3/J4/flush 覆盖 plan_kind。 */
        if (pair_tick.candidate_cleanup_due) {
            pair_response_stop_tracking(link);
            link->pvl_ack_inflight = false;
            if (link->port.on_pair_ops != NULL) {
                rx_pair_op_t cleanup_ops[RX_PAIR_MAX_OPS];
                size_t cleanup_op_count = 0u;
                if (rx_pair_candidate_cleanup_ops(link->pair, cleanup_ops,
                                                  &cleanup_op_count) &&
                    cleanup_op_count > 0u) {
                    (void)link->port.on_pair_ops(link->port.user, cleanup_ops,
                                                 cleanup_op_count);
                }
            }
        } else if (link->port.on_pair_ops != NULL) {
            /* 方案 B：明文响应窗口到期 → 切 PEER_CANDIDATE（DEL+ADD 候选 LMK）。 */
            if (pair_tick.candidate_install_due) {
                rx_pair_op_t install_ops[RX_PAIR_MAX_OPS];
                size_t install_op_count = 0u;
                if (rx_pair_install_candidate(link->pair, now_ms, install_ops,
                                              &install_op_count) &&
                    install_op_count > 0u) {
                    if (!link->port.on_pair_ops(link->port.user, install_ops,
                                                install_op_count)) {
                        rx_pair_request_candidate_cleanup(link->pair);
                    }
                }
            }
            /* 已绑定换绑窗口：CDC PAIR 开窗时若旧链路已离线，不会再有加密
             * REBIND_REQUEST 可等，直接准备 PEER_PLAIN 接收明文 pair_request。
             * 在线 rebind_request 的窗口由 rx_pair_handle_rebind_request()
             * 在 ACK 延迟后 arm，避免把仍在途的加密 ACK 打断。 */
            {
                rx_pair_op_t window_ops[RX_PAIR_MAX_OPS];
                size_t window_op_count = 0u;
                if (rx_pair_window_is_open(link->pair) && !link->link_ready) {
                    rx_pair_arm_window_plain_peer(link->pair, now_ms, 0u);
                }
                if (rx_pair_window_plain_peer_ops(link->pair, now_ms, window_ops,
                                                  &window_op_count) &&
                    window_op_count > 0u) {
                    (void)link->port.on_pair_ops(link->port.user, window_ops,
                                                 window_op_count);
                } else if (rx_pair_restore_active_peer_ops(link->pair, window_ops,
                                                           &window_op_count) &&
                           window_op_count > 0u) {
                    (void)link->port.on_pair_ops(link->port.user, window_ops,
                                                 window_op_count);
                }
            }
            /* 每轮只结算一个计划，避免后一个计划覆盖前一个 plan_kind。
             * 顺序：R11 回滚（backup_gen != 0 → J2；== 0 → J4）→ R12 active
             * 角色写回 → J3 → journal 清零。角色尚未持久化时先保留备份；
             * 角色写回成功后，下一轮才允许 J3。 */
            rx_pair_op_t bond_ops[RX_PAIR_MAX_OPS];
            size_t bond_op_count = 0u;
            bool planned = false;
            if (pair_tick.verify_expired) {
                /* 提交后判据一律用 backup_gen（I6/I8）：有旧备份走 J2 回滚旧代，
                 * 无备份走 J4 丢弃未验证 active，二者唯一二选一、不得回退。 */
                if (link->pair->backup.valid) {
                    planned = rx_pair_rollback_swap(link->pair, bond_ops,
                                                    &bond_op_count);
                } else {
                    planned = rx_pair_discard_active(link->pair, bond_ops,
                                                     &bond_op_count);
                }
            } else if (pair_tick.active_role_flush_due) {
                planned = rx_pair_active_role_flush_ops(link->pair, bond_ops,
                                                        &bond_op_count);
            } else if (pair_tick.purge_backup_due) {
                planned = rx_pair_purge_backup(link->pair, bond_ops, &bond_op_count);
            } else if (pair_tick.journal_flush_due) {
                planned = rx_pair_journal_flush_ops(link->pair, bond_ops, &bond_op_count);
            }
            if (planned && bond_op_count > 0u &&
                link->port.on_pair_ops(link->port.user, bond_ops, bond_op_count) &&
                pair_tick.verify_expired) {
                /* R11 回滚（J2 回滚旧代 / J4 丢弃未验证 active）提交后，旧会话
                 * 对应的易失业务上下文一律失效：J4 回未绑定态；J2 回 PAIR_CLOSED
                 * 并等 TX 用旧代 LMK 重新建链，不得沿用新代建立的 session。 */
                invalidate_bond_link(link);
                result.link_session_reset = true;
            }
        }
        if (pair_tick.send_advertise) {
            result.advertise_requested = true;
            if (link->port.send_broadcast == NULL) {
                link->stats.send_fail++;
                result.advertise_send_failed = true;
            } else {
                agent_pair_advertise_payload_t advertise;
                memset(&advertise, 0, sizeof(advertise));
                /* pair_advertise 广播的是 RX **自身** MAC，不是已绑定对端 MAC。 */
                memcpy(advertise.device_mac, link->config.self_mac, AGENT_PROTOCOL_MAC_SIZE);
                advertise.protocol_version = AGENT_PROTOCOL_VERSION;
                advertise.capability_bitmap = link->config.capability_bitmap;
                advertise.firmware_version = link->config.firmware_version;

                agent_packet_header_t header;
                memset(&header, 0, sizeof(header));
                header.version = AGENT_PROTOCOL_VERSION;
                header.message_type = AGENT_MSG_PAIR_ADVERTISE;
                /* §4.3：pair_advertise 未加密广播，session=0、flags=0、ack=0，
                 * sequence 用 RX 广播序号（rx_pair 每次开窗重置为 1 并自行递增）。 */
                header.flags = 0;
                header.session = 0;
                header.sequence = (link->pair->advertise_sequence != 0u)
                                      ? link->pair->advertise_sequence
                                      : 1u;
                header.ack = 0;
                header.payload_length = 16u;

                uint8_t advertise_bytes[16];
                uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 16u];
                size_t size = 0;
                int payload_rc = agent_protocol_encode_pair_advertise(
                    &advertise, advertise_bytes);
                int packet_rc = AGENT_PROTOCOL_ERR_ARG;
                if (payload_rc == AGENT_PROTOCOL_OK) {
                    packet_rc = agent_protocol_encode(&header, advertise_bytes, packet,
                                                      sizeof(packet), &size);
                }
                if (payload_rc != AGENT_PROTOCOL_OK || packet_rc != AGENT_PROTOCOL_OK) {
                    link->stats.send_fail++;
                    link->stats.dropped_packets++;
                    result.advertise_encode_failed = true;
                } else if (link->port.send_broadcast(link->port.user, packet, size)) {
                    link->stats.packets_sent++;
                    link->last_advertise_ms = now_ms;
                    result.advertise_sent = true;
                } else {
                    link->stats.send_fail++;
                    result.advertise_send_failed = true;
                }
            }
        }
    }

    /* PTT 音频看门狗 800 ms：本地停止，不发空中 ptt_stop（协议 §4.1.3/§6.11）。 */
    if (link->session != NULL && link->session->ptt_active &&
        (now_ms - link->last_audio_ms) > RX_LINK_PTT_WATCHDOG_MS) {
        link->stats.ptt_watchdog_fires++;
        do_force_stop(link, RX_SAFETY_WATCHDOG);
        result.ptt_watchdog_fired = true;
    }

    /* 链路失联 1500 ms：force_stop_all(LINK_LOSS)，但 session 不回滚（协议 §6.8 第 7 条）。
     * session 保留是刻意的：回滚会让已采用新 session 的 TX 永久失配。 */
    if (link->link_ready && !link->link_loss_latched &&
        (now_ms - link->last_tx_packet_ms) > RX_LINK_LOSS_MS) {
        /* 只在失联边沿执行一次安全动作；收到绑定对端新包后才允许再次触发。 */
        link->link_loss_latched = true;
        link->stats.link_loss_fires++;
        do_force_stop(link, RX_SAFETY_LINK_LOST);
        result.link_lost = true;
    }

    /* RX 自身 heartbeat：1000 ms 周期。失联锁存后停止发送，避免误导 TX。 */
    if (rx_link_is_online(link) &&
        (now_ms - link->last_heartbeat_sent_ms) >= RX_LINK_RX_HEARTBEAT_PERIOD_MS) {
        result.heartbeat_sent = send_heartbeat_now(link, now_ms);
    }

    /* status：1000 ms 周期 + 被节流抑制的 pending 快照。 */
    uint32_t bitmap = compute_state_bitmap(link);
    bool bitmap_changed = (bitmap != link->last_state_bitmap);
    bool period_due = (now_ms - link->last_status_ms) >= RX_LINK_STATUS_PERIOD_MS;
    bool throttle_open = (now_ms - link->last_status_ms) >= RX_LINK_STATUS_THROTTLE_MS;
    if (current_bond_peer_matches(link) && throttle_open &&
        (period_due || (link->status_pending && bitmap_changed) || bitmap_changed)) {
        if (send_status_now(link, now_ms)) {
            result.status_sent = true;
        }
    }

    return result;
}

/* ------------------------------------------------------------------- 生命周期 */

void rx_link_init(rx_link_t *link, const rx_link_config_t *config, const rx_link_port_t *port)
{
    if (link == NULL) {
        return;
    }
    memset(link, 0, sizeof(*link));
    if (config != NULL) {
        link->config = *config;
    }
    if (port != NULL) {
        link->port = *port;
    }
    if (link->config.audio_format == 0u) {
        link->config.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    }
    if (link->config.capability_bitmap == 0u) {
        link->config.capability_bitmap = AGENT_CAP_UNIFIED_ACK_V1 | AGENT_CAP_AUDIO_PCM_16K_5MS |
                                         AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_STATUS_V1;
    }
    link->last_state_bitmap = compute_state_bitmap(link);
}

void rx_link_attach(rx_link_t *link,
                    rx_session_t *session,
                    rx_hid_t *hid,
                    rx_audio_t *audio,
                    rx_pair_t *pair)
{
    if (link == NULL) {
        return;
    }
    link->session = session;
    link->hid = hid;
    link->audio = audio;
    link->pair = pair;
}

/*
 * V1.8 §6.9.1.6 行 5：J0 停在 S5B/S6/S7 时，易失业务 session 已随掉电丢失，
 * 唯一恢复来源是 journal.resp_ctx。S5B/S6 还要幂等重发一次已构造过的
 * link_ack(ACCEPT)，S7 不再重发；三种情况都不得重写 Bond 槽位/NVS。
 */
static void rx_link_apply_j0_recovery(rx_link_t *link)
{
    rx_pair_t *pair = link->pair;
    if (pair->recovery_row != 5u) {
        return;
    }
    const tx_resp_ctx_t *ctx = rx_pair_journal_resp_ctx(pair);
    if (ctx == NULL || ctx->result != (uint8_t)AGENT_RESULT_ACCEPT ||
        ctx->link_session_id == 0u) {
        return;
    }
    const uint8_t *mac = rx_pair_active_mac(pair);
    if (mac == NULL) {
        return;
    }
    memcpy(link->peer_mac, mac, AGENT_PROTOCOL_MAC_SIZE);
    link->have_peer_mac = true;

    /* ① 恢复原 session（绝不重新生成），并把该 transaction 重新视为有效，
     * 使 TX 后续 session=0 重发命中 SGL 组合 1；携带原 session 的业务包也能
     * 在 R12 完成验证。 */
    link->link_session_id = ctx->link_session_id;
    link->link_ready = true;
    link->reliable_sequence = 0u;
    link->realtime_sequence = 0u;
    link->last_tx_packet_ms = link->now_ms;
    link->last_audio_ms = link->now_ms;
    link->last_error = AGENT_AIR_ERR_NONE;
    link->txn.valid = true;
    memcpy(link->txn.mac, mac, AGENT_PROTOCOL_MAC_SIZE);
    link->txn.tx_nonce = ctx->tx_nonce;
    link->txn.link_session_id = ctx->link_session_id;
    link->txn.started_ms = link->now_ms;
    bool air_capable =
        (link->config.capability_bitmap & AGENT_CAP_AIR_MOUSE_EPOCH_V1) != 0u;
    begin_link_session(link, ctx->link_session_id, air_capable);

    /* ③ S7 表示事务已完成：恢复 session 即可，不再重发。 */
    uint8_t step = pair->journal.txn_step;
    if (step != (uint8_t)TX_TXN_S5B_RESP_ARMED && step != (uint8_t)TX_TXN_S6_RESP_SENT) {
        return;
    }

    /* ② S5B/S6：是否上天线不确定，按持久化 resp_ctx 重建同一响应并重发一次。
     * S5B 入队后推进 S6；S6 重发保持 S6。二者都等匹配的完成事件再到 S7。 */
    if (link->port.on_pair_ops == NULL) {
        return;
    }
    agent_link_ack_payload_t ack;
    fill_recovery_link_ack(link, ctx, &ack);
    agent_packet_header_t req_header;
    memset(&req_header, 0, sizeof(req_header));
    req_header.sequence = ctx->sequence;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 28u];
    size_t packet_size = 0u;
    if (!encode_link_ack(link, &req_header, &ack, true, packet, sizeof(packet),
                         &packet_size)) {
        link->stats.dropped_packets++;
        link->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return;
    }
    link->pvl_ack_inflight = true;
    memcpy(link->pvl_ack_mac, link->peer_mac, AGENT_PROTOCOL_MAC_SIZE);
    link->pvl_ack_sequence = link->reliable_sequence;
    link->stats.link_ack_sent++;
    if (!send_to_mac(link, link->peer_mac, packet, packet_size, true)) {
        link->pvl_ack_inflight = false;
        return;
    }
    dedup_store(link, link->peer_mac, AGENT_MSG_LINK_REQUEST, 0u, ctx->tx_nonce,
                ctx->sequence, packet, packet_size, link->now_ms);
    if (step == (uint8_t)TX_TXN_S5B_RESP_ARMED) {
        rx_pair_op_t ops[RX_PAIR_MAX_OPS];
        size_t op_count = 0u;
        if (rx_pair_pvl_note_enqueued(pair, ops, &op_count) && op_count > 0u) {
            (void)link->port.on_pair_ops(link->port.user, ops, op_count);
        }
    }
}

void rx_link_on_bond_loaded(rx_link_t *link)
{
    if (link == NULL || link->pair == NULL) {
        return;
    }
    if (rx_pair_is_bonded(link->pair)) {
        const uint8_t *mac = rx_pair_active_mac(link->pair);
        if (mac != NULL) {
            memcpy(link->peer_mac, mac, AGENT_PROTOCOL_MAC_SIZE);
            link->have_peer_mac = true;
        }
    }
    rx_link_apply_j0_recovery(link);
}

void rx_link_note_send_done(rx_link_t *link,
                            const rx_link_send_done_event_t *event)
{
    if (link == NULL || event == NULL || link->pair == NULL) {
        return;
    }

    /* R7：只接受当前在途 PAIR_RESPONSE 的精确匹配事件。错误 MAC、类型、
     * sequence、迟到或重复事件都不得安装候选 LMK。 */
    if (link->pair_response_tracking &&
        event->message_type == AGENT_MSG_PAIR_RESPONSE) {
        if (!link->pair_response_inflight ||
            event->sequence != link->pair_response_sequence ||
            memcmp(event->dst_mac, link->pair_response_mac,
                   AGENT_PROTOCOL_MAC_SIZE) != 0) {
            link->pair_response_done_mismatch++;
            return;
        }
        if (!event->success) {
            /* 失败完成事件只结束本次在途发送；同 sequence retry 由 tick 执行。 */
            link->pair_response_inflight = false;
            link->pair_response_retry_pending = true;
            link->pair_response_deadline_ms = event->ts_ms;
            return;
        }

        pair_response_stop_tracking(link);
        rx_pair_op_t ops[RX_PAIR_MAX_OPS];
        size_t op_count = 0u;
        /* 方案 B：发送完成成功只开启/刷新明文响应窗口与候选计时，
         * 不立即切 PEER_CANDIDATE；切候选由 rx_link_tick 在
         * T_PAIR_PLAIN_WINDOW(2000 ms) 到期后执行。 */
        bool noted = rx_pair_note_response_sent(link->pair, event->ts_ms, ops,
                                                &op_count) &&
                     (op_count == 0u ||
                      (link->port.on_pair_ops != NULL &&
                       link->port.on_pair_ops(link->port.user, ops, op_count)));
        if (!noted) {
            /* 参数/截止时间失败时未必已请求清理，这里统一收口。 */
            if (!link->pair->candidate_cleanup_pending) {
                rx_pair_request_candidate_cleanup(link->pair);
            }
            link->stats.dropped_packets++;
            return;
        }
        link->last_error = AGENT_AIR_ERR_NONE;
        return;
    }

    /* J0 动作 D：正常与恢复路径都只认本次实际 LINK_ACK 的完成事件；
     * 成功/失败均表示回调已到达，但 SGL 或无关 ACK 绝不能推进 journal。 */
    if (link->pvl_ack_inflight && event->message_type == AGENT_MSG_LINK_ACK) {
        if (event->sequence != link->pvl_ack_sequence ||
            memcmp(event->dst_mac, link->pvl_ack_mac,
                   AGENT_PROTOCOL_MAC_SIZE) != 0) {
            link->pvl_ack_done_mismatch++;
            return;
        }
        link->pvl_ack_inflight = false;
        if (link->port.on_pair_ops == NULL) {
            return;
        }
        rx_pair_op_t ops[RX_PAIR_MAX_OPS];
        size_t op_count = 0u;
        if (rx_pair_pvl_note_sent(link->pair, ops, &op_count) && op_count > 0u) {
            (void)link->port.on_pair_ops(link->port.user, ops, op_count);
        }
    }
}

void rx_link_set_usb_state(rx_link_t *link,
                           bool usb_configured,
                           bool usb_suspended,
                           bool uac_streaming,
                           bool hid_ready)
{
    if (link == NULL) {
        return;
    }
    bool changed = (link->usb_configured != usb_configured) ||
                   (link->usb_suspended != usb_suspended) ||
                   (link->uac_streaming != uac_streaming) || (link->hid_ready != hid_ready);
    link->usb_configured = usb_configured;
    link->usb_suspended = usb_suspended;
    link->uac_streaming = uac_streaming;
    link->hid_ready = hid_ready;
    if (link->session != NULL) {
        bool ptt_was_active = link->session->ptt_active;
        rx_session_decision_t decision = rx_session_set_ready(
            link->session, link->pc_ready, usb_configured && hid_ready);
        /* rx_session_set_ready() 只清 session 内部 ptt_active；必须同步走
         * do_force_stop 才会执行 rx_hid_force_stop() 发出全键释放报告，
         * 否则 PTT 已按下的左 Alt 会一直卡在主机端（鼠标键盘失灵）。 */
        if (ptt_was_active &&
            (decision.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u) {
            do_force_stop(link, (usb_configured && hid_ready)
                                    ? RX_SAFETY_LINK_LOST
                                    : RX_SAFETY_USB_LOST);
        }
    }
    if (changed) {
        rx_link_request_status(link);
    }
}

void rx_link_set_pc_ready(rx_link_t *link, bool pc_ready)
{
    if (link == NULL) {
        return;
    }
    if (link->pc_ready == pc_ready) {
        return;
    }
    link->pc_ready = pc_ready;
    if (link->session != NULL) {
        bool ptt_was_active = link->session->ptt_active;
        rx_session_decision_t decision = rx_session_set_ready(
            link->session, pc_ready,
            link->usb_configured && link->hid_ready);
        if (ptt_was_active &&
            (decision.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u) {
            do_force_stop(link, pc_ready ? RX_SAFETY_USB_LOST
                                         : RX_SAFETY_LINK_LOST);
        }
    }
    rx_link_request_status(link);
}

void rx_link_note_dropped(rx_link_t *link, uint32_t count)
{
    if (link == NULL) {
        return;
    }
    link->stats.dropped_packets = sat_u16(link->stats.dropped_packets + count);
}

void rx_link_note_plc(rx_link_t *link, uint32_t count)
{
    if (link == NULL) {
        return;
    }
    link->stats.plc_frames = sat_u16(link->stats.plc_frames + count);
}

void rx_link_set_last_error(rx_link_t *link, uint16_t air_error)
{
    if (link == NULL) {
        return;
    }
    link->last_error = air_error;
}

void rx_link_force_stop(rx_link_t *link, rx_session_safety_reason_t reason)
{
    if (link == NULL) {
        return;
    }
    do_force_stop(link, reason);
}

bool rx_link_is_ready(const rx_link_t *link)
{
    return (link != NULL) && link->link_ready && link->link_session_id != 0u;
}

bool rx_link_is_online(const rx_link_t *link)
{
    return rx_link_is_ready(link) && !link->link_loss_latched;
}

uint32_t rx_link_session_id(const rx_link_t *link)
{
    return (link != NULL) ? link->link_session_id : 0u;
}

rx_link_stats_t rx_link_get_stats(const rx_link_t *link)
{
    rx_link_stats_t stats;
    memset(&stats, 0, sizeof(stats));
    if (link != NULL) {
        stats = link->stats;
    }
    return stats;
}
