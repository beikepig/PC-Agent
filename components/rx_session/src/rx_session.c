#include "rx_session.h"

#include <string.h>

static bool serial_newer(uint32_t value, uint32_t reference)
{
    return (int32_t)(value - reference) > 0;
}

static rx_session_decision_t decision(rx_session_code_t code,
                                      uint32_t actions,
                                      uint32_t sequence)
{
    rx_session_decision_t result = {0};
    result.code = code;
    result.original_code = code;
    result.actions = actions;
    result.ack_sequence = sequence;
    return result;
}

static bool same_event_content(const rx_session_event_t *a,
                               const rx_session_event_t *b)
{
    switch (a->type) {
    case RX_SESSION_EVENT_AIR_CONTROL:
        return a->control_state == b->control_state &&
               a->air_mode == b->air_mode &&
               a->motion_epoch == b->motion_epoch;
    case RX_SESSION_EVENT_MOUSE_MOVE:
        return a->source == b->source &&
               a->motion_epoch == b->motion_epoch;
    case RX_SESSION_EVENT_MOUSE_SCROLL:
        return a->source == b->source &&
               a->motion_epoch == b->motion_epoch && a->steps == b->steps;
    case RX_SESSION_EVENT_MOUSE_CLICK:
        return a->button == b->button;
    case RX_SESSION_EVENT_PTT_START:
    case RX_SESSION_EVENT_PTT_STOP:
        return a->stream_id == b->stream_id && a->target == b->target &&
               a->reason == b->reason;
    default:
        return true;
    }
}

static rx_session_dedup_entry_t *dedup_find(rx_session_t *session,
                                             const rx_session_event_t *event)
{
    rx_session_dedup_entry_t *entry =
        &session->dedup[event->sequence % RX_SESSION_DEDUP_CAPACITY];
    if (entry->valid && entry->session == event->session &&
        entry->sequence == event->sequence) {
        return entry;
    }
    return NULL;
}

static bool reliable_expired(const rx_session_t *session,
                             const rx_session_event_t *event)
{
    uint32_t distance;

    if (!session->have_reliable_sequence ||
        serial_newer(event->sequence, session->highest_reliable_sequence)) {
        return false;
    }
    distance = session->highest_reliable_sequence - event->sequence;
    return distance >= RX_SESSION_DEDUP_CAPACITY;
}

static void dedup_store(rx_session_t *session,
                        const rx_session_event_t *event,
                        rx_session_code_t result)
{
    rx_session_dedup_entry_t *entry =
        &session->dedup[event->sequence % RX_SESSION_DEDUP_CAPACITY];
    entry->valid = true;
    entry->session = event->session;
    entry->sequence = event->sequence;
    entry->type = event->type;
    entry->result = result;
    entry->event = *event;

    if (!session->have_reliable_sequence ||
        serial_newer(event->sequence, session->highest_reliable_sequence)) {
        session->highest_reliable_sequence = event->sequence;
    }
    session->have_reliable_sequence = true;
}

static rx_session_decision_t duplicate_decision(
    const rx_session_dedup_entry_t *entry,
    const rx_session_event_t *event)
{
    rx_session_decision_t result = decision(RX_SESSION_DUPLICATE,
                                            RX_SESSION_ACTION_ACK,
                                            event->sequence);
    if (entry->type != event->type || !same_event_content(&entry->event, event)) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_NONE,
                        event->sequence);
    }
    result.original_code = entry->result;
    return result;
}

static bool ready_for_hid(const rx_session_t *session)
{
    return session->pc_ready && session->usb_ready && !session->ptt_active &&
           !session->ota_active;
}

static uint32_t close_air_gate(rx_session_t *session)
{
    if (session->active_epoch > session->invalidated_through) {
        session->invalidated_through = session->active_epoch;
    }
    session->active_epoch = 0;
    session->active_air_mode = AGENT_AIR_MODE_NONE;
    return session->invalidated_through;
}

static rx_session_decision_t handle_air_control(
    rx_session_t *session,
    const rx_session_event_t *event)
{
    rx_session_dedup_entry_t *duplicate;
    rx_session_decision_t result;
    bool activate;

    if (!session->air_capable || event->motion_epoch == 0u ||
        event->motion_epoch == AGENT_MOTION_EPOCH_RESERVED ||
        event->control_state > AGENT_AIR_ACTIVATE ||
        event->air_mode > AGENT_AIR_MODE_SCROLL) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }

    duplicate = dedup_find(session, event);
    if (duplicate != NULL) {
        return duplicate_decision(duplicate, event);
    }
    if (reliable_expired(session, event)) {
        return decision(RX_SESSION_STALE_SEQUENCE, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }
    if (session->have_air_control_sequence &&
        !serial_newer(event->sequence, session->last_air_control_sequence)) {
        return decision(RX_SESSION_STALE_SEQUENCE, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }

    activate = event->control_state == AGENT_AIR_ACTIVATE;
    if (activate) {
        if (!ready_for_hid(session)) {
            result = decision(RX_SESSION_NOT_READY, RX_SESSION_ACTION_ACK,
                              event->sequence);
        } else if (session->active_epoch != 0u) {
            result = decision(RX_SESSION_BUSY, RX_SESSION_ACTION_ACK,
                              event->sequence);
        } else if (event->air_mode == AGENT_AIR_MODE_NONE ||
                   event->motion_epoch <= session->invalidated_through) {
            result = decision(RX_SESSION_STALE_EPOCH, RX_SESSION_ACTION_ACK,
                              event->sequence);
        } else {
            session->active_epoch = event->motion_epoch;
            session->active_air_mode = event->air_mode;
            session->have_move_sequence[AGENT_MOUSE_SOURCE_AIR] = false;
            session->last_air_control_sequence = event->sequence;
            session->have_air_control_sequence = true;
            result = decision(RX_SESSION_ACCEPT,
                              RX_SESSION_ACTION_ACK |
                                  RX_SESSION_ACTION_AIR_GATE_OPEN |
                                  RX_SESSION_ACTION_DROP_AIR,
                              event->sequence);
            result.drop_air_through = session->invalidated_through;
        }
    } else {
        if ((session->active_epoch != 0u &&
             event->motion_epoch <= session->active_epoch) ||
            event->motion_epoch < session->invalidated_through) {
            result = decision(RX_SESSION_STALE_EPOCH, RX_SESSION_ACTION_ACK,
                              event->sequence);
        } else {
            session->invalidated_through = event->motion_epoch;
            session->active_epoch = 0;
            session->active_air_mode = AGENT_AIR_MODE_NONE;
            session->last_air_control_sequence = event->sequence;
            session->have_air_control_sequence = true;
            result = decision(RX_SESSION_ACCEPT,
                              RX_SESSION_ACTION_ACK |
                                  RX_SESSION_ACTION_AIR_GATE_CLOSE |
                                  RX_SESSION_ACTION_DROP_AIR,
                              event->sequence);
            result.drop_air_through = session->invalidated_through;
        }
    }

    dedup_store(session, event, result.code);
    return result;
}

static rx_session_decision_t handle_mouse_move(
    rx_session_t *session,
    const rx_session_event_t *event)
{
    uint8_t source = event->source;

    if (source > AGENT_MOUSE_SOURCE_AIR ||
        (source == AGENT_MOUSE_SOURCE_TOUCH && event->motion_epoch != 0u) ||
        (source == AGENT_MOUSE_SOURCE_AIR && event->motion_epoch == 0u)) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_NONE, 0);
    }
    if (!ready_for_hid(session)) {
        return decision(RX_SESSION_NOT_READY, RX_SESSION_ACTION_NONE, 0);
    }
    if (source == AGENT_MOUSE_SOURCE_AIR &&
        (!session->air_capable || session->active_air_mode != AGENT_AIR_MODE_MOVE ||
         session->active_epoch != event->motion_epoch ||
         event->motion_epoch <= session->invalidated_through)) {
        return decision(RX_SESSION_STALE_EPOCH, RX_SESSION_ACTION_NONE, 0);
    }
    if (session->have_move_sequence[source] &&
        !serial_newer(event->sequence, session->last_move_sequence[source])) {
        return decision(RX_SESSION_STALE_SEQUENCE, RX_SESSION_ACTION_NONE, 0);
    }

    session->have_move_sequence[source] = true;
    session->last_move_sequence[source] = event->sequence;
    return decision(RX_SESSION_ACCEPT, RX_SESSION_ACTION_HID_MOVE, 0);
}

static rx_session_decision_t handle_mouse_scroll(
    rx_session_t *session,
    const rx_session_event_t *event)
{
    rx_session_dedup_entry_t *duplicate;
    rx_session_decision_t result;

    if (event->source > AGENT_MOUSE_SOURCE_AIR ||
        (event->source == AGENT_MOUSE_SOURCE_TOUCH && event->motion_epoch != 0u) ||
        (event->source == AGENT_MOUSE_SOURCE_AIR && event->motion_epoch == 0u)) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }
    duplicate = dedup_find(session, event);
    if (duplicate != NULL) {
        return duplicate_decision(duplicate, event);
    }
    if (reliable_expired(session, event)) {
        return decision(RX_SESSION_STALE_SEQUENCE, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }
    if (!ready_for_hid(session)) {
        result = decision(RX_SESSION_NOT_READY, RX_SESSION_ACTION_ACK,
                          event->sequence);
    } else if (event->source == AGENT_MOUSE_SOURCE_AIR &&
               (!session->air_capable ||
                session->active_air_mode != AGENT_AIR_MODE_SCROLL ||
                session->active_epoch != event->motion_epoch ||
                event->motion_epoch <= session->invalidated_through)) {
        result = decision(RX_SESSION_STALE_EPOCH, RX_SESSION_ACTION_ACK,
                          event->sequence);
    } else {
        result = decision(RX_SESSION_ACCEPT,
                          RX_SESSION_ACTION_ACK | RX_SESSION_ACTION_HID_SCROLL,
                          event->sequence);
    }
    dedup_store(session, event, result.code);
    return result;
}

static rx_session_decision_t handle_ptt(rx_session_t *session,
                                        const rx_session_event_t *event)
{
    rx_session_dedup_entry_t *duplicate = dedup_find(session, event);
    rx_session_decision_t result;
    bool start = event->type == RX_SESSION_EVENT_PTT_START;

    if (event->stream_id == 0u) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }
    if (duplicate != NULL) {
        result = duplicate_decision(duplicate, event);
        if (!start && !session->ptt_active &&
            result.code == RX_SESSION_DUPLICATE) {
            result.actions |= RX_SESSION_ACTION_FORCE_STOP;
        }
        return result;
    }
    if (reliable_expired(session, event)) {
        return decision(RX_SESSION_STALE_SEQUENCE, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }

    if (start) {
        if (session->ota_active || !session->pc_ready || !session->usb_ready) {
            result = decision(RX_SESSION_NOT_READY, RX_SESSION_ACTION_ACK,
                              event->sequence);
        } else if (session->ptt_active) {
            result = decision(RX_SESSION_BUSY, RX_SESSION_ACTION_ACK,
                              event->sequence);
        } else {
            result = decision(RX_SESSION_ACCEPT,
                              RX_SESSION_ACTION_ACK |
                                  RX_SESSION_ACTION_AIR_GATE_CLOSE |
                                  RX_SESSION_ACTION_DROP_AIR |
                                  RX_SESSION_ACTION_PTT_START,
                              event->sequence);
            result.drop_air_through = close_air_gate(session);
            session->ptt_active = true;
            session->ptt_stream = event->stream_id;
            session->stop_reason = 0;
            result.stream_id = event->stream_id;
        }
    } else if (!session->ptt_active || session->ptt_stream != event->stream_id) {
        uint32_t actions = RX_SESSION_ACTION_ACK;
        if (!session->ptt_active) {
            actions |= RX_SESSION_ACTION_FORCE_STOP;
        }
        result = decision(RX_SESSION_STALE_STREAM, actions, event->sequence);
    } else {
        session->ptt_active = false;
        session->ptt_stream = 0;
        result = decision(RX_SESSION_ACCEPT,
                          RX_SESSION_ACTION_ACK | RX_SESSION_ACTION_PTT_STOP,
                          event->sequence);
        result.stream_id = event->stream_id;
    }

    dedup_store(session, event, result.code);
    return result;
}

static rx_session_decision_t handle_simple_reliable(
    rx_session_t *session,
    const rx_session_event_t *event)
{
    rx_session_dedup_entry_t *duplicate = dedup_find(session, event);
    rx_session_decision_t result;
    uint32_t action = RX_SESSION_ACTION_ACK;

    if (duplicate != NULL) {
        return duplicate_decision(duplicate, event);
    }
    if (reliable_expired(session, event)) {
        return decision(RX_SESSION_STALE_SEQUENCE, RX_SESSION_ACTION_ACK,
                        event->sequence);
    }
    if (!ready_for_hid(session)) {
        result = decision(RX_SESSION_NOT_READY, RX_SESSION_ACTION_ACK,
                          event->sequence);
    } else {
        if (event->type == RX_SESSION_EVENT_MOUSE_CLICK) {
            action |= RX_SESSION_ACTION_HID_CLICK;
        } else if (event->type == RX_SESSION_EVENT_CONFIRM) {
            action |= RX_SESSION_ACTION_POLICY_CONFIRM;
        } else {
            action |= RX_SESSION_ACTION_POLICY_CANCEL;
        }
        result = decision(RX_SESSION_ACCEPT, action, event->sequence);
    }
    dedup_store(session, event, result.code);
    return result;
}

void rx_session_init(rx_session_t *session)
{
    memset(session, 0, sizeof(*session));
}

bool rx_session_begin_link(rx_session_t *session,
                           uint32_t link_session,
                           bool air_capable)
{
    if (link_session == 0u) {
        return false;
    }
    rx_session_init(session);
    session->link_valid = true;
    session->link_session = link_session;
    session->air_capable = air_capable;
    return true;
}

rx_session_decision_t rx_session_set_ready(rx_session_t *session,
                                           bool pc_ready,
                                           bool usb_ready)
{
    session->pc_ready = pc_ready;
    session->usb_ready = usb_ready;
    if (!usb_ready) {
        return rx_session_force_stop(session, RX_SAFETY_USB_LOST);
    }
    if (!pc_ready) {
        return rx_session_force_stop(session, RX_SAFETY_LINK_LOST);
    }
    return decision(RX_SESSION_ACCEPT, RX_SESSION_ACTION_NONE, 0);
}

rx_session_decision_t rx_session_set_ota_active(rx_session_t *session,
                                                bool active)
{
    session->ota_active = active;
    if (active) {
        return rx_session_force_stop(session, RX_SAFETY_OTA);
    }
    return decision(RX_SESSION_ACCEPT, RX_SESSION_ACTION_NONE, 0);
}

rx_session_decision_t rx_session_handle(rx_session_t *session,
                                        const rx_session_event_t *event)
{
    if (session == NULL || event == NULL) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_NONE, 0);
    }
    if (!session->link_valid || event->session != session->link_session) {
        return decision(RX_SESSION_STALE_SESSION, RX_SESSION_ACTION_NONE,
                        event->sequence);
    }
    if (event->type != RX_SESSION_EVENT_MOUSE_MOVE && event->sequence == 0u) {
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_NONE, 0);
    }

    switch (event->type) {
    case RX_SESSION_EVENT_AIR_CONTROL:
        return handle_air_control(session, event);
    case RX_SESSION_EVENT_MOUSE_MOVE:
        return handle_mouse_move(session, event);
    case RX_SESSION_EVENT_MOUSE_SCROLL:
        return handle_mouse_scroll(session, event);
    case RX_SESSION_EVENT_PTT_START:
    case RX_SESSION_EVENT_PTT_STOP:
        return handle_ptt(session, event);
    case RX_SESSION_EVENT_MOUSE_CLICK:
    case RX_SESSION_EVENT_CONFIRM:
    case RX_SESSION_EVENT_CANCEL:
        return handle_simple_reliable(session, event);
    default:
        return decision(RX_SESSION_INVALID, RX_SESSION_ACTION_NONE,
                        event->sequence);
    }
}

rx_session_decision_t rx_session_force_stop(rx_session_t *session,
                                            uint32_t reason)
{
    rx_session_decision_t result = decision(
        RX_SESSION_ACCEPT,
        RX_SESSION_ACTION_AIR_GATE_CLOSE | RX_SESSION_ACTION_DROP_AIR |
            RX_SESSION_ACTION_FORCE_STOP,
        0);

    result.drop_air_through = close_air_gate(session);
    result.stream_id = session->ptt_stream;
    session->ptt_active = false;
    session->ptt_stream = 0;
    if (session->stop_reason == 0u) {
        session->stop_reason = reason;
    }
    return result;
}
