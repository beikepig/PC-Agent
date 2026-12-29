#ifndef RX_SESSION_H
#define RX_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "agent_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RX_SESSION_DEDUP_CAPACITY 64u

typedef enum {
    RX_SAFETY_NONE = 0,
    RX_SAFETY_LINK_LOST = 1,
    RX_SAFETY_USB_LOST = 2,
    RX_SAFETY_OTA = 3,
    RX_SAFETY_BOOT = 4,
    RX_SAFETY_WATCHDOG = 5,
    RX_SAFETY_ERROR = 6,
} rx_session_safety_reason_t;

typedef enum {
    RX_SESSION_EVENT_AIR_CONTROL = 0,
    RX_SESSION_EVENT_MOUSE_MOVE,
    RX_SESSION_EVENT_MOUSE_SCROLL,
    RX_SESSION_EVENT_MOUSE_CLICK,
    RX_SESSION_EVENT_CONFIRM,
    RX_SESSION_EVENT_CANCEL,
    RX_SESSION_EVENT_PTT_START,
    RX_SESSION_EVENT_PTT_STOP,
    RX_SESSION_EVENT_FORCE_STOP,
} rx_session_event_type_t;

typedef enum {
    RX_SESSION_ACCEPT = 0,
    RX_SESSION_DUPLICATE,
    RX_SESSION_STALE_SESSION,
    RX_SESSION_STALE_SEQUENCE,
    RX_SESSION_STALE_STREAM,
    RX_SESSION_STALE_EPOCH,
    RX_SESSION_NOT_READY,
    RX_SESSION_BUSY,
    RX_SESSION_INVALID,
} rx_session_code_t;

enum {
    RX_SESSION_ACTION_NONE = 0,
    RX_SESSION_ACTION_ACK = 1u << 0,
    RX_SESSION_ACTION_AIR_GATE_OPEN = 1u << 1,
    RX_SESSION_ACTION_AIR_GATE_CLOSE = 1u << 2,
    RX_SESSION_ACTION_DROP_AIR = 1u << 3,
    RX_SESSION_ACTION_HID_MOVE = 1u << 4,
    RX_SESSION_ACTION_HID_SCROLL = 1u << 5,
    RX_SESSION_ACTION_HID_CLICK = 1u << 6,
    RX_SESSION_ACTION_POLICY_CONFIRM = 1u << 7,
    RX_SESSION_ACTION_POLICY_CANCEL = 1u << 8,
    RX_SESSION_ACTION_PTT_START = 1u << 9,
    RX_SESSION_ACTION_PTT_STOP = 1u << 10,
    RX_SESSION_ACTION_FORCE_STOP = 1u << 11,
};

typedef struct {
    rx_session_event_type_t type;
    uint32_t session;
    uint32_t sequence;
    uint32_t stream_id;
    uint32_t motion_epoch;
    uint8_t source;
    uint8_t air_mode;
    uint8_t control_state;
    int16_t dx;
    int16_t dy;
    int16_t steps;
    uint8_t button;
    uint16_t target;
    uint16_t reason;
} rx_session_event_t;

typedef struct {
    rx_session_code_t code;
    rx_session_code_t original_code;
    uint32_t actions;
    uint32_t ack_sequence;
    uint32_t drop_air_through;
    uint32_t stream_id;
} rx_session_decision_t;

typedef struct {
    bool valid;
    uint32_t session;
    uint32_t sequence;
    rx_session_event_type_t type;
    rx_session_code_t result;
    rx_session_event_t event;
} rx_session_dedup_entry_t;

typedef struct {
    bool link_valid;
    bool air_capable;
    bool pc_ready;
    bool usb_ready;
    bool ota_active;
    bool ptt_active;
    uint32_t link_session;
    uint32_t ptt_stream;
    uint32_t active_epoch;
    uint32_t invalidated_through;
    uint32_t last_air_control_sequence;
    bool have_air_control_sequence;
    uint8_t active_air_mode;
    uint32_t stop_reason;
    bool have_move_sequence[2];
    uint32_t last_move_sequence[2];
    rx_session_dedup_entry_t dedup[RX_SESSION_DEDUP_CAPACITY];
    bool have_reliable_sequence;
    uint32_t highest_reliable_sequence;
} rx_session_t;

void rx_session_init(rx_session_t *session);
bool rx_session_begin_link(rx_session_t *session,
                           uint32_t link_session,
                           bool air_capable);
rx_session_decision_t rx_session_set_ready(rx_session_t *session,
                                           bool pc_ready,
                                           bool usb_ready);
rx_session_decision_t rx_session_set_ota_active(rx_session_t *session,
                                                bool active);
rx_session_decision_t rx_session_handle(rx_session_t *session,
                                        const rx_session_event_t *event);
rx_session_decision_t rx_session_force_stop(rx_session_t *session,
                                            uint32_t reason);

#ifdef __cplusplus
}
#endif

#endif
