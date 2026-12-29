#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rx_session.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RX_HID_MODIFIER_LEFT_CTRL 0x01u
#define RX_HID_MODIFIER_LEFT_ALT 0x04u
#define RX_HID_KEY_ENTER 0x28u
#define RX_HID_KEY_ESCAPE 0x29u
#define RX_HID_KEY_V 0x19u

typedef enum {
    RX_HID_PLATFORM_WINDOWS = 0,
    RX_HID_PLATFORM_MACOS,
    RX_HID_PLATFORM_LINUX,
} rx_hid_platform_t;

typedef enum {
    RX_HID_TARGET_MIC_ONLY = 0,
    RX_HID_TARGET_WORKBUDDY = 1,
    RX_HID_TARGET_TRAE = 2,
} rx_hid_target_t;

typedef enum {
    RX_HID_REPORT_NONE = 0,
    RX_HID_REPORT_KEYBOARD,
    RX_HID_REPORT_MOUSE,
} rx_hid_report_type_t;

typedef struct {
    rx_hid_report_type_t type;
    uint8_t modifier;
    uint8_t keycode;
    uint8_t buttons;
    int8_t x;
    int8_t y;
    int8_t wheel;
} rx_hid_report_t;

typedef struct {
    rx_hid_report_t queue[32];
    rx_hid_report_t active;
    uint8_t head;
    uint8_t count;
    uint8_t active_source;
    bool active_valid;
    int32_t pending_x;
    int32_t pending_y;
    int32_t pending_wheel;
    uint8_t held_modifier;
    uint8_t mouse_buttons;
    uint8_t target;
    rx_hid_platform_t platform;
    bool ptt_active;
    uint32_t dropped_reports;
} rx_hid_t;

void rx_hid_init(rx_hid_t *hid);
bool rx_hid_set_policy(rx_hid_t *hid, rx_hid_target_t target,
                       rx_hid_platform_t platform);
void rx_hid_force_stop(rx_hid_t *hid);
void rx_hid_handle_session(rx_hid_t *hid, const rx_session_event_t *event);

/* peek 不改变状态；USB 成功提交报告后才能调用 commit。 */
bool rx_hid_peek_report(rx_hid_t *hid, rx_hid_report_t *report);
void rx_hid_commit_report(rx_hid_t *hid);

#ifdef __cplusplus
}
#endif
