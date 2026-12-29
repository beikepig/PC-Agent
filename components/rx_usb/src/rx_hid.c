#include "rx_hid.h"

#include <limits.h>
#include <string.h>

enum {
    RX_HID_ACTIVE_NONE = 0,
    RX_HID_ACTIVE_QUEUE,
    RX_HID_ACTIVE_PENDING,
};

static int8_t clamp_i8(int32_t value)
{
    if (value > 127) {
        return 127;
    }
    if (value < -127) {
        return -127;
    }
    return (int8_t)value;
}

static int32_t accumulate_clamped(int32_t current, int32_t delta)
{
    const int32_t limit = 1000000;
    int64_t value = (int64_t)current + delta;
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return (int32_t)value;
}

static void enqueue(rx_hid_t *hid, const rx_hid_report_t *report)
{
    if (hid->count == sizeof(hid->queue) / sizeof(hid->queue[0])) {
        hid->dropped_reports++;
        return;
    }
    uint8_t tail = (uint8_t)((hid->head + hid->count) %
                             (sizeof(hid->queue) / sizeof(hid->queue[0])));
    hid->queue[tail] = *report;
    hid->count++;
}

static void enqueue_keyboard(rx_hid_t *hid, uint8_t modifier, uint8_t keycode)
{
    rx_hid_report_t report;
    memset(&report, 0, sizeof(report));
    report.type = RX_HID_REPORT_KEYBOARD;
    report.modifier = modifier;
    report.keycode = keycode;
    enqueue(hid, &report);
}

static void enqueue_mouse(rx_hid_t *hid, uint8_t buttons)
{
    rx_hid_report_t report;
    memset(&report, 0, sizeof(report));
    report.type = RX_HID_REPORT_MOUSE;
    report.buttons = buttons;
    enqueue(hid, &report);
}

static void ptt_shortcut(rx_hid_t *hid, bool start)
{
    if (hid->target == RX_HID_TARGET_MIC_ONLY) {
        return;
    }

    if (hid->target == RX_HID_TARGET_WORKBUDDY) {
        hid->held_modifier = start ? RX_HID_MODIFIER_LEFT_ALT : 0;
        enqueue_keyboard(hid, hid->held_modifier, 0);
        return;
    }

    if (hid->target == RX_HID_TARGET_TRAE) {
        /* 首版 Trae 预设为切换式快捷键，开始和停止各发送一次完整组合键。 */
        uint8_t modifier = (hid->platform == RX_HID_PLATFORM_MACOS)
                               ? RX_HID_MODIFIER_LEFT_CTRL
                               : RX_HID_MODIFIER_LEFT_ALT;
        enqueue_keyboard(hid, modifier, RX_HID_KEY_V);
        enqueue_keyboard(hid, 0, 0);
    }
}

void rx_hid_init(rx_hid_t *hid)
{
    memset(hid, 0, sizeof(*hid));
    hid->target = RX_HID_TARGET_MIC_ONLY;
    hid->platform = RX_HID_PLATFORM_WINDOWS;
}

bool rx_hid_set_policy(rx_hid_t *hid, rx_hid_target_t target,
                       rx_hid_platform_t platform)
{
    if (hid->ptt_active || target > RX_HID_TARGET_TRAE ||
        platform > RX_HID_PLATFORM_LINUX) {
        return false;
    }
    hid->target = target;
    hid->platform = platform;
    return true;
}

void rx_hid_force_stop(rx_hid_t *hid)
{
    uint32_t dropped = hid->dropped_reports;

    /* 丢弃尚未发送的旧操作，保留 dropped 统计。 */
    hid->head = 0;
    hid->count = 0;
    hid->pending_x = 0;
    hid->pending_y = 0;
    hid->pending_wheel = 0;
    hid->held_modifier = 0;
    hid->mouse_buttons = 0;
    hid->ptt_active = false;
    hid->dropped_reports = dropped;

    /* 已取出但未提交的旧报告也不能越过强制释放。 */
    hid->active_valid = false;
    hid->active_source = RX_HID_ACTIVE_NONE;
    enqueue_keyboard(hid, 0, 0);
    enqueue_mouse(hid, 0);
}

void rx_hid_handle_session(rx_hid_t *hid, const rx_session_event_t *event)
{
    switch (event->type) {
    case RX_SESSION_EVENT_PTT_START:
        hid->ptt_active = true;
        ptt_shortcut(hid, true);
        break;

    case RX_SESSION_EVENT_PTT_STOP:
        ptt_shortcut(hid, false);
        hid->ptt_active = false;
        break;

    case RX_SESSION_EVENT_CONFIRM:
        enqueue_keyboard(hid, hid->held_modifier, RX_HID_KEY_ENTER);
        enqueue_keyboard(hid, hid->held_modifier, 0);
        break;

    case RX_SESSION_EVENT_CANCEL:
        enqueue_keyboard(hid, hid->held_modifier, RX_HID_KEY_ESCAPE);
        enqueue_keyboard(hid, hid->held_modifier, 0);
        break;

    case RX_SESSION_EVENT_MOUSE_MOVE:
        hid->pending_x = accumulate_clamped(hid->pending_x, event->dx);
        hid->pending_y = accumulate_clamped(hid->pending_y, event->dy);
        break;

    case RX_SESSION_EVENT_MOUSE_SCROLL:
        hid->pending_wheel = accumulate_clamped(hid->pending_wheel, event->steps);
        break;

    case RX_SESSION_EVENT_MOUSE_CLICK:
        if (event->button == 1u || event->button == 2u) {
            uint8_t bit = (event->button == 1u) ? 0x01u : 0x02u;
            enqueue_mouse(hid, (uint8_t)(hid->mouse_buttons | bit));
            enqueue_mouse(hid, hid->mouse_buttons);
        }
        break;

    case RX_SESSION_EVENT_FORCE_STOP:
        rx_hid_force_stop(hid);
        break;

    default:
        break;
    }
}

bool rx_hid_peek_report(rx_hid_t *hid, rx_hid_report_t *report)
{
    if (hid->active_valid) {
        *report = hid->active;
        return true;
    }

    memset(&hid->active, 0, sizeof(hid->active));
    if (hid->count > 0) {
        hid->active = hid->queue[hid->head];
        hid->active_source = RX_HID_ACTIVE_QUEUE;
    } else if (hid->pending_x != 0 || hid->pending_y != 0 ||
               hid->pending_wheel != 0) {
        hid->active.type = RX_HID_REPORT_MOUSE;
        hid->active.buttons = hid->mouse_buttons;
        hid->active.x = clamp_i8(hid->pending_x);
        hid->active.y = clamp_i8(hid->pending_y);
        hid->active.wheel = clamp_i8(hid->pending_wheel);
        hid->active_source = RX_HID_ACTIVE_PENDING;
    } else {
        return false;
    }

    hid->active_valid = true;
    *report = hid->active;
    return true;
}

void rx_hid_commit_report(rx_hid_t *hid)
{
    if (!hid->active_valid) {
        return;
    }

    if (hid->active_source == RX_HID_ACTIVE_QUEUE) {
        hid->head = (uint8_t)((hid->head + 1) %
                              (sizeof(hid->queue) / sizeof(hid->queue[0])));
        hid->count--;
    } else if (hid->active_source == RX_HID_ACTIVE_PENDING) {
        hid->pending_x -= hid->active.x;
        hid->pending_y -= hid->active.y;
        hid->pending_wheel -= hid->active.wheel;
    }

    hid->active_valid = false;
    hid->active_source = RX_HID_ACTIVE_NONE;
}
