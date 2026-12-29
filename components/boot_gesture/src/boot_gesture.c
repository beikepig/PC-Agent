#include "boot_gesture.h"

#include <string.h>

static uint32_t elapsed(uint32_t now_ms, uint32_t since_ms)
{
    return now_ms - since_ms;
}

void boot_gesture_init(boot_gesture_t *gesture)
{
    memset(gesture, 0, sizeof(*gesture));
    gesture->state = BOOT_GESTURE_RELEASED;
}

static boot_gesture_event_t handle_stable_edge(boot_gesture_t *gesture,
                                                uint32_t now_ms)
{
    if (gesture->stable_pressed) {
        if (gesture->state == BOOT_GESTURE_RELEASED) {
            gesture->press_number = 1;
            gesture->press_started_ms = now_ms;
            gesture->state = BOOT_GESTURE_PRESS_ACTIVE;
        } else if (gesture->state == BOOT_GESTURE_WAIT_DOUBLE) {
            gesture->press_number = 2;
            gesture->press_started_ms = now_ms;
            gesture->state = BOOT_GESTURE_PRESS_ACTIVE;
        }
        return BOOT_GESTURE_EVENT_NONE;
    }

    if (gesture->state == BOOT_GESTURE_PTT_ACTIVE) {
        gesture->state = BOOT_GESTURE_RELEASED;
        gesture->press_number = 0;
        return BOOT_GESTURE_EVENT_PTT_STOP;
    }
    if (gesture->state == BOOT_GESTURE_PRESS_ACTIVE) {
        if (gesture->press_number == 1) {
            gesture->first_release_ms = now_ms;
            gesture->state = BOOT_GESTURE_WAIT_DOUBLE;
        } else {
            gesture->state = BOOT_GESTURE_RELEASED;
            gesture->press_number = 0;
            return BOOT_GESTURE_EVENT_ESC;
        }
    }
    return BOOT_GESTURE_EVENT_NONE;
}

boot_gesture_event_t boot_gesture_feed(boot_gesture_t *gesture,
                                       bool raw_pressed,
                                       uint32_t now_ms)
{
    if (gesture->state == BOOT_GESTURE_WAIT_DOUBLE && !gesture->raw_pressed &&
        elapsed(now_ms, gesture->first_release_ms) >=
            BOOT_GESTURE_DOUBLE_CLICK_MS) {
        gesture->state = BOOT_GESTURE_RELEASED;
        gesture->press_number = 0;
        return BOOT_GESTURE_EVENT_ENTER;
    }

    if (raw_pressed != gesture->raw_pressed) {
        gesture->raw_pressed = raw_pressed;
        gesture->raw_change_ms = now_ms;
    }

    if (gesture->state == BOOT_GESTURE_PRESS_ACTIVE && gesture->raw_pressed &&
        gesture->stable_pressed &&
        elapsed(now_ms, gesture->press_started_ms) >=
            BOOT_GESTURE_LONG_PRESS_MS) {
        gesture->state = BOOT_GESTURE_PTT_ACTIVE;
        return BOOT_GESTURE_EVENT_PTT_START;
    }

    if (gesture->raw_pressed != gesture->stable_pressed &&
        elapsed(now_ms, gesture->raw_change_ms) >=
            BOOT_GESTURE_DEBOUNCE_MS) {
        gesture->stable_pressed = gesture->raw_pressed;
        return handle_stable_edge(gesture, now_ms);
    }

    return BOOT_GESTURE_EVENT_NONE;
}
