#ifndef BOOT_GESTURE_H
#define BOOT_GESTURE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOOT_GESTURE_DEBOUNCE_MS 30u
#define BOOT_GESTURE_DOUBLE_CLICK_MS 500u
#define BOOT_GESTURE_LONG_PRESS_MS 1000u

typedef enum {
    BOOT_GESTURE_EVENT_NONE = 0,
    BOOT_GESTURE_EVENT_ENTER,
    BOOT_GESTURE_EVENT_ESC,
    BOOT_GESTURE_EVENT_PTT_START,
    BOOT_GESTURE_EVENT_PTT_STOP,
} boot_gesture_event_t;

typedef enum {
    BOOT_GESTURE_RELEASED = 0,
    BOOT_GESTURE_PRESS_ACTIVE,
    BOOT_GESTURE_WAIT_DOUBLE,
    BOOT_GESTURE_PTT_ACTIVE,
} boot_gesture_state_t;

typedef struct {
    boot_gesture_state_t state;
    bool raw_pressed;
    bool stable_pressed;
    uint8_t press_number;
    uint32_t raw_change_ms;
    uint32_t press_started_ms;
    uint32_t first_release_ms;
} boot_gesture_t;

void boot_gesture_init(boot_gesture_t *gesture);
boot_gesture_event_t boot_gesture_feed(boot_gesture_t *gesture,
                                       bool raw_pressed,
                                       uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
