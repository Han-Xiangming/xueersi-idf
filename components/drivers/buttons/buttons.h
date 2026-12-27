/*
 * Hardware layer: 9 key buttons (UP/DOWN/LEFT/RIGHT/A/B/SELECT/START/MENU)
 * mapped to LVGL keypad keys.
 *
 * Performs GPIO configuration and debounce; exposes the debounced read
 * callback consumed by LVGL's keypad input device.
 */
#pragma once

#include "lvgl.h"

/* Global media key, used by the UI on every page. This is a CUSTOM key
 * code, NOT LVGL's LV_KEY_NEXT / LV_KEY_PREV: LVGL intercepts those two
 * for group-focus navigation and they never reach the UI's LV_EVENT_KEY
 * handler. (START is deliberately left without a single-key function — it
 * only wakes the screen — so it maps to the inert LV_KEY_END. START+MENU
 * held together is the soft-reboot combo, detected below.) */
#define LV_KEY_MEDIA_PANEL 0x101   /* MENU: toggle the floating playback panel */

#define BUTTON_ACTIVE_LEVEL         0
/* Press-debounce time. Kept short (10 ms) because the input is polled every
 * BUTTON_POLL_PERIOD_MS; together they keep press-to-UI latency at ~10-15 ms
 * instead of the ~40 ms a 25 ms debounce on a 16 ms poll would cost. */
#define BUTTON_DEBOUNCE_MS          10
/* LVGL keypad indev poll period: shorter than the 16 ms LVGL refresh period
 * so a press is sampled promptly (applied in ui_input_init). */
#define BUTTON_POLL_PERIOD_MS       5
/* START+MENU must both stay held this long to fire the soft-reboot combo. */
#define BUTTON_COMBO_HOLD_MS        2000

void hw_buttons_init(void);

/* LVGL keypad input-device read callback. */
void hw_buttons_read(lv_indev_t *indev, lv_indev_data_t *data);

/* True while the given key is physically held (post-debounce). Lets the UI
 * implement long-press on single-shot keys (A/ENTER, MENU) that LVGL never
 * reports as held or repeated. */
bool hw_button_is_held(uint32_t key);

/* Callback fired once from the LVGL input task when START+MENU have both
 * been held for BUTTON_COMBO_HOLD_MS. While the combo is held (and until
 * both keys are released) no ordinary key events are reported, so the
 * callback is free to restart without the UI reacting to stray keys. */
typedef void (*hw_buttons_combo_cb_t)(void);
void hw_buttons_set_combo_cb(hw_buttons_combo_cb_t cb);
