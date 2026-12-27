/*
 * Hardware layer: key button input.
 * See buttons.h.
 */
#include "board_config.h"
#include "buttons.h"

#include "driver/gpio.h"
#include "lvgl.h"

#include <string.h>

typedef struct {
    gpio_num_t gpio;
    uint32_t key;
    const char *name;
    uint32_t active_level;   /* 1 = high-active, 0 = low-active */
} board_button_t;

/* All keys are low-active (press pulls the pin to GND with internal pull-up). */
static const board_button_t s_buttons[] = {
    {GPIO_NUM_2, LV_KEY_UP, "UP", 0},
    {GPIO_NUM_13, LV_KEY_DOWN, "DOWN", 0},
    {GPIO_NUM_27, LV_KEY_LEFT, "LEFT", 0},
    {GPIO_NUM_35, LV_KEY_RIGHT, "RIGHT", 0},
    {GPIO_NUM_34, LV_KEY_ENTER, "A", 0},
    {GPIO_NUM_12, LV_KEY_ESC, "B", 0},
    {GPIO_NUM_25, LV_KEY_HOME, "SELECT", 0},   /* Select */
    {GPIO_NUM_26, LV_KEY_END, "START", 0},    /* Start: wake only, no function */
    {GPIO_NUM_33, LV_KEY_MEDIA_PANEL, "MENU", 0},  /* Menu: playback panel */
};

/* START+MENU soft-reboot combo. The scan loop in hw_buttons_read only ever
 * reports the first pressed button in s_buttons order (START before MENU),
 * so a combo can never be seen through LVGL key events; instead both GPIOs
 * are probed directly on every poll. While the combo is debounced-held,
 * ordinary key reporting is suppressed (LVGL sees a released keypad), so
 * pages never observe the keys that make up the combo. After the combo
 * breaks, keys stay suppressed until BOTH physical buttons are released,
 * so the MENU that is still held cannot toggle the playback panel. */

static hw_buttons_combo_cb_t s_combo_cb = NULL;
/* s_buttons indices of the two combo keys, resolved by name in init. */
static int s_combo_start_i = -1;
static int s_combo_menu_i = -1;

void hw_buttons_set_combo_cb(hw_buttons_combo_cb_t cb)
{
    s_combo_cb = cb;
}

static bool combo_pin_active(int i)
{
    return i >= 0 &&
           gpio_get_level(s_buttons[i].gpio) == s_buttons[i].active_level;
}

void hw_buttons_init(void)
{
    for (size_t i = 0; i < sizeof(s_buttons) / sizeof(s_buttons[0]); ++i) {
        if (strcmp(s_buttons[i].name, "START") == 0) {
            s_combo_start_i = (int)i;
        }
        else if (strcmp(s_buttons[i].name, "MENU") == 0) {
            s_combo_menu_i = (int)i;
        }
    }

    uint64_t pin_mask = 0;
    uint64_t pullup_mask = 0;
    uint64_t pulldown_mask = 0;

    for (size_t i = 0; i < sizeof(s_buttons) / sizeof(s_buttons[0]); ++i) {
        pin_mask |= 1ULL << s_buttons[i].gpio;
        if (s_buttons[i].active_level == 0) {
            /* low-active: need internal pull-up (except true open-drain ADC pins) */
            if (s_buttons[i].gpio != GPIO_NUM_34 && s_buttons[i].gpio != GPIO_NUM_35) {
                pullup_mask |= 1ULL << s_buttons[i].gpio;
            }
        } else {
            /* high-active: need internal pull-down */
            pulldown_mask |= 1ULL << s_buttons[i].gpio;
        }
    }

    gpio_config_t io_conf = {
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    if (pullup_mask) {
        gpio_config_t pullup_conf = {
            .pin_bit_mask = pullup_mask,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&pullup_conf));
    }

    if (pulldown_mask) {
        gpio_config_t pulldown_conf = {
            .pin_bit_mask = pulldown_mask,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&pulldown_conf));
    }
}

/* Keys that must act exactly once per physical press. The raw driver reports
 * LV_INDEV_STATE_PRESSED on EVERY poll while a button is held, and LVGL's
 * keypad state machine turns that into auto-repeat (re-sends the key every
 * ~90 ms while held). For an action key like play/pause that is fatal: a
 * slightly long press fires player_toggle() an ODD number of times and leaves
 * playback paused with no resume -> the "frozen, silent" stall. Report these
 * keys single-shot (press on the first settling poll, then release while held)
 * so one press = one action. Navigation keys (up/down) keep auto-repeat so the
 * list can be scrolled by holding them. */
static bool key_is_single_shot(uint32_t key)
{
    return key == LV_KEY_MEDIA_PANEL || key == LV_KEY_ENTER;
}

/* Physical hold state, refreshed by hw_buttons_read on every poll. Independent
 * of LVGL's single-shot / auto-repeat handling: single-shot keys (A/ENTER,
 * MENU) are reported as RELEASED while held, so the UI never sees them as a
 * held or repeated key — this flag lets a page poll the real hold state and
 * implement long-press on them. Read from the same LVGL task that runs
 * hw_buttons_read, so no lock is needed. */
static uint32_t s_held_key = 0;

bool hw_button_is_held(uint32_t key)
{
    return key != 0 && s_held_key == key;
}

void hw_buttons_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;

    static int last_raw_index = -1;
    static int stable_index = -1;
    static uint32_t raw_changed_ms = 0;
    static uint32_t last_key = LV_KEY_ENTER;
    static int single_shot_hold_index = -1;

    /* START+MENU combo state (see block comment above hw_buttons_set_combo_cb). */
    static bool combo_raw = false;
    static bool combo_stable = false;
    static uint32_t combo_changed_ms = 0;
    static bool combo_fired = false;
    static bool combo_latched = false;

    const uint32_t now_ms = lv_tick_get();

    const bool combo_a = combo_pin_active(s_combo_start_i);
    const bool combo_b = combo_pin_active(s_combo_menu_i);
    const bool raw_both = combo_a && combo_b;
    if (raw_both != combo_raw) {
        combo_raw = raw_both;
        combo_changed_ms = now_ms;
    }
    if (lv_tick_elaps(combo_changed_ms) >= BUTTON_DEBOUNCE_MS) {
        combo_stable = combo_raw;
    }

    if (combo_stable) {
        /* Both combo keys debounced-held: silence the keypad and arm the
         * callback once the hold threshold is reached. */
        combo_latched = true;
        s_held_key = 0;
        single_shot_hold_index = -1;
        data->state = LV_INDEV_STATE_RELEASED;
        data->key = last_key;
        if (!combo_fired && s_combo_cb != NULL &&
            lv_tick_elaps(combo_changed_ms) >= BUTTON_COMBO_HOLD_MS) {
            combo_fired = true;
            s_combo_cb();
        }
        return;
    }
    if (combo_latched) {
        if (combo_a || combo_b) {
            /* Combo broke but at least one of the two keys is still down:
             * keep suppressing so the held MENU cannot reach the UI. */
            s_held_key = 0;
            single_shot_hold_index = -1;
            data->state = LV_INDEV_STATE_RELEASED;
            data->key = last_key;
            return;
        }
        /* Both released: re-enable ordinary key reporting. */
        combo_latched = false;
        combo_fired = false;
        stable_index = -1;
        last_raw_index = -1;
    }

    int raw_index = -1;

    for (size_t i = 0; i < sizeof(s_buttons) / sizeof(s_buttons[0]); ++i) {
        if (gpio_get_level(s_buttons[i].gpio) == s_buttons[i].active_level) {
            raw_index = (int)i;
            break;
        }
    }

    if (raw_index != last_raw_index) {
        last_raw_index = raw_index;
        raw_changed_ms = now_ms;
        if (raw_index < 0) {
            stable_index = -1;
        }
    }
    if (lv_tick_elaps(raw_changed_ms) >= BUTTON_DEBOUNCE_MS) {
        stable_index = last_raw_index;
    }

    if (stable_index >= 0) {
        const uint32_t key = s_buttons[stable_index].key;
        s_held_key = key;   /* track the physically-held key for long-press */
        if (key_is_single_shot(key)) {
            if (stable_index != single_shot_hold_index) {
                single_shot_hold_index = stable_index;   /* first settling poll: press */
                last_key = key;
                data->state = LV_INDEV_STATE_PRESSED;
                data->key = key;
            }
            else {
                data->state = LV_INDEV_STATE_RELEASED;  /* still held: release */
                data->key = last_key;
            }
            return;
        }
        single_shot_hold_index = -1;
        last_key = key;
        data->state = LV_INDEV_STATE_PRESSED;
        data->key = last_key;
    }
    else {
        s_held_key = 0;     /* no key physically held */
        single_shot_hold_index = -1;
        data->state = LV_INDEV_STATE_RELEASED;
        data->key = last_key;
    }
}
