/*
 * Software layer: LVGL user interface and application state machine.
 *
 * Consumes the hardware-layer drivers (audio, SD, buttons, LCD) through
 * their public APIs and never touches registers or LVGL display internals.
 */
#pragma once

#include <stdint.h>

#include "board_config.h"
#include "lvgl.h"

/* LVGL service timing / task parameters (application layer). */
#define LVGL_TICK_PERIOD_MS         1
/* Raised from 10 KB: under concurrent BT-A2DP encoding + SDSPI IRQs the LVGL
 * flush path overflowed the 10 KB stack and corrupted the adjacent SPI bus
 * background-lock struct, surfacing as a LoadProhibited panic inside the SPI
 * ISR (spi_bus_lock.c:317). 16 KB leaves headroom for partial-refresh and
 * lv_timer_handler(). */
#define LVGL_TASK_STACK_SIZE        (16 * 1024)
/* BELOW the MP3 decode task (PLAYER_TASK_PRIORITY = 8, see player.c).
 * Both tasks are now pinned to different cores (decode: 0, lvgl: 1), so this
 * numeric ordering no longer protects decode from lvgl preemption; it stays
 * so decode outranks any unpinned helper task scheduled on Core 0.
 *
 * This ordering was previously the other way round (LVGL 7 above decode 6)
 * when both tasks shared a core, which starved the decode task and caused
 * the I2S underrun failure: a 48 kHz frame is only 24 ms of audio, so even
 * a few ms of preemption per frame drains the ~256 ms DMA ring within a
 * second — logged as chronic "I2S write gap > 30 ms" and heard as dropouts
 * or silence. The old comment's assumption ("the decode task tolerates being
 * preempted for one full page render") only holds for occasional renders,
 * not for the continuous refresh of an active player page.
 *
 * In that shared-core setup key events and the synchronous render stayed
 * responsive because the decode task blocked on I2S DMA back-pressure for most
 * of each frame. Today the two tasks run on separate cores and do not contend
 * for the same CPU at all.
 *
 * IMPORTANT: this 7 is BELOW the i2s_wr DMA writer (8), which shares Core 1
 * with lvgl. A volume-key repaint at 7 must NOT preempt the writer that feeds
 * the I2S DMA — doing so used to stall it past the PCM ring's ~93 ms slack,
 * drop PCM and sound like a dropout while ramping the volume. Keep lvgl below
 * 8. */
#define LVGL_TASK_PRIORITY          7
#define LVGL_TASK_MIN_DELAY_MS      1
#define LVGL_TASK_MAX_DELAY_MS      16

typedef enum {
    UI_PAGE_PLAYER = 0,
    UI_PAGE_BT,
    UI_PAGE_SETTINGS,
    UI_PAGE_EBOOK_LIST,
    UI_PAGE_EBOOK_READ,
    UI_PAGE_COUNT,
} ui_page_t;

/* Start the LVGL tick timer (1 ms period). */
void ui_start_tick_timer(void);

/* Create the keypad input device and default group. */
lv_group_t *ui_input_init(lv_display_t *display);

/* Build the initial screen and show the first page. */
void ui_create(lv_group_t *group);

/* Periodic UI refresh (called from the main loop). */
void ui_refresh(void);

/* Flush any debounced settings immediately (still defers while audio is
 * PLAYING to protect the I2S/PSRAM path). Called by main on the standby edge
 * so settings survive a power-off after the user stops interacting. */
void ui_settings_flush_force(void);

/* Show a short toast on the hint row from outside the UI component (e.g.
 * low-battery protection handled on the LVGL task). Must be called on the
 * LVGL task. */
void ui_show_toast(const char *msg);
