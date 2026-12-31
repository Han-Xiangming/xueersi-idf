/*
 * Reusable UI components built on the theme primitives.
 *
 * P0 extracts only what was duplicated verbatim in five places: the
 * "cursor + text" list view used by the music source picker, the track list,
 * the Bluetooth device list and the ebook source/book lists. Each copy had its
 * own scroll-window arithmetic, focus recolouring and blank-row handling;
 * they now share one implementation.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "ui_theme.h"

/* Maximum rows any list view shows (MP3 / BT / ebook lists all use 6). */
#define UI_LIST_MAX_ROWS    6

/*
 * A list view owns only its row widgets and geometry — the selection index and
 * the data source stay with the owning page, which is what lets the player,
 * ebook and Bluetooth lists keep their own (very different) update rules.
 */
typedef struct {
    lv_obj_t *row_bg[UI_LIST_MAX_ROWS];   /* focus fill (transparent when not selected) */
    lv_obj_t *cursor[UI_LIST_MAX_ROWS];   /* ">" marker column */
    lv_obj_t *text[UI_LIST_MAX_ROWS];     /* row text (clipped / marquee) */
    int       rows;                       /* visible rows */
    int       row_h;                      /* row pitch in px */
    int       first_y;                    /* y of row 0 */
    int       top;                        /* first visible list index (edge window) */

    /* Paint shadow: what each row currently SHOWS. A row's whole visual state
     * is a function of (blank, selected, text): the focus fill and both text
     * colours are pure functions of `selected`, and the text itself is already
     * change-guarded inside ui_theme_text_set(). Shadowing the two booleans
     * therefore lets ui_list_row() skip the remaining style setters for an
     * unchanged row — LVGL's lv_obj_set_style_*() invalidates unconditionally,
     * even when the value is identical (lv_obj_style.c:
     * lv_obj_refresh_style always invalidates), and ui_list_row() runs for all
     * rows on every repaint (each key press, each external state change).
     * That churn kept the LCD (and with it the shared SPI2 bus) busy for no
     * visible change; a toast no longer forces a repaint every 16 ms.
     * Reset by ui_list_create() (fresh row objects carry the creation-time
     * styles, so a persistent struct must not trust a stale shadow) and by
     * ui_list_invalidate_paint() (list content swapped underneath). */
    bool      painted[UI_LIST_MAX_ROWS];  /* shadow below is valid */
    bool      blank[UI_LIST_MAX_ROWS];    /* row currently shows the cleared state */
    bool      selected[UI_LIST_MAX_ROWS]; /* row currently shows the focus state */
} ui_list_t;

/* Create `rows` cursor+text pairs inside `parent`. Resets the paint shadow:
 * the new row objects carry the creation-time styles, so the first
 * ui_list_row() pass after a (re)build always repaints for real. */
void ui_list_create(ui_list_t *list, lv_obj_t *parent, int rows,
                    int first_y, int row_h);

/* Drop the paint shadow so the next ui_list_row() pass repaints every row for
 * real. Call when the list's CONTENT source changes underneath the rows (SD
 * hotplug, live-scan publish, source switch) — the shadow would otherwise
 * skip the repaint and leave a stale accent on the wrong row. */
void ui_list_invalidate_paint(ui_list_t *list);

/*
 * Edge-scrolling window: index of the first visible row. The window stays put
 * while the selection moves inside the visible rows and only shifts when the
 * selection would leave it, so a press inside the window repaints just the two
 * affected rows instead of scrolling the whole list every time. `rows` is the
 * number of visible rows the window covers (the BT device rows use rows - 1
 * because row 0 is the pinned switch). State lives in list->top; call
 * ui_list_reset_window() when the same widgets start showing a different list.
 */
int ui_list_window_top(ui_list_t *list, int sel, int count, int rows);

/* Reset the edge window to the top (view / source switch, new content). */
void ui_list_reset_window(ui_list_t *list);

/*
 * Move a selection index by `step` inside a list of `count` items, clamped at
 * both ends (no wrap-around — the default of RetroArch's vertical menu
 * navigation and of Android TV / desktop lists; wrapping a long list under a
 * held key jumps the cursor from one end to the other). The sign follows the
 * existing `sel - step` convention (step > 0 = UP). |step| is clamped to
 * count - 1 so a fast repeat stride lands on the opposite end, not past it.
 */
int ui_list_step(int sel, int step, int count);

/* Format the position indicator "sel+1/count" into `buf`. Returns false
 * (empty buffer) while the list fits the window, where it would add nothing. */
bool ui_list_pos_text(char *buf, size_t len, int sel, int count, int rows);

/*
 * Paint one visible row.
 *  - `blank` (a load is in flight) or an out-of-range `idx` clears the row;
 *  - otherwise the cursor shows ">" for the selected row and the row takes the
 *    accent colour.
 * `text` is whatever the caller wants displayed: the page decides whether that
 * is a clipped name or a marquee frame.
 */
void ui_list_row(ui_list_t *list, int row, int idx, int count,
                 const char *text, bool selected, bool blank);

/* ---- Launcher tiles --------------------------------------------------------
 * A `ui_tiles_t` is a fixed array of card slots the launcher page positions on
 * a grid. Each slot owns a background container (corner radius, surface fill,
 * focus border) and a centered text label; the caller draws the icon into the
 * container. Focus is single-selection: the selected tile gets the panel fill,
 * an accent border, and the accent label colour — the same triple-encoding as
 * the lists, so the home screen reads consistently with every other page. */
typedef struct {
    lv_obj_t *bg;        /* tile container (icon + label parent) */
    lv_obj_t *label;     /* centered caption */
} ui_tile_t;

typedef struct {
    int       count;
    ui_tile_t tile[UI_TILE_COUNT];
} ui_tiles_t;

/* Create `count` tiles at the given pixel positions (each w×h). Icons are drawn
 * by the caller into tile[].bg after this returns. */
void ui_tiles_create(ui_tiles_t *t, lv_obj_t *parent, int count,
                     const int x[UI_TILE_COUNT], const int y[UI_TILE_COUNT],
                     int w, int h);

/* Apply the single-selection focus state (sel index, or -1 for none). */
void ui_tiles_set_focus(const ui_tiles_t *t, int count, int sel);
