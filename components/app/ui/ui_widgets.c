/*
 * Reusable UI components. See ui_widgets.h.
 */
#include <stdio.h>

#include "ui_widgets.h"

void ui_list_create(ui_list_t *list, lv_obj_t *parent, int rows,
                    int first_y, int row_h)
{
    if (rows > UI_LIST_MAX_ROWS) {
        rows = UI_LIST_MAX_ROWS;
    }
    list->rows   = rows;
    list->row_h  = row_h;
    list->first_y = first_y;
    list->top    = 0;

    for (int i = 0; i < UI_LIST_MAX_ROWS; i++) {
        list->row_bg[i] = NULL;
        list->cursor[i] = NULL;
        list->text[i]   = NULL;
        list->painted[i]   = false;   /* fresh objects: shadow is stale */
        list->blank[i]     = false;
        list->selected[i]  = false;
    }

    for (int i = 0; i < rows; i++) {
        const int y = first_y + i * row_h;

        /* Row container carrying the focus fill. Transparent until the row is
         * selected; the cursor and the text live inside it, so their
         * coordinates are row-relative. */
        lv_obj_t *row = lv_obj_create(parent);
        lv_obj_remove_style_all(row);
        lv_obj_set_pos(row, 0, y);
        lv_obj_set_size(row, UI_SCREEN_W, row_h);
        lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
        /* The 16px font's line_height (30) is taller than most row heights, and
         * LVGL clips children to the parent by default — which would shave the
         * bottom of every label. Let the text paint past the row box; it stays
         * inside the screen and never reaches the next row. */
        lv_obj_add_flag(row, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
        list->row_bg[i] = row;

        /* Cursor column: accent-coloured, shows ">" on the selection. */
        lv_obj_t *cur = lv_label_create(row);
        lv_label_set_text(cur, " ");
        lv_obj_set_pos(cur, 6, 0);
        lv_obj_set_style_text_font(cur, UI_FONT, 0);
        lv_obj_set_style_text_color(cur, ui_theme_color(UI_COLOR_ACCENT), 0);
        list->cursor[i] = cur;

        lv_obj_t *txt = lv_label_create(row);
        lv_label_set_long_mode(txt, LV_LABEL_LONG_MODE_CLIP);
        lv_obj_set_size(txt, UI_LIST_TEXT_W, LV_SIZE_CONTENT);
        lv_obj_set_pos(txt, 16, 0);
        lv_obj_set_style_text_font(txt, UI_FONT, 0);
        lv_obj_set_style_text_color(txt, ui_theme_color(UI_COLOR_TEXT_DIM), 0);
        list->text[i] = txt;
    }
}

/* Drop the paint shadow: the next ui_list_row() pass repaints every row for
 * real. Used when the list content is swapped underneath live rows. */
void ui_list_invalidate_paint(ui_list_t *list)
{
    if (list == NULL) {
        return;
    }
    for (int i = 0; i < UI_LIST_MAX_ROWS; i++) {
        list->painted[i] = false;
    }
}

/* Paint the focus fill under one row. Triple-encoded on purpose (fill +
 * ">" cursor + accent text): with no touchscreen the fill is what the eye
 * catches first when scrolling a list. */
static void ui_list_row_focus(ui_list_t *list, int row, bool on)
{
    lv_obj_t *bg = list->row_bg[row];
    if (bg == NULL) {
        return;
    }
    if (on) {
        lv_obj_set_style_bg_color(bg, ui_theme_color(UI_COLOR_PANEL), 0);
        lv_obj_set_style_bg_opa(bg, LV_OPA_COVER, 0);
    }
    else {
        lv_obj_set_style_bg_opa(bg, LV_OPA_TRANSP, 0);
    }
}

int ui_list_window_top(ui_list_t *list, int sel, int count, int rows)
{
    if (list == NULL || rows < 1) {
        return 0;
    }
    int max_top = count - rows;
    if (max_top < 0) {
        max_top = 0;
    }
    int top = list->top;
    if (top > max_top) {
        top = max_top;
    }
    if (top < 0) {
        top = 0;
    }
    /* Hysteresis: only shift the window when the selection would leave it. */
    if (sel < top) {
        top = sel;
    }
    else if (sel >= top + rows) {
        top = sel - rows + 1;
    }
    if (top > max_top) {
        top = max_top;
    }
    if (top < 0) {
        top = 0;
    }
    list->top = top;
    return top;
}

void ui_list_reset_window(ui_list_t *list)
{
    if (list != NULL) {
        list->top = 0;
    }
}

int ui_list_step(int sel, int step, int count)
{
    if (count <= 1) {
        return 0;
    }
    if (step > count - 1) {
        step = count - 1;
    }
    else if (step < -(count - 1)) {
        step = -(count - 1);
    }
    int next = sel - step;
    if (next < 0) {
        next = 0;
    }
    if (next > count - 1) {
        next = count - 1;
    }
    return next;
}

bool ui_list_pos_text(char *buf, size_t len, int sel, int count, int rows)
{
    if (buf == NULL || len == 0) {
        return false;
    }
    buf[0] = '\0';
    if (count <= 0 || count <= rows) {
        return false;
    }
    if (sel < 0) {
        sel = 0;
    }
    if (sel >= count) {
        sel = count - 1;
    }
    snprintf(buf, len, "%d/%d", sel + 1, count);
    return true;
}

void ui_list_row(ui_list_t *list, int row, int idx, int count,
                 const char *text, bool selected, bool blank)
{
    if (list == NULL || row < 0 || row >= list->rows) {
        return;
    }
    lv_obj_t *cur = list->cursor[row];
    lv_obj_t *txt = list->text[row];

    const bool is_blank = (blank || idx < 0 || idx >= count);
    /* A blank row always shows the cleared (unfocused) state, whatever the
     * caller passed for `selected`. */
    const bool want_sel = is_blank ? false : selected;

    /* Change-guard (see the shadow documentation in ui_widgets.h): skip the
     * style setters when the row already shows exactly this state. Only the
     * text can still differ, and ui_theme_text_set() compares it. Without
     * this, every repaint invalidated all six rows and the shared SPI2 bus
     * paid for it (a toast used to force one every 16 ms). */
    if (list->painted[row] && list->blank[row] == is_blank &&
        list->selected[row] == want_sel) {
        if (is_blank) {
            ui_theme_text_set(cur, " ");
            ui_theme_text_set(txt, "");
        }
        else {
            ui_theme_text_set(cur, selected ? ">" : " ");
            ui_theme_text_set(txt, text ? text : "");
        }
        return;
    }

    if (is_blank) {
        ui_list_row_focus(list, row, false);
        ui_theme_text_set(cur, " ");
        ui_theme_text_set(txt, "");
    }
    else {
        ui_list_row_focus(list, row, selected);
        ui_theme_text_set(cur, selected ? ">" : " ");
        /* The two colours are pure functions of `selected`, so the shadow
         * above covers the old "recolour every pass" rule: a selection move
         * flips the shadow on both affected rows, and a content swap goes
         * through ui_list_invalidate_paint(). */
        ui_theme_set_color(cur, UI_COLOR_ACCENT);
        ui_theme_set_color(txt, selected ? UI_COLOR_ACCENT : UI_COLOR_TEXT_DIM);
        ui_theme_text_set(txt, text ? text : "");
    }

    list->painted[row]  = true;
    list->blank[row]    = is_blank;
    list->selected[row] = want_sel;
}

/* ---- Launcher tiles --------------------------------------------------------- */

void ui_tiles_create(ui_tiles_t *t, lv_obj_t *parent, int count,
                     const int x[UI_TILE_COUNT], const int y[UI_TILE_COUNT],
                     int w, int h)
{
    if (t == NULL || parent == NULL) {
        return;
    }
    t->count = count;
    for (int i = 0; i < count; i++) {
        lv_obj_t *bg = lv_obj_create(parent);
        lv_obj_remove_style_all(bg);
        lv_obj_set_pos(bg, x[i], y[i]);
        lv_obj_set_size(bg, w, h);
        lv_obj_set_style_radius(bg, 8, 0);
        lv_obj_set_style_bg_color(bg, ui_theme_color(UI_COLOR_SURFACE), 0);
        lv_obj_set_style_bg_opa(bg, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(bg, ui_theme_color(UI_COLOR_LINE), 0);
        lv_obj_set_style_border_width(bg, 1, 0);
        lv_obj_clear_flag(bg, LV_OBJ_FLAG_SCROLLABLE);
        t->tile[i].bg = bg;

        lv_obj_t *lab = lv_label_create(bg);
        lv_label_set_text(lab, "");
        lv_obj_set_pos(lab, 0, UI_TILE_LABEL_Y);
        lv_obj_set_size(lab, w, LV_SIZE_CONTENT);
        lv_obj_set_style_text_font(lab, UI_FONT, 0);
        lv_obj_set_style_text_color(lab, ui_theme_color(UI_COLOR_TEXT_DIM), 0);
        lv_obj_set_style_text_align(lab, LV_TEXT_ALIGN_CENTER, 0);
        t->tile[i].label = lab;
    }
}

void ui_tiles_set_focus(const ui_tiles_t *t, int count, int sel)
{
    if (t == NULL) {
        return;
    }
    for (int i = 0; i < count; i++) {
        lv_obj_t *bg = t->tile[i].bg;
        if (i == sel) {
            lv_obj_set_style_bg_color(bg, ui_theme_color(UI_COLOR_PANEL), 0);
            lv_obj_set_style_bg_opa(bg, LV_OPA_COVER, 0);
            lv_obj_set_style_border_color(bg, ui_theme_color(UI_COLOR_ACCENT), 0);
            lv_obj_set_style_border_width(bg, 2, 0);
            lv_obj_set_style_text_color(t->tile[i].label, ui_theme_color(UI_COLOR_ACCENT), 0);
        }
        else {
            lv_obj_set_style_bg_color(bg, ui_theme_color(UI_COLOR_SURFACE), 0);
            lv_obj_set_style_bg_opa(bg, LV_OPA_COVER, 0);
            lv_obj_set_style_border_color(bg, ui_theme_color(UI_COLOR_LINE), 0);
            lv_obj_set_style_border_width(bg, 1, 0);
            lv_obj_set_style_text_color(t->tile[i].label, ui_theme_color(UI_COLOR_TEXT_DIM), 0);
        }
    }
}
