/*
 * Bluetooth page: sink scan / pair / connect
 *
 * Split out of ui.c (P0 structural refactor). Behaviour and pixel layout
 * are unchanged: page-local state lives here, screen-wide state and the
 * shared helpers come from ui.c via ui_internal.h.
 */
#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/param.h>
#include <sys/stat.h>

#include "audio.h"
#include "battery.h"
#include "bluetooth_audio.h"
#include "board_config.h"
#include "buttons.h"
#include "ebook.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "lcd.h"
#include "lvgl.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "player.h"
#include "sd.h"
#include "ui.h"
#include "ui_internal.h"
#include "ui_strings.h"
#include "ui_theme.h"
#include "ui_widgets.h"

/* NVS namespace/key for the Bluetooth master switch (reuses the "bt_on" key
 * the settings page used to own, so a previously-saved preference carries
 * over). */
#define UI_NVS_NS  "ui_cfg"
#define UI_NVS_BT  "bt_on"

/* Bluetooth sink picker: same 6-row list layout as the MP3 page, but with a
 * pinned master-switch row at the top (index 0). Device rows follow at
 * index 1..N, so a device's real list index is (s_bt_sel - 1). */
static int  s_bt_sel;
/* Bluetooth master switch: radio up/down. Persisted; off by default so the
 * device stays silent at boot (the stack is brought up lazily on page entry
 * when this is true). */
static bool s_bt_on;

/* User-facing "Bluetooth is on" state (the master switch). Exposed so the
 * persistent title-bar status icon can follow it on every page. */
bool ui_bt_is_on(void)
{
    return s_bt_on;
}

/* BT switch state changed during playback: the NVS commit is deferred until
 * playback stops, because a flash write stalls the PSRAM bus mid-stream. */
static bool s_bt_save_pending;
static void ui_bt_save_master(void);   /* defined below, used by ui_refresh_bt */
/* Snapshot of the BT device list so the UI does not re-format device names
 * (incl. the MAC-address fallback) on every 16 ms tick. Refreshed only when
 * bluetooth_audio_device_version() advances. */
static uint32_t s_bt_list_ver;
static int      s_bt_list_cnt;
static char     s_bt_list_name[BT_MAX_DEVICES][BT_DEV_NAME_LEN];
void ui_build_bt(lv_obj_t *page)
{
    s_bt_sel = 0;

    /* Restore the persisted master switch. Off by default (silent at boot);
     * the radio is only powered up below if the switch is on. */
    s_bt_on = false;
    nvs_handle_t h;
    if (nvs_open(UI_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        int32_t v = 0;
        if (nvs_get_i32(h, UI_NVS_BT, &v) == ESP_OK) {
            s_bt_on = (v != 0);
        }
        nvs_close(h);
    }

    if (s_bt_on) {
        /* Lazily bring the stack up (idempotent) and scan once on entry;
         * SELECT re-scans. */
        bluetooth_audio_enable();
        bluetooth_audio_scan_start();
    } else {
        /* Ensure the radio is down if it was left up by a previous session. */
        bluetooth_audio_disable();
    }

    ui_list_create(&s_ui.bt_list, page, UI_LIST_ROWS, UI_LIST_FIRST_Y, UI_ROW_H_LIST);

    s_ui.bt_status = ui_theme_label(page, s_bt_on ? UI_STR_BT_SCAN : UI_STR_BT_OFF,
                                    196, UI_COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
    s_ui.hint = ui_theme_label(page,
                     s_bt_on ? UI_STR_BT_ON_HINT : UI_STR_BT_OFF_HINT,
                     UI_LEGEND_Y, UI_COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
}

void ui_refresh_bt(void)
{
        /* Commit a switch change made during playback now that the PSRAM bus
         * is idle. Runs every UI tick, so the write lands as soon as the
         * track ends or is stopped. */
        if (s_bt_save_pending && player_flash_write_allowed()) {
            s_bt_save_pending = false;
            ui_bt_save_master();
        }

        /* Row 0 is the pinned master switch; below it live the device rows. */
        {
            static char sw[32];
            snprintf(sw, sizeof(sw), UI_STR_BT_LABEL "     %s",
                     s_bt_on ? UI_STR_BT_ON : UI_STR_BT_SWITCH_OFF);
            ui_list_row(&s_ui.bt_list, 0, 0, 1, sw, (s_bt_sel == 0), false);
        }

        if (!s_bt_on) {
            /* Radio off: hide the device list and say so. */
            for (int i = 1; i < UI_LIST_ROWS; i++) {
                ui_list_row(&s_ui.bt_list, i, -1, 0, "", false, true);
            }
            ui_theme_text_set(s_ui.bt_status, UI_STR_BT_OFF);
            ui_set_hint(UI_STR_BT_OFF_HINT);
            return;
        }

        int count = bluetooth_audio_device_count();
        int total = 1 + count;
        if (s_bt_sel > total - 1) {
            s_bt_sel = total - 1;
        }
        if (s_bt_sel < 0) {
            s_bt_sel = 0;
        }

        /* Refresh the cached device list only when bluetooth_audio says it changed
         * (a device added, or a nameless device's name arrived). This avoids
         * re-formatting the MAC-address fallback string for every visible row
         * on every 16 ms tick. */
        uint32_t ver = bluetooth_audio_device_version();
        if (ver != s_bt_list_ver) {
            s_bt_list_ver = ver;
            s_bt_list_cnt = count;
            for (int i = 0; i < count && i < BT_MAX_DEVICES; i++) {
                strncpy(s_bt_list_name[i], bluetooth_audio_device_name(i),
                        BT_DEV_NAME_LEN - 1);
                s_bt_list_name[i][BT_DEV_NAME_LEN - 1] = '\0';
            }
            /* The rows' data source changed underneath them: drop the paint
             * shadow so every row repaints for real (the cached names alone
             * would not re-assert a row whose text happens to be unchanged). */
            ui_list_invalidate_paint(&s_ui.bt_list);
        }

        /* Devices occupy list rows 1..(UI_LIST_ROWS-1); the switch stays pinned at
         * row 0. The device selection index is (s_bt_sel - 1). */
        int dev_sel = s_bt_sel - 1;
        int dev_top = ui_list_window_top(&s_ui.bt_list, dev_sel, count,
                                         UI_LIST_ROWS - 1);
        for (int i = 1; i < UI_LIST_ROWS; i++) {
            int idx = dev_top + (i - 1);
            const int sel = (dev_sel == idx);
            if (idx < count) {
                const char *nm = (idx < s_bt_list_cnt && idx < BT_MAX_DEVICES)
                                 ? s_bt_list_name[idx]
                                 : bluetooth_audio_device_name(idx);
                ui_list_row(&s_ui.bt_list, i, idx, count, nm, sel, false);
            }
            else {
                ui_list_row(&s_ui.bt_list, i, -1, 0, "", false, true);
            }
        }

        if (bluetooth_audio_is_connected()) {
            char st[28];
            snprintf(st, sizeof(st), UI_STR_BT_CONNECTED " %s",
                     bluetooth_audio_peer_name());
            st[27] = '\0';
            ui_theme_text_set(s_ui.bt_status, st);
            ui_set_hint(UI_STR_BT_CONN_HINT);
            /* Connected sink takes over output: explicitly flip the route so
             * decoded audio goes to Bluetooth instead of the speaker. */
            hw_audio_set_route(AUDIO_ROUTE_BT);
        }
        else if (bluetooth_audio_pair_state() == BT_PAIR_PAIRING) {
            /* Just Works: no code to verify. A passkey is only shown when a
             * non-conforming peer forced numeric comparison (informational). */
            char st[28];
            if (bluetooth_audio_passkey() != 0) {
                snprintf(st, sizeof(st), UI_STR_BT_PAIRCODE " %06u",
                         (unsigned)bluetooth_audio_passkey());
            } else {
                snprintf(st, sizeof(st), UI_STR_BT_PAIRING " %s",
                         bluetooth_audio_peer_name());
            }
            st[27] = '\0';
            ui_theme_text_set(s_ui.bt_status, st);
            ui_set_hint(UI_STR_BT_PAIR_HINT);
        }
        else if (bluetooth_audio_pair_state() == BT_PAIR_CONNECTING) {
            uint8_t rc = bluetooth_audio_retry_count();
            uint8_t rm = bluetooth_audio_retry_max();
            char st[28];
            if (rc > 0) {
                snprintf(st, sizeof(st), UI_STR_BT_RETRY " %u/%u",
                         (unsigned)rc, (unsigned)rm);
            } else {
                snprintf(st, sizeof(st), UI_STR_BT_PAIRING " %s",
                         bluetooth_audio_peer_name());
            }
            st[27] = '\0';
            ui_theme_text_set(s_ui.bt_status, st);
            ui_set_hint(UI_STR_BT_LINK_HINT);
        }
        else if (bluetooth_audio_pair_state() == BT_PAIR_FAIL) {
            ui_theme_text_set(s_ui.bt_status, UI_STR_BT_PAIRFAIL);
            ui_set_hint(UI_STR_BT_FAIL_HINT);
        }
        else if (bluetooth_audio_is_scanning()) {
            char st[28];
            snprintf(st, sizeof(st), UI_STR_BT_SCAN " %d", count);
            st[27] = '\0';
            ui_theme_text_set(s_ui.bt_status, st);
            ui_set_hint(UI_STR_BT_ON_HINT);
        }
        else {
            if (count) {
                char st[32];
                char pos[16];
                if (s_bt_sel > 0 &&
                    ui_list_pos_text(pos, sizeof(pos), dev_sel, count,
                                     UI_LIST_ROWS - 1)) {
                    snprintf(st, sizeof(st), "%d " UI_STR_BT_DEVICES " %s",
                             count, pos);
                }
                else {
                    snprintf(st, sizeof(st), "%d " UI_STR_BT_DEVICES, count);
                }
                st[31] = '\0';
                ui_theme_text_set(s_ui.bt_status, st);
            }
            else {
                ui_theme_text_set(s_ui.bt_status, UI_STR_BT_NODATA);
            }
            ui_set_hint(count ? UI_STR_BT_ON_HINT : UI_STR_BT_SCAN_HINT);
        }
}

/* Toggle the Bluetooth master switch. ON powers the radio up and scans; OFF
 * disconnects (bluetooth_audio_disable() tears the link down safely) and powers
 * the controller off. Persisted so the choice survives reboot. */
/* Persist the master switch. Called only when no track is playing: an NVS
 * commit disables the flash cache and stalls both cores / PSRAM traffic. */
static void ui_bt_save_master(void)
{
    nvs_handle_t h;
    if (nvs_open(UI_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, UI_NVS_BT, s_bt_on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void ui_bt_toggle_master(void)
{
    s_bt_on = !s_bt_on;
    if (s_bt_on) {
        bluetooth_audio_enable();
        bluetooth_audio_scan_start();
        set_action(UI_STR_BT_POWER_ON);
    } else {
        bluetooth_audio_disable();
        set_action(UI_STR_BT_POWER_OFF);
        s_bt_sel = 0;   /* keep the highlight on the switch row */
    }
    if (!player_flash_write_allowed()) {
        s_bt_save_pending = true;   /* ui_refresh_bt() commits once idle */
    } else {
        ui_bt_save_master();
    }
    ui_refresh();
}

void ui_bt_action(void)
{
        if (s_bt_sel == 0) {
            /* Master switch row: flip the radio on/off. */
            ui_bt_toggle_master();
            return;
        }
        /* Device row: real device index is (s_bt_sel - 1). */
        int dev_idx = s_bt_sel - 1;
        if (bluetooth_audio_is_connected()) {
            set_action("断开中");
            bluetooth_audio_disconnect();
            /* Return output to the speaker immediately (the route is explicit;
             * we don't wait for the link to actually drop). */
            hw_audio_set_route(AUDIO_ROUTE_SPEAKER);
        }
        else if (bluetooth_audio_device_count() > 0) {
            set_action("连接中");
            if (!bluetooth_audio_connect_index(dev_idx)) {
                set_action("连接失败");
            }
        }
        else {
            set_action("按Select扫描");
        }
}

void ui_bt_adjust(int step)
{
        if (!s_bt_on) {
            return;     /* only the switch row exists */
        }
        int count = bluetooth_audio_device_count();
        int total = 1 + count;
        s_bt_sel = ui_list_step(s_bt_sel, step, total);
}

/* Select: start a fresh sink scan (only meaningful when the radio is on). */
void ui_bt_select(void)
{
    if (!s_bt_on) {
        return;
    }
    bluetooth_audio_scan_start();
    set_action(UI_STR_BT_SCAN);
}

void ui_bt_reset_paint(void)
{
    /* The BT list is rebuilt on entry; nothing else to reset here. */
}
