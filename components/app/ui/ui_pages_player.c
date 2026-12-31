/*
 * Music player page: source picker, track list, floating control panel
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

/* 4 KB of song names is UI-only data: keep it in external PSRAM so it does
 * not compete with the Bluetooth stack for internal DRAM. */
static int s_mp3_count;
static int s_mp3_sel;
/* True from the moment we leave the source picker to load a (sub)folder until
 * that specific load finishes. While set, the track list deliberately shows a
 * "loading" placeholder instead of whatever stale playlist s_playlist still
 * holds — otherwise we'd flash the *previous* folder's contents for one frame
 * before the background scan publishes the new list. Cleared when the load
 * completes (player_scan_busy() goes false). */
static bool s_mp3_loading;

/* Playlist "source" picker: before showing the track list, the user picks a
 * source — <ALL> (whole /sdcard/Music tree) or one sub-folder directly under
 * /sdcard/Music. The chosen source determines which directory player_load()
 * scans. The player layer is source-agnostic (it scans any root; the default
 * boot scan is the whole card via PLAYER_ROOT), but this picker only exposes
 * the /sdcard/Music subtree for user convenience. The track ORDER within a
 * source is fixed (sorted name) and cannot be changed at runtime — there is
 * deliberately no reorder UI; only a fresh load may change it (by rescanning
 * the filesystem). */
typedef enum {
    PV_SOURCE = 0,   /* picking a source: <ALL> + folders */
    PV_LIST,         /* browsing/playing the loaded playlist */
} player_view_t;

/* Floating playback panel geometry. Kept here (not in ui_theme.h) because it
 * is panel-internal layout, shared only by build and the button-row maths —
 * previously 296 appeared twice as a literal and could drift. */
#define UI_PANEL_X       12
#define UI_PANEL_Y       64
#define UI_PANEL_W       296
#define UI_PANEL_H       136
#define UI_PANEL_NAME_W  190   /* track-title box; long names marquee inside it */

#define SRC_MAX 128
/* UI-only source list data (~72 KB): keep it in external PSRAM (EXT_RAM_BSS)
 * so it does not compete with the Bluetooth stack for internal DRAM. */
EXT_RAM_BSS_ATTR static char s_src_list[SRC_MAX][MP3_NAME_LEN];  /* folder names; [0]="" => <ALL> */
EXT_RAM_BSS_ATTR static char s_src_path[SRC_MAX][PLAYER_PATH_LEN];/* absolute dir path per entry */
static int      s_src_count;
static int      s_src_sel;
static bool     s_src_truncated;   /* >SRC_MAX-1 top-level folders were found */

/* <ALL> duplicate-name tags. One short first-level directory per track,
 * rebuilt only when a new playlist snapshot is published (never on every
 * 16 ms refresh). PSRAM: 256 * 48 bytes, not on the 10 KB LVGL task stack. */
EXT_RAM_BSS_ATTR static char s_pl_dup_dir[PLAYER_SCAN_MAX][UI_DUP_TAG_MAX];
static uint32_t s_pl_dup_ver;
static int      s_pl_dup_count = -1;
static bool     s_pl_dup_ready;

static player_view_t s_pv = PV_SOURCE;
static int      s_paint_src_sel = -1;
static ui_marquee_t s_mp3_mq;
static ui_marquee_t s_prog_mq;
/* Status-row layout. Idle shows ONE centered message across the whole
 * 304 px line; playing splits the row into a left marquee column (the
 * track name) and a right column (the elapsed/duration readout). The
 * split is a one-off resize on the idle <-> playing transition, not a
 * per-frame change, so it costs nothing while playback runs. */
static bool s_prog_playing = false;
static int s_paint_mp3_sel  = -1;
static int s_paint_mp3_top  = -1;

/* ←→ long-press seek while a track is loaded (industry-standard tap=skip /
 * hold=scrub pattern). A press no longer skips immediately: the first LVGL
 * key event only records a pending direction; ui_player_lr_tick() (16 ms UI
 * tick) resolves it — release before UI_LR_SEEK_ENTER_MS = track skip as
 * before, hold past the threshold = continuous seek with accelerating steps
 * (5 s → 10 s → 30 s, interval 110 → 70 → 40 ms). The target is accumulated
 * locally ONLY (deferred commit, the mobile-player convention): the hold
 * never posts a seek, so audio plays through the old position undisturbed;
 * releasing commits player_seek() once at the final target. Committing on
 * release also sidesteps the read-back problem: player_seek() posts to the
 * decode task and lands at the next frame boundary, so player_progress()
 * would still report the OLD position while a seek is in flight. */
#define UI_LR_SEEK_ENTER_MS  450   /* hold this long to enter seek mode */
static int8_t   s_lr_pending_dir;    /* 0 = none, ±1 while awaiting resolution */
static uint32_t s_lr_press_ms;
static bool     s_lr_seek_mode;
static int8_t   s_lr_seek_dir;
static uint16_t s_lr_seek_pm;        /* pending target, 0..1000 permille */
static uint32_t s_lr_seek_dur;       /* duration snapshot for ±s → permille */
static uint32_t s_lr_seek_gen;       /* song generation when seek started */
static uint32_t s_lr_seek_start_ms;
static uint32_t s_lr_seek_last_ms;
/* Post-release pin: after the committed seek, keep painting s_lr_seek_pm
 * until the decode task applies it (player_seek_pending()). Without the pin
 * the bar/time fall back to the stale decoded position for the landing
 * window and visibly jump — worst on a backward seek, where the old
 * position sits ahead of the target. */
static bool     s_lr_commit_pin;
/* Progress-bar paint shadow: the bar is only written when the permille moves,
 * same pattern as the panel bar's s_panel_prog_painted. */
static int s_lr_bar_painted = -1;

/* Switch the status row between the idle layout (one full-width centered
 * message) and the playing layout (left name column + right time column). */
static void ui_prog_layout(bool playing)
{
    if (!s_ui.pl_prog || !s_ui.pl_prog_time) {
        return;                         /* page not built (yet) */
    }
    if (s_prog_playing == playing) {
        return;
    }
    s_prog_playing = playing;
    if (playing) {
        lv_obj_set_width(s_ui.pl_prog, PROG_NAME_W);
        lv_obj_set_style_text_align(s_ui.pl_prog, LV_TEXT_ALIGN_LEFT, 0);
        lv_obj_clear_flag(s_ui.pl_prog_time, LV_OBJ_FLAG_HIDDEN);
    }
    else {
        lv_obj_set_width(s_ui.pl_prog, UI_TEXT_W);
        lv_obj_set_style_text_align(s_ui.pl_prog, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_add_flag(s_ui.pl_prog_time, LV_OBJ_FLAG_HIDDEN);
        s_prog_mq.scrolling = false;
    }
}

/* Idle/status message: one centered line across the whole status row. */
static void ui_pl_prog(const char *text)
{
    ui_prog_layout(false);
    ui_theme_text_set(s_ui.pl_prog, text);
    /* Idle: the position bar has nothing to show — hide it and drop the
     * paint shadow so the next playback starts with a clean first paint. */
    if (s_ui.pl_bar != NULL &&
        !lv_obj_has_flag(s_ui.pl_bar, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(s_ui.pl_bar, LV_OBJ_FLAG_HIDDEN);
        s_lr_bar_painted = -1;
    }
}

/* UI source-picker root: the user picks a music source from the FOLDERS
 * directly under /sdcard/Music. Each sub-folder is one selectable source;
 * <ALL> (entry 0) scans the whole /sdcard/Music tree. This is a UI-level
 * convenience rooted here; the player layer itself scans any root it is given
 * (see PLAYER_ROOT in player.h — its default boot scan is the whole card). */
#define MUSIC_ROOT PLAYER_ROOT "/Music"

/* Discover playlist sources: <ALL> (every .mp3 under /sdcard/Music, recursive)
 * plus each sub-directory directly under /sdcard/Music (one source each).
 * Fills s_src_list[] / s_src_path[]; entry 0 is the whole-Music pseudo-source.
 * Re-run each time the player page is (re)built so a newly added folder shows
 * up. */
static void ui_discover_sources(void)
{
    s_src_count = 0;
    /* Entry 0: all of /sdcard/Music (recursive). */
    s_src_list[0][0] = '\0';                 /* empty name => render as "<ALL>" */
    snprintf(s_src_path[0], sizeof(s_src_path[0]), "%s", MUSIC_ROOT);

    s_src_truncated = false;
    DIR *d = opendir(MUSIC_ROOT);
    if (d != NULL) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            const char *fn = e->d_name;
            if (fn[0] == '.') {
                continue;
            }
            char child[PLAYER_PATH_LEN];
            snprintf(child, sizeof(child), "%s/%s", MUSIC_ROOT, fn);
            struct stat st;
            if (stat(child, &st) != 0 || !S_ISDIR(st.st_mode)) {
                continue;                    /* only sub-directories are sources */
            }
            if (s_src_count >= SRC_MAX - 1) {
                s_src_truncated = true;      /* counted but not stored */
                continue;
            }
            int idx = s_src_count + 1;
            /* snprintf (not strncpy) so the buffer is always NUL-terminated and
             * GCC's -Wstringop-truncation stays quiet (fn is d_name, 255 bytes). */
            snprintf(s_src_list[idx], sizeof(s_src_list[idx]), "%s", fn);
            snprintf(s_src_path[idx], sizeof(s_src_path[idx]), "%s", child);
            s_src_count = idx;
        }
        closedir(d);
    }
    s_src_count = (s_src_count == 0) ? 1 : s_src_count + 1;  /* ensure <ALL> present */
    if (s_src_sel >= s_src_count) {
        s_src_sel = 0;
    }
}

/* Rebuild the per-track directory tags for the current snapshot. Only the
 * <ALL> source (index 0) can contain the same basename in different folders,
 * so sub-folder views keep every tag empty and their labels unchanged. */
static void ui_pl_refresh_dup_tags(void)
{
    const uint32_t ver = player_scan_version();
    const int count = player_scan_count();
    if (s_pl_dup_ready && s_pl_dup_ver == ver && s_pl_dup_count == count) {
        return;
    }

    memset(s_pl_dup_dir, 0, sizeof(s_pl_dup_dir));
    if (s_src_sel == 0 && count > 1) {
        for (int i = 0; i < count; i++) {
            const char *name_i = player_scan_name(i);
            bool dup = false;
            for (int j = 0; j < count; j++) {
                if (i != j && strcasecmp(name_i, player_scan_name(j)) == 0) {
                    dup = true;
                    break;
                }
            }
            if (dup) {
                ui_dup_dir(s_pl_dup_dir[i], sizeof(s_pl_dup_dir[i]),
                           player_scan_path(i), MUSIC_ROOT);
            }
        }
    }
    s_pl_dup_ready = true;
    s_pl_dup_ver = ver;
    s_pl_dup_count = count;
}

static const char *ui_pl_dir(int idx)
{
    return (idx >= 0 && idx < PLAYER_SCAN_MAX) ? s_pl_dup_dir[idx] : "";
}

/* Display label for one track: stripped name, plus "[dir]" only for entries
 * whose basename is duplicated somewhere else in the current <ALL> list. */
static void ui_pl_label(int idx, char *dst, size_t dst_size, int max_w)
{
    ui_dup_label(dst, dst_size, max_w, strip_ext(player_scan_name(idx)),
                 ui_pl_dir(idx));
}

void ui_build_player(lv_obj_t *page)
{
    s_mp3_sel = 0;
    s_src_sel = 0;
    s_pl_dup_ready = false;
    s_pv = PV_SOURCE;
    /* Prefer the on-card playlist cache so the list shows instantly; only fall
     * back to a real scan (which rewrites the cache) when no cache exists —
     * never blocks the UI on the FATFS walk. */
    player_scan_with_cache();
    /* If the cache was missing, a background scan is now in flight. Suppress
     * any stale list in the track view until it publishes, so we don't flash
     * the previous folder's contents. (The source picker is unaffected;
     * s_mp3_loading only gates the PV_LIST rows.) */
    if (player_scan_busy()) {
        s_mp3_loading = true;
    }
    ui_discover_sources();

    /* 6 shared list rows: the source picker and the track list reuse them.
     * Row pitch is 1px tighter than the other pages (25 vs 26): the 30px
     * font line box makes the last row's ink reach ~y=190 with pitch 26,
     * which would collide with the y=188 progress bar below. 25px keeps
     * six rows, ends the last row's ink at ~y=185 and frees the band. */
    ui_list_create(&s_ui.pl_list, page, UI_LIST_ROWS, UI_LIST_FIRST_Y,
                   UI_ROW_H_LIST - 1);

    /* Status row (y=196): the track name on the left (marquee, may scroll)
     * and the elapsed/duration readout right-aligned on the right. They are
     * two separate objects, so a long name can never collide with the time.
     *
     * The row starts in the IDLE geometry — one full-width centered message
     * and a hidden time column — because ui_prog_layout() only acts on a
     * state CHANGE. Creating it in any other geometry would leave the first
     * paint inconsistent with s_prog_playing (and with the page rebuild that
     * recreated these objects). */
    s_prog_playing = false;        /* the row starts in the idle geometry */
    s_ui.pl_prog = ui_theme_label_at(page, UI_STR_SEL_MUSIC, UI_PAGE_MARGIN,
                                     196, UI_TEXT_W, UI_COLOR_TEXT_DIM,
                                     LV_TEXT_ALIGN_CENTER);
    s_ui.pl_prog_time = ui_theme_label_at(page, "--:--/--:--",
                                          UI_PAGE_MARGIN + PROG_NAME_W,
                                          196, PROG_TIME_W, UI_COLOR_TEXT_DIM,
                                          LV_TEXT_ALIGN_RIGHT);
    lv_obj_add_flag(s_ui.pl_prog_time, LV_OBJ_FLAG_HIDDEN);
    /* 4px playback-position bar in the band between the list bottom (last
     * row ink ends ~y=185 with the 25px player-page row pitch) and the
     * status row (ink starts ~y=200). Both neighbours' 30px font line boxes
     * eat into their nominal boxes, so this is the only clean band on the
     * page. Hidden while idle, shown and fed from ui_player_prog_marquee()
     * while a track is loaded. Same accent/line tokens as the panel bar. */
    s_ui.pl_bar = lv_bar_create(page);
    lv_obj_set_pos(s_ui.pl_bar, UI_PAGE_MARGIN, 188);
    lv_obj_set_size(s_ui.pl_bar, UI_TEXT_W, 4);
    lv_bar_set_range(s_ui.pl_bar, 0, 1000);   /* player_progress permille */
    lv_bar_set_value(s_ui.pl_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_radius(s_ui.pl_bar, 2, 0);
    lv_obj_set_style_bg_color(s_ui.pl_bar, lv_color_hex(UI_COLOR_LINE), 0);
    lv_obj_set_style_bg_color(s_ui.pl_bar, lv_color_hex(UI_COLOR_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_ui.pl_bar, 2, LV_PART_INDICATOR);
    lv_obj_add_flag(s_ui.pl_bar, LV_OBJ_FLAG_HIDDEN);
    s_ui.hint = ui_theme_label(page, UI_STR_HINT_NAV, UI_LEGEND_Y, UI_COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
}

/* ------------------------------------------------------------------ */
/* Floating playback control panel (MENU key)                          */
/* ------------------------------------------------------------------ */

/* Panel controls: prev / play-pause / next / stop / repeat-mode toggle. */
#define PLAYER_PANEL_NBTN 5

/* Width of a label in px: every glyph in lv_font_cn_16 is 16 px wide and
 * every label here is pure CJK, so counting UTF-8 characters (skipping the
 * 0b10xxxxxx continuation bytes) gives the exact width without font metrics. */
static int ui_label_width_px(const char *s)
{
    int n = 0;
    while (*s != '\0') {
        if ((*s & 0xC0) != 0x80) {
            n++;
        }
        s++;
    }
    return n * 16;
}

/* Short name of the current repeat mode for the status texts and the
 * floating-panel 循环 button: UI_STR_REPEAT_ONE / UI_STR_REPEAT_LIST / UI_STR_REPEAT_RANDOM. */
static const char *ui_repeat_text(void)
{
    switch (player_repeat_mode()) {
    case PLAYER_REPEAT_ONE:    return UI_STR_REPEAT_ONE;
    case PLAYER_REPEAT_RANDOM: return UI_STR_REPEAT_RANDOM;
    default:                   return UI_STR_REPEAT_LIST;
    }
}

static bool s_panel_open;
static int  s_panel_sel;   /* 0..4, index into the five controls */
/* Focus fill under each button (transparent unless focused). Kept panel-local:
 * the panel is the only consumer, so no ui_state_t field is needed. Created in
 * ui_player_build_panel() alongside the labels and laid out by relayout(). */
static lv_obj_t *s_panel_btn_bg[PLAYER_PANEL_NBTN];
/* Track-title marquee: the name box is only 190 px, so long titles scroll
 * unlike the old CLIP-only label. Driven by ui_player_panel_marquee() each UI
 * tick, the same way the player/ebook list marquees are. */
static ui_marquee_t s_panel_mq;
/* Progress paint shadow: the bar only needs a set when the permille actually
 * moves (the panel marquee runs every tick). -1 forces the first paint. */
static int s_panel_prog_painted = -1;
/* Panel seek mode (Select toggles). `seek_pm` is the pending target permille
 * accumulated locally across rapid ←→ presses: player_seek() posts to the
 * decode task and applies at the next frame boundary, so reading back
 * player_progress() immediately would still show the OLD position and lose
 * every press but the last. `seek_dur` is the duration snapshot used to
 * convert ±10 s into permille; `seek_gen` aborts the mode if the track
 * changes underneath us (auto-advance / remote next). */
static bool     s_panel_seek_mode;
static uint16_t s_panel_seek_pm;
static uint32_t s_panel_seek_dur;
static uint32_t s_panel_seek_gen;

static const char *const s_panel_labels[PLAYER_PANEL_NBTN] = {
    "⏮", "⏸", "⏭", "⏹", UI_STR_LOOP,
};
/* The play/pause button label is state-dependent (player-page convention:
 * UI_STR_PAUSE while playing, UI_STR_RESUME while paused); the repeat button shows the
 * current mode (UI_STR_REPEAT_ONE/UI_STR_REPEAT_LIST/UI_STR_REPEAT_RANDOM) so pressing it reads as "cycle to the
 * next mode". */
static const char *ui_panel_btn_text(int i)
{
    if (i == 1) {
        /* Play/pause control: show the action it will perform. While idle,
         * the button becomes "去选歌" so the panel still has one useful
         * action instead of four no-ops that only toast "未播放". */
        switch (player_state()) {
        case PLAYER_PLAYING: return "⏸";               /* tap to pause */
        case PLAYER_PAUSED:  return "▶";               /* tap to resume */
        default:             return UI_STR_PICK_MUSIC;  /* tap to pick songs */
        }
    }
    if (i == 4) {
        return ui_repeat_text();   /* repeat mode: 列表/单曲/随机 */
    }
    return s_panel_labels[i];      /* ⏮ / ⏭ / ⏹ */
}

/* Slot 1 is one glyph while playing/paused (⏸/▶) and three glyphs while idle
 * (去选歌). Its width follows the live state; the row is re-laid out whenever
 * that changes so the single glyph never leaves a wide gap before 下一首. */
static int ui_panel_btn_w(int i)
{
    if (i == 1 && player_state() == PLAYER_IDLE) {
        return ui_label_width_px(UI_STR_PICK_MUSIC);
    }
    return ui_label_width_px(s_panel_labels[i]);
}

static int s_panel_slot_w[PLAYER_PANEL_NBTN];
static int s_panel_focus_painted = -1;  /* focus fill/text colour paint shadow */
static int s_panel_dy1 = -1;            /* slot 1's current glyph-lift shadow */

/* Dead controls must not be focusable stops. While idle, 上一曲/下一曲/停止
 * have no target (they only toasted 未播放 or did nothing at all); hide them
 * and take them out of the focus ring so A can never land on a no-op. 去选歌
 * (slot 1) and 循环 (slot 4, persists the next session's repeat mode) stay
 * live in every state. */
static bool ui_panel_btn_visible(int i)
{
    if (player_state() != PLAYER_IDLE) {
        return true;
    }
    return (i == 1 || i == 4);
}

/* Step to the nearest visible slot in `dir` (wrapping); with two visible
 * buttons in idle this simply alternates them. `from` is unchanged only if
 * every slot were hidden, which cannot happen (slot 1 is always visible). */
static int ui_panel_step_visible(int from, int dir)
{
    for (int n = 0; n < PLAYER_PANEL_NBTN; n++) {
        from = (from + dir + PLAYER_PANEL_NBTN) % PLAYER_PANEL_NBTN;
        if (ui_panel_btn_visible(from)) {
            return from;
        }
    }
    return from;
}

/* The fallback media glyphs (⏮⏸⏭⏹, from lv_font_pause) have shorter boxes
 * and different ofs_y than the CJK font, so their ink sits ~1 px lower in the
 * same line box (both are drawn on the main font's 21 px baseline). Lift them
 * one pixel so the icon reads centred in the focus fill. ▶ (paused) and the
 * CJK labels (去选歌 / 循环模式) use the main font and need no correction. */
#define UI_PANEL_GLYPH_LIFT  1
/* Likewise, fallback glyph ink is drawn ~1 px left of the slot centre: they
 * advance 15 px in a 16 px box with a left side-bearing. CJK glyphs already
 * sit centred, so only the fallback icons get a one-px nudge (the fill stays
 * on the exact slot centre). */
#define UI_PANEL_GLYPH_DX    1

static int ui_panel_btn_dx(int i)
{
    if (i == 4) {
        return 0;                            /* repeat mode: CJK */
    }
    if (i == 1) {
        /* ⏸ while playing is fallback; ▶ (paused) and 去选歌 (idle) are main */
        return (player_state() == PLAYER_PLAYING) ? UI_PANEL_GLYPH_DX : 0;
    }
    return UI_PANEL_GLYPH_DX;                 /* ⏮ / ⏭ / ⏹ */
}

static int ui_panel_btn_dy(int i)
{
    if (i == 4) {
        return 0;                            /* repeat mode: CJK */
    }
    if (i == 1) {
        /* ⏸ while playing is fallback; ▶ (paused) and 去选歌 (idle) are main */
        return (player_state() == PLAYER_PLAYING) ? -UI_PANEL_GLYPH_LIFT : 0;
    }
    return -UI_PANEL_GLYPH_LIFT;              /* ⏮ / ⏭ / ⏹ */
}

/* Fill geometry: CJK ink starts at label_y + (30 - 9) - 14 - (-1) = +8 and
 * is 14 px tall, so its centre is label_y + 14.5 = 86.5 for the row at y=72.
 * A 32 px fill at y=71 centres on that and still clears the volume row (ends
 * y=70) and the hint row (starts y=104). */
#define UI_PANEL_BG_PAD_X   4
#define UI_PANEL_BG_Y       71
#define UI_PANEL_BG_H       32

/* (Re)compute the slots from the visible labels' current widths and apply
 * them to the already-created buttons and their focus fills. Called at build
 * time and on idle <-> playing transitions; gap stays a uniform 12 px and the
 * visible row stays centered. */
static void ui_panel_relayout(void)
{
    const int gap = 12;
    int total = 0;
    int visible = 0;
    for (int i = 0; i < PLAYER_PANEL_NBTN; i++) {
        const bool vis = ui_panel_btn_visible(i);
        s_panel_slot_w[i] = vis ? ui_panel_btn_w(i) : 0;
        total += s_panel_slot_w[i];
        if (vis) {
            visible++;
        }
    }
    /* Use the declared width: lv_obj_get_width() is still empty before the
     * first layout pass, which would push the row off the left edge. */
    int gaps = (visible > 0) ? gap * (visible - 1) : 0;
    int x = (UI_PANEL_W - total - gaps) / 2;
    for (int i = 0; i < PLAYER_PANEL_NBTN; i++) {
        const bool vis = ui_panel_btn_visible(i);
        if (s_ui.pl_panel_btn[i] != NULL) {
            if (vis) {
                lv_obj_clear_flag(s_ui.pl_panel_btn[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_pos(s_ui.pl_panel_btn[i], x + ui_panel_btn_dx(i),
                               72 + ui_panel_btn_dy(i));
                lv_obj_set_size(s_ui.pl_panel_btn[i], s_panel_slot_w[i], LV_SIZE_CONTENT);
            }
            else {
                lv_obj_add_flag(s_ui.pl_panel_btn[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (s_panel_btn_bg[i] != NULL) {
            if (vis) {
                lv_obj_clear_flag(s_panel_btn_bg[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_pos(s_panel_btn_bg[i], x - UI_PANEL_BG_PAD_X, UI_PANEL_BG_Y);
                lv_obj_set_size(s_panel_btn_bg[i],
                                s_panel_slot_w[i] + 2 * UI_PANEL_BG_PAD_X,
                                UI_PANEL_BG_H);
            }
            else {
                lv_obj_add_flag(s_panel_btn_bg[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (vis) {
            x += s_panel_slot_w[i] + gap;
        }
    }
}

/* Build the floating panel once at startup (sibling of the battery gauge on
 * the ACTIVE SCREEN, so it draws above every page/menu). Hidden by default;
 * MENU toggles it, B or MENU closes it. Layout (screen 320x240):
 *   panel (12,64,296,136), 1px border, near-black fill
 *   row 1: track name (left) + ">>列表"/"||单曲"/"--随机" (right)
 *   row 2: five controls, laid out from the exact label widths with a
 *          uniform 12 px gap, centered in the panel
 *   row 3: hint UI_STR_HINT_PANEL */
void ui_player_build_panel(void)
{
    lv_obj_t *panel = lv_obj_create(lv_screen_active());
    lv_obj_remove_style_all(panel);
    lv_obj_set_pos(panel, UI_PANEL_X, UI_PANEL_Y);
    lv_obj_set_size(panel, UI_PANEL_W, UI_PANEL_H);
    lv_obj_set_style_bg_color(panel, lv_color_hex(UI_COLOR_SURFACE), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(UI_COLOR_LINE), 0);
    lv_obj_set_style_border_width(panel, 1, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(panel, LV_OBJ_FLAG_HIDDEN);
    s_ui.pl_panel = panel;

    s_ui.pl_panel_name = lv_label_create(panel);
    lv_label_set_text(s_ui.pl_panel_name, "");
    lv_label_set_long_mode(s_ui.pl_panel_name, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_pos(s_ui.pl_panel_name, 10, 8);
    lv_obj_set_size(s_ui.pl_panel_name, UI_PANEL_NAME_W, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(s_ui.pl_panel_name, UI_FONT, 0);
    lv_obj_set_style_text_color(s_ui.pl_panel_name, lv_color_hex(UI_COLOR_TEXT), 0);

    s_ui.pl_panel_state = lv_label_create(panel);
    lv_label_set_text(s_ui.pl_panel_state, "");
    lv_label_set_long_mode(s_ui.pl_panel_state, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_pos(s_ui.pl_panel_state, 208, 8);
    lv_obj_set_size(s_ui.pl_panel_state, 78, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(s_ui.pl_panel_state, UI_FONT, 0);
    lv_obj_set_style_text_color(s_ui.pl_panel_state, lv_color_hex(UI_COLOR_TEXT_DIM), 0);
    lv_obj_set_style_text_align(s_ui.pl_panel_state, LV_TEXT_ALIGN_RIGHT, 0);

    /* Volume readout (left-aligned, below the track-name / state row). Kept in
     * its own line so the ↑↓ volume keys always have a visible value to move
     * while the panel is open, whatever the playback state. The right half of
     * this row is the elapsed/duration readout; the two labels share y=40 so
     * neither steals a row from the five-button line below. */
    s_ui.pl_panel_vol = lv_label_create(panel);
    lv_label_set_text(s_ui.pl_panel_vol, "");
    lv_label_set_long_mode(s_ui.pl_panel_vol, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_pos(s_ui.pl_panel_vol, 10, 40);
    lv_obj_set_size(s_ui.pl_panel_vol, 120, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(s_ui.pl_panel_vol, UI_FONT, 0);
    lv_obj_set_style_text_color(s_ui.pl_panel_vol, lv_color_hex(UI_COLOR_TEXT_DIM), 0);

    s_ui.pl_panel_prog = lv_label_create(panel);
    lv_label_set_text(s_ui.pl_panel_prog, "--:--/--:--");
    lv_label_set_long_mode(s_ui.pl_panel_prog, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_pos(s_ui.pl_panel_prog, 140, 40);
    lv_obj_set_size(s_ui.pl_panel_prog, 146, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(s_ui.pl_panel_prog, UI_FONT, 0);
    lv_obj_set_style_text_color(s_ui.pl_panel_prog, lv_color_hex(UI_COLOR_TEXT_DIM), 0);
    lv_obj_set_style_text_align(s_ui.pl_panel_prog, LV_TEXT_ALIGN_RIGHT, 0);

    /* 4px progress bar between the volume row (ends ~y=61) and the button
     * fills (start y=71). Same accent/line tokens as the generic theme bar,
     * but panel-local geometry — ui_theme_bar() is hard-wired to the SD page. */
    s_ui.pl_panel_bar = lv_bar_create(panel);
    lv_obj_set_pos(s_ui.pl_panel_bar, 10, 63);
    lv_obj_set_size(s_ui.pl_panel_bar, 276, 4);
    lv_bar_set_range(s_ui.pl_panel_bar, 0, 1000);   /* player_progress permille */
    lv_bar_set_value(s_ui.pl_panel_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_radius(s_ui.pl_panel_bar, 2, 0);
    lv_obj_set_style_bg_color(s_ui.pl_panel_bar, lv_color_hex(UI_COLOR_LINE), 0);
    lv_obj_set_style_bg_color(s_ui.pl_panel_bar, lv_color_hex(UI_COLOR_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_ui.pl_panel_bar, 2, LV_PART_INDICATOR);

    /* Focus fills first (one per button), then the labels on top so the text
     * draws over its fill. Both arrays are positioned by ui_panel_relayout().
     * Fill uses UI_COLOR_PANEL — the same token as list focus — so the panel
     * reads with every other focus indicator in the UI. */
    for (int i = 0; i < PLAYER_PANEL_NBTN; i++) {
        lv_obj_t *bg = lv_obj_create(panel);
        lv_obj_remove_style_all(bg);
        lv_obj_set_style_bg_color(bg, lv_color_hex(UI_COLOR_PANEL), 0);
        lv_obj_set_style_bg_opa(bg, LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(bg, LV_OBJ_FLAG_SCROLLABLE);
        s_panel_btn_bg[i] = bg;
    }
    /* Buttons are laid out by ui_panel_relayout() once they all exist. */
    for (int i = 0; i < PLAYER_PANEL_NBTN; i++) {
        lv_obj_t *btn = lv_label_create(panel);
        lv_label_set_text(btn, ui_panel_btn_text(i));
        lv_label_set_long_mode(btn, LV_LABEL_LONG_MODE_CLIP);
        lv_obj_set_style_text_font(btn, UI_FONT, 0);
        lv_obj_set_style_text_color(btn, lv_color_hex(UI_COLOR_TEXT_DIM), 0);
        s_ui.pl_panel_btn[i] = btn;
    }
    s_panel_focus_painted = -1;   /* first refresh paints the initial focus */
    ui_panel_relayout();

    s_panel_open = false;

    s_ui.pl_panel_hint = lv_label_create(panel);
    lv_label_set_text(s_ui.pl_panel_hint, UI_STR_HINT_PANEL);
    lv_label_set_long_mode(s_ui.pl_panel_hint, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_pos(s_ui.pl_panel_hint, 10, 104);
    /* Fixed height instead of LV_SIZE_CONTENT: the size would be computed
     * with the default (montserrat_10) font at creation time and the hint
     * text never changes, so CLIP would cut the 15px CJK glyphs top and
     * bottom. 30px = lv_font_cn_16 line height, keeps the whole row. */
    lv_obj_set_size(s_ui.pl_panel_hint, 276, 30);
    lv_obj_set_style_text_font(s_ui.pl_panel_hint, UI_FONT, 0);
    lv_obj_set_style_text_color(s_ui.pl_panel_hint, lv_color_hex(UI_COLOR_TEXT_DIM), 0);
    lv_obj_set_style_text_align(s_ui.pl_panel_hint, LV_TEXT_ALIGN_CENTER, 0);
}

/* Repaint the panel's live content: track name + state symbol, the
 * state-dependent play/pause button label, and the selection highlight. */
void ui_player_refresh_panel(void)
{
    if (s_ui.pl_panel == NULL || !s_panel_open) {
        return;
    }
    const player_state_t st = player_state();

    /* The track title is owned by ui_player_panel_marquee(), which runs every
     * UI tick. Setting it here too would reset the scroll on each dirty frame. */

    static char s_panel_state_buf[16];
    snprintf(s_panel_state_buf, sizeof(s_panel_state_buf), "%s%s",
             st == PLAYER_PLAYING ? "▶" : st == PLAYER_PAUSED ? "⏸" : "⏹",
             ui_repeat_text());
    ui_theme_text_set(s_ui.pl_panel_state, s_panel_state_buf);

    static char s_panel_vol_buf[16];
    ui_format_volume(s_panel_vol_buf, sizeof(s_panel_vol_buf), true);
    ui_theme_text_set(s_ui.pl_panel_vol, s_panel_vol_buf);

    /* Idle switches slot 1 to 去选歌 (3 glyphs) and hides the three playback
     * no-ops; playing/paused shows one glyph. Re-pack on either transition so
     * the inter-button gaps stay even and hidden slots leave no gap. */
    if (ui_panel_btn_w(1) != s_panel_slot_w[1] ||
        ui_panel_btn_visible(0) != (s_panel_slot_w[0] != 0) ||
        ui_panel_btn_dy(1) != s_panel_dy1) {
        if (!ui_panel_btn_visible(s_panel_sel)) {
            s_panel_sel = ui_panel_step_visible(s_panel_sel, 1);
        }
        s_panel_dy1 = ui_panel_btn_dy(1);
        ui_panel_relayout();
    }
    for (int i = 0; i < PLAYER_PANEL_NBTN; i++) {
        ui_theme_text_set(s_ui.pl_panel_btn[i], ui_panel_btn_text(i));
    }
    /* Focus is double-encoded: UI_COLOR_PANEL fill + accent text. The shadow
     * keeps unchanged style setters off the shared SPI bus (see ui_list_row). */
    if (s_panel_focus_painted != s_panel_sel) {
        for (int i = 0; i < PLAYER_PANEL_NBTN; i++) {
            const bool focused = (i == s_panel_sel);
            lv_obj_set_style_bg_opa(s_panel_btn_bg[i],
                                    focused ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_text_color(s_ui.pl_panel_btn[i],
                                        lv_color_hex(focused ? UI_COLOR_ACCENT
                                                             : UI_COLOR_TEXT_DIM), 0);
        }
        s_panel_focus_painted = s_panel_sel;
    }
}

/* Enter/leave the panel's seek mode. The hint row is panel-local (not the
 * global s_ui.hint toast row), so this text cannot be overwritten by a page
 * repaint or a volume toast. */
static void panel_seek_set(bool on)
{
    s_panel_seek_mode = on;
    if (s_ui.pl_panel_hint != NULL) {
        ui_theme_text_set(s_ui.pl_panel_hint,
                          on ? UI_STR_HINT_PANEL_SEEK : UI_STR_HINT_PANEL);
    }
}

/* One ←→ press in seek mode: nudge the pending target by ±10 s. With a known
 * duration convert seconds to permille; otherwise use a coarse 5% step so
 * the control still does something useful on files without a Xing frame
 * count (player_progress reports duration 0 there). Always clamp 0..1000.
 * The target is stored locally, NOT read back from player_progress(), because
 * the posted seek only lands at the next decoded frame. */
static void panel_seek_nudge(int dir)
{
    uint32_t step = 50;   /* 5% fallback when the duration is unknown */
    if (s_panel_seek_dur > 0) {
        step = (10000u + s_panel_seek_dur / 2) / s_panel_seek_dur;  /* 10 s */
        if (step == 0) {
            step = 1;
        }
    }
    int target = (int)s_panel_seek_pm + dir * (int)step;
    if (target < 0) {
        target = 0;
    }
    else if (target > 1000) {
        target = 1000;
    }
    s_panel_seek_pm = (uint16_t)target;
    player_seek(s_panel_seek_pm);
}

/* Advance the panel's track-title marquee once per UI tick while the panel is
 * open. A full repaint per frame would keep the SPI2 bus busy and starve the
 * button poller, so this touches only pl_panel_name (same pattern as the
 * player/ebook list marquees). Idle shows a static 未播放. */
void ui_player_panel_marquee(void)
{
    if (s_ui.pl_panel == NULL || !s_panel_open) {
        return;
    }
    if (player_state() == PLAYER_IDLE) {
        if (s_panel_seek_mode) {
            panel_seek_set(false);   /* playback stopped: drop the pending seek */
        }
        ui_theme_text_set(s_ui.pl_panel_name, UI_STR_NOT_PLAYING);
        ui_theme_text_set(s_ui.pl_panel_prog, "--:--/--:--");
        if (s_panel_prog_painted != 0) {
            lv_bar_set_value(s_ui.pl_panel_bar, 0, LV_ANIM_OFF);
            s_panel_prog_painted = 0;
        }
        return;
    }
    /* A track switch (auto-advance / remote next / error advance) invalidates
     * the pending target — the accumulated permille belonged to the old song. */
    if (s_panel_seek_mode) {
        uint32_t gen = 0;
        player_song_snapshot(NULL, NULL, NULL, &gen);
        if (gen != s_panel_seek_gen) {
            panel_seek_set(false);
        }
    }
    char buf[MQ_SRC_LEN];
    ui_marquee_step(&s_panel_mq, buf, sizeof(buf), UI_PANEL_NAME_W,
                    strip_ext(player_current_name()));
    ui_theme_text_set(s_ui.pl_panel_name, buf);

    /* Playback progress, polled from the player's decoded-sample counters.
     * Text is changed only when the second ticks over (ui_theme_text_set
     * already skips identical strings); the bar is written only when the
     * permille moves, so a paused/silent track keeps the SPI bus idle. */
    uint16_t pm = 0;
    uint32_t elapsed = 0;
    uint32_t duration = 0;
    player_progress(&pm, &elapsed, &duration);
    if (s_panel_seek_mode) {
        /* Show the pending target, not the decoded position: the posted seek
         * has not landed yet, so the real position is still the old one. */
        pm = s_panel_seek_pm;
        elapsed = (duration > 0)
                    ? (uint32_t)(((uint64_t)duration * pm) / 1000) : elapsed;
    }
    char prog[24];
    if (duration > 0) {
        snprintf(prog, sizeof(prog), "%u:%02u/%u:%02u",
                 (unsigned)(elapsed / 60), (unsigned)(elapsed % 60),
                 (unsigned)(duration / 60), (unsigned)(duration % 60));
    }
    else {
        /* No Xing/Info frame count: the total is unknown, but the elapsed
         * time and the (linear) position are still useful. */
        snprintf(prog, sizeof(prog), "%u:%02u/--:--",
                 (unsigned)(elapsed / 60), (unsigned)(elapsed % 60));
    }
    ui_theme_text_set(s_ui.pl_panel_prog, prog);
    if ((int)pm != s_panel_prog_painted) {
        lv_bar_set_value(s_ui.pl_panel_bar, pm, LV_ANIM_OFF);
        s_panel_prog_painted = pm;
    }
}

/* A on the panel: run the selected control. */
static void ui_panel_activate(void)
{
    switch (s_panel_sel) {
    case 0:   /* 上一曲 */
        if (player_state() != PLAYER_IDLE) {
            player_prev();
            set_action(UI_STR_PREV);
        }
        else {
            set_action(UI_STR_NOT_PLAYING);
        }
        break;
    case 1:   /* 播放 / 暂停 / 继续；空闲时跳到音乐页选歌 */
        if (player_state() != PLAYER_IDLE) {
            player_toggle();
            set_action(player_state() == PLAYER_PLAYING ? UI_STR_PLAYING : UI_STR_PAUSED);
        }
        else {
            ui_go(UI_PAGE_PLAYER);              /* also closes the panel via ui_enter_page */
            set_action(UI_STR_SEL_MUSIC);       /* toast lands on the freshly built page */
            return;                             /* ui_enter_page already refreshed */
        }
        break;
    case 2:   /* 下一曲 */
        if (player_state() != PLAYER_IDLE) {
            player_next();
            set_action(UI_STR_NEXT);
        }
        else {
            set_action(UI_STR_NOT_PLAYING);
        }
        break;
    case 4:   /* 循环: 切换播放模式 (列表循环 -> 单曲循环 -> 随机 -> 列表...).
               * The button label shows the CURRENT mode; pressing cycles to
               * the next one. */
    player_repeat_toggle();
    ui_settings_mark_dirty(SETTINGS_DIRTY_REPEAT);   /* persist the new mode */
    set_action(player_repeat_mode() == PLAYER_REPEAT_ONE
                   ? UI_STR_LOOP_ONE
                   : player_repeat_mode() == PLAYER_REPEAT_RANDOM
                         ? UI_STR_LOOP_RANDOM : UI_STR_LOOP_LIST);
    break;
    default:  /* 停止 */
        if (player_state() != PLAYER_IDLE) {
            player_stop();
            set_action(UI_STR_STOPPED);
        }
        break;
    }
    ui_mark_dirty();
}
/* Now-playing status row: "[source] track" marquee on the left, elapsed /
 * duration right-aligned on the right. Driven every UI tick like the old
 * marquee; ui_theme_text_set() skips identical text, so a paused track
 * keeps the SPI bus idle. */
void ui_player_prog_marquee(void)
{
    if (ui_nav_in_menu() || ui_nav_current() != UI_PAGE_PLAYER || !s_ui.pl_prog) {
        return;
    }
    if (player_state() == PLAYER_IDLE) {
        return;                         /* idle text is set by ui_paint */
    }
    ui_prog_layout(true);

    /* Left column: the source prefix plus the scrolling track name. The
     * column is PROG_NAME_W wide, so the name gets whatever the prefix
     * leaves over. The buffers are static: the lvgl task stack is only
     * 10 KB and a MP3_NAME_LEN-sized local array there overflows it
     * (see the note in player.h). */
    static char prefix[MP3_NAME_LEN + 4];
    static char track_buf[MQ_SRC_LEN];
    static char prog[MQ_SRC_LEN + MP3_NAME_LEN + 4];
    const char *src = player_current_src_name();
    snprintf(prefix, sizeof(prefix), "[%s] ", src);
    int track_max = PROG_NAME_W - ui_text_px_width(prefix);
    if (track_max < 8) {
        track_max = 8;                  /* guard a very long source name */
    }
    const char *track = strip_ext(player_current_name());
    ui_marquee_step(&s_prog_mq, track_buf, sizeof(track_buf), track_max, track);
    snprintf(prog, sizeof(prog), "%s%s", prefix, track_buf);
    ui_theme_text_set(s_ui.pl_prog, prog);

    /* Right column: elapsed / duration. */
    uint16_t pm = 0;
    uint32_t elapsed = 0;
    uint32_t duration = 0;
    player_progress(&pm, &elapsed, &duration);
    if (s_lr_seek_mode || s_lr_commit_pin) {
        /* Seek in flight (hold or post-release landing window): show the
         * pending target, not the decoded position — the posted seek only
         * becomes visible once the decode task applies it. */
        pm = s_lr_seek_pm;
        elapsed = (duration > 0)
                    ? (uint32_t)(((uint64_t)duration * pm) / 1000) : elapsed;
    }
    char tbuf[24];
    if (duration > 0) {
        snprintf(tbuf, sizeof(tbuf), "%u:%02u/%u:%02u",
                 (unsigned)(elapsed / 60), (unsigned)(elapsed % 60),
                 (unsigned)(duration / 60), (unsigned)(duration % 60));
    }
    else {
        /* No Xing/Info frame count: the total is unknown. */
        snprintf(tbuf, sizeof(tbuf), "%u:%02u/--:--",
                 (unsigned)(elapsed / 60), (unsigned)(elapsed % 60));
    }
    ui_theme_text_set(s_ui.pl_prog_time, tbuf);

    /* Playback-position bar under the status row. Written only when the
     * permille moves, so a paused track keeps the SPI bus idle. */
    if (s_ui.pl_bar != NULL) {
        if (lv_obj_has_flag(s_ui.pl_bar, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_clear_flag(s_ui.pl_bar, LV_OBJ_FLAG_HIDDEN);
            s_lr_bar_painted = -1;   /* force the first paint after showing */
        }
        if ((int)pm != s_lr_bar_painted) {
            lv_bar_set_value(s_ui.pl_bar, pm, LV_ANIM_OFF);
            s_lr_bar_painted = pm;
        }
    }
}

/* Selected track row marquee (long filename scrolls). */
void ui_player_list_marquee(void)
{
    if (s_pv != PV_LIST || player_state() == PLAYER_PLAYING) {
        return;
    }
    if (!s_mp3_mq.scrolling) {
        return;                     /* selected name fits / no scroll */
    }
    int top = ui_list_window_top(&s_ui.pl_list, s_mp3_sel, s_mp3_count, UI_LIST_ROWS);
    int i = s_mp3_sel - top;
    if (i < 0 || i >= UI_LIST_ROWS) {
        return;                     /* selected row off-screen */
    }
    ui_pl_refresh_dup_tags();
    static char out[UI_DUP_MQ_OUT_MAX];
    ui_dup_marquee_label(&s_mp3_mq, out, sizeof(out), LIST_LINE_W,
                         strip_ext(player_scan_name(s_mp3_sel)),
                         ui_pl_dir(s_mp3_sel));
    ui_theme_text_set(s_ui.pl_list.text[i], out);
}

void ui_refresh_player(void)
{
        if (s_pv == PV_SOURCE) {
            /* Source picker: <ALL> (whole card) + top-level folders. */
            int top = ui_list_window_top(&s_ui.pl_list, s_src_sel, s_src_count, UI_LIST_ROWS);
            const bool sel_changed = (s_src_sel != s_paint_src_sel)
                                   || (top != s_paint_mp3_top);
            for (int i = 0; i < UI_LIST_ROWS; i++) {
                int idx = top + i;
                const int sel = (idx == s_src_sel);
                if (idx < s_src_count) {
                    static char s_src_buf[MP3_NAME_LEN];
                    const char *label = (s_src_list[idx][0] == '\0')
                                      ? "<ALL>" : s_src_list[idx];
                    copy_utf8_clipped(s_src_buf, sizeof(s_src_buf), label);
                    ui_list_row(&s_ui.pl_list, i, idx, s_src_count, s_src_buf, sel, false);
                }
                else {
                    ui_list_row(&s_ui.pl_list, i, idx, s_src_count, "", false, true);
                }
            }
            if (sel_changed) {
                s_paint_src_sel = s_src_sel;
                s_paint_mp3_top = top;
            }
            {
                char pos[16];
                if (ui_list_pos_text(pos, sizeof(pos), s_src_sel, s_src_count,
                                     UI_LIST_ROWS)) {
                    ui_theme_text_set(s_ui.status, pos);
                }
                else {
                    ui_theme_text_set(s_ui.status, "--");
                }
            }
            /* While a track is playing the now-playing marquee owns this row
             * (left name + right time). The idle hint only applies when
             * nothing is playing — otherwise the two writers would fight
             * over the same row on every repaint. */
            if (player_state() == PLAYER_IDLE) {
                ui_pl_prog(s_src_truncated ? "目录过多,仅显示前127个"
                                           : UI_STR_SEL_MUSIC);
            }
            ui_set_hint(UI_STR_HINT_NAV);
            return;
        }

        /* PV_LIST: the track list (published by the background load). Re-fetch
         * each pass so a completed load shows up without a page rebuild. */
        s_mp3_count = player_scan_count();
        if (s_mp3_sel >= s_mp3_count) {
            s_mp3_sel = s_mp3_count > 0 ? s_mp3_count - 1 : 0;
        }
        ui_pl_refresh_dup_tags();
        /* While a (sub)folder load is in flight, s_playlist still holds the
         * previous folder's contents. Suppress drawing it so we don't flash
         * the old list for a frame before the scan publishes the new one. */
        const bool loading = s_mp3_loading && player_scan_busy();
        player_state_t st = player_state();
        /* 光标跟随正在播放的曲目：自动连播（自然结束 / 出错跳曲）由播放器自行
         * 推进 index，UI 必须同步移动高亮，否则列表仍选中上一首，正在播放的那
         * 首反而没有选中。名字校验是必要的兜底 —— 若正在播放的曲目并不属于当前
         * 显示的列表（例如播放途中打开了别的子目录，index 已指向另一首），就不
         * 能用失效的下标去抢光标。 */
        if (!loading && st != PLAYER_IDLE) {
            const int cur = player_current_index();
            if (cur >= 0 && cur < s_mp3_count && cur != s_mp3_sel &&
                strcmp(player_scan_name(cur), player_current_name()) == 0) {
                s_mp3_sel = cur;
            }
        }
        int top = ui_list_window_top(&s_ui.pl_list, s_mp3_sel, s_mp3_count, UI_LIST_ROWS);
        const bool sel_changed = (s_mp3_sel != s_paint_mp3_sel)
                                 || (top != s_paint_mp3_top);
        for (int i = 0; i < UI_LIST_ROWS; i++) {
            int idx = top + i;
            const int sel = (idx == s_mp3_sel);
            if (!loading && idx < s_mp3_count) {
                /* Static scratch buffers: this runs every UI refresh (16 ms).
                 * The lvgl task stack is only 10 KB, so large stack arrays here
                 * overflow it under load (BT+SDSPI IRQs) and corrupt adjacent
                 * memory — surfacing as a SPI ISR Guru Meditation. */
                static char s_pl_name_buf[UI_DUP_MQ_OUT_MAX];
                if (sel) {
                    /* Selected row scrolls its name if wider than the line — but
                     * only when idle. While playing we freeze a static (clipped)
                     * name to avoid needless redraws and save resources. */
                    if (st == PLAYER_PLAYING) {
                        s_mp3_mq.scrolling = false;
                        ui_pl_label(idx, s_pl_name_buf, sizeof(s_pl_name_buf),
                                    LIST_LINE_W);
                    }
                    else {
                        /* Only the filename scrolls; "[dir]" stays pinned. */
                        ui_dup_marquee_label(&s_mp3_mq, s_pl_name_buf,
                                             sizeof(s_pl_name_buf), LIST_LINE_W,
                                             strip_ext(player_scan_name(idx)),
                                             ui_pl_dir(idx));
                    }
                }
                else {
                    /* Width-limited label keeps the "[dir]" tag visible via a
                     * middle ellipsis instead of losing it to tail clipping. */
                    ui_pl_label(idx, s_pl_name_buf, sizeof(s_pl_name_buf),
                                LIST_LINE_W);
                    /* Do NOT clear s_mp3_mq.scrolling here: the selected row may
                     * be drawn earlier in this loop, and a later non-selected row
                     * would clobber it to false, freezing the marquee after one
                     * step. ui_marquee_step() already sets scrolling=false when
                     * the (selected) name fits the line. */
                }
                ui_list_row(&s_ui.pl_list, i, idx, s_mp3_count, s_pl_name_buf, sel, false);
            }
            else {
                ui_list_row(&s_ui.pl_list, i, idx, s_mp3_count, "", false, true);
            }
        }
        if (sel_changed) {
            s_paint_mp3_sel = s_mp3_sel;
            s_paint_mp3_top = top;
        }
        /* The folder load we armed on entering this view has now published its
         * list (busy cleared) — stop suppressing the track rows. */
        if (s_mp3_loading && !player_scan_busy()) {
            s_mp3_loading = false;
        }
        /* Top-right status: playback symbol + repeat mode, e.g. "▶单曲" /
         * "⏸列表" / "⏹随机", so the current loop mode is always visible. */
        char stbuf[16];
        snprintf(stbuf, sizeof(stbuf), "%s%s",
                 st == PLAYER_PLAYING ? "▶" : st == PLAYER_PAUSED ? "⏸" : "⏹",
                 ui_repeat_text());
        ui_theme_text_set(s_ui.status, stbuf);
        if (st == PLAYER_IDLE) {
            if (player_scan_busy()) {
                ui_pl_prog(UI_STR_LOADING);
            }
            else {
                /* A card larger than PLAYER_SCAN_MAX is silently clipped
                 * otherwise: surface it on the wide progress line so users
                 * know why a known track is missing from the list. */
                if (player_scan_truncated()) {
                    char buf[40];
                    snprintf(buf, sizeof(buf), "仅前 %d 首(更多)", s_mp3_count);
                    ui_pl_prog(buf);
                } else {
                    const char *idle_msg = s_mp3_count
                                 ? (player_repeat_mode() == PLAYER_REPEAT_ONE
                                    ? "循环:单曲"
                                    : player_repeat_mode() == PLAYER_REPEAT_RANDOM
                                          ? "循环:随机" : "循环:列表")
                                 : "无MP3文件";
                    char pos[16];
                    char posbuf[48];
                    if (ui_list_pos_text(pos, sizeof(pos), s_mp3_sel,
                                         s_mp3_count, UI_LIST_ROWS)) {
                        snprintf(posbuf, sizeof(posbuf), "%s %s", idle_msg, pos);
                        idle_msg = posbuf;
                    }
                    ui_pl_prog(idle_msg);
                }
            }
        }
        else {
            /* Now-playing line is driven by ui_player_prog_marquee() every
             * tick (it only touches pl_prog, keeping the main loop free so the
             * B key stays responsive). Re-run it here on a dirty repaint so a
             * track change initialises the scroll immediately. */
            ui_player_prog_marquee();
        }
        if (st == PLAYER_PLAYING) {
            ui_set_hint(UI_STR_HINT_SEEK_PLAY);
        }
        else if (st == PLAYER_PAUSED) {
            ui_set_hint(UI_STR_HINT_SEEK_PAUSE);
        }
        else {
            ui_set_hint(UI_STR_HINT_SEEK_IDLE);
        }
        /* Sticky playback-error toast: while an error is set and nothing is
         * playing, re-arm the toast every refresh so the hint row keeps
         * showing it (e.g. "文件损坏") instead of the normal hint, until the
         * next successful play clears it. */
        if (st == PLAYER_IDLE && player_last_error() != PLAYER_ERR_NONE) {
            set_action(player_err_text(player_last_error()));
        }
}

void ui_player_action(void)
{
        if (s_pv == PV_SOURCE) {
            /* Enter the highlighted source: kick off a background load of that
             * directory, then switch to the track-list view. The order is fixed
             * by the filesystem + sort and cannot be reordered at runtime. */
            if (s_src_count == 0) {
                return;
            }
            player_load(PL_SRC_FOLDER, s_src_path[s_src_sel]);
            s_pl_dup_ready = false;    /* new source: tags must be rebuilt */
            s_pv = PV_LIST;
            s_mp3_sel = 0;
            s_paint_mp3_sel = -1;   /* force list repaint */
            /* The rows now show a DIFFERENT folder: drop the paint shadow so
             * the focus/accent repaint is not skipped on a same-shape list. */
            ui_list_invalidate_paint(&s_ui.pl_list);
            ui_list_reset_window(&s_ui.pl_list);
            s_mp3_loading = true;   /* hide stale list until this load finishes */
            set_action("加载中");
            return;
        }
        if (s_mp3_count == 0) {
            set_action(player_scan_busy() ? UI_STR_LOADING : "无MP3文件");
            return;
        }
        if (player_state() == PLAYER_PLAYING || player_state() == PLAYER_PAUSED) {
            /* Feedback first, then the toggle: the message anticipates the
             * flipped state (toggle always flips). */
            set_action(player_state() == PLAYER_PLAYING ? UI_STR_PAUSED : UI_STR_PLAYING);
            player_toggle();
        }
        else {
            set_action(UI_STR_PLAYING);
            /* 直接用 UI 已知的下标起播，跳过 player_play() 内的路径回查：保证
             * s_index 从第一首起就恒为有效显式下标，避免极端情况下（列表被扫描
             * 任务换源/重排）路径回查失败导致 s_index=-1，进而连播/切歌算错。 */
            player_play_index(s_mp3_sel);
        }
}

void ui_player_adjust(int step)
{
        if (s_pv == PV_SOURCE) {
            if (s_src_count > 0) {
                s_src_sel = ui_list_step(s_src_sel, step, s_src_count);
            }
            return;
        }
        if (player_state() == PLAYER_PLAYING ||
            player_state() == PLAYER_PAUSED) {
            /* While a track plays, up/down adjusts the output volume
             * (step + persist + toast all handled by ui_volume_change). */
            ui_volume_change(step);
        }
        else if (s_mp3_count > 0) {
            s_mp3_sel = ui_list_step(s_mp3_sel, step, s_mp3_count);
        }
}

void ui_player_lr(int dir)
{
    if (ui_nav_current() == UI_PAGE_PLAYER) {
        if (s_pv == PV_SOURCE) {
            return;   /* source picker: left/right are no-ops */
        }
        int count = player_scan_count();
        if (count == 0) {
            set_action(player_scan_busy() ? "扫描中..." : "无MP3文件");
        }
        else if (player_state() != PLAYER_IDLE) {
            /* Playing/paused: do NOT skip on the key event itself. The driver
             * auto-repeats ←→ while held, so the event only records a pending
             * direction; ui_player_lr_tick() turns it into a skip on a quick
             * release, or into continuous seek on a long hold. Repeats are
             * swallowed while a direction is pending or a seek is running. */
            if (s_lr_pending_dir == 0 && !s_lr_seek_mode) {
                s_lr_pending_dir = (dir < 0) ? -1 : 1;
                s_lr_press_ms = lv_tick_get();
            }
            return;
        }
        else {
            /* Idle: just move the cursor, like up/down does. */
            s_mp3_sel = ui_list_step(s_mp3_sel, -dir, count);
            set_action("选择");
        }
        ui_refresh();
        return;
    }
}

/* ------------------------------------------------------------------ */
/* ←→ long-press seek (player page, track loaded)                      */
/* ------------------------------------------------------------------ */

static void lr_pending_clear(void)
{
    s_lr_pending_dir = 0;
}

/* Drop both the pending press and an armed seek. Called when playback stops,
 * the page goes away, or the track changes underneath the seek. */
static void lr_reset(void)
{
    lr_pending_clear();
    s_lr_commit_pin = false;
    if (s_lr_seek_mode) {
        s_lr_seek_mode = false;
        /* Restore the page hint; the next repaint would do this too, but an
         * explicit set keeps the row correct even with no repaint queued. */
        ui_set_hint((player_state() == PLAYER_PAUSED) ? UI_STR_HINT_SEEK_PAUSE
                                                      : UI_STR_HINT_SEEK_PLAY);
        ui_mark_dirty();
    }
}

/* One seek step: advance the local target by step_s seconds (falling back to
 * 5% permille steps when the duration is unknown) and clamp 0..1000. The
 * target is only accumulated locally — the seek itself is committed once at
 * release (ui_player_lr_tick), so the hold never disturbs playback. */
static void lr_seek_nudge_s(int step_s)
{
    uint32_t step = 50;   /* 5% fallback when the duration is unknown */
    if (s_lr_seek_dur > 0) {
        step = ((uint32_t)step_s * 1000u + s_lr_seek_dur / 2) / s_lr_seek_dur;
        if (step == 0) {
            step = 1;
        }
    }
    int target = (int)s_lr_seek_pm + s_lr_seek_dir * (int)step;
    if (target < 0) {
        target = 0;
    }
    else if (target > 1000) {
        target = 1000;
    }
    s_lr_seek_pm = (uint16_t)target;
    ui_mark_dirty();
}

/* Enter continuous seek from a held ←→: snapshot position/duration/song so
 * the pending target can be accumulated locally and aborted on a track
 * switch, then take the first step right away (no dead time after the
 * threshold). */
static void lr_seek_enter(void)
{
    uint16_t pm = 0;
    uint32_t dur = 0;
    player_progress(&pm, NULL, &dur);
    if (s_lr_commit_pin) {
        /* Previous commit not landed yet: its target is the real base —
         * player_progress() still reports the stale decoded position. */
        pm = s_lr_seek_pm;
    }
    player_song_snapshot(NULL, NULL, NULL, &s_lr_seek_gen);
    s_lr_seek_mode = true;
    s_lr_seek_dir = s_lr_pending_dir;
    s_lr_seek_pm = pm;
    s_lr_seek_dur = dur;
    s_lr_seek_start_ms = lv_tick_get();
    s_lr_seek_last_ms = s_lr_seek_start_ms;
    lr_pending_clear();
    ui_set_hint("长按快进/快退  松手停止");
    lr_seek_nudge_s(5);   /* first nudge lands immediately */
}

/* Resolve the pending ←→ / drive the running seek. Called once per UI tick
 * (16 ms) right after the marquees. */
void ui_player_lr_tick(void)
{
    /* Page gone or back on the source picker: nothing to hold on to. */
    if (ui_nav_current() != UI_PAGE_PLAYER || s_pv != PV_LIST) {
        lr_reset();
        return;
    }
    if (player_state() == PLAYER_IDLE) {
        lr_reset();   /* track stopped/ended under the hold */
        return;
    }
    if (s_lr_commit_pin) {
        /* Drop the post-release pin once the seek has landed, or abort it if
         * the track changed underneath the commit (stale target). While
         * PAUSED the seek stays pending by design — the pin then correctly
         * keeps showing the target until playback resumes. */
        uint32_t gen = 0;
        player_song_snapshot(NULL, NULL, NULL, &gen);
        if (gen != s_lr_seek_gen || !player_seek_pending()) {
            s_lr_commit_pin = false;
        }
    }
    if (s_lr_seek_mode) {
        /* Track switched while seeking (EOF auto-advance, remote control):
         * the accumulated permille belonged to the old song. */
        uint32_t gen = 0;
        player_song_snapshot(NULL, NULL, NULL, &gen);
        if (gen != s_lr_seek_gen) {
            lr_reset();
            return;
        }
        const uint32_t key = (s_lr_seek_dir < 0) ? LV_KEY_LEFT : LV_KEY_RIGHT;
        if (!hw_button_is_held(key)) {
            /* Released: commit the accumulated target with a single seek —
             * the hold itself never posts, so audio played through the old
             * position undisturbed and now lands at the final target.
             * lr_reset() cleared the pin; re-arm it so the bar/time keep
             * showing the target until player_seek_pending() clears. */
            player_seek(s_lr_seek_pm);
            lr_reset();
            s_lr_commit_pin = true;
            return;
        }
        /* Acceleration: same spirit as the read page's repeat page-turn
         * (110 ms ramping down) plus a growing step (5 s → 10 s → 30 s). */
        const uint32_t held_ms = lv_tick_elaps(s_lr_seek_start_ms);
        const uint32_t interval = (held_ms < 600) ? 110
                                : (held_ms < 1500) ? 70 : 40;
        if (lv_tick_elaps(s_lr_seek_last_ms) >= interval) {
            s_lr_seek_last_ms = lv_tick_get();
            if (held_ms >= 2000) {
                lr_seek_nudge_s(30);
            } else if (held_ms >= 1000) {
                lr_seek_nudge_s(10);
            } else {
                lr_seek_nudge_s(5);
            }
        }
        return;
    }
    if (s_lr_pending_dir == 0) {
        return;
    }
    const uint32_t key = (s_lr_pending_dir < 0) ? LV_KEY_LEFT : LV_KEY_RIGHT;
    if (hw_button_is_held(key)) {
        if (lv_tick_elaps(s_lr_press_ms) >= UI_LR_SEEK_ENTER_MS) {
            lr_seek_enter();
        }
        return;   /* still within the skip window: keep waiting */
    }
    /* Released quickly: a plain track skip, exactly like the old behaviour. */
    const int dir = s_lr_pending_dir;
    lr_pending_clear();
    const int next = (dir < 0) ? player_prev() : player_next();
    s_mp3_sel = next;
    set_action(dir < 0 ? "上一首" : "下一首");
    ui_refresh();
}

/* Select: cycle the repeat mode. No toast 鈥?the mode is already shown in
 * the top-right status (">>鍗曟洸" / ">>鍒楄〃"). */
void ui_player_select(void)
{
    ui_mark_dirty();
    player_repeat_toggle();
    ui_settings_mark_dirty(SETTINGS_DIRTY_REPEAT);   /* persist the new mode */
}

bool ui_player_esc(void)
{
    if (s_pv == PV_SOURCE) {
        return false;               /* leave the page: pop the stack */
    }
    /* PV_LIST: B while playing/paused = stop but stay; while idle,
     * return up one level to the source picker (not the menu). */
    if (player_state() != PLAYER_IDLE) {
        player_stop();
        return true;
    }
    s_pv = PV_SOURCE;
    ui_list_reset_window(&s_ui.pl_list);
    s_paint_src_sel = -1;   /* force source picker repaint */
    ui_mark_dirty();
    ui_refresh();
    return true;
}

void ui_player_reset_paint(void)
{
    s_paint_mp3_sel = -1;
    s_paint_mp3_top = -1;
    s_paint_src_sel = -1;
}

/* SD card changed under us: re-discover the source folders and, if the
 * track list is showing, suppress the stale rows until the reload lands. */
void ui_player_notify_sd_change(void)
{
    if (ui_nav_current() == UI_PAGE_PLAYER) {
        ui_discover_sources();
        s_pl_dup_ready = false;
        s_paint_src_sel = -1;
        /* Card swapped underneath the live rows: drop the paint shadow. */
        ui_list_invalidate_paint(&s_ui.pl_list);
    }
    if (s_pv == PV_LIST && player_scan_busy()) {
        s_mp3_loading = true;
    }
}

bool ui_player_panel_open(void)
{
    return s_panel_open;
}

void ui_player_panel_close(void)
{
    if (!s_panel_open) {
        return;
    }
    s_panel_open = false;
    if (s_panel_seek_mode) {
        panel_seek_set(false);   /* never leave a pending seek armed on close */
    }
    lv_obj_add_flag(s_ui.pl_panel, LV_OBJ_FLAG_HIDDEN);
    ui_mark_dirty();
}

void ui_player_panel_toggle(void)
{
    if (s_panel_open) {
        ui_player_panel_close();
        return;
    }
    s_panel_open = true;
    s_panel_sel = 1;                 /* default to play/pause */
    lv_obj_clear_flag(s_ui.pl_panel, LV_OBJ_FLAG_HIDDEN);
    ui_mark_dirty();
}

/* While the floating panel is open it owns every key. */
bool ui_player_panel_key(uint32_t key)
{
    if (!s_panel_open) {
        return false;
    }
    if (key == LV_KEY_LEFT || key == LV_KEY_RIGHT) {
        if (s_panel_seek_mode) {
            /* Seek mode takes over ←→: no button focus movement here. */
            panel_seek_nudge(key == LV_KEY_LEFT ? -1 : 1);
            ui_mark_dirty();      /* repaint progress text + bar */
        }
        else {
            s_panel_sel = ui_panel_step_visible(s_panel_sel,
                                                key == LV_KEY_LEFT ? -1 : 1);
            ui_mark_dirty();      /* force the highlight repaint below */
        }
    }
    else if (key == LV_KEY_ENTER) {
        if (s_panel_seek_mode) {
            /* A = done: the last posted seek stays, focus behaviour unchanged. */
            panel_seek_set(false);
            ui_mark_dirty();
        }
        else {
            ui_panel_activate();  /* marks dirty itself */
        }
    }
    else if (key == LV_KEY_HOME) {
        /* Select toggles seek mode only with a track loaded. Entering snapshots
         * the current position/duration and track generation so rapid presses
         * accumulate from a single stable base. */
        if (player_state() == PLAYER_IDLE) {
            set_action(UI_STR_NOT_PLAYING);
        }
        else if (s_panel_seek_mode) {
            panel_seek_set(false);
            ui_mark_dirty();
        }
        else {
            uint16_t pm = 0;
            uint32_t dur = 0;
            player_progress(&pm, NULL, &dur);
            s_panel_seek_pm = pm;
            s_panel_seek_dur = dur;
            player_song_snapshot(NULL, NULL, NULL, &s_panel_seek_gen);
            panel_seek_set(true);
            ui_mark_dirty();
        }
    }
    else if (key == LV_KEY_UP || key == LV_KEY_DOWN) {
        /* Volume up/down (dedicated to ↑↓ on the panel, whatever the playback
         * state — the global output volume, mirroring the player page). */
        ui_volume_change(key == LV_KEY_UP ? 1 : -1);
        ui_mark_dirty();
    }
    else if (key == LV_KEY_ESC) {
        ui_player_panel_close();
    }
    return true;
}

