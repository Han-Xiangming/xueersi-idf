/*
 * Application layer: MP3 file player.
 *
 * Decodes .mp3 files from the SD card (/sdcard) using the libhelix-mp3
 * software decoder and streams raw PCM to the I2S audio driver. Decoding runs
 * in a dedicated FreeRTOS task so the LVGL UI stays responsive.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Max length of a track file NAME (basename under /sdcard). Sized to the FATFS
 * long-file-name limit (255 bytes) plus one NUL, so multi-byte (e.g. Japanese)
 * titles are never truncated here — truncation for DISPLAY is the UI's job, not
 * the player's, and a truncated name would fail to open on the SD card. */
/* NOTE: MP3_NAME_LEN is 256 bytes. Do NOT declare a stack-local buffer of this
 * size (e.g. `char tmp[MP3_NAME_LEN];`) inside a UI/refresh function — the lvgl
 * task stack is only 10 KB and such an array overflows it under load, corrupting
 * adjacent memory (seen as a SPI-bus ISR Guru Meditation). Use a `static` buffer
 * or the dedicated display-width clipped copy instead. */
#define MP3_NAME_LEN 256

/* SD card mount point AND the player layer's default scan root. The player is
 * source-agnostic: it scans whatever root directory it is handed (folder
 * source), so there is no single hard-coded music folder at the player layer.
 * player_scan_with_cache() uses this whole-card root by default; the UI's
 * source picker narrows choices to /sdcard/Music (see MUSIC_ROOT in ui.c). */
#define PLAYER_ROOT "/sdcard"

/* On-card playlist cache: an M3U8-style text file (so we avoid pulling in a
 * JSON parser) that doubles as a PC-importable playlist. Layout:
 *     #EXTM3U
 *     ##SIG <hex32> <depth>     (source signature; see player.c)
 *     #EXTINF:-1,<title>
 *     /sdcard/Album/a.mp3
 *     ...
 *     ##EOF <count>             (declared entry count; catches truncated files)
 * `#EXTM3U` is the standard M3U8 header; `#EXTINF` carries the display title
 * (the name is still derived from the path's basename at read time, so the
 * title column is informational only). `##SIG` is our own source signature —
 * a non-standard comment line standard M3U players (VLC, etc.) ignore. `path`
 * is the absolute path; the source is implicitly PL_SRC_FOLDER (the only one
 * implemented today). A file that cannot be parsed (bad header, sig mismatch,
 * corrupt line, missing/mismatched `##EOF`) invalidates the whole cache, so a
 * broken file never freezes the UI into a broken state — we just fall back to
 * a real scan. Writes go to PLAYER_CACHE_TMP_FILE first and are renamed over
 * the final cache only after a successful close: a power loss can leave a
 * missing cache (full rescan) but never a half-written one. */
#define PLAYER_CACHE_FILE "/sdcard/.xueersi_playlist.cache"
#define PLAYER_CACHE_TMP_FILE "/sdcard/.xueersi_playlist.cache.tmp"

/* Max length of a fully-qualified track path anywhere on the SD card.
 * A FATFS path is at most 80 bytes by spec, but long-file-name leaf names can
 * reach 255 bytes; size to the worst case (mount point + deepest path) with
 * headroom. Kept in one place so every buffer/snprintf agrees and can never
 * overflow. */
#define PLAYER_PATH_LEN 320

typedef enum {
    PLAYER_IDLE = 0,
    PLAYER_PLAYING,
    PLAYER_PAUSED,
} player_state_t;

/* Create the player task, the background scan task and the stall watchdog
 * task. Call once at startup. */
void player_init(void);

/* True once the stall watchdog task exists. app_main uses this to decide
 * whether the last-resort RTC watchdog can be armed: without its feeder,
 * arming would just reboot the device every 30 s. */
bool player_watchdog_started(void);

/* Central playback-period Flash-write gate. NVS commits call spi_flash, which
 * disables both cores' caches and can stall PSRAM/SDSPI traffic while audio is
 * streaming. Returns false while PLAYING; callers must defer writes (dirty
 * flag + later commit) instead of calling nvs_commit/nvs_erase_key. */
bool player_flash_write_allowed(void);

/* Called by the LVGL task once per loop so player_watch_task can detect a
 * frozen UI task (which the RTC WDT feeder alone would otherwise mask). */
void player_watch_lvgl_checkin(void);

/* Snapshot of the task check-in counters used by player_watch_task, for the
 * console `stats` command. Any pointer may be NULL. */
void player_watch_beats(uint32_t *lvgl_beat, uint32_t *writer_beat);

/* --- Playback errors ---------------------------------------------------
 * The player reports WHY a track/playback failed instead of failing silent.
 * The error is sticky: it is set when a track is aborted (corrupt file,
 * pipeline stall, ...) and cleared automatically once a NEW track decodes
 * its first frame successfully. The UI surfaces it as a toast. */
typedef enum {
    PLAYER_ERR_NONE = 0,   /* all good */
    PLAYER_ERR_OPEN,       /* track file open / decoder init failed */
    PLAYER_ERR_CORRUPT,    /* aborted: no MP3 sync word / too many decode errors */
    PLAYER_ERR_PIPELINE,   /* audio pipeline stalled repeatedly (I2S DMA wedged) */
    PLAYER_ERR_STALL,      /* decode made no progress for a long time (SD/BT hang) */
    PLAYER_ERR_AUDIO,      /* play requested while the audio pipeline is not ready */
} player_err_t;

/* Last playback error (PLAYER_ERR_NONE when everything is fine). */
player_err_t player_last_error(void);

/* Short Chinese description of an error code, for the UI toast. */
const char *player_err_text(player_err_t err);

/* --- Playlist (background load) ---------------------------------------
 * The playlist is an IMMUTABLE ordered snapshot. Walking the FATFS tree is
 * slow (tens of ms per directory on SDSPI), so the list is built on a
 * dedicated task and never blocks the UI: request a (re)load with
 * player_scan_start() and poll player_scan_version() / player_scan_busy() to
 * learn when the cached list refreshes.
 *
 * Source abstraction: a playlist entry is a fully-qualified absolute path;
 * the display name is derived as the path's basename (no duplicate storage,
 * so the entry is only PLAYER_PATH_LEN bytes). The playback layer is
 * source-agnostic — it only ever sees the published playlist_t. Today only
 * PL_SRC_FOLDER is implemented (recursive scan of the whole SD card);
 * PL_SRC_M3U is reserved so a future playlist-file source fills the SAME
 * entry array without touching playback.
 *
 * ORDER IS LOCKED: no runtime code may reorder or mutate a published
 * snapshot. The only way to change the order is to reload a fresh snapshot
 * (which, for the folder source, means the filesystem order + a stable sort).
 * There is deliberately NO move/shuffle/reorder API. */
#define PLAYER_SCAN_MAX 256

/* Playlist source. Only PL_SRC_FOLDER is implemented now; PL_SRC_M3U is a
 * placeholder for a future playlist-file source (no playback-layer change). */
typedef enum {
    PL_SRC_FOLDER = 0,   /* recursive scan of the whole SD card */
    /* PL_SRC_M3U, */    /* reserved: parse a .m3u/.m3u8 file */
} playlist_src_t;

/* A single playlist entry. `path` is an absolute path so folder- and
 * file-sourced playlists are structurally identical at playback time; the
 * display name is `strrchr(path, '/') + 1` (basename), never stored twice. */
typedef struct {
    char path[PLAYER_PATH_LEN];   /* absolute path, e.g. /sdcard/Album/a.mp3 */
} playlist_entry_t;

/* Published, read-only playlist snapshot. Double-buffered (see player.c): a
 * loader fills one buffer, then atomically swaps the pointer, so readers
 * always see a complete, consistent list. Once published, NEVER written. */
typedef struct {
    playlist_entry_t items[PLAYER_SCAN_MAX];
    int count;
    bool truncated;               /* true when the card held more than
                                   * PLAYER_SCAN_MAX .mp3 files; the UI shows
                                   * a "只显示前 N 首" hint instead of silently
                                   * hiding the rest. */
    uint32_t version;             /* bumped on every (re)load; UI polls this */
    playlist_src_t src;           /* which source produced this snapshot */
} playlist_t;

/* Kick off a background (re)load of the playlist from the given source.
 * `root` is the directory to scan for the folder source (e.g. "/sdcard" for
 * the whole card, or "/sdcard/Album" for one folder). Ignored for other
 * sources. Requests arriving while one is running coalesce into a single
 * follow-up load. Only PL_SRC_FOLDER is meaningful today. */
void player_load(playlist_src_t src, const char *root);

/* Backward-compatible alias: reload the whole-card folder source. */
static inline void player_scan_start(void)
{
    player_load(PL_SRC_FOLDER, PLAYER_ROOT);
}

/* Load the whole-card playlist, preferring the on-card cache for an
 * instantaneous start. If the cache is missing or unreadable we fall back to
 * a background scan and (re)write the cache on completion. Call this from
 * player_init() in place of player_scan_start() so a re-entered player never
 * blocks on the FATFS walk. Repeated calls are cheap: the cache is validated
 * by a SOURCE SIGNATURE (a bounded FNV hash over the card's directory/
 * file mtimes — see player.c) and skipped entirely when the published
 * snapshot is already the unchanged whole-card list. */
void player_scan_with_cache(void);

/* Force a fresh scan and rewrite the cache (e.g. the user asked to rebuild
 * the list from the source picker). Drops the cache file first so a failed
 * scan never leaves a half-stale cache behind. */
void player_rescan(void);

/* Tell the player the SD card was (re)mounted / swapped. Bumps an internal
 * generation so the next whole-card load re-validates the on-card cache
 * against the NEW card instead of trusting a stale in-memory snapshot. Cheap
 * and non-blocking; the actual re-validation is deferred to the background
 * scan task. Call this from the SD hotplug handler. */
void player_notify_sd_remount(void);

/* Called from the SD hotplug handler BEFORE FATFS is unmounted. Stops
 * playback, blocks new track opens/scans, and waits (bounded, ~1.5 s) for the
 * decode and scan tasks to release their /sdcard FILE handles. Returns once
 * it is safe to unmount, or after the timeout with a warning logged. */
void player_sd_release(void);

/* True if a readable playlist cache exists on the SD card right now. The UI
 * uses this to label the refresh affordance ("有缓存" vs "无缓存"). */
bool player_cache_exists(void);

/* Human-readable name of the source currently loaded, for the UI (e.g.
 * "全部音乐" for the /sdcard/Music source, or the folder's basename). "" if none. */
const char *player_current_src_name(void);

/* True while a load is running or queued. */
bool player_scan_busy(void);

/* Bumped on every completed load; poll to detect a fresh list. */
uint32_t player_scan_version(void);

/* Number of tracks in the last completed load. */
int player_scan_count(void);

/* True when the last scan hit PLAYER_SCAN_MAX and more .mp3 files existed.
 * The UI shows a "只显示前 N 首" hint so a large card is not silently clipped. */
bool player_scan_truncated(void);

/* Name of track `i` from the last completed load ("" if out of range). */
const char *player_scan_name(int i);

/* Absolute path of track `i` ("" if out of range). Use this for playback. */
const char *player_scan_path(int i);

/* Current playback state. */
player_state_t player_state(void);

/* Basename of the track currently loaded, or "" if idle. */
const char *player_current_name(void);

/* Identity snapshot of the loaded track. The name alone is not an identity:
 * two folders can hold the same basename. `path_hash` is an FNV-1a hash of the
 * full path (0 when idle), `index` is the current playlist index (-1 when
 * unresolved), and `generation` bumps on EVERY track load — including a replay
 * of the same path. Any out pointer may be NULL.
 *
 * The UI uses (path_hash, generation) instead of name comparison to detect
 * "the player switched tracks" reliably, while still copying `name` for
 * display. Cross-task safe: all fields are plain word-sized volatile views of
 * the decode task's state. */
void player_song_snapshot(const char **name, uint32_t *path_hash,
                          int *index, uint32_t *generation);

/* Playback progress, counted in DECODED SAMPLES (not byte offset, so it is
 * accurate for VBR MP3). `permille` is 0..1000; elapsed_sec/duration_sec are
 * seconds. Any out pointer may be NULL. duration_sec is 0 when the file has no
 * Xing/Info frame count (the UI should then show an indeterminate position).
 * Safe to call from the UI task at any time. */
void player_progress(uint16_t *permille, uint32_t *elapsed_sec,
                     uint32_t *duration_sec);

/* Seek within the CURRENT track to `permille` (0..1000) of playback time.
 * No-op unless a track is PLAYING/PAUSED. The request is posted to the decode
 * task and applied at the next frame boundary (same handshake as other
 * controls); it stays inside the same track and preserves the format lock, so
 * pitch never changes. UI trigger is intentionally not wired yet — this is the
 * API for a future progress bar / ±10 s keys. */
void player_seek(uint16_t permille);

/* True while a posted seek has not yet been applied by the decode task.
 * While PAUSED the decode task parks in its wait loop without consuming the
 * request, so a seek legitimately stays pending until playback resumes.
 * The UI uses this to keep showing the seek target instead of the stale
 * decoded position during the landing window. */
bool player_seek_pending(void);

/* Start/restart playback. `path` is treated as an absolute path if it starts
 * with '/', otherwise it is resolved under PLAYER_ROOT (legacy basename use).
 * Passing player_scan_path(i) is the normal, source-agnostic way to play. */
void player_play(const char *path);

/* Play the track at list index `i` (0-based). Out-of-range indices are
 * ignored. */
void player_play_index(int i);

/* Like player_play_index(), with an explicit seam hint. soft=true marks the
 * switch as a natural-end / single-track-loop seam so the reload uses a soft
 * flush (no forced silence gap); soft=false is a real switch (manual
 * next/prev, stop->next, error advance) and hard-flushes the DMA ring to drop
 * any previous track's residual PCM. */
void player_play_index_ex(int i, bool soft);

/* Index of the track currently loaded (0-based), or -1 when nothing has been
 * loaded yet / the list is empty. */
int player_current_index(void);

/* Move to the next/previous track relative to the current one, wrapping at
 * the list ends. While a track is loaded (playing or paused) the switch is
 * immediate; when idle they just report the index a next/prev would land on
 * (the UI moves its cursor without starting playback). Returns the index of
 * the target track, or -1 when the list is empty. */
int player_next(void);
int player_prev(void);

/* Pause the current track, or resume if paused. */
void player_toggle(void);

/* Stop playback and release the I2S bus. */
void player_stop(void);

/* Auto-pause on output-route change (speaker <-> bluetooth): when enabled and
 * a track is PLAYING, a route switch (Bluetooth link coming up/dropping, or
 * the user flipping the route on the BLUETOOTH page) pauses playback instead
 * of continuing on the new output — the user resumes explicitly. Off by
 * default; persisted by the UI settings page. */
void player_set_autopause_on_route_change(bool on);

/* --- Repeat mode -------------------------------------------------------
 * How the player behaves when a track reaches its natural end. Default is
 * list loop (advance to the next entry, wrapping at the end); single-track
 * loop replays the current track; random consumes a Fisher-Yates shuffle bag
 * (every track once per cycle, no repeat at the cycle boundary, never the
 * track just played unless the list has a single entry). In random mode a
 * manual next also takes the next bag entry; prev stays sequential so the
 * user can always step back. Changed at runtime by the UI (Select key on the
 * player page, 循环 control on the floating playback panel) and persisted to
 * NVS by the settings page. */
typedef enum {
    PLAYER_REPEAT_ALL = 0,   /* list loop: next track at end (default) */
    PLAYER_REPEAT_ONE,       /* single-track loop: replay the current track */
    PLAYER_REPEAT_RANDOM,    /* random: play a random track at end / on next */
} player_repeat_t;

/* Current repeat mode. */
player_repeat_t player_repeat_mode(void);

/* Set the repeat mode explicitly (used to restore the persisted mode at boot
 * and from the settings page). Out-of-range values are ignored. */
void player_set_repeat_mode(player_repeat_t mode);

/* Cycle the repeat mode: list loop -> single-track -> random -> list loop. */
void player_repeat_toggle(void);
