/*
 * Application layer: MP3 file player.
 * See app/player.h.
 */
#define LOG_LOCAL_LEVEL ESP_LOG_INFO    /* keep per-50-frame decode tracing out unless explicitly set to DEBUG at runtime */
#include "player.h"
#include "audio.h"
#include "sd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>
#include <dirent.h>

#include "mp3dec.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "rtc_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#if defined(CONFIG_ESP_TASK_WDT_EN)
#include "esp_task_wdt.h"
#endif

/* Read buffer for MP3 stream data. */
#define MP3_READ_CHUNK  (4 * 1024)
/* Worst-case decoded PCM: MPEG1 Layer III, 2 channels, 1152 samples/frame. */
#define MP3_PCM_MAX     (2 * 1152 * 2)
/* Largest ID3v2 tag buffered for in-RAM parsing at track open. Covers are
 * stripped by the PC-side clear-cover.ps1, so real tags are a few KB; a
 * larger tag is skipped with ONE seek rather than walked frame by frame. */
#define ID3_TAG_BUF_MAX (32 * 1024)
/* Upper bound on how long player_sd_release() waits for the decode/scan
 * tasks to close their /sdcard handles during a card swap. */
#define SD_RELEASE_WAIT_MS 1500

/* Consecutive decode failures that mark a track corrupt. Resyncing garbage
 * one byte at a time is O(n^2) on a bad region; past this cap the track is
 * aborted and the player advances to the next one (or stops) instead of
 * spinning the CPU forever on a file that will never produce audio. */
#define TRACK_MAX_DECODE_ERRS    512
/* Consecutive AUDIO_WRITE_STALLED results that abort a track. A single stall
 * is now just a transient: the i2s_std writer task feeds DMA from a ringbuf, so
 * a momentary decode/SD hiccup merely backs the ringbuf up and clears on its
 * own, no channel rebuild needed. Require more of them before giving up so a
 * brief hiccup must not abort a good track. */
#define TRACK_MAX_PIPELINE_STALLS 10
/* Consecutive tracks that failed to play before the player gives up and
 * stops (avoids cycling through a whole card of corrupt files forever). */
#define TRACK_MAX_CONSEC_FAILS   8
/* SD read errors are not always fatal. ferror() only says "the sector read
 * failed", and the two causes we actually hit look identical from stdio:
 *   - a CRC/SPI glitch on the card, and
 *   - ESP_ERR_NO_MEM from the SD driver, i.e. the internal MALLOC_CAP_DMA pool
 *     was momentarily exhausted (it used to abort playback outright once A2DP
 *     came up and the BT controller took its share of internal DRAM).
 * Neither is a property of the FILE, and neither leaves the stream desynced
 * (a failed disk_read leaves fptr untouched, so re-issuing the fread is safe).
 * So retry the same read a few times with a backoff before giving up: a
 * transient resource shortage then costs one hiccup instead of the track. */
#define TRACK_MAX_READ_RETRIES   3
/* Retry backoff after a transient SD read error. It MUST stay far below the
 * audio pipeline's stall margin: the speaker path can only absorb a producer
 * stall of (PCM ring 16 KB ~ 93 ms) + (I2S DMA 12x1024 frames ~ 280 ms)
 * ~= 370 ms before the DMA starves and the writer emits silence (an audible
 * dropout). The old 250 ms ate two thirds of that margin on a SINGLE error
 * (and 750 ms over the three retries -> a guaranteed dropout), so one flaky
 * sector while the LCD was hammering the shared SPI2 bus was audible as the
 * music cutting out. 25 ms keeps the three retries at 75 ms total, far inside
 * the margin, while still giving a genuinely flaky card time to recover. */
#define READ_RETRY_BACKOFF_MS    25
/* A track that died only because reads kept failing has not been proven
 * corrupt, so it must not burn the corrupt-file budget (8 strikes) — that
 * turned one memory shortage into "every track fails, playback stops" within
 * ~200 ms. Starved tracks get their own much smaller budget and a real pause
 * between attempts, so a device that is genuinely out of memory stops after
 * a few seconds instead of hammering the failing path. */
#define TRACK_MAX_STARVED_FAILS  3
#define STARVED_BACKOFF_MS       1500
/* Decode-progress watchdog: while PLAYING, if no frame has been produced for
 * this long, the decode task is stuck (SD read hang, BT send hang, ...) and
 * the watchdog stops playback instead of faking an endless "playing" state. */
#define PLAYER_STALL_MS          12000
/* Pause-spin safety net. A real pause sets s_state==PLAYER_PAUSED, which the
 * stall watchdog (player_watch_task) deliberately SKIPS, so the decode loop
 * parks in its pause wait (feeding the WDT) until the user resumes. That wait
 * is legitimately unbounded — the user may pause and leave the device idle
 * until the screen blanks — so this timeout must NOT cancel a real pause; it
 * exists only to recover the INCONSISTENT state where the pause flag is stuck
 * while s_state still claims PLAYING (the documented "frozen log, never
 * recovers" failure). A genuine pause is left alone. */
#define PAUSE_STUCK_MS           30000
/* Decode task priority: kept ABOVE LVGL_TASK_PRIORITY (7, see ui.h).
 *
 * The two tasks now run on different cores (decode: 0, lvgl: 1), so this
 * ordering no longer prevents lvgl from preempting decode; 8 stays so decode
 * wins on Core 0 over any unpinned helper task that lands there. The rationale
 * below describes the shared-core setup it was originally written for.
 *
 * The decode task is the only real-time consumer here: it must refill the I2S
 * DMA ring faster than the hardware drains it, or the stream underruns. Every
 * millisecond it is preempted is a millisecond the ring is not refilled. On a
 * 48 kHz track a frame is only 24 ms of audio, so a few ms of preemption per
 * frame is enough to drain the ~256 ms ring within a second (measured as
 * chronic "I2S write gap > 30 ms" and, once it empties, silence).
 *
 * LVGL is NOT real-time critical by comparison: the decode task blocks on DMA
 * back-pressure for most of each frame, so LVGL still gets the CPU it needs —
 * it just can no longer preempt a decode that is on the critical path.
 *
 * Pinned to core 0: the decode + Speex resample burst must not preempt the
 * lvgl render task (which stays pinned to core 1 at a lower priority). Core 0
 * also hosts the BT controller/stack, but BT is event-driven and the player
 * only runs on the speaker route, so the two seldom contend for CPU. */
#define PLAYER_TASK_PRIORITY     8
#define PLAYER_TASK_CORE         0
/* Pause between repeat-one passes. The previous pass's tail is flushed first
 * and the channel then clocks silence for this long, so the replay starts
 * from a clean boundary instead of the old ending running straight into the
 * new beginning. MUST stay well under one DMA ring (12 x 1024 frames @ 44.1 kHz
 * ~ 278 ms): if the gap drains the ring, the ISR overflows the descriptor
 * queue and drops the oldest entries, which desyncs the writer from the DMA
 * (back-pressure disappears, writes never time out, and the pipeline-error
 * detection goes dead). 120 ms is safely below the ring and still long enough
 * to separate the two passes audibly. */
#define REPEAT_ONE_GAP_MS        120

static const char *TAG = "player";

static TaskHandle_t s_task = NULL;
static volatile player_state_t s_state = PLAYER_IDLE;
/* Repeat mode at natural end of a track. Cross-task (UI toggles it, the
 * decode task reads it), so volatile like the other control flags. */
static volatile player_repeat_t s_repeat = PLAYER_REPEAT_ALL;

static char s_path[PLAYER_PATH_LEN];        /* full path: /sdcard/Music/<name> */
static char s_name[MP3_NAME_LEN];
static int s_index = -1;          /* list index of the loaded track (-1 = none) */
/* Track identity snapshot for the UI. A basename is NOT an identity (two
 * folders can hold the same title), so publish a hash of the full path plus
 * a generation that bumps on every load — even a replay of the same path —
 * so "stop then play the same song again" is still a visible change. All
 * fields are written together by the decode task when it reloads s_path and
 * only read by the UI task through player_song_snapshot(). */
static volatile uint32_t s_song_path_hash;
static volatile uint32_t s_song_generation;
static int s_new_index = -1;       /* explicit list index of the pending play
                                   * request (-1 = derive from path at reload) */
static volatile bool s_switch_soft;   /* natural-end auto-advance: the ring is
                                      * already drained, so the reload flush
                                      * must NOT add a silence gap (soft flush).
                                      * Set by the UI/scan task, read by the
                                      * decode loop (cross-task, like s_new_req). */
static bool s_ever_played;  /* a track has been opened at least once, so a
                              * later switch has real audio to clear (otherwise
                              * the first-ever play is a soft flush, no gap). */
static volatile bool s_stop_req;
static volatile bool s_pause_req;
static volatile bool s_new_req;
/* Auto-pause on output-route change (speaker <-> bluetooth), set from the
 * settings page (player_set_autopause_on_route_change). Read by the
 * route-change callback below. */
static volatile bool s_autopause_route_change;
static char s_new_path[PLAYER_PATH_LEN];
static char s_new_name[MP3_NAME_LEN];
static uint32_t s_dbg_frames;          /* decode-frame counter for debug logs */
static uint32_t s_dbg_rate;            /* samplerate captured from 1st frame */
/* Consecutive buffer refills that failed to locate an MP3 sync word. Reset on
 * each new track; if it reaches the limit the track is aborted instead of
 * spinning forever on a corrupt/non-MP3 file. */
static int s_no_sync_refills;
/* Genuine end-of-file flag. Set only when a read returns 0 with NO underlying
 * error (i.e. feof, not ferror), so we know the source can never yield more
 * bytes. This is what lets the trailing-data paths below end the track as a
 * NATURAL finish instead of misjudging the song's end: a transient SD read
 * error (ferror) must NOT be treated as "song ended", and padding/garbage
 * bytes past the real end must not be escalated into a false CORRUPT verdict.
 * Reset per track. */
static bool s_at_eof;
/* One-shot guard so the EOF-position diagnostic logs only the first time a
 * track hits end-of-stream, not on every refill that re-checks s_at_eof. */
static bool s_at_eof_logged;
/* Consecutive MP3Decode failures in the current track (reset on success).
 * Guards against the byte-by-byte resync spinning forever on garbage. */
static int s_track_errs;
/* Consecutive AUDIO_WRITE_STALLED results in the current track. */
static int s_pcm_stalls;
/* Consecutive decode frames that made NO progress (0 bytes consumed AND 0
 * samples produced) yet returned success. A healthy track always advances the
 * file pointer or emits audio, so a streak of pure no-progress frames means the
 * decoder is looping on a malformed frame; without this guard it spins here at
 * 100% CPU forever, starving the stall watchdog and (if the task WDT is not
 * subscribed) freezing the device silently. */
static int s_no_prog;
/* Consecutive tracks that failed to play (open/decode/pipeline). */
static int s_fail_count;
/* Set when the current track is being aborted because of an error (as
 * opposed to a natural EOF), so the end-of-track logic can auto-advance
 * instead of replaying a broken track under REPEAT_ONE. */
static bool s_track_errored;
/* Retries already spent on the current fread() after ferror() (see
 * TRACK_MAX_READ_RETRIES). Reset on every successful read. */
static int s_read_retries;
/* The current track was aborted because reads kept failing, not because the
 * file itself is bad. The end-of-track logic gives these a separate budget
 * and a backoff instead of counting them as corrupt tracks. */
static bool s_track_starved;
/* Consecutive starved tracks; reset as soon as a track plays for real. */
static int s_starve_count;
/* Last playback error, sticky until the next track decodes its first frame
 * successfully. Read by the UI task, written by the player/watchdog tasks;
 * single-word stores are atomic on Xtensa. */
static volatile player_err_t s_last_err = PLAYER_ERR_NONE;
/* Monotonic timestamp (ms, esp_timer) of the last decode progress. Read by
 * the watchdog task while the player is PLAYING to detect a hung decode. */
static volatile uint32_t s_decode_beat_ms;

/* --- Reset diagnostics -------------------------------------------------
 * RTC_NOINIT survives an RTC-WDT / software / brownout reset but not a
 * power cycle. The watchdog task refreshes this every 2 s, so after a
 * silent CPU/bus freeze the next boot can report what the player was doing
 * when the feed stopped. A pure hardware reset cannot capture the CPUs' PCs;
 * this snapshot plus esp_reset_reason() is the closest available clue. */
#define PLAYER_SNAPSHOT_MAGIC 0x504C5952u   /* "PLYR" */
typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t beat_ms;
    uint32_t feeds;
    uint32_t lvgl_beat;
    uint32_t writer_beat;
} player_snapshot_t;
RTC_NOINIT_ATTR static player_snapshot_t s_snapshot;
/* True while decode_loop() is running (including paused inside it). Lets
 * player_play() distinguish a self-call (single-track replay / list
 * auto-advance) from a UI call: a self-call must NOT set s_stop_req — the
 * track has already ended, and setting it would let a user stop pressed in
 * the tiny switch window be eaten by the loop top. (Single-task read/write:
 * only the player task and the UI task touch it, and only via player_play.) */
static volatile bool s_in_decode_loop;

/* SD hotplug teardown (LVGL task sets, decode/scan tasks observe). While
 * s_sd_released is set no new FATFS handle may be opened and ongoing walks
 * abort; s_track_fp_open mirrors s_src.fp so the unmount caller can wait for
 * the decode task to actually fclose() it. Both are reset on remount. */
static volatile bool s_sd_released;
static volatile bool s_track_fp_open;

/* Abstract data source: a file on the SD card. */
typedef struct {
    FILE *fp;
} track_src_t;

/* Decoder working buffers (owned by the decode loop). s_pcm stays in
 * internal DRAM on purpose: for stereo files (the common case) it is the
 * buffer handed to hw_audio_write_pcm (DSP in place, then written to the
 * I2S DMA) at ~40 Hz, and a PSRAM source there puts the cache-workaround
 * copy on the hot path (documented crash source under BT controller load).
 * s_stereo, used only for mono files, keeps the PSRAM placement to fit the
 * DRAM budget. */
static track_src_t s_src;
static HMP3Decoder s_dec;
static unsigned char s_readbuf[MP3_READ_CHUNK];
static int s_bytes_left;
static int s_consumed;
/* LAME/Xing gapless priming to drop at the head of the next decoded frames
 * (per-channel samples). See parse_gapless(). */
static int s_gapless_skip;

/* --- Seek / progress tracking -------------------------------------------
 * Format lock: the audio chain is configured from the FIRST valid frame of a
 * track only. A seek may land mid-frame and make the decoder report a bogus
 * samprate/channels; reconfiguring from that is the classic "seek -> pitch
 * change" failure. The lock is reset on a real track switch (open_track) but
 * survives an in-track seek and a repeat-one rewind.
 * Progress is counted in DECODED SAMPLES (not byte offset) so it stays correct
 * for VBR; duration comes from the Xing/Info frame count (0 = unknown).
 * All fields here are owned by the decode task; the volatile ones are also
 * read by the UI task through player_progress()/player_seek(). */
static volatile uint32_t s_locked_rate;    /* samprate of the first valid frame */
static volatile int      s_locked_chans;   /* channels of the first valid frame */
static volatile uint32_t s_played_samples; /* per-channel samples emitted this track */
static volatile uint32_t s_total_frames;   /* Xing/Info frame count (0 = unknown) */
static uint32_t s_gapless_end_skip;        /* LAME encoder padding, tail samples to drop */
static uint32_t s_gapless_head_total;      /* initial head skip (for tail-limit math) */
static uint8_t  s_xing_toc[100];           /* time% -> byte-fraction map for seeking */
static long     s_data_offset;             /* byte offset of the first audio frame */
static volatile bool     s_seek_req;       /* UI writes, decode task consumes */
static volatile uint32_t s_seek_seq_req;   /* ++ per posted seek (UI task) */
static volatile uint32_t s_seek_seq_done;  /* == req once applied (decode) */
static volatile uint32_t s_seek_permille;  /* target position, 0..1000 */

static int16_t s_pcm[MP3_PCM_MAX];
EXT_RAM_BSS_ATTR static int16_t s_stereo[MP3_PCM_MAX];
/* ID3v2 tag scratch: filled with ONE sequential fread at track open and
 * parsed entirely in RAM. PSRAM is fine here (never touched on the PCM hot
 * path), and a static buffer avoids allocation failures / fragmentation. */
EXT_RAM_BSS_ATTR static unsigned char s_id3_tag[ID3_TAG_BUF_MAX];

/* --- Playback error reporting ------------------------------------------
 * Errors are sticky: set when a track is aborted / a play request is
 * rejected, cleared once a new track decodes its first frame successfully
 * (real audio progress), so the UI can show why playback stopped. */
const char *player_err_text(player_err_t err)
{
    switch (err) {
    case PLAYER_ERR_OPEN:     return "打开失败";
    case PLAYER_ERR_CORRUPT:  return "文件损坏";
    case PLAYER_ERR_PIPELINE: return "音频卡住";
    case PLAYER_ERR_STALL:    return "播放无响应";
    case PLAYER_ERR_AUDIO:    return "音频不可用";
    case PLAYER_ERR_NONE:
    default:                  return "";
    }
}

static void player_report_error(player_err_t err)
{
    if (err != s_last_err) {
        s_last_err = err;
        ESP_LOGE(TAG, "player error -> %s", player_err_text(err));
    }
}

player_err_t player_last_error(void)
{
    return s_last_err;
}

/* --- Background playlist load ------------------------------------------
 * opendir/readdir over SDSPI is slow (tens of ms), so the track list is built
 * on its own task. The result is published as an IMMUTABLE snapshot via
 * double buffering: a loader fills one playlist_t buffer, then atomically
 * swaps the s_playlist pointer, so readers (UI / decode loop) always see a
 * complete, consistent list and never a half-written one. The UI polls
 * s_playlist->version at its 16 ms cadence, so it never blocks on the load.
 * EXT_RAM_BSS keeps the two playlist buffers out of internal DRAM. */

/* Double buffer: loaders write one, readers see the other via s_playlist. */
EXT_RAM_BSS_ATTR static playlist_t s_pl_a;
EXT_RAM_BSS_ATTR static playlist_t s_pl_b;
/* The live, published snapshot. Swapped atomically (32-bit Xtensa word
 * store is atomic) after a buffer is fully filled. READ-ONLY after publish. */
static playlist_t *volatile s_playlist = &s_pl_a;

static int s_scan_count;          /* mirrored from s_playlist->count for the compat shell */
static uint32_t s_scan_version;   /* mirrored from s_playlist->version */
static bool s_scan_truncated;     /* mirrored from s_playlist->truncated */
static volatile bool s_scan_busy;
static volatile bool s_scan_pending;
static TaskHandle_t s_scan_task;
static TaskHandle_t s_watch_task;   /* decode-stall watchdog (see player_watch_task) */
/* Task check-in counters for the RTC WDT feeder. mp3_watch is the ONLY task
 * that feeds the RTC WDT, so if lvgl or the I2S writer hangs while mp3_watch
 * still runs, the device never resets ("logs freeze, never recovers"). Each
 * supervised task bumps its counter on every loop; the watchdog stops feeding
 * RTC WDT when any active task goes stale, so the 30 s hardware backstop fires
 * with a known reset reason and an RTC_NOINIT snapshot. */
static volatile uint32_t s_lvgl_beat;
#define WATCH_TASK_STUCK_MS 10000

/* --- Random mode: Fisher-Yates shuffle bag -----------------------------
 * Random mode consumes a PRIVATE PERMUTATION of the playlist indices rather
 * than drawing esp_random()%cnt at every track end. A pure draw has no memory:
 * it can repeat one track several times in a short span while others rarely
 * get picked. A bag guarantees every entry appears exactly once per cycle
 * (unbiased Fisher-Yates / Knuth-Durstenfeld), with a de-dup swap at the cycle
 * boundary. The published playlist itself stays read-only; only this index
 * order is permuted. Both the UI task (manual next) and the decode task
 * (natural end / error advance) consume the bag, so all access is serialized
 * by s_shuf_mux. */
static uint16_t s_shuf_order[PLAYER_SCAN_MAX];
static int s_shuf_count;              /* list size the bag was built for */
static int s_shuf_pos;                /* next slot to consume */
static int s_shuf_last = -1;          /* last index picked through the bag */
static uint32_t s_shuf_ver;           /* playlist version the bag was built for */
static SemaphoreHandle_t s_shuf_mux;

/* The whole-card cache is validated by a SOURCE SIGNATURE, not by the cache
 * file's own attributes. The signature is an FNV-1a 32-bit hash folded from
 * the (name + size) of every file entry — directory names are folded too, but
 * not directory sizes — within CACHE_SIG_DEPTH levels below PLAYER_ROOT (see
 * playlist_source_sig()). It is computed both when we write the cache (after a
 * real scan) and again cheaply at boot / on each whole-card request; a mismatch
 * means the SD card's music changed (added / removed / renamed / resized files)
 * and the cache must be rebuilt. We hash size instead of mtime on purpose: FAT
 * mtimes are often unstable across reboots / remounts, so an mtime-based hash
 * would flag an unchanged card as stale and force a full SD re-scan on (almost)
 * every player open. File size is stable and still catches add / remove /
 * rename and any content change that alters the byte length.
 *
 * Cost: a bounded shallow walk (root + up to CACHE_SIG_DEPTH levels of
 * entries, stat() on each), i.e. a few hundred stat() calls at most instead of
 * the full recursive FATFS walk a real scan does — so validation is near
 * instant and the cache is still served instantly when the card is unchanged.
 * player_rescan() / SD remount remain the explicit invalidation paths. */
static bool s_pub_is_whole_card;   /* published snapshot == whole-card list */

/* SD card "generation": bumped whenever the card is (re)mounted so an
 * in-memory whole-card snapshot can be invalidated WITHOUT a synchronous
 * FATFS walk on the UI task. s_loaded_sd_epoch records the generation under
 * which the current whole-card snapshot was published; a mismatch means the
 * card changed and the cache must be re-validated before the in-memory list
 * is trusted. This is what lets player re-entry skip the signature walk
 * entirely (the old code re-validated on every entry, stalling the UI). */
static uint32_t s_sd_epoch;
static uint32_t s_loaded_sd_epoch;

/* Pending scan request kind. true => whole-card, cache preferred (try the
 * on-card cache, fall back to a real scan). false => scan the folder in
 * s_load_root (incl. the forced whole-card scan used by player_rescan()).
 * The signature walk / cache load runs on the scan_task, never the UI task. */
static bool s_req_cache;

/* How many directory levels below PLAYER_ROOT the source signature samples.
 * 2 => root + its subdirs + their subdirs' entries are all hashed (file
 * mtimes included), so a song added anywhere within two levels is detected.
 * Changes deeper than this are not caught by the cheap signature and rely on
 * an explicit player_rescan(); raise this only if your card nests deeper. */
#define CACHE_SIG_DEPTH 2

/* FNV-1a over a track's full path. Used ONLY as a cheap identity token for
 * the UI (same basename in different folders must not look like one song);
 * collisions are harmless because generation also changes on every load. */
static uint32_t track_path_hash(const char *path)
{
    uint32_t h = 2166136261u;   /* FNV-1a 32-bit offset basis */
    for (const char *p = path; *p != '\0'; p++) {
        h ^= (uint8_t)*p;
        h *= 16777619u;
    }
    return h;
}

/* Bounded-depth walk: fold (name + mtime) of every entry into an FNV-1a hash.
 * Recurses into subdirectories only while depth < CACHE_SIG_DEPTH, bounding the
 * work. Returns 0 only if PLAYER_ROOT is unreadable (caller then rescans). */
static uint32_t playlist_source_sig_dir(const char *dir, int depth)
{
    uint32_t h = 2166136261u;   /* FNV-1a 32-bit offset basis */
    DIR *d = opendir(dir);
    if (d == NULL) {
        return 0;
    }
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (s_sd_released) {        /* card is being torn down */
            break;
        }
        if (e->d_name[0] == '.') {   /* skip ".", "..", hidden */
            continue;
        }
        char child[PLAYER_PATH_LEN];
        snprintf(child, sizeof(child), "%s/%s", dir, e->d_name);
        struct stat st;
        if (stat(child, &st) != 0) {
            continue;
        }
        /* Fold the entry name into the hash. */
        for (const char *p = e->d_name; *p != '\0'; p++) {
            h ^= (uint8_t)*p;
            h *= 16777619u;
        }
        /* Fold the entry's size (stable across mounts, unlike FAT mtime) so a
         * content change is caught; directory sizes are meaningless, so only
         * fold size for regular files. Replacing mtime with size keeps the
         * cache valid across reboots / remounts instead of forcing a full SD
         * re-scan on every player open. */
        if (!S_ISDIR(st.st_mode)) {
            h ^= (uint8_t)'#';
            uint32_t sz = (uint32_t)st.st_size;
            for (int i = 0; i < 4; i++) {
                h ^= (uint8_t)(sz >> (i * 8));
                h *= 16777619u;
            }
        }
        if (S_ISDIR(st.st_mode) && depth < CACHE_SIG_DEPTH) {
            h ^= playlist_source_sig_dir(child, depth + 1);
        }
    }
    closedir(d);
    return h;
}

/* Source signature of the whole card: what the cache is supposed to mirror. */
static uint32_t playlist_source_sig(void)
{
    return playlist_source_sig_dir(PLAYER_ROOT, 0);
}

/* The signature stored in the cache file (the `##SIG <hex> <depth>` line), or
 * 0 if the cache is missing / not our M3U8 format / unreadable. */
static uint32_t playlist_cache_stored_sig(void)
{
    FILE *f = fopen(PLAYER_CACHE_FILE, "r");
    if (f == NULL) {
        return 0;
    }
    char line[128];
    uint32_t sig = 0;
    if (fgets(line, sizeof(line), f) != NULL) {
        /* First line is the #EXTM3U marker; compare as a prefix since it
         * carries a trailing newline (an 8-char strncmp would never match). */
        line[strcspn(line, "\r\n")] = '\0';
        if (strcmp(line, "#EXTM3U") == 0 &&
            fgets(line, sizeof(line), f) != NULL) {
            unsigned long v = 0;
            if (sscanf(line, "##SIG %lx", &v) == 1) {
                sig = (uint32_t)v;
            }
        }
    }
    fclose(f);
    return sig;
}

/* True when a readable, well-formed cache exists AND its stored source
 * signature still matches the live card — i.e. the cached list is current and
 * safe to serve without a real scan. */
static bool playlist_cache_valid(void)
{
    uint32_t stored = playlist_cache_stored_sig();
    if (stored == 0) {
        return false;
    }
    uint32_t live = playlist_source_sig();
    return live != 0 && live == stored;
}

/* Forward declaration: a completed real scan persists its result to the
 * on-card cache so the next player entry is instantaneous. Defined further
 * down with the cache read/parse helpers. */
static void playlist_cache_write(const playlist_t *pl);
static int playlist_load_from_cache(playlist_t *work);

/* Compare two entries by their basename, case-insensitive, for a stable
 * folder order (mirrors the display name used elsewhere). */
static int playlist_entry_cmp(const void *a, const void *b)
{
    const playlist_entry_t *pa = (const playlist_entry_t *)a;
    const playlist_entry_t *pb = (const playlist_entry_t *)b;
    const char *ba = strrchr(pa->path, '/');
    const char *bb = strrchr(pb->path, '/');
    ba = (ba != NULL) ? ba + 1 : pa->path;
    bb = (bb != NULL) ? bb + 1 : pb->path;
    int c = strcasecmp(ba, bb);
    if (c != 0) {
        return c;
    }
    /* Same basename in different folders: tie-break by full path so the
     * <ALL> list keeps same-named tracks adjacent and in a stable order. */
    return strcasecmp(pa->path, pb->path);
}

/* Publish a filled work buffer as the new live snapshot (atomic pointer
 * swap). `work` must be one of s_pl_a / s_pl_b NOT currently live. */
static void playlist_publish(playlist_t *work, int n, playlist_src_t src,
                             bool truncated)
{
    work->count = n;
    work->truncated = truncated;
    work->src = src;
    work->version = s_scan_version + 1;   /* monotonic; UI sees a fresh list */
    s_playlist = work;                    /* atomic swap: readers now see it */
    s_scan_count = n;
    s_scan_version = work->version;
    s_scan_truncated = truncated;         /* mirrored for the compat shell */
}

/* Recursively collect .mp3 files under `dir` into `work`, in-place. `depth`
 * bounds recursion so a pathological symlink/cycle can't overflow the stack.
 * Returns the running total; stops early once PLAYER_SCAN_MAX is reached. */
static int playlist_collect_dir(playlist_t *work, int n, const char *dir,
                                int depth, int *overflow)
{
    /* Keep walking even at the cap so `overflow` counts what was left out;
     * a plain early return used to clip large cards with no user-visible hint. */
    if (depth > 16) {
        if (n >= PLAYER_SCAN_MAX && overflow != NULL) {
            (*overflow)++;
        }
        return n;
    }
    DIR *d = opendir(dir);
    if (d == NULL) {
        return n;
    }
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (s_sd_released) {        /* card is being torn down */
            break;
        }
        const char *fn = e->d_name;
        if (fn[0] == '.') {                 /* skip ".", "..", hidden */
            continue;
        }
        char child[PLAYER_PATH_LEN];
        snprintf(child, sizeof(child), "%s/%s", dir, fn);

        /* Decide file vs directory without relying on d_type (unreliable on
         * FATFS): stat the entry. A directory is recursed into; a regular
         * file ending in .mp3 is added. */
        struct stat st;
        if (stat(child, &st) != 0) {
            continue;
        }
        if (S_ISDIR(st.st_mode)) {
            n = playlist_collect_dir(work, n, child, depth + 1, overflow);
        } else if (S_ISREG(st.st_mode)) {
            int len = (int)strlen(fn);
            if (len > 4 && strcasecmp(fn + len - 4, ".mp3") == 0) {
                if (n < PLAYER_SCAN_MAX) {
                    snprintf(work->items[n].path, sizeof(work->items[n].path),
                             "%s", child);
                    n++;
                } else if (overflow != NULL) {
                    (*overflow)++;          /* beyond cap: count, don't store */
                }
            }
        }
    }
    closedir(d);
    return n;
}

/* Load the playlist from a folder source: a recursive scan of PLAYER_ROOT.
 * Fills the idle buffer and publishes it. A future playlist-file source
 * would fill the SAME entry array (keeping file order) and call
 * playlist_publish() — the playback layer is unchanged. */
/* Name of the source currently loaded, for the UI. "全部音乐" when the root
 * is /sdcard/Music, else the folder's basename. */
static char s_src_name[MP3_NAME_LEN];

static void player_load_folder(const char *root)
{
    if (s_sd_released || !hw_sd_is_ready()) {
        return;                     /* never publish a half-walked list */
    }
    playlist_t *work = (s_playlist == &s_pl_a) ? &s_pl_b : &s_pl_a;
    int overflow = 0;
    int n = playlist_collect_dir(work, 0, root, 0, &overflow);
    /* readdir/stat order is arbitrary across directories; sort by name so the
     * list is stable across reloads. Folder source only — a playlist-file
     * source keeps its file order and would skip this sort. */
    if (n > 1) {
        qsort(work->items, (size_t)n, sizeof(playlist_entry_t),
              playlist_entry_cmp);
    }
    /* Remember the display name: the /sdcard/Music source -> "全部音乐", else
     * the selected sub-folder's basename. Bounded copy so GCC's
     * -Wformat-truncation stays quiet (root can be up to PLAYER_PATH_LEN
     * bytes; FATFS leaf names cap at 255). */
    const char *b = strrchr(root, '/');
    const char *base = (b != NULL) ? b + 1 : root;
    if (strcasecmp(base, "Music") == 0) {
        snprintf(s_src_name, sizeof(s_src_name), "全部音乐");
    } else {
        size_t blen = strnlen(base, MP3_NAME_LEN - 1);
        memcpy(s_src_name, base, blen);
        s_src_name[blen] = '\0';
    }
    playlist_publish(work, n, PL_SRC_FOLDER, overflow > 0);
    /* Remember what we just published: the whole-card list only when the
     * scan root was the card root (drives the whole-card cache reuse). */
    s_pub_is_whole_card = (strcmp(root, PLAYER_ROOT) == 0);
    if (s_pub_is_whole_card) {
        /* Stamp the SD generation so a later player re-entry knows this
         * snapshot is current for the card that's plugged in now. */
        s_loaded_sd_epoch = s_sd_epoch;
    }
    /* The on-card cache represents the WHOLE-CARD list only. A sub-folder
     * browse must NOT overwrite it, or the next player entry (which always
     * loads the cache as "全部音乐") would show the wrong list. Persist the
     * cache solely when scanning the whole card. */
    if (strcmp(root, PLAYER_ROOT) == 0) {
        playlist_cache_write(work);
    }
}

const char *player_current_src_name(void)
{
    return s_src_name;
}

/* The directory the next/last folder load scans. Defaults to the whole card
 * (PLAYER_ROOT). Set by player_load(); read by scan_task. Declared at file
 * scope (before scan_task) so the loader task can see it. */
static char s_load_root[PLAYER_PATH_LEN] = PLAYER_ROOT;

static void scan_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (s_sd_released) {
            continue;               /* card gone: drop the request */
        }
        s_scan_busy = true;
        do {
            s_scan_pending = false;
            if (s_req_cache) {
                /* Whole-card load, cache preferred. playlist_load_from_cache()
                 * does the (bounded) source-signature walk itself — but here
                 * it runs on THIS task, NOT the LVGL UI task, so a player
                 * re-entry never stalls the UI. On a miss / stale cache it
                 * returns 0 and we fall through to a real whole-card scan
                 * (which rewrites the cache). */
                playlist_t *work =
                    (s_playlist == &s_pl_a) ? &s_pl_b : &s_pl_a;
                if (playlist_load_from_cache(work) == 0) {
                    player_load_folder(PLAYER_ROOT);
                }
            } else {
                player_load_folder(s_load_root);
            }
        } while (s_scan_pending && !s_sd_released);  /* redo, unless card gone */
        s_scan_busy = false;
    }
}

void player_load(playlist_src_t src, const char *root)
{
    /* Only the folder source is implemented; ignore unknown sources. A future
     * PL_SRC_M3U would dispatch to a player_load_m3u() here without any change
     * to the playback/loop logic. */
    if (src != PL_SRC_FOLDER) {
        ESP_LOGW(TAG, "playlist source %d not implemented", src);
        return;
    }
    if (root == NULL) {
        root = PLAYER_ROOT;
    }
    /* Sub-folder (and forced whole-card) requests are handed straight to the
     * background scan_task — no synchronous SD I/O here. The whole-card
     * cache-preferred path is player_scan_with_cache() (s_req_cache = true);
     * this function always does a real folder scan. */
    strncpy(s_load_root, root, sizeof(s_load_root) - 1);
    s_load_root[sizeof(s_load_root) - 1] = '\0';
    s_req_cache = false;
    s_scan_pending = true;
    if (s_scan_task != NULL) {
        xTaskNotifyGive(s_scan_task);
    }
}

bool player_scan_busy(void)
{
    return s_scan_busy || s_scan_pending;
}

uint32_t player_scan_version(void)
{
    return s_scan_version;
}

int player_scan_count(void)
{
    return s_scan_count;
}

bool player_scan_truncated(void)
{
    return s_scan_truncated;
}

const char *player_scan_name(int i)
{
    if (i < 0 || i >= s_scan_count) {
        return "";
    }
    const char *b = strrchr(s_playlist->items[i].path, '/');
    return (b != NULL) ? b + 1 : s_playlist->items[i].path;
}

const char *player_scan_path(int i)
{
    if (i < 0 || i >= s_scan_count) {
        return "";
    }
    return s_playlist->items[i].path;
}

/* --- ID3v2 skipping + ReplayGain ---------------------------------------
 * The MP3 decoder must never see the ID3v2 tag at the head of the file (its
 * bytes can lock MP3FindSyncWord onto a bogus 0xFFEx frame header and wreck
 * the sample rate), so the tag is skipped. While we are there the tag's
 * frames are scanned for ReplayGain 2.0 metadata (written by PC tools like
 * loudgain): TXXX frames "REPLAYGAIN_TRACK_GAIN" / "REPLAYGAIN_ALBUM_GAIN"
 * (ID3v2.3 / v2.4) or RVA2 frames (ID3v2.4). The gain is pushed into the
 * audio DSP chain as a per-track gain so quiet and loud sources come out at
 * a comparable level (see hw_audio_set_track_gain_db). Parsing is
 * best-effort: any malformed tag simply yields 0 dB. An ID3v2 tag starts
 * with the magic "ID3" + 7 header bytes; the 4 size bytes are "syncsafe"
 * (top bit always 0), so the tag length is (b0<<21)|(b1<<14)|(b2<<7)|b3
 * + 10 header bytes. */

static long id3_big32(const unsigned char *b)
{
    return ((long)b[0] << 24) | ((long)b[1] << 16) |
           ((long)b[2] << 8)  | (long)b[3];
}

static long id3_syncsafe32(const unsigned char *b)
{
    return ((long)(b[0] & 0x7f) << 21) | ((long)(b[1] & 0x7f) << 14) |
           ((long)(b[2] & 0x7f) << 7)  | (long)(b[3] & 0x7f);
}

/* Match `ascii` against a TXXX description that may be ISO-8859-1 / UTF-8
 * (1 byte/char) or UTF-16 (chars interleaved with NUL bytes). Skipping NUL
 * bytes makes the comparison encoding-agnostic. */
static bool id3_desc_matches(const unsigned char *d, size_t n,
                             const char *ascii)
{
    size_t k = 0;
    for (size_t i = 0; i < n && ascii[k] != '\0'; i++) {
        if (d[i] == 0x00) {
            continue;   /* UTF-16 interleave */
        }
        if (d[i] != (unsigned char)ascii[k]) {
            return false;
        }
        k++;
    }
    return ascii[k] == '\0';
}

/* Parse a dB value from the tail of a text frame, skipping UTF-16 NUL
 * interleave and BOM bytes, stopping at the first non-number character
 * ("-6.23 dB" -> -6.23). */
static bool id3_parse_db(const unsigned char *d, size_t n, float *out)
{
    char buf[32];
    size_t k = 0;
    bool started = false;
    for (size_t i = 0; i < n; i++) {
        unsigned char c = d[i];
        if (c == 0x00 || c == 0xFF || c == 0xFE) {
            continue;   /* UTF-16 interleave / BOM bytes */
        }
        if (!started) {
            if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
                started = true;
                buf[k++] = (char)c;
            }
            continue;   /* skip junk before the number */
        }
        if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E') {
            buf[k++] = (char)c;
        }
        else {
            break;      /* e.g. the " dB" suffix */
        }
        if (k + 1 >= sizeof(buf)) {
            break;
        }
    }
    if (!started) {
        return false;
    }
    buf[k] = '\0';
    *out = strtof(buf, NULL);
    return true;
}

/* Parse ONE ID3v2 frame's payload for ReplayGain tags. `d`/`fsz` are the
 * frame body and its full declared size; only the first ~128 bytes are ever
 * needed (TXXX/RVA2 are tiny). `d` must hold min(fsz,128) readable bytes.
 * Shared by the in-RAM walk (small tags) and the streaming walk (large tags
 * with embedded covers). */
static void id3_parse_frame(const unsigned char *fh, const unsigned char *d,
                            long fsz, float *track_gain, float *album_gain,
                            bool *has_track, bool *has_album, int version)
{
    if (memcmp(fh, "TXXX", 4) == 0) {
        size_t rd = (fsz < 96) ? (size_t)fsz : 96;
        if (rd >= 3) {
            int enc = d[0];
            size_t dstart = 1;   /* first description byte */
            if (enc == 1 || enc == 2) {
                /* UTF-16 with BOM (0xFF 0xFE = LE, 0xFE 0xFF = BE):
                 * the BOM sits between the encoding byte and the text,
                 * so the description really starts after it. */
                if (rd >= 3 && ((d[1] == 0xFF && d[2] == 0xFE) ||
                                (d[1] == 0xFE && d[2] == 0xFF))) {
                    dstart = 3;
                }
            }
            size_t de = dstart;   /* description terminator */
            if (enc == 1 || enc == 2) {
                while (de + 1 < rd &&
                       !(d[de] == 0x00 && d[de + 1] == 0x00)) {
                    de++;
                }
            }
            else {
                while (de < rd && d[de] != 0x00) {
                    de++;
                }
            }
            size_t vs = de + ((enc == 1 || enc == 2) ? 2 : 1);
            if (de > dstart && vs < rd) {
                if (id3_desc_matches(d + dstart, de - dstart,
                                     "REPLAYGAIN_TRACK_GAIN")) {
                    *has_track = id3_parse_db(d + vs, rd - vs, track_gain);
                }
                else if (id3_desc_matches(d + dstart, de - dstart,
                                          "REPLAYGAIN_ALBUM_GAIN")) {
                    *has_album = id3_parse_db(d + vs, rd - vs, album_gain);
                }
            }
        }
    }
    else if (memcmp(fh, "RVA2", 4) == 0) {
        /* identification (NUL-terminated Latin-1) + channel type byte
         * (1=right, 2=left, 3=both) + 16-bit signed gain in 0.01 dB
         * steps + peak field (ignored). */
        size_t rd = (fsz < 128) ? (size_t)fsz : 128;
        if (rd >= 6) {
            size_t idlen = 0;
            while (idlen < rd && d[idlen] != 0x00) {
                idlen++;
            }
            bool is_track = (idlen == 5 && memcmp(d, "track", 5) == 0);
            bool is_album  = (idlen == 5 && memcmp(d, "album", 5) == 0);
            if ((is_track || is_album) && idlen + 4 <= rd) {
                int chan = d[idlen + 1];
                int g = (int16_t)(((int)d[idlen + 2] << 8) | d[idlen + 3]);
                if (chan == 1 || chan == 2 || chan == 3) {
                    if (is_track) {
                        *has_track = true;
                        *track_gain = (float)g / 100.0f;
                    }
                    else {
                        *has_album = true;
                        *album_gain = (float)g / 100.0f;
                    }
                }
            }
        }
    }
    (void)version;
}

/* Streaming ReplayGain scan for tags too large to buffer whole (embedded
 * covers make some tags >800 KB). ReplayGain lives in tiny TXXX/RVA2 frames;
 * the bulk is an APIC cover we must NOT read into RAM. Walk frames from the
 * current file position (start of first frame) using forward-only reads:
 * a 10-byte header, then at most 128 payload bytes for candidate frames, and
 * an fseek past everything else. Forward seeks are cheap and avoid the
 * random-read SDSPI hang the old per-frame implementation hit. The caller
 * re-seeks to the end of the tag afterwards. */
static void id3_scan_stream(long start, long avail, int version,
                            float *track_gain, float *album_gain,
                            bool *has_track, bool *has_album)
{
    long pos = 0;   /* bytes consumed from `start` */
    int frames = 0;
    while (pos + 10 <= avail && frames++ < 512) {
        unsigned char fh[10];
        if (fread(fh, 1, sizeof(fh), s_src.fp) != sizeof(fh)) {
            break;
        }
        long fsz = (version >= 4) ? id3_syncsafe32(fh + 4) : id3_big32(fh + 4);
        if (fh[0] == 0x00 || fsz <= 0 || fsz > avail - pos - 10) {
            break;   /* padding / corrupt / extended header: done */
        }
        bool candidate = (memcmp(fh, "TXXX", 4) == 0 ||
                          memcmp(fh, "RVA2", 4) == 0);
        long next = start + pos + 10 + fsz;   /* absolute pos of next frame */
        if (candidate) {
            size_t want = (fsz < 128) ? (size_t)fsz : 128;
            size_t got = fread(s_id3_tag, 1, want, s_src.fp);
            if (got > 0) {
                id3_parse_frame(fh, s_id3_tag, (long)got, track_gain, album_gain,
                                has_track, has_album, version);
            }
        }
        /* Seek over the frame's unread tail (or a whole APIC cover). Always
         * forward — no random reads, so no SDSPI/PSRAM hang. */
        fseek(s_src.fp, next, SEEK_SET);
        pos += 10 + fsz;
#if defined(CONFIG_ESP_TASK_WDT_EN)
        esp_task_wdt_reset();
#endif
    }
}

/* Skip the ID3v2 tag (if any) at the head of the open file past the
 * decoder, and extract ReplayGain metadata into the audio DSP. */
static void parse_id3v2(void)
{
    float track_gain = 0.0f;
    float album_gain = 0.0f;
    bool has_track = false;
    bool has_album = false;
    unsigned char hdr[10];
    long base = ftell(s_src.fp);
    if (fread(hdr, 1, sizeof(hdr), s_src.fp) != sizeof(hdr) ||
        hdr[0] != 'I' || hdr[1] != 'D' || hdr[2] != '3') {
        fseek(s_src.fp, base, SEEK_SET);   /* not an ID3v2 tag: rewind */
        hw_audio_set_track_gain_db(0.0f);
        return;
    }
    long tag_size = id3_syncsafe32(hdr + 6);
    if (hdr[3] < 3) {
        /* ID3v2.2 and older: 3-byte frame IDs, never carries ReplayGain. */
        fseek(s_src.fp, base + 10 + tag_size, SEEK_SET);
        hw_audio_set_track_gain_db(0.0f);
        return;
    }
    /* A corrupt size field can claim more bytes than the file holds.
     * Seeking past EOF would make every later read return 0 (the track
     * silently plays nothing), and the frame walk below would grind across
     * the whole bogus span on SDSPI (minutes, no WDT feed -> reboot).
     * Trust the file: when the declared tag overruns it, seek straight
     * after the 10-byte header and let the decoder resync onto the real
     * audio frames (MP3FindSyncWord scans byte-wise). */
    long flen;
    if (fseek(s_src.fp, 0, SEEK_END) == 0 && (flen = ftell(s_src.fp)) >= 0) {
        if (base + 10 + tag_size > flen) {
            ESP_LOGW(TAG, "ID3v2 size %ld overruns file (%ld bytes), resync",
                     tag_size, flen);
            fseek(s_src.fp, base + 10, SEEK_SET);
            hw_audio_set_track_gain_db(0.0f);
            return;
        }
    }
    if (tag_size <= 0) {
        fseek(s_src.fp, base + 10, SEEK_SET);
        hw_audio_set_track_gain_db(0.0f);
        return;
    }

    /* ---- Large tags (embedded covers): stream-scan for ReplayGain --------
     * A cover makes the tag hundreds of KB — far past ID3_TAG_BUF_MAX. The
     * ReplayGain frames are tiny and live near the tag front, so walk frames
     * with forward-only seeks: read each 10-byte header, buffer at most 128
     * bytes of a TXXX/RVA2 frame, seek over APIC/covers without reading them.
     * This recovers the gain that used to be lost when we skipped the whole
     * tag (which made hot masters play at 0 dB and sound harsh at high volume).
     * Only sequential forward movement — no random reads, so no SDSPI hang. */
    if (tag_size > ID3_TAG_BUF_MAX) {
        long frame_start = base + 10;
        if (hdr[5] & 0x40) {   /* extended header: skip before frame walk */
            unsigned char xh[4];
            if (fseek(s_src.fp, base + 10, SEEK_SET) == 0 &&
                fread(xh, 1, 4, s_src.fp) == 4) {
                long xs = (hdr[3] >= 4) ? id3_syncsafe32(xh) : id3_big32(xh);
                frame_start += xs;
            }
        }
        if (fseek(s_src.fp, frame_start, SEEK_SET) != 0) {
            fseek(s_src.fp, base + 10 + tag_size, SEEK_SET);
            hw_audio_set_track_gain_db(0.0f);
            return;
        }
        float tg = 0.0f, ag = 0.0f;
        bool ht = false, ha = false;
        long avail = (base + 10 + tag_size) - frame_start;
        id3_scan_stream(frame_start, avail, hdr[3], &tg, &ag, &ht, &ha);
        fseek(s_src.fp, base + 10 + tag_size, SEEK_SET);
        float gain = ht ? tg : (ha ? ag : 0.0f);
        ESP_LOGI(TAG, "ID3v2 large tag %ld B: track %.2f dB, album %.2f dB "
                      "(has_track=%d has_album=%d)",
                 tag_size, tg, ag, (int)ht, (int)ha);
        hw_audio_set_track_gain_db(gain);
        return;
    }

    /* ---- Small tag: one sequential read, then parse entirely in RAM ------
     * The old frame walk did fseek + short fread per frame (it read only
     * the first 96/128 bytes of TXXX/RVA2 and seeked past the rest): about
     * two dozen non-aligned SDSPI random reads for a tag with 11 frames.
     * On this board that pattern is a known trigger for an SDSPI / PSRAM
     * bus hang, which freezes both cores so completely that even the
     * direct-to-FIFO console stops. A single sequential read removes it. */
    if (fseek(s_src.fp, base + 10, SEEK_SET) != 0) {
        hw_audio_set_track_gain_db(0.0f);
        return;
    }
    long got = 0;
    while (got < tag_size) {
        size_t want = (size_t)(tag_size - got);
        if (want > MP3_READ_CHUNK) {
            want = MP3_READ_CHUNK;
        }
        size_t n = fread(s_id3_tag + got, 1, want, s_src.fp);
        if (n == 0) {
            break;
        }
        got += (long)n;
#if defined(CONFIG_ESP_TASK_WDT_EN)
        esp_task_wdt_reset();   /* a slow card must not trip the 5 s WDT */
#endif
    }
    if (got != tag_size) {
        ESP_LOGW(TAG, "ID3v2 short read (%ld/%ld), skipping metadata",
                 got, tag_size);
        fseek(s_src.fp, base + 10 + tag_size, SEEK_SET);
        hw_audio_set_track_gain_db(0.0f);
        return;
    }

    const unsigned char *t = s_id3_tag;
    long pos = 0;
    if (hdr[5] & 0x40) {
        /* Extended header (flag 0x40). Its size field excludes itself in
         * v2.4 (syncsafe) but includes itself in v2.3 (plain big-endian). */
        if (pos + 4 <= tag_size) {
            pos += (hdr[3] >= 4) ? id3_syncsafe32(t + pos) : id3_big32(t + pos);
        }
        else {
            pos = tag_size;   /* header unreadable: no frames to scan */
        }
    }

    /* Bounded in-RAM frame walk. A corrupt frame size that points past the
     * buffered tag ends the walk instead of indexing out of bounds. */
    int frames_scanned = 0;
    while (pos + 10 <= tag_size && frames_scanned++ < 512) {
        const unsigned char *fh = t + pos;
        long fsz = (hdr[3] >= 4) ? id3_syncsafe32(fh + 4) : id3_big32(fh + 4);
        if (fh[0] == 0x00 || fsz <= 0 || fsz > tag_size - pos - 10) {
            break;   /* padding / corrupt: done */
        }
        id3_parse_frame(fh, fh + 10, fsz, &track_gain, &album_gain,
                        &has_track, &has_album, hdr[3]);
        pos += 10 + fsz;
    }

    /* The sequential read already leaves the stream here; seek explicitly
     * so a future early-return branch cannot desync the decoder. */
    fseek(s_src.fp, base + 10 + tag_size, SEEK_SET);
    ESP_LOGD(TAG, "ID3v2 tag (%ld bytes, %d frames): track %.2f dB, album %.2f dB",
             tag_size, frames_scanned, track_gain, album_gain);
    float gain = has_track ? track_gain : (has_album ? album_gain : 0.0f);
    hw_audio_set_track_gain_db(gain);
}

/* LAME/Xing gapless priming (industry standard, same as FFmpeg's
 * mp3dec.c: start_skip_samples = start_pad + MP3_DECODER_DELAY):
 * an MP3 encodes 576 samples of encoder priming plus the decoder's 529-sample
 * filter delay. Files carrying a LAME tag declare the encoder part in the
 * 3-byte "encoder delays" field (top 12 bits); we add the decoder delay to
 * get the exact number of leading PCM samples to drop before real audio.
 * Without this the first ~25 ms is silence/junk — most audible on tracks
 * whose first note starts immediately at full level. Files without a
 * Xing/Info + LAME tag have no trustworthy value, so skip nothing. */
#define LAME_DECODER_DELAY_SAMPLES  529
#define LAME_MAX_START_PAD          4095

static void parse_gapless(void)
{
    s_gapless_skip = 0;
    s_gapless_end_skip = 0;
    s_total_frames = 0;
    memset(s_xing_toc, 0, sizeof(s_xing_toc));
    long base = ftell(s_src.fp);
    if (base < 0) {
        return;
    }
    unsigned char h[4];
    if (fread(h, 1, sizeof(h), s_src.fp) != sizeof(h) ||
        h[0] != 0xFF || (h[1] & 0xE0) != 0xE0) {
        fseek(s_src.fp, base, SEEK_SET);
        return;
    }
    /* Side-info size after the 4-byte header: MPEG1 stereo 32/mono 17,
     * MPEG2/2.5 stereo 17/mono 9 (FFmpeg's xing_offtbl). */
    bool lsf = ((h[1] >> 3) & 3) != 3;
    bool mono = ((h[3] >> 6) & 3) == 3;
    long side = lsf ? (mono ? 9 : 17) : (mono ? 17 : 32);

    unsigned char tag[4];
    if (fseek(s_src.fp, base + 4 + side, SEEK_SET) != 0 ||
        fread(tag, 1, sizeof(tag), s_src.fp) != sizeof(tag) ||
        (memcmp(tag, "Xing", 4) && memcmp(tag, "Info", 4))) {
        fseek(s_src.fp, base, SEEK_SET);
        return;
    }
    unsigned char fl[4];
    if (fread(fl, 1, sizeof(fl), s_src.fp) != sizeof(fl)) {
        fseek(s_src.fp, base, SEEK_SET);
        return;
    }
    uint32_t flags = ((uint32_t)fl[0] << 24) | ((uint32_t)fl[1] << 16) |
                     ((uint32_t)fl[2] << 8) | (uint32_t)fl[3];
    /* Xing/Info optional fields, in fixed order. We now actually READ the
     * frame count and TOC instead of just skipping over them: the frame count
     * gives an exact VBR duration and the TOC maps time% -> byte position for
     * accurate seeking. Seek to each field explicitly rather than relying on
     * the current FILE* position, which may not have advanced past a skipped
     * field. `off` ends up at the LAME version string (read below). */
    long off = base + 4 + side + 8;
    long p = off;
    if (flags & 0x01) {           /* frame count */
        unsigned char fc[4];
        if (fseek(s_src.fp, p, SEEK_SET) == 0 && fread(fc, 1, 4, s_src.fp) == 4) {
            s_total_frames = ((uint32_t)fc[0] << 24) | ((uint32_t)fc[1] << 16) |
                             ((uint32_t)fc[2] << 8) | (uint32_t)fc[3];
        }
        p += 4;
    }
    if (flags & 0x02) p += 4;     /* byte count */
    if (flags & 0x04) {           /* TOC: 100 bytes, time% -> byte fraction /256 */
        if (fseek(s_src.fp, p, SEEK_SET) == 0 &&
            fread(s_xing_toc, 1, sizeof(s_xing_toc), s_src.fp) != sizeof(s_xing_toc)) {
            memset(s_xing_toc, 0, sizeof(s_xing_toc));
        }
        p += 100;
    }
    if (flags & 0x08) p += 4;     /* VBR quality */
    off = p;

    /* 9-byte encoder version ("LAME3.99r" here); the delay fields exist
     * only when that starts with "LAME" (or "Lavf"/"Lavc"). */
    unsigned char ver[9];
    if (fseek(s_src.fp, off, SEEK_SET) != 0 ||
        fread(ver, 1, sizeof(ver), s_src.fp) != sizeof(ver) ||
        (memcmp(ver, "LAME", 4) && memcmp(ver, "Lavf", 4) &&
         memcmp(ver, "Lavc", 4))) {
        fseek(s_src.fp, base, SEEK_SET);
        return;
    }
    /* revision(1) + lowpass(1) + peak(4) + radio gain(2) + audio gain(2)
     * + encoding flags(1) + bitrate(1) = 12 bytes, then 3-byte delay. */
    unsigned char d[3];
    if (fseek(s_src.fp, off + 9 + 12, SEEK_SET) != 0 ||
        fread(d, 1, sizeof(d), s_src.fp) != sizeof(d)) {
        fseek(s_src.fp, base, SEEK_SET);
        return;
    }
    uint32_t v = ((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2];
    int start_pad = (int)(v >> 12);
    int end_pad = (int)(v & 0xFFF);   /* LAME encoder padding at the tail */
    if (start_pad > LAME_MAX_START_PAD) {
        ESP_LOGW(TAG, "implausible LAME delay field %06x, ignoring gapless", v);
    }
    else {
        s_gapless_skip = start_pad + LAME_DECODER_DELAY_SAMPLES;
        s_gapless_head_total = (uint32_t)s_gapless_skip;
        /* The LAME delay field packs two 12-bit values: high = encoder delay
         * (priming at head), low = encoder padding (samples appended at tail).
         * Tail trimming (P2-a) uses end_pad; we only trust it when the whole
         * field passed the plausibility check above. */
        s_gapless_end_skip = (uint32_t)end_pad;
        ESP_LOGI(TAG, "gapless: LAME start_pad=%d end_pad=%d, head skip=%d samples (%.1f ms)",
                 start_pad, end_pad, s_gapless_skip,
                 (double)s_gapless_skip * 1000.0 / 44100.0);
    }
    fseek(s_src.fp, base, SEEK_SET);   /* decoder must see the 1st frame */
}

/* Forward declaration: open_track() must be able to release a previous pass. */
static void close_track(void);

/* Forward declaration: decide_next_index() is the single source of truth for
 * mode-based track selection; decode_loop() (defined above) calls it. */
static int decide_next_index(player_repeat_t mode, int ended_index, int cnt,
                             uint32_t ver);

static bool open_track(void)
{
    /* Release anything left over from a previous pass BEFORE overwriting the
     * handles. open_track() is reachable without a matching close_track():
     * the repeat-one seam rewinds the source IN PLACE (s_src.fp and s_dec stay
     * valid) and then re-enters the track loop, which calls open_track() again.
     * Overwriting them leaked one file descriptor AND one heap-allocated helix
     * decoder per loop, so repeat-one managed only a handful of passes before
     * fopen()/MP3InitDecoder() started failing — the "单曲循环" failure. */
    close_track();

    if (s_sd_released || !hw_sd_is_ready()) {
        return false;               /* card is being unmounted */
    }
    if (!hw_sd_io_enter()) {
        return false;               /* teardown gate closed mid-open */
    }
    s_src.fp = fopen(s_path, "rb");
    hw_sd_io_exit();
    if (s_src.fp == NULL) {
        ESP_LOGE(TAG, "open %s failed", s_path);
        return false;
    }
    s_track_fp_open = true;

    s_dec = MP3InitDecoder();
    if (s_dec == NULL) {
        ESP_LOGE(TAG, "MP3InitDecoder failed");
        fclose(s_src.fp);
        s_src.fp = NULL;
        s_track_fp_open = false;
        return false;
    }
    parse_id3v2();   /* skip the tag past the decoder + pick up ReplayGain */
    /* First audio frame starts here (after ID3v2). Seek maps a permille onto
     * bytes relative to this offset, never to the ID3 tag. */
    {
        long pos = ftell(s_src.fp);
        s_data_offset = (pos > 0) ? pos : 0;
    }
    parse_gapless(); /* LAME priming + Xing frame count/TOC (exact duration/seek) */
    clearerr(s_src.fp);      /* drop any stale error/EOF flag from a prior file */
    /* New track: reset progress and release the format lock so the first
     * decoded frame of THIS track reconfigures the audio chain. In-track seek
     * and repeat-one rewind deliberately do NOT touch these (see below). */
    s_played_samples = 0;
    s_locked_rate = 0;
    s_locked_chans = 0;
    s_seek_req = false;
    s_bytes_left = 0;
    s_consumed = 0;
    s_at_eof = false;        /* fresh track: not at end yet */
    s_at_eof_logged = false;
    s_no_sync_refills = 0;   /* fresh track: restart sync-word watchdog */
    s_track_errs = 0;        /* fresh track: restart decode-error watchdog */
    s_pcm_stalls = 0;        /* fresh track: restart pipeline-stall watchdog */
    s_no_prog = 0;           /* fresh track: restart no-progress watchdog */
    s_ever_played = true;    /* a real track is now open: every later switch
                              * (stop->next, manual next/prev, error advance)
                              * has real audio to clear, so the reload block
                              * must use the HARD flush (hw_audio_pipeline_switch)
                              * that overwrites the whole DMA descriptor ring
                              * with silence. This is what kills the "上一首残音"
                              * on a stop-then-next. Set here (not only in
                              * repeat_one_rewind) because open_track() is the
                              * path hit on EVERY normal play — including the
                              * first — so a plain play never leaves s_ever_played
                              * false and silently falls back to the soft flush. */
    return true;
}

static void close_track(void)
{
    if (s_dec != NULL) {
        MP3FreeDecoder(s_dec);
        s_dec = NULL;
    }
    if (s_src.fp != NULL) {
        fclose(s_src.fp);
        s_src.fp = NULL;
        s_track_fp_open = false;
    }
    /* Deliberately NOT parking the I2S channel here: a track switch (next/
     * prev, or list auto-advance) must not stop and restart the clock, or
     * the DMA would clock out stale descriptors and the first write after
     * re-enable would block ~26 ms waiting for the queue. The channel stays
     * enabled across switches; it is parked only when the whole decode loop
     * exits (stop/watchdog), at pause, and by hw_audio_set_player_active
     * itself on the BT route. */
}

/* Rewind the current track for a gapless single-track (repeat-one) loop:
 * seek the source back to byte 0 and REBUILD the helix decoder so the second
 * pass starts from pristine state — a reused decoder keeps bit-reservoir /
 * VBR / resync state that can mis-decode the first frames of the replay. All
 * cursors and watchdogs are reset and the ID3v2 tag is re-skipped (the file
 * may have been re-tagged between passes). Returns false if the seek or the
 * decoder rebuild fails; the caller then falls through to the error path. */
static bool rewind_track(void)
{
    if (fseek(s_src.fp, 0, SEEK_SET) != 0) {
        return false;
    }
    MP3FreeDecoder(s_dec);
    s_dec = MP3InitDecoder();
    if (s_dec == NULL) {
        ESP_LOGE(TAG, "MP3InitDecoder failed on repeat-one rewind");
        return false;
    }
    s_bytes_left = 0;
    s_consumed = 0;
    s_at_eof = false;        /* fresh pass: not at end yet */
    s_no_sync_refills = 0;   /* fresh pass: restart sync-word watchdog */
    s_track_errs = 0;        /* fresh pass: restart decode-error watchdog */
    s_pcm_stalls = 0;        /* fresh pass: restart pipeline-stall watchdog */
    s_no_prog = 0;           /* fresh pass: restart no-progress watchdog */
    s_dbg_frames = 0;
    s_played_samples = 0;    /* progress restarts for the new pass */
    /* Format lock is INTENTIONALLY kept: it is the same file, so the audio
     * chain must not be reconfigured on replay. rate_set in decode_loop also
     * stays true on the repeat-one path. */
    s_seek_req = false;
    clearerr(s_src.fp);      /* drop any stale error/EOF flag before replay */
    parse_id3v2();           /* re-skip the tag + pick up ReplayGain again */
    parse_gapless();         /* re-read LAME priming for this pass */
    hw_audio_set_player_active(true); /* re-arm the pipeline */
    return true;
}

/* Seek within the CURRENT track to `permille` (0..1000) of playback time.
 * This is a mid-track jump, NOT a track switch: it keeps the format lock and
 * reuses the open file, so it must not reconfigure the audio chain or reload
 * the decoder's rate. Returns false if the source cannot be repositioned.
 *
 * Byte target: the Xing TOC maps time% to a byte fraction of the audio data
 * (0..255 / 256), which stays accurate for VBR where byte position and time
 * diverge. Without a TOC we fall back to a linear byte fraction — acceptable
 * for CBR, approximate for untagged VBR (documented, not silent).
 *
 * The decoder is rebuilt like rewind_track(): helix keeps bit-reservoir / VBR
 * / resync state that would mis-decode the first frames at a new position.
 * The format lock is deliberately NOT released — the first frame after a seek
 * may be a false sync header and must not be allowed to change pitch. */
static bool seek_to_permille(uint32_t permille)
{
    if (s_src.fp == NULL || s_dec == NULL) {
        return false;
    }
    if (permille > 1000) {
        permille = 1000;
    }

    /* Total audio bytes = file size - offset of the first audio frame. */
    long cur = ftell(s_src.fp);
    if (cur < 0 || fseek(s_src.fp, 0, SEEK_END) != 0) {
        return false;
    }
    long fsz = ftell(s_src.fp);
    if (fsz < 0) {
        fseek(s_src.fp, cur, SEEK_SET);
        return false;
    }
    long audio_len = fsz - s_data_offset;
    if (audio_len < 2) {
        audio_len = 0;
    }
    long target;
    if (s_xing_toc[0] != 0 || s_xing_toc[99] != 0) {
        /* TOC present: interpolate between the two neighbouring 1% entries.
         * Index = permille/10 (0..100); clamp the upper end. */
        uint32_t idx = permille / 10;
        if (idx > 99) {
            idx = 99;
        }
        uint32_t lo = s_xing_toc[idx];
        uint32_t hi = s_xing_toc[(idx < 99) ? (idx + 1) : 99];
        uint32_t frac = permille % 10;               /* 0..9 within this 1% slot */
        uint32_t byte256 = lo + (((hi - lo) * frac) / 10);
        if (byte256 > 256) {
            byte256 = 256;
        }
        target = s_data_offset + (long)(((uint64_t)audio_len * byte256) / 256);
    }
    else {
        target = s_data_offset + (long)(((uint64_t)audio_len * permille) / 1000);
    }
    if (target < s_data_offset) {
        target = s_data_offset;
    }
    if (target > fsz - 1) {
        target = fsz - 1;
    }
    if (fseek(s_src.fp, target, SEEK_SET) != 0) {
        fseek(s_src.fp, cur, SEEK_SET);
        return false;
    }

    /* Rebuild the decoder to drop bit-reservoir / VBR / resync state from the
     * old position — exactly the reason repeat-one rewind does the same. */
    MP3FreeDecoder(s_dec);
    s_dec = MP3InitDecoder();
    if (s_dec == NULL) {
        ESP_LOGE(TAG, "MP3InitDecoder failed on seek");
        return false;
    }
    s_bytes_left = 0;
    s_consumed = 0;
    s_at_eof = false;
    s_at_eof_logged = false;
    s_no_sync_refills = 0;
    s_track_errs = 0;
    s_pcm_stalls = 0;
    s_no_prog = 0;
    s_read_retries = 0;
    s_dbg_frames = 0;
    clearerr(s_src.fp);
    /* Do NOT re-parse ID3v2 / gapless: we are mid-file, the head priming was
     * already consumed before the seek, and re-applying it would cut real
     * audio. Do NOT reset s_locked_* — the format is a per-track constant. */

    /* Progress jumps to the requested position immediately. When a frame
     * count is known we can express it exactly; otherwise mark it unknown by
     * leaving s_total_frames == 0 (player_progress reports duration 0). */
    if (s_total_frames > 0) {
        s_played_samples = (uint32_t)(((uint64_t)s_total_frames * 1152 * permille) / 1000);
    }
    else {
        s_played_samples = 0;
    }

    /* Drop any decoded PCM still queued from before the jump so old audio
     * does not bleed into the new position. Hard (fade-out) flush on the
     * speaker route: a soft flush cut the old waveform mid-sample into the
     * re-arm silence, which stepped the speaker into its ~5 kHz ringing click
     * (recorded on device as a sharp click on every seek). The hard flush
     * ramps the old PCM out over 20 ms and the writer ramps the new-position
     * PCM back in over 20 ms; BT flushes its PCM ring. */
    hw_audio_pipeline_switch();
    hw_audio_set_player_active(true);
    ESP_LOGI(TAG, "seek %u/1000 -> byte %ld/%ld (%s, %u frames)",
             (unsigned)permille, target, fsz,
             (s_xing_toc[0] != 0 || s_xing_toc[99] != 0) ? "toc" : "linear",
             (unsigned)s_total_frames);
    return true;
}

/* Read up to `want` bytes from the active source into `out`. Returns the
 * number of bytes actually read (0 at end of source).
 *
 * ferror() is ambiguous (SD CRC glitch vs. the driver failing to allocate a
 * DMA buffer) and neither cause invalidates the stream, so re-issue the same
 * read with a backoff before letting the caller treat it as a dead track —
 * see TRACK_MAX_READ_RETRIES. */
static int src_read(void *out, int want)
{
    for (;;) {
        /* Gate the sector read against SD hotplug teardown: once the unmount
         * gate closes, no new SDSPI transaction may start, and hw_sd_unmount()
         * waits for the in-flight count to drain before unmounting FATFS. */
        if (!hw_sd_io_enter()) {
            return 0;
        }
        const int got = (int)fread(out, 1, (size_t)want, s_src.fp);
        const bool err = (ferror(s_src.fp) != 0);
        hw_sd_io_exit();
        if (got > 0 || !err) {
            s_read_retries = 0;   /* progress (or clean EOF): streak cleared */
            return got;
        }
        if (s_stop_req || s_new_req) {
            return 0;             /* leaving anyway; do not spend retries */
        }
        if (s_read_retries >= TRACK_MAX_READ_RETRIES) {
            return 0;
        }
        s_read_retries++;
        ESP_LOGW(TAG, "read error on '%s' (%d/%d), retrying in %d ms",
                 s_name, s_read_retries, TRACK_MAX_READ_RETRIES,
                 READ_RETRY_BACKOFF_MS);
        clearerr(s_src.fp);        /* required, or the retry fails immediately */
        vTaskDelay(pdMS_TO_TICKS(READ_RETRY_BACKOFF_MS));
    }
}

/* Decode-timing instrumentation.
 *
 * The gap between two consecutive I2S writes IS the decode time, and it must
 * stay BELOW the frame duration (1152 samples / sample rate = 24.0 ms at
 * 48 kHz, 26.1 ms at 44.1 kHz) or the DMA ring drains and the stream
 * underruns — the "plays / doesn't play" failure. Accumulated per frame and
 * reported every ~2 s, split into the SD read, MP3Decode and the DSP+write, so
 * the bottleneck is measured rather than guessed at. */
static uint32_t s_tm_read_us;
static uint32_t s_tm_dec_us;
static uint32_t s_tm_out_us;
static uint32_t s_tm_frames;
static int64_t  s_tm_last_log_us;
/* Throttle for the [TIMING] decode-heartbeat line. Was 2 s; raised to 10 s so
 * steady-state playback stays quiet while still surfacing a CPU-budget breach
 * (the "OVER" suffix) within one interval. */
#define TIMING_LOG_INTERVAL_US  (30 * 1000 * 1000)


/* Gapless tail trimming. FFmpeg's end formula for a LAME-tagged MP3 is
 *   end = total_samples - encoder_padding + decoder_delay
 * with start = encoder_delay + decoder_delay. The decoder delay (529) appears
 * at both ends and cancels in the net output length, so the number of samples
 * that should be EMITTED is:
 *   total_samples - head_total + 529 - end_pad
 * where head_total = start_pad + 529 (what we already trimmed at the head).
 * `s_played_samples` counts emitted samples, so this helper returns how many
 * more frames (per-channel) may still be written before hitting tail padding.
 * With no Xing frame count we cannot compute the total, so no tail trim is
 * done (honest degradation; the head trim still applies). */
static size_t gapless_tail_allowance(size_t want_frames)
{
    if (s_total_frames == 0) {
        return want_frames;   /* no frame count: cannot locate the tail */
    }
    const uint64_t total = (uint64_t)s_total_frames * 1152;
    int64_t limit = (int64_t)total - (int64_t)s_gapless_head_total
                    + LAME_DECODER_DELAY_SAMPLES - (int64_t)s_gapless_end_skip;
    if (limit < 0) {
        limit = 0;
    }
    uint64_t played = s_played_samples;
    if (played >= (uint64_t)limit) {
        return 0;   /* all remaining samples are tail padding */
    }
    uint64_t remain = (uint64_t)limit - played;
    if (want_frames > remain) {
        return (size_t)remain;
    }
    return want_frames;
}

/* Decode a single frame and stream it. Returns false on EOF/error. */
static bool decode_frame(bool *rate_set)
{
    const int64_t t_enter = esp_timer_get_time();
    int64_t t_read_done = t_enter;
    if (s_bytes_left < 1024) {
        if (s_consumed > 0) {
            memmove(s_readbuf, s_readbuf + s_consumed, (size_t)s_bytes_left);
            s_consumed = 0;
        }
        int got = src_read(s_readbuf + s_bytes_left,
                           MP3_READ_CHUNK - s_bytes_left);
        s_bytes_left += got;
        t_read_done = esp_timer_get_time();
        if (got == 0) {
            /* A zero read from a blocking FILE* is ambiguous: it means EITHER
             * the file is genuinely exhausted (feof) OR a low-level read error
             * occurred (ferror, e.g. an SDSPI CRC glitch). The old code treated
             * both as "song ended", which cut good tracks short on a transient
             * SD error and left no real notion of "audio is over". Tell them
             * apart: an error that survived src_read()'s retries is a hard
             * failure; genuine EOF lets us stop hunting for more frames and
             * end the track cleanly below. */
            if (ferror(s_src.fp)) {
                /* src_read() already re-issued this read with a backoff and
                 * the stream is still dead. The most common cause is not the
                 * file at all: the SD driver failing to get a DMA buffer out of
                 * an exhausted internal MALLOC_CAP_DMA pool looks exactly like
                 * this. Flag it as starved so the end-of-track logic does not
                 * charge it to the corrupt-file budget. */
                ESP_LOGE(TAG, "read error on '%s' after %d retries, aborting track",
                         s_name, s_read_retries);
                s_track_errored = true;
                s_track_starved = true;
                player_report_error(PLAYER_ERR_PIPELINE);
                return false;
            }
            s_at_eof = true;   /* no more bytes will ever come from this file */
            if (!s_at_eof_logged) {
                s_at_eof_logged = true;
                /* EOFDIAG: tell a genuinely short/truncated SD copy apart from a
                 * mis-detected EOF. If 'at' is far below 'size' the file had more
                 * bytes the decoder never reached (seek/corruption bug); if they
                 * match, the SD copy really ended here. */
                long at = ftell(s_src.fp);
                fseek(s_src.fp, 0, SEEK_END);
                long size = ftell(s_src.fp);
                fseek(s_src.fp, at, SEEK_SET);
                ESP_LOGW(TAG,
                         "[EOFDIAG] '%s' feof at %ld / %ld bytes (%.1f%%)",
                         s_name, at, size,
                         size > 0 ? (double)at * 100.0 / (double)size : 0.0);
            }
        }
        if (s_at_eof && s_bytes_left < 2) {
            return false;   /* natural end of file */
        }
    }

    int offset = MP3FindSyncWord(s_readbuf + s_consumed, s_bytes_left);
    if (offset < 0) {
        /* No sync word in buffer: discard and refill next call. */
        ESP_LOGD(TAG, "no sync word in %d buffered bytes, refilling",
                 s_bytes_left);
        s_consumed = 0;
        s_bytes_left = 0;
        if (s_at_eof) {
            /* Past the real end of the file, so any bytes left are trailing
             * (padding / ID3v1 / garbage), never more audio. End the track as
             * a natural finish instead of spinning the no-sync watchdog toward
             * a false "corrupt" verdict. */
            return false;
        }
        if (++s_no_sync_refills >= 64) {
            ESP_LOGE(TAG, "no MP3 sync word after 64 refills, aborting track");
            s_track_errored = true;
            player_report_error(PLAYER_ERR_CORRUPT);
            return false;
        }
        return true;
    }
    s_no_sync_refills = 0;
    s_consumed += offset;
    s_bytes_left -= offset;

    int cons_pre_decode = s_consumed;
    unsigned char *p = s_readbuf + s_consumed;
    int status = MP3Decode(s_dec, &p, &s_bytes_left, s_pcm, 0);
    s_consumed = (int)(p - s_readbuf);
    int consumed_this = s_consumed - cons_pre_decode;
    const int64_t t_dec_done = esp_timer_get_time();

    if (status != 0) {
        /* Skip one byte and resync. Bounded: past TRACK_MAX_DECODE_ERRS the
         * file is treated as corrupt instead of letting the byte-by-byte
         * resync spin the CPU forever on garbage (which also keeps the
         * task-WDT quiet — this is the graceful, fast path). */
        ESP_LOGD(TAG, "MP3Decode status=%d at consumed=%d, resyncing",
                 status, s_consumed);
        if (s_at_eof) {
            /* Decode failed but the file is already exhausted: the failing
             * bytes are trailing junk past the real audio, not a corrupt
             * track. End naturally rather than flagging CORRUPT — otherwise a
             * perfectly good song with a padded/garbage tail would be
             * misjudged as broken. */
            return false;
        }
        if (++s_track_errs >= TRACK_MAX_DECODE_ERRS) {
            ESP_LOGE(TAG, "track '%s' too many decode errors (%d), aborting",
                     s_name, s_track_errs);
            s_track_errored = true;
            player_report_error(PLAYER_ERR_CORRUPT);
            return false;
        }
        if (s_consumed < MP3_READ_CHUNK - 1) {
            s_consumed++;
            s_bytes_left--;
        }
        else {
            s_consumed = 0;
            s_bytes_left = 0;
        }
        return true;
    }
    s_track_errs = 0;

    MP3FrameInfo info;
    MP3GetLastFrameInfo(s_dec, &info);
    /* No-progress guard: a frame that is reported decoded OK yet consumed no
     * bytes AND produced no samples is pathological (e.g. a malformed frame the
     * decoder loops on). Without this, compute_frame would re-sync onto the same
     * bytes and spin at 100% CPU forever, starving the stall watchdog and — if
     * the task WDT is not subscribed — freezing the device with no log. A
     * healthy track always advances the file or emits audio, so a short streak
     * of pure no-progress frames is unmistakably corrupt. */
    if (info.outputSamps == 0 && consumed_this == 0) {
        if (s_at_eof) {
            /* Trailing no-op frames past EOF: the logical end of audio. */
            return false;
        }
        if (++s_no_prog >= 16) {
            ESP_LOGE(TAG, "decode made no progress for %d frames, aborting '%s'",
                     s_no_prog, s_name);
            s_track_errored = true;
            player_report_error(PLAYER_ERR_CORRUPT);
            return false;
        }
    }
    else {
        s_no_prog = 0;
    }
    /* Format lock (完整 seek 契约): the audio chain is configured ONCE from
     * the first plausible frame of a track and never re-probed. A seek can land
     * mid-frame; if the bytes happen to look like a sync word the decoder may
     * report a bogus samprate/channels. Reconfiguring from that was the classic
     * "seek -> pitch change" failure. Every later frame (including the first
     * after a seek) is checked against the lock and ignored if it disagrees. */
    int play_chans;
    if (!*rate_set) {
        static const int valid_rates[] = {
            8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000
        };
        bool rate_ok = false;
        for (size_t k = 0; k < sizeof(valid_rates) / sizeof(valid_rates[0]); k++) {
            if (info.samprate == valid_rates[k]) { rate_ok = true; break; }
        }
        if (!rate_ok || (info.nChans != 1 && info.nChans != 2)) {
            ESP_LOGD(TAG, "implausible first-frame format %u Hz/%d ch, skipping",
                     (unsigned)info.samprate, info.nChans);
            return true;   /* not a trustworthy first frame; keep looking */
        }
        hw_audio_set_sample_rate((uint32_t)info.samprate);
        *rate_set = true;
        s_locked_rate = (uint32_t)info.samprate;
        s_locked_chans = info.nChans;
        s_dbg_rate = (uint32_t)info.samprate;
        play_chans = info.nChans;
        ESP_LOGI(TAG, "first frame: %u Hz, %d ch, %d kbps, %d samples/frame (locked)",
                 (unsigned)info.samprate, info.nChans, info.bitrate,
                 info.outputSamps);
    }
    else {
        if ((uint32_t)info.samprate != s_locked_rate ||
            info.nChans != s_locked_chans) {
            ESP_LOGD(TAG, "frame %u Hz/%d ch disagrees with lock %u/%d, ignoring",
                     (unsigned)info.samprate, info.nChans,
                     (unsigned)s_locked_rate, s_locked_chans);
            return true;   /* do not reconfigure the audio chain from a stray frame */
        }
        play_chans = s_locked_chans;
    }

    s_dbg_frames++;
    if (s_dbg_frames % 50 == 0) {
        ESP_LOGD(TAG, "frame #%u consumed=%d out=%d",
                 (unsigned)s_dbg_frames, s_consumed, info.outputSamps);
    }

    /* Trim LAME encoder priming at the head (s_gapless_skip is in
     * per-channel samples). For stereo the decoded buffer holds interleaved
     * L/R pairs, so drop `skip` PAIRS from the front; for mono drop `skip`
     * samples before the L/R duplication. The remaining samples of the same
     * frame are kept — dropping the whole frame would cut real audio. */
    int skip = 0;
    if (s_gapless_skip > 0 && info.nChans > 0 && info.outputSamps > 0) {
        const int avail = info.outputSamps / info.nChans;
        skip = (s_gapless_skip < avail) ? s_gapless_skip : avail;
        s_gapless_skip -= skip;
    }

    audio_write_result_t wr;
    size_t frames_played = 0;   /* per-channel frames actually written -> progress */
    if (play_chans >= 2) {
        /* Stereo / multichannel: outputSamps is the total sample count, so the
         * number of stereo frames to write is outputSamps / 2. Bound it like
         * the mono branch: a malformed frame must never let the DSP/ring read
         * past s_pcm[], and a negative outputSamps must not wrap into a huge
         * size_t. Helix normally reports 2304 (1152 stereo frames). */
        size_t frames = 0;
        if (info.outputSamps > 0) {
            frames = (size_t)info.outputSamps / 2;
            if (frames > MP3_PCM_MAX / 2) {
                frames = MP3_PCM_MAX / 2;
            }
        }
        const size_t drop = (size_t)skip;
        if (drop >= frames) {
            wr = AUDIO_WRITE_OK;   /* whole frame was priming */
        }
        else {
            /* Trim the LAME tail padding: only emit the frames still inside
             * the gapless output window. */
            const size_t n = gapless_tail_allowance(frames - drop);
            if (n == 0) {
                wr = AUDIO_WRITE_OK;   /* all remaining frames are tail padding */
            }
            else {
                wr = hw_audio_write_pcm(s_pcm + drop * 2, n);
                frames_played = n;
            }
        }
    }
    else if (play_chans == 1) {
        /* Genuine mono output from the decoder: upmix to stereo by duplicating
         * each sample into L and R. Bound the loop to the stereo buffer so a
         * mislabeled frame can never overflow s_stereo (MP3_PCM_MAX / 2 frames). */
        const int frames = (info.outputSamps < MP3_PCM_MAX / 2)
                               ? info.outputSamps : (MP3_PCM_MAX / 2);
        const size_t n = gapless_tail_allowance((size_t)(frames - skip));
        const int end = (skip + (int)n > frames) ? frames : (skip + (int)n);
        for (int i = skip; i < end; i++) {
            s_stereo[2 * (i - skip)] = s_pcm[i];
            s_stereo[2 * (i - skip) + 1] = s_pcm[i];
        }
        wr = (n == 0) ? AUDIO_WRITE_OK
                      : hw_audio_write_pcm(s_stereo, n);
        frames_played = n;
    }
    else {
        /* nChans == 0 (a malformed first frame some decoders report): there is
         * nothing to play, but it is not a hard error — just skip the frame so
         * the no-progress guard above can still catch a truly stuck track. */
        wr = AUDIO_WRITE_OK;
    }
    if (wr == AUDIO_WRITE_STALLED) {
        /* The I2S DMA is not consuming (bounded write timed out). With
         * .auto_clear = true the TX out-link never stops, so a stall now means a
         * genuine pipeline problem (not a wedged out-link a rebuild would fix).
         * A one-off hitch must not abort the track: only N CONSECUTIVE stalls
         * count; the pipeline error is the honest outcome. */
        if (++s_pcm_stalls >= TRACK_MAX_PIPELINE_STALLS) {
            ESP_LOGE(TAG, "audio pipeline stalled %d times, aborting track",
                     s_pcm_stalls);
            s_track_errored = true;
            player_report_error(PLAYER_ERR_PIPELINE);
            return false;
        }
    }
    else {
        /* Any non-stalled result (OK, or ABANDONED on a pause/stop) clears the
         * consecutive-stall streak — a brief decode/SD hiccup is not evidence
         * the DMA is wedged. */
        s_pcm_stalls = 0;
        if (wr == AUDIO_WRITE_OK) {
            /* Progress in decoded per-channel samples (accurate for VBR).
             * Only count frames actually handed to the output; priming-trimmed
             * frames (frames_played==0) and abandoned/stalled writes do not
             * advance the position. */
            s_played_samples += frames_played;
            if (s_last_err != PLAYER_ERR_NONE) {
                /* First real audio progress of the new track: clear any sticky
                 * error from a previously failed track/play request. */
                player_report_error(PLAYER_ERR_NONE);
            }
        }
    }

    /* Throughput accounting.
     *
     * IMPORTANT: `out` is dominated by the INTENTIONAL block on I2S DMA
     * back-pressure — that is the mechanism that paces the decoder to the
     * hardware clock (see the architecture comment at the top of audio.c), so
     * counting it as work and comparing the total against the frame budget is
     * wrong: a perfectly healthy pipeline sits at ~100% of the budget BY
     * DESIGN (the slack is spent waiting for the DMA). Only real CPU work —
     * the SD read + MP3Decode + the DSP before the write — must stay under
     * the budget, so that is what is judged here; `paced` is reported for
     * information only. */
    const int64_t t_out_done = esp_timer_get_time();
    s_tm_read_us += (uint32_t)(t_read_done - t_enter);
    s_tm_dec_us  += (uint32_t)(t_dec_done - t_read_done);
    s_tm_out_us  += (uint32_t)(t_out_done - t_dec_done);
    s_tm_frames++;
    if (t_out_done - s_tm_last_log_us > TIMING_LOG_INTERVAL_US) {
        const uint32_t n = s_tm_frames;
        const uint32_t cpu_us   = (s_tm_read_us + s_tm_dec_us) / n;
        const uint32_t paced_ms = (s_tm_out_us / n + 500) / 1000;
        const uint32_t budget = s_dbg_rate
            ? (uint32_t)((uint64_t)1152 * 1000000u / s_dbg_rate) : 26122u;
        ESP_LOGI(TAG, "[TIMING] %u fr: %u%% paced %ums %s",
                 (unsigned)n,
                 (unsigned)(cpu_us * 100u / budget),
                 (unsigned)paced_ms,
                 cpu_us > budget ? "OVER" : "ok");
        s_tm_read_us = s_tm_dec_us = s_tm_out_us = 0;
        s_tm_frames = 0;
        s_tm_last_log_us = t_out_done;
    }

    return true;
}

static void decode_loop(void)
{
    s_in_decode_loop = true;
    for (;;) {
#if defined(CONFIG_ESP_TASK_WDT_EN)
        /* The task WDT only knows what we feed it (no auto-exemption for
         * blocked tasks in this IDF): reset on every loop pass so a normal
         * track/pause cycle never trips it, while a busy-hang (spinning
         * decode, wedged driver) still fires it after the 5 s timeout. */
        esp_task_wdt_reset();
#endif
        if (s_new_req) {
            s_new_req = false;
            /* Clear any PCM still sitting in the ring (and reset the DMA queue)
             * from the PREVIOUS track BEFORE loading the new one. Without this,
             * a stop pressed and then a next-track started before the decode
             * loop finished tearing down — or any manual next/prev — would let
             * the writer drain the old track's tail into the new track: the
             * "上一首残音" bug.
             *
             * Hard vs soft: a hard switch (hw_audio_pipeline_switch) ALSO
             * overwrites the whole DMA descriptor ring with silence. It does two
             * things: (1) kills previous-track PCM left in descriptors AHEAD of
             * the DMA pointer (the "still has residual" fix), and (2) re-links the
             * ESP32 I2S out-link by flooding fresh descriptors ("re-arm DMA
             * descriptors"), which recovers a DMA desync that otherwise leaves the
             * NEXT track silent — the UI shows it playing but no audio comes out.
             * The silent "next song" failure was NOT an out-link desync to re-arm
             * with silence: it was the I2S TX out-link genuinely STOPPING when the
             * PCM ring drained (i2s_channel_write then blocks forever for a credit
             * that never arrives). Fixed structurally in audio.c via .auto_clear =
             * true: the DMA loops the ring transmitting silence while idle, so a new
             * write is always picked up and the next track plays with no stop/start.
             * With auto_clear the HARD flush is no longer needed to re-arm, so
             * auto-advance / repeat-one pass soft=true for a seamless seam (no
             * ~280 ms gap). The hard flush still erases residual PCM ahead of the
             * pointer on a manual next/prev ("上一首残音"). */
            if (s_switch_soft) {
                hw_audio_pipeline_flush();
            } else if (s_ever_played) {
                hw_audio_pipeline_switch();
            } else {
                hw_audio_pipeline_flush();
            }
            s_switch_soft = false;
            strncpy(s_path, s_new_path, sizeof(s_path) - 1);
            s_path[sizeof(s_path) - 1] = '\0';
            strncpy(s_name, s_new_name, sizeof(s_name) - 1);
            s_name[sizeof(s_name) - 1] = '\0';
            /* 显式 index 优先：手动切歌/自动连播/错误前进都经 player_play_index
             * 写入 s_new_index，重载时直接采用，避免依赖路径回查。路径回查仅在
             * 列表被扫描任务换源/重排时可能失败，导致 s_index=-1，进而 list-loop/
             * 单曲/随机 在 I2S 下全部失效。无显式 index（直接 player_play(path)）
             * 时退回路径回查以保持兼容。 */
            if (s_new_index >= 0 && s_new_index < s_playlist->count) {
                s_index = s_new_index;
            } else {
                /* 显式 index 失效（列表被换源/重排/缩短，或本次请求没有显式
                 * index）：退回路径回查，保证 s_index 恒为"当前列表"内的有效
                 * 下标。越界的 index 会让后续连播/切歌算到错误的曲目，UI 也
                 * 无法把高亮跟到真正在播的那一首。 */
                s_index = -1;
                for (int k = 0; k < s_playlist->count; k++) {
                    if (strcmp(s_playlist->items[k].path, s_path) == 0) {
                        s_index = k;
                        break;
                    }
                }
            }
            s_new_index = -1;
            /* Publish the new identity AFTER path/name/index are settled but
             * BEFORE open_track() can fail/auto-advance: the UI must see the
             * track it is about to play even when the open fails instantly.
             * Generation bumps even on a replay of the same path so a
             * stop/restart is not mistaken for "still the same track". */
            s_song_path_hash = track_path_hash(s_path);
            s_song_generation++;
            ESP_LOGI(TAG, "[MODE] play req: '%s' (idx=%d, repeat=%d)",
                     s_name, s_index, (int)s_repeat);
            /* A pending user stop must survive: player_stop() clears
             * s_new_req, so this block only runs when the request is real. */
            s_stop_req = false;
            s_pause_req = false;
        }
        /* Stop check BEFORE opening the track: a user stop pressed during a
         * track-switch transition (s_new_req was just cleared by player_stop)
         * must not be followed by a pointless open+play of the old request. */
        if (s_stop_req) {
            break;
        }

        s_track_errored = false;
        s_track_starved = false;   /* per-track: not proven corrupt yet */
        s_read_retries = 0;
        if (!open_track()) {
            /* Failed to even open the file (deleted since the scan, card
             * hiccup, ...): report and fall through to the shared
             * end-of-track handling below, which auto-advances the list
             * instead of stopping the whole session on one bad file. */
            player_report_error(PLAYER_ERR_OPEN);
            s_track_errored = true;
        }
        else {
            ESP_LOGI(TAG, "start track '%s'", s_name);
            /* 直写模式下无 ring 需预热：首帧解码前即可声明 I2S 归属（通道
             * 直到首个 PCM 帧写入时才真正使能，时钟不会先于数据启动，采样率
             * 也在首帧时立即生效）。旧架构"首帧后才激活"会丢弃每曲首帧，
             * 且与 feed 任务握手存在概率性竞态导致整曲无声。 */
            hw_audio_set_player_active(true);

            bool rate_set = false;
            int frame_cnt = 0;
            s_dbg_frames = 0;             /* reset debug frame counter */
            while (!s_stop_req && !s_new_req) {
                /* Decode-progress heartbeat for the stall watchdog: this
                 * runs once per frame, so while PLAYING a healthy pipeline
                 * keeps it fresh and a task stuck inside decode_frame (SD
                 * read, BT send, ...) lets it go stale. */
                s_decode_beat_ms = (uint32_t)(esp_timer_get_time() / 1000);
#if defined(CONFIG_ESP_TASK_WDT_EN)
                esp_task_wdt_reset();
#endif
                if (s_pause_req) {
                    /* Wait on the REQUEST FLAG, not on the notify alone:
                     * player_play() called from inside this loop (single-track
                     * replay / list auto-advance) self-notifies the task, and
                     * a stale notification would make ulTaskNotifyTake return
                     * pdTRUE instantly and eat the first pause after a track
                     * switch — the player would keep decoding in silence
                     * (frames abandoned) under a PAUSED UI. Consuming the
                     * stale notify here is harmless; only a real resume
                     * (player_toggle clears s_pause_req), a stop, or a new
                     * track request (UI next/prev while paused) exits. The
                     * 2 s timeout still lets the WDT feed run while paused.
                     *
                     * s_decode_beat_ms is deliberately NOT refreshed in here.
                     * A real pause puts s_state in PLAYER_PAUSED, which the
                     * stall watchdog skips, so refreshing bought nothing for
                     * the legitimate case — while it did hide the broken one:
                     * a pause flag left stuck with s_state still PLAYING spun
                     * here forever, silent and audio-less, with the beat kept
                     * fresh so the watchdog stayed quiet and the RTC watchdog
                     * kept being fed (no reset either) — the "frozen log,
                     * never recovers" failure. Letting the beat go stale makes
                     * that state visible and self-recovering instead. */
                    ESP_LOGI(TAG, "paused: waiting for resume");
                    uint32_t paused_for = 0;
                    while (s_pause_req && !s_stop_req && !s_new_req) {
#if defined(CONFIG_ESP_TASK_WDT_EN)
                        esp_task_wdt_reset();
#endif
                        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000)) == pdFALSE) {
                            if (paused_for < PAUSE_STUCK_MS) {
                                paused_for += 2000;   /* saturate, never wrap */
                            }
                            /* A GENUINE user pause (s_state == PLAYER_PAUSED) is
                             * not a failure: the user may leave the track paused
                             * for as long as they like — notably while the screen
                             * blanks on the idle timer — and resume arrives
                             * simply by player_toggle() clearing s_pause_req,
                             * which this loop re-checks every 2 s, so a lost
                             * notify can never wedge it (each iteration also
                             * feeds the WDT). Only the INCONSISTENT case is a
                             * fault worth recovering: the pause flag stuck while
                             * the state still claims PLAYING, i.e. the "frozen
                             * log, never recovers" failure. Force-resume only
                             * that, so a real pause is never cancelled. */
                            if (paused_for >= PAUSE_STUCK_MS &&
                                s_state != PLAYER_PAUSED) {
                                ESP_LOGE(TAG,
                                         "[WATCHDOG] pause flag stuck (state=%d) "
                                         "%ums; force-resuming playback",
                                         (int)s_state, (unsigned)paused_for);
                                s_pause_req = false;
                                s_state = PLAYER_PLAYING;
                                hw_audio_set_player_active(true);
                                break;
                            }
                        }
                    }
                    if (s_stop_req || s_new_req) {
                        break;   /* stop or track switch: end this track */
                    }
                    continue;
                }
                /* In-track seek (from player_seek, UI task). Consume at the
                 * frame boundary: repositioning mid-decode would be unsafe.
                 * The format lock is preserved by seek_to_permille(), so the
                 * next decoded frame cannot change pitch. Stop/switch wins if
                 * it arrived first (checked at the loop top and pause block). */
                if (s_seek_req) {
                    uint32_t target = s_seek_permille;
                    s_seek_req = false;
                    if (!seek_to_permille(target)) {
                        ESP_LOGE(TAG, "seek %u/1000 failed", (unsigned)target);
                    }
                    /* Mark the seek applied AFTER seek_to_permille() so the
                     * counters already reflect the new position when the UI
                     * stops pinning the target display (player_seek_pending). */
                    s_seek_seq_done = s_seek_seq_req;
                    continue;   /* next iteration decodes from the new position */
                }
                if (!decode_frame(&rate_set)) {
                    break;
                }
                frame_cnt++;
                /* (Playback heartbeat removed: it was INFO noise every ~256
                 * frames. Health is still observable via the [TIMING] line.) */
            }

            ESP_LOGI(TAG,
                     "track ended: frames=%u (~%u ms est.), %s, pending=%u B",
                     (unsigned)frame_cnt,
                     s_dbg_rate ? (unsigned)((uint64_t)frame_cnt * 1152 /
                                             s_dbg_rate * 1000) : 0,
                     s_stop_req ? "stopped by user"
                                : s_track_errored ? "aborted (error)"
                                                  : "reached EOF",
                     (unsigned)hw_audio_pending());
            /* 单曲循环也走显式 index：直接用当前曲目 index 重播，与 list-loop /
             * 随机 共用 decide_next_index + player_play_index 的连播路径，三种模式
             * 行为一致。s_index 现在恒为待播曲目的显式下标，可安全按 index 重开
             * 当前曲目。seam 停顿（先 flush 再延时）保留，避免上一遍尾音渗入重播；
             * 仅当曲目不在列表（无显式 index）时退回原地 rewind 兜底。 */
            if (!s_stop_req && !s_new_req && !s_track_errored &&
                s_repeat == PLAYER_REPEAT_ONE) {
                if (s_index >= 0) {
                    ESP_LOGI(TAG, "repeat one: replaying by index %d '%s'",
                             s_index, s_name);
                    /* No explicit flush: player_play_index_ex() triggers the
                     * soft flush in the reload block below. Doing it here too
                     * ran i2s_seam_rearm() twice (disable+enable back to back)
                     * and wedged the out-link -> all later tracks silent with
                     * only hiss. The 120 ms gap lets the DMA tail finish; the
                     * rearm's own ~280 ms silence keeps the seam clean. */
                    vTaskDelay(pdMS_TO_TICKS(REPEAT_ONE_GAP_MS));
                    player_play_index_ex(s_index, true);   /* 单曲循环:auto_clear 保证 DMA 不停止,软切换无缝 */
                    continue;   /* 重载块按 s_new_index 重开当前曲目 */
                }
                /* 兜底：当前曲目不在列表（无显式 index）时原地 rewind */
                if (!rewind_track()) {
                    ESP_LOGE(TAG, "repeat-one rewind failed for '%s'", s_name);
                    s_track_errored = true;
                }
                else {
                    /* BT flushes its PCM ring; the speaker route just drains
                     * (see hw_audio_pipeline_flush). */
                    hw_audio_pipeline_flush();
                    vTaskDelay(pdMS_TO_TICKS(REPEAT_ONE_GAP_MS));
                    ESP_LOGI(TAG, "repeat one: replaying '%s'", s_name);
                    continue;   /* re-enter the track loop with the same file */
                }
            }
            close_track();
        }

        if (s_new_req) {
            continue;   /* switch to the newly requested track */
        }
        if (s_stop_req) {
            break;      /* user stopped (or the watchdog stopped us): end loop */
        }
        /* The track failed (open / corrupt / pipeline): auto-advance so a
         * broken file never wedges the list, skipping the current track even
         * under REPEAT_ONE (replaying a corrupt file would spin forever).
         * Give up after too many consecutive failures so a card full of bad
         * files ends in a visible error instead of a silent cycle. */
        if (s_track_errored) {
            /* A track lost to failing SD reads is not evidence of a bad file,
             * so it gets its own budget and a real pause. Charging it to the
             * 8-strike corrupt-file budget made one memory shortage look like
             * "every track on the card is broken": eight tracks died within
             * ~200 ms and playback stopped for good. */
            if (s_track_starved) {
                if (++s_starve_count >= TRACK_MAX_STARVED_FAILS) {
                    ESP_LOGE(TAG, "%d tracks starved by failing SD reads, stopping",
                             s_starve_count);
                    break;
                }
                ESP_LOGW(TAG, "SD reads keep failing (%d/%d), pausing %d ms before the next track",
                         s_starve_count, TRACK_MAX_STARVED_FAILS,
                         STARVED_BACKOFF_MS);
                vTaskDelay(pdMS_TO_TICKS(STARVED_BACKOFF_MS));
            }
            else if (++s_fail_count >= TRACK_MAX_CONSEC_FAILS) {
                ESP_LOGE(TAG, "%d consecutive failed tracks, stopping",
                         s_fail_count);
                break;
            }
            playlist_t *pl = s_playlist;   /* one snapshot: count + version agree */
            const int cnt = pl->count;
            if (cnt <= 0) {
                break;   /* no list to advance to: stop with the error visible */
            }
            /* 与自然结束一致：错误前进也走显式 index + decide_next_index，
             * 让随机/单曲（错误时落到下一曲）在错误分支同样生效。 */
            const int next = decide_next_index(s_repeat, s_index, cnt, pl->version);
            if (next < 0) {
                break;
            }
            player_play_index(next);
            continue;
        }
        s_fail_count = 0;
        s_starve_count = 0;

        /* Natural end of track: pick the next entry from the repeat mode.
         * (Single-track loop never reaches here: it replays the file in place
         * inside the track block above.) decide_next_index() returns -1 to
         * stop when the list is empty or the mode is list-loop but the current
         * track is not in the list (s_index < 0) — no auto-advance into the
         * void.
         *
         * Drain first: the ring buffer + async writer decoupled the decoder's
         * EOF from real playback, so without this the "song ended" moment is
         * undetectable (decoder is ~300 ms ahead) and the next track would
         * start on top of the previous tail. Waiting for the audio to actually
         * finish makes the boundary perceptible AND lets the UI mark the track
         * as ended coherently. */
        ESP_LOGI(TAG, "[DRAINDBG] natural-end drain begin: pending=%u B playing=%d",
                 (unsigned)hw_audio_pending(), (int)hw_audio_is_playing());
        hw_audio_drain_blocking();
        ESP_LOGI(TAG, "[DRAINDBG] natural-end drain done: pending=%u B playing=%d",
                 (unsigned)hw_audio_pending(), (int)hw_audio_is_playing());
        playlist_t *pl = s_playlist;   /* one snapshot: count + version agree */
        const int cnt = pl->count;
        const int next = decide_next_index(s_repeat, s_index, cnt, pl->version);
        if (next < 0) {
            break;
        }
        ESP_LOGI(TAG, "[MODE] natural end: repeat=%d from %d -> %d (cnt=%d)",
                 (int)s_repeat, s_index, next, cnt);
        player_play_index_ex(next, true);   /* 自然结束:auto_clear 已保证 DMA 不停止,软切换无缝续播 */
        continue;   /* loop top picks up s_new_req and starts the next song */
    }
    /* Decode loop is leaving for good (stop / watchdog / too many failures):
     * release the I2S bus and PARK it, so the amp powers down, the out-EOF
     * interrupt stops and the BT route can take over. This is the ONE place a
     * stop/start cycle is acceptable — continuous playback (track switches,
     * pause/resume, single-track loop) deliberately never parks; see
     * hw_audio_park() and close_track(). */
    hw_audio_set_player_active(false);
    hw_audio_park();
    /* Never leave a pause request behind for the next session: several exits
     * from the loop above are silent (a user stop, an empty list, ...), so a
     * leftover s_pause_req would make the NEXT play request sit in the pause
     * wait forever — silent, audio-less, and invisible to both watchdogs.
     * Logging the exit reason makes any such silent stop diagnosable. */
    s_pause_req = false;
    ESP_LOGI(TAG, "decode loop exit: stop=%u new=%u errored=%u pause=%u",
             (unsigned)s_stop_req, (unsigned)s_new_req,
             (unsigned)s_track_errored, (unsigned)s_pause_req);
    s_state = PLAYER_IDLE;
    s_in_decode_loop = false;
}

static void player_task(void *arg)
{
    (void)arg;
    for (;;) {
        /* Bounded idle wait: the task WDT needs a periodic feed while we sit
         * here (it cannot be fed from a blocked task in this IDF), and a
         * timeout is harmless — the notify that wakes real work comes
         * immediately anyway. */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));
#if defined(CONFIG_ESP_TASK_WDT_EN)
        esp_task_wdt_reset();
#endif
        /* s_new_req is also honoured: player_play() may land in the tiny
         * window between a stop and this task re-blocking (or during the
         * decode loop's teardown), where its s_state = PLAYING write is
         * clobbered by decode_loop()'s exit and by the line below. Without
         * this check such a play press would be silently lost (the notify
         * is consumed but decode_loop never runs). A set s_new_req always
         * means "a real track request is pending" — player_stop() clears
         * it, so a stale flag cannot fake playback. */
        if (s_state == PLAYER_PLAYING || s_new_req) {
            decode_loop();
        }
        s_state = PLAYER_IDLE;
    }
}

/* --- Decode stall watchdog --------------------------------------------
 * The decode task can hang inside a blocking call the task WDT cannot see
 * (SD read, Bluetooth send): it just sits there, state stuck at PLAYING,
 * silence forever. This monitor polls the decode heartbeat and, once no
 * frame has been produced for PLAYER_STALL_MS, stops playback cleanly and
 * surfaces PLAYER_ERR_STALL — honest failure instead of a fake-playing
 * device. The decode task itself may still be stuck in a kernel call; when
 * it eventually returns it sees s_stop_req and tears down normally. */
static void player_watch_task(void *arg)
{
    (void)arg;
    uint32_t last_lvgl_beat = 0;
    uint32_t last_writer_beat = 0;
    uint32_t lvgl_stale_ms = 0;
    uint32_t writer_stale_ms = 0;
    bool stopped_feeding = false;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        /* Task check-in supervision (see s_lvgl_beat above). Unlike a total
         * CPU freeze, a single hung task (lvgl or i2s_wr) leaves mp3_watch
         * running and feeding RTC WDT forever. Detect that here and stop
         * feeding so the 30 s RTC WDT hardware reset reports the failure
         * instead of leaving a silent, unrecoverable device. */
        const uint32_t lvgl_beat = s_lvgl_beat;
        lvgl_stale_ms = (lvgl_beat == last_lvgl_beat)
                        ? (lvgl_stale_ms + 2000) : 0;
        last_lvgl_beat = lvgl_beat;

        const uint32_t writer_beat = (uint32_t)hw_audio_writer_beat();
        /* The writer is legitimately parked while paused / on BT route, so
         * only supervise it while the speaker path is actively streaming. */
        const bool writer_expected = hw_audio_is_playing();
        writer_stale_ms = (writer_expected && writer_beat == last_writer_beat)
                          ? (writer_stale_ms + 2000) : 0;
        last_writer_beat = writer_beat;

        if (lvgl_stale_ms >= WATCH_TASK_STUCK_MS ||
            writer_stale_ms >= WATCH_TASK_STUCK_MS) {
            if (!stopped_feeding) {
                stopped_feeding = true;
                ESP_DRAM_LOGE(TAG,
                              "[WATCHDOG] task stuck: lvgl=%u ms writer=%u ms "
                              "(stop feeding RTC WDT for forced reset)",
                              (unsigned)lvgl_stale_ms,
                              (unsigned)writer_stale_ms);
            }
            /* Deliberately skip rtc_wdt_feed() below: the 30 s RTC WDT
             * backstop resets the chip with ESP_RST_WDT and prints the
             * reset reason + s_snapshot on the next boot. */
        }
        else {
            /* Feed the RTC watchdog (see main.c rtc_wdt_arm). This task never
             * blocks on anything but the delay, so while the system is healthy
             * the 30 s reset backstop can never trip; a total CPU freeze
             * (PSRAM bus stall, SD hardware hang) stops the feed and resets. */
            rtc_wdt_feed();
        }
        /* Record the last known-good state. If the next boot finds this
         * snapshot with a PLAYING state, the freeze happened mid-track. */
        s_snapshot.magic       = PLAYER_SNAPSHOT_MAGIC;
        s_snapshot.state       = (uint32_t)s_state;
        s_snapshot.beat_ms     = s_decode_beat_ms;
        s_snapshot.lvgl_beat   = lvgl_beat;
        s_snapshot.writer_beat = writer_beat;
        s_snapshot.feeds++;
        if (s_state != PLAYER_PLAYING || s_decode_beat_ms == 0) {
            continue;   /* nothing playing / no frame yet: nothing to watch */
        }
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        const uint32_t age = now_ms - s_decode_beat_ms; /* wraps safely */
        if (age < PLAYER_STALL_MS) {
            continue;
        }
        /* Recovery FIRST, log LAST: if the console UART itself is wedged,
         * an ESP_LOG* call blocks forever and the recovery below would never
         * run. The state changes are plain memory stores + one notify, so
         * they always land even when logging is dead. */
        player_report_error(PLAYER_ERR_STALL);
        s_stop_req = true;
        /* Also drop any pause request: a decode loop spinning in its pause
         * wait exits on s_stop_req, but leaving the flag set would re-pause
         * the very next play request. */
        s_pause_req = false;
        hw_audio_set_player_active(false);   /* release I2S: no fake silence */
        s_state = PLAYER_IDLE;
        if (s_task != NULL) {
            xTaskNotifyGive(s_task);   /* wake the decode loop if it can be */
        }
        ESP_LOGE(TAG, "[WATCHDOG] decode stalled %u ms, stopping playback",
                 (unsigned)age);
    }
}

/* Route-change listener (speaker <-> bluetooth). With the auto-pause setting
 * on, a route switch while a track is PLAYING pauses playback: the user keeps
 * the position and resumes explicitly on the new output. Runs on whichever
 * task flipped the route (UI task, or the Bluetooth stack's link callback) —
 * player_toggle() only touches volatile flags + one task notify, so it is
 * safe from any context. */
static void player_on_route_change(audio_route_t route)
{
    if (!s_autopause_route_change) {
        return;
    }
    if (s_state != PLAYER_PLAYING) {
        return;   /* idle / already paused: nothing to pause */
    }
    ESP_LOGI(TAG, "route change while playing (->%s): auto-pause",
             route == AUDIO_ROUTE_BT ? "bt" : "speaker");
    player_toggle();
}

void player_set_autopause_on_route_change(bool on)
{
    s_autopause_route_change = on;
}

/* Rebuild the bag for `cnt` entries with an unbiased Fisher-Yates pass.
 * `last` is the track just played: if it landed in slot 0 we swap it deeper,
 * so the boundary between two cycles never repeats a track back-to-back.
 * Caller holds s_shuf_mux. */
static void shuffle_bag_build(int cnt, uint32_t ver, int last)
{
    if (cnt > PLAYER_SCAN_MAX) {
        cnt = PLAYER_SCAN_MAX;
    }
    for (int i = 0; i < cnt; i++) {
        s_shuf_order[i] = (uint16_t)i;
    }
    for (int i = cnt - 1; i > 0; i--) {
        const int j = (int)(esp_random() % (uint32_t)(i + 1));
        const uint16_t tmp = s_shuf_order[i];
        s_shuf_order[i] = s_shuf_order[j];
        s_shuf_order[j] = tmp;
    }
    if (cnt > 1 && last >= 0 && last < cnt &&
        s_shuf_order[0] == (uint16_t)last) {
        const int j = 1 + (int)(esp_random() % (uint32_t)(cnt - 1));
        const uint16_t tmp = s_shuf_order[0];
        s_shuf_order[0] = s_shuf_order[j];
        s_shuf_order[j] = tmp;
    }
    s_shuf_count = cnt;
    s_shuf_ver = ver;
    s_shuf_pos = 0;
}

/* Invalidate the permutation so the next random pick rebuilds it from the
 * current playlist. Called on every repeat-mode change. */
static void shuffle_bag_reset(void)
{
    if (s_shuf_mux == NULL) {
        return;
    }
    xSemaphoreTake(s_shuf_mux, portMAX_DELAY);
    s_shuf_count = 0;
    s_shuf_pos = 0;
    s_shuf_last = -1;
    xSemaphoreGive(s_shuf_mux);
}

/* Next track in random mode. `ended_index` is the track being left (-1 =
 * unknown): a manual list jump can put us off the bag's expected path, so
 * also keep the current slot from replaying that track. */
static int shuffle_bag_next(int ended_index, int cnt, uint32_t ver)
{
    if (cnt <= 0) {
        return -1;
    }
    if (cnt > PLAYER_SCAN_MAX) {
        cnt = PLAYER_SCAN_MAX;
    }
    if (cnt == 1) {
        return 0;   /* single-entry list degenerates */
    }

    if (s_shuf_mux != NULL) {
        xSemaphoreTake(s_shuf_mux, portMAX_DELAY);
    }
    if (s_shuf_count != cnt || s_shuf_ver != ver || s_shuf_pos >= s_shuf_count) {
        shuffle_bag_build(cnt, ver, ended_index >= 0 ? ended_index : s_shuf_last);
    }
    int pos = s_shuf_pos;
    if (pos < cnt && ended_index >= 0 && ended_index < cnt &&
        s_shuf_order[pos] == (uint16_t)ended_index) {
        if (pos + 1 < cnt) {
            const int j = pos + 1 + (int)(esp_random() % (uint32_t)(cnt - pos - 1));
            const uint16_t tmp = s_shuf_order[pos];
            s_shuf_order[pos] = s_shuf_order[j];
            s_shuf_order[j] = tmp;
        } else {
            /* Last slot collides (e.g. the user jumped onto that exact track):
             * there is no later slot to swap with, so reshuffle — the build
             * de-dups slot 0 against `ended_index`. */
            shuffle_bag_build(cnt, ver, ended_index);
            pos = 0;
        }
    }
    const int idx = (pos < cnt) ? (int)s_shuf_order[pos] : 0;
    s_shuf_pos = pos + 1;
    s_shuf_last = idx;
    if (s_shuf_mux != NULL) {
        xSemaphoreGive(s_shuf_mux);
    }
    ESP_LOGD(TAG, "[SHUF] slot %d/%d -> %d (ver=%u)", pos + 1, cnt, idx,
             (unsigned)ver);
    return idx;
}

void player_init(void)
{
    s_shuf_mux = xSemaphoreCreateMutex();
    if (s_shuf_mux == NULL) {
        ESP_LOGE(TAG, "[ERROR] shuffle mutex create FAILED");
    }
    /* Survives RTC WDT / brownout / software resets. A PLAYING state here
     * means the previous run died mid-track without a clean stop. */
    if (s_snapshot.magic == PLAYER_SNAPSHOT_MAGIC) {
        ESP_LOGW(TAG, "[BOOT] previous run snapshot: state=%u decode_beat=%u ms, "
                      "feeds=%u lvgl_beat=%u writer_beat=%u "
                      "(a PLAYING state means a mid-track freeze)",
                 (unsigned)s_snapshot.state, (unsigned)s_snapshot.beat_ms,
                 (unsigned)s_snapshot.feeds, (unsigned)s_snapshot.lvgl_beat,
                 (unsigned)s_snapshot.writer_beat);
    }
    s_state = PLAYER_IDLE;
    s_name[0] = '\0';
    hw_audio_set_route_change_cb(player_on_route_change);
    /* Debug tracing is compiled in (LOG_LOCAL_LEVEL) but off by default;
     * the settings page LOG option enables it at runtime. */
    if (xTaskCreatePinnedToCore(player_task, "mp3_player", 16 * 1024, NULL,
                                PLAYER_TASK_PRIORITY, &s_task, PLAYER_TASK_CORE)
            != pdPASS) {
        ESP_LOGE(TAG, "[ERROR] player task create FAILED");
        s_task = NULL;
    }
    if (xTaskCreate(scan_task, "mp3_scan", 4 * 1024, NULL, 4, &s_scan_task)
            != pdPASS) {
        ESP_LOGE(TAG, "[ERROR] scan task create FAILED");
        s_scan_task = NULL;
    }
    if (xTaskCreate(player_watch_task, "mp3_watch", 4 * 1024, NULL, 2,
                    &s_watch_task) != pdPASS) {
        ESP_LOGE(TAG, "[ERROR] player watchdog task create FAILED");
        s_watch_task = NULL;
    }
#if defined(CONFIG_ESP_TASK_WDT_EN)
    /* Last-resort backstop: subscribe the decode task to the TASK WDT so a
     * busy-hang inside decode_frame (a spin in the MP3 decoder on a malformed
     * frame, or a blocking SD read) trips the WDT and reboots the chip with a
     * backtrace instead of freezing silently forever. The decode loop feeds it
     * on every frame; a paused player keeps feeding too, so only a true hang
     * trips it. The stall watchdog (a normal-priority task) CANNOT catch a 100%
     * CPU spin because the spinning task starves it — the WDT is a hardware
     * timer ISR and fires regardless of task scheduling, which is exactly why
     * it, not the stall watchdog, is the real safety net here. */
    if (s_task != NULL) {
        esp_err_t werr = esp_task_wdt_add(s_task);
        if (werr == ESP_ERR_INVALID_STATE) {
            /* WDT not yet initialized: bring it up with the Kconfig timeout,
             * then retry the subscription. */
            esp_task_wdt_config_t cfg = {
                .timeout_ms     = (uint32_t)CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000U,
                .idle_core_mask = 0,
                .trigger_panic  = true,
            };
            if (esp_task_wdt_init(&cfg) == ESP_OK) {
                werr = esp_task_wdt_add(s_task);
            }
        }
        if (werr != ESP_OK) {
            ESP_LOGE(TAG, "task WDT subscribe FAILED: %s "
                          "(decode hang will NOT reboot!)",
                     esp_err_to_name(werr));
        } else {
            ESP_LOGI(TAG, "decode task subscribed to task WDT "
                          "(%ds hang -> reboot)", CONFIG_ESP_TASK_WDT_TIMEOUT_S);
        }
    }
#endif
    ESP_LOGI(TAG, "[PLAYER] player + scan + watchdog tasks started");
    /* Pre-warm the list (SD is mounted by app_main before player_init). Prefer
     * the on-card cache so a re-entered player shows the list instantly; only
     * fall back to a real scan (which rewrites the cache) when no cache exists.
     * The UI can also force a rebuild via player_rescan(). */
    player_scan_with_cache();
}

bool player_watchdog_started(void)
{
    return s_watch_task != NULL;
}

bool player_flash_write_allowed(void)
{
    /* A flash write disables the cache and stalls both cores, so it must never
     * land while PCM is streaming to the DMA (PLAYING on either route). PAUSED
     * and IDLE are safe: the speaker writer has dropped queued PCM and the
     * descriptor ring holds only zeros (auto_clear + silence re-arm), so a
     * stalled ISR cannot replay stale audio. hw_audio_is_playing() covers the
     * short window where the state has already flipped but the writer still
     * owns the bus. */
    return s_state != PLAYER_PLAYING && !hw_audio_is_playing();
}

void player_watch_lvgl_checkin(void)
{
    s_lvgl_beat++;
}

void player_watch_beats(uint32_t *lvgl_beat, uint32_t *writer_beat)
{
    if (lvgl_beat)   *lvgl_beat   = s_lvgl_beat;
    if (writer_beat) *writer_beat = (uint32_t)hw_audio_writer_beat();
}

/* --- On-card playlist cache -------------------------------------------
 * An M3U8-style playlist file (PLAYER_CACHE_FILE):
 *     #EXTM3U
 *     ##SIG <hex32> <depth>
 *     #EXTINF:-1,<title>
 *     /sdcard/Album/a.mp3
 *     #EXTINF:-1,<title>
 *     /sdcard/Album/b.mp3
 *     ...
 *     ##EOF <count>
 * `#EXTM3U` is the standard M3U8 header; `#EXTINF` carries the display title
 * (we still derive the name from the path's basename at read time, so the
 * title column is informational only). `##SIG` is our own source signature —
 * a non-standard comment line that standard M3U players (VLC, etc.) ignore, so
 * the cache doubles as a PC-importable playlist. `##EOF` declares the entry
 * count so a truncated file is detected instead of published as a short list.
 * The list is already sorted at write time, so loading is O(n) line reads and
 * effectively instantaneous versus the FATFS walk a real scan requires. A
 * `##SIG` mismatch, bad `##EOF`, or missing / non-M3U8 cache makes
 * playlist_cache_valid() false, so a card that changed while powered off is
 * transparently re-scanned on the next load. Writes go to a temp file and are
 * renamed into place only after a successful close, so power loss can leave
 * a missing cache but never a half-written one. */

/* Serialize the just-published snapshot to the cache file. Called from the
 * scan task after a real scan completes, so a re-entry reads instantly. The
 * source signature is recomputed here (cheap, bounded walk) and embedded so the
 * next validation needs no extra state. */
static void playlist_cache_write(const playlist_t *pl)
{
    uint32_t sig = playlist_source_sig();
    FILE *f = fopen(PLAYER_CACHE_TMP_FILE, "w");
    if (f == NULL) {
        ESP_LOGW(TAG, "cache write failed (open %s)", PLAYER_CACHE_TMP_FILE);
        return;
    }

    bool ok = true;
    if (fprintf(f, "#EXTM3U\n") < 0) {
        ok = false;
    }
    if (ok && fprintf(f, "##SIG %08x %d\n",
                      (unsigned int)sig, CACHE_SIG_DEPTH) < 0) {
        ok = false;
    }
    for (int i = 0; ok && i < pl->count; i++) {
        const playlist_entry_t *e = &pl->items[i];
        const char *b = strrchr(e->path, '/');
        const char *title = (b != NULL) ? b + 1 : e->path;
        if (fprintf(f, "#EXTINF:-1,%s\n", title) < 0 ||
            fprintf(f, "%s\n", e->path) < 0) {
            ok = false;
        }
    }
    if (ok && fprintf(f, "##EOF %d\n", pl->count) < 0) {
        ok = false;
    }
    if (fflush(f) != 0) {
        ok = false;
    }
    if (fclose(f) != 0) {
        ok = false;
    }
    if (!ok) {
        ESP_LOGW(TAG, "cache write failed, dropping %s", PLAYER_CACHE_TMP_FILE);
        unlink(PLAYER_CACHE_TMP_FILE);
        return;
    }

    /* FatFs rename does not overwrite an existing target (FR_EXIST), so
     * unlink first. Worst case is a missing cache -> full rescan, never a
     * half-written file. */
    unlink(PLAYER_CACHE_FILE);
    if (rename(PLAYER_CACHE_TMP_FILE, PLAYER_CACHE_FILE) != 0) {
        ESP_LOGW(TAG, "cache rename failed (%s -> %s), dropping tmp",
                 PLAYER_CACHE_TMP_FILE, PLAYER_CACHE_FILE);
        unlink(PLAYER_CACHE_TMP_FILE);
        return;
    }
    ESP_LOGI(TAG, "wrote %d entries (sig %08x) to cache %s",
             pl->count, (unsigned int)sig, PLAYER_CACHE_FILE);
}

/* Load the playlist from the cache file into `work` and publish it. Returns
 * the entry count, or 0 (and publishes nothing) if the cache is missing,
 * non-M3U8, or its source signature no longer matches the live card — in which
 * case the caller does a real scan and (re)writes the cache. */
static int playlist_load_from_cache(playlist_t *work)
{
    if (!playlist_cache_valid()) {
        return 0;   /* stale/absent: caller will scan + write */
    }
    FILE *f = fopen(PLAYER_CACHE_FILE, "r");
    if (f == NULL) {
        return 0;
    }
    char line[PLAYER_PATH_LEN + 64];
    /* First line is the #EXTM3U marker; compare as a prefix since it carries a
     * trailing newline (an 8-char strncmp would never match). The ##SIG line
     * immediately follows and is skipped below. */
    if (fgets(line, sizeof(line), f) == NULL) {
        fclose(f);
        return 0;   /* not our format */
    }
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, "#EXTM3U") != 0) {
        fclose(f);
        return 0;   /* not our format */
    }
    if (fgets(line, sizeof(line), f) == NULL) {   /* skip the ##SIG line */
        fclose(f);
        return 0;
    }
    int n = 0;
    int declared = -1;   /* ##EOF <count>; -1 means absent/malformed */
    bool corrupt = false;
    while (fgets(line, sizeof(line), f) != NULL) {
        size_t len = strlen(line);
        while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[--len] = '\0';
        }
        if (len == 0) {
            continue;
        }
        if (line[0] == '#') {   /* #EXTINF / any comment: not a path */
            if (strncmp(line, "##EOF", 5) == 0 &&
                sscanf(line, "##EOF %d", &declared) != 1) {
                declared = -1;
            }
            continue;
        }
        if (n >= PLAYER_SCAN_MAX) {
            break;   /* cache larger than we keep: count check below fails */
        }
        if (len >= PLAYER_PATH_LEN) {
            corrupt = true;
            break;
        }
        memcpy(work->items[n].path, line, len + 1);
        n++;
    }
    fclose(f);
    if (corrupt || declared < 0 || declared != n) {
        ESP_LOGW(TAG, "cache corrupt/truncated (declared=%d read=%d), dropping it",
                 declared, n);
        unlink(PLAYER_CACHE_FILE);
        return 0;
    }
    /* Cache order is the sorted order captured at write time; no re-sort.
     * Publish as the whole-Music source. A cache by definition holds only the
     * entries that were written (already capped at PLAYER_SCAN_MAX), so its
     * truncated flag follows what was stamped into the cache file at write
     * time — for now the cache never stores the overflow count, so false. */
    snprintf(s_src_name, sizeof(s_src_name), "全部音乐");
    playlist_publish(work, n, PL_SRC_FOLDER, false);
    s_pub_is_whole_card = true;
    s_loaded_sd_epoch = s_sd_epoch;   /* cache mirrors the current card */
    ESP_LOGI(TAG, "loaded %d entries from cache %s", n, PLAYER_CACHE_FILE);
    return n;
}

bool player_cache_exists(void)
{
    struct stat st;
    return stat(PLAYER_CACHE_FILE, &st) == 0;
}

void player_scan_with_cache(void)
{
    /* A scan running (or queued) owns the work buffer: loading the cache
     * into it here would write the same snapshot buffer the scan task is
     * concurrently filling and double-publish it — corrupting the list.
     * The scan publishes the same whole-card list anyway (and rewrites the
     * cache), so skipping the cache load is safe; the UI shows "加载中"
     * until the list lands. */
    if (s_scan_busy || s_scan_pending) {
        return;
    }
    /* Fast path: the in-memory snapshot is already the whole-card list built
     * for the CURRENT SD card (the generation matches), so it is authoritative
     * — no SD I/O and NO source-signature walk. This is what makes a player
     * re-entry instant instead of blocking the LVGL task on a synchronous
     * FATFS walk (the old playlist_cache_valid() call here caused the stutter
     * when pressing A). The walk only runs on boot / after a card change. */
    if (s_pub_is_whole_card && s_loaded_sd_epoch == s_sd_epoch) {
        return;
    }
    /* Otherwise (first boot, or the card changed since we last loaded) defer
     * the potentially-expensive cache validation + load to the background scan
     * task. It tries the on-card cache (a cheap read) and only does the bounded
     * signature walk / full scan if the cache is stale or absent — never on
     * the UI task. The UI shows "加载中" until the list publishes. */
    s_req_cache = true;
    s_scan_pending = true;
    if (s_scan_task != NULL) {
        xTaskNotifyGive(s_scan_task);
    }
}

void player_rescan(void)
{
    /* Drop any stale cache first, then force a real scan which rewrites it. */
    unlink(PLAYER_CACHE_FILE);
    ESP_LOGI(TAG, "forced rescan of SD");
    player_load(PL_SRC_FOLDER, PLAYER_ROOT);
}

void player_notify_sd_remount(void)
{
    /* The card changed (removed / reinserted / a different card). Bump the
     * generation so player_scan_with_cache()'s fast path is skipped and the
     * next whole-card load re-validates the cache against the NEW card. We do
     * NOT walk here — that stays on the background scan_task. Idempotent-ish:
     * repeated calls just keep the epoch ahead of s_loaded_sd_epoch until the
     * next successful whole-card publish. */
    s_sd_epoch++;
    /* A new card is live: allow track opens and scans again. A pending scan
     * request from the teardown window is deliberately kept so the new card
     * gets re-scanned by the background task. */
    s_sd_released = false;
    s_track_fp_open = false;
}

void player_sd_release(void)
{
    /* Order matters: set the gate BEFORE stopping, so a decode loop already
     * in its reload block cannot open another file after we start waiting. */
    s_sd_released = true;
    player_stop();

    const TickType_t deadline =
        xTaskGetTickCount() + pdMS_TO_TICKS(SD_RELEASE_WAIT_MS);
    while ((s_track_fp_open || s_scan_busy) &&
           xTaskGetTickCount() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_track_fp_open || s_scan_busy) {
        ESP_LOGW(TAG, "SD release timed out (fp=%u scan=%u); unmounting anyway",
                 (unsigned)s_track_fp_open, (unsigned)s_scan_busy);
    }
    else {
        ESP_LOGI(TAG, "SD handles released");
    }
}

player_state_t player_state(void)
{
    return s_state;
}

player_repeat_t player_repeat_mode(void)
{
    return s_repeat;
}

static const char *repeat_mode_text(void)
{
    switch (s_repeat) {
    case PLAYER_REPEAT_ONE:    return "单曲循环";
    case PLAYER_REPEAT_RANDOM: return "随机播放";
    default:                   return "列表循环";
    }
}

void player_set_repeat_mode(player_repeat_t mode)
{
    if (mode < PLAYER_REPEAT_ALL || mode > PLAYER_REPEAT_RANDOM) {
        return;   /* ignore anything outside the valid enum range */
    }
    s_repeat = mode;
    shuffle_bag_reset();   /* a fresh random session starts with a fresh bag */
    ESP_LOGI(TAG, "repeat mode -> %s", repeat_mode_text());
}

void player_repeat_toggle(void)
{
    s_repeat = (player_repeat_t)(((int)s_repeat + 1) % (PLAYER_REPEAT_RANDOM + 1));
    shuffle_bag_reset();
    ESP_LOGI(TAG, "repeat mode -> %s", repeat_mode_text());
}

const char *player_current_name(void)
{
    return s_name;
}

void player_song_snapshot(const char **name, uint32_t *path_hash,
                          int *index, uint32_t *generation)
{
    /* A multi-word cross-task view can never be perfectly atomic. Read the
     * generation FIRST and LAST: if it changed mid-read, the decode task
     * published a new song, so re-read once and return that consistent-ish
     * snapshot. The UI polls every frame, so a second race is harmless. */
    for (int attempt = 0; attempt < 2; attempt++) {
        uint32_t g0 = s_song_generation;
        if (name != NULL)        *name       = s_name;
        if (path_hash != NULL)   *path_hash  = s_song_path_hash;
        if (index != NULL)       *index      = s_index;
        if (generation != NULL)  *generation = g0;
        if (g0 == s_song_generation) {
            break;
        }
    }
}

void player_seek(uint16_t permille)
{
    /* Seek only makes sense with a track loaded and the decoder task alive.
     * UI task writes the two volatile fields (single-word stores, atomic on
     * Xtensa) then notifies — same handshake as player_play(). The decode
     * task consumes the request at the next frame boundary. No stop/switch
     * flag is set: a seek stays inside the current track and keeps its format
     * lock, so pitch never changes across the jump. */
    if (s_state != PLAYER_PLAYING && s_state != PLAYER_PAUSED) {
        return;
    }
    if (!s_in_decode_loop) {
        return;   /* decoder not running (idle/stop transition) */
    }
    if (permille > 1000) {
        permille = 1000;
    }
    s_seek_permille = permille;
    s_seek_req = true;
    s_seek_seq_req++;
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
}

bool player_seek_pending(void)
{
    /* True between the UI posting a seek and the decode task applying it at
     * a frame boundary. 32-bit wraps line up (~4 billion seeks apart), and a
     * wrap only flips the result for one window — harmless for display. */
    return s_seek_seq_req != s_seek_seq_done;
}

void player_progress(uint16_t *permille, uint32_t *elapsed_sec,
                     uint32_t *duration_sec)
{
    /* Cross-task snapshot: read the volatile rate once, then samples/frames.
     * A mid-read track switch can still mix values; the UI polls every frame
     * and the next read is consistent, so a single transient is harmless. */
    const uint32_t rate = s_locked_rate;
    const uint32_t played = s_played_samples;
    const uint32_t frames = s_total_frames;

    uint32_t elapsed = 0;
    uint32_t duration = 0;
    uint16_t pm = 0;
    if (rate > 0) {
        elapsed = played / rate;
        if (frames > 0) {
            const uint64_t total_samples = (uint64_t)frames * 1152;
            duration = (uint32_t)(total_samples / rate);
            pm = (uint16_t)(((uint64_t)played * 1000) / total_samples);
            if (pm > 1000) {
                pm = 1000;   /* decoder delay / rounding can overshoot slightly */
            }
        }
    }
    if (permille != NULL)   *permille = pm;
    if (elapsed_sec != NULL)  *elapsed_sec = elapsed;
    if (duration_sec != NULL) *duration_sec = duration;
}

void player_play(const char *path)
{
    /* 原则3：audio 未 ready（I2S/互斥锁未初始化）时不接受播放请求。上报
     * 错误而不是静默忽略，UI 才能告诉用户为什么按播放没反应。 */
    if (!hw_audio_is_ready()) {
        /* 音频不可用(初始化失败):直接上报错误,不再尝试重建通道——
           i2s_std 通道在 init 时一次性启用,无手写 I2S 通道可重建。 */
        ESP_LOGE(TAG, "[ERROR] play requested but audio not ready, ignored");
        player_report_error(PLAYER_ERR_AUDIO);
        s_new_index = -1;   /* 丢弃本次显式 index，避免泄漏到后续直接 player_play(path) */
        return;
    }
    /* A fresh play from idle is a new attempt by the user: reset the
     * consecutive-failure streak so a recovered player does not immediately
     * give up again. (Auto-advance calls this while PLAYING and must NOT
     * reset the streak — the cap is what stops a corrupt-list cycle.) */
    if (s_state == PLAYER_IDLE) {
        s_fail_count = 0;
        s_starve_count = 0;
    }
    /* `path` is absolute if it begins with '/', else it's a legacy basename
     * resolved under PLAYER_ROOT. Either way the full path is what we open. */
    char full[PLAYER_PATH_LEN];
    if (path[0] == '/') {
        snprintf(full, sizeof(full), "%s", path);
    } else {
        snprintf(full, sizeof(full), PLAYER_ROOT "/%s", path);
    }
    snprintf(s_new_path, sizeof(s_new_path), "%s", full);

    /* 记录显式列表下标（仅当调用方未通过 player_play_index 显式给出时按路径回查）：
     * 重载块会优先采用 s_new_index，确保自动连播始终基于确定的 index 而非依赖
     * 重载时的路径回查（后者在列表被扫描任务换源/重排时可能失败）。 */
    if (s_new_index < 0) {
        for (int k = 0; k < player_scan_count(); k++) {
            if (strcmp(player_scan_path(k), s_new_path) == 0) {
                s_new_index = k;
                break;
            }
        }
    }

    /* Display name = basename of the path. Bounded copy (FATFS LFN caps the
     * leaf name at 255 bytes) so GCC's -Wformat-truncation stays quiet. */
    const char *base = strrchr(full, '/');
    base = (base != NULL) ? base + 1 : full;
    size_t blen = strnlen(base, MP3_NAME_LEN - 1);
    memcpy(s_new_name, base, blen);
    s_new_name[blen] = '\0';

    s_new_req = true;
    /* An explicit play request always means "make sound now": clear a stale
     * pause. s_pause_req survives a stop (nothing clears it on the stop path),
     * so pressing pause, then stop, then play again could otherwise start the
     * new track with the pause flag still set — the decode loop would spin in
     * its pause wait forever: no audio, no logs, and because that wait keeps
     * refreshing s_decode_beat_ms the stall watchdog never fires and the RTC
     * watchdog keeps being fed, so the device looks silently dead and never
     * reboots. The decode loop's own s_new_req handling clears it too; this
     * closes the window where s_new_req is consumed elsewhere. */
    s_pause_req = false;
    /* Interrupt a running track only from outside the decode loop. A
     * self-call (single-track replay / list auto-advance) runs after the
     * track already ended, so it must NOT set s_stop_req: if it did, a user
     * stop pressed in the tiny switch window would be silently cleared by
     * the loop top (player_stop() clears s_new_req, so the pending stop
     * then wins at the loop top's early break). The notify below is ALWAYS
     * sent: it is what wakes a decode loop blocked in the pause wait. */
    if (!s_in_decode_loop) {
        s_stop_req = true;          /* ask any current decode to stop */
    }
    /* 停止后再播放时进度条会先跳到上一首的位置再回 0：s_state 在下面立即
     * 变为 PLAYING，UI 马上恢复轮询 player_progress()，而进度计数器还留着
     * 上一首的终值，要等解码任务异步跑完 open_track() 才清零。在状态翻转
     * 前就地清零，让新曲目打开前一律显示 0:00（open_track() 的清零保留，
     * 两条路径互为兜底）。 */
    s_played_samples = 0;
    s_locked_rate = 0;
    s_total_frames = 0;
    s_state = PLAYER_PLAYING;
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
}

void player_play_index(int i)
{
    player_play_index_ex(i, false);
}

void player_play_index_ex(int i, bool soft)
{
    if (s_sd_released) {
        return;                     /* card teardown in progress */
    }
    if (i < 0 || i >= player_scan_count()) {
        return;
    }
    /* 显式给出列表下标：重载块优先采用该 index 而非路径回查，保证自动连播/
     * 错误前进始终基于确定的 index（见 decode_loop 重载块）。
     * soft=true -> hw_audio_pipeline_flush()；false -> hw_audio_pipeline_switch()。
     * 二者现在都会 re-arm DMA 出链（audio.c 的 i2s_seam_rearm 做 disable+enable
     * 重置 descriptor 队列，修"续播无声"），区别只剩等待时长/命名，不再决定
     * 是否 re-arm。自然结束与单曲循环传 true（软切换，省 ~280ms 接缝静音）。 */
    s_new_index = i;
    s_switch_soft = soft;
    /* Play by absolute path from the (immutable) playlist snapshot. The index
     * itself is read-only here — callers may only SELECT an entry, never
     * reorder the list. */
    player_play(player_scan_path(i));
}

int player_current_index(void)
{
    if (s_state == PLAYER_IDLE) {
        return -1;
    }
    return s_index;
}

/* Wrap-around step from the current track: -1 when the list is empty, the
 * target index otherwise. While nothing is loaded the step starts at the
 * first entry, so next/prev still report a sensible cursor position. */
static int player_step(int dir)
{
    const int cnt = player_scan_count();
    if (cnt <= 0) {
        return -1;
    }
    int cur = player_current_index();
    if (cur < 0) {
        cur = 0;
    }
    return (cur + dir + cnt) % cnt;
}

/* Single source of truth for "which track plays next at a natural end / on a
 * manual next". Handles every repeat mode so the decode-loop natural-end block
 * and player_next() cannot drift apart:
 *   - ALL : next entry, wrapping at the end; -1 (stop) only if the list is
 *           genuinely empty (cnt <= 0). If the ended track's index was never
 *           resolved (s_index < 0 — e.g. playback started from a path that no
 *           longer matches any scanned entry) we restart from the top (index 0)
 *           instead of silently stopping after one track: that "list does not
 *           advance / stuck at the boundary" regression is why the original
 *           -1-return-on-(s_index<0) path was removed.
 *   - RANDOM: the next entry of a Fisher-Yates shuffle bag — every track once
 *           per cycle, never the just-ended one (also across cycles and after
 *           a manual list jump); the single-element list degenerates to track 0.
 *           `ver` is the playlist version so a rescan rebuilds the bag.
 *   - ONE is NOT handled here: single-track loop replays the file IN PLACE
 *           (rewind_track) before this function is ever reached, so callers
 *           must branch on PLAYER_REPEAT_ONE separately.
 * Safe to call from any task: non-random branches are stateless, the random
 * branch serializes bag access with its own short-lived mutex. */
static int decide_next_index(player_repeat_t mode, int ended_index, int cnt,
                             uint32_t ver)
{
    if (cnt <= 0) {
        return -1;
    }
    if (mode == PLAYER_REPEAT_RANDOM) {
        return shuffle_bag_next(ended_index, cnt, ver);
    }
    /* PLAYER_REPEAT_ALL (and any unknown mode): sequential, wrapping. */
    if (ended_index < 0) {
        /* The ended track was not in the list (its index was never resolved,
         * e.g. playback was started from a path that does not match any
         * scanned entry, so s_index stayed -1). A genuine empty list is
         * already handled above (cnt <= 0). Here we must NOT return -1 and
         * silently stop after one track — that is the "list does not advance
         * / stuck at the boundary" regression. Restart from the top of the
         * list instead; the next natural end will have a real index and
         * advance normally. */
        return (cnt > 0) ? 0 : -1;
    }
    return (ended_index + 1) % cnt;
}

int player_next(void)
{
    /* In random mode a manual next takes the next entry of the shuffle bag
     * (never the current one when the list holds more than one); prev stays
     * sequential so the user can always step back through the list order.
     * Both go through decide_next_index() so manual navigation and natural-end
     * auto-advance share one mode decision. */
    if (s_repeat == PLAYER_REPEAT_RANDOM) {
        playlist_t *pl = s_playlist;   /* one snapshot: count + version agree */
        const int cnt = pl->count;
        if (cnt <= 0) {
            return -1;
        }
        const int cur = player_current_index();
        const int i = decide_next_index(s_repeat, cur, cnt, pl->version);
        if (i >= 0 && s_state != PLAYER_IDLE) {
            ESP_LOGI(TAG, "[MODE] manual next (random): %d -> %d", cur, i);
            player_play_index(i);
        }
        return i;
    }
    const int i = player_step(1);
    if (i >= 0 && s_state != PLAYER_IDLE) {
        player_play_index(i);
    }
    return i;
}

int player_prev(void)
{
    const int i = player_step(-1);
    if (i >= 0 && s_state != PLAYER_IDLE) {
        player_play_index(i);
    }
    return i;
}

void player_toggle(void)
{
    if (s_state == PLAYER_PLAYING) {
        /* Release I2S so any ongoing hw_audio_write_pcm back-pressure loop
         * returns immediately; the decode loop sees s_pause_req next. */
        hw_audio_set_player_active(false);
        s_pause_req = true;
        s_state = PLAYER_PAUSED;
    }
    else if (s_state == PLAYER_PAUSED) {
        s_pause_req = false;
        hw_audio_set_player_active(true);  /* re-acquire I2S bus */
        s_state = PLAYER_PLAYING;
        if (s_task != NULL) {
            xTaskNotifyGive(s_task);       /* wake the decode loop */
        }
    }
}

void player_stop(void)
{
    /*
     * Release the I2S bus FIRST (parks the channel; a concurrent bounded
     * write in hw_audio_write_pcm() bails out via its s_player_active
     * check). Without this, the decode task could keep streaming into a
     * parked/failed DMA and might not see s_stop_req for up to a write
     * timeout (100 ms).
     *
     * The dormant player path (when paused) is woken via the notify below.
     */
    hw_audio_set_player_active(false);
    s_stop_req = true;
    /* A stop is authoritative: cancel any pending play request so a track
     * queued during the stop (e.g. a single-track replay racing the button
     * press) cannot start afterwards. */
    s_new_req = false;
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
    s_state = PLAYER_IDLE;
    /* Forget which track we were on so index-based next/prev (driven from the
     * UI list cursor) starts from a clean base after a stop, instead of the
     * stale whole-card index when we later open a small sub-folder. */
    s_index = -1;
}
