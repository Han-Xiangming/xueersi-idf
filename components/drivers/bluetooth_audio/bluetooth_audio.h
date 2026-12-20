/*
 * Hardware layer: Bluetooth A2DP Source audio output.
 *
 * Turns the device into a Bluetooth audio SOURCE: decoded MP3 PCM is streamed
 * to a paired Bluetooth sink (headphones / speaker); SBC encoding is done by
 * the Bluedroid stack itself. The audio pipeline (hw_audio_write_pcm) feeds
 * PCM in via bluetooth_audio_write_pcm(); this module owns the Bluetooth stack,
 * sink discovery/connection and a small PCM ring buffer.
 *
 * Targets ESP-IDF v6.1 (verified against 6.1.0). Every entry point is a safe
 * no-op when Bluetooth / A2DP is disabled in the build
 * (CONFIG_BT_ENABLED && CONFIG_BT_A2DP_ENABLE).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Max characters of a device name kept in the scan list (incl. NUL). */
#define BT_DEV_NAME_LEN 32

/* Max number of discovered sinks kept in the scan list. */
#define BT_MAX_DEVICES 8

/* Allocate the Bluetooth PCM ring. Cheap and does NOT touch the BT controller;
 * call once at startup (after the local audio driver is ready). The Bluetooth
 * controller / Bluedroid stack / A2DP Source role are brought up later, on
 * demand, by bluetooth_audio_enable() when the user opens the BLUETOOTH page. */
void bluetooth_audio_init(void);

/* Lazily bring up the Bluetooth controller, Bluedroid stack and A2DP Source
 * role. Idempotent: the first call does the real work; subsequent calls are
 * no-ops. Call when the user opens the BLUETOOTH page so the device does not
 * advertise an A2DP source at boot. */
void bluetooth_audio_enable(void);

/* Tear the stack back down and power off the Bluetooth controller (the
 * reverse of bluetooth_audio_enable). Idempotent: a no-op when already down. Call
 * when the user switches the Bluetooth master switch OFF so the radio is
 * truly silent instead of merely unconnected. All discovery/connection state
 * is reset, so a later bluetooth_audio_enable() starts clean. */
void bluetooth_audio_disable(void);

/* Enable / disable routing of decoded PCM to the Bluetooth sink. */
void bluetooth_audio_set_enabled(bool enabled);
bool bluetooth_audio_is_enabled(void);

/* True once a Bluetooth A2DP sink is connected. */
bool bluetooth_audio_is_connected(void);

/* --- Sink discovery / selection (drives the BLUETOOTH UI page) ---------- */

/* Clear the device list and start a GAP inquiry for audio sinks. */
void bluetooth_audio_scan_start(void);
bool bluetooth_audio_is_scanning(void);

/* Snapshot of the discovered audio-sink list (grows while scanning). */
int bluetooth_audio_device_count(void);

/* Monotonic counter bumped whenever the discovered-device list changes
 * (a device added, or a previously nameless device's name filled in). The
 * UI reads the list only when this advances, instead of re-formatting the
 * device names (incl. the MAC-address fallback) on every refresh tick. */
uint32_t bluetooth_audio_device_version(void);

const char *bluetooth_audio_device_name(int index);

/* Connect to the index-th discovered device (cancels any running scan and
 * enables BT output). Returns false on bad index / request failure. */
bool bluetooth_audio_connect_index(int index);

/* Drop the current A2DP connection (keeps the stack up). */
void bluetooth_audio_disconnect(void);

/* Auto-retry progress for the in-flight dial-out (0 when idle). The UI uses
 * these to render "retrying k/max" while BT_PAIR_CONNECTING. */
uint8_t bluetooth_audio_retry_count(void);
uint8_t bluetooth_audio_retry_max(void);

/* Name of the connected (or connecting) sink, "" if none. */
const char *bluetooth_audio_peer_name(void);

/* --- Pairing progress (shown on the BLUETOOTH UI page) ------------------ */

typedef enum {
    BT_PAIR_IDLE = 0,       /* nothing in progress */
    BT_PAIR_CONNECTING,     /* esp_a2d_source_connect() issued */
    BT_PAIR_PAIRING,        /* SSP in progress (Just Works; passkey below is
                             * informational — shown only when a non-conforming
                             * peer forces numeric comparison) */
    BT_PAIR_OK,             /* authentication finished successfully */
    BT_PAIR_FAIL,           /* authentication / connection failed */
} bt_pair_state_t;

bt_pair_state_t bluetooth_audio_pair_state(void);

/* 6-digit SSP passkey to show while state == BT_PAIR_PAIRING. */
uint32_t bluetooth_audio_passkey(void);

/* Feed one decoded stereo-PCM frame (L,R interleaved int16) into the BT
 * pipeline. Only enqueues while enabled, connected and actively streaming;
 * safe (no-op) to call otherwise. Returns false if the sink stalled (ring
 * full for ~2 s) and the frame was abandoned. */
bool bluetooth_audio_write_pcm(const int16_t *stereo_frames, size_t frames);

/* Tell the BT pipeline the sample rate of the PCM fed above. The A2DP/SBC
 * stream always runs at 44.1 kHz, so any other input rate is resampled
 * internally (otherwise the sink would play fast/slow and pitch-shifted). */
void bluetooth_audio_set_sample_rate(uint32_t rate_hz);

/* Drop all PCM still queued in the A2DP ring (the previous pass's tail) so
 * the next write starts from silence. Used at repeat-one seams, right before
 * the inter-pass pause. Safe against a concurrent A2DP data callback. */
void bluetooth_audio_flush_pcm_ring(void);

/* Cap the SBC bitpool used when encoding A2DP audio (2..64; the A2DP bandwidth
 * cap limits 44.1 kHz to 53 and 48 kHz to ~53). Higher = better quality but
 * more L2CAP traffic; lower is more robust on weak sinks. Applied to the A2DP
 * SEP at bring-up, so it takes effect on the next Bluetooth connection. Safe
 * no-op when Bluetooth/A2DP is disabled in the build. */
void bluetooth_audio_set_bitpool(uint8_t bitpool);

/* Current SBC bitpool cap (the value last set, or the compile-time default). */
uint8_t bluetooth_audio_get_bitpool(void);

/* Called by the global log hook for each Bluedroid "is_cong_cback_context"
 * line. IRAM-safe: only bumps volatile counters; the actual stream restart is
 * deferred to a safe task context. No-op when no A2DP stream is active. */
void bluetooth_audio_note_congestion(void);

/* === AVRCP remote control ===================================================
 * The device is an A2DP SOURCE, so it registers the AVRCP TARGET (TG) role and
 * lets a paired remote (the headset/speaker's media keys) drive local playback
 * and volume. Bluedroid auto-ACKs the passthrough / absolute-volume commands,
 * so this module only translates them into the application callbacks below. */

/* Media command delivered by a remote AVRCP controller. */
typedef enum {
    BT_AVRC_CMD_PLAY,   /* start / resume playback */
    BT_AVRC_CMD_PAUSE,  /* pause playback */
    BT_AVRC_CMD_STOP,   /* stop playback */
    BT_AVRC_CMD_NEXT,   /* next track */
    BT_AVRC_CMD_PREV,   /* previous track */
} bt_avrc_cmd_t;

/* Invoked when a remote media key is pressed (PLAY/PAUSE/STOP/NEXT/PREV). */
typedef void (*bt_avrc_cmd_cb_t)(bt_avrc_cmd_t cmd);

/* Invoked with the absolute volume sent by the remote, 0..127 (AVRCP full
 * scale). Map it to a 0..100% master volume on the application side. */
typedef void (*bt_avrc_volume_cb_t)(uint8_t volume_0_127);

/* Invoked when the A2DP link state changes: connected=true once a sink is up,
 * connected=false when it drops (remote power-off, out of range, or a failed
 * dial-out). The audio layer uses this to return the route to the speaker on a
 * drop without waiting for the UI to poll; it intentionally does NOT auto-take
 * the route on connect (that stays an explicit user action) so a speaker
 * session is never silently hijacked. */
typedef void (*bt_conn_state_cb_t)(bool connected);

/* Register handlers for remote AVRCP commands. Safe to call at any time;
 * passing NULL disables the corresponding handler. */
void bluetooth_audio_set_avrc_cmd_cb(bt_avrc_cmd_cb_t cb);
void bluetooth_audio_set_avrc_volume_cb(bt_avrc_volume_cb_t cb);
void bluetooth_audio_set_conn_state_cb(bt_conn_state_cb_t cb);

/* === AVRCP absolute-volume mirroring (Controller role) ======================
 * We are the A2DP SOURCE, so besides the AVRCP Target role (which RECEIVES
 * remote media-key and absolute-volume commands) we also register the AVRCP
 * CONTROLLER role and mirror our own Bluetooth-route volume to the connected
 * sink: every local volume change is sent as SetAbsoluteVolume, so the sink's
 * internal volume (and any level it shows) tracks the device — the same
 * bidirectional sync phones and Bluetooth speakers use. A sink that rejects
 * the command (no absolute-volume support) simply keeps its own volume; the
 * local gain stays authoritative either way. */

/* Push the Bluetooth-route volume (0..100 %) to the connected sink as an AVRCP
 * absolute-volume command (0..127). No-op when no sink (or its AVRCP CT
 * channel) is up — the local gain is then the only volume control. Safe to
 * call from any task. */
void bluetooth_audio_set_sink_volume(uint8_t volume_pct);

/* Invoked when the AVRCP CT channel comes up (the stack brings it up together
 * with the A2DP link): the app returns the current Bluetooth-route volume so
 * it can be pushed once and the sink starts at the device's level instead of
 * whatever volume it remembered from its last session. */
typedef uint8_t (*bt_avrc_sync_vol_cb_t)(void);
void bluetooth_audio_set_avrc_sync_vol_cb(bt_avrc_sync_vol_cb_t cb);
