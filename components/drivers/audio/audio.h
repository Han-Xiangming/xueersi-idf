/*
 * Hardware layer: I2S audio output driving a MAX98357 stereo Class-D DAC,
 * via an ESP-IDF i2s_std channel + a self-contained DMA writer task (codec-less).
 *
 * Streams decoded MP3 PCM over I2S (BCLK/LRC/DIN); the MAX98357 derives its
 * own master clock from BCLK, so no MCLK is wired.
 *
 * The I2S clock is FIXED for the whole session; decoded PCM is resampled to it
 * before the DSP. The channel is enabled once at init and left RUNNING while
 * playing or idle; park / Bluetooth route really disables it (BCLK and LRCLK
 * stop, MAX98357 enters clock-loss standby) and the next start preloads a
 * full ring of zeros before re-enabling. A small ring buffer sits between the
 * DSP and the writer task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* Audio output route: a single, explicit either/or switch. Exactly ONE
 * destination is active at any time and only hw_audio_set_route() changes it.
 * Bluetooth connection state does NOT touch the route — the caller (UI) must
 * flip it explicitly when it wants Bluetooth output. This keeps playback
 * deterministic: a speaker session never gets silently hijacked by a Bluetooth
 * link coming up. */
typedef enum {
    AUDIO_ROUTE_SPEAKER,   /* local MAX98357 I2S speaker (default) */
    AUDIO_ROUTE_BT,        /* Bluetooth A2DP sink (headphones / BT speaker) */
} audio_route_t;

/* Initialize the i2s_std I2S output and the MAX98357 DAC (codec-less).
 * Enables the TX channel at the fixed I2S rate and starts the DMA writer task,
 * which is left RUNNING. */
void hw_audio_init(void);

/* Explicitly select the active output route. The writer streams to exactly
 * this destination. Switching away from the speaker PAUSES the DMA writer task
 * (channel disabled, BCLK stops, amp powers down); switching back RESUMES it.
 * This is the ONLY way the route changes. */
void hw_audio_set_route(audio_route_t route);

/* Current active output route. */
audio_route_t hw_audio_get_route(void);

/* Listener for output-route changes (speaker <-> bluetooth). Invoked from
 * audio_apply_route() only when the route ACTUALLY changes — a redundant
 * hw_audio_set_route() to the current route is a no-op and does not notify —
 * on whichever task performed the switch (UI task, or the Bluetooth stack's
 * link callback). Used by the player for "pause on route change". The
 * listener must NOT call hw_audio_set_route() (no re-entrancy); calling back
 * into the rest of the audio API (e.g. hw_audio_set_player_active) is fine.
 * Pass NULL to disable. */
typedef void (*audio_route_change_cb_t)(audio_route_t new_route);
void hw_audio_set_route_change_cb(audio_route_change_cb_t cb);

/* Volume (0..100 %) of the ACTIVE route: while a Bluetooth sink is linked
 * and BT output is on, the BT volume is adjusted; otherwise the speaker
 * volume. The two routes keep independent settings (see the route-specific
 * accessors below) with the SAME 0..-40 dB dB-linear taper: on the BT route
 * the whole taper runs locally and the sink is pinned at full AVRCP absolute
 * volume (127/127), so the knob curve no longer depends on the sink's own
 * AVRCP response (the old 12 dB trim + percent mirror put the low end of the
 * knob in the sink's near-mute zone). */
void hw_audio_set_volume(uint8_t volume_pct);
uint8_t hw_audio_get_volume(void);
/* Per-route key step in dB: 1 dB on both routes. The shown step counter is
 * derived from it, so one key press always moves exactly one step. */
float hw_audio_get_volume_step_db(void);
/* Discrete volume steps on the ACTIVE route — one step per key step
 * (40 x 1 dB on both routes). A UI can show "24/40": each press moves exactly
 * one step instead of a percent that jumps 2.5 % for the same 1 dB change. */
uint8_t hw_audio_get_volume_steps(void);
uint8_t hw_audio_get_volume_step(void);

/* Step the ACTIVE route's volume by a fixed amount in dB (+ louder / - quieter),
 * resolved through the SAME perceptual taper as set_volume (linear dB over the
 * 0..100 % range, 40 dB depth). Because the taper is dB-linear, a fixed dB
 * step is a constant audible change anywhere on the knob — the unified
 * step+curve model. Clamped to the route's ends; the percent view is rounded
 * to the nearest integer. */
void hw_audio_volume_step_db(float step_db);

/* Route-specific volumes (0..100 %), for NVS persistence / restore. */
void hw_audio_set_speaker_volume(uint8_t volume_pct);
uint8_t hw_audio_get_speaker_volume(void);
void hw_audio_set_bt_volume(uint8_t volume_pct);
uint8_t hw_audio_get_bt_volume(void);

/* AVRCP absolute volume (0..127, full remote scale) with equal ~0.31 dB
 * steps over the 40 dB taper (see set_volume). Always writes the BT route's
 * slot (the remote is a Bluetooth peer); the live gain and the percent view
 * follow only while the BT route is active — on the speaker route the value
 * is stored for the next route switch and the speaker keeps its own volume. */
void hw_audio_set_avrc_volume(uint8_t volume_0_127);

/* Listener for Bluetooth-route volume changes (local buttons, NVS restore,
 * settings row). Lets the app pin the connected A2DP sink at full absolute
 * volume (127/127) so all attenuation happens in the local 40 dB taper. NOT
 * invoked for inbound AVRCP volume — the remote already sent that value. Pass
 * NULL to disable. */
typedef void (*hw_audio_bt_volume_cb_t)(uint8_t volume_pct);
void hw_audio_set_bt_volume_change_cb(hw_audio_bt_volume_cb_t cb);

/* Per-track loudness gain in dB (ReplayGain 2.0, from the file's ID3 tags
 * written by tools like loudgain). Applied before the master volume on the
 * active route with ~5 ms smoothing; 0 dB = flat. Call once at each track
 * start (untagged tracks: 0 dB). */
void hw_audio_set_track_gain_db(float gain_db);

/* Global master gain in dB (user preamp, -12..+12, 0 = flat): a whole-signal
 * offset applied to BOTH routes right after the per-track gain and before
 * the master volume, so it works like a preamp knob — quiet sources can be
 * pushed past what the volume knob reaches at 100%, hot ones tamed. Smoothed
 * like the volume, so a change never clicks. Persisted by the UI. */
void hw_audio_set_master_gain_db(float gain_db);
float hw_audio_get_master_gain_db(void);

/* Declare the DECODER's native sample rate for the current track (e.g. an
 * MP3 file's rate). The I2S channel itself runs at ONE fixed rate (set once at
 * init); decoded PCM is resampled to it inside hw_audio_write_pcm, so a rate
 * change NEVER disables/rebuilds the channel — this removes the in-playback
 * out-link stop/start that wedged the ESP32 DMA on mixed-rate playlists.
 * Call once per track (its first decoded frame): it records the rate only. The
 * active output is synced lazily on the next PCM write, so a mid-track speaker
 * <-> Bluetooth switch cannot strand either output on the old route's rate.
 * A decoder rate equal to the fixed I2S rate needs no resampler state. */
void hw_audio_set_sample_rate(uint32_t sample_rate_hz);

/* Mark/unmark the MP3 player as the owner of the I2S bus. Claiming resets the
 * DSP and RESUMES the DMA writer task (it may have been paused by a route
 * switch or by hw_audio_park() at the previous track's end). Releasing does
 * NOT pause the channel: it keeps clocking auto_clear digital silence so
 * pause/resume and track switches need no out-link stop/start (see audio.c).
 * Safe to call from any task, including while a write is in flight. */
void hw_audio_set_player_active(bool active);

/* Park the DMA writer task: drop queued PCM and overwrite the descriptor ring
 * with silence, but keep BCLK/LRCLK running (never stops the clock — that only
 * happens in the controlled link rebuild). Call ONLY when playback is finished
 * for good — i.e. when the decode loop exits — never on pause or between
 * tracks. The writer is resumed by the next hw_audio_set_player_active(true). */
void hw_audio_park(void);

/* Drop what the previous pass left queued in the output pipeline and reset the
 * underrun bookkeeping, so the next PCM write starts a clean pass. Used at
 * repeat-one seams before the inter-pass pause.
 *  - Bluetooth: really flushes the stale PCM ring tail.
 *  - Speaker (I2S): asks the DMA writer task to drop the PCM ring and overwrite
 *    the whole descriptor ring with silence while the channel keeps running
 *    (no clock reset). Call from the task that owns PCM writes. */
void hw_audio_pipeline_flush(void);

/* Hard switch seam: like hw_audio_pipeline_flush() but the writer fades the
 * queued PCM to zero (20 ms cosine), drops the rest and overwrites the entire
 * DMA descriptor ring with silence (no clock stop), then ramps the next real
 * PCM back in over 20 ms. Use on manual next/prev (and stop->next) — a soft
 * flush cuts the waveform mid-sample into silence, which is an audible click.
 * Synchronous: blocks until the writer is done. */
void hw_audio_pipeline_switch(void);

/* In-track seek seam: same as hw_audio_pipeline_switch() but with a 30 ms
 * cosine fade-out / fade-in (a longer ramp masks the jump to the seek target
 * smoothly). Use on an in-track seek. Synchronous. */
void hw_audio_pipeline_seek(void);

/* Result of a PCM write, so the caller can distinguish "streamed" from
 * "the pipeline is wedged" (DMA not consuming) vs "playback was
 * deactivated mid-write" (pause/stop — not an error). */
typedef enum {
    AUDIO_WRITE_OK = 0,       /* streamed into the PCM ring (or BT) */
    AUDIO_WRITE_STALLED,      /* ring full / DMA not consuming (wedged) */
    AUDIO_WRITE_ABANDONED,    /* player deactivated mid-write: not an error */
} audio_write_result_t;

/* Stream raw 16-bit stereo PCM (L,R interleaved). `frames` = number of
 * L/R pairs. Used by the MP3 player to output decoded audio. Samples are
 * filtered in place (speaker-protection high-pass + master volume + loudness
 * shelf + per-track ReplayGain + user master gain + two-band DRC/ceiling, see the
 * driver docs) then pushed into the PCM ring buffer via a bounded
 * xRingbufferSend, which paces the caller by back-pressure; the DMA writer
 * task feeds the I2S channel independently. */
audio_write_result_t hw_audio_write_pcm(int16_t *stereo_frames, size_t frames);

/* True only after the I2S channel and the DMA writer task are up. Callers
 * must NOT start playback before this returns true. */
bool hw_audio_is_ready(void);

/* True after L3 degrade: the I2S link was abandoned after repeated failed
 * rebuilds and audio is disabled until a manual restart (never auto-restarts).
 * The app shows a hint; the console `stats` reports degraded=1. */
bool hw_audio_link_degraded(void);

/* Reason code for the last I2S link fault / L3 degrade (hw_audio_link_stats
 * fault_code). The FIRST detector of an episode wins so the rebuild log and
 * `stats` name the original cause, not a secondary write failure. */
typedef enum {
    AUDIO_LINK_FAULT_NONE = 0,
    AUDIO_LINK_FAULT_WRITE_STALL,      /* write-timeout streak (DMA not consuming) */
    AUDIO_LINK_FAULT_SHORT_WRITE,      /* short (w < len) or misaligned i2s write */
    AUDIO_LINK_FAULT_SEAM_INCOMPLETE,  /* seam re-arm could not cover the ring */
    AUDIO_LINK_FAULT_EOF_STALL,        /* TX EOF stopped for two health windows */
    AUDIO_LINK_FAULT_RING_MISMATCH,    /* ring bytes != first-open baseline */
    AUDIO_LINK_FAULT_CLOCK_MISMATCH,   /* BCLK/SCLK != first-enable baseline */
    AUDIO_LINK_FAULT_TOO_MANY_REBUILDS,/* L3: rebuild window budget exhausted */
    AUDIO_LINK_FAULT_REBUILD_FAILED,   /* L3: both rebuild attempts failed */
} audio_link_fault_t;

/* Short printable name for a fault code (never NULL). */
const char *hw_audio_fault_name(uint32_t fault_code);

/* Monotonic loop counter bumped by the I2S DMA writer task. Used by the
 * system watchdog to detect a wedged writer (e.g. cache-off PSRAM stall or
 * an unrecoverable I2S DMA hang) that mp3_watch would otherwise mask. */
uint32_t hw_audio_writer_beat(void);

/* Diagnostic counters for the serial console `stats` command. Any pointer
 * may be NULL.
 *  underruns      real ring-empty underruns while playing
 *  slow_writes    writes longer than 30 ms (one DMA descriptor is ~23 ms)
 *  write_fails    i2s_channel_write() errors (timeouts / invalid state)
 *  early_warnings 2 s stress window fired (silence primed early)
 *  recoveries     cumulative full channel rebuilds
 *  short_writes   short (w < len) or misaligned i2s writes
 *  tx_eof         TX EOF events seen by the on_sent ISR callback
 *  send_q_ovf     on_send_q_ovf events (TX free-queue full at EOF = writer
 *                 behind DMA / underrun; diagnostic only, never rebuilds)
 *  bclk_hz        BCLK frequency reported by the I2S driver
 *  sclk_hz        I2S source clock frequency reported by the driver
 *  ring_bytes     actual TX DMA ring size in bytes (desc x clamped buffer)
 *  degraded       1 after L3: link abandoned, audio disabled until manual restart
 *  fault_code     audio_link_fault_t of the last fault / degrade (0 = none)
 *  last_rebuild_s uptime seconds when the last L2 rebuild started (0 = never) */
void hw_audio_link_stats(uint32_t *underruns, uint32_t *slow_writes,
                         uint32_t *write_fails, uint32_t *early_warnings,
                         uint32_t *recoveries, uint32_t *short_writes,
                         uint32_t *tx_eof, uint32_t *send_q_ovf,
                         uint32_t *bclk_hz, uint32_t *sclk_hz,
                         uint32_t *ring_bytes, uint32_t *degraded,
                         uint32_t *fault_code, uint32_t *last_rebuild_s);

/* True while the MP3 player owns the I2S bus AND the channel is actually
 * clocking data to the DAC (i.e. sound is being emitted). Safe for other
 * drivers (e.g. the battery gauge) to probe load state without touching
 * audio internals. */
bool hw_audio_is_playing(void);

/* Bytes still queued in the PCM ring (decoded but not yet pulled by the
 * writer task). The player polls this after a track hits EOF to learn when
 * every decoded sample has at least been handed to the DMA — i.e. when the
 * song has really ended, not merely when the decoder reached file-EOF. The
 * DMA adds a bounded ~280 ms tail on top; hw_audio_drain_blocking() waits
 * that out too. */
size_t hw_audio_pending(void);

/* Block until every queued sample has actually been played (ring drained and
 * the DMA's in-flight tail flushed). Call at a track boundary or before park
 * so the previous track's audio is fully emitted before the next starts or the
 * device goes silent. Safe to call from the decode task (allowed to block at a
 * seam). */
void hw_audio_drain_blocking(void);
