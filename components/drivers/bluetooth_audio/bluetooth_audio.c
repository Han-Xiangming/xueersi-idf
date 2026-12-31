/*
 * Hardware layer: Bluetooth A2DP Source audio output.
 * See bluetooth_audio.h.
 *
 * Pipeline: decode task -> hw_audio_write_pcm() -> bluetooth_audio_write_pcm() ->
 * PCM ring -> A2DP source data callback -> Bluedroid (SBC encode inside the
 * stack) -> Bluetooth sink. The PCM we receive is already high-pass filtered
 * and volume-scaled, so the listener hears exactly the local mix.
 *
 * Connection flow (we are the SOURCE, so we must dial out):
 *   scan -> devices with a RENDERING class-of-device collected into a list ->
 *   the user picks one in the BLUETOOTH UI page -> esp_a2d_source_connect() ->
 *   CONNECTED -> settle delay -> CHECK_SRC_RDY -> MEDIA START -> data callback
 *   pulls PCM.
 */
#include "bluetooth_audio.h"

#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "esp_timer.h"
#include "sdkconfig.h"

static const char *TAG = "bluetooth_audio";

static volatile bool s_enabled;      /* user wants BT output (settings) */
static volatile bool s_connected;    /* an A2DP sink is connected */
static volatile bool s_streaming;    /* media channel started */
/* AVRCP CONTROLLER (CT) role: the stack brings the CT channel up together with
 * the A2DP link, and we use it to mirror our own volume to the sink
 * (bluetooth_audio_set_sink_volume). s_sink_vol* dedupe redundant pushes and
 * are reset on disconnect so every new link gets a fresh volume push. */
static volatile bool s_avrc_ct_conn;
static uint8_t s_avrc_tl;               /* transaction label, 0..15 */
static bool s_sink_vol_valid;           /* a value was pushed at least once */
static uint8_t s_sink_vol;              /* last value pushed, 0..127 */
/* Connect-time volume push sequencing. A2DP links up before the AVRCP CT
 * channel that carries absolute volume; pushing immediately (the old code)
 * silently fails and the sink keeps its own last level. We now defer the push
 * until the CT channel is up (with a short settle), and a fallback timer
 * guarantees a push even for sinks that never signal CT. */
static volatile bool s_pending_vol;     /* a connect-time volume push is owed */
static uint8_t s_pending_vol_pct;       /* the value snapshot at connect time */
static int64_t s_vol_last_send_us;      /* throttle for user-driven volume pushes */

/* L2CAP congestion self-heal. Bluedroid logs "l2cab is_cong_cback_context"
 * once per send attempt while the L2CAP channel is congested (weak sink / WiFi
 * airtime); sustained congestion starves the sink and it drops the stream.
 * The global log hook (main.c) calls bluetooth_audio_note_congestion() for
 * each such line. That function is IRAM_ATTR and only bumps volatile counters
 * (safe from any task / log context). The actual SUSPEND→START recovery is
 * deferred to the Timer task (see bt_check_congestion_heal / bt_cong_heal_fn). */
static volatile uint32_t s_cong_count;   /* congestion lines since last reset */
static volatile bool s_cong_heal_req;    /* threshold crossed, heal is owed */
static volatile bool s_cong_heal_pending;/* we SUSPENDED for heal; restart on STOPPED */
static int64_t s_cong_last_heal_us;      /* cooldown anchor */
/* True once a link has actually reached CONNECTED during the current dial-out
 * session. Used to stop auto-retry after a link that WAS up drops: a sink that
 * connects then dies (range / power) should not be hammered with re-dials that
 * make the peer reject with "Limited Resources" (HCI 0x22 / L2CAP 0x34). */
static volatile bool s_ever_connected;
static volatile bt_pair_state_t s_pair_state;
static volatile uint32_t s_passkey;  /* SSP numeric-comparison code */

/* AVRCP remote-control handlers registered by the application (see below).
 * Kept outside the #if so bluetooth_audio_set_avrc_*_cb() compiles even when Bluetooth
 * is disabled in the build —the handlers are simply never invoked then. */
static bt_avrc_cmd_cb_t s_avrc_cmd_cb;
static bt_avrc_volume_cb_t s_avrc_vol_cb;
static bt_conn_state_cb_t s_conn_state_cb;
/* Snapshot provider for the connect-time volume push (see the CT role below).
 * Also outside the #if so the setter compiles without Bluetooth. */
static bt_avrc_sync_vol_cb_t s_sync_vol_cb;

#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_A2DP_ENABLE)

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"

/* PCM ring between the decode task (producer) and the A2DP data callback
 * (consumer). With the Bluetooth route the I2S ring is bypassed, so this is
 * the ONLY buffer absorbing decode jitter / SD stalls: 128 KB ~= 740 ms at
 * 44.1 kHz stereo 16-bit. Storage lives in PSRAM (no internal DRAM cost). */
#define BT_PCM_RING_BYTES      (128 * 1024)
#define BT_SEND_MAX_WAITS      40   /* bounded back-pressure: 40 x 50 ms = ~2 s */
#define BT_INQ_LEN             10          /* inquiry duration, 1.28s units */

/* Teardown safety. bluetooth_audio_disable() defers the real stack deinit to the
 * FreeRTOS Timer task (bluetooth_audio_teardown): deinit'ing A2DP while Bluedroid
 * still has an armed media watchdog alarm (or while the link is still up)
 * crashes the BTC task. The teardown first asks the link to drop, then polls
 * s_connected with a bounded retry budget; the safety window covers a lost
 * disconnect-complete event so a stuck link cannot leave the stack half
 * disabled forever. */
#define BT_TD_RECHECK_MS       (50)         /* polling interval */
#define BT_TD_MAX_RECHECK      (60)         /* 3 s of polling for the link */
#define BT_TD_RETRY_MS         (500)        /* re-arm delay while the link is stuck */
#define BT_TD_SAFETY_MS        (4000)       /* deferred-teardown safety net */
#define BT_TD_QUIET_PASSES     (3)          /* consecutive idle polls before disable:
                                             * drains in-flight HCI commands */
#define BT_TD_DISABLE_DRAIN_MS (200)        /* >= BTA_DISABLE_DELAY: let the disable
                                             * sequence's own last HCI commands be
                                             * answered before hci-layer teardown */

/* A2DP/SBC always streams at 44.1 kHz; other input rates are resampled. */
#define BT_STREAM_RATE         44100

/* SBC bitpool for the A2DP source. The stack default 53 (~328 kbps at
 * 44.1 kHz joint stereo) is kept on purpose: raising it to 64 (~385 kbps,
 * the A2DP maximum) frequently floods "l2cab is_cong_cback_context" on
 * real-world sinks and makes the stream stutter. Trade down to 45/37 if a
 * particular sink still congests. Lowered to 45 (~295 kbps): some sinks
 * still hit L2CAP congestion at 53 (the "l2cab is_cong_cback_context"
 * flood), so we trade a little quality for a robust link. */
#define BT_SBC_MAX_BITPOOL     33

/* Runtime-capped SBC bitpool (overrides the BT_SBC_MAX_BITPOOL default above).
 * Set via bluetooth_audio_set_bitpool() from the settings page; applied to the
 * A2DP SEP at bring-up, so it takes effect on the next Bluetooth connection. */
static uint8_t s_bitpool = BT_SBC_MAX_BITPOOL;

/* Preferred SBC capability advertised to sinks: same shape as the stack
 * default config, but with max_bitpool capped (see BT_SBC_MAX_BITPOOL).
 * The CIE bitfields pack exactly like the A2DP SBC capability octets:
 *   octet0 = ch_mode (b3..b0) | samp_freq (b7..b4)
 *   octet1 = alloc_mthd (b1..b0) | num_subbands (b3..b2) | block_len (b7..b4) */
static esp_a2d_mcc_t s_sbc_mcc = {
    .type = ESP_A2D_MCT_SBC,
    .cie.sbc_info = {
        .ch_mode      = 0x3,   /* joint stereo */
        .samp_freq    = 0x2,   /* 44.1 kHz */
        .alloc_mthd   = 0x0,   /* loudness */
        .num_subbands = 0x1,   /* 8 subbands */
        .block_len    = 0x3,   /* 16 blocks */
        .min_bitpool  = 2,
        .max_bitpool  = BT_SBC_MAX_BITPOOL,
    },
};

static bool s_initialized;
static volatile bool s_discovering;
/* Set while a teardown is pending across an in-flight link; the actual
 * esp_a2d_source_deinit() runs from the disconnect-complete event, never
 * inline, so the still-armed media watchdog alarm cannot fire into freed
 * control blocks (would crash the BTC task). */
static volatile bool s_disabling;
/* Frozen while a teardown is in progress: the A2DP data callback must not
 * pull more PCM (and the decode side must not push more) once the profiles
 * start going away —feeding SBC during A2DP deinit can crash the BTC task. */
static volatile bool s_tx_stopped;
/* True while bluetooth_audio_teardown() is executing (in the Timer task). A
 * concurrent bluetooth_audio_enable() (LVGL task) cannot start Bluedroid while the
 * stack is being deinit'ed from another task, so it defers via
 * s_reenable_pending instead and the teardown re-initialises at the end. */
static volatile bool s_teardown_running;
/* Set by bluetooth_audio_enable() when it arrived during a running teardown; the
 * teardown honours it either by cancelling (link still dropping / stack
 * still up) or by re-running the full init once deinit finished. */
static volatile bool s_reenable_pending;
/* True while a (re-)initialisation is running, so a concurrent enable call
 * never runs the Bluedroid bring-up twice (e.g. the Timer task re-enables
 * while the LVGL task is also mid-call). */
static volatile bool s_enabling;
static RingbufHandle_t s_pcm_ring;
static uint8_t *s_ring_storage;
static StaticRingbuffer_t s_ring_struct;

/* Linear-interpolation resampler state (Q16 fixed point, no FPU needed).
 * s_rs_phase indexes a virtual input stream where index 0 is the last frame
 * of the previous call (s_rs_last_*), so interpolation is continuous across
 * buffer boundaries. */
static uint32_t s_in_rate = BT_STREAM_RATE;
static uint32_t s_rs_step;               /* input advance per output, Q16 */
static uint32_t s_rs_phase;              /* position in virtual input, Q16 */
static int16_t s_rs_last_l, s_rs_last_r; /* previous input frame */
static esp_bd_addr_t s_peer_bda;
static char s_peer_name[BT_DEV_NAME_LEN];

/* Discovered audio sinks (COD carries the RENDERING service bit). The list is
 * appended from the Bluedroid callback task and read by the LVGL task; count
 * is published last so readers never see an uninitialized slot. */
typedef struct {
    esp_bd_addr_t bda;
    char name[BT_DEV_NAME_LEN];
} bt_dev_t;

static bt_dev_t s_devs[BT_MAX_DEVICES];
static volatile int s_dev_count;
/* Bumped whenever the discovered-device list changes (a device added, or a
 * nameless device's name filled in) so consumers can cheaply detect "list
 * changed" without re-scanning/formatting the list every tick. */
static uint32_t s_dev_version;

/* Connection auto-retry. A fresh A2DP dial-out can fail the first attempt(s)
 * because Bluedroid opens the AVDTP L2CAP channel before the peer's feature
 * mask has been read back (the "remote features unknown" race) —or because we
 * dial out while the inquiry is still cancelling. Both clear up if we just try
 * again after a short backoff, so we retry a bounded number of times instead of
 * making the user hammer the A button. The retry runs from a FreeRTOS timer
 * (not the BTC task), which is a safe context for esp_a2d_* calls. The retry
 * re-dials through bt_conn_start(), which re-opens the connectable window for
 * the duration of each attempt (see bt_set_connectable). */
#define BT_CONNECT_RETRY_MS   (3500)   /* backoff between auto retries */
#define BT_CONNECT_MAX_RETRY  (4)      /* give up after this many failures */
static TimerHandle_t s_conn_timer;
static bool          s_conn_auto;      /* user still wants this link up */
static uint8_t       s_conn_retries;
/* True only between our own esp_a2d_source_connect() dial-out and the matching
 * CONNECTED event. Any A2DP CONNECTED that arrives WITHOUT this flag is an
 * unsolicited / inbound link (e.g. a sink auto-reconnecting to its last
 * source, or a remote page) — we reject it so the user must explicitly pick a
 * device from the scan list, and so an unsolicited link can never hijack the
 * audio route or appear "connected" without being in the list. */
static volatile bool s_user_dialing;

/* Open/close the inbound connectable window.
 *
 * While idle we stay NON-CONNECTABLE: a paired sink auto-reconnects to its
 * last source by PAGING us when it powers on or comes back in range. With
 * page scan on, the controller accepts that ACL and Bluedroid brings up A2DP,
 * and only THEN do we refuse it in a2d_cb — the user-visible result is a
 * "connected, then instantly dropped" flicker that the sink keeps retrying.
 * Refusing it earlier is not possible once the link exists, so the link must
 * never be allowed to form: with page scan off the sink's page simply fails.
 *
 * The window is therefore open ONLY while a user-initiated dial-out is in
 * flight (bt_conn_start), and closed again as soon as it resolves (linked,
 * failed, or dropped). While a link is up no NEW inbound connection is ever
 * needed — AVRCP and everything else ride the existing ACL — so staying
 * non-connectable while connected is safe, and it is exactly what stops the
 * sink from re-establishing a link we would only tear down again. */
static void bt_set_connectable(bool on)
{
    esp_bt_gap_set_scan_mode(on ? ESP_BT_CONNECTABLE : ESP_BT_NON_CONNECTABLE,
                             ESP_BT_NON_DISCOVERABLE);
}

/* Deferred media start. Bluedroid lets the SOURCE decide when the stream
 * begins (we drive CHECK_SRC_RDY -> START), and starting it the millisecond the
 * A2DP channel opens races the sink: its media RX and AVRCP channel are
 * usually still coming up, and a stream that outruns them congests the L2CAP
 * channel (the "l2cab is_cong_cback_context" flood, see the bitpool comment
 * below) until the sink suspends and drops the link. One observed session:
 * media started +1 ms after CONNECTED, AVRCP only came up +1.3 s, and the sink
 * suspended the stream 4 s in. A short settle delay before the first media
 * request is the standard mitigation in A2DP source designs. */
#define BT_MEDIA_START_DELAY_MS  500
/* AVRCP CT usually arrives a few hundred ms after A2DP. Wait this long after
 * CT connects before pushing volume, so the sink is ready to accept it; the
 * fallback forces a push by this time even if CT never comes up. */
#define BT_VOL_DELAY_MS          500
#define BT_VOL_FALLBACK_MS       3000
/* Minimum gap between user-driven absolute-volume pushes (key-repeat ramps
 * would otherwise send one AVRCP command per repeat). */
#define BT_VOL_THROTTLE_MS       200
/* L2CAP congestion self-heal thresholds. ~50 lines ≈ 1 s of sustained
 * congestion; 15 s cooldown stops a chronically congested link from being
 * restarted over and over. */
#define BT_CONG_TRIGGER_COUNT    50
#define BT_CONG_COOLDOWN_MS      15000

static TimerHandle_t s_media_start_timer;
static TimerHandle_t s_vol_timer;         /* deferred push after CT connects */
static TimerHandle_t s_vol_fallback_timer;/* last-resort push if CT never connects */

static void bt_media_start_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_connected || s_disabling) {
        return;                     /* link gone before the delay elapsed */
    }
    ESP_LOGI(TAG, "settle done, requesting media start");
    esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
}

/* Forward declaration: the connect-time volume timer callbacks below call
 * this, but it is defined later next to the TG/CT handlers. */
void bluetooth_audio_set_sink_volume(uint8_t volume_pct);

/* Perform the connect-time volume push owed to a newly linked sink. Called
 * from the Timer service task (both the CT-settle timer and the fallback
 * timer), never from a Bluedroid callback. Safe to call twice: the pending
 * flag is cleared on the first successful attempt. */
static void bt_push_pending_volume(void)
{
    if (!s_pending_vol) {
        return;
    }
    if (!s_connected || s_disabling || s_sync_vol_cb == NULL) {
        return;                     /* link gone; drop the owed push */
    }
    s_pending_vol = false;
    uint8_t pct = s_sync_vol_cb();
    if (pct <= 100) {
        ESP_LOGI(TAG, "connect-time volume push %u%%", (unsigned)pct);
        bluetooth_audio_set_sink_volume(pct);
    }
}

static void bt_vol_timer_cb(TimerHandle_t t)
{
    (void)t;
    bt_push_pending_volume();
}

static void bt_vol_fallback_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_pending_vol) {
        return;   /* CT arrived and the push already happened */
    }
    /* CT never came up: there is no channel to carry absolute volume, so
     * give up on the owed push (the local gain remains authoritative). */
    ESP_LOGW(TAG, "AVRCP CT never connected; dropping connect-time volume push");
    s_pending_vol = false;
    if (s_vol_timer != NULL) {
        xTimerStop(s_vol_timer, 0);
    }
}

/* Called from the global log hook (main.c, IRAM_ATTR) for every
 * "is_cong_cback_context" line Bluedroid emits. Must stay IRAM-safe: no log
 * calls, no allocations, no FreeRTOS API — only volatile counter updates. */
void IRAM_ATTR bluetooth_audio_note_congestion(void)
{
    if (!s_connected) {
        return;                     /* no active stream to heal */
    }
    if (s_cong_count < BT_CONG_TRIGGER_COUNT) {
        s_cong_count++;
        if (s_cong_count >= BT_CONG_TRIGGER_COUNT) {
            s_cong_heal_req = true; /* consumed by the BT task below */
        }
    }
}

/* Runs in the Timer service task (via xTimerPendFunctionCall): SUSPEND the
 * media channel. When the stack reports AUDIO_STATE STOPPED, a2d_cb() issues
 * CHECK_SRC_RDY -> ACK -> START to restart the stream on a fresh L2CAP state. */
static void bt_cong_heal_fn(void *arg, uint32_t arg2)
{
    (void)arg;
    (void)arg2;
    if (!s_connected || !s_streaming || s_disabling) {
        return;                     /* link changed while the heal was pending */
    }
    s_cong_last_heal_us = esp_timer_get_time();
    s_cong_heal_pending = true;
    ESP_LOGW(TAG, "L2CAP congestion: restarting A2DP stream (SUSPEND)");
    esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
}

/* Called from the A2DP data callback (BT task context, not ISR): consume a
 * crossed threshold and defer the actual media control to the Timer task.
 * Never call esp_a2d_media_ctrl() from inside a Bluedroid callback. */
static void bt_check_congestion_heal(void)
{
    if (!s_cong_heal_req) {
        return;
    }
    s_cong_heal_req = false;
    s_cong_count = 0;
    const int64_t now = esp_timer_get_time();
    if (s_cong_last_heal_us != 0 &&
        (now - s_cong_last_heal_us) < (int64_t)BT_CONG_COOLDOWN_MS * 1000) {
        return;                     /* within cooldown: skip, do not churn */
    }
    if (xTimerPendFunctionCall(bt_cong_heal_fn, NULL, 0, 0) != pdPASS) {
        ESP_LOGW(TAG, "congestion heal: failed to defer restart");
    }
}

/* Extract a human-readable device name from inquiry properties (direct BDNAME
 * or from the EIR blob). Returns false if the peer sent no name. */
static bool bt_prop_get_name(esp_bt_gap_cb_param_t *param, char *out, size_t out_len)
{
    for (int i = 0; i < param->disc_res.num_prop; i++) {
        esp_bt_gap_dev_prop_t *p = &param->disc_res.prop[i];
        if (p->type == ESP_BT_GAP_DEV_PROP_BDNAME && p->len > 0) {
            int n = p->len < (int)out_len - 1 ? p->len : (int)out_len - 1;
            memcpy(out, p->val, n);
            out[n] = '\0';
            return true;
        }
        if (p->type == ESP_BT_GAP_DEV_PROP_EIR && p->val != NULL) {
            uint8_t len = 0;
            uint8_t *name = esp_bt_gap_resolve_eir_data(
                (uint8_t *)p->val, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &len);
            if (name == NULL) {
                name = esp_bt_gap_resolve_eir_data(
                    (uint8_t *)p->val, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &len);
            }
            if (name != NULL && len > 0) {
                int n = len < (int)out_len - 1 ? len : (int)out_len - 1;
                memcpy(out, name, n);
                out[n] = '\0';
                return true;
            }
        }
    }
    return false;
}

/* Inquiry result: append every discoverable device to the scan list
 * (deduplicated by address). The RENDERING-only filter was dropped to widen
 * the scan range —the user can still only A2DP-connect to a real audio sink,
 * but now phones/speakers that omit the rendering service bit are visible. */
static void bt_handle_disc_res(esp_bt_gap_cb_param_t *param)
{
    bool accept = false;
    for (int i = 0; i < param->disc_res.num_prop; i++) {
        esp_bt_gap_dev_prop_t *p = &param->disc_res.prop[i];
        if (p->type == ESP_BT_GAP_DEV_PROP_COD) {
            uint32_t cod = *(uint32_t *)p->val;
            accept = esp_bt_gap_is_valid_cod(cod);
        }
    }
    if (!accept) {
        return;
    }

    /* Already listed? A later result may finally carry the name: fill it in. */
    for (int i = 0; i < s_dev_count; i++) {
        if (memcmp(s_devs[i].bda, param->disc_res.bda, sizeof(esp_bd_addr_t)) == 0) {
            if (s_devs[i].name[0] == '\0') {
                bt_prop_get_name(param, s_devs[i].name, sizeof(s_devs[i].name));
                s_dev_version++;          /* list contents changed */
            }
            return;
        }
    }
    if (s_dev_count >= BT_MAX_DEVICES) {
        return;
    }

    bt_dev_t *d = &s_devs[s_dev_count];
    memcpy(d->bda, param->disc_res.bda, sizeof(esp_bd_addr_t));
    if (!bt_prop_get_name(param, d->name, sizeof(d->name))) {
        d->name[0] = '\0';                  /* UI falls back to the address */
    }
    s_dev_count++;                          /* publish after the slot is ready */
    s_dev_version++;                        /* list changed: UI must re-read */
    ESP_LOGI(TAG, "sink %d: %02x:%02x:%02x:%02x:%02x:%02x '%s'", s_dev_count,
             d->bda[0], d->bda[1], d->bda[2], d->bda[3], d->bda[4], d->bda[5],
             d->name);
}

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        bt_handle_disc_res(param);
        break;
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            s_discovering = false;
            ESP_LOGI(TAG, "scan finished: %d sink(s)", s_dev_count);
        }
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        s_pair_state = (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS)
                       ? BT_PAIR_OK : BT_PAIR_FAIL;
        ESP_LOGI(TAG, "BT auth %s",
                 s_pair_state == BT_PAIR_OK ? "ok" : "fail");
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        /* Legacy pairing: reply with the conventional "1234". */
        esp_bt_pin_code_t pin = {'1', '2', '3', '4'};
        s_passkey = 1234;
        s_pair_state = BT_PAIR_PAIRING;
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;
    }
#if defined(CONFIG_BT_SSP_ENABLED)
    case ESP_BT_GAP_CFM_REQ_EVT:
        /* We declare NoInputNoOutput, so conforming peers negotiate Just Works
         * and never ask. This is the fallback for a peer that forces numeric
         * comparison anyway: confirm without user interaction (we have no
         * keyboard). The number is shown for information only — with Just
         * Works there is deliberately no on-device verification step. */
        s_passkey = param->cfm_req.num_val;
        s_pair_state = BT_PAIR_PAIRING;
        ESP_LOGI(TAG, "SSP confirm requested (Just Works fallback), passkey %06u",
                 (unsigned)s_passkey);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        /* Peer will type this passkey on its side; nothing to do here. */
        s_passkey = param->key_notif.passkey;
        s_pair_state = BT_PAIR_PAIRING;
        ESP_LOGI(TAG, "SSP passkey notify %06u", (unsigned)s_passkey);
        break;
#endif
    default:
        break;
    }
}

/* Forward declaration. The real teardown runs in the FreeRTOS Timer task
 * (deferred from the BTC callback) so the esp_*_deinit() calls never execute
 * inside the BTC task itself —doing that there would deadlock. The Timer-task
 * context also lets Bluedroid finish disarming the media watchdog alarm first. */
static void bluetooth_audio_teardown(void *param1, uint32_t param2);

static void a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            /* Snapshot the peer from the event itself: s_peer_bda is only
             * filled by our dial-out path, so an inbound / auto connection
             * would otherwise carry a stale address into the disconnect below. */
            esp_bd_addr_t rem;
            memcpy(rem, param->conn_stat.remote_bda, sizeof(esp_bd_addr_t));

            /* Reject any link we did not explicitly dial out (a sink that
             * auto-reconnects to its last source, or a remote page). The user
             * must pick a device from the scan list; an unsolicited link would
             * otherwise hijack the audio route and never appear in the list.
             * The address check matters: the connectable window is open exactly
             * while our dial-out is in flight, so an inbound link can only
             * arrive then — s_user_dialing alone could not tell "our target
             * connected" from "another sink's auto-reconnect slipped in". */
            if (!s_user_dialing ||
                memcmp(rem, s_peer_bda, sizeof(esp_bd_addr_t)) != 0) {
                ESP_LOGW(TAG, "rejecting unsolicited A2DP connect %02x:%02x:%02x:"
                         "%02x:%02x:%02x", rem[0], rem[1], rem[2],
                         rem[3], rem[4], rem[5]);
                esp_a2d_source_disconnect(rem);
                break;
            }
            s_user_dialing = false;

            s_connected = true;
            s_ever_connected = true;         /* a link was up at least once */
            s_pair_state = BT_PAIR_OK;
            s_conn_auto = false;             /* link is up: stop auto-retry */
            s_conn_retries = 0;
            /* Dial-out resolved: the link rides this ACL from now on, so the
             * connectable window can close — a sink that later drops and
             * auto-reconnects must NOT be allowed to page us back in. */
            bt_set_connectable(false);
            /* Re-arm the PCM feed: a previous disconnect may have frozen it;
             * the link is live now. */
            s_tx_stopped = false;
            memcpy(s_peer_bda, rem, sizeof(esp_bd_addr_t));  /* in case it differs */
            s_enabled = true;                /* a live link means BT output is on */
            if (s_disabling) {
                /* bluetooth_audio_disable() raced with the connect completing:
                 * drop the fresh link so the disconnect-complete event can
                 * run the deferred teardown. */
                esp_a2d_source_disconnect(s_peer_bda);
                break;
            }
            ESP_LOGI(TAG, "A2DP connected, media start deferred %d ms",
                     BT_MEDIA_START_DELAY_MS);
            /* Do NOT request media yet: give the sink's media RX / AVRCP
             * channel time to come up before the stream starts (see
             * bt_media_start_cb). The timer is one-shot and re-armed on every
             * fresh link. */
            if (s_media_start_timer == NULL) {
                s_media_start_timer = xTimerCreate(
                    "bt_media", pdMS_TO_TICKS(BT_MEDIA_START_DELAY_MS),
                    pdFALSE, NULL, bt_media_start_cb);
            }
            if (s_media_start_timer != NULL) {
                xTimerStart(s_media_start_timer, 0);   /* settle, then CHECK_SRC_RDY */
            }
            else {
                /* Timer allocation failed: fall back to the immediate start
                 * rather than never streaming. */
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            }
            /* Mirror the device volume to the sink, but NOT yet: the AVRCP CT
             * channel that carries absolute volume is usually still coming up
             * here, so an immediate push is silently dropped. Snapshot the
             * value and owe a push; avrc_ct_cb() fires it after CT settles,
             * and the fallback timer covers sinks that never signal CT. */
            if (s_sync_vol_cb != NULL) {
                uint8_t pct = s_sync_vol_cb();
                if (pct <= 100) {
                    s_pending_vol_pct = pct;
                    s_pending_vol = true;
                    if (s_vol_fallback_timer == NULL) {
                        s_vol_fallback_timer = xTimerCreate(
                            "bt_volfb", pdMS_TO_TICKS(BT_VOL_FALLBACK_MS),
                            pdFALSE, NULL, bt_vol_fallback_cb);
                    }
                    if (s_vol_fallback_timer != NULL) {
                        xTimerStart(s_vol_fallback_timer, 0);
                    }
                }
            }
            if (s_conn_state_cb != NULL) {
                s_conn_state_cb(true);
            }
        }
        else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            s_user_dialing = false;
            /* Close the connectable window again so the sink cannot page us
             * while we sit idle. An armed auto-retry re-opens it through
             * bt_conn_start() when the backoff fires; our own outgoing page
             * never needs page scan, so a closed window costs nothing. */
            bt_set_connectable(false);
            /* A pending settle delay belongs to the dead link: drop it so it
             * cannot request media on a link that is already gone. */
            if (s_media_start_timer != NULL) {
                xTimerStop(s_media_start_timer, 0);
            }
            /* A pending volume push belongs to the dead link too. */
            s_pending_vol = false;
            s_vol_last_send_us = 0;
            /* Congestion counters are per-link: drop them on disconnect. */
            s_cong_count = 0;
            s_cong_heal_req = false;
            s_cong_heal_pending = false;
            s_cong_last_heal_us = 0;
            if (s_vol_timer != NULL) {
                xTimerStop(s_vol_timer, 0);
            }
            if (s_vol_fallback_timer != NULL) {
                xTimerStop(s_vol_fallback_timer, 0);
            }
            if (!s_connected && s_pair_state != BT_PAIR_IDLE && !s_ever_connected) {
                /* The attempt never reached CONNECTED, i.e. it failed. If
                 * auto-retry is armed and we have attempts left, schedule
                 * another dial-out after the backoff; otherwise surface the
                 * failure to the UI ("A重试"). */
                if (s_conn_auto && s_conn_retries < BT_CONNECT_MAX_RETRY
                    && s_conn_timer != NULL) {
                    /* Do NOT call esp_a2d_source_disconnect() from here: this
                     * callback runs in BTC_TASK, so queuing a disconnect
                     * re-enters btc_av_state_idle_handler -> DISCONNECTED ->
                     * this same branch, an infinite loop that wedges BTC_TASK
                     * and trips the task watchdog (observed: 'No Link At All'
                     * flood then abort). The stale/half-open ACL from the
                     * failed page is dropped safely by bt_conn_retry_cb, which
                     * runs in the Timer task (not BTC_TASK), before each
                     * re-dial. Just re-arm the backoff timer; it re-dials on
                     * its own. */
                    xTimerStart(s_conn_timer, 0);   /* backoff then retry */
                }
                else {
                    s_conn_auto = false;
                    s_pair_state = BT_PAIR_FAIL;
                }
            }
            else {
                /* A live link dropped (user or remote). Don't auto-retry a
                 * session that was already up —let the user decide. */
                s_pair_state = BT_PAIR_IDLE;
            }
            s_connected = false;
            s_streaming = false;
            s_avrc_ct_conn = false;      /* CT channel drops with the link */
            s_sink_vol_valid = false;    /* next link gets a fresh volume push */
            /* Freeze the PCM feed IMMEDIATELY on link loss, not just during an
             * explicit teardown: the A2DP media channel may still be "started"
             * in our view while the underlying ACL is already gone, so the
             * decode task would otherwise keep pushing PCM into a dead link and
             * Bluedroid would try to pull from the ring against a missing LCB
             * (the "no LCB / no ccb" errors). Drain the ring too so nothing
             * stale is replayed if the same sink reconnects later. */
            s_tx_stopped = true;
            if (s_pcm_ring != NULL) {
                uint8_t *item;
                size_t sz;
                while ((item = xRingbufferReceiveUpTo(s_pcm_ring, &sz, 0,
                                                      BT_PCM_RING_BYTES)) != NULL) {
                    vRingbufferReturnItem(s_pcm_ring, item);
                }
            }
            ESP_LOGI(TAG, "A2DP disconnected");
            if (s_conn_state_cb != NULL) {
                s_conn_state_cb(false);   /* link dropped: audio layer returns to speaker */
            }
            if (s_disabling) {
                /* The link is gone and Bluedroid has disarmed the media
                 * watchdog alarm. Defer the actual deinit to the Timer task:
                 * running esp_*_deinit() from inside this BTC callback would
                 * post to the BTC queue and deadlock. */
                xTimerPendFunctionCall(bluetooth_audio_teardown,
                                       NULL, 0, pdMS_TO_TICKS(10));
            }
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT: {
        bool started = (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
        if (started && s_pcm_ring != NULL) {
            /* Drop stale PCM from a previous session before streaming. */
            uint8_t *item;
            size_t sz;
            while ((item = xRingbufferReceiveUpTo(s_pcm_ring, &sz, 0,
                                                  BT_PCM_RING_BYTES)) != NULL) {
                vRingbufferReturnItem(s_pcm_ring, item);
            }
        }
        s_streaming = started;
        if (!started && s_cong_heal_pending) {
            /* Our own SUSPEND (congestion heal) completed: restart the stream
             * through the normal CHECK_SRC_RDY -> ACK -> START path. Guarded so
             * an unrelated STOP (user pause / link drop) is not overridden. */
            s_cong_heal_pending = false;
            if (s_connected && !s_disabling) {
                ESP_LOGI(TAG, "congestion heal: stream suspended, restarting");
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            }
        }
        ESP_LOGI(TAG, "A2DP audio %s", started ? "started" : "stopped");
        break;
    }
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
            param->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
        }
        break;
    default:
        break;
    }
}

/* Bluedroid's AVRCP Target answers EVERY passthrough command with "NOT
 * IMPLEMENTED" by default (BTA_AV_RC_PASS_RSP_CODE), which means the CT never
 * even delivers media keys to avrc_tg_cb(). Declare the keys we actually
 * handle right after TG init, otherwise PLAY/PAUSE/NEXT/PREV all look
 * "disconnected" from the application's point of view. */
static void avrc_tg_accept_media_keys(void)
{
    esp_avrc_psth_bit_mask_t cmd_set = {0};
    static const esp_avrc_pt_cmd_t keys[] = {
        ESP_AVRC_PT_CMD_PLAY,
        ESP_AVRC_PT_CMD_PAUSE,
        ESP_AVRC_PT_CMD_STOP,
        ESP_AVRC_PT_CMD_FORWARD,
        ESP_AVRC_PT_CMD_FAST_FORWARD,
        ESP_AVRC_PT_CMD_BACKWARD,
        ESP_AVRC_PT_CMD_REWIND,
    };
    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET,
                                         &cmd_set, keys[i]);
    }
    const esp_err_t err = esp_avrc_tg_set_psth_cmd_filter(
        ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &cmd_set);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "AVRC passthrough filter: %d media keys accepted",
                 (int)(sizeof(keys) / sizeof(keys[0])));
    }
    else {
        ESP_LOGE(TAG, "AVRC passthrough filter failed: %s",
                 esp_err_to_name(err));
    }
}

/* AVRCP Target callback: a connected CT (headset/speaker media keys) sends
 * passthrough commands and absolute volume here. Bluedroid auto-ACKs those, so
 * we only act on them. Only the PRESSED key-state is interesting (RELEASED is
 * the auto-repeat tail and is ignored). */
static void avrc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        ESP_LOGI(TAG, "AVRCP %sconnected",
                 param->conn_stat.connected ? "" : "dis");
        break;
    case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT:
        if (param->psth_cmd.key_state != ESP_AVRC_PT_CMD_STATE_PRESSED) {
            break;                              /* ignore key-release events */
        }
        if (s_avrc_cmd_cb != NULL) {
            switch ((esp_avrc_pt_cmd_t)param->psth_cmd.key_code) {
            case ESP_AVRC_PT_CMD_PLAY:
                s_avrc_cmd_cb(BT_AVRC_CMD_PLAY);
                break;
            case ESP_AVRC_PT_CMD_PAUSE:
                s_avrc_cmd_cb(BT_AVRC_CMD_PAUSE);
                break;
            case ESP_AVRC_PT_CMD_STOP:
                s_avrc_cmd_cb(BT_AVRC_CMD_STOP);
                break;
            case ESP_AVRC_PT_CMD_FORWARD:
            case ESP_AVRC_PT_CMD_FAST_FORWARD:
                s_avrc_cmd_cb(BT_AVRC_CMD_NEXT);
                break;
            case ESP_AVRC_PT_CMD_BACKWARD:
            case ESP_AVRC_PT_CMD_REWIND:
                s_avrc_cmd_cb(BT_AVRC_CMD_PREV);
                break;
            default:
                break;
            }
        }
        break;
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
        if (s_avrc_vol_cb != NULL) {
            s_avrc_vol_cb(param->set_abs_vol.volume);   /* 0..127 */
        }
        break;
    default:
        break;
    }
}

/* Push the local Bluetooth-route volume to the sink as an AVRCP absolute
 * volume command. `volume_pct` is the 0..100 % of the audio layer's BT slot;
 * it maps to the 0..127 AVRCP scale with rounding — the inverse of the
 * mapping the TG side applies to inbound commands, so a value round-trips
 * within one percent. Redundant sends (the same value twice, e.g. the
 * connect-time push racing the CT-connected event) are dropped via
 * s_sink_vol; the flag resets on disconnect so every new link is pushed. */
void bluetooth_audio_set_sink_volume(uint8_t volume_pct)
{
    if (volume_pct > 100) {
        volume_pct = 100;
    }
    uint8_t vol127 = (uint8_t)(((uint32_t)volume_pct * 127u + 50u) / 100u);
    if (!s_connected || !s_avrc_ct_conn) {
        /* No sink, or its AVRCP channel not up yet: the local gain is the
         * only volume control in this state — nothing to mirror. */
        return;
    }
    if (s_sink_vol_valid && s_sink_vol == vol127) {
        return;                         /* sink already at this level */
    }
    /* Throttle: a held volume key fires one push per repeat. Bound the AVRCP
     * command rate to one per ~200 ms; the local gain already tracks every
     * step, and the last value in the burst is the one that matters. The
     * first-ever push (s_vol_last_send_us == 0) is never throttled. */
    const int64_t now_us = esp_timer_get_time();
    if (s_vol_last_send_us != 0 &&
        (now_us - s_vol_last_send_us) < (int64_t)BT_VOL_THROTTLE_MS * 1000) {
        return;
    }
    s_vol_last_send_us = now_us;
    esp_err_t err = esp_avrc_ct_send_set_absolute_volume_cmd(s_avrc_tl, vol127);
    if (err != ESP_OK) {
        /* Typical for sinks without absolute-volume support: keep the local
         * gain authoritative and move on (do not spam the log per press). */
        ESP_LOGW(TAG, "set sink volume %u/127 failed: %s", vol127,
                 esp_err_to_name(err));
        return;
    }
    s_avrc_tl = (uint8_t)((s_avrc_tl + 1) & 0x0F);
    s_sink_vol_valid = true;
    s_sink_vol = vol127;
    /* DEBUG, not INFO: a volume ramp (hold acceleration) pushes once per key
     * repeat, and INFO flooded the console with a line per step. */
    ESP_LOGD(TAG, "sink volume -> %u%% (%u/127)", (unsigned)volume_pct, vol127);
}

/* AVRCP Controller callback: we hold the CT role only to mirror our own
 * volume to the sink. The CT channel is brought up by the stack together with
 * the A2DP link, so "connected" here is the signal to push the current
 * Bluetooth-route volume once (via s_sync_vol_cb). The absolute-volume
 * response carries the value the sink actually applied — a sink may quantise
 * it (e.g. 16 steps); we log it but keep our own percent as the UI truth. */
static void avrc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        s_avrc_ct_conn = param->conn_stat.connected;
        ESP_LOGI(TAG, "AVRCP CT %sconnected", s_avrc_ct_conn ? "" : "dis");
        if (s_avrc_ct_conn && s_connected && s_sync_vol_cb != NULL) {
            /* CT is up: the channel that carries absolute volume now works.
             * Defer the actual push by a short settle so the sink's AVRCP TG
             * is ready to accept it, then cancel the fallback. Running it from
             * a Timer callback (not this Bluedroid callback) also keeps the
             * BTC task free of the send. */
            uint8_t pct = s_sync_vol_cb();
            if (pct <= 100) {
                s_pending_vol_pct = pct;
                s_pending_vol = true;
            }
            if (s_vol_fallback_timer != NULL) {
                xTimerStop(s_vol_fallback_timer, 0);
            }
            if (s_vol_timer == NULL) {
                s_vol_timer = xTimerCreate(
                    "bt_vol", pdMS_TO_TICKS(BT_VOL_DELAY_MS),
                    pdFALSE, NULL, bt_vol_timer_cb);
            }
            if (s_vol_timer != NULL) {
                xTimerStart(s_vol_timer, 0);
            }
            else {
                /* Timer allocation failed: push now rather than never. */
                bt_push_pending_volume();
            }
        }
        break;
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT: {
        /* The value the sink ACTUALLY applied. A sink may quantise to fewer
         * steps than our 0..127; that is fine (the local percentage stays the
         * UI truth). A large mismatch means our push was rejected/ignored —
         * surface it at INFO (rare, not per-ramp noise). */
        uint8_t applied = param->set_volume_rsp.volume;
        ESP_LOGD(TAG, "sink applied volume %u/127 (sent %u/127)",
                 (unsigned)applied, (unsigned)s_sink_vol);
        if (s_sink_vol_valid && applied > s_sink_vol + 8) {
            ESP_LOGI(TAG, "sink volume %.1f%% below requested; check sink support",
                     (double)applied * 100.0 / 127.0);
        }
        break;
    }
    default:
        break;
    }
}

/* A2DP source data callback: the stack asks for `len` bytes of 44.1 kHz
 * stereo 16-bit PCM (SBC encoding happens inside Bluedroid). Pull from the
 * ring; pad with silence on underrun so the stream never stalls. */
static int32_t a2d_data_cb(uint8_t *buf, int32_t len)
{
    /* Consume a congestion-heal request here (BT task context). The IRAM log
     * hook that raised it cannot call FreeRTOS APIs, so the deferred media
     * control is dispatched from this safe context. */
    bt_check_congestion_heal();
    if (s_tx_stopped) {
        /* Teardown in progress: refuse to feed the encoder. Returning 0 lets
         * Bluedroid run its own silence-fill path, which is safe; feeding it
         * from our ring while the stack is half-freed is not. */
        return 0;
    }
    if (buf == NULL || len <= 0) {
        /* len == -1 asks us to flush any queued data. */
        if (len < 0 && s_pcm_ring != NULL) {
            uint8_t *item;
            size_t sz;
            while ((item = xRingbufferReceiveUpTo(s_pcm_ring, &sz, 0,
                                                  BT_PCM_RING_BYTES)) != NULL) {
                vRingbufferReturnItem(s_pcm_ring, item);
            }
        }
        return 0;
    }

    int32_t filled = 0;
    while (filled < len && s_pcm_ring != NULL) {
        size_t sz = 0;
        uint8_t *item = xRingbufferReceiveUpTo(s_pcm_ring, &sz, 0,
                                               (size_t)(len - filled));
        if (item == NULL) {
            break;                          /* ring empty */
        }
        memcpy(buf + filled, item, sz);
        vRingbufferReturnItem(s_pcm_ring, item);
        filled += (int32_t)sz;
    }
    if (filled < len) {
        memset(buf + filled, 0, (size_t)(len - filled));   /* silence pad */
    }
    return len;
}

void bluetooth_audio_init(void)
{
    /* At boot we only allocate the PCM ring (cheap, no BT controller needed).
     * The Bluetooth controller / Bluedroid stack / A2DP source are brought up
     * lazily by bluetooth_audio_enable() the first time the user opens the BLUETOOTH
     * page, so the device stays silent at boot instead of advertising an A2DP
     * source before anyone asks for Bluetooth. */
    s_ring_storage = heap_caps_malloc(BT_PCM_RING_BYTES, MALLOC_CAP_SPIRAM);
    if (s_ring_storage == NULL) {
        s_ring_storage = malloc(BT_PCM_RING_BYTES);
    }
    if (s_ring_storage != NULL) {
        s_pcm_ring = xRingbufferCreateStatic(BT_PCM_RING_BYTES,
                                             RINGBUF_TYPE_BYTEBUF,
                                             s_ring_storage, &s_ring_struct);
    }
    if (s_pcm_ring == NULL) {
        ESP_LOGE(TAG, "BT PCM ring alloc failed");
    }
    ESP_LOGI(TAG, "BT audio ring ready (stack deferred until BLUETOOTH page)");
}

/* Bring up the Bluetooth controller, Bluedroid stack and A2DP Source role.
 * Safe to call repeatedly (idempotent); the first call does the real work.
 * Call when the user opens the BLUETOOTH page, not at boot. */
/* Retry a profile init that can transiently fail with ESP_ERR_INVALID_STATE
 * while a prior bluetooth_audio_disable()'s asynchronous profile teardown is
 * still being processed by the BTC task. Used on re-enable (BT toggled off
 * then on) so the trailing deinit doesn't reject the fresh init. */
static esp_err_t bt_profile_init_retry(esp_err_t (*init_fn)(void))
{
    esp_err_t e = ESP_FAIL;
    for (int i = 0; i < 50; i++) {
        e = init_fn();
        if (e == ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return e;
}

void bluetooth_audio_enable(void)
{
    if (s_teardown_running) {
        /* A teardown is mid-flight (it runs in the Timer task). Starting the
         * controller/Bluedroid while the stack is being deinit'ed from
         * another task is not safe, so defer: the teardown re-runs this
         * enable once it has finished (either cancelling the deinit or
         * re-initialising after it). Do NOT clear s_disabling / s_tx_stopped
         * here — they stay frozen until the teardown resolves. */
        s_reenable_pending = true;
        return;
    }
    if (s_initialized) {
        /* Already up. Clear any teardown that bluetooth_audio_disable() deferred
         * while a link was dropping: the user flipped BT back ON before the
         * deferred teardown ran, so we keep the stack and just drop the link. */
        s_disabling = false;
        s_tx_stopped = false;
        return;
    }
    if (s_enabling) {
        /* A (re-)initialisation is already running on our behalf (the Timer
         * task re-enabling after a deferred teardown). Nothing to do: this
         * call will have succeeded when that one completes. */
        return;
    }
    s_enabling = true;
    s_disabling = false;

    esp_err_t err;

    /* Only BR/EDR (classic BT) is needed for A2DP; release BLE memory. */
    (void)esp_bt_controller_mem_release(ESP_BT_MODE_BLE);

    esp_bt_controller_config_t ctrl_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&ctrl_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BT controller init: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }
    err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BT controller enable: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }
    err = esp_bluedroid_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Bluedroid init: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }
    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Bluedroid enable: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }
    /* esp_bluedroid_enable() returns before the stack is actually up: the
     * ESP_BLUEDROID_STATUS_ENABLED state is set later by the BTC task. The
     * A2DP/AVRCP init and the SEP registration below all require that state,
     * so wait briefly for it — otherwise they return ESP_ERR_INVALID_STATE and
     * the SBC bitpool cap is silently never applied. */
    for (int i = 0; i < 200 &&
         esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
        ESP_LOGE(TAG, "Bluedroid did not reach ENABLED state");
        s_enabling = false;
        return;
    }

    esp_bt_gap_register_callback(gap_cb);
    esp_bt_gap_set_device_name("Xiaomao MP3");

    /* Declare NoInputNoOutput so every SSP negotiation with a phone/peer lands
     * on Just Works: pairing completes with zero user interaction, the way
     * headsets and speakers pair. We do have a screen, but a 6-digit numeric
     * comparison only buys MITM protection if the user actually checks the
     * code on BOTH devices — auto-confirming it (which a keypad-less sink must
     * do anyway) provides none, so the headless-audio model is the honest one.
     * The CFM_REQ / KEY_NOTIF handlers below remain as a defensive fallback for
     * non-conforming peers that force a numeric comparison anyway. */
    uint8_t io_cap = ESP_BT_IO_CAP_NONE;
    esp_err_t cap_err = esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE,
                                                      &io_cap, sizeof(io_cap));
    if (cap_err != ESP_OK) {
        ESP_LOGW(TAG, "set IO capability failed: %s", esp_err_to_name(cap_err));
    }

    /* Source dials out; stay non-discoverable and NON-CONNECTABLE when idle.
     * The connectable window is opened only for the duration of a user
     * dial-out (see bt_set_connectable / bt_conn_start) — see the comment on
     * bt_set_connectable for why inbound page scan must stay off. */
    esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

    /* Register the AVRCP Target role so a paired headset/speaker can drive
     * local playback and volume with its media keys. */
    esp_avrc_tg_register_callback(avrc_tg_cb);
    err = bt_profile_init_retry(esp_avrc_tg_init);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "AVRC TG init: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }
    avrc_tg_accept_media_keys();

    /* Register the AVRCP Controller role so we can mirror our own volume to
     * the sink (bluetooth_audio_set_sink_volume). The CT channel is brought
     * up by the stack together with the A2DP link — no explicit connect. */
    esp_avrc_ct_register_callback(avrc_ct_cb);
    err = bt_profile_init_retry(esp_avrc_ct_init);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "AVRC CT init: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }

    esp_a2d_register_callback(a2d_cb);
    esp_a2d_source_register_data_callback(a2d_data_cb);
    /* A fresh init normally returns ESP_OK at once. If Bluedroid is up (our
     * poll guarantees it) and init still returns ESP_ERR_INVALID_STATE, the
     * source is stuck in the "initialised" state from a previous session whose
     * teardown did not clear g_a2dp_on_init: esp_bluedroid_disable()'s internal
     * teardown leaves that flag set, and the esp_a2d_source_deinit() queued
     * after it was a no-op once Bluedroid was already down. Bluedroid is up
     * here, so force a clean deinit then re-init. */
    err = esp_a2d_source_init();
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "A2DP source still initialised; forcing deinit+reinit");
        esp_a2d_source_deinit();
        vTaskDelay(pdMS_TO_TICKS(50));
        err = bt_profile_init_retry(esp_a2d_source_init);
    } else if (err != ESP_OK) {
        err = bt_profile_init_retry(esp_a2d_source_init);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "A2DP source init: %s", esp_err_to_name(err));
        s_enabling = false;
        return;
    }
    /* Register the capped SBC SEP now that Bluedroid is up (the poll above
     * guarantees ESP_BLUEDROID_STATUS_ENABLED). Registering it before init, or
     * while the stack is still coming up, returns ESP_ERR_INVALID_STATE and
     * silently leaves the default bitpool-53 endpoint in place. Retry briefly
     * in case the BTC task is still flipping the state. */
    s_sbc_mcc.cie.sbc_info.max_bitpool = s_bitpool;
    for (int i = 0; i < 50; i++) {
        err = esp_a2d_source_register_stream_endpoint(0, &s_sbc_mcc);
        if (err == ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SBC bitpool cap not applied: %s", esp_err_to_name(err));
    }
    else {
        ESP_LOGI(TAG, "SBC stream capped at bitpool %d", (unsigned)s_bitpool);
    }

    s_initialized = true;
    s_enabling = false;
    ESP_LOGI(TAG, "A2DP source ready ('Xiaomao MP3')");
}

/* Perform the actual stack teardown and controller power-off. Runs in the
 * FreeRTOS Timer task (see a2d_cb). MUST only be entered when no A2DP link is
 * live: while streaming, Bluedroid arms a media watchdog alarm, and deinit()-ing
 * the source profile before that alarm fires (or is disarmed) makes it run into
 * freed control blocks —a NULL-deref crash in the BTC task. Re-checks
 * s_disabling so a concurrent bluetooth_audio_enable() can cancel a pending teardown
 * (the user flipped BT back ON before it ran). */
/* True while the stack has link-layer activity that makes a profile deinit
 * unsafe: a live A2DP link, an active inquiry, or a connect/pair attempt
 * still being resolved by the BTC task (dial-out in flight, SSP handshake
 * running, or authentication done but the A2DP connect not yet completed). */
static bool bt_link_busy(void)
{
    return s_connected
        || s_discovering
        || s_pair_state == BT_PAIR_CONNECTING
        || s_pair_state == BT_PAIR_PAIRING
        || s_pair_state == BT_PAIR_OK;
}

static void bluetooth_audio_teardown(void *param1, uint32_t param2)
{
    (void)param1;
    (void)param2;
    if (!s_disabling) {
        return;                             /* re-enabled: keep the stack up */
    }
    s_teardown_running = true;
    /* Freeze the PCM feed first: while the link is going away the stack may
     * still pull data, and feeding SBC during profile teardown can crash the
     * BTC task. */
    s_tx_stopped = true;
    if (s_connected) {
        esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        esp_a2d_source_disconnect(s_peer_bda);
    }
    /* Wait (bounded) for the link to drop AND any in-flight connect/pair
     * attempt or inquiry to resolve (see bt_link_busy). A single idle pass is
     * NOT enough to call esp_bluedroid_disable(): the discovery-stop and
     * disconnect events are posted while the commands that caused them
     * (inquiry_cancel, ACL disconnect, write_scan_enable) are still being
     * processed by the working thread, and disable() tears the hci layer
     * down —freeing commands_pending_response_lock— so a command still in
     * event_command_ready then asserts on the freed mutex (queue.c:1709).
     * Require several consecutive idle polls as a drain window instead.
     * Re-check s_disabling afterwards so a concurrent bluetooth_audio_enable()
     * can cancel the teardown even mid-wait. */
    int waited = 0;
    int quiet = 0;
    while (waited < BT_TD_MAX_RECHECK && quiet < BT_TD_QUIET_PASSES
           && !s_reenable_pending) {
        vTaskDelay(pdMS_TO_TICKS(BT_TD_RECHECK_MS));
        waited++;
        quiet = bt_link_busy() ? 0 : quiet + 1;
    }
    if (!s_disabling || s_reenable_pending) {
        /* Re-enabled while we were waiting: keep the stack up and undo the
         * flags the deferred bluetooth_audio_enable() set. (The disconnect issued
         * above, if any, completes on its own — same as the pre-teardown
         * cancellation path.) */
        s_teardown_running = false;
        s_disabling = false;
        s_tx_stopped = false;
        s_reenable_pending = false;
        ESP_LOGI(TAG, "BT teardown cancelled: stack kept up");
        return;
    }
    if (bt_link_busy()) {
        /* Link never dropped (e.g. the disconnect request was swallowed in
         * the A2DP OPENING state, so no disconnect event will ever come).
         * Deinit'ing the profiles while the SDP/L2CAP session is still alive
         * frees the A2D discovery DB that a2d_cb.find.p_db points at; the
         * late L2CAP disc cfm then runs a2d_sdp_cback() on freed memory
         * (LoadProhibited in SDP_FindServiceInDb). NEVER force the teardown
         * here: a half-disabled stack is recoverable, a crash is not. Keep
         * the stack up and re-arm — the teardown retries until the link
         * really drops (or the user flips BT back ON, which cancels it). */
        ESP_LOGE(TAG, "link still busy after %d ms of teardown polling, "
                      "deferring teardown", waited * BT_TD_RECHECK_MS);
        s_teardown_running = false;
        xTimerPendFunctionCall(bluetooth_audio_teardown, NULL, 0,
                               pdMS_TO_TICKS(BT_TD_RETRY_MS));
        return;
    }
    /* From here on the teardown is no longer cancellable: publish the stack
     * as down FIRST so a concurrent bluetooth_audio_enable() can never take the
     * "already up" shortcut into a half-destroyed stack — it defers via
     * s_reenable_pending and is re-initialised at the end of this function. */
    /* Disable Bluedroid FIRST and require success. esp_bluedroid_disable()
     * only returns ESP_OK once every ACL link —and with it any in-flight
     * SDP/L2CAP session— is down (it polls links for up to ~5 s), and BTA
     * tears the profiles down itself in the correct order as part of it.
     * The old order (profile deinit first, then disable, return ignored)
     * freed the A2D discovery DB while the SDP session was still alive and
     * bluedroid stayed half-up; the late L2CAP disc cfm then ran
     * a2d_sdp_cback() on the freed DB (SDP_FindServiceInDb crash). If the
     * disable fails, nothing has been torn down yet — just defer and retry. */
    s_initialized = false;
    esp_err_t err = esp_bluedroid_disable();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_disable failed: %s, deferring teardown",
                 esp_err_to_name(err));
        s_teardown_running = false;
        xTimerPendFunctionCall(bluetooth_audio_teardown, NULL, 0,
                               pdMS_TO_TICKS(BT_TD_RETRY_MS));
        return;
    }
    /* esp_bluedroid_disable() returns once BTA reports the stack disabled, but
     * the disable sequence issues its final HCI commands (write_scan_enable,
     * inquiry_cancel, ...) right up to that point, and esp_bluedroid_deinit()
     * below triggers hci_shut_down(). If those commands are still awaiting a
     * response, the hci-layer teardown frees the command mutex under the
     * working thread and it asserts on the freed mutex (queue.c:1709). Give
     * the controller time to answer everything before tearing the hci layer
     * down (>= BTA_DISABLE_DELAY, the 200 ms the stack itself waits). */
    vTaskDelay(pdMS_TO_TICKS(BT_TD_DISABLE_DRAIN_MS));
    /* Links are down: the profile deinits are safe now (BTA already tore the
     * profiles down inside esp_bluedroid_disable, so these mostly no-op —
     * the AVRCP-before-A2DP ordering is handled by the stack itself). */
    esp_avrc_tg_deinit();
    esp_avrc_ct_deinit();
    esp_a2d_source_deinit();
    esp_bluedroid_deinit();
    esp_bt_controller_disable();
    esp_bt_controller_deinit();

    /* Reset all state so the next bluetooth_audio_enable() starts from scratch. */
    s_connected   = false;
    s_streaming   = false;
    s_enabled     = false;
    s_discovering = false;
    s_dev_count   = 0;
    s_dev_version++;                        /* list reset: UI must re-read */
    s_pair_state  = BT_PAIR_IDLE;
    s_disabling   = false;
    s_tx_stopped  = false;
    s_conn_auto   = false;
    s_conn_retries = 0;
    s_ever_connected = false;
    s_user_dialing = false;
    s_avrc_ct_conn = false;
    s_sink_vol_valid = false;
    if (s_conn_timer != NULL) {
        xTimerStop(s_conn_timer, 0);
    }
    if (s_media_start_timer != NULL) {
        xTimerStop(s_media_start_timer, 0);
    }
    s_pending_vol = false;
    s_vol_last_send_us = 0;
    s_cong_count = 0;
    s_cong_heal_req = false;
    s_cong_heal_pending = false;
    s_cong_last_heal_us = 0;
    if (s_vol_timer != NULL) {
        xTimerStop(s_vol_timer, 0);
    }
    if (s_vol_fallback_timer != NULL) {
        xTimerStop(s_vol_fallback_timer, 0);
    }
    s_peer_name[0] = '\0';

    ESP_LOGI(TAG, "BT audio disabled, controller powered off");

    s_teardown_running = false;
    if (s_reenable_pending) {
        /* The user flipped BT back ON while we were tearing down: bring the
         * stack back up right here (Timer-task context, safe — this is the
         * same call path the UI uses). */
        s_reenable_pending = false;
        ESP_LOGI(TAG, "re-enabling Bluetooth after deferred teardown");
        bluetooth_audio_enable();
    }
}

/* Tear the stack down and power off the controller —the reverse of
 * bluetooth_audio_enable(). Idempotent: returns immediately if already down or a
 * teardown is already pending. The real work is deferred to the disconnect
 * event when a link is live (see bluetooth_audio_teardown for why). */
void bluetooth_audio_disable(void)
{
    if (!s_initialized || s_disabling) {
        return;
    }

    if (s_connected || s_discovering || s_pair_state != BT_PAIR_IDLE) {
        /* A live (or in-flight) link: stop the media stream and kick a
         * disconnect, then defer the teardown to the Timer task —it re-checks
         * the link and, if it is still busy when the budget runs out, keeps
         * re-arming itself (see bluetooth_audio_teardown) instead of relying
         * on the disconnect-complete event alone. The second pending call is
         * the safety net: if that event is lost, the teardown still runs
         * after BT_TD_SAFETY_MS and polls for the link to drop. Deinit'ing
         * while a session is still alive is what crashes, so the teardown
         * NEVER proceeds on a live link. Doing any of this inline here is
         * what crashes. */
        s_disabling = true;
        s_tx_stopped = true;
        s_conn_auto = false;             /* no auto-retry while tearing down */
        if (s_conn_timer != NULL) {
            xTimerStop(s_conn_timer, 0);
        }
        if (s_media_start_timer != NULL) {
            xTimerStop(s_media_start_timer, 0);   /* no media start on a dying link */
        }
        s_pending_vol = false;
        s_cong_count = 0;
        s_cong_heal_req = false;
        s_cong_heal_pending = false;
        s_cong_last_heal_us = 0;
        if (s_vol_timer != NULL) {
            xTimerStop(s_vol_timer, 0);
        }
        if (s_vol_fallback_timer != NULL) {
            xTimerStop(s_vol_fallback_timer, 0);
        }
        if (s_discovering) {
            esp_bt_gap_cancel_discovery();   /* radio can't scan and drop */
        }
        if (s_streaming) {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        }
        esp_a2d_source_disconnect(s_peer_bda);
        xTimerPendFunctionCall(bluetooth_audio_teardown, NULL, 0, 0);
        xTimerPendFunctionCall(bluetooth_audio_teardown, NULL, 0,
                               pdMS_TO_TICKS(BT_TD_SAFETY_MS));
        ESP_LOGI(TAG, "BT disable pending disconnect");
        return;
    }

    /* No active link: the alarm is not armed, so teardown inline (UI task
     * context, safe) is fine. Set s_disabling first so the re-check passes. */
    s_disabling = true;
    bluetooth_audio_teardown(NULL, 0);
}

void bluetooth_audio_set_enabled(bool enabled)
{
    s_enabled = enabled;
    if (!enabled) {
        /* BT output turned off: stop any in-flight auto-retry and the pending
         * media-start settle delay. */
        s_conn_auto = false;
        if (s_conn_timer != NULL) {
            xTimerStop(s_conn_timer, 0);
        }
        if (s_media_start_timer != NULL) {
            xTimerStop(s_media_start_timer, 0);
        }
        s_pending_vol = false;
        s_cong_count = 0;
        s_cong_heal_req = false;
        s_cong_heal_pending = false;
        s_cong_last_heal_us = 0;
        if (s_vol_timer != NULL) {
            xTimerStop(s_vol_timer, 0);
        }
        if (s_vol_fallback_timer != NULL) {
            xTimerStop(s_vol_fallback_timer, 0);
        }
        if (s_connected) {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
            esp_a2d_source_disconnect(s_peer_bda);
        }
    }
}

void bluetooth_audio_scan_start(void)
{
    /* Never scan while linked: inquiry steals RF bandwidth from the A2DP
     * stream and makes playback stutter. */
    if (!s_initialized || s_disabling || s_discovering || s_connected) {
        return;
    }
    s_dev_count = 0;                        /* fresh list per scan */
    s_dev_version++;                        /* force the UI to clear its cache */
    esp_err_t err = esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY,
                                               BT_INQ_LEN, 0);
    if (err == ESP_OK) {
        s_discovering = true;
        ESP_LOGI(TAG, "scanning for Bluetooth audio sinks...");
    }
    else {
        ESP_LOGW(TAG, "start discovery failed: %s", esp_err_to_name(err));
    }
}

bool bluetooth_audio_is_scanning(void)
{
    return s_discovering;
}

int bluetooth_audio_device_count(void)
{
    return s_dev_count;
}

uint32_t bluetooth_audio_device_version(void)
{
    return s_dev_version;
}

const char *bluetooth_audio_device_name(int index)
{
    static char fallback[18];
    if (index < 0 || index >= s_dev_count) {
        return "";
    }
    if (s_devs[index].name[0] != '\0') {
        return s_devs[index].name;
    }
    /* Nameless device: show its address instead. */
    snprintf(fallback, sizeof(fallback), "%02X:%02X:%02X:%02X:%02X:%02X",
             s_devs[index].bda[0], s_devs[index].bda[1], s_devs[index].bda[2],
             s_devs[index].bda[3], s_devs[index].bda[4], s_devs[index].bda[5]);
    return fallback;
}

/* (Re)issue the A2DP dial-out to s_peer_bda. Returns false only if the stack
 * could not queue the request; the async result arrives via a2d_cb. Callers
 * must be single-flight —do not call while BT_PAIR_CONNECTING. */
static bool bt_conn_start(void)
{
    s_pair_state = BT_PAIR_CONNECTING;
    s_user_dialing = true;              /* mark this link as user-initiated */
    /* Open the connectable window for this dial-out only (see
     * bt_set_connectable). */
    bt_set_connectable(true);
    esp_err_t err = esp_a2d_source_connect(s_peer_bda);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "connect failed: %s", esp_err_to_name(err));
        s_pair_state = BT_PAIR_FAIL;
        bt_set_connectable(false);      /* dial-out never started: close again */
        return false;
    }
    ESP_LOGI(TAG, "connecting to '%s'...", s_peer_name);
    return true;
}

/* FreeRTOS timer callback: re-dial the last peer after a failed attempt,
 * bounded by BT_CONNECT_MAX_RETRY. Runs off the BTC task, so esp_a2d_*
 * calls here are safe. */
static void bt_conn_retry_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_conn_auto || s_connected || s_disabling || !s_initialized) {
        return;                             /* linked, disabled, or gone */
    }
    if (s_conn_retries >= BT_CONNECT_MAX_RETRY) {
        s_conn_auto = false;
        s_pair_state = BT_PAIR_FAIL;        /* hand back to UI "A重试" */
        return;
    }
    if (s_pair_state == BT_PAIR_CONNECTING) {
        /* Previous dial-out still in flight (e.g. stuck in Page Timeout).
         * Don't keep piling on timers: kick a disconnect to force the link
         * back to a terminal state, then re-dial after the backoff. The
         * disconnect is idempotent against an already-dead link. Count this
         * as a failed attempt: the DISCONNECTED event re-arms the timer with
         * the state stuck at CONNECTING, so without counting here a peer
         * that never resolves would retry forever. */
        s_conn_retries++;
        esp_a2d_source_disconnect(s_peer_bda);
        xTimerStart(s_conn_timer, 0);
        return;
    }
    s_conn_retries++;
    ESP_LOGI(TAG, "retrying connect (%d/%d)...",
             s_conn_retries, BT_CONNECT_MAX_RETRY);
    bt_conn_start();
}

bool bluetooth_audio_connect_index(int index)
{
    if (!s_initialized || s_disabling || index < 0 || index >= s_dev_count) {
        return false;
    }
    /* Re-entrancy / single-flight guard. An in-flight dial-out (or the
     * auto-retry timer) already owns the link — don't spawn a second
     * overlapping attempt, which is exactly what makes the "remote features
     * unknown" failure repeat. */
    if (s_pair_state == BT_PAIR_CONNECTING) {
        return true;                        /* dial-out in progress: ignore */
    }
    if (s_connected) {
        if (memcmp(s_devs[index].bda, s_peer_bda, sizeof(esp_bd_addr_t)) == 0) {
            return true;                    /* already linked to this peer */
        }
        /* Switching to a different peer: cancel any pending retry and tear
         * down the current link first, so we never leave two half-open links
         * fighting for the radio. */
        s_conn_auto = false;
        if (s_conn_timer != NULL) {
            xTimerStop(s_conn_timer, 0);
        }
        esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        esp_a2d_source_disconnect(s_peer_bda);
        s_connected = false;
        s_ever_connected = false;
        s_pair_state = BT_PAIR_IDLE;
    }
    if (s_discovering) {
        esp_bt_gap_cancel_discovery();      /* radio can't scan and dial */
    }
    memcpy(s_peer_bda, s_devs[index].bda, sizeof(esp_bd_addr_t));
    snprintf(s_peer_name, sizeof(s_peer_name), "%s", bluetooth_audio_device_name(index));
    s_enabled = true;                       /* connecting implies BT output on */
    s_conn_auto = true;                     /* keep auto-retrying until linked */
    s_conn_retries = 0;
    s_ever_connected = false;                /* fresh dial-out session */
    if (s_conn_timer == NULL) {
        s_conn_timer = xTimerCreate("bt_conn",
                                    pdMS_TO_TICKS(BT_CONNECT_RETRY_MS),
                                    pdFALSE, NULL, bt_conn_retry_cb);
    }
    return bt_conn_start();
}

void bluetooth_audio_disconnect(void)
{
    /* User-initiated drop: cancel any pending auto-retry. */
    s_conn_auto = false;
    if (s_conn_timer != NULL) {
        xTimerStop(s_conn_timer, 0);
    }
    if (s_connected) {
        esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        esp_a2d_source_disconnect(s_peer_bda);
    }
}

/* Auto-retry progress for the in-flight dial-out, surfaced to the UI so it can
 * show "retrying k/max". Both are 0 when idle / Bluetooth disabled. */
uint8_t bluetooth_audio_retry_count(void)
{
    return s_conn_retries;
}

uint8_t bluetooth_audio_retry_max(void)
{
    return BT_CONNECT_MAX_RETRY;
}

const char *bluetooth_audio_peer_name(void)
{
    return s_peer_name;
}

/* Bounded back-pressure send into the BT ring. The A2DP data callback
 * drains at exactly real time, which paces the decode task. Returns false
 * if the ring stays full for ~2 s while streaming — the sink is then
 * stalled (RF drop / wedged controller), and the decode task must not be
 * allowed to block on it forever: a permanent block would wedge the whole
 * player (the stall watchdog can stop playback but cannot un-stick a task
 * stuck in a kernel call). A normal stop/park bail-out is NOT an error. */
static bool bt_ring_send(const void *data, size_t bytes)
{
    int waits = 0;
    while (xRingbufferSend(s_pcm_ring, data, bytes,
                           pdMS_TO_TICKS(50)) != pdPASS) {
        if (!s_streaming || !s_enabled || s_tx_stopped) {
            return true;   /* normal stop/park: just drop the frame */
        }
        if (++waits >= BT_SEND_MAX_WAITS) {
            ESP_LOGE(TAG, "BT PCM ring full (%d x 50 ms): sink stalled",
                     waits);
            return false;
        }
    }
    return true;
}

void bluetooth_audio_set_sample_rate(uint32_t rate_hz)
{
    if (rate_hz == 0 || rate_hz == s_in_rate) {
        return;
    }
    s_in_rate = rate_hz;
    s_rs_step = (uint32_t)(((uint64_t)rate_hz << 16) / BT_STREAM_RATE);
    s_rs_phase = 0;
    s_rs_last_l = s_rs_last_r = 0;
    ESP_LOGI(TAG, "BT resampler: %u -> %u Hz (step Q16=%u)",
             (unsigned)rate_hz, BT_STREAM_RATE, (unsigned)s_rs_step);
}

/* Feed one decoded PCM chunk into the BT pipeline (resampled to the SBC
 * stream rate). Returns false if the sink stalled (ring full for ~2 s) and
 * the chunk was abandoned; the caller reports the pipeline error instead of
 * faking normal playback. */
bool bluetooth_audio_write_pcm(const int16_t *stereo_frames, size_t frames)
{
    if (!s_enabled || !s_streaming || s_pcm_ring == NULL || frames == 0) {
        return true;
    }

    /* Track already at the SBC stream rate: pass through untouched. */
    if (s_in_rate == BT_STREAM_RATE) {
        return bt_ring_send(stereo_frames, frames * 4);
    }

    /* Resample to 44.1 kHz with linear interpolation. Virtual input index 0
     * is the previous call's last frame, indices 1..frames map to this
     * buffer, so the output is continuous across calls. Output is staged in
     * a small chunk buffer and flushed with back-pressure. */
    int16_t out[256 * 2];
    size_t out_n = 0;
    while ((s_rs_phase >> 16) < (uint32_t)frames) {
        uint32_t idx = s_rs_phase >> 16;
        int32_t frac = (int32_t)(s_rs_phase & 0xFFFF);
        int32_t al = (idx == 0) ? s_rs_last_l : stereo_frames[2 * (idx - 1)];
        int32_t ar = (idx == 0) ? s_rs_last_r : stereo_frames[2 * (idx - 1) + 1];
        int32_t bl = stereo_frames[2 * idx];
        int32_t br = stereo_frames[2 * idx + 1];
        out[2 * out_n]     = (int16_t)(al + (((bl - al) * frac) >> 16));
        out[2 * out_n + 1] = (int16_t)(ar + (((br - ar) * frac) >> 16));
        if (++out_n == 256) {
            if (!bt_ring_send(out, sizeof(out))) {
                return false;   /* sink stalled: abandon the rest of the chunk */
            }
            out_n = 0;
        }
        s_rs_phase += s_rs_step;
    }
    if (out_n > 0 && !bt_ring_send(out, out_n * 4)) {
        return false;
    }
    s_rs_phase -= (uint32_t)frames << 16;   /* carry fraction to next call */
    s_rs_last_l = stereo_frames[2 * (frames - 1)];
    s_rs_last_r = stereo_frames[2 * (frames - 1) + 1];
    return true;
}

/* Drop all PCM still queued in the A2DP ring (the previous pass's tail, up
 * to ~740 ms) so the next write starts from silence. Called by the player
 * at a repeat-one seam before the inter-pass pause; drains exactly like the
 * established sites above and is safe against a concurrent A2DP data
 * callback (ringbuffer receive hands out distinct items). */
void bluetooth_audio_flush_pcm_ring(void)
{
    if (s_pcm_ring == NULL) {
        return;
    }
    uint8_t *item;
    size_t sz;
    while ((item = xRingbufferReceiveUpTo(s_pcm_ring, &sz, 0,
                                          BT_PCM_RING_BYTES)) != NULL) {
        vRingbufferReturnItem(s_pcm_ring, item);
    }
}

/* --- SBC bitpool cap (runtime, set from the settings page) --------------
 * Clamped to the legal SBC bitpool range [2, 64]. The value is stored and
 * applied when the A2DP SEP is (re-)registered at stack bring-up, which is
 * before esp_a2d_source_init(): so it takes effect on the NEXT Bluetooth
 * connection. A live stream keeps its current bitpool until the sink
 * reconnects — the SEP cannot be re-registered once the stack is initialised
 * (that returns ESP_ERR_INVALID_STATE). */
void bluetooth_audio_set_bitpool(uint8_t bitpool)
{
    if (bitpool < 2) {
        bitpool = 2;
    } else if (bitpool > 64) {
        bitpool = 64;
    }
    s_bitpool = bitpool;
    ESP_LOGI(TAG, "SBC bitpool cap set to %u (applied on next BT connect)",
             (unsigned)s_bitpool);
}

uint8_t bluetooth_audio_get_bitpool(void)
{
    return s_bitpool;
}

#else /* Bluetooth / A2DP not compiled in */

void bluetooth_audio_init(void)
{
    ESP_LOGW(TAG, "Bluetooth/A2DP not enabled in build (see sdkconfig)");
}

void bluetooth_audio_enable(void)
{
    /* No Bluetooth in this build: nothing to bring up. */
}

void bluetooth_audio_disable(void)
{
    /* No Bluetooth in this build: nothing to tear down. */
}

void bluetooth_audio_set_enabled(bool enabled)
{
    (void)enabled;                          /* stays off without BT support */
}

void bluetooth_audio_write_pcm(const int16_t *stereo_frames, size_t frames)
{
    (void)stereo_frames;
    (void)frames;
}

void bluetooth_audio_set_sink_volume(uint8_t volume_pct)
{
    (void)volume_pct;                     /* no sink to mirror to */
}

void bluetooth_audio_note_congestion(void)
{
    /* No Bluetooth in this build: nothing to heal. */
}

void bluetooth_audio_set_sample_rate(uint32_t rate_hz)
{
    (void)rate_hz;
}

void bluetooth_audio_flush_pcm_ring(void)
{
    /* No Bluetooth in this build: nothing to flush. */
}

void bluetooth_audio_scan_start(void)
{
}

bool bluetooth_audio_is_scanning(void)
{
    return false;
}

int bluetooth_audio_device_count(void)
{
    return 0;
}

uint32_t bluetooth_audio_device_version(void)
{
    return 0;
}

const char *bluetooth_audio_device_name(int index)
{
    (void)index;
    return "";
}

bool bluetooth_audio_connect_index(int index)
{
    (void)index;
    return false;
}

void bluetooth_audio_disconnect(void)
{
}

uint8_t bluetooth_audio_retry_count(void)
{
    return 0;
}

uint8_t bluetooth_audio_retry_max(void)
{
    return 0;
}

const char *bluetooth_audio_peer_name(void)
{
    return "";
}

/* SBC bitpool cap: inert when Bluetooth/A2DP is not compiled in. */
void bluetooth_audio_set_bitpool(uint8_t bitpool)
{
    (void)bitpool;
}

uint8_t bluetooth_audio_get_bitpool(void)
{
    return BT_SBC_MAX_BITPOOL;
}

#endif /* CONFIG_BT_ENABLED && CONFIG_BT_A2DP_ENABLE */

/* AVRCP handler registration. Lives outside the #if because it only stores the
 * callback pointers (defined above); the callbacks fire only when Bluetooth is
 * actually up, so no stub is needed for the no-BT build. */
void bluetooth_audio_set_avrc_cmd_cb(bt_avrc_cmd_cb_t cb)
{
    s_avrc_cmd_cb = cb;
}

void bluetooth_audio_set_avrc_volume_cb(bt_avrc_volume_cb_t cb)
{
    s_avrc_vol_cb = cb;
}

void bluetooth_audio_set_avrc_sync_vol_cb(bt_avrc_sync_vol_cb_t cb)
{
    s_sync_vol_cb = cb;
}

void bluetooth_audio_set_conn_state_cb(bt_conn_state_cb_t cb)
{
    s_conn_state_cb = cb;
}

bt_pair_state_t bluetooth_audio_pair_state(void)
{
    return s_pair_state;
}

uint32_t bluetooth_audio_passkey(void)
{
    return s_passkey;
}

bool bluetooth_audio_is_enabled(void)
{
    return s_enabled;
}

bool bluetooth_audio_is_connected(void)
{
    return s_connected;
}
