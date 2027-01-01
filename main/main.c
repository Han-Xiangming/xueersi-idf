/*
 * Xiaomiao ESP32-WROVER-B LVGL 9.5 hardware pager.
 *
 * Application layer: boot the hardware drivers, create the LVGL display
 * and UI, then run the LVGL service loop. All peripheral logic lives in
 * the hardware/ drivers and all UI logic lives in app/ui; this file only wires
 * them together.
 */

#include <unistd.h>
#include <string.h>
#include <sys/param.h>

#include "board_config.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "buttons.h"
#include "audio.h"
#include "battery.h"
#include "bluetooth_audio.h"
#include "lcd.h"
#include "sd.h"
#include "lvgl.h"
#include "ui.h"
#include "player.h"
#include "ebook.h"
#include "ebook_progress.h"
#include "rtc_wdt.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_debug_helpers.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "hal/uart_ll.h"

/* LVGL UI refresh cadence in the main loop (milliseconds). */
#define UI_REFRESH_PERIOD_MS        16
/* SD hotplug probe / mount-retry cadence (milliseconds). */
#define SD_HOTPLUG_POLL_MS          1000

static const char *TAG = "xiaomiao_dash";

/* AVRCP NEXT/PREV are delivered on the Bluedroid task. Queue them to the
 * LVGL task instead of calling player_next/prev() there: the player's index
 * bookkeeping is written by the UI/decode tasks, and this keeps all manual
 * navigation in one execution context (the existing list cursor auto-follow
 * in ui_pages_player.c then works without extra synchronisation). */
#define AVRC_NAV_QUEUE_LEN 4
static QueueHandle_t s_avrc_nav_q;
/* Low-battery callback fires on the battery timer task; defer the actual
 * stop/flash-commit work to the LVGL task, which owns UI and settings. */
static volatile bool s_battery_low_pending;
/* One-shot "audio needs a restart" toast after the I2S link degrades (L3). */
static bool s_audio_degraded_toasted;

/* --- Non-blocking console log sink + diagnostic commands ----------------
 * music_nano/console.c pattern: the vprintf hook only formats a line and
 * posts it to a queue; a dedicated low-priority console task is the sole
 * writer to UART0's TX FIFO. No cross-core spinlock (the old s_log_tx_mux
 * disabled interrupts on whichever core happened to log), and a wedged UART
 * can never hold up a producer task — the queue simply fills and drops lines.
 * ERROR lines and pre-scheduler logs bypass the queue so fault diagnostics
 * survive a log flood. The console task also parses UART0 RX commands
 * (help / stats / backtrace / reset-reason). */
#define XM_LOG_BUF      512
#define XM_LOG_QUEUE    24
#define XM_TX_SPIN_MAX  2000   /* bounded spin per byte on a wedged TX FIFO */
#define XM_CMD_BUF      64

typedef struct {
    uint16_t len;
    char buf[XM_LOG_BUF];
} xm_log_line_t;

static QueueHandle_t s_log_q;
static bool s_uart_rx_ready;
static const char *reset_reason_name(esp_reset_reason_t r);

/* Direct LL FIFO write: sole caller is the console task (or the vprintf hook
 * on the ERROR / pre-scheduler path), so no lock is needed. */
static int IRAM_ATTR xm_console_write_direct(const char *buf, int n)
{
    uart_dev_t *hw = UART_LL_GET_HW(UART_NUM_0);
    for (int i = 0; i < n; i++) {
        int spins = 0;
        while (uart_ll_get_txfifo_len(hw) == 0) {
            if (++spins >= XM_TX_SPIN_MAX) {
                return i;   /* TX wedged: drop the rest of the line */
            }
        }
        uart_ll_write_txfifo(hw, (const uint8_t *)&buf[i], 1);
    }
    return n;
}

static int IRAM_ATTR xm_console_vprintf(const char *fmt, va_list ap)
{
    /* Stack-local, not static: esp_log_set_vprintf() is called from LVGL,
     * decode, BT and scan tasks concurrently. */
    char buf[XM_LOG_BUF];
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n < 0) {
        return 0;
    }
    /* Bluedroid floods "l2cab is_cong_cback_context" errors while an A2DP
     * L2CAP channel is congested. Feed a counter to the BT module so it can
     * self-heal (SUSPEND->START) after a sustained burst; the counter call is
     * IRAM-safe and only bumps volatile state. */
    if (strstr(buf, "is_cong_cback_context") != NULL) {
        bluetooth_audio_note_congestion();
    }
    if (n > (int)sizeof(buf) - 1) {
        n = (int)sizeof(buf) - 1;
    }
    if (n <= 0) {
        return 0;
    }
    /* Critical diagnostics bypass the queue so a log flood cannot erase the
     * very evidence needed to diagnose the freeze. These lines are low-rate. */
    const bool critical =
        (buf[0] == 'E') ||
        (strstr(buf, "[BOOT]") != NULL) ||
        (strstr(buf, "[WATCHDOG]") != NULL) ||
        (strstr(buf, "[BATT]") != NULL) ||
        (strstr(buf, "[STATS]") != NULL) ||
        (strstr(buf, "[CONSOLE]") != NULL);
    if (s_log_q == NULL ||
        xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED ||
        critical) {
        return xm_console_write_direct(buf, n);
    }
    xm_log_line_t line;
    line.len = (uint16_t)n;
    memcpy(line.buf, buf, (size_t)n);
    if (xPortInIsrContext()) {
        BaseType_t woke = pdFALSE;
        const BaseType_t ok = xQueueSendFromISR(s_log_q, &line, &woke);
        if (woke) {
            portYIELD_FROM_ISR();
        }
        return (ok == pdTRUE) ? n : 0;
    }
    return (xQueueSend(s_log_q, &line, 0) == pdTRUE) ? n : 0;
}

/* --- Last-resort RTC watchdog -------------------------------------------
 * The task WDT and the interrupt WDT both need the CPU to actually run
 * interrupt handlers, so a total CPU freeze — a PSRAM bus stall while the
 * flash cache is disabled during a concurrent flash write, or an SDSPI
 * hardware hang — leaves the device dead until a manual power cycle (the
 * user-visible "logs stop, only reboot recovers" crash). The RTC watchdog
 * runs on its own RTC clock, independent of the CPU and its interrupts:
 * when fed stops for RTC_WDT_TIMEOUT_MS, it resets the system on its own.
 * A pure hardware reset cannot capture the CPUs' PCs, so app_main prints
 * esp_reset_reason() and player_init prints the pre-reset player snapshot
 * kept in RTC_NOINIT memory; together they identify a silent freeze. The
 * player watchdog task feeds it every 2 s in every healthy state, so
 * nothing normal can trip it. */
#define RTC_WDT_TIMEOUT_MS 30000

static void rtc_wdt_arm(void)
{
    rtc_wdt_protect_off();
    rtc_wdt_disable();
    rtc_wdt_set_length_of_reset_signal(RTC_WDT_SYS_RESET_SIG,
                                       RTC_WDT_LENGTH_3_2us);
    rtc_wdt_set_stage(RTC_WDT_STAGE0, RTC_WDT_STAGE_ACTION_RESET_SYSTEM);
    rtc_wdt_set_time(RTC_WDT_STAGE0, RTC_WDT_TIMEOUT_MS);
    rtc_wdt_enable();
    rtc_wdt_protect_on();
    ESP_LOGI(TAG, "RTC WDT armed (%u s system-reset backstop)",
             (unsigned)(RTC_WDT_TIMEOUT_MS / 1000));
}

/* Remote AVRCP command from a paired headset/speaker drives local playback. */
static void xiaomiao_avrc_cmd(bt_avrc_cmd_t cmd)
{
    switch (cmd) {
    case BT_AVRC_CMD_PLAY:
        if (player_state() == PLAYER_PAUSED) {
            player_toggle();                   /* resume a paused track */
        }
        break;
    case BT_AVRC_CMD_PAUSE:
        if (player_state() == PLAYER_PLAYING) {
            player_toggle();                   /* pause a playing track */
        }
        break;
    case BT_AVRC_CMD_STOP:
        player_stop();
        break;
    case BT_AVRC_CMD_NEXT:
    case BT_AVRC_CMD_PREV: {
        const int8_t dir = (cmd == BT_AVRC_CMD_NEXT) ? 1 : -1;
        if (s_avrc_nav_q == NULL) {
            ESP_LOGE(TAG, "AVRCP nav queue is NULL");
            break;
        }
        if (xQueueSend(s_avrc_nav_q, &dir, 0) != pdTRUE) {
            ESP_LOGW(TAG, "AVRCP %s dropped (nav queue full)",
                     dir > 0 ? "NEXT" : "PREV");
        }
        break;
    }
    }
}

/* Remote absolute volume (0..127, AVRCP full scale). Mapped to equal dB
 * steps inside the audio layer (see hw_audio_set_avrc_volume). */
static void xiaomiao_avrc_volume(uint8_t volume_0_127)
{
    hw_audio_set_avrc_volume(volume_0_127);
}

/* Local volume change on the Bluetooth route: the BT route runs the whole
 * 40 dB taper locally, so the sink is pinned at full absolute volume
 * (100% -> 127/127) instead of mirroring the knob percent. A mirrored low
 * percentage landed in the sink's near-mute zone (percent -> 0..127 is
 * linear, the sink's response is not), making the bottom of the knob jump
 * between 4-5 dB steps and go silent under ~5 %. Pushing a constant is
 * deduplicated by the Bluetooth layer (one push per link). */
static void xiaomiao_bt_volume_changed(uint8_t volume_pct)
{
    (void)volume_pct;
    bluetooth_audio_set_sink_volume(100);
}

/* Sink volume pushed once when the AVRCP CT channel comes up: pin it at
 * 127/127 so the local taper is the only attenuation on the link. */
static uint8_t xiaomiao_bt_volume_snapshot(void)
{
    return 100;
}

/* SD hotplug teardown, run on the LVGL task from hw_sd_poll() just before
 * FATFS is unmounted. Order matters: save the reader position while the card
 * may still answer, then block new handle opens, then close the reader, then
 * wait for the player's decode/scan tasks. All UI-side ebook/player calls
 * happen on this same task, so no extra locking is needed. */
static void xiaomiao_sd_pre_unmount(void)
{
    ESP_LOGW(TAG, "SD hotplug: releasing card handles");
    ebook_progress_flush();
    ebook_sd_release();
    ebook_close();
    player_sd_release();
}

static void xiaomiao_battery_low(void)
{
    s_battery_low_pending = true;
}

/* START+MENU held 2 s (fired by the buttons driver on the LVGL task): save
 * everything that matters and soft-reboot without touching the power switch. */
static void xiaomiao_reboot_combo(void)
{
    ESP_LOGW(TAG, "[REBOOT] START+MENU long-press: saving state, restarting");
    /* Stop first so the playback Flash-write gate opens before any commit. */
    player_stop();
    ebook_progress_flush();
    ebook_progress_flush_pending();
    ui_settings_flush_force();
    esp_restart();
}

static void xiaomiao_handle_battery_low(void)
{
    s_battery_low_pending = false;
    ESP_LOGW(TAG, "[BATT] sustained low voltage: stopping playback, saving progress");
    /* Stop first so the playback Flash-write gate opens before any NVS commit. */
    player_stop();
    ebook_progress_flush();
    ebook_progress_flush_pending();
    ui_settings_flush_force();
    ui_show_toast("电量过低");
}

static void lvgl_task(void *arg)
{
    lv_group_t *group = (lv_group_t *)arg;
    uint32_t last_update_ms = 0;
    uint32_t last_sd_poll_ms = 0;
    bool was_standby = false;           /* edge detect for standby entry */

    ESP_LOGI(TAG, "Start Xiaomiao hardware dashboard");
    ui_create(group);
    lv_refr_now(NULL);
    for (uint8_t i = 0; i < 100 && !hw_lcd_first_flush_done(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    hw_lcd_display_on();

    while (true) {
        /* Check in with the RTC-WDT feeder task (player_watch_task): a hung
         * LVGL task would otherwise be masked by mp3_watch still feeding. */
        player_watch_lvgl_checkin();

        if (s_battery_low_pending) {
            xiaomiao_handle_battery_low();
        }

        /* L3 audio degrade: the driver abandoned the I2S link instead of
         * restarting the SoC. Tell the user once that audio needs a restart
         * (everything else keeps working). */
        if (!s_audio_degraded_toasted && hw_audio_link_degraded()) {
            s_audio_degraded_toasted = true;
            ui_show_toast("音频异常，请重启");
        }

        /* Drain AVRCP media-key navigation on the UI task (see queue above).
         * Idle presses are ignored, matching the player-page key handler. */
        int8_t nav;
        while (s_avrc_nav_q != NULL &&
               xQueueReceive(s_avrc_nav_q, &nav, 0) == pdTRUE) {
            if (player_state() == PLAYER_IDLE) {
                continue;
            }
            if (nav > 0) {
                player_next();
            }
            else {
                player_prev();
            }
        }

        /* SD hotplug: retry a missing card / probe a mounted one. This may
         * briefly block on SDSPI and, on card loss, runs the pre-unmount
         * callback that closes player/reader handles — hence on this task. */
        if (lv_tick_elaps(last_sd_poll_ms) >= SD_HOTPLUG_POLL_MS) {
            last_sd_poll_ms = lv_tick_get();
            hw_sd_poll();
        }

        if (lv_tick_elaps(last_update_ms) >= UI_REFRESH_PERIOD_MS) {
            last_update_ms = lv_tick_get();
            ui_refresh();
            /* Commit any NVS mirror / clear deferred while audio was playing. */
            ebook_progress_flush_pending();
        }

        uint32_t delay_ms = lv_timer_handler();
        delay_ms = MAX(delay_ms, LVGL_TASK_MIN_DELAY_MS);
        delay_ms = MIN(delay_ms, LVGL_TASK_MAX_DELAY_MS);

        /* Drive the auto screen-off (standby) idle timer each loop. */
        hw_lcd_standby_tick();

        /* On entering standby the screen blanks: the user has stopped
         * interacting and may power the device off or close it, so flush the
         * reader position right away instead of relying on the 1.5 s debounce
         * window to survive a power drop. No-ops when no book is open, so it
         * is safe to call every standby edge. */
        const bool standby_now = hw_lcd_is_standby_active();
        if (standby_now && !was_standby) {
            ebook_progress_flush();
            /* Commit any debounced UI settings too. The playback gate inside
             * ui_settings_flush_force() still defers while audio is playing;
             * on entering standby the user has stopped interacting, so a
             * paused/idle session gets its settings flushed before power-off. */
            ui_settings_flush_force();
        }
        was_standby = standby_now;

        usleep(delay_ms * 1000);
    }
}

static void xm_console_handle_cmd(const char *cmd)
{
    if (strcmp(cmd, "help") == 0) {
        ESP_LOGI(TAG, "[CONSOLE] commands: help, stats, backtrace, reset-reason");
    }
    else if (strcmp(cmd, "stats") == 0) {
        uint32_t und = 0, slow = 0, fails = 0, warns = 0, rec = 0;
        uint32_t shortw = 0, eof = 0, qovf = 0;
        uint32_t i2sbclk = 0, i2ssclk = 0, i2sring = 0, i2sdegraded = 0;
        uint32_t i2sfault = 0, i2srb_s = 0;
        hw_audio_link_stats(&und, &slow, &fails, &warns, &rec,
                            &shortw, &eof, &qovf,
                            &i2sbclk, &i2ssclk, &i2sring, &i2sdegraded,
                            &i2sfault, &i2srb_s);
        ESP_LOGI(TAG,
                 "[STATS] uptime=%llu s reset=%d heap=%u B min_free=%u B "
                 "dram_free=%u B psram_free=%u B tasks=%u",
                 (unsigned long long)(esp_timer_get_time() / 1000000),
                 (int)esp_reset_reason(),
                 (unsigned)esp_get_free_heap_size(),
                 (unsigned)esp_get_minimum_free_heap_size(),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                 (unsigned)uxTaskGetNumberOfTasks());
        uint32_t lvgl_beat = 0, writer_beat = 0;
        player_watch_beats(&lvgl_beat, &writer_beat);
        ESP_LOGI(TAG,
                 "[STATS] bat=%.2f V %u%% player=%d sd_ready=%d "
                 "beats(lvgl=%u i2s_wr=%u) "
                 "audio(underruns=%u slow=%u short=%u fails=%u early=%u "
                 "rebuilds=%u tx_eof=%u q_ovf=%u) "
                 "i2s(ring=%u B bclk=%u sclk=%u degraded=%u fault=%u:%s "
                 "last_rebuild_s=%u)",
                 hw_battery_voltage(), (unsigned)hw_battery_percent(),
                 (int)player_state(), (int)hw_sd_is_ready(),
                 (unsigned)lvgl_beat, (unsigned)writer_beat,
                 (unsigned)und, (unsigned)slow, (unsigned)shortw,
                 (unsigned)fails, (unsigned)warns, (unsigned)rec,
                 (unsigned)eof, (unsigned)qovf,
                 (unsigned)i2sring, (unsigned)i2sbclk, (unsigned)i2ssclk,
                 (unsigned)i2sdegraded, (unsigned)i2sfault,
                 hw_audio_fault_name(i2sfault), (unsigned)i2srb_s);
    }
    else if (strcmp(cmd, "backtrace") == 0) {
        ESP_LOGW(TAG, "[CONSOLE] backtrace of all tasks");
        esp_backtrace_print_all_tasks(12);
    }
    else if (strcmp(cmd, "reset-reason") == 0) {
        const esp_reset_reason_t rr = esp_reset_reason();
        ESP_LOGI(TAG, "[BOOT] reset reason: %s (%d)",
                 reset_reason_name(rr), (int)rr);
    }
    else if (cmd[0] != '\0') {
        ESP_LOGW(TAG, "[CONSOLE] unknown command: %s", cmd);
    }
}

static void xm_console_task(void *arg)
{
    (void)arg;
    char cmd[XM_CMD_BUF];
    uint8_t cmd_len = 0;
    uint8_t ch;
    xm_log_line_t line;
    for (;;) {
        /* Poll RX with a short timeout so queued log lines drain promptly. */
        if (s_uart_rx_ready &&
            uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(20)) == 1) {
            if (ch == '\r' || ch == '\n') {
                cmd[cmd_len] = '\0';
                xm_console_handle_cmd(cmd);
                cmd_len = 0;
            }
            else if (ch == 0x7f || ch == '\b') {
                if (cmd_len > 0) {
                    cmd_len--;
                }
            }
            else if (cmd_len + 1 < sizeof(cmd)) {
                cmd[cmd_len++] = (char)ch;
            }
        }
        else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        while (s_log_q != NULL &&
               xQueueReceive(s_log_q, &line, 0) == pdTRUE) {
            xm_console_write_direct(line.buf, line.len);
        }
    }
}

static void xm_console_init(void)
{
    s_log_q = xQueueCreate(XM_LOG_QUEUE, sizeof(xm_log_line_t));
    esp_log_set_vprintf(xm_console_vprintf);

    /* UART0 RX for diagnostic commands. TX stays on the direct LL FIFO, so
     * tx_buffer_size=0 leaves no driver TX interrupt to race with us. */
    const esp_err_t err = uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
        s_uart_rx_ready = true;
    }
    else {
        ESP_LOGW(TAG, "UART0 RX driver install failed: %s", esp_err_to_name(err));
    }
    if (xTaskCreatePinnedToCore(xm_console_task, "console", 4096,
                                NULL, 2, NULL, 0) != pdPASS) {
        ESP_LOGW(TAG, "console task create failed; direct FIFO only");
    }
}

/* A silent freeze (RTC WDT, brownout, bus stall) leaves no runtime log, so
 * the reset reason is the only clue. Print it as the first line after the
 * non-blocking console is installed. */
static const char *reset_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:   return "unknown";
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external pin";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic/exception";
    case ESP_RST_INT_WDT:   return "interrupt WDT";
    case ESP_RST_TASK_WDT:  return "task WDT";
    case ESP_RST_WDT:       return "WDT (RTC WDT backstop)";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply dipped)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "other";
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Xiaomiao LVGL 9.5 dashboard boot");

    /* Non-blocking queued console + diagnostic commands (see xm_console_init).
     * Installed before any subsystem logs. */
    xm_console_init();

    const esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, "[BOOT] reset reason: %s (%d)",
             reset_reason_name(rr), (int)rr);

    /* Bluedroid L2CAP floods "is_cong_cback_context" errors while the sink
     * is congested (known stack issue, espressif/esp-idf#7923, still present
     * in 5.5.4): every send attempt during the congestion callback logs one
     * ERROR. The flood is benign noise — drop the tag below ERROR. */
    esp_log_level_set("BT_L2CAP", ESP_LOG_WARN);

    /* NVS must be up before any Wi-Fi/BT controller init (those trigger
     * phy_init, which loads RF calibration data from NVS). Handle the
     * "flash needs re-format" cases by erasing and re-initialising. */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    /* Must exist before any AVRCP callback can fire. */
    s_avrc_nav_q = xQueueCreate(AVRC_NAV_QUEUE_LEN, sizeof(int8_t));
    if (s_avrc_nav_q == NULL) {
        ESP_LOGE(TAG, "AVRCP nav queue creation failed");
    }

    hw_buttons_init();
    hw_buttons_set_combo_cb(xiaomiao_reboot_combo);
    hw_lcd_init();
    hw_audio_init();
    hw_battery_init();
    hw_battery_set_low_cb(xiaomiao_battery_low);
    bluetooth_audio_init();
    bluetooth_audio_set_avrc_cmd_cb(xiaomiao_avrc_cmd);
    bluetooth_audio_set_avrc_volume_cb(xiaomiao_avrc_volume);
    bluetooth_audio_set_avrc_sync_vol_cb(xiaomiao_bt_volume_snapshot);
    hw_audio_set_bt_volume_change_cb(xiaomiao_bt_volume_changed);
    hw_sd_set_pre_unmount_cb(xiaomiao_sd_pre_unmount);
    hw_sd_try_mount();
    player_init();
    /* Per ESP-IDF's watchdog guide, RTC_WDT must be explicitly fed or disabled
     * once kept enabled. Arm it only after its single feeder (mp3_watch) exists;
     * otherwise we would reboot every 30 s with no way to feed it. */
    if (player_watchdog_started()) {
        rtc_wdt_arm();
    } else {
        rtc_wdt_disable();
        ESP_LOGE(TAG, "[BOOT] mp3_watch missing; RTC WDT left disabled");
    }
    ebook_init();

    lv_init();
    lv_display_t *display = hw_lcd_create_display();
    lv_group_t *group = ui_input_init(display);
    ui_start_tick_timer();

    /* Pin the LVGL task to core 1: the Bluetooth controller + stack run on
     * core 0 by default, and an unpinned task can be scheduled there and
     * starved by BT's higher-priority work (visible as key-feedback jitter
     * while a sink is linked). Core 1 hosts the app alongside i2s_wr (6);
     * the decode task (8) is pinned to core 0, so a decode burst cannot
     * preempt key handling or the synchronous render here. */
    BaseType_t ret = xTaskCreatePinnedToCore(lvgl_task,
                                             "lvgl",
                                             LVGL_TASK_STACK_SIZE,
                                             group,
                                             LVGL_TASK_PRIORITY,
                                             NULL,
                                             1);
    ESP_ERROR_CHECK(ret == pdPASS ? ESP_OK : ESP_FAIL);
}
