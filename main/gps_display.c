// GPS clock label (ui_TimeV2, RPMAFR) and GPS status text (ui_GPSDEBUG,
// MainSpeedo). gps.c decodes; this only draws. Called from gauge_timer on
// the LVGL task.
#include "gps_display.h"
#include "gps.h"
#include "gauge_ui.h"
#include "gps_wrapper.h"
#include "ui.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <time.h>
#include <string.h>
#include <stdio.h>

static const char *TAG_GPS = "GPS_SENSOR";

void update_gps_time_display(void) {
    // Starts true so the very first call (before GPS has any fix) forces an
    // initial blank, clearing SquareLine's design-time placeholder text
    // ("16:45") instead of leaving it on-screen until GPS time happens to
    // go valid then invalid once.
    static bool last_valid = true;
    static int last_hour = -1;
    static int last_min = -1;
    static int64_t last_check_ms = 0;

    // GPS time only advances ~1x/sec, so there's no point converting it
    // on every 10ms gauge_timer tick.
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms - last_check_ms < 500) return;
    last_check_ms = now_ms;

    struct tm local_tm;
    bool valid = gps_get_local_time(&local_tm);
    bool was_valid_before = last_valid;

    if (valid_state_dropped(&last_valid, valid)) {
        lv_label_set_text(ui_TimeV2, "");
        last_hour = -1;
        last_min = -1;   // force a redraw once time comes back
    }
    if (!valid) return;

    // One-time real-world anchor for uptime-stamped logs (including the SD
    // debug log, which debug_log_tee_vprintf() mirrors this into automatically
    // - no SD-specific code needed here). Logged once per validity streak, not
    // every tick, same as the display update below.
    if (!was_valid_before) {
        ESP_LOGI(TAG_GPS, "GPS time acquired: %04d-%02d-%02d %02d:%02d:%02d local, uptime=%lldms",
                 local_tm.tm_year + 1900, local_tm.tm_mon + 1, local_tm.tm_mday,
                 local_tm.tm_hour, local_tm.tm_min, local_tm.tm_sec, (long long)now_ms);
    }

    if (local_tm.tm_hour != last_hour || local_tm.tm_min != last_min) {
        char buf[6];
        snprintf(buf, sizeof(buf), "%02d:%02d", local_tm.tm_hour, local_tm.tm_min);
        lv_label_set_text(ui_TimeV2, buf);
        last_hour = local_tm.tm_hour;
        last_min = local_tm.tm_min;
    }
}

// Refreshes the small GPS status text (ui_GPSDEBUG) on the main speedo screen.
// Called from gauge_timer, so it runs on the LVGL task like every other
// screen update.
//
// This used to be done from gps_task with lv_async_call(). LVGL is not safe to
// call from another task, and gps_task did it about 30 times a second while
// the LVGL task was busy on the other CPU core. Every so often the two
// collided, LVGL's memory was corrupted and the dash crashed and restarted
// (the core dumps of 2026-11 show it). Rule: only the LVGL task touches LVGL;
// other tasks publish values and gauge_timer puts them on the screen.
void update_gps_debug_label(void) {
    static int64_t last_update_ms = 0;
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms - last_update_ms < 500) return;   // twice a second is plenty
    last_update_ms = now_ms;

    if (ui_GPSDEBUG == NULL) return;

    struct tm local_tm = {0};
    bool have_local_time = gps_get_local_time(&local_tm);
    bool has_fix = gps_has_fix();

    char text[80];
    snprintf(text, sizeof(text),
            "Fix:%s\nSpd:%.0f\nSats:%d\nHDOP:%.1f\n%02d:%02d:%02d",
            has_fix ? "Y" : "N",
            has_fix ? gps_get_speed_mph() : 0.0f,
            gps_sats_used(),
            gps_hdop(),
            have_local_time ? local_tm.tm_hour : -1,
            have_local_time ? local_tm.tm_min  : -1,
            have_local_time ? local_tm.tm_sec  : -1);
    // lv_label_set_text() takes its own copy of the text.
    if (strcmp(lv_label_get_text(ui_GPSDEBUG), text) != 0) {
        lv_label_set_text(ui_GPSDEBUG, text);
    }
}
