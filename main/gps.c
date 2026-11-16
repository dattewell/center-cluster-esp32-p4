#include "gps.h"
#include "shared_state.h"
#include "speedo.h"
#include "gauge_ui.h"
#include "build_config.h"
#include "ui.h"
#include "gps_wrapper.h"
#include "odometer/odometer.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <time.h>
#include <stdlib.h>

static const char *TAG_GPS = "GPS_SENSOR";

// Converts a GPS UTC date/time into NZ local time (NZST/NZDT), DST included,
// using the C library's POSIX TZ rule instead of hand-rolled calendar math.
//
// newlib here doesn't expose timegm(), so instead of a direct UTC->epoch
// conversion, mktime() is used with TZ briefly forced to UTC0 (mktime()
// interprets its input using whatever the current TZ is), then TZ is
// restored to NZ time for the localtime_r() conversion. This isn't
// reentrant-safe against another task reading local time mid-call, but
// this is the only place in the app that touches TZ.
static bool gps_get_nz_local_time(struct tm *out_nz_tm) {
    if (!gps_date_valid() || !gps_time_valid()) return false;

    struct tm utc_tm = {
        .tm_year = gps_get_year() - 1900,
        .tm_mon  = gps_get_month() - 1,
        .tm_mday = gps_get_day(),
        .tm_hour = gps_get_hour(),
        .tm_min  = gps_get_minute(),
        .tm_sec  = gps_get_second(),
    };

    setenv("TZ", "UTC0", 1);
    tzset();
    time_t epoch = mktime(&utc_tm);
    setenv("TZ", NZ_TZ, 1);
    tzset();

    localtime_r(&epoch, out_nz_tm);
    return true;
}

void update_gps_time_display(void) {
    // Starts true so the very first call (before GPS has any fix) forces an
    // initial blank, clearing SquareLine's design-time placeholder text
    // ("16:45") instead of leaving it on-screen until GPS time happens to
    // go valid then invalid once.
    static bool last_valid = true;
    static int last_hour = -1;
    static int last_min = -1;
    static int64_t last_check_ms = 0;

    // gps_get_nz_local_time() does two setenv()+tzset() calls, which are
    // genuinely expensive - GPS time only advances ~1x/sec, so there's no
    // point paying that cost on every 10ms gauge_timer tick.
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms - last_check_ms < 500) return;
    last_check_ms = now_ms;

    struct tm nz_tm;
    bool valid = gps_get_nz_local_time(&nz_tm);
    bool was_valid_before = last_valid;

    if (valid_state_dropped(&last_valid, valid)) {
        lv_label_set_text(ui_TimeV, "");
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
        ESP_LOGI(TAG_GPS, "GPS time acquired: %04d-%02d-%02d %02d:%02d:%02d NZT, uptime=%lldms",
                 nz_tm.tm_year + 1900, nz_tm.tm_mon + 1, nz_tm.tm_mday,
                 nz_tm.tm_hour, nz_tm.tm_min, nz_tm.tm_sec, (long long)now_ms);
    }

    if (nz_tm.tm_hour != last_hour || nz_tm.tm_min != last_min) {
        char buf[6];
        snprintf(buf, sizeof(buf), "%02d:%02d", nz_tm.tm_hour, nz_tm.tm_min);
        lv_label_set_text(ui_TimeV, buf);
        lv_label_set_text(ui_TimeV2, buf);
        last_hour = nz_tm.tm_hour;
        last_min = nz_tm.tm_min;
    }
}

// LVGL async callback: applies a formatted GPS status string to ui_GPSDEBUG.
static void gps_debug_label_cb(void *user_data) {
    lv_label_set_text(ui_GPSDEBUG, (const char *)user_data);
}

// Adds the distance travelled since the previous GPS position to the
// odometer. Call only while GPS has a fix.
static void add_distance_to_odometer(float speed_mph, int sats_used, float hdop) {
    static double last_lat = 0.0;
    static double last_lon = 0.0;
    static bool first_fix = true;
    static double meter_accumulator = 0.0;   // fraction of a metre not yet handed to the odometer

    // Only trust a position that is fresh and good quality:
    // at least 5 satellites and a low HDOP (HDOP = position error estimate).
    if (sats_used < 5 || hdop >= 3.5f || !gps_location_updated()) return;

    double current_lat = gps_get_lat();
    double current_lon = gps_get_lon();

    // Very first position: nothing to measure from yet, just remember it.
    if (first_fix) {
        last_lat = current_lat;
        last_lon = current_lon;
        first_fix = false;
        return;
    }

    double meters = gps_distance_between(last_lat, last_lon, current_lat, current_lon);

    // A parked car's GPS position still wanders by a metre or so. Only count
    // the step if we are really moving and the step is a believable size.
    if (speed_mph > GPS_MIN_VALID_MPH && meters > 0.05 && meters < 100.0) {
        meter_accumulator += meters;

        if (meter_accumulator >= 1.0) {
            uint32_t whole = (uint32_t)meter_accumulator;
            odometer_add_meters(whole);
            meter_accumulator -= whole;
        }
    }

    last_lat = current_lat;
    last_lon = current_lon;
}

#if ENABLE_LOGS
// Writes one GPS status line to the log and to the on-screen debug label.
static void log_gps_status(bool has_fix, float speed_mph, int sats_used, float hdop) {
    struct tm nz_tm = {0};
    bool have_nz_time = gps_get_nz_local_time(&nz_tm);

    ESP_LOGI(TAG_GPS,
            "GPS Fix: %s | Speed: %.0f MPH | Sats Used: %d | HDOP: %.1f | NZ Time: %02d:%02d:%02d",
            has_fix ? "YES" : "NO",
            speed_mph,
            sats_used,
            hdop,
            have_nz_time ? nz_tm.tm_hour : -1,
            have_nz_time ? nz_tm.tm_min  : -1,
            have_nz_time ? nz_tm.tm_sec  : -1);

    // static: lv_async_call() reads this buffer later, on the LVGL task.
    static char gps_debug_buf[80];
    snprintf(gps_debug_buf, sizeof(gps_debug_buf),
            "Fix:%s\nSpd:%.0f\nSats:%d\nHDOP:%.1f\n%02d:%02d:%02d",
            has_fix ? "Y" : "N",
            speed_mph,
            sats_used,
            hdop,
            have_nz_time ? nz_tm.tm_hour : -1,
            have_nz_time ? nz_tm.tm_min  : -1,
            have_nz_time ? nz_tm.tm_sec  : -1);
    lv_async_call(gps_debug_label_cb, gps_debug_buf);
}
#endif

// Background task: reads the GPS module's serial data, publishes the speed
// for the display, and adds distance travelled to the odometer.
void gps_task(void *arg) {
    uint8_t buf[128];

    while (true) {
        // Wait for the next chunk of text from the GPS module...
        int len = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), portMAX_DELAY);
        #if ENABLE_LOGS
            if (len > 0) {
                ESP_LOGI(TAG_GPS, "UART RX %d bytes: %.*s", len, len, (char *)buf);
            } else if (len < 0) {
                ESP_LOGW(TAG_GPS, "uart_read_bytes error: %d", len);
            }
        #endif
        // ...and hand it to the decoder one character at a time.
        for (int i = 0; i < len; i++) {
            gps_encode_char(buf[i]);
            gps_ubx_feed_byte(buf[i]);
        }

        bool has_fix = gps_has_fix();
        int  sats_used = gps_sats_used();
        float hdop     = gps_hdop();
        float speed_mph = 0.0f;

        if (has_fix) {
            speed_mph = gps_get_speed_mph();
            // Demo mode only blocks the value shown on screen. The odometer
            // below always follows real GPS movement.
            if (!g_demo_mode) {
                gauge_data_set_speed_mph(speed_mph);
            }
            add_distance_to_odometer(speed_mph, sats_used, hdop);
        } else {
            gauge_data_set_speed_mph(0);
        }

        #if ENABLE_LOGS
            log_gps_status(has_fix, speed_mph, sats_used, hdop);
        #endif
        vTaskDelay(1);
    }
}
