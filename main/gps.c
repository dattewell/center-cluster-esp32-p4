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
#include <sys/time.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "debug_level.h"

static const char *TAG_GPS = "GPS_SENSOR";

// Seconds since 1970-01-01 00:00 UTC for a UTC date/time. newlib here has no
// timegm(), and mktime() would need TZ switched to UTC and back - which raced
// with every other task reading local time (log timestamps, the clock). This
// is the standard days-from-civil calculation instead, so TZ is never touched.
static time_t utc_to_epoch(int year, int month, int day, int hour, int min, int sec) {
    year -= month <= 2;
    int era = year / 400;
    int yoe = year - era * 400;                                        // 0..399
    int doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;  // 0..365
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;                   // 0..146096
    int64_t days = (int64_t)era * 146097 + doe - 719468;
    return (time_t)(days * 86400 + hour * 3600 + min * 60 + sec);
}

// The GPS's current UTC time as an epoch, if it has reported a believable
// date and time. Before the receiver has decoded a satellite it sends RMC with
// the date fields empty; the GPS library reads those as zeros, which used to
// come out as "1999-11-30 13:00" (on the clock and in the log, 2026-12-07).
// So a date is only believed if it's 2024 or later with a real month and day.
static bool gps_get_utc_epoch(time_t *out) {
    if (!gps_date_valid() || !gps_time_valid()) return false;
    int year = gps_get_year(), month = gps_get_month(), day = gps_get_day();
    if (year < 2024 || month < 1 || month > 12 || day < 1 || day > 31) return false;
    *out = utc_to_epoch(year, month, day,
                        gps_get_hour(), gps_get_minute(), gps_get_second());
    return true;
}

// Converts the GPS's UTC date/time into NZ local time (NZST/NZDT), DST
// included, using the NZ_TZ rule app_main() set at boot.
static bool gps_get_nz_local_time(struct tm *out_nz_tm) {
    time_t epoch;
    if (!gps_get_utc_epoch(&epoch)) return false;
    localtime_r(&epoch, out_nz_tm);
    return true;
}

// Sets the system clock from GPS. A u-blox knows the time as soon as it has
// decoded one satellite - usually well before it has a position fix, and
// indoors it may never get a fix at all - so the clock is set the first time
// a believable date and time arrive (see gps_get_utc_epoch()). It's set once
// more when the first real fix comes in, in case that early time was slightly
// off. From then on the SD debug log stamps every line with the time
// (debug_log.c), and files written to the card get real dates.
static void set_clock_from_gps_once(void) {
    static bool clock_set = false;
    static bool set_with_fix = false;
    bool has_fix = gps_has_fix();
    if (set_with_fix || (clock_set && !has_fix)) return;

    time_t epoch;
    if (!gps_get_utc_epoch(&epoch)) return;
    struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    clock_set = true;
    set_with_fix = has_fix;

    struct tm nz;
    localtime_r(&epoch, &nz);
    // W so it's in the log at every Debug Level: it dates the whole file.
    ESP_LOGW(TAG_GPS, "Clock set from GPS (%s): %04d-%02d-%02d %02d:%02d:%02d local, uptime=%lldms",
             has_fix ? "fix" : "satellite time, no fix yet",
             nz.tm_year + 1900, nz.tm_mon + 1, nz.tm_mday, nz.tm_hour, nz.tm_min, nz.tm_sec,
             (long long)(esp_timer_get_time() / 1000));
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

    // GPS time only advances ~1x/sec, so there's no point converting it
    // on every 10ms gauge_timer tick.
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
    set_clock_from_gps_once();

    // One-time real-world anchor for uptime-stamped logs (including the SD
    // debug log, which debug_log_tee_vprintf() mirrors this into automatically
    // - no SD-specific code needed here). Logged once per validity streak, not
    // every tick, same as the display update below.
    if (!was_valid_before) {
        ESP_LOGI(TAG_GPS, "GPS time acquired: %04d-%02d-%02d %02d:%02d:%02d local, uptime=%lldms",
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
    #if ENABLE_LOGS
        static int64_t last_update_ms = 0;
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - last_update_ms < 500) return;   // twice a second is plenty
        last_update_ms = now_ms;

        if (ui_GPSDEBUG == NULL) return;

        struct tm nz_tm = {0};
        bool have_nz_time = gps_get_nz_local_time(&nz_tm);
        bool has_fix = gps_has_fix();

        char text[80];
        snprintf(text, sizeof(text),
                "Fix:%s\nSpd:%.0f\nSats:%d\nHDOP:%.1f\n%02d:%02d:%02d",
                has_fix ? "Y" : "N",
                has_fix ? gps_get_speed_mph() : 0.0f,
                gps_sats_used(),
                gps_hdop(),
                have_nz_time ? nz_tm.tm_hour : -1,
                have_nz_time ? nz_tm.tm_min  : -1,
                have_nz_time ? nz_tm.tm_sec  : -1);
        // lv_label_set_text() takes its own copy of the text.
        if (strcmp(lv_label_get_text(ui_GPSDEBUG), text) != 0) {
            lv_label_set_text(ui_GPSDEBUG, text);
        }
    #endif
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
// Writes one GPS status line to the log. Runs on gps_task, so it must not
// touch LVGL (see update_gps_debug_label). The time logged here is straight
// from the satellites, in UTC.
static void log_gps_status(bool has_fix, float speed_mph, int sats_used, float hdop) {
    LOG_NOISY(TAG_GPS,
            "GPS Fix: %s | Speed: %.0f MPH | Sats Used: %d | HDOP: %.1f | UTC Time: %02d:%02d:%02d",
            has_fix ? "YES" : "NO",
            speed_mph,
            sats_used,
            hdop,
            gps_get_hour(),
            gps_get_minute(),
            gps_get_second());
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
                LOG_NOISY(TAG_GPS, "UART RX %d bytes: %.*s", len, len, (char *)buf);
            } else if (len < 0) {
                ESP_LOGW(TAG_GPS, "uart_read_bytes error: %d", len);
            }
        #endif
        // ...and hand it to the decoder one character at a time.
        for (int i = 0; i < len; i++) {
            gps_encode_char(buf[i]);
            gps_ubx_feed_byte(buf[i]);
        }

        // Count how many new speed readings arrive, to check the module is
        // really delivering GPS_FIX_INTERVAL_MS. Must be checked before
        // gps_get_speed_mph() below, which clears the "updated" flag.
        static int speed_updates = 0;
        static int64_t rate_window_start_ms = 0;
        if (gps_speed_updated()) speed_updates++;
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - rate_window_start_ms >= 10000) {
            if (rate_window_start_ms != 0) {
                LOG_NOISY(TAG_GPS, "GPS fixes per second: %.1f", speed_updates / 10.0f);
            }
            speed_updates = 0;
            rate_window_start_ms = now_ms;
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
