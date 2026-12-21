#include "gps.h"
#include "fuel_check.h"
#include "pins.h"
#include "shared_state.h"
#include "speedo.h"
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

// Converts the GPS's UTC date/time into local time, daylight saving
// included, for the zone chosen in Settings > Time Zone (timezone.c).
bool gps_get_local_time(struct tm *out_tm) {
    time_t epoch;
    if (!gps_get_utc_epoch(&epoch)) return false;
    localtime_r(&epoch, out_tm);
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

    struct tm local;
    localtime_r(&epoch, &local);
    // W so it's in the log at every Debug Level: it dates the whole file.
    ESP_LOGW(TAG_GPS, "Clock set from GPS (%s): %04d-%02d-%02d %02d:%02d:%02d local, uptime=%lldms",
             has_fix ? "fix" : "satellite time, no fix yet",
             local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec,
             (long long)(esp_timer_get_time() / 1000));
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

// Writes one GPS status line to the log. Runs on gps_task, so it must not
// touch LVGL (see update_gps_debug_label). The time logged here is straight
// from the satellites, in UTC.
static void log_gps_status(bool has_fix, float speed_mph, int sats_used, float hdop) {
    LOG_GPS(TAG_GPS,
            "GPS Fix: %s | Speed: %.0f MPH | Sats Used: %d | HDOP: %.1f | UTC Time: %02d:%02d:%02d",
            has_fix ? "YES" : "NO",
            speed_mph,
            sats_used,
            hdop,
            gps_get_hour(),
            gps_get_minute(),
            gps_get_second());
}

// Background task: reads the GPS module's serial data, publishes the speed
// for the display, and adds distance travelled to the odometer.
void gps_task(void *arg) {
    uint8_t buf[128];

    while (true) {
        // Wait for the next chunk of text from the GPS module...
        int len = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), portMAX_DELAY);
        if (len > 0) {
            LOG_GPS(TAG_GPS, "UART RX %d bytes: %.*s", len, len, (char *)buf);
        } else if (len < 0) {
            ESP_LOGW(TAG_GPS, "uart_read_bytes error: %d", len);
        }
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
        bool new_speed = gps_speed_updated();
        if (new_speed) speed_updates++;
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - rate_window_start_ms >= 10000) {
            if (rate_window_start_ms != 0) {
                LOG_GPS(TAG_GPS, "GPS fixes per second: %.1f", speed_updates / 10.0f);
            }
            speed_updates = 0;
            rate_window_start_ms = now_ms;
        }

        // Set the system clock once GPS has a believable time. Twice a second
        // is plenty (it used to be done from the clock label at that rate).
        static int64_t last_clock_check_ms = 0;
        if (now_ms - last_clock_check_ms >= 500) {
            last_clock_check_ms = now_ms;
            set_clock_from_gps_once();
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
                if (new_speed) fuel_check_notify(FUEL_SRC_SPEED);
            }
            add_distance_to_odometer(speed_mph, sats_used, hdop);
        } else if (!g_demo_mode) {
            gauge_data_set_speed_mph(0);
        }

        log_gps_status(has_fix, speed_mph, sats_used, hdop);
        vTaskDelay(1);
    }
}
