// "Fuel Check" debug level - see fuel_check.h.
//
// While the level is selected, one comma-separated line goes to the log
// (serial + SD card) each time a new RPM, speed or AFR reading arrives
// (fuel_check_notify() from the producer tasks), so it can be pasted into a
// spreadsheet. Readings that arrive together share one line.
// Strip everything up to and including "FUEL: " first. A FUEL hdr line with
// the column names is written when the level is picked, at boot, and if the
// speed unit changes.
//
//   time      local time from GPS (HH:MM:SS), "--:--:--" before a GPS time
//   up_s      seconds since boot, to the ms - use this for time deltas
//   new       which reading(s) triggered the line: R rpm (when it changes,
//             checked every 50 ms), S GPS speed (5 Hz), A AFR (each reply,
//             ~15-18 Hz). Other columns repeat the latest known value
//   rpm       engine RPM
//   mph|kmh   GPS speed in the Settings speed unit
//   afr       air/fuel ratio. Blank when it can't be trusted: AFR link down,
//             the sensor not at operating temperature (see sensor column),
//             or outside the Spartan's 7-20 range (it sends 0.00 for the
//             first few readings after the sensor reaches temperature)
//   phase     what the car is doing (there is no throttle sensor, so it is
//             worked out from RPM and speed change):
//               STOP    engine not running
//               IDLE    engine running, car stationary
//               ACCEL   speed rising faster than PHASE_ACCEL_MPH_S
//               DECEL   speed falling faster than PHASE_ACCEL_MPH_S, RPM
//                       below PHASE_OVERRUN_RPM (braking, coasting)
//               OVERRUN speed falling, RPM at/above PHASE_OVERRUN_RPM: lifted
//                       off in gear, throttle closed - expect lean AFR
//               CRUISE  everything else (steady speed)
//   accel     speed change over the last second, in the speed unit per second
//   rpm_per   RPM divided by speed - constant within a gear, so it shows which
//             gear the car is in (blank below PHASE_MOVING_MPH)
//   coolant   coolant temperature, C (blank if the sender is faulty). A cold
//             engine (choke on) runs rich on purpose
//   lsu       wideband sensor cell temperature, C
//   sensor    OK, HOT (AFR still valid), COLD / HEATING / TOO_HOT (AFR
//             blank), NOLINK (no reply from the Spartan) or OFF (sensor power
//             not switched on yet - happens 30 s after the engine starts)
//   alt_m     GPS altitude, metres - a climb loads the engine like
//             acceleration does
//   sats      GPS satellites in use (0 = speed not trustworthy)
//
// Once a minute a FUELSUM line gives the average, min and max AFR in each
// phase over that minute, counting each valid AFR reading once, and how many
// log lines were dropped because the SD card fell behind.
//
// Reads the same shared data the display uses; writes nothing back.

#include "fuel_check.h"
#include "debug_level.h"
#include "shared_state.h"
#include "afr.h"
#include "gps.h"
#include "gps_wrapper.h"
#include "speedo.h"
#include "display_units.h"
#include "debug_log.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <time.h>

static const char *TAG = "FUEL";
static const char *TAG_SUM = "FUELSUM";

// The Spartan's own A/F range, from its GETDEFINITIONS reply
// ("0,a,i,-,A/F,14P7 A/F,AFR,7,20"). Anything outside it is not a reading.
#define AFR_VALID_MIN   7.0f
#define AFR_VALID_MAX  20.0f

#define FUEL_IDLE_CHECK_MS    500     // longest wait between looks at the level
#define FUEL_SUMMARY_MS       60000
#define ACCEL_WINDOW_MS       1100    // accel = speed change over up to the last ~1 s

#define PHASE_ENGINE_ON_RPM   300     // below this the engine counts as stopped
#define PHASE_MOVING_MPH      GPS_MIN_VALID_MPH
#define PHASE_ACCEL_MPH_S     1.0f    // +/- this per second counts as speeding up / slowing
#define PHASE_OVERRUN_RPM     1500    // slowing with RPM at/above this = overrun

#define KMH_PER_MPH           1.609344f

typedef enum {
    PHASE_STOP, PHASE_IDLE, PHASE_ACCEL, PHASE_CRUISE, PHASE_DECEL, PHASE_OVERRUN,
    PHASE_COUNT
} phase_t;

static const char *const PHASE_NAMES[PHASE_COUNT] = {
    "STOP", "IDLE", "ACCEL", "CRUISE", "DECEL", "OVERRUN",
};

typedef struct {
    int   n;
    float sum, min, max;
} afr_stats_t;

static afr_stats_t s_stats[PHASE_COUNT];

static void stats_reset(void) {
    for (int i = 0; i < PHASE_COUNT; i++) {
        s_stats[i] = (afr_stats_t){ .n = 0, .sum = 0, .min = INFINITY, .max = -INFINITY };
    }
}

static void stats_add(phase_t p, float afr) {
    afr_stats_t *s = &s_stats[p];
    s->n++;
    s->sum += afr;
    if (afr < s->min) s->min = afr;
    if (afr > s->max) s->max = afr;
}

// e.g. "IDLE 12.9 (12.4-13.3, n=150) | CRUISE 14.8 (...) | ACCEL -"
static void log_summary(void) {
    char line[400];
    int pos = snprintf(line, sizeof(line), "last %d s, avg AFR (min-max, samples):",
                       FUEL_SUMMARY_MS / 1000);
    for (int i = PHASE_IDLE; i < PHASE_COUNT && pos < (int)sizeof(line); i++) {
        const afr_stats_t *s = &s_stats[i];
        if (s->n == 0) {
            pos += snprintf(line + pos, sizeof(line) - pos, " %s -%s",
                            PHASE_NAMES[i], i < PHASE_COUNT - 1 ? " |" : "");
        } else {
            pos += snprintf(line + pos, sizeof(line) - pos, " %s %.1f (%.1f-%.1f, n=%d)%s",
                            PHASE_NAMES[i], s->sum / s->n, s->min, s->max, s->n,
                            i < PHASE_COUNT - 1 ? " |" : "");
        }
    }
    uint32_t dropped = debug_log_dropped();
    if (dropped) {
        snprintf(line + strlen(line), sizeof(line) - strlen(line),
                 " | %u log lines dropped (SD card slow)", (unsigned)dropped);
        debug_log_reset_dropped();
    }
    ESP_LOGI(TAG_SUM, "%s", line);
}

static void log_header(bool kmh) {
    ESP_LOGI(TAG, "hdr: time,up_s,new,rpm,%s,afr,phase,accel,rpm_per,coolant,lsu,sensor,alt_m,sats",
             kmh ? "kmh" : "mph");
}

static const char *sensor_state(const gauge_data_t *d, bool *afr_ok) {
    *afr_ok = false;
    if (!g_afr_enabled) return "OFF";
    if (!afr_link_up()) return "NOLINK";
    switch (afr_classify_temp(d->afr_temp_c)) {
        case AFR_TEMP_STATE_COLD:        return "COLD";
        case AFR_TEMP_STATE_HEATING:     return "HEATING";
        case AFR_TEMP_STATE_OPERATING:   *afr_ok = true; return "OK";
        case AFR_TEMP_STATE_WARNING_HOT: *afr_ok = true; return "HOT";
        case AFR_TEMP_STATE_TOO_HOT:     return "TOO_HOT";
    }
    return "?";
}

static phase_t classify_phase(int rpm, float mph, float accel_mph_s) {
    if (rpm < PHASE_ENGINE_ON_RPM) return PHASE_STOP;
    if (mph < PHASE_MOVING_MPH)    return PHASE_IDLE;
    if (accel_mph_s >= PHASE_ACCEL_MPH_S)  return PHASE_ACCEL;
    if (accel_mph_s <= -PHASE_ACCEL_MPH_S) {
        return rpm >= PHASE_OVERRUN_RPM ? PHASE_OVERRUN : PHASE_DECEL;
    }
    return PHASE_CRUISE;
}

// Speed history for the accel column: GPS speed readings with their times,
// newest last. 5 Hz GPS fills ~1.6 s of it.
#define SPEED_HIST_LEN  8
typedef struct { int64_t ms; float mph; } speed_point_t;
static speed_point_t s_speed_hist[SPEED_HIST_LEN];
static int s_speed_hist_n;

static void speed_hist_add(int64_t ms, float mph) {
    if (s_speed_hist_n == SPEED_HIST_LEN) {
        memmove(s_speed_hist, s_speed_hist + 1, sizeof(s_speed_hist[0]) * (SPEED_HIST_LEN - 1));
        s_speed_hist_n--;
    }
    s_speed_hist[s_speed_hist_n++] = (speed_point_t){ ms, mph };
}

// Speed change per second, measured against the oldest reading no more than
// ACCEL_WINDOW_MS old (0 until there are two readings).
static float speed_hist_accel(void) {
    if (s_speed_hist_n < 2) return 0.0f;
    const speed_point_t *newest = &s_speed_hist[s_speed_hist_n - 1];
    for (int i = 0; i < s_speed_hist_n - 1; i++) {
        int64_t dt = newest->ms - s_speed_hist[i].ms;
        if (dt <= ACCEL_WINDOW_MS && dt > 0) {
            return (newest->mph - s_speed_hist[i].mph) * 1000.0f / (float)dt;
        }
    }
    return 0.0f;
}

static TaskHandle_t s_task;

void fuel_check_notify(uint32_t sources) {
    TaskHandle_t t = s_task;
    if (t && debug_level_get() == DEBUG_LEVEL_FUEL_CHECK) {
        xTaskNotify(t, sources, eSetBits);
    }
}

void fuel_check_task(void *arg) {
    s_task = xTaskGetCurrentTaskHandle();
    bool was_on = false;
    bool last_kmh = false;
    int64_t summary_due_ms = 0;
    float accel_mph_s = 0.0f;

    while (1) {
        // Wakes as soon as a producer reports a new reading; the timeout is
        // only there to notice the level changing and keep the summary going.
        uint32_t src = 0;
        xTaskNotifyWait(0, UINT32_MAX, &src, pdMS_TO_TICKS(FUEL_IDLE_CHECK_MS));

        if (debug_level_get() != DEBUG_LEVEL_FUEL_CHECK) {
            if (was_on) log_summary();   // flush the partial minute
            was_on = false;
            continue;
        }

        int64_t now_ms = esp_timer_get_time() / 1000;
        bool kmh = display_speed_kmh();
        if (!was_on || kmh != last_kmh) {
            if (!was_on) {
                stats_reset();
                s_speed_hist_n = 0;
                accel_mph_s = 0.0f;
                summary_due_ms = now_ms + FUEL_SUMMARY_MS;
                debug_log_reset_dropped();
            }
            log_header(kmh);
            was_on = true;
            last_kmh = kmh;
        }

        if (now_ms >= summary_due_ms) {
            log_summary();
            stats_reset();
            summary_due_ms = now_ms + FUEL_SUMMARY_MS;
        }
        if (src == 0) continue;   // timeout, no new reading

        gauge_data_t d = gauge_data_snapshot();
        float mph = d.speed_mph < PHASE_MOVING_MPH ? 0.0f : d.speed_mph;
        if (src & FUEL_SRC_SPEED) {
            speed_hist_add(now_ms, mph);
            accel_mph_s = speed_hist_accel();
        }

        phase_t phase = classify_phase(d.rpm, mph, accel_mph_s);
        bool afr_ok;
        const char *sensor = sensor_state(&d, &afr_ok);
        afr_ok = afr_ok && d.afr >= AFR_VALID_MIN && d.afr <= AFR_VALID_MAX;
        // Each AFR reading counts once in the summary, however many other
        // readings arrive in between.
        if (afr_ok && (src & FUEL_SRC_AFR)) stats_add(phase, d.afr);

        float unit = kmh ? KMH_PER_MPH : 1.0f;

        char time_s[12] = "--:--:--";
        struct tm tm;
        if (gps_get_local_time(&tm)) {
            snprintf(time_s, sizeof(time_s), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
        }
        char new_s[4];
        int n = 0;
        if (src & FUEL_SRC_RPM)   new_s[n++] = 'R';
        if (src & FUEL_SRC_SPEED) new_s[n++] = 'S';
        if (src & FUEL_SRC_AFR)   new_s[n++] = 'A';
        new_s[n] = '\0';
        char afr_s[8] = "";
        if (afr_ok) snprintf(afr_s, sizeof(afr_s), "%.2f", d.afr);
        char rpm_per_s[10] = "";
        if (mph >= PHASE_MOVING_MPH && d.rpm >= PHASE_ENGINE_ON_RPM) {
            snprintf(rpm_per_s, sizeof(rpm_per_s), "%.0f", d.rpm / (mph * unit));
        }
        char coolant_s[8] = "";
        if (d.water_temp_valid) snprintf(coolant_s, sizeof(coolant_s), "%.0f", d.water_temp_c);
        char alt_s[10] = "";
        float alt = gps_get_altitude_m();
        if (!isnan(alt)) snprintf(alt_s, sizeof(alt_s), "%.0f", alt);

        ESP_LOGI(TAG, "%s,%.3f,%s,%d,%.1f,%s,%s,%.1f,%s,%s,%.0f,%s,%s,%d",
                 time_s, now_ms / 1000.0, new_s, d.rpm, mph * unit, afr_s,
                 PHASE_NAMES[phase], accel_mph_s * unit, rpm_per_s, coolant_s,
                 d.afr_temp_c, sensor, alt_s, gps_sats_used());
    }
}
