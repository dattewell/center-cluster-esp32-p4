#include "speedo.h"
#include "gauge_ui.h"
#include "build_config.h"
#include "ui.h"
#include "odometer/odometer.h"
#include "display_units.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include "debug_level.h"

static const char *TAG_ODOMETER = "ODOMETER";

//-------------Speedo (mph) needle angles-------------//
// Matches the initial lv_image_set_rotation() set on ui_SpeedoNeedle in ui_MainSpeedo.c (0 mph rest position).
#define SPEEDO_NEEDLE_REST_ANGLE   (-670)
// How far the sweep rotates from rest before returning; sign/magnitude tuned by eye
// against the dial artwork to land near the 80 mph mark, since this needle has no
// existing mph->angle calibration to derive it from.
#define SPEEDO_SWEEP_ANGLE_DELTA   (2455)
// Needle angle at 80 mph (the top of the dial's marked scale) for live gauge
// readings - distinct from SPEEDO_SWEEP_ANGLE_DELTA above, which deliberately
// overshoots past this for the boot-time sweep flourish.
#define SPEEDO_NEEDLE_ANGLE_80MPH  (2110)
//------------------------------------------------------//

//-------------Speedo (km/h) needle scale-------------//
// For ui_MainBackgroundKM. Same 0 position as the mph dial; the slope is a
// straight-line fit to the major ticks (20...140 km/h) measured off
// gauge_backgroundkm.png (2.085 deg per km/h), not yet checked on the unit.
#define SPEEDO_KMH_ANGLE_PER_KMH   (20.85f)
#define SPEEDO_KMH_DIAL_MAX        (140.0f)   // last marked tick
//------------------------------------------------------//

#define KMH_PER_MPH       1.609344f
#define METERS_PER_MILE   1609.344

// LVGL animation exec callback: applies the current animated angle to the needle.
static void speedo_needle_angle_anim_cb(void *obj, int32_t angle) {
    set_needle_rotation((lv_obj_t *)obj, (int16_t)angle);
}

void start_speedo_boot_sweep(void) {
    // One animation with playback: sweeps out over half the time, then LVGL
    // automatically reverses back to the start value over the other half.
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, ui_SpeedoNeedle);
    lv_anim_set_exec_cb(&a, speedo_needle_angle_anim_cb);
    lv_anim_set_values(&a, SPEEDO_NEEDLE_REST_ANGLE, SPEEDO_SWEEP_ANGLE_DELTA);
    lv_anim_set_time(&a, 1750);
    lv_anim_set_playback_time(&a, 1750);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_in_out);
    lv_anim_start(&a);
}

// How quickly the shown speed catches up with a new GPS reading. update_speedo()
// runs every 10 ms (gauge_timer) and each time moves the shown speed this
// fraction of the remaining gap: about 63% of the way in 150 ms, and
// effectively there by the next fix 200 ms later. The needle therefore glides
// between fixes instead of jumping once per fix.
#define SPEEDO_SMOOTHING   0.065f

static int16_t clamp_angle(float angle, int16_t lo, int16_t hi) {
    if (angle < lo) return lo;
    if (angle > hi) return hi;
    return (int16_t)angle;
}

void update_speedo(float speed_mph, bool has_fix) {
    static bool last_fix = true;
    static float shown_mph = 0.0f;          // smoothed speed actually drawn
    static int16_t last_angle = INT16_MIN;
    static bool last_kmh = false;

    // Units changed in Settings: redraw the needle against the new dial.
    bool kmh = display_speed_kmh();
    if (kmh != last_kmh) {
        last_kmh = kmh;
        last_angle = INT16_MIN;
    }

    if (valid_state_dropped(&last_fix, has_fix)) {
        lv_label_set_text(ui_SpeedoValue, "--");
        lv_label_set_text(ui_SpeedV2, "--");
        // Park the needle at 0 while there is no fix (otherwise it stays
        // wherever it was, e.g. mid-sweep from demo mode).
        set_needle_rotation(ui_SpeedoNeedle, SPEEDO_NEEDLE_REST_ANGLE);
        shown_mph = 0.0f;
        last_angle = SPEEDO_NEEDLE_REST_ANGLE;
    }
    if (!has_fix) return;

    // Below GPS_MIN_VALID_MPH is GPS noise, not movement.
    float target_mph = (speed_mph < GPS_MIN_VALID_MPH) ? 0.0f : speed_mph;
    shown_mph += (target_mph - shown_mph) * SPEEDO_SMOOTHING;
    if (target_mph == 0.0f && shown_mph < 0.5f) shown_mph = 0.0f;   // settle exactly on 0

    // Needle: moved whenever the angle changes by at least 0.1 degree, so
    // it glides rather than stepping 1 unit at a time. Each dial has its own
    // scale, so the angle comes from whichever unit is shown.
    float shown_kmh = shown_mph * KMH_PER_MPH;
    int16_t angle;
    if (kmh) {
        angle = clamp_angle(SPEEDO_NEEDLE_REST_ANGLE + shown_kmh * SPEEDO_KMH_ANGLE_PER_KMH,
            SPEEDO_NEEDLE_REST_ANGLE,
            (int16_t)(SPEEDO_NEEDLE_REST_ANGLE + SPEEDO_KMH_DIAL_MAX * SPEEDO_KMH_ANGLE_PER_KMH));
    } else {
        angle = clamp_angle(SPEEDO_NEEDLE_REST_ANGLE +
            shown_mph * (SPEEDO_NEEDLE_ANGLE_80MPH - SPEEDO_NEEDLE_REST_ANGLE) / 80.0f,
            SPEEDO_NEEDLE_REST_ANGLE, SPEEDO_NEEDLE_ANGLE_80MPH);
    }
    if (angle != last_angle) {
        set_needle_rotation(ui_SpeedoNeedle, angle);
        last_angle = angle;
    }

    // Numbers: whole units, taken from the same smoothed speed so they always
    // agree with the needle. Both screens show the chosen unit.
    char buf[8];
    snprintf(buf, sizeof(buf), "%d", (int)((kmh ? shown_kmh : shown_mph) + 0.5f));
    set_label_if_changed(ui_SpeedoValue, buf);
    set_label_if_changed(ui_SpeedV2, buf);
}

// Updates one odometer digit label, but only if it differs from what's
// currently shown.
static void update_odo_if_needed(lv_obj_t *label, int digit) {
    char new_value[2] = { (char)('0' + digit), '\0' };
    const char *old_text = lv_label_get_text(label);
    if (strcmp(old_text, new_value) != 0) {
        #if ENABLE_LOGS
            LOG_NOISY(TAG_ODOMETER, "old_text=%s new_value=%s", old_text, new_value);
        #endif
        lv_label_set_text(label, new_value);
    }
}

void update_odometer(uint64_t meters) {
    static int last_shown = -1;
    static bool last_km = false;

    bool km = display_odo_km();
    int shown = (int)((double)meters / (km ? 1000.0 : METERS_PER_MILE) + 0.5);
    if (shown == last_shown && km == last_km) return;
    last_shown = shown;
    last_km = km;

    #if ENABLE_LOGS
        LOG_NOISY(TAG_ODOMETER, "%s=%d", km ? "km" : "miles", shown);
    #endif
    // Each of the 6 labels shows one digit, hundred-thousands down to units.
    lv_obj_t *odo_labels[6] = {
        ui_Odometer1, ui_Odometer2, ui_Odometer3, ui_Odometer4, ui_Odometer5, ui_Odometer6
    };
    int divisor = 100000;
    for (int i = 0; i < 6; i++) {
        update_odo_if_needed(odo_labels[i], (shown / divisor) % 10);
        divisor /= 10;
    }
}

void save_miles_task(void *arg) {
    // Persisting every meter would wear NVS quickly.  The odometer module only
    // commits after its distance threshold, and this task gives it regular
    // chances to do that work.
    while (1) {
        odometer_periodic_save();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}
