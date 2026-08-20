#include "speedo.h"
#include "gauge_ui.h"
#include "build_config.h"
#include "ui.h"
#include "odometer/odometer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>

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

// km/h gauge angle range, calibrated against the dial artwork. Needle angle
// decreases as speed increases (starts at KMH_NEEDLE_ANGLE_MAX for 0 km/h).
#define KMH_GAUGE_MAX_VALUE     105.0f
#define KMH_NEEDLE_ANGLE_MIN    -590
#define KMH_NEEDLE_ANGLE_MAX    615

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

void update_speedo(float speed_mph, bool has_fix) {
    static int last_speed = -1;
    static bool last_fix = true;

    if (valid_state_dropped(&last_fix, has_fix)) {
        lv_label_set_text(ui_SpeedoValue, "--");
        lv_label_set_text(ui_SpeedV, "--");
        lv_label_set_text(ui_SpeedV2, "--");
        // Needles otherwise stay frozen at whatever angle they last showed
        // (e.g. mid-sweep from demo mode) instead of returning to 0, since
        // the angle update below is skipped entirely once !has_fix returns.
        set_needle_rotation(ui_SpeedoNeedle, SPEEDO_NEEDLE_REST_ANGLE);
        set_needle_rotation(ui_SpeedD, KMH_NEEDLE_ANGLE_MAX);
        last_speed = -1;   // force a redraw once the fix comes back
    }
    if (!has_fix) return;

    if (speed_mph < GPS_MIN_VALID_MPH) speed_mph = 0.0f;
    int speed_int = (int)speed_mph;

    if (speed_int != last_speed) {
        int16_t mph_angle = (int16_t)(SPEEDO_NEEDLE_REST_ANGLE +
            speed_mph * (SPEEDO_NEEDLE_ANGLE_80MPH - SPEEDO_NEEDLE_REST_ANGLE) / 80);
        gauge_channel_t ch = { .value_label = ui_SpeedoValue, .mirror_label = NULL, .needle = ui_SpeedoNeedle, .log_tag = "Mph_Speed", .angle_min = SPEEDO_NEEDLE_REST_ANGLE, .angle_max = SPEEDO_NEEDLE_ANGLE_80MPH, .decimals = 0 };
        update_gauge_channel(&ch, speed_mph, mph_angle);

        int speed_kmh = (int)(speed_mph * 1.609344f);
        int16_t kmh_angle = (int16_t)(KMH_NEEDLE_ANGLE_MAX
            + speed_kmh * (KMH_NEEDLE_ANGLE_MIN - KMH_NEEDLE_ANGLE_MAX) / KMH_GAUGE_MAX_VALUE);
        gauge_channel_t ch2 = { .value_label = ui_SpeedV, .mirror_label = ui_SpeedV2, .needle = ui_SpeedD, .log_tag = "Kmh_Speed", .angle_min = KMH_NEEDLE_ANGLE_MIN, .angle_max = KMH_NEEDLE_ANGLE_MAX, .decimals = 0 };
        update_gauge_channel(&ch2, speed_kmh, kmh_angle );

        last_speed = speed_int;
    }
}

// Updates one odometer digit label, but only if it differs from what's
// currently shown.
static void update_odo_if_needed(lv_obj_t *label, int digit) {
    char new_value[2] = { (char)('0' + digit), '\0' };
    const char *old_text = lv_label_get_text(label);
    if (strcmp(old_text, new_value) != 0) {
        #if ENABLE_LOGS
            ESP_LOGI(TAG_ODOMETER, "old_text=%s new_value=%s", old_text, new_value);
        #endif
        lv_label_set_text(label, new_value);
    }
}

void update_odometer(int miles) {
    static int last_miles = -1;
    if (miles != last_miles) {
        last_miles = miles;
        #if ENABLE_LOGS
            ESP_LOGI(TAG_ODOMETER, "miles=%d", miles);
        #endif    // Loop through each of the 6 odometer labels and update them with the corresponding digit
        lv_obj_t *odo_labels[6] = {
            ui_Odometer1, ui_Odometer2, ui_Odometer3, ui_Odometer4, ui_Odometer5, ui_Odometer6
        };
        int divisor = 100000;  // hundred-thousands down to units
        for (int i = 0; i < 6; i++) {
            update_odo_if_needed(odo_labels[i], (miles / divisor) % 10);
            divisor /= 10;
        }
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
