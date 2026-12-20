// RPM needle and coolant temperature (label + thermometer) on the RPMAFR
// screen. sensors.c measures; this only draws what it is given. Called from
// gauge_timer on the LVGL task.
#include "engine_display.h"
#include "sensors.h"
#include "gauge_ui.h"
#include "day_night.h"
#include "ui.h"
#include "esp_timer.h"
#include <stdint.h>
#include <stdio.h>
#include "debug_level.h"

//------------------- coolant thermometer (RPMAFR screen) -------------------//
// ui_Temp1 is the column, ui_Temp2 the bulb. Colour bands decided 2026-12-09
// (CLAUDE.md Sec.14 #4): red starts at the same point as the voice alert.
#define TEMP_BAND_OK_C        60.0f    // below: cold (blue)
#define TEMP_BAND_HOT_C       95.0f    // from here: hot (yellow)
#define TEMP_BAND_VERY_HOT_C  100.0f   // above: very hot (red)

#define TEMP_COLOR_COLD       0x1E88E5
#define TEMP_COLOR_OK         0x14A604
#define TEMP_COLOR_HOT        0xF5D000
#define TEMP_COLOR_HOT_DAY    0xB07800  // yellow is too faint on the day palette's cream
#define TEMP_COLOR_VERY_HOT   0xF80303
#define TEMP_COLOR_NO_READING 0x606060  // sender open/shorted

// Column geometry: height is proportional to temperature, 0 px at 0 C up to
// TEMP_BAR_MAX_PX at TEMP_BAR_MAX_C (55 C -> 50 px). Its centre moves from
// y=250 at 0 C to y=200 at 110 C (225 at 55 C) - so the bottom edge stays
// fixed and the column grows upwards.
#define TEMP_BAR_MAX_C        110.0f
#define TEMP_BAR_MAX_PX       100
#define TEMP_BAR_Y_AT_0C      250

// At or above this the column and bulb blink, TEMP_BLINK_MS on / off.
#define TEMP_BLINK_FROM_C     100.0f
#define TEMP_BLINK_MS         500

static uint32_t temp_band_color(float temp_c) {
    if (temp_c < TEMP_BAND_OK_C)        return TEMP_COLOR_COLD;
    if (temp_c < TEMP_BAND_HOT_C)       return TEMP_COLOR_OK;
    if (temp_c <= TEMP_BAND_VERY_HOT_C) return day_night_is_day() ? TEMP_COLOR_HOT_DAY : TEMP_COLOR_HOT;
    return TEMP_COLOR_VERY_HOT;
}

static void update_temp_thermometer(float temp_c, bool valid) {
    static int last_height = -1;
    static uint32_t last_color = UINT32_MAX;

    int height = 0;
    if (valid) {
        float t = temp_c;
        if (t < 0.0f) t = 0.0f;
        if (t > TEMP_BAR_MAX_C) t = TEMP_BAR_MAX_C;
        height = (int)(t * TEMP_BAR_MAX_PX / TEMP_BAR_MAX_C + 0.5f);
    }
    if (height != last_height) {
        lv_obj_set_height(ui_Temp1, height);
        // y = 250 - height/2: 250 at 0 C, 225 at 55 C, 200 at 110 C.
        lv_obj_set_y(ui_Temp1, TEMP_BAR_Y_AT_0C - height / 2);
        last_height = height;
    }

    uint32_t color = valid ? temp_band_color(temp_c) : TEMP_COLOR_NO_READING;
    if (color != last_color) {
        lv_obj_set_style_bg_color(ui_Temp1, lv_color_hex(color), LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_bg_color(ui_Temp2, lv_color_hex(color), LV_PART_MAIN | LV_STATE_DEFAULT);
        last_color = color;
    }

    // Blink while at/over TEMP_BLINK_FROM_C; otherwise always shown.
    static bool shown = true;
    bool want_shown = true;
    if (valid && temp_c >= TEMP_BLINK_FROM_C) {
        int64_t now_ms = esp_timer_get_time() / 1000;
        want_shown = (now_ms / TEMP_BLINK_MS) % 2 == 0;
    }
    if (want_shown != shown) {
        lv_obj_set_hidden(ui_Temp1, !want_shown);
        lv_obj_set_hidden(ui_Temp2, !want_shown);
        shown = want_shown;
    }
}

void update_water_temp(float new_value, bool valid) {
    static bool last_valid = true;

    update_temp_thermometer(new_value, valid);

    if (valid_state_dropped(&last_valid, valid)) {
        lv_label_set_text(ui_TempV2, "--");
    }
    if (!valid) return;

    char buf[12];
    snprintf(buf, sizeof(buf), "%.0f", new_value);
    if (set_label_if_changed(ui_TempV2, buf)) {
        LOG_NOISY("TEMP", "value=%.0f", new_value);
    }
}

void update_rpm(int rpm) {
    static int16_t last_angle = INT16_MIN;

    int32_t angle = RPM_NEEDLE_ANGLE_0RPM +
        (int32_t)rpm * (RPM_NEEDLE_ANGLE_MAX_RPM - RPM_NEEDLE_ANGLE_0RPM) / RPM_DIAL_MAX_RPM;
    if (angle < RPM_NEEDLE_ANGLE_0RPM)    angle = RPM_NEEDLE_ANGLE_0RPM;
    if (angle > RPM_NEEDLE_ANGLE_MAX_RPM) angle = RPM_NEEDLE_ANGLE_MAX_RPM;

    if (angle != last_angle) {
        set_needle_rotation(ui_RpmD, (int16_t)angle);
        last_angle = (int16_t)angle;
    }
}
