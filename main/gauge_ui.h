#pragma once
#include "lvgl.h"
#include <stdbool.h>

// Describes one gauge's on-screen widgets and angle range, for
// update_gauge_channel() below.
typedef struct {
    lv_obj_t *value_label;
    lv_obj_t *mirror_label; // optional duplicate label on another screen showing the same text, or NULL
    lv_obj_t *needle;
    const char *log_tag;
    int16_t angle_min;
    int16_t angle_max;
    int decimals;   // decimal places shown in the value label
} gauge_channel_t;

// Rotates a needle widget regardless of whether SquareLine currently
// represents it as an lv_image (fast path: lv_image_set_rotation) or a plain
// lv_obj panel (lv_obj_set_style_transform_rotation) - SquareLine has already
// silently converted one needle (ui_RpmD) from the former to the latter, and
// lv_image_set_rotation() on a real lv_obj is NOT a safe no-op: with this
// project's LV_USE_ASSERT_OBJ off, lv_image_t is lv_obj_t plus appended
// fields, so it would write past the end of the smaller lv_obj_t allocation.
// Every needle-rotation call site in this codebase must route through this
// rather than calling either LVGL function directly.
void set_needle_rotation(lv_obj_t *needle, int16_t angle);

// Updates a gauge's value label(s) and needle angle together, but only if the
// displayed value actually changed (avoids redundant redraws every tick).
void update_gauge_channel(const gauge_channel_t *ch, float new_value, int16_t angle);

// Edge-detects a data source going from valid to invalid, so callers can run
// their "blank the display" step exactly once per invalid streak instead of
// every tick. Callers seed their static bool `true` so the very first call
// also forces a blank (clearing SquareLine's design-time placeholder text).
bool valid_state_dropped(bool *was_valid, bool is_valid_now);
