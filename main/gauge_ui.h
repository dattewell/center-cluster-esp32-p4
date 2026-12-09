#pragma once
#include "lvgl.h"
#include <stdbool.h>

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

// Sets a label's text only if it differs from what's shown (redrawing costs
// time, and most callers run every 10 ms gauge_timer tick). Returns true if
// the text changed.
bool set_label_if_changed(lv_obj_t *label, const char *text);

// Edge-detects a data source going from valid to invalid, so callers can run
// their "blank the display" step exactly once per invalid streak instead of
// every tick. Callers seed their static bool `true` so the very first call
// also forces a blank (clearing SquareLine's design-time placeholder text).
bool valid_state_dropped(bool *was_valid, bool is_valid_now);
