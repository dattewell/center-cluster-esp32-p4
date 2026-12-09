#pragma once
#include <stdbool.h>

// Display backlight: day/night levels from the ui_Daytime/ui_Nightime
// sliders (saved in NVS), switched by headlights_on() (headlights.h).

// Smoothly ramps display brightness between the day/night levels when the
// headlight state changes. Called every gauge_timer tick (10ms), after
// headlights_update().
void update_brightness(void);

// Loads persisted day/night brightness into the runtime globals, falling
// back to the compiled-in defaults if nothing's been saved yet. Must run
// after ui_state_init() (shares its NVS handle) and before the first
// update_brightness() call.
void brightness_prefs_load(void);

// Syncs the ui_Daytime/ui_Nightime sliders to the loaded/default values and
// wires their change/release event callbacks. Call once from app_main(),
// after brightness_prefs_load() and while still holding the LVGL lock.
void brightness_ui_init(void);
