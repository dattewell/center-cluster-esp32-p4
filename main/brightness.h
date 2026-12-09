#pragma once
#include <stdbool.h>

// Headlight sense is HEADLIGHT_GPIO (pins.h), active LOW per the H11L1 opto
// (U6): HIGH = headlights off, LOW = on. Direction/pull is set up once in
// app_main(); update_brightness() below does the actual reading.

// Reads the debounced headlight state and smoothly ramps display brightness
// between day/night levels. Called every gauge_timer tick (10ms).
void update_brightness(void);

// Debounced headlight state (true = on), as used for dimming. Starts false.
bool brightness_headlights_on(void);

// Loads persisted day/night brightness into the runtime globals, falling
// back to the compiled-in defaults if nothing's been saved yet. Must run
// after ui_state_init() (shares its NVS handle) and before the first
// update_brightness() call.
void brightness_prefs_load(void);

// Syncs the ui_Daytime/ui_Nightime sliders to the loaded/default values and
// wires their change/release event callbacks. Call once from app_main(),
// after brightness_prefs_load() and while still holding the LVGL lock.
void brightness_ui_init(void);
