#pragma once
#include <stdbool.h>

// Headlight sense: HEADLIGHT_GPIO (pins.h, GPIO50), active LOW through the
// H11L1 opto U6 - HIGH = headlights off, LOW = on (CLAUDE.md Sec.6).
// Debounced here once; brightness.c (backlight) and day_night.c (RPMAFR
// palette) both follow the result.

// Sets up the input pin. Call once from app_main().
void headlights_init(void);

// Reads the pin and updates the debounced state. Call every gauge_timer tick,
// before update_brightness() and day_night_update().
void headlights_update(void);

// Debounced headlight state (true = on). Starts false (day) until the first
// debounced reading says otherwise.
bool headlights_on(void);
