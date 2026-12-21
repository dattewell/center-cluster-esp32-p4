#pragma once
#include <stdbool.h>

// Creates the top-mid per-core CPU load overlay and starts its 1Hz update
// timer. Call once from app_main(), after ui_init().
void cpu_stats_init(void);

// Shows or hides the overlay (Settings > Debug Level). Call with the LVGL lock held.
void cpu_stats_set_visible(bool visible);
