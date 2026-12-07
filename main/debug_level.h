#pragma once
#include "esp_log.h"

// The Settings screen's "Debug Level" dropdown (ui_DebugLevel). The choice is
// saved in NVS and survives a reboot. It takes effect immediately.
//
//                         No Debug        Informational    Full Debug
//   GPS debug text        hidden          hidden           shown
//   CPU stats label       hidden          hidden           shown
//   Log (serial + SD)     warnings and    key lines        everything, including
//                         errors only                      LOG_NOISY lines
//
// The log level is the ESP-IDF one, so it changes the serial monitor as well
// as the SD card log.
//
// The values match the dropdown's option order in SquareLine - keep them in
// that order.
typedef enum {
    DEBUG_LEVEL_NONE = 0,
    DEBUG_LEVEL_INFO = 1,
    DEBUG_LEVEL_FULL = 2,
} debug_level_t;

// Level used when nothing has been saved yet.
#define DEBUG_LEVEL_DEFAULT  DEBUG_LEVEL_INFO

debug_level_t debug_level_get(void);

// Loads the saved level, applies it and wires up the dropdown. Call with the
// LVGL lock held, after ui_state_init() and cpu_stats_init().
void debug_level_init(void);

// For log lines that repeat every second or every reading (RPM, speed, GPS,
// temperatures...). They only print at Full Debug.
#define LOG_NOISY(tag, fmt, ...)                                    \
    do {                                                            \
        if (debug_level_get() >= DEBUG_LEVEL_FULL) {                \
            ESP_LOGI(tag, fmt, ##__VA_ARGS__);                      \
        }                                                           \
    } while (0)
