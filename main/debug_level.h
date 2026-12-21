#pragma once
#include "esp_log.h"

// The Settings screen's "Debug Level" dropdown (ui_DebugLevel). The choice is
// saved in NVS and survives a reboot. It takes effect immediately.
//
//                      No Debug      Informational  Full Debug     Full Debug Excl GPS   Fuel Check
//   GPS debug text     hidden        hidden         shown          hidden                hidden
//   CPU stats label    hidden        hidden         shown          shown                 hidden
//   Log (serial + SD)  warnings and  key lines      everything     everything except the as Informational,
//                      errors only                  (LOG_NOISY     GPS repeats (LOG_NOISY plus a FUEL line
//                                                   and LOG_GPS)   yes, LOG_GPS no)      per new reading
//
// Excl GPS exists because the raw GPS bytes and per-fix status lines were
// over 40% of a Full Debug log (2026-12-20). Fuel Check (2026-12-20) logs
// RPM / speed / AFR for tuning, see fuel_check.c; the other repeating lines
// are left out so the fuel lines are easy to pick out.
//
// The log level is the ESP-IDF one, so it changes the serial monitor as well
// as the SD card log.
//
// The values are the dropdown's option order (DEBUG_LEVEL_OPTIONS in
// debug_level.c) and are saved in NVS, so only ever add new ones at the end.
typedef enum {
    DEBUG_LEVEL_NONE = 0,
    DEBUG_LEVEL_INFO = 1,
    DEBUG_LEVEL_FULL = 2,
    DEBUG_LEVEL_FULL_EXCL_GPS = 3,
    DEBUG_LEVEL_FUEL_CHECK = 4,
    DEBUG_LEVEL_LAST = DEBUG_LEVEL_FUEL_CHECK,   // highest valid saved value
} debug_level_t;

// Level used when nothing has been saved yet.
#define DEBUG_LEVEL_DEFAULT  DEBUG_LEVEL_INFO

debug_level_t debug_level_get(void);

// Loads the saved level, applies it and wires up the dropdown. Call with the
// LVGL lock held, after ui_state_init() and cpu_stats_init().
void debug_level_init(void);

// For log lines that repeat every second or every reading (RPM, speed,
// temperatures...). They print at Full Debug and Full Debug Excl GPS.
#define LOG_NOISY(tag, fmt, ...)                                    \
    do {                                                            \
        debug_level_t lvl_ = debug_level_get();                     \
        if (lvl_ == DEBUG_LEVEL_FULL || lvl_ == DEBUG_LEVEL_FULL_EXCL_GPS) { \
            ESP_LOGI(tag, fmt, ##__VA_ARGS__);                      \
        }                                                           \
    } while (0)

// For the GPS lines that repeat many times a second (raw bytes, status per
// fix). They print at Full Debug only.
#define LOG_GPS(tag, fmt, ...)                                      \
    do {                                                            \
        if (debug_level_get() == DEBUG_LEVEL_FULL) {                \
            ESP_LOGI(tag, fmt, ##__VA_ARGS__);                      \
        }                                                           \
    } while (0)
