#pragma once

// Crash-dump relay + debug-log-tee to the SD card (see debug_log.c).
// Set to 0 to build without any SD card access.
#define SD_FEATURES_ENABLED 1

// The ESP32-P4 has two CPU cores. Drawing the screen (LVGL) is kept on core 0
// and everything that reads sensors or writes flash/SD is kept on core 1, so
// slow I/O can never make the needles stutter. Every task this firmware
// creates is pinned to one of these. (The ESP-IDF Wi-Fi and HTTP server
// start their own internal tasks, which choose their own core.)
#define CORE_DISPLAY     0
#define CORE_SENSORS     1
