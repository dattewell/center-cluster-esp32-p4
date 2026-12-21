#pragma once
#include <stdint.h>

// Copies a pending flash core dump out to a uniquely-numbered file on the SD
// card (if mounted), then erases it from flash. Call once from app_main(),
// after a successful bsp_sdcard_mount().
void relay_coredump_to_sd(void);

// File name (no folder) of the debug log being written this boot, or "" if
// there isn't one. Anything deleting files from the card must skip it: the
// file is open, and writing to a deleted file damages the card's file system.
const char *debug_log_current_name(void);

// Closes the debug log file (lines logged meanwhile are dropped), and opens
// a new numbered one. Used around formatting the card (wifi_files.c).
void debug_log_suspend(void);
void debug_log_resume(void);

// Starts tee-ing every ESP_LOGx line to a uniquely-numbered file on the SD
// card, in addition to the normal UART console. Call once from app_main(),
// after a successful bsp_sdcard_mount().
void debug_log_to_sd_init(void);

// Lines not written to the SD card because the writer fell behind (queue
// full) since the last reset. Shown in Fuel Check's per-minute summary.
uint32_t debug_log_dropped(void);
void debug_log_reset_dropped(void);
