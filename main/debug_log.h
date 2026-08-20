#pragma once

// Copies a pending flash core dump out to a uniquely-numbered file on the SD
// card (if mounted), then erases it from flash. Call once from app_main(),
// after a successful bsp_sdcard_mount().
void relay_coredump_to_sd(void);

// Starts tee-ing every ESP_LOGx line to a uniquely-numbered file on the SD
// card, in addition to the normal UART console. Call once from app_main(),
// after a successful bsp_sdcard_mount() - only compiled when ENABLE_LOGS.
void debug_log_to_sd_init(void);
