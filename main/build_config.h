#pragma once

// Build/feature flags shared across every subsystem module.
#define ENABLE_LOGS true

// Crash-dump relay + debug-log-tee to the SD card (see debug_log.c). Was
// temporarily disabled (2026-08-12) while isolating a taskLVGL deadlock in
// lv_draw_add_task - root cause was LV_MEM_SIZE exhaustion (see lv_conf.h),
// unrelated to this code. Re-enabled now that's fixed.
#define SD_FEATURES_ENABLED 1
