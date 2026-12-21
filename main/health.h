#pragma once
#include <stdbool.h>

// Heartbeat health check (added 2026-12-21, after log 0145: the screen froze
// for 2 minutes while serial logging carried on, and the SD log stopped at
// the same moment).
//
// Each watched task calls its beat function every time round its loop. A
// monitor task checks the beats every HEALTH_CHECK_PERIOD_MS:
//   - LVGL beat (gauge_timer, every 10 ms) stops for HEALTH_LVGL_STALL_MS:
//     the screen is frozen. That covers an LVGL hang and a dead MIPI-DSI
//     link alike - the display adapter blocks the LVGL task forever when
//     DSI frame-done interrupts stop. Saves the reason to NVS, then
//     aborts so a coredump records where the LVGL task was stuck.
//   - SD log writer beat stops for HEALTH_SD_STALL_MS: the card or its
//     driver has hung. Logged (to serial - the SD file is what's stuck),
//     but no restart: the dash still works without its debug log.
// The next boot prints the saved reason into the new SD log.

// Call from gauge_timer() on the LVGL task. The first call also subscribes
// the LVGL task to the task watchdog, as a backstop if the monitor itself
// can't run.
void health_lvgl_beat(void);

// Call from the debug log writer task, once per loop.
void health_sd_beat(void);

// Prints why the health check restarted the dash last time, if it did, then
// clears it. Call once at boot, after the SD log has started.
void health_report_last_restart(void);

// Starts the monitor task. Call after the UI is built.
void health_monitor_start(void);
