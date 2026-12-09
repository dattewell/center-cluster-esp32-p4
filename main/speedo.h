#pragma once
#include <stdbool.h>
#include <stdint.h>

// Below this, GPS speed noise is treated as stationary rather than real
// movement - used both for display de-jittering (update_speedo() below) and
// to gate odometer distance accumulation against jitter (gps.c's gps_task).
#define GPS_MIN_VALID_MPH 3.0f

// Plays the boot-time speedometer needle sweep (rest -> swept angle -> rest).
void start_speedo_boot_sweep(void);

// Refreshes the speed labels (both screens) and the MainSpeedo needle in the
// unit chosen in Settings1 (display_units.h). Shows "--" on both while
// GPS has no fix, since a stale/zero speed reading would otherwise look like
// a real value; and de-jitters near-zero GPS noise by treating anything
// below GPS_MIN_VALID_MPH as stationary.
void update_speedo(float speed_mph, bool has_fix);

// Refreshes the six odometer digit labels in miles or km (Settings1 >
// Odometer, display_units.h), but only if the shown value or unit changed.
void update_odometer(uint64_t meters);

// Periodically flushes the odometer's accumulated distance to NVS (the
// odometer module itself throttles the actual write to its own distance
// interval - this task just gives it regular chances to check).
void save_miles_task(void *arg);
