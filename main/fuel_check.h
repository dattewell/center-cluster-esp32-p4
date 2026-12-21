#pragma once

#include <stdint.h>

// "Fuel Check" debug level (Settings > Debug Level): logs RPM, speed, AFR and
// the context needed to read them each time one of them updates, plus a per-minute
// summary of average AFR in each driving phase. See fuel_check.c for the
// line format.
//
// Background task. Idle (one check every 500 ms) unless the debug level is
// DEBUG_LEVEL_FUEL_CHECK. Start it before the sensor tasks so it doesn't
// miss their first readings (notifications before it starts are ignored).
void fuel_check_task(void *arg);

// Reading sources, for fuel_check_notify().
#define FUEL_SRC_RPM    (1u << 0)
#define FUEL_SRC_SPEED  (1u << 1)
#define FUEL_SRC_AFR    (1u << 2)

// Called by a producer task right after it publishes a new reading to the
// shared gauge data. Cheap and non-blocking; does nothing unless Fuel Check
// is the selected debug level.
void fuel_check_notify(uint32_t sources);
