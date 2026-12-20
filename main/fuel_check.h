#pragma once

// "Fuel Check" debug level (Settings > Debug Level): logs RPM, speed, AFR and
// the context needed to read them, 5 times a second, plus a per-minute
// summary of average AFR in each driving phase. See fuel_check.c for the
// line format.
//
// Background task. Idle (one check every 500 ms) unless the debug level is
// DEBUG_LEVEL_FUEL_CHECK. Start it after the sensor tasks.
void fuel_check_task(void *arg);
