#pragma once
#include <stdint.h>
#include <stdbool.h>

// The odometer is kept in metres; this converts for a miles display.
#define METERS_PER_MILE  1609.344

// Open NVS and restore the newest valid odometer record.
void odometer_init(void);

// Add traveled distance to the in-memory odometer.  Persistence is handled by
// odometer_periodic_save() or odometer_force_save().
void odometer_add_meters(uint32_t meters);

// Replace the total (e.g. from the Set Odo screen) and save it straight away.
// Values of 1,000,000 or more (miles or km, see odometer_set_unit_km()) roll
// over, as when driving.
void odometer_set_meters(uint64_t meters);

// Sets the rollover point: 1,000,000 km if true, 1,000,000 miles if false
// (the default). Follows Settings1 > Odometer (display_units.c). A total
// already past 1,000,000 km is rolled over and saved straight away.
void odometer_set_unit_km(bool km);

// Save only after the configured distance interval to limit flash wear.
void odometer_periodic_save(void);

// FreeRTOS task: calls odometer_periodic_save() every 3 s. Started from
// app_main().
void odometer_save_task(void *arg);

// Immediately commit the current odometer value to NVS.
void odometer_force_save(void);

// Total distance in metres. Convert only for display (speedo.c, odo_set.c).
uint64_t odometer_get_meters(void);
