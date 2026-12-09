#pragma once
#include <stdbool.h>

//-------------RPM (coil/distributor via H11L1 optoisolator) - GPIO 47-------------//
#define RPM_PULSE_GPIO       47
#define RPM_PULSES_PER_REV   2      // 4-cyl, 4-stroke: cylinders / 2
#define RPM_SAMPLE_MS        50     // how often a fresh RPM figure is published for the display

// RPM dial angle range, calibrated against the dial artwork. Max value also
// shared with demo.c's synthetic sweep.
#define RPM_NEEDLE_ANGLE_0RPM     (-1300)
#define RPM_NEEDLE_ANGLE_MAX_RPM  (1300)
#define RPM_DIAL_MAX_RPM          6000
//----------------------------------------------------------------------------------//

// Water temp gauge angle range, calibrated against the dial artwork. Min/max
// values also shared with demo.c's synthetic sweep.
#define TEMP_GAUGE_MIN_VALUE     40.0f
#define TEMP_GAUGE_MAX_VALUE     120.0f

// One-time ADC1 unit + calibration-scheme init. Call once from app_main(),
// before rpm_init()/adc_task().
void adc_global_init(void);

// Sets up GPIO47 to time the gap between ignition sparks, which is what RPM
// is worked out from. Call once from app_main().
void rpm_init(void);

// Main analog/pulse acquisition loop: samples coolant temp and RPM on their
// own cadences, updates the shared gauge data bus, and drives the AFR power
// gate from each fresh RPM sample.
void adc_task(void *arg);

// Refreshes the RPM needle from the latest sample.
void update_rpm(int rpm);

// Refreshes the coolant temp label (0 dp) and thermometer (column height,
// position and colour band), or shows "--" and a grey, empty column while
// the sender reads as disconnected.
void update_water_temp(float new_value, bool valid);
