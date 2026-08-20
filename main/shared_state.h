#pragma once
#include <stdint.h>
#include <stdbool.h>

// Cross-task sensor data bus. Every producer task (adc_task, gps_task,
// afr_task, demo_task) writes through the setters below; gauge_timer reads a
// consistent snapshot via gauge_data_snapshot(). See shared_state.c for why
// this needs locking at all.
typedef struct {
    float water_temp_c;
    bool  water_temp_valid;  // false when the sender reads as disconnected - see TEMP_OPEN_MV/TEMP_SHORT_MV
    float afr;
    float afr_temp_c;   // wideband sensor cell temperature - drives update_afr_status()
    float speed_mph;
    int   rpm;
} gauge_data_t;

gauge_data_t gauge_data_snapshot(void);

void gauge_data_set_speed_mph(float speed_mph);
void gauge_data_set_rpm(int rpm);
void gauge_data_set_water_temp_valid(bool valid);
void gauge_data_set_water_temp_c(float water_temp_c);
void gauge_data_set_afr_pair(bool afr_valid, float afr, bool temp_valid, float afr_temp_c);
void gauge_data_set_all(const gauge_data_t *data);

// True once the AFR sensor's power (BTS7004) and UART level shifters are
// enabled - set by afr_update_power_gate() (afr.c), read by afr_task().
// Deliberately NOT touched by demo mode - reflects the real, physical heater
// GPIO state, driven only by real RPM, regardless of what's on screen.
extern volatile bool g_afr_enabled;

// Runtime demo-mode toggle (ui_DemoSwitch on the Settings screen, wired via
// demo_switch_value_changed_cb() in demo.c). Always starts false -
// deliberately not persisted to NVS, so a power cycle never leaves the dash
// stuck showing synthetic swept values instead of real sensor data.
extern volatile bool g_demo_mode;

// The AFR gauge should render as "active" both when the sensor is genuinely
// powered (g_afr_enabled) and while demo mode is sweeping it for a bench
// test - but demo mode must never touch g_afr_enabled itself, since that
// also drives the real PROFET heater GPIO.
bool afr_should_display_enabled(void);
