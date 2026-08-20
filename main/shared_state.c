#include "shared_state.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static gauge_data_t g_gauge_data;

// Guards every field above. Written by adc_task/gps_task/afr_task/demo_task
// (all pinned to core 1) and read every 10ms by gauge_timer, which runs on
// taskLVGL (pinned to core 0) - a plain spinlock (not a FreeRTOS mutex, cf.
// odometer.c's odo_mutex) is the right tool here since every critical
// section below is a short, non-blocking memory access with no flash/file
// I/O in it. Before the two sides were pinned to separate cores this was
// only an occasional race; the pinning made it a guaranteed one.
static portMUX_TYPE g_gauge_data_mux = portMUX_INITIALIZER_UNLOCKED;

// Snapshots the whole struct under one critical section so a reader always
// sees a single, self-consistent instant of all fields together, rather than
// a mix of old and new values from a writer that ran mid-read.
gauge_data_t gauge_data_snapshot(void) {
    gauge_data_t copy;
    taskENTER_CRITICAL(&g_gauge_data_mux);
    copy = g_gauge_data;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
    return copy;
}

// Named setters for g_gauge_data's writer side, one per field grouping that
// needs to change together - naming the "lock, write, unlock" pattern once
// instead of repeating it at every call site (each of which would otherwise
// need to independently remember both the lock and which fields it's safe to
// group into one critical section). Callers still decide their own
// !g_demo_mode gating around these; that's a per-writer policy, not part of
// what the lock is protecting.
void gauge_data_set_speed_mph(float speed_mph) {
    taskENTER_CRITICAL(&g_gauge_data_mux);
    g_gauge_data.speed_mph = speed_mph;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
}

void gauge_data_set_rpm(int rpm) {
    taskENTER_CRITICAL(&g_gauge_data_mux);
    g_gauge_data.rpm = rpm;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
}

void gauge_data_set_water_temp_valid(bool valid) {
    taskENTER_CRITICAL(&g_gauge_data_mux);
    g_gauge_data.water_temp_valid = valid;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
}

void gauge_data_set_water_temp_c(float water_temp_c) {
    taskENTER_CRITICAL(&g_gauge_data_mux);
    g_gauge_data.water_temp_c = water_temp_c;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
}

// afr_task's afr/afr_temp_c pair is set together under one critical section
// (rather than as two separate gauge_data_set_* calls) so a reader's snapshot
// can never see one updated without the other - update_afr_status() consumes
// both together every tick.
void gauge_data_set_afr_pair(bool afr_valid, float afr,
                              bool temp_valid, float afr_temp_c) {
    taskENTER_CRITICAL(&g_gauge_data_mux);
    if (afr_valid)  g_gauge_data.afr = afr;
    if (temp_valid) g_gauge_data.afr_temp_c = afr_temp_c;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
}

// demo_task replaces all six fields together as one synthetic "frame" - takes
// the already-computed struct so the critical section is just a single
// assignment, not six.
void gauge_data_set_all(const gauge_data_t *data) {
    taskENTER_CRITICAL(&g_gauge_data_mux);
    g_gauge_data = *data;
    taskEXIT_CRITICAL(&g_gauge_data_mux);
}

volatile bool g_afr_enabled = false;
volatile bool g_demo_mode = false;

bool afr_should_display_enabled(void) {
    return g_afr_enabled || g_demo_mode;
}
