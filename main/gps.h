#pragma once
#include "driver/uart.h"

// GPS RX/TX per netlist (/GPS_TX net = J3 pin 7 = GPIO29 = ESP RX;
// /GPS_RX net = J3 pin 15 = GPIO28 = ESP TX). Net names are from the
// module's perspective, so ESP_RX reads the net called GPS_TX and vice versa.
#define GPS_RX_PIN        29
#define GPS_UART_NUM      UART_NUM_3
#define GPS_TX_PIN        28
// CLAUDE.md Sec.8 documents 9600 as "u-blox M10 default; confirm against
// your module" - explicitly unverified. Reverted to 38400 (2026-09-20) after
// bench testing at 9600 produced steady, correctly-sized but garbled bytes
// (a classic baud-mismatch signature - real NMEA content, wrong sample
// rate), confirming this specific module is actually configured for 38400.
#define GPS_BAUD_RATE     38400
#define GPS_BUF_SIZE      1024

// How often the GPS module works out a new fix (speed, position, time).
// 200 ms = 5 per second; the module's own default is 1 per second, which made
// the speedo needle step once a second. u-blox M10 tops out between about 3 and
// 10 fixes a second depending on which satellite systems are in use, so 5 is a
// safe middle. "GPS fixes per second" in the log shows what it really delivers.
#define GPS_FIX_INTERVAL_MS 200

// POSIX TZ rule for NZ local time (NZST/NZDT, DST included) - used both here
// and once at boot in app_main() to seed the default TZ.
#define NZ_TZ "NZST-12NZDT-13,M9.5.0,M4.1.0/3"

// Feeds NMEA/UBX bytes into TinyGPS++, updates the speed field on the shared
// gauge data bus, and accumulates high-quality position updates into the
// odometer.
void gps_task(void *arg);

// Refreshes the GPS local-time label (ui_TimeV2, RPMAFR screen), blanking it
// while GPS doesn't have a valid time yet. Called every gauge_timer tick.
void update_gps_time_display(void);

// Refreshes the on-screen GPS status text. Call only from the LVGL task
// (gauge_timer).
void update_gps_debug_label(void);
