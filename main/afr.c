#include "afr.h"
#include "sensors.h"
#include "fuel_check.h"
#include "pins.h"
#include "shared_state.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include "debug_level.h"

static const char *TAG_AFR = "AFR_SENSOR";

#define AFR_TEMP_HEATING_C     350.0f
#define AFR_TEMP_OPERATING_C   730.0f
#define AFR_TEMP_WARNING_HOT_C 820.0f
#define AFR_TEMP_TOO_HOT_C     900.0f

afr_temp_state_t afr_classify_temp(float temp_c) {
    if (temp_c < AFR_TEMP_HEATING_C)     return AFR_TEMP_STATE_COLD;
    if (temp_c < AFR_TEMP_OPERATING_C)   return AFR_TEMP_STATE_HEATING;
    if (temp_c < AFR_TEMP_WARNING_HOT_C) return AFR_TEMP_STATE_OPERATING;
    if (temp_c < AFR_TEMP_TOO_HOT_C)     return AFR_TEMP_STATE_WARNING_HOT;
    return AFR_TEMP_STATE_TOO_HOT;
}

//------------------------- AFR link status -------------------------//
// The AFR widgets (afr_display.c) are hidden unless the Spartan has sent a valid reading
// within AFR_COMMS_TIMEOUT_MS (about 15 polls). That covers the sensor being
// powered off (engine stopped - nothing is polled), the unit not answering,
// and a broken cable alike.
#define AFR_COMMS_TIMEOUT_MS  1000

// Written by afr_task (core 1), read by gauge_timer (core 0). A single
// aligned 32-bit value, so reads never see a half-written one; unsigned
// subtraction keeps the age right across the ~49-day wrap.
static volatile uint32_t s_last_reply_ms;
static volatile bool s_any_reply;

static uint32_t now_ms32(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

bool afr_link_up(void) {
    return s_any_reply && (now_ms32() - s_last_reply_ms) <= AFR_COMMS_TIMEOUT_MS;
}
//--------------------------------------------------------------------//

// Switches the AFR sensor's 12 V supply on and off from engine RPM.
//   ON : after RPM has stayed at/above RPM_MIN_RUNNING for RPM_QUALIFY_MS.
//   OFF: after RPM has stayed below RPM_STOPPED_BELOW for RPM_STOPPED_HOLD_MS.
// The two timers below remember when each condition started (-1 = not started).
// When the engine started (RPM first reached RPM_MIN_RUNNING on the run that
// powered the sensor on), for the slow-heat steps in afr_task(). -1 = not
// running. Written by adc_task, read by afr_task.
static volatile int64_t s_engine_started_ms = -1;

void update_afr_power_gate(int rpm) {
    static int64_t qualifying_since_ms = -1;
    static int64_t stopped_since_ms = -1;
    int64_t now_ms = esp_timer_get_time() / 1000;

    if (g_afr_enabled) {
        if (rpm < RPM_STOPPED_BELOW) {
            if (stopped_since_ms < 0) stopped_since_ms = now_ms;
            if (now_ms - stopped_since_ms >= RPM_STOPPED_HOLD_MS) {
                g_afr_enabled = false;
                gpio_set_level(AFR_ENABLE_GPIO, 0);
                gpio_set_level(AFR_DEN_GPIO, 0);
                qualifying_since_ms = -1;
                stopped_since_ms = -1;
                s_engine_started_ms = -1;
                ESP_LOGI(TAG_AFR, "Engine stopped - AFR sensor powered off");
            }
        } else {
            stopped_since_ms = -1;
        }
        return;
    }

    if (rpm >= RPM_MIN_RUNNING) {
        if (qualifying_since_ms < 0) qualifying_since_ms = now_ms;
        if (now_ms - qualifying_since_ms >= RPM_QUALIFY_MS) {
            s_engine_started_ms = qualifying_since_ms;
            g_afr_enabled = true;
            gpio_set_level(AFR_ENABLE_GPIO, 1);
            // CLAUDE.md Sec.4/Sec.11 step 8: DEN must be HIGH for the IS
            // current-sense output to be valid. Nothing reads GPIO21 yet,
            // but this keeps the pin in the state the spec requires.
            gpio_set_level(AFR_DEN_GPIO, 1);
            ESP_LOGI(TAG_AFR, "RPM sustained >= %d for %d ms - AFR sensor powered on", RPM_MIN_RUNNING, RPM_QUALIFY_MS);
        }
    } else {
        qualifying_since_ms = -1;
    }
}

//-------------------------------AFR (14point7 Spartan)-------------------------------//
// Start-to-start poll period, via xTaskDelayUntil. 20 ms is shorter than a
// poll can take (a ~40-byte "G" reply alone is ~42 ms at 9600 baud, plus the
// idle gap), so in practice the next poll goes out as soon as each reply is
// in: ~15-18 readings a second. Was 200 ms (5 Hz) until 2026-12-21.
#define AFR_POLL_PERIOD_MS      20
#define AFR_RESPONSE_TIMEOUT_MS 300
// A "G" reply is finished once the line has been quiet this long. One byte at
// 9600 baud is ~1 ms, so 10 ms is ten byte-times of silence. If AFR or LSU
// temperature start dropping out, the Spartan pauses inside its reply: raise
// this (20 was the earlier value).
// Before 2026-12-20 the poll read until its 300 ms timeout every time (the
// reply never fills the 400-byte buffer), so 5 Hz was really ~2 Hz.
#define AFR_REPLY_IDLE_MS       10

// GETDEFINITIONS replies with one line per field, not a single field-name
// list, e.g.:
//   0,a,i,-,A/F,14P7 A/F,AFR,7,20,
//   1,a,i,-,LSU T,14P7 LSU T,C,710,850,
//   2,a,i,-,DebugAIC,14P7 DbgAIC,,1,100,
//   3,a,i,-,DebugIp,14P7 DbgIp,,1,100
// as <index>,<type>,<io>,<->,<short_name>,<long_name>,<unit>,<min>,<max>,
// The leading index is exactly the field index used by "G" below, so rather
// than inferring order from text position, this just remembers which line's
// index mentioned "A/F"/"AFR" (or "LSU" for the sensor cell temperature).
// Not every unit necessarily has a channel called that, so these defaults
// (matching the real capture above) are kept as a fallback.
static int afr_field_index = 0;
static int afr_temp_field_index = 1;

// Case-insensitive substring search. Not using strcasestr() here - it isn't
// reliably declared by this toolchain's <string.h> without extra feature-test
// macros (the same issue bit timegm() elsewhere), so a small hand-rolled
// version avoids that risk entirely.
static const char *afr_stristr(const char *haystack, const char *needle) {
    if (!*needle) return haystack;
    for (; *haystack; haystack++) {
        const char *h = haystack;
        const char *n = needle;
        while (*h && *n && tolower((unsigned char)*h) == tolower((unsigned char)*n)) {
            h++;
            n++;
        }
        if (!*n) return haystack;
    }
    return NULL;
}

// Scans a (possibly multi-line) GETDEFINITIONS reply for the lines describing
// the AFR and sensor-temperature channels and records their indices. Logs
// what it found either way.
static void afr_parse_definitions(const char *text) {
    char copy[400];
    strncpy(copy, text, sizeof(copy) - 1);
    copy[sizeof(copy) - 1] = '\0';

    char *saveptr = NULL;
    char *line = strtok_r(copy, "\r\n", &saveptr);
    bool found_afr = false, found_temp = false;

    while (line != NULL) {
        if (!found_afr && (afr_stristr(line, "A/F") || afr_stristr(line, "AFR"))) {
            afr_field_index = atoi(line);
            found_afr = true;
            ESP_LOGI(TAG_AFR, "Discovered AFR field at index %d: %s", afr_field_index, line);
        } else if (!found_temp && afr_stristr(line, "LSU")) {
            afr_temp_field_index = atoi(line);
            found_temp = true;
            ESP_LOGI(TAG_AFR, "Discovered sensor temp field at index %d: %s", afr_temp_field_index, line);
        }
        line = strtok_r(NULL, "\r\n", &saveptr);
    }

    if (!found_afr) {
        ESP_LOGW(TAG_AFR, "GETDEFINITIONS didn't mention A/F or AFR - keeping default field index %d", afr_field_index);
    }
    if (!found_temp) {
        ESP_LOGW(TAG_AFR, "GETDEFINITIONS didn't mention LSU temp - keeping default field index %d", afr_temp_field_index);
    }
}

typedef struct {
    bool afr_valid;
    float afr;
    bool temp_valid;
    float temp_c;
} afr_reading_t;

// "G" replies with one line per field too, as <index>:<type>:<value>, e.g.:
//   0:a:50.0
//   1:a:780
//   2:a:4789
//   3:a:2242
// This scans those lines for the ones matching afr_field_index/afr_temp_field_index
// (as found by afr_parse_definitions()) and returns their values.
static bool afr_parse_g_response(const char *text, afr_reading_t *out) {
    out->afr_valid = false;
    out->temp_valid = false;

    char copy[400];
    strncpy(copy, text, sizeof(copy) - 1);
    copy[sizeof(copy) - 1] = '\0';

    char *saveptr = NULL;
    char *line = strtok_r(copy, "\r\n", &saveptr);

    while (line != NULL) {
        int idx;
        char type;
        float value;
        if (sscanf(line, "%d:%c:%f", &idx, &type, &value) == 3) {
            if (idx == afr_field_index) {
                out->afr = value;
                out->afr_valid = true;
            } else if (idx == afr_temp_field_index) {
                out->temp_c = value;
                out->temp_valid = true;
            }
        }
        line = strtok_r(NULL, "\r\n", &saveptr);
    }
    return out->afr_valid || out->temp_valid;
}

// Sends an AFR command and waits for its reply, returning the number of
// bytes received (0 on timeout) with buf null-terminated either way.
static int afr_send_command(const char *cmd, uint8_t *buf, size_t buf_size) {
    uart_write_bytes(AFR_UART_NUM, cmd, strlen(cmd));
    int len = uart_read_bytes(AFR_UART_NUM, buf, buf_size - 1, pdMS_TO_TICKS(AFR_RESPONSE_TIMEOUT_MS));
    if (len < 0) len = 0;
    buf[len] = '\0';
    return len;
}

// Like afr_send_command(), but returns as soon as the reply has finished:
// waits up to AFR_RESPONSE_TIMEOUT_MS for the first bytes, then keeps reading
// until the line has been quiet for AFR_REPLY_IDLE_MS. Used for the frequent
// "G" poll; the one-off setup commands keep the plain full-timeout read.
static int afr_send_command_fast(const char *cmd, uint8_t *buf, size_t buf_size) {
    uart_flush_input(AFR_UART_NUM);   // drop any late bytes from a previous reply
    uart_write_bytes(AFR_UART_NUM, cmd, strlen(cmd));

    size_t len = 0;
    TickType_t wait = pdMS_TO_TICKS(AFR_RESPONSE_TIMEOUT_MS);
    while (len < buf_size - 1) {
        int n = uart_read_bytes(AFR_UART_NUM, buf + len, buf_size - 1 - len, wait);
        if (n <= 0) break;   // timed out: no reply, or the reply has finished
        len += n;
        wait = pdMS_TO_TICKS(AFR_REPLY_IDLE_MS);
    }
    buf[len] = '\0';
    return (int)len;
}

// Sends an AFR setup command and logs its reply under `tag`, if any.
static void afr_send_and_log(const char *cmd, const char *tag, uint8_t *buf, size_t buf_size) {
    if (afr_send_command(cmd, buf, buf_size) > 0) {
        ESP_LOGI(TAG_AFR, "%s: %s", tag, (char *)buf);
    }
}

// One-time conversation with the Spartan controller, run each time it is
// powered on: ask what it is, switch on its slow-heat protection, and ask
// which line of its replies holds the AFR and which the sensor temperature.
static void afr_run_setup_sequence(uint8_t *buf, size_t buf_size) {
    // Give the sensor/level shifter a moment to come up cleanly.
    vTaskDelay(pdMS_TO_TICKS(200));

    afr_send_and_log("GETHW\r\n", "GETHW", buf, buf_size);
    afr_send_and_log("GETFW\r\n", "GETFW", buf, buf_size);

    // Our power gate (update_afr_power_gate()) enables the sensor
    // once RPM has merely been sustained for 30s, which doesn't
    // guarantee the exhaust near the sensor bung is hot yet - this
    // tells the controller to wait (up to 10 min) for exhaust gas to
    // reach 350C before driving the heater, avoiding thermal shock.
    // Always 3 at power-on, in case the Spartan saved a lower level from
    // the last drive; afr_update_slow_heat() steps it down once warm.
    afr_send_and_log("SETSLOWHEAT3\r\n", "SETSLOWHEAT3", buf, buf_size);

    if (afr_send_command("GETDEFINITIONS\r\n", buf, buf_size) > 0) {
        ESP_LOGI(TAG_AFR, "GETDEFINITIONS: %s", (char *)buf);
        afr_parse_definitions((char *)buf);
    } else {
        ESP_LOGW(TAG_AFR, "No response to GETDEFINITIONS - keeping default field order");
    }
}

// Slow-heat steps (decided 2026-12-21). Slow heat protects the sensor from
// condensation on a cold engine but delays AFR by minutes, so once the engine
// is clearly warm it is stepped down - never back up during the same run:
//   3  at power-on (afr_run_setup_sequence)
//   1  coolant above SLOWHEAT_WARM_C and engine running SLOWHEAT_1_AFTER_MS
//   0  coolant above SLOWHEAT_WARM_C and engine running SLOWHEAT_0_AFTER_MS
// Engine running time counts from when RPM first passed RPM_MIN_RUNNING, so
// it includes the 30 s before the sensor was powered.
#define SLOWHEAT_WARM_C        70.0f
#define SLOWHEAT_1_AFTER_MS    (60 * 1000)
#define SLOWHEAT_0_AFTER_MS    (5 * 60 * 1000)

// Sends the next lower slow-heat level when its conditions are met. Returns
// the level now in force. Call with the level last sent.
static int afr_update_slow_heat(int level, uint8_t *buf, size_t buf_size) {
    if (level == 0) return 0;
    int64_t started = s_engine_started_ms;
    if (started < 0) return level;
    gauge_data_t d = gauge_data_snapshot();
    if (!d.water_temp_valid || d.water_temp_c <= SLOWHEAT_WARM_C) return level;
    float coolant_c = d.water_temp_c;

    int64_t running_ms = esp_timer_get_time() / 1000 - started;
    int want = level;
    if (running_ms >= SLOWHEAT_0_AFTER_MS)      want = 0;
    else if (running_ms >= SLOWHEAT_1_AFTER_MS) want = 1;
    if (want >= level) return level;

    char cmd[20];
    snprintf(cmd, sizeof(cmd), "SETSLOWHEAT%d\r\n", want);
    ESP_LOGI(TAG_AFR, "Coolant %.0fC, engine running %lld s - slow heat %d -> %d",
             coolant_c, (long long)(running_ms / 1000), level, want);
    afr_send_and_log(cmd, "SETSLOWHEAT", buf, buf_size);
    return want;
}

// Asks the controller for its current readings ("G") and publishes the AFR
// and sensor temperature for the display.
static void afr_poll_reading(uint8_t *buf, size_t buf_size) {
    if (afr_send_command_fast("G\r\n", buf, buf_size) <= 0) return;   // no reply this time

    afr_reading_t reading = {0};
    if (afr_parse_g_response((char *)buf, &reading)) {
        s_last_reply_ms = now_ms32();
        s_any_reply = true;
        gauge_data_set_afr_pair(reading.afr_valid, reading.afr,
                                 reading.temp_valid, reading.temp_c);
        fuel_check_notify(FUEL_SRC_AFR);
        LOG_NOISY(TAG_AFR, "G: %s -> afr=%.2f temp=%.0fC", (char *)buf, reading.afr, reading.temp_c);
    } else {
        ESP_LOGW(TAG_AFR, "Unparsable G response: %s", (char *)buf);
    }
}

// Background task: talks to the Spartan AFR controller.
//
// The controller only speaks when spoken to (we send a command, it replies).
// Nothing is sent while the sensor is powered off (g_afr_enabled false, see
// update_afr_power_gate()). Each time it powers on, the setup sequence runs
// once, then a reading is requested every AFR_POLL_PERIOD_MS.
void afr_task(void *arg) {
    uint8_t buf[400];
    bool setup_done = false;
    int slow_heat = 3;
    TickType_t last_poll = xTaskGetTickCount();

    while (1) {
        if (!g_afr_enabled) {
            setup_done = false;   // redo setup next time it powers on
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!setup_done) {
            afr_run_setup_sequence(buf, sizeof(buf));
            setup_done = true;
            slow_heat = 3;
            last_poll = xTaskGetTickCount();
        }

        slow_heat = afr_update_slow_heat(slow_heat, buf, sizeof(buf));
        afr_poll_reading(buf, sizeof(buf));

        // Fixed start-to-start period, however long the reply took. If a poll
        // overran (no reply: 300 ms timeout) this returns at once and re-syncs.
        if (!xTaskDelayUntil(&last_poll, pdMS_TO_TICKS(AFR_POLL_PERIOD_MS))) {
            last_poll = xTaskGetTickCount();
        }
    }
}
