#include "afr.h"
#include "shared_state.h"
#include "gauge_ui.h"
#include "build_config.h"
#include "ui.h"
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
#include "day_night.h"

static const char *TAG_AFR = "AFR_SENSOR";

#define AFR_TEMP_HEATING_C     350.0f
#define AFR_TEMP_OPERATING_C   730.0f
#define AFR_TEMP_WARNING_HOT_C 820.0f
#define AFR_TEMP_TOO_HOT_C     900.0f

#define AFR_STATUS_COLOR_GOOD    0x14A604
#define AFR_STATUS_COLOR_BAD     0xF80303
#define AFR_STATUS_COLOR_WARNING 0xE0954B
#define AFR_STATUS_COLOR_COLD    0x1E88E5
// The orange above is too faint on the day palette's cream background
// (day_night.h), so the status text uses this instead in day mode.
#define AFR_STATUS_COLOR_WARNING_DAY 0xB06010

afr_temp_state_t afr_classify_temp(float temp_c) {
    if (temp_c < AFR_TEMP_HEATING_C)     return AFR_TEMP_STATE_COLD;
    if (temp_c < AFR_TEMP_OPERATING_C)   return AFR_TEMP_STATE_HEATING;
    if (temp_c < AFR_TEMP_WARNING_HOT_C) return AFR_TEMP_STATE_OPERATING;
    if (temp_c < AFR_TEMP_TOO_HOT_C)     return AFR_TEMP_STATE_WARNING_HOT;
    return AFR_TEMP_STATE_TOO_HOT;
}

static const char *afr_temp_state_word(afr_temp_state_t state) {
    switch (state) {
        case AFR_TEMP_STATE_COLD:        return "Cold";
        case AFR_TEMP_STATE_HEATING:      return "Heating";
        case AFR_TEMP_STATE_OPERATING:    return "Operating";
        case AFR_TEMP_STATE_WARNING_HOT:  return "Warning Hot";
        default:                          return "Too Hot";
    }
}

static uint32_t afr_temp_state_color(afr_temp_state_t state) {
    switch (state) {
        case AFR_TEMP_STATE_OPERATING:   return AFR_STATUS_COLOR_GOOD;
        case AFR_TEMP_STATE_WARNING_HOT:
        case AFR_TEMP_STATE_HEATING:
            return day_night_is_day() ? AFR_STATUS_COLOR_WARNING_DAY : AFR_STATUS_COLOR_WARNING;
        case AFR_TEMP_STATE_COLD:        return AFR_STATUS_COLOR_COLD;
        default:                         return AFR_STATUS_COLOR_BAD;  // Too Hot
    }
}

// Mixture-quality bands for ui_AFRDoT (green/orange/red indicator dot) -
// distinct from the AFR_TEMP_* constants above, which classify the LSU
// sensor's own heater temperature, not the AFR reading itself. Centered on
// stoichiometric petrol (14.7, CLAUDE.md Sec.7): a bit rich-to-lean of that
// is fine for a road-driven car, wider excursions either way are worth
// noticing (getting rich/lean) or a real concern (fouling risk if very
// rich, detonation/engine damage risk if very lean).
#define AFR_GOOD_LOW    13.0f
#define AFR_GOOD_HIGH   15.5f
#define AFR_BAD_LOW     12.0f
#define AFR_BAD_HIGH    16.5f

typedef enum {
    AFR_QUALITY_GOOD,
    AFR_QUALITY_POOR,
    AFR_QUALITY_BAD,
} afr_quality_t;

static afr_quality_t afr_classify_quality(float afr) {
    if (afr >= AFR_GOOD_LOW && afr <= AFR_GOOD_HIGH) return AFR_QUALITY_GOOD;
    if (afr < AFR_BAD_LOW || afr > AFR_BAD_HIGH) return AFR_QUALITY_BAD;
    return AFR_QUALITY_POOR;
}

static uint32_t afr_quality_color(afr_quality_t q) {
    switch (q) {
        case AFR_QUALITY_GOOD: return AFR_STATUS_COLOR_GOOD;
        case AFR_QUALITY_BAD:  return AFR_STATUS_COLOR_BAD;
        default:                return AFR_STATUS_COLOR_WARNING;
    }
}

//------------------------- AFR link status -------------------------//
// The AFR widgets are hidden unless the Spartan has sent a valid reading
// within AFR_COMMS_TIMEOUT_MS (5 polls). That covers the sensor being
// powered off (engine stopped - nothing is polled), the unit not answering,
// and a broken cable alike. Demo mode counts as connected.
#define AFR_COMMS_TIMEOUT_MS  1000

// Written by afr_task (core 1), read by gauge_timer (core 0). A single
// aligned 32-bit value, so reads never see a half-written one; unsigned
// subtraction keeps the age right across the ~49-day wrap.
static volatile uint32_t s_last_reply_ms;
static volatile bool s_any_reply;

static uint32_t now_ms32(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool afr_comms_ok(void) {
    if (g_demo_mode) return true;
    return s_any_reply && (now_ms32() - s_last_reply_ms) <= AFR_COMMS_TIMEOUT_MS;
}

// Shows or hides the AFR value, status and "AFR" label together.
static void set_afr_widgets_visible(bool visible) {
    static int last = -1;
    if ((int)visible == last) return;
    last = (int)visible;
    lv_obj_set_hidden(ui_AfrV2, !visible);
    lv_obj_set_hidden(ui_AFRStatus, !visible);
    lv_obj_set_hidden(ui_AFRLabel, !visible);
    #if ENABLE_LOGS
        ESP_LOGI(TAG_AFR, "AFR link %s", visible ? "up - showing AFR" : "down - hiding AFR");
    #endif
}
//--------------------------------------------------------------------//

void update_afr(float new_value, afr_temp_state_t afr_state) {
    // Tracks the dot's own last-applied color separately from the value
    // label's text dedup, since AFR_QUALITY_* is a different concern (mixture
    // quality) computed from the same value - avoids calling
    // lv_obj_set_style_bg_color() every 10ms tick when the band hasn't
    // actually changed.
    static int last_quality = -1;

    bool comms_ok = afr_comms_ok();
    set_afr_widgets_visible(comms_ok);
    if (!comms_ok) {
        lv_obj_set_hidden(ui_AFRDoT, true);
        last_quality = -1;
        return;
    }

    if (afr_state != AFR_TEMP_STATE_OPERATING && afr_state != AFR_TEMP_STATE_WARNING_HOT) {
        set_label_if_changed(ui_AfrV2, "");
        lv_obj_set_hidden(ui_AFRDoT, true);
        last_quality = -1;
        return;
    }

    char buf[12];
    snprintf(buf, sizeof(buf), "%.1f", new_value);
    if (set_label_if_changed(ui_AfrV2, buf)) {
        #if ENABLE_LOGS
            LOG_NOISY("AFR", "value=%.1f", new_value);
        #endif
    }

    lv_obj_set_hidden(ui_AFRDoT, false);
    afr_quality_t quality = afr_classify_quality(new_value);
    if ((int)quality != last_quality) {
        lv_obj_set_style_bg_color(ui_AFRDoT, lv_color_hex(afr_quality_color(quality)), LV_PART_MAIN | LV_STATE_DEFAULT);
        last_quality = (int)quality;
    }
}

// ui_AFRStatus: one word per band, colored to match (Cold blue, Heating and
// Warning Hot orange, Too Hot red) - blank during normal Operating range or
// when force_blank is set. Keeps its own text-dedup cache as a local static.
static void update_afr_status_label(afr_temp_state_t state, bool force_blank) {
    static char last_status_text[24] = "";
    static bool last_day = false;

    char status_text[24];
    if (force_blank || state == AFR_TEMP_STATE_OPERATING) {
        status_text[0] = '\0';
    } else {
        snprintf(status_text, sizeof(status_text), "%s", afr_temp_state_word(state));
    }
    // Also redraw when day/night flips, so the colour follows the palette.
    bool day = day_night_is_day();
    if (strcmp(status_text, last_status_text) != 0 || day != last_day) {
        last_day = day;
        lv_label_set_text(ui_AFRStatus, status_text);
        if (!force_blank) {
            lv_obj_set_style_text_color(ui_AFRStatus, lv_color_hex(afr_temp_state_color(state)), LV_PART_MAIN | LV_STATE_DEFAULT);
        }
        strncpy(last_status_text, status_text, sizeof(last_status_text) - 1);
        last_status_text[sizeof(last_status_text) - 1] = '\0';
    }
}

// Drives the AFR sensor-temperature status label (above). Blanked while the
// AFR link is down (afr_comms_ok() - update_afr() hides the label itself),
// so stale text never reappears when the link comes back. Takes the already-classified state
// (see gauge_timer) since update_afr() needs the same classification - no
// need to derive it twice per tick.
void update_afr_status(float temp_c, afr_temp_state_t state) {
    static afr_temp_state_t last_state = (afr_temp_state_t)-1;
    // Starts true so the very first call (link still down at boot) forces an
    // initial blank, clearing SquareLine's design-time
    // placeholder text ("Heating") instead of leaving it on-screen until the
    // sensor happens to cycle enabled->disabled once.
    static bool was_enabled = true;

    bool comms_ok = afr_comms_ok();
    if (valid_state_dropped(&was_enabled, comms_ok)) {
        update_afr_status_label(state, true);
        last_state = (afr_temp_state_t)-1;
    }
    if (!comms_ok) return;

    #if ENABLE_LOGS
        if (state != last_state) {
            ESP_LOGI(TAG_AFR, "temp state %d -> %d (%.0fC)", last_state, state, temp_c);
        }
    #endif
    last_state = state;

    update_afr_status_label(state, false);
}

// Switches the AFR sensor's 12 V supply on and off from engine RPM.
//   ON : after RPM has stayed at/above RPM_MIN_RUNNING for RPM_QUALIFY_MS.
//   OFF: after RPM has stayed below RPM_STOPPED_BELOW for RPM_STOPPED_HOLD_MS.
// The two timers below remember when each condition started (-1 = not started).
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
                #if ENABLE_LOGS
                    ESP_LOGI(TAG_AFR, "Engine stopped - AFR sensor powered off");
                #endif
            }
        } else {
            stopped_since_ms = -1;
        }
        return;
    }

    if (rpm >= RPM_MIN_RUNNING) {
        if (qualifying_since_ms < 0) qualifying_since_ms = now_ms;
        if (now_ms - qualifying_since_ms >= RPM_QUALIFY_MS) {
            g_afr_enabled = true;
            gpio_set_level(AFR_ENABLE_GPIO, 1);
            // CLAUDE.md Sec.4/Sec.11 step 8: DEN must be HIGH for the IS
            // current-sense output to be valid. Nothing reads GPIO21 yet,
            // but this keeps the pin in the state the spec requires.
            gpio_set_level(AFR_DEN_GPIO, 1);
            #if ENABLE_LOGS
                ESP_LOGI(TAG_AFR, "RPM sustained >= %d for %d ms - AFR sensor powered on", RPM_MIN_RUNNING, RPM_QUALIFY_MS);
            #endif
        }
    } else {
        qualifying_since_ms = -1;
    }
}

//-------------------------------AFR (14point7 Spartan)-------------------------------//
#define AFR_POLL_PERIOD_MS      200
#define AFR_RESPONSE_TIMEOUT_MS 300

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
            #if ENABLE_LOGS
                ESP_LOGI(TAG_AFR, "Discovered AFR field at index %d: %s", afr_field_index, line);
            #endif
        } else if (!found_temp && afr_stristr(line, "LSU")) {
            afr_temp_field_index = atoi(line);
            found_temp = true;
            #if ENABLE_LOGS
                ESP_LOGI(TAG_AFR, "Discovered sensor temp field at index %d: %s", afr_temp_field_index, line);
            #endif
        }
        line = strtok_r(NULL, "\r\n", &saveptr);
    }

    #if ENABLE_LOGS
        if (!found_afr) {
            ESP_LOGW(TAG_AFR, "GETDEFINITIONS didn't mention A/F or AFR - keeping default field index %d", afr_field_index);
        }
        if (!found_temp) {
            ESP_LOGW(TAG_AFR, "GETDEFINITIONS didn't mention LSU temp - keeping default field index %d", afr_temp_field_index);
        }
    #endif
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

// Sends an AFR setup command and logs its reply under `tag`, if any.
static void afr_send_and_log(const char *cmd, const char *tag, uint8_t *buf, size_t buf_size) {
    if (afr_send_command(cmd, buf, buf_size) > 0) {
        #if ENABLE_LOGS
            ESP_LOGI(TAG_AFR, "%s: %s", tag, (char *)buf);
        #endif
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
    afr_send_and_log("SETSLOWHEAT3\r\n", "SETSLOWHEAT3", buf, buf_size);

    if (afr_send_command("GETDEFINITIONS\r\n", buf, buf_size) > 0) {
        #if ENABLE_LOGS
            ESP_LOGI(TAG_AFR, "GETDEFINITIONS: %s", (char *)buf);
        #endif
        afr_parse_definitions((char *)buf);
    } else {
        #if ENABLE_LOGS
            ESP_LOGW(TAG_AFR, "No response to GETDEFINITIONS - keeping default field order");
        #endif
    }
}

// Asks the controller for its current readings ("G") and publishes the AFR
// and sensor temperature for the display.
static void afr_poll_reading(uint8_t *buf, size_t buf_size) {
    if (afr_send_command("G\r\n", buf, buf_size) <= 0) return;   // no reply this time

    afr_reading_t reading = {0};
    if (afr_parse_g_response((char *)buf, &reading)) {
        // The link is up whenever a valid reply arrives, demo mode or not.
        s_last_reply_ms = now_ms32();
        s_any_reply = true;
        // In demo mode the screen shows demo_task's made-up values, so the
        // real reading is not published (same rule as adc_task/gps_task).
        if (!g_demo_mode) {
            gauge_data_set_afr_pair(reading.afr_valid, reading.afr,
                                     reading.temp_valid, reading.temp_c);
        }
        #if ENABLE_LOGS
            LOG_NOISY(TAG_AFR, "G: %s -> afr=%.2f temp=%.0fC", (char *)buf, reading.afr, reading.temp_c);
        #endif
    } else {
        #if ENABLE_LOGS
            ESP_LOGW(TAG_AFR, "Unparsable G response: %s", (char *)buf);
        #endif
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

    while (1) {
        if (!g_afr_enabled) {
            setup_done = false;   // redo setup next time it powers on
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!setup_done) {
            afr_run_setup_sequence(buf, sizeof(buf));
            setup_done = true;
        }

        afr_poll_reading(buf, sizeof(buf));

        vTaskDelay(pdMS_TO_TICKS(AFR_POLL_PERIOD_MS));
    }
}
