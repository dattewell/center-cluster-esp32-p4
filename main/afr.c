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

static const char *TAG_AFR = "AFR_SENSOR";

#define AFR_TEMP_HEATING_C     350.0f
#define AFR_TEMP_OPERATING_C   730.0f
#define AFR_TEMP_WARNING_HOT_C 820.0f
#define AFR_TEMP_TOO_HOT_C     900.0f
#define AFR_ALARM_BLINK_MS     500

#define AFR_STATUS_COLOR_GOOD    0x14A604
#define AFR_STATUS_COLOR_BAD     0xF80303
#define AFR_STATUS_COLOR_WARNING 0xE0954B
#define AFR_STATUS_COLOR_COLD    0x1E88E5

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
        case AFR_TEMP_STATE_HEATING:     return AFR_STATUS_COLOR_WARNING;
        case AFR_TEMP_STATE_COLD:        return AFR_STATUS_COLOR_COLD;
        default:                         return AFR_STATUS_COLOR_BAD;  // Too Hot
    }
}

#define AFR_NEEDLE_ANGLE_MIN   860
#define AFR_NEEDLE_ANGLE_MAX   1650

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

void update_afr(float new_value, afr_temp_state_t afr_state) {
    // Tracks the dot's own last-applied color separately from
    // update_gauge_channel()'s value-label dedup, since AFR_QUALITY_* is a
    // different concern (mixture quality) computed from the same value -
    // avoids calling lv_obj_set_style_bg_color() every 10ms tick when the
    // band hasn't actually changed.
    static int last_quality = -1;

    if (!afr_should_display_enabled()) {
        if (strcmp(lv_label_get_text(ui_AfrV), "--") != 0) {
            lv_label_set_text(ui_AfrV, "--");
            lv_label_set_text(ui_AfrV2, "--");
        }
        lv_obj_add_flag(ui_AfrD, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_AFRDoT, LV_OBJ_FLAG_HIDDEN);
        last_quality = -1;
        return;
    }

    if (afr_state != AFR_TEMP_STATE_OPERATING && afr_state != AFR_TEMP_STATE_WARNING_HOT) {
        if (strcmp(lv_label_get_text(ui_AfrV), "") != 0) {
            lv_label_set_text(ui_AfrV, "");
            lv_label_set_text(ui_AfrV2, "");
        }
        lv_obj_add_flag(ui_AfrD, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_AFRDoT, LV_OBJ_FLAG_HIDDEN);
        last_quality = -1;
        return;
    }

    lv_obj_remove_flag(ui_AfrD, LV_OBJ_FLAG_HIDDEN);
    int16_t afr_angle = (int16_t)((new_value - AFR_GAUGE_MIN_VALUE) * (AFR_NEEDLE_ANGLE_MAX - AFR_NEEDLE_ANGLE_MIN)
        / (AFR_GAUGE_MAX_VALUE - AFR_GAUGE_MIN_VALUE) + AFR_NEEDLE_ANGLE_MIN);
    gauge_channel_t ch = { .value_label = ui_AfrV, .mirror_label = ui_AfrV2, .needle = ui_AfrD, .log_tag = "AFR", .angle_min = AFR_NEEDLE_ANGLE_MIN, .angle_max = AFR_NEEDLE_ANGLE_MAX, .decimals = 1 };
    update_gauge_channel(&ch, new_value, afr_angle);

    lv_obj_remove_flag(ui_AFRDoT, LV_OBJ_FLAG_HIDDEN);
    afr_quality_t quality = afr_classify_quality(new_value);
    if ((int)quality != last_quality) {
        lv_obj_set_style_bg_color(ui_AFRDoT, lv_color_hex(afr_quality_color(quality)), LV_PART_MAIN | LV_STATE_DEFAULT);
        last_quality = (int)quality;
    }
}

// ui_AFRStatusBad: "Cold"/"Heating" (red) below the rated range, blinking
// "Too Hot" (red) above it, blank in between (Operating/Warning Hot) or when
// force_blank is set (AFR sensor just went from enabled to disabled). Keeps
// its own blink timing as local statics - update_afr_status() below doesn't
// need to know this widget blinks at all.
static void update_afr_status_bad(afr_temp_state_t state, bool state_changed, bool force_blank) {
    static bool blink_on = false;
    static int64_t last_blink_ms = 0;

    if (force_blank) {
        lv_label_set_text(ui_AFRStatusBad, "");
        return;
    }
    if (state == AFR_TEMP_STATE_COLD || state == AFR_TEMP_STATE_HEATING) {
        if (state_changed) {
            lv_label_set_text(ui_AFRStatusBad, afr_temp_state_word(state));
        }
    } else if (state == AFR_TEMP_STATE_TOO_HOT) {
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - last_blink_ms >= AFR_ALARM_BLINK_MS) {
            last_blink_ms = now_ms;
            blink_on = !blink_on;
            lv_label_set_text(ui_AFRStatusBad, blink_on ? "Too Hot" : "");
        }
    } else if (state_changed) {
        lv_label_set_text(ui_AFRStatusBad, "");
    }
}

// ui_AFRStatusGood: "Operating" (green) in the rated range, "Warning Hot"
// (amber) just above it (AFR still valid but flagged), blank otherwise or
// when force_blank is set.
static void update_afr_status_good(afr_temp_state_t state, bool state_changed, bool force_blank) {
    if (force_blank) {
        lv_label_set_text(ui_AFRStatusGood, "");
        return;
    }
    if (!state_changed) return;
    if (state == AFR_TEMP_STATE_OPERATING || state == AFR_TEMP_STATE_WARNING_HOT) {
        lv_label_set_text(ui_AFRStatusGood, afr_temp_state_word(state));
        lv_obj_set_style_text_color(ui_AFRStatusGood, lv_color_hex(afr_temp_state_color(state)), LV_PART_MAIN | LV_STATE_DEFAULT);
    } else {
        lv_label_set_text(ui_AFRStatusGood, "");
    }
}

// ui_AFRStatus: one word per band, colored to match (Cold blue, Heating and
// Warning Hot orange, Too Hot red) - blank during normal Operating range or
// when force_blank is set. Keeps its own text-dedup cache as a local static,
// separate from the other two widgets' change-tracking.
static void update_afr_status_combined(afr_temp_state_t state, bool force_blank) {
    static char last_status_text[24] = "";

    char status_text[24];
    if (force_blank || state == AFR_TEMP_STATE_OPERATING) {
        status_text[0] = '\0';
    } else {
        snprintf(status_text, sizeof(status_text), "%s", afr_temp_state_word(state));
    }
    if (strcmp(status_text, last_status_text) != 0) {
        lv_label_set_text(ui_AFRStatus, status_text);
        if (!force_blank) {
            lv_obj_set_style_text_color(ui_AFRStatus, lv_color_hex(afr_temp_state_color(state)), LV_PART_MAIN | LV_STATE_DEFAULT);
        }
        strncpy(last_status_text, status_text, sizeof(last_status_text) - 1);
        last_status_text[sizeof(last_status_text) - 1] = '\0';
    }
}

// Drives the three AFR sensor-temperature widgets (above) from one
// classification. All three are blanked outright while the AFR sensor isn't
// powered on at all (g_afr_enabled false - no sustained RPM, see
// update_afr_power_gate()), since there's no real temperature reading to
// classify yet. Takes the already-classified state (see gauge_timer) since
// update_afr() needs the same classification - no need to derive it twice
// per tick. Each widget function above takes state/state_changed/force_blank
// as explicit parameters and owns only the bookkeeping it individually
// needs, so none of them depends on another's internal state - only
// last_state/was_enabled are genuinely shared (they describe the
// classification's own lifecycle, not any one widget's rendering).
void update_afr_status(float temp_c, afr_temp_state_t state) {
    static afr_temp_state_t last_state = (afr_temp_state_t)-1;
    // Starts true so the very first call (with g_afr_enabled still false at
    // boot) forces an initial blank, clearing SquareLine's design-time
    // placeholder text ("Heating\n360C" etc.) instead of leaving it on-screen
    // until the sensor happens to cycle enabled->disabled once. Kept distinct
    // from last_state (rather than checking last_state == -1) because that
    // sentinel is also last_state's own "unset" value - collapsing the two
    // would suppress this initial forced blank.
    static bool was_enabled = true;

    if (valid_state_dropped(&was_enabled, afr_should_display_enabled())) {
        update_afr_status_bad(state, false, true);
        update_afr_status_good(state, false, true);
        update_afr_status_combined(state, true);
        last_state = (afr_temp_state_t)-1;
    }
    if (!afr_should_display_enabled()) return;

    bool state_changed = (state != last_state);
    #if ENABLE_LOGS
        if (state_changed) {
            ESP_LOGI(TAG_AFR, "temp state %d -> %d (%.0fC)", last_state, state, temp_c);
        }
    #endif

    update_afr_status_bad(state, state_changed, false);
    update_afr_status_good(state, state_changed, false);
    update_afr_status_combined(state, false);

    last_state = state;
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
        // In demo mode the screen shows demo_task's made-up values, so the
        // real reading is not published (same rule as adc_task/gps_task).
        if (!g_demo_mode) {
            gauge_data_set_afr_pair(reading.afr_valid, reading.afr,
                                     reading.temp_valid, reading.temp_c);
        }
        #if ENABLE_LOGS
            ESP_LOGI(TAG_AFR, "G: %s -> afr=%.2f temp=%.0fC", (char *)buf, reading.afr, reading.temp_c);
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
