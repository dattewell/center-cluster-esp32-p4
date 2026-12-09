#include "sensors.h"
#include "shared_state.h"
#include "gauge_ui.h"
#include "afr.h"
#include "voice_alert.h"
#include "build_config.h"
#include "ui.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "debug_level.h"
#include "day_night.h"

static const char *TAG_TEMP = "TEMP_SENSOR";
static const char *TAG_ADC = "ADC";
static const char *TAG_RPM = "RPM";

#define ADC_UPDATE_PERIOD_MS 10
#define FILTER_SAMPLES_DEFAULT 8

//-------------ADC (shared by coolant temp + PROFET current sense, both ADC1)-------------//
#define ADC_WIDTH ADC_BITWIDTH_12
#define ADC_ATTEN ADC_ATTEN_DB_12
//------------------------------------------------------------------------------------------//

//-------------Coolant temperature (GPIO20 / ADC1_CH4)-------------//
// Coolant temp - GPIO20, ADC1_CHANNEL4, per netlist (Net-(J3-20): C3.2,
// D7.3, R15.2). Confirmed on ADC1, not ADC2.
#define WATER_TEMP_ADC_CHANNEL ADC_CHANNEL_4
#define TEMP_UPDATE_DELAY 250 // 4 updates a second

// How the sender is wired (full circuit in CLAUDE.md Sec.3):
//   3.3 V --[R_PULLUP 470R]--+--[sender]-- GND
//                            |
//                            +--> ADC pin (through a filter)
// The sender's resistance falls as the engine warms up, so the voltage at the
// ADC pin falls too: about 2.9 V when very cold, about 0.36 V at 100 C.
#define R_PULLUP       470.0f
#define SENSOR_SUPPLY  3.3f

// NTC Beta-model conversion per CLAUDE.md Sec.3 - sender is R25=730R,
// Beta=3763 (25/85C). Physics-based, accurate across the sender's whole
// -10C to 120C+ range, unlike a table fitted only to a handful of measured
// points.
#define TEMP_R25_OHMS   730.0f
#define TEMP_BETA       3763.0f
#define TEMP_T0_KELVIN  298.15f

// Fault detection thresholds — derived from R_PULLUP = 470R.
// A working sender at -10C reads ~2946 mV, so 3000 would false-trigger;
// 3150 keeps clean margin below that while still catching a genuine open
// (~3300 mV). Coldest expected reading is ~2.95 V (-10 C); hottest ~0.12 V (150 C).
#define TEMP_OPEN_MV    3150    // sender disconnected / broken wire
#define TEMP_SHORT_MV     40    // sender or wire shorted to ground
#define TEMP_R_INVALID  -1.0f
//--------------------------------------------------------------------//

static adc_oneshot_unit_handle_t g_adc1_handle;
static adc_cali_handle_t g_adc1_cali_handle;

void adc_global_init(void) {
    // ADC attenuation is configured once at boot.  Individual reads below are
    // sampled and averaged per sensor to reduce noise.
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &g_adc1_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_WIDTH,
        .atten = ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(g_adc1_handle, WATER_TEMP_ADC_CHANNEL, &chan_config));

    // Raw ADC counts aren't linearly related to voltage, so use IDF's curve-fitting
    // calibration to get real millivolts instead of a hand-rolled reference constant.
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .chan = WATER_TEMP_ADC_CHANNEL,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_WIDTH,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_config, &g_adc1_cali_handle));

    #if ENABLE_LOGS
        ESP_LOGI(TAG_ADC, "ADC Global Init Complete");
    #endif
}

// Averages `samples` raw ADC reads, then converts the average to a calibrated
// millivolt reading.
static int sample_avg_adc1_mv(adc_channel_t adc_channel, int samples) {
    uint32_t sum = 0;
    int raw = 0;

    for (int i = 0; i < samples; i++) {
        adc_oneshot_read(g_adc1_handle, adc_channel, &raw);
        sum += raw;
    }

    int avg_raw = sum / samples;
    int millivolts = 0;
    adc_cali_raw_to_voltage(g_adc1_cali_handle, avg_raw, &millivolts);
    return millivolts;
}

// The "TEMP DIAGNOSTIC" RPM logs below print at most once per this period.
#define RPM_DIAG_LOG_PERIOD_MS 1000

// Returns true at most once per RPM_DIAG_LOG_PERIOD_MS. Each log site keeps
// its own *last_ms, so the sites don't affect each other.
static bool rpm_diag_log_due(int64_t *last_ms) {
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms - *last_ms < RPM_DIAG_LOG_PERIOD_MS) return false;
    *last_ms = now_ms;
    return true;
}

//------------------------------- RPM (GPIO47) -------------------------------//
// How RPM is measured, in plain terms (CLAUDE.md Sec.5):
//   - GPIO47 drops from HIGH to LOW once per spark.
//   - Each drop triggers rpm_spark_isr(), which notes the time and works out
//     the gap since the previous spark.
//   - RPM comes from that gap: a short gap means a fast engine. Timing the gap
//     (instead of counting sparks per quarter second, as this used to) gives a
//     fine-grained reading rather than one that moves in 120 RPM steps.
//   - The last few gaps are kept and the MIDDLE one (the median) is used, so
//     one missed or extra spark cannot make the needle kick.

// After a spark the coil "rings" and can produce extra false edges. Any edge
// this soon after an accepted spark is ignored. 2 ms is the shortest the
// ignore-window ever gets (it still allows 15000 RPM).
#define RPM_BLANK_US        2000

// The ringing can outlast 2 ms, so the ignore-window also stretches with engine
// speed: it is this percentage of the usual spark-to-spark gap (about 17 ms
// at idle), never less than RPM_BLANK_US.
//
// "Usual gap" is the SHORTER of the latest gap and the median of the recent
// gaps. Using the latest gap alone went wrong after one freak long gap (a
// missed spark): the window became so long that the next few real sparks
// were thrown away. Using the median alone would be too slow to follow the
// engine picking up from cranking speed. The shorter of the two is safe in
// both cases.
#define RPM_BLANK_PERCENT   40

// No spark for this long means the engine has stopped: show 0.
#define RPM_TIMEOUT_US      500000

// How many recent spark gaps the median is taken over. Bigger = steadier but
// slower to follow a quick blip of the throttle.
#define RPM_MEDIAN_GAPS     5

// No RPM is shown until this many gaps have been timed since the engine
// started turning. Straight after a start the ignore-window is still at its
// 2 ms minimum, so the very first "gap" can be coil ringing; with only that
// one gap to go on the needle used to kick to full scale. With three, the
// median ignores it.
#define RPM_MIN_GAPS        3

// The published RPM is rounded to this, so the last digit doesn't flicker.
#define RPM_DISPLAY_STEP    10

// Everything below is shared between rpm_spark_isr() (runs the instant a
// spark arrives, interrupting whatever else is going on) and rpm_read()
// (called from adc_task). The lock stops one reading while the other is
// half way through changing the values.
static portMUX_TYPE s_rpm_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t  s_last_spark_us = 0;              // time of the last accepted spark (0 = none yet)
static uint32_t s_spark_gaps_us[RPM_MEDIAN_GAPS]; // most recent gaps between sparks
static int      s_gap_count = 0;                  // how many entries of s_spark_gaps_us are valid
static int      s_next_gap_slot = 0;              // where the next gap will be stored
static uint32_t s_median_gap_us = 0;              // middle value of the gaps held (0 = none yet)
static uint32_t s_blank_us = RPM_BLANK_US;        // current ignore-window after a spark
static uint32_t s_sparks_accepted = 0;            // running totals, for the diagnostic log only
static uint32_t s_edges_blanked = 0;

// Returns the middle value (the median) of the gaps currently held. Call
// with the lock held and at least one gap stored.
static uint32_t IRAM_ATTR rpm_median_gap_us(void) {
    // Sort a private copy (smallest first) and take the middle one.
    uint32_t sorted[RPM_MEDIAN_GAPS];
    for (int i = 0; i < s_gap_count; i++) {
        uint32_t gap = s_spark_gaps_us[i];
        int j = i - 1;
        while (j >= 0 && sorted[j] > gap) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = gap;
    }
    return sorted[s_gap_count / 2];
}

// Runs on every falling edge of GPIO47. Kept short: it records the timing
// and updates the median; rpm_read() turns that into RPM later.
//
// IRAM_ATTR (and everything it calls being IRAM_ATTR too) keeps this code in
// RAM, so it still runs on time while the flash chip is busy with a write
// (the odometer save every 100 m). Without that, sparks arriving during a
// save were timed late or merged together, and the RPM dipped.
static void IRAM_ATTR rpm_spark_isr(void *arg) {
    int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&s_rpm_lock);
    int64_t gap_us = now_us - s_last_spark_us;
    bool first_spark = (s_last_spark_us == 0);

    if (!first_spark && gap_us < s_blank_us) {
        // Too soon after the last spark: coil ringing, not a real spark.
        s_edges_blanked++;
    } else {
        if (first_spark || gap_us > RPM_TIMEOUT_US) {
            // Engine was stopped: old gaps are meaningless, start afresh.
            s_gap_count = 0;
            s_next_gap_slot = 0;
            s_median_gap_us = 0;
            s_blank_us = RPM_BLANK_US;
        } else {
            s_spark_gaps_us[s_next_gap_slot] = (uint32_t)gap_us;
            s_next_gap_slot = (s_next_gap_slot + 1) % RPM_MEDIAN_GAPS;
            if (s_gap_count < RPM_MEDIAN_GAPS) s_gap_count++;
            s_median_gap_us = rpm_median_gap_us();

            // See RPM_BLANK_PERCENT for why the shorter of the two is used.
            uint32_t usual_gap_us = ((uint32_t)gap_us < s_median_gap_us)
                ? (uint32_t)gap_us : s_median_gap_us;
            uint32_t blank_us = usual_gap_us / 100 * RPM_BLANK_PERCENT;
            s_blank_us = (blank_us > RPM_BLANK_US) ? blank_us : RPM_BLANK_US;
        }
        s_last_spark_us = now_us;
        s_sparks_accepted++;
    }
    portEXIT_CRITICAL_ISR(&s_rpm_lock);
}

// Sets up GPIO47 so that rpm_spark_isr() runs on every spark.
void rpm_init(void) {
    gpio_config_t pin_config = {
        .pin_bit_mask = 1ULL << RPM_PULSE_GPIO,
        .mode = GPIO_MODE_INPUT,
        // The carrier board already pulls this pin HIGH (R5). The internal
        // pull-up only matters on the bench with the carrier board unplugged,
        // where the pin would otherwise float and invent sparks.
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,   // falling edge = spark
    };
    ESP_ERROR_CHECK(gpio_config(&pin_config));

    // ESP_INTR_FLAG_IRAM lets the spark interrupt keep running during flash
    // writes (see rpm_spark_isr). It only takes effect if this is the call
    // that starts the per-pin interrupt service. If a driver has started it
    // already, it keeps that driver's settings and all we can do is say so.
    esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG_RPM, "GPIO interrupt service was already started by another driver - "
                 "RPM may dip briefly during flash writes");
    } else {
        ESP_ERROR_CHECK(err);
    }
    ESP_ERROR_CHECK(gpio_isr_handler_add(RPM_PULSE_GPIO, rpm_spark_isr, NULL));
}

// Returns the current engine speed in RPM (not rounded), or 0 if the engine
// is stopped or has only just started turning.
static int rpm_read(void) {
    // Take a private copy of the shared values, so the lock is held only briefly.
    portENTER_CRITICAL(&s_rpm_lock);
    int gap_count = s_gap_count;
    int64_t last_spark_us = s_last_spark_us;
    uint32_t median_gap_us = s_median_gap_us;
    uint32_t sparks_accepted = s_sparks_accepted;
    uint32_t edges_blanked = s_edges_blanked;
    portEXIT_CRITICAL(&s_rpm_lock);

    // TEMP DIAGNOSTIC (2026-09-20) - remove once RPM is confirmed working.
    // Prints once a second regardless of value. "sparks" should climb by
    // about RPM/30 each second while the engine runs; if it never moves,
    // that's a hardware-side signal problem (GPIO47 never toggling), not a
    // firmware one. "blanked" counts edges ignored as coil ringing.
    static int64_t last_diag_ms = 0;
    if (rpm_diag_log_due(&last_diag_ms)) {
        LOG_NOISY("RPM_RAW", "sparks=%lu blanked=%lu gaps_held=%d",
                 (unsigned long)sparks_accepted, (unsigned long)edges_blanked, gap_count);
    }

    bool engine_stopped = (last_spark_us == 0)
        || (esp_timer_get_time() - last_spark_us > RPM_TIMEOUT_US);
    if (engine_stopped || gap_count < RPM_MIN_GAPS) return 0;

    // 60,000,000 microseconds in a minute, RPM_PULSES_PER_REV sparks per turn.
    return (int)(60000000LL / ((int64_t)RPM_PULSES_PER_REV * median_gap_us));
}

// Works out the sender's resistance from the voltage at the ADC pin. Returns
// TEMP_R_INVALID if the voltage means the sender is unplugged or shorted.
static float read_temp_resistance(int millivolts) {
    if (millivolts >= TEMP_OPEN_MV || millivolts <= TEMP_SHORT_MV) {
        return TEMP_R_INVALID;
    }
    float v = millivolts / 1000.0f;
    return R_PULLUP * (v / (SENSOR_SUPPLY - v));
}

// Converts the sender's resistance to degrees C using the standard NTC
// "Beta" formula (CLAUDE.md Sec.3): R25=730R, Beta=3763.
static float resistance_to_C(float R) {
    float inv_t = 1.0f / TEMP_T0_KELVIN + logf(R / TEMP_R25_OHMS) / TEMP_BETA;
    return 1.0f / inv_t - 273.15f;
}

// Reads the coolant temperature once and publishes it for the display.
static void sample_coolant_temp(void) {
    // Smoothed temperature, kept between calls. Negative means "no reading yet".
    static float water_filtered = -1;

    int mv_water = sample_avg_adc1_mv(WATER_TEMP_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
    float R_water = read_temp_resistance(mv_water);
    bool water_sensor_connected = (R_water != TEMP_R_INVALID);
    if (!g_demo_mode) {
        gauge_data_set_water_temp_valid(water_sensor_connected);
    }
    if (!water_sensor_connected) return;

    float water_new = resistance_to_C(R_water);

    if (water_filtered < 0) water_filtered = water_new;

    // Smoothing: each new sample only moves the shown value 5% of the way,
    // so the needle glides instead of twitching.
    water_filtered = water_filtered * 0.95f + water_new * 0.05f;

    if (!g_demo_mode) {
        gauge_data_set_water_temp_c(water_filtered);
    }

    // Always given the REAL temperature, even in demo mode, so the demo sweep
    // never sets off a spoken warning.
    voice_alert_coolant_update(water_filtered);

    #if ENABLE_LOGS
        // Log only when the whole-degree value changes.
        static int last_logged_water_temp_c = INT32_MIN;
        int water_temp_c_int = (int)water_filtered;
        if (water_temp_c_int != last_logged_water_temp_c) {
            last_logged_water_temp_c = water_temp_c_int;
            LOG_NOISY(TAG_TEMP, "Water: %.1fC", water_filtered);
            //ESP_LOGI(TAG_TEMP, "mv_water=%d R_water=%.1f", mv_water, R_water);
        }
    #endif
}

// Reads the RPM once, publishes it for the display, and lets the AFR heater
// logic see it (the heater only switches on once the engine is running).
static void sample_rpm(void) {
    int rpm = rpm_read();
    // TEMP DIAGNOSTIC (2026-09-20) - remove once RPM is confirmed
    // working. Printed once a second (unlike the dedup'd rpm= log below,
    // which only prints on change and so would print exactly once
    // if rpm is stuck at 0) - confirms each second whether demo mode
    // is gating the write to the shared gauge data (it shouldn't be,
    // if you're seeing real 0 on the dash and not a demo sweep).
    static int64_t last_diag_ms = 0;
    if (rpm_diag_log_due(&last_diag_ms)) {
        LOG_NOISY("RPM_RAW", "computed_rpm=%d g_demo_mode=%d", rpm, (int)g_demo_mode);
    }
    if (!g_demo_mode) {
        // Rounded to the nearest RPM_DISPLAY_STEP for the screen.
        int rpm_shown = ((rpm + RPM_DISPLAY_STEP / 2) / RPM_DISPLAY_STEP) * RPM_DISPLAY_STEP;
        gauge_data_set_rpm(rpm_shown);
    }
    // Always given the REAL rpm, even in demo mode: this controls a real heater.
    update_afr_power_gate(rpm);
    #if ENABLE_LOGS
        // Log when the value changes, but no more than once a second.
        static int last_logged_rpm = INT32_MIN;
        static int64_t last_rpm_log_ms = 0;
        if (rpm != last_logged_rpm && rpm_diag_log_due(&last_rpm_log_ms)) {
            last_logged_rpm = rpm;
            LOG_NOISY(TAG_RPM, "rpm=%d", rpm);
        }
    #endif
}

// Background task: measures coolant temperature and RPM, each on its own
// schedule (temperature every 250 ms, RPM every RPM_SAMPLE_MS).
//
// Keeps measuring even in demo mode. Demo mode only stops the real values
// being copied to the display (the "if (!g_demo_mode)" checks above), so the
// real sensors and demo_task never fight over the same numbers.
void adc_task(void *arg) {
    int64_t last_temp_ms = 0;
    int64_t last_rpm_ms  = 0;

    while (1) {
        int64_t now_ms = esp_timer_get_time() / 1000;

        if (now_ms - last_temp_ms >= TEMP_UPDATE_DELAY) {
            last_temp_ms = now_ms;
            sample_coolant_temp();
        }

        if (now_ms - last_rpm_ms >= RPM_SAMPLE_MS) {
            last_rpm_ms = now_ms;
            sample_rpm();
        }

        vTaskDelay(pdMS_TO_TICKS(ADC_UPDATE_PERIOD_MS));
    }
}

//------------------- coolant thermometer (RPMAFR screen) -------------------//
// ui_Temp1 is the column, ui_Temp2 the bulb. Colour bands decided 2026-12-09
// (CLAUDE.md Sec.14 #4): red starts at the same point as the voice alert.
#define TEMP_BAND_OK_C        60.0f    // below: cold (blue)
#define TEMP_BAND_HOT_C       95.0f    // from here: hot (yellow)
#define TEMP_BAND_VERY_HOT_C  100.0f   // above: very hot (red)

#define TEMP_COLOR_COLD       0x1E88E5
#define TEMP_COLOR_OK         0x14A604
#define TEMP_COLOR_HOT        0xF5D000
#define TEMP_COLOR_HOT_DAY    0xB07800  // yellow is too faint on the day palette's cream
#define TEMP_COLOR_VERY_HOT   0xF80303
#define TEMP_COLOR_NO_READING 0x606060  // sender open/shorted

// Column geometry: height in px equals the temperature in C (0-100), and its
// centre moves from y=250 at 0 C to y=200 at 100 C, proportionally - so the
// bottom edge stays fixed at y=250 and the column grows upwards.
#define TEMP_BAR_MAX_C        100
#define TEMP_BAR_Y_AT_0C      250

// At or above this the column and bulb blink, TEMP_BLINK_MS on / off.
#define TEMP_BLINK_FROM_C     100.0f
#define TEMP_BLINK_MS         500

static uint32_t temp_band_color(float temp_c) {
    if (temp_c < TEMP_BAND_OK_C)        return TEMP_COLOR_COLD;
    if (temp_c < TEMP_BAND_HOT_C)       return TEMP_COLOR_OK;
    if (temp_c <= TEMP_BAND_VERY_HOT_C) return day_night_is_day() ? TEMP_COLOR_HOT_DAY : TEMP_COLOR_HOT;
    return TEMP_COLOR_VERY_HOT;
}

static void update_temp_thermometer(float temp_c, bool valid) {
    static int last_height = -1;
    static uint32_t last_color = UINT32_MAX;

    int height = 0;
    if (valid) {
        height = (int)(temp_c + 0.5f);
        if (height < 0) height = 0;
        if (height > TEMP_BAR_MAX_C) height = TEMP_BAR_MAX_C;
    }
    if (height != last_height) {
        lv_obj_set_height(ui_Temp1, height);
        lv_obj_set_y(ui_Temp1, TEMP_BAR_Y_AT_0C - height / 2);
        last_height = height;
    }

    uint32_t color = valid ? temp_band_color(temp_c) : TEMP_COLOR_NO_READING;
    if (color != last_color) {
        lv_obj_set_style_bg_color(ui_Temp1, lv_color_hex(color), LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_bg_color(ui_Temp2, lv_color_hex(color), LV_PART_MAIN | LV_STATE_DEFAULT);
        last_color = color;
    }

    // Blink while at/over TEMP_BLINK_FROM_C; otherwise always shown.
    static bool shown = true;
    bool want_shown = true;
    if (valid && temp_c >= TEMP_BLINK_FROM_C) {
        int64_t now_ms = esp_timer_get_time() / 1000;
        want_shown = (now_ms / TEMP_BLINK_MS) % 2 == 0;
    }
    if (want_shown != shown) {
        lv_obj_set_hidden(ui_Temp1, !want_shown);
        lv_obj_set_hidden(ui_Temp2, !want_shown);
        shown = want_shown;
    }
}

void update_water_temp(float new_value, bool valid) {
    static bool last_valid = true;

    update_temp_thermometer(new_value, valid);

    if (valid_state_dropped(&last_valid, valid)) {
        lv_label_set_text(ui_TempV2, "--");
    }
    if (!valid) return;

    char buf[12];
    snprintf(buf, sizeof(buf), "%.0f", new_value);
    if (set_label_if_changed(ui_TempV2, buf)) {
        #if ENABLE_LOGS
            LOG_NOISY("TEMP", "value=%.0f", new_value);
        #endif
    }
}

void update_rpm(int rpm) {
    static int16_t last_angle = INT16_MIN;

    int32_t angle = RPM_NEEDLE_ANGLE_0RPM +
        (int32_t)rpm * (RPM_NEEDLE_ANGLE_MAX_RPM - RPM_NEEDLE_ANGLE_0RPM) / RPM_DIAL_MAX_RPM;
    if (angle < RPM_NEEDLE_ANGLE_0RPM)    angle = RPM_NEEDLE_ANGLE_0RPM;
    if (angle > RPM_NEEDLE_ANGLE_MAX_RPM) angle = RPM_NEEDLE_ANGLE_MAX_RPM;

    // TEMP DIAGNOSTIC (2026-09-20) - remove once RPM is confirmed working.
    // Runs on the display side (gauge_timer, taskLVGL/core0) rather than
    // adc_task (core1) - confirms the value actually crosses the core
    // boundary intact, and that ui_RpmD is still the widget type
    // set_needle_rotation() expects (in case a SquareLine re-export changed
    // it again since the last fix).
    static int64_t last_diag_ms = 0;
    if (rpm_diag_log_due(&last_diag_ms)) {
        LOG_NOISY("RPM_RAW", "update_rpm received=%d angle=%d is_image=%d",
                 rpm, (int)angle, (int)lv_obj_check_type(ui_RpmD, &lv_image_class));
    }

    if (angle != last_angle) {
        set_needle_rotation(ui_RpmD, (int16_t)angle);
        last_angle = (int16_t)angle;
    }
}
