#include "sensors.h"
#include "shared_state.h"
#include "gauge_ui.h"
#include "afr.h"
#include "build_config.h"
#include "ui.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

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

// Sender node: SENSOR_SUPPLY --[R_PULLUP]-- (node, straight into the ADC pin,
// no external divider) --[sender]-- GND, with a 100nF cap on the node for
// noise filtering. R_PULLUP is R1, ERJU6RD4700V (470R) per netlist/BOM -
// confirmed authoritative over both the 1k the schematic trace suggested and
// the 10k firmware previously assumed.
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

#define TEMP_NEEDLE_ANGLE_MIN    1950
#define TEMP_NEEDLE_ANGLE_MAX    2760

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

// Configures GPIO 47 as a PCNT (pulse counter) input, counting rising edges
// from the ignition coil signal after the H11L1 optoisolator's clean logic
// output. RPM is derived by periodically reading and clearing this count.
static pcnt_unit_handle_t rpm_pcnt_unit = NULL;

void rpm_pcnt_init(void) {
    // Counter can hold -1..30000 pulses before wrapping - far more headroom
    // than any real reading between two rpm_read_and_reset() calls needs.
    pcnt_unit_config_t unit_config = {
        .high_limit = 30000,
        .low_limit = -1,
    };
    // Allocates the actual PCNT hardware unit that does the counting.
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &rpm_pcnt_unit));

    // Tells the hardware to ignore any pulse shorter than 1000ns (1us) - a
    // hardware-level debounce so electrical noise on the signal can't be
    // miscounted as real ignition pulses.
    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000,  // ignore sub-microsecond noise glitches
    };
    // Applies that glitch filter to the unit just created.
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(rpm_pcnt_unit, &filter_config));

    // Picks which GPIO the counter watches for edges; level_gpio_num = -1
    // means "not gated by a second control pin", just count on that one pin.
    pcnt_chan_config_t chan_config = {
        .edge_gpio_num = RPM_PULSE_GPIO,
        .level_gpio_num = -1,
    };
    pcnt_channel_handle_t chan = NULL;
    // Creates a counting "channel" on the unit, wired to the GPIO above.
    ESP_ERROR_CHECK(pcnt_new_channel(rpm_pcnt_unit, &chan_config, &chan));
    // Configures what an edge actually does: do nothing (HOLD) on the
    // signal's rising edge, and count up (INCREASE) on its falling edge -
    // per CLAUDE.md Sec.5, the signal idles HIGH and the opto pulls it LOW
    // on each spark, so the falling edge is the actual spark event (the
    // rising edge is just the pulse ending, not precisely timed).
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan,
        PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE));

    // Powers on the PCNT unit so it's ready to count.
    ESP_ERROR_CHECK(pcnt_unit_enable(rpm_pcnt_unit));
    // Zeroes the count so old/startup noise isn't included in the first reading.
    ESP_ERROR_CHECK(pcnt_unit_clear_count(rpm_pcnt_unit));
    // Starts the unit actually counting incoming pulses.
    ESP_ERROR_CHECK(pcnt_unit_start(rpm_pcnt_unit));
}

// Reads and clears the pulse count, converting it into an instantaneous RPM
// figure using the elapsed time since the last call.
static int rpm_read_and_reset(void) {
    static int64_t last_read_us = 0;
    int64_t now_us = esp_timer_get_time();
    int64_t elapsed_us = (last_read_us == 0) ? ((int64_t)RPM_SAMPLE_MS * 1000) : (now_us - last_read_us);
    last_read_us = now_us;

    int count = 0;
    pcnt_unit_get_count(rpm_pcnt_unit, &count);
    pcnt_unit_clear_count(rpm_pcnt_unit);

    // TEMP DIAGNOSTIC (2026-09-20) - remove once RPM is confirmed working.
    // Prints the raw PCNT count every sample regardless of value, unlike the
    // rpm= log in adc_task which only logs on change - if count never leaves
    // 0 while the engine runs, that's a hardware-side signal problem (GPIO47
    // never toggling), not a firmware one.
    ESP_LOGI("RPM_RAW", "raw_pcnt_count=%d elapsed_us=%lld", count, (long long)elapsed_us);

    if (count <= 0 || elapsed_us <= 0) return 0;

    // rpm = (pulses / pulses_per_rev) / (elapsed_us / 60e6)
    return (int)(((int64_t)count * 60000000LL) / (RPM_PULSES_PER_REV * elapsed_us));
}

static float read_temp_resistance(int millivolts) {
    if (millivolts >= TEMP_OPEN_MV || millivolts <= TEMP_SHORT_MV) {
        return TEMP_R_INVALID;
    }
    float v = millivolts / 1000.0f;
    return R_PULLUP * (v / (SENSOR_SUPPLY - v));
}

// NTC Beta-model conversion (CLAUDE.md Sec.3): R25=730R, Beta=3763.
static float resistance_to_C(float R) {
    float inv_t = 1.0f / TEMP_T0_KELVIN + logf(R / TEMP_R25_OHMS) / TEMP_BETA;
    return 1.0f / inv_t - 273.15f;
}

void adc_task(void *arg) {
    // Main analog/pulse acquisition loop.  Each sensor group has its own
    // cadence so slow-changing values like temp do not waste cycles.
    //
    // Always runs, even while g_demo_mode is on - real sensors keep being
    // sampled and logged (useful diagnostic, and update_afr_power_gate()
    // must always reflect real RPM regardless of what's on screen - see
    // g_afr_enabled's comment). Only the writes into the shared gauge data
    // that feed the display are skipped while demo mode owns them, so this
    // task and demo_task never race over the same fields.
    int64_t last_temp_ms = 0;
    int64_t last_rpm_ms  = 0;
    static float water_filtered = -1;
    int last_logged_water_temp_c = INT32_MIN;
    int last_logged_rpm = INT32_MIN;


    while (1) {
        int64_t now_ms = esp_timer_get_time() / 1000;

        // ---------- Temperature Update ---------- //
        if (now_ms - last_temp_ms >= TEMP_UPDATE_DELAY) {
            last_temp_ms = now_ms;

            // Water temp (ADC1)
            int mv_water = sample_avg_adc1_mv(WATER_TEMP_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float R_water = read_temp_resistance(mv_water);
            bool water_sensor_connected = (R_water != TEMP_R_INVALID);
            if (!g_demo_mode) {
                gauge_data_set_water_temp_valid(water_sensor_connected);
            }

            if (water_sensor_connected) {
                float water_new = resistance_to_C(R_water);

                if (water_filtered < 0) water_filtered = water_new;

                water_filtered = water_filtered * 0.95f + water_new * 0.05f;

                if (!g_demo_mode) {
                    gauge_data_set_water_temp_c(water_filtered);
                }

                #if ENABLE_LOGS
                    int water_temp_c_int = (int)water_filtered;
                    if (water_temp_c_int != last_logged_water_temp_c) {
                        last_logged_water_temp_c = water_temp_c_int;
                        ESP_LOGI(TAG_TEMP, "Water: %.1fC", water_filtered);
                        //ESP_LOGI(TAG_TEMP, "mv_water=%d R_water=%.1f", mv_water, R_water);
                    }
                #endif
            }
        }

        // ---------- RPM / AFR power gate ---------- //
        if (now_ms - last_rpm_ms >= RPM_SAMPLE_MS) {
            last_rpm_ms = now_ms;
            int rpm = rpm_read_and_reset();
            // TEMP DIAGNOSTIC (2026-09-20) - remove once RPM is confirmed
            // working. Unconditional (unlike the dedup'd rpm= log below,
            // which only prints on change and so would print exactly once
            // if rpm is stuck at 0) - confirms every cycle whether demo mode
            // is gating the write to the shared gauge data (it shouldn't be,
            // if you're seeing real 0 on the dash and not a demo sweep).
            ESP_LOGI("RPM_RAW", "computed_rpm=%d g_demo_mode=%d", rpm, (int)g_demo_mode);
            if (!g_demo_mode) {
                gauge_data_set_rpm(rpm);
            }
            update_afr_power_gate(rpm);
            #if ENABLE_LOGS
                if (rpm != last_logged_rpm) {
                    last_logged_rpm = rpm;
                    ESP_LOGI(TAG_RPM, "rpm=%d", rpm);
                }
            #endif
        }

        vTaskDelay(pdMS_TO_TICKS(ADC_UPDATE_PERIOD_MS));
    }
}

void update_water_temp(float new_value, bool valid) {
    static bool last_valid = true;

    if (valid_state_dropped(&last_valid, valid)) {
        lv_label_set_text(ui_TempV, "--");
    }
    if (!valid) {
        lv_obj_add_flag(ui_TempD, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    lv_obj_remove_flag(ui_TempD, LV_OBJ_FLAG_HIDDEN);
    int16_t temp_angle = (int16_t)(TEMP_NEEDLE_ANGLE_MAX - (new_value - TEMP_GAUGE_MIN_VALUE)
        * (TEMP_NEEDLE_ANGLE_MAX - TEMP_NEEDLE_ANGLE_MIN) / (TEMP_GAUGE_MAX_VALUE - TEMP_GAUGE_MIN_VALUE));
    gauge_channel_t ch = { .value_label = ui_TempV, .mirror_label = NULL, .needle = ui_TempD, .log_tag = "TEMP", .angle_min = TEMP_NEEDLE_ANGLE_MIN, .angle_max = TEMP_NEEDLE_ANGLE_MAX, .decimals = 0 };
    update_gauge_channel(&ch, new_value, temp_angle);
}

void update_rpm(int rpm) {
    int16_t rpm_angle = (int16_t)(RPM_NEEDLE_ANGLE_0RPM +
        (int32_t)rpm * (RPM_NEEDLE_ANGLE_MAX_RPM - RPM_NEEDLE_ANGLE_0RPM) / RPM_DIAL_MAX_RPM);
    // TEMP DIAGNOSTIC (2026-09-20) - remove once RPM is confirmed working.
    // Runs on the display side (gauge_timer, taskLVGL/core0) rather than
    // adc_task (core1) - confirms the value actually crosses the core
    // boundary intact, and that ui_RpmD is still the widget type
    // set_needle_rotation() expects (in case a SquareLine re-export changed
    // it again since the last fix).
    ESP_LOGI("RPM_RAW", "update_rpm received=%d angle=%d is_image=%d",
             rpm, rpm_angle, (int)lv_obj_check_type(ui_RpmD, &lv_image_class));
    gauge_channel_t ch = { .value_label = ui_RpmV, .mirror_label = NULL, .needle = ui_RpmD, .log_tag = "RPM", .angle_min = RPM_NEEDLE_ANGLE_0RPM, .angle_max = RPM_NEEDLE_ANGLE_MAX_RPM, .decimals = 0 };
    update_gauge_channel(&ch, rpm, rpm_angle);
}
