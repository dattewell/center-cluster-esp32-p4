#include "demo.h"
#include "fuel_check.h"
#include "shared_state.h"
#include "sensors.h"
#include "afr.h"
#include "ui.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG_DEMO = "DEMO";

//-------------------------demo mode-------------------------//
// Ranges the synthetic values sweep across. Coolant covers every thermometer
// colour band; AFR spans rich to lean around stoichiometric 14.7.
#define DEMO_TEMP_MIN_C   40.0f
#define DEMO_TEMP_MAX_C   120.0f
#define DEMO_AFR_MIN      10.0f
#define DEMO_AFR_MAX      18.0f

// Triangle wave 0..1..0 over period_ms, phase-shifted by an arbitrary offset
// per gauge so they don't all peak/trough together.
static float demo_wave01(int64_t now_ms, int period_ms, int phase_ms) {
    int64_t t = (now_ms + phase_ms) % period_ms;
    int64_t half = period_ms / 2;
    return (t < half) ? ((float)t / half) : ((float)(period_ms - t) / half);
}

void demo_task(void *arg) {
    while (1) {
        if (g_demo_mode) {
            int64_t now_ms = esp_timer_get_time() / 1000;

            gauge_data_t demo_frame = {
                .rpm             = (int)(demo_wave01(now_ms, 4000, 0) * RPM_DIAL_MAX_RPM),
                .speed_mph       = demo_wave01(now_ms, 6000, 1500) * 80.0f,
                .water_temp_valid = true,
                .water_temp_c    = DEMO_TEMP_MIN_C
                    + demo_wave01(now_ms, 10000, 3000) * (DEMO_TEMP_MAX_C - DEMO_TEMP_MIN_C),
                .afr             = DEMO_AFR_MIN
                    + demo_wave01(now_ms, 7000, 2000) * (DEMO_AFR_MAX - DEMO_AFR_MIN),
                .afr_temp_c      = 200.0f + demo_wave01(now_ms, 9000, 4500) * 750.0f,  // sweeps all status bands
            };
            gauge_data_set_all(&demo_frame);
            // Fuel Check log: every 50 ms in demo mode, not every 10 ms frame.
            static int frame;
            if (++frame % 5 == 0) {
                fuel_check_notify(FUEL_SRC_RPM | FUEL_SRC_SPEED | FUEL_SRC_AFR);
            }
        }

        // Matches gauge_timer's own 10ms period - the 50ms this used to be
        // meant the gauge data bus only actually changed on 1 in 5
        // gauge_timer ticks, so needles (RPM especially, given its wide
        // sweep angle) visibly stair-stepped between updates instead of
        // moving smoothly. No benefit going faster than 10ms since
        // gauge_timer wouldn't see it.
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Persistent "DEMO" badge, visible on every screen whenever g_demo_mode is
// on - a driver glancing at the dash must never mistake a synthetic sweep
// for real sensor data. Built on lv_layer_top(), LVGL's dedicated overlay
// layer that renders above whichever SquareLine screen is currently active,
// rather than being added to each screen individually (which would mean
// hand-editing SquareLine-generated files that get overwritten on every
// re-export).
static lv_obj_t *s_demo_badge = NULL;

void demo_badge_init(void) {
    s_demo_badge = lv_label_create(lv_layer_top());
    lv_label_set_text(s_demo_badge, "DEMO");
    lv_obj_set_style_bg_color(s_demo_badge, lv_color_hex(0xE0242B), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(s_demo_badge, 255, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(s_demo_badge, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(s_demo_badge, &lv_font_montserrat_14, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_hor(s_demo_badge, 10, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_ver(s_demo_badge, 4, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_radius(s_demo_badge, 6, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_align(s_demo_badge, LV_ALIGN_TOP_MID, 0, 6);
    lv_obj_set_hidden(s_demo_badge, true);   // g_demo_mode starts false
}

lv_obj_t *demo_badge_widget(void) {
    return s_demo_badge;
}

// Wired to ui_DemoSwitch (Settings3 screen) via ui_event_DemoSwitch() in
// the SquareLine-generated ui_Settings3.c (ui_event_WifiSwitch() calls it
// too), which calls this on LV_EVENT_PRESSED -
// touch-down. lv_switch has its own built-in click-to-toggle behavior that
// runs independently and fires LV_EVENT_VALUE_CHANGED once the toggle
// actually settles - manually writing LV_STATE_CHECKED here as well (an
// earlier version of this did) fights that internal logic through an
// uncoordinated second path, which was producing both a visibly out-of-sync
// switch and, worse, apparent lockups (consistent with tripping an LVGL
// internal assert into LV_ASSERT_HANDLER's deliberate while(1) halt - see
// lv_conf.h). So this is intentionally a no-op with respect to switch/demo
// state now: demo_switch_value_changed_cb() below (LV_EVENT_VALUE_CHANGED)
// is the only thing that reads or writes g_demo_mode from the UI side.
void ChangeDemoMode(lv_event_t * e) {
}

// The actual demo-mode toggle handler - registered directly on ui_DemoSwitch
// for LV_EVENT_VALUE_CHANGED, which lv_switch fires itself once its own
// internal toggle has genuinely completed. Reads the settled state rather
// than flipping a separate flag, so there's exactly one writer of
// LV_STATE_CHECKED (LVGL's own switch logic) and exactly one reader
// (this). Also owns showing/hiding the DEMO badge, since that's a pure
// function of the now-correct g_demo_mode.
static void demo_switch_value_changed_cb(lv_event_t *e) {
    g_demo_mode = lv_obj_has_state(ui_DemoSwitch, LV_STATE_CHECKED);

    if (g_demo_mode) {
        lv_obj_set_hidden(s_demo_badge, false);
    } else {
        lv_obj_set_hidden(s_demo_badge, true);
    }

    ESP_LOGI(TAG_DEMO, "demo mode -> %s", g_demo_mode ? "ON" : "OFF");
}

void demo_ui_wire_events(void) {
    // Screens are created once and persist (see _ui_screen_change() in
    // ui_helpers.c - it only calls target_init() the first time), so
    // ui_DemoSwitch is never recreated on revisit and needs no re-sync here.
    lv_obj_add_event_cb(ui_DemoSwitch, demo_switch_value_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
}
