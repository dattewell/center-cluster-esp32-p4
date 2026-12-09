#include "brightness.h"
#include "ui_state.h"
#include "build_config.h"
#include "ui.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"

static const char *TAG_BRIGHTNESS = "BRIGHTNESS";

//-------------Headlight sense (GPIO50) - dims the display at night-------------//
// Board already has an external 4k7 pull-up (R18), so no internal pull is
// strictly needed (app_main() sets one anyway - see its comment). Debounced
// in software - a bad earth or a flash-to-pass must not flicker the display
// - and brightness ramps smoothly between day/night levels rather than
// stepping, per CLAUDE.md Sec.6's suggested behaviour.
#define HEADLIGHT_DEBOUNCE_MS   300
#define BRIGHTNESS_DAY_PCT      50   // matches the existing boot default
#define BRIGHTNESS_NIGHT_PCT    40
#define BRIGHTNESS_RAMP_MS      1000

#define UI_STATE_KEY_DAY_PCT   "day_pct"
#define UI_STATE_KEY_NIGHT_PCT "night_pct"

// Runtime values, adjustable via ui_Daytime/ui_Nightime sliders (Settings
// screen) and persisted to NVS - see brightness_prefs_load(). The #defines
// above are just the fallback used until a saved value exists.
static uint8_t g_brightness_day_pct = BRIGHTNESS_DAY_PCT;
static uint8_t g_brightness_night_pct = BRIGHTNESS_NIGHT_PCT;

// File-scope (not update_brightness()'s locals) so brightness_slider_changed_cb()
// can nudge them directly for a live preview while dragging - see its
// comment. update_brightness() is still the only thing that ever calls
// bsp_display_brightness_set(), so there's exactly one writer to the
// display driver; the slider callback only ever adjusts the *target* this
// function already reads on its next tick (within 10ms - gauge_timer's
// period), never the driver itself.
static bool s_headlights_on = false;
static int s_ramp_from_pct = BRIGHTNESS_DAY_PCT;

bool brightness_headlights_on(void) {
    return s_headlights_on;
}
static int s_ramp_to_pct = BRIGHTNESS_DAY_PCT;

void brightness_prefs_load(void) {
    uint8_t day = g_brightness_day_pct;
    uint8_t night = g_brightness_night_pct;
    nvs_get_u8(ui_state_get_handle(), UI_STATE_KEY_DAY_PCT, &day);
    nvs_get_u8(ui_state_get_handle(), UI_STATE_KEY_NIGHT_PCT, &night);
    g_brightness_day_pct = day;
    g_brightness_night_pct = night;

    // update_brightness()'s ramp targets are compile-time-initialized above
    // (before any NVS value exists), so apply the real loaded day value to
    // them here, once, before gauge_timer's first tick ever reads them.
    // s_headlights_on itself still correctly starts false/day-mode; only the
    // day-mode *value* needed fixing up.
    s_ramp_from_pct = s_ramp_to_pct = g_brightness_day_pct;
}

// Reads the debounced headlight state and smoothly ramps display brightness
// between day/night levels (HEADLIGHT_DEBOUNCE_MS/BRIGHTNESS_RAMP_MS above).
// Re-targeting mid-ramp (e.g. a quick on/off/on) starts from wherever the
// brightness currently is, not the old target, so it never jumps.
void update_brightness(void) {
    static bool raw_last = false;
    static int64_t debounce_since_ms = 0;
    static int64_t ramp_start_ms = 0;
    static int last_applied_pct = -1;

    int64_t now_ms = esp_timer_get_time() / 1000;
    bool raw_on = (gpio_get_level(HEADLIGHT_GPIO) == 0);   // active LOW

    if (raw_on != raw_last) {
        raw_last = raw_on;
        debounce_since_ms = now_ms;
    }

    int64_t elapsed = now_ms - ramp_start_ms;
    int current_pct = (elapsed >= BRIGHTNESS_RAMP_MS)
        ? s_ramp_to_pct
        : s_ramp_from_pct + (int)((int64_t)(s_ramp_to_pct - s_ramp_from_pct) * elapsed / BRIGHTNESS_RAMP_MS);

    if ((now_ms - debounce_since_ms) >= HEADLIGHT_DEBOUNCE_MS && raw_on != s_headlights_on) {
        s_headlights_on = raw_on;
        s_ramp_from_pct = current_pct;
        s_ramp_to_pct = s_headlights_on ? g_brightness_night_pct : g_brightness_day_pct;
        ramp_start_ms = now_ms;
        current_pct = s_ramp_from_pct;
        #if ENABLE_LOGS
            ESP_LOGI(TAG_BRIGHTNESS, "headlights_on=%d -> ramping %d%% to %d%%", s_headlights_on, s_ramp_from_pct, s_ramp_to_pct);
        #endif
    }

    if (current_pct != last_applied_pct) {
        bsp_display_brightness_set(current_pct);
        last_applied_pct = current_pct;
    }
}

// Per-slider context for the shared callbacks below, passed via
// lv_obj_add_event_cb()'s user_data - avoids duplicating near-identical
// logic once for ui_Daytime and once for ui_Nightime.
typedef struct {
    lv_obj_t *slider;
    uint8_t *pct_var;
    lv_obj_t *value_label;
    const char *nvs_key;
    bool is_day;   // which mode this slider controls, for the live-preview check below
} brightness_slider_ctx_t;

static brightness_slider_ctx_t s_slider_ctx[2];

// Live-updates the running brightness value and its label as the slider
// moves, and - if this slider controls whichever mode is currently active
// (day slider while headlights are off, night slider while on) - the
// actual screen brightness too, so dragging shows an immediate result
// instead of only taking effect on the next headlight transition.
// s_ramp_from_pct/s_ramp_to_pct set equal makes update_brightness()'s next
// tick (within 10ms) apply this as a flat jump, not a smoothed ramp - a
// slider being actively dragged wants to track it directly. No NVS write
// here - see brightness_slider_released_cb() for why that's deferred to
// release instead of happening on every tick of the drag.
static void brightness_slider_changed_cb(lv_event_t *e) {
    brightness_slider_ctx_t *ctx = (brightness_slider_ctx_t *)lv_event_get_user_data(e);
    lv_obj_t *slider = (lv_obj_t *)lv_event_get_target(e);
    int value = (int)lv_slider_get_value(slider);

    *ctx->pct_var = (uint8_t)value;
    lv_label_set_text_fmt(ctx->value_label, "%d", value);

    if (ctx->is_day == !s_headlights_on) {
        s_ramp_from_pct = s_ramp_to_pct = value;
    }
}

// Commits the just-settled value to NVS once the user lets go, rather than
// on every LV_EVENT_VALUE_CHANGED tick during the drag - NVS has finite
// erase cycles (same reasoning as the odometer's 100 m write throttle,
// CLAUDE.md Sec.9), and a single drag can fire value-changed dozens of
// times.
static void brightness_slider_released_cb(lv_event_t *e) {
    brightness_slider_ctx_t *ctx = (brightness_slider_ctx_t *)lv_event_get_user_data(e);
    nvs_set_u8(ui_state_get_handle(), ctx->nvs_key, *ctx->pct_var);
    nvs_commit(ui_state_get_handle());
    #if ENABLE_LOGS
        ESP_LOGI(TAG_BRIGHTNESS, "%s -> %d%% (saved)", ctx->nvs_key, *ctx->pct_var);
    #endif
}

void brightness_ui_init(void) {
    // ui_init() already created ui_Daytime/ui_Nightime with SquareLine's
    // design-time defaults - override with whatever was actually loaded (or
    // the BRIGHTNESS_*_PCT fallback) before the user ever sees the Settings
    // screen. Clamped to each slider's real min/max in case a future
    // SquareLine re-export narrows the range past a saved value.
    s_slider_ctx[0] = (brightness_slider_ctx_t){
        .slider = ui_Daytime, .pct_var = &g_brightness_day_pct,
        .value_label = ui_DaytimeValue, .nvs_key = UI_STATE_KEY_DAY_PCT, .is_day = true,
    };
    s_slider_ctx[1] = (brightness_slider_ctx_t){
        .slider = ui_Nightime, .pct_var = &g_brightness_night_pct,
        .value_label = ui_NightimeValue, .nvs_key = UI_STATE_KEY_NIGHT_PCT, .is_day = false,
    };

    for (int i = 0; i < 2; i++) {
        brightness_slider_ctx_t *ctx = &s_slider_ctx[i];
        lv_slider_set_value(ctx->slider,
            LV_CLAMP(lv_slider_get_min_value(ctx->slider), (int32_t)*ctx->pct_var, lv_slider_get_max_value(ctx->slider)),
            LV_ANIM_OFF);
        lv_label_set_text_fmt(ctx->value_label, "%d", (int)lv_slider_get_value(ctx->slider));
        lv_obj_add_event_cb(ctx->slider, brightness_slider_changed_cb, LV_EVENT_VALUE_CHANGED, ctx);
        lv_obj_add_event_cb(ctx->slider, brightness_slider_released_cb, LV_EVENT_RELEASED, ctx);
    }
}
