// Debug Level dropdown on the Settings screen - see debug_level.h.

#include "nvs.h"
#include "lvgl.h"
#include "ui.h"
#include "ui_state.h"
#include "cpu_stats.h"
#include "debug_level.h"

static const char *TAG = "DEBUG_LEVEL";
static const char *NVS_KEY = "debug_level";

// Set from here rather than in SquareLine, so the list always matches
// debug_level_t whatever the export says. Same order as debug_level_t.
#define DEBUG_LEVEL_OPTIONS "No Debug\nInformational\nFull Debug\nFull Debug Excl GPS\nFuel Check"

// Read from every task, written only from the LVGL task. A single aligned
// int, so reads never see a half-written value.
static volatile debug_level_t s_level = DEBUG_LEVEL_DEFAULT;

debug_level_t debug_level_get(void) {
    return s_level;
}

static void apply(debug_level_t level) {
    s_level = level;
    esp_log_level_set("*", level == DEBUG_LEVEL_NONE ? ESP_LOG_WARN : ESP_LOG_INFO);

    // On-screen debug only at the Full levels; GPS text not at Excl GPS.
    bool full = (level == DEBUG_LEVEL_FULL || level == DEBUG_LEVEL_FULL_EXCL_GPS);
    if (ui_GPSDEBUG) lv_obj_set_hidden(ui_GPSDEBUG, level != DEBUG_LEVEL_FULL);
    cpu_stats_set_visible(full);
}

// Fires once each time a different option is picked, so writing NVS here is
// fine (unlike a slider, which fires on every step of a drag).
static void dropdown_changed_cb(lv_event_t *e) {
    debug_level_t level = (debug_level_t)lv_dropdown_get_selected(ui_DebugLevel);
    apply(level);
    nvs_set_u8(ui_state_get_handle(), NVS_KEY, (uint8_t)level);
    nvs_commit(ui_state_get_handle());
    ESP_LOGW(TAG, "Debug level -> %d", (int)level);   // W so it's logged at every level
}

void debug_level_init(void) {
    uint8_t saved = DEBUG_LEVEL_DEFAULT;
    nvs_get_u8(ui_state_get_handle(), NVS_KEY, &saved);   // keeps the default if not saved yet
    if (saved > DEBUG_LEVEL_LAST) saved = DEBUG_LEVEL_DEFAULT;

    lv_dropdown_set_options(ui_DebugLevel, DEBUG_LEVEL_OPTIONS);
    apply((debug_level_t)saved);
    lv_dropdown_set_selected(ui_DebugLevel, saved);
    lv_obj_add_event_cb(ui_DebugLevel, dropdown_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
}
