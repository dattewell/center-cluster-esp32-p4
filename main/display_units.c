// Settings1 > Speed / Odometer unit dropdowns - see display_units.h.

#include "display_units.h"
#include "nvs.h"
#include "lvgl.h"
#include "ui.h"
#include "ui_state.h"
#include "odometer/odometer.h"
#include "esp_log.h"

static const char *TAG = "UNITS";
static const char *NVS_KEY_SPEED = "speed_units";
static const char *NVS_KEY_ODO   = "odo_units";

// Option indices, in the dropdowns' order in SquareLine ("MPH\nKM/H" and
// "Miles\nKilometers") - keep them in that order.
#define OPTION_IMPERIAL  0
#define OPTION_METRIC    1

// Read and written only on the LVGL task (gauge_timer and the dropdown
// callbacks), so no locking is needed.
static bool s_speed_kmh = false;
static bool s_odo_km = false;

bool display_speed_kmh(void) { return s_speed_kmh; }
bool display_odo_km(void)    { return s_odo_km; }

static void apply_speed_units(void) {
    lv_obj_set_hidden(ui_MainBackgroundMPH, s_speed_kmh);
    lv_obj_set_hidden(ui_MainBackgroundKM, !s_speed_kmh);
    lv_label_set_text(ui_SpeedType, s_speed_kmh ? "K M / H" : "M P H");
    // The needle and speed numbers follow on the next gauge_timer tick
    // (update_speedo() notices the change itself).
}

static bool load_option(const char *key) {
    uint8_t saved = OPTION_IMPERIAL;
    nvs_get_u8(ui_state_get_handle(), key, &saved);   // keeps the default if not saved yet
    return saved == OPTION_METRIC;
}

static void save_option(const char *key, bool metric) {
    nvs_set_u8(ui_state_get_handle(), key, metric ? OPTION_METRIC : OPTION_IMPERIAL);
    nvs_commit(ui_state_get_handle());
}

// Fires once each time a different option is picked, so writing NVS here is
// fine.
static void speed_changed_cb(lv_event_t *e) {
    s_speed_kmh = lv_dropdown_get_selected(ui_SpeedOption) == OPTION_METRIC;
    apply_speed_units();
    save_option(NVS_KEY_SPEED, s_speed_kmh);
    ESP_LOGI(TAG, "Speed units -> %s", s_speed_kmh ? "km/h" : "mph");
}

void display_set_odo_km(bool km) {
    if (km == s_odo_km) return;
    s_odo_km = km;
    odometer_set_unit_km(km);
    lv_dropdown_set_selected(ui_OdometerOption, km ? OPTION_METRIC : OPTION_IMPERIAL);
    save_option(NVS_KEY_ODO, km);
    ESP_LOGI(TAG, "Odometer units -> %s", km ? "km" : "miles");
}

static void odo_changed_cb(lv_event_t *e) {
    display_set_odo_km(lv_dropdown_get_selected(ui_OdometerOption) == OPTION_METRIC);
}

void display_units_init(void) {
    s_speed_kmh = load_option(NVS_KEY_SPEED);
    s_odo_km    = load_option(NVS_KEY_ODO);
    odometer_set_unit_km(s_odo_km);   // rolls over at 1,000,000 of the unit shown

    // The dial images cover the whole screen. SquareLine has exported them
    // clickable with gesture bubbling off, which swallows every swipe before
    // ui_event_MainSpeedo sees it. Make them pass touches to the screen.
    lv_obj_set_clickable(ui_MainBackgroundMPH, false);
    lv_obj_set_clickable(ui_MainBackgroundKM, false);

    apply_speed_units();
    lv_dropdown_set_selected(ui_SpeedOption, s_speed_kmh ? OPTION_METRIC : OPTION_IMPERIAL);
    lv_dropdown_set_selected(ui_OdometerOption, s_odo_km ? OPTION_METRIC : OPTION_IMPERIAL);
    lv_obj_add_event_cb(ui_SpeedOption, speed_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(ui_OdometerOption, odo_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
}
