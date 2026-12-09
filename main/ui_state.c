#include "ui_state.h"
#include "speedo.h"
#include "build_config.h"
#include "ui.h"
#include "esp_log.h"

static const char *TAG_SCREEN = "SCREEN";

//-------------------------last-screen persistence-------------------------//
// Remembers which of the two gauge screens (MainSpeedo/RPMAFR) was on-screen
// when the unit was last powered off, so boot returns there instead of
// always landing on MainSpeedo. Screen-change events fire from
// SquareLine-generated swipe handlers already wired up in the generated
// screen files (ui/screens/), so rather than editing those (they get
// overwritten on every SquareLine re-export), this listens for LVGL's own
// LV_EVENT_SCREEN_LOADED event, which _ui_screen_change()'s lv_screen_load_anim()
// fires on any screen change regardless of what triggered it.
#define UI_STATE_NAMESPACE "ui_state"
#define UI_STATE_KEY_SCREEN "last_screen"

static nvs_handle_t ui_state_handle;

void ui_state_init(void) {
    ESP_ERROR_CHECK(nvs_open(UI_STATE_NAMESPACE, NVS_READWRITE, &ui_state_handle));
}

nvs_handle_t ui_state_get_handle(void) {
    return ui_state_handle;
}

static ui_screen_id_t ui_state_load_last_screen(void) {
    uint8_t screen_id = UI_SCREEN_MAIN_SPEEDO;
    nvs_get_u8(ui_state_handle, UI_STATE_KEY_SCREEN, &screen_id);
    if (screen_id != UI_SCREEN_RPMAFR) screen_id = UI_SCREEN_MAIN_SPEEDO;
    return (ui_screen_id_t)screen_id;
}

// Logs every screen change (diagnostic breadcrumb - lets a lockup/hang be
// correlated with exactly which screen it happened on/near) and, for the
// two gauge screens only, persists it as the boot-to screen. The Settings
// screens are intentionally not persisted - booting straight to a menu
// instead of a gauge screen would be a worse default than always landing
// on MainSpeedo/whatever gauge screen was last active.
static void screen_loaded_cb(lv_event_t *e) {
    lv_obj_t *screen = lv_event_get_target(e);
    const char *screen_name;
    bool persist = true;
    uint8_t screen_id = 0;

    if (screen == ui_MainSpeedo)      { screen_name = "MainSpeedo"; screen_id = UI_SCREEN_MAIN_SPEEDO; }
    else if (screen == ui_RPMAFR)     { screen_name = "RPMAFR";     screen_id = UI_SCREEN_RPMAFR; }
    else if (screen == ui_Settings1)  { screen_name = "Settings1";  persist = false; }
    else if (screen == ui_Settings2)  { screen_name = "Settings2";  persist = false; }
    else if (screen == ui_Settings3)  { screen_name = "Settings3";  persist = false; }
    else                              { screen_name = "unknown";    persist = false; }

    #if ENABLE_LOGS
        ESP_LOGI(TAG_SCREEN, "-> %s", screen_name);
    #endif

    if (!persist) return;

    nvs_set_u8(ui_state_handle, UI_STATE_KEY_SCREEN, screen_id);
    nvs_commit(ui_state_handle);
}

void ui_state_wire_screen_events(void) {
    lv_obj_t *screens[] = { ui_MainSpeedo, ui_RPMAFR, ui_Settings1, ui_Settings2, ui_Settings3 };
    for (size_t i = 0; i < sizeof(screens) / sizeof(screens[0]); i++) {
        lv_obj_add_event_cb(screens[i], screen_loaded_cb, LV_EVENT_SCREEN_LOADED, NULL);
    }
}
//----------------------------------------------------------------------------//

void boot_to_last_screen_cb(lv_timer_t *timer) {
    lv_timer_del(timer);

    switch (ui_state_load_last_screen()) {
        case UI_SCREEN_RPMAFR:
            _ui_screen_change(&ui_RPMAFR, LV_SCREEN_LOAD_ANIM_FADE_ON, 100, 0, &ui_RPMAFR_screen_init);
            break;
        default:
            _ui_screen_change(&ui_MainSpeedo, LV_SCREEN_LOAD_ANIM_FADE_ON, 100, 0, &ui_MainSpeedo_screen_init);
            // g_demo_mode always starts false (see its declaration), so this
            // always wants the real boot sweep at this point regardless.
            start_speedo_boot_sweep();
            break;
    }
}
