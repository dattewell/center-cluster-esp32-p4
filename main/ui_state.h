#pragma once
#include "nvs.h"
#include "lvgl.h"

typedef enum {
    UI_SCREEN_MAIN_SPEEDO = 0,
    UI_SCREEN_OTHER_DATA  = 1,
    UI_SCREEN_RPMAFR      = 2,
} ui_screen_id_t;

// Opens the shared "ui_state" NVS namespace. Assumes nvs_flash_init() has
// already run (odometer_init() does this at boot). Must run before any other
// ui_state.h call, and before brightness_prefs_load()/brightness_ui_init()
// (brightness.c shares this same NVS handle for its own keys).
void ui_state_init(void);

// The shared "ui_state" NVS handle, opened by ui_state_init() - exposed so
// other modules (currently just brightness.c) can persist their own keys
// into the same namespace rather than each opening their own handle.
nvs_handle_t ui_state_get_handle(void);

// Registers screen_loaded_cb() (persists which of the three swipeable
// screens was last active) on all four screens.
void ui_state_wire_screen_events(void);

// One-shot lv_timer callback: switches from BootScreen to whichever screen
// was last selected, kicking off the speedo needle sweep only when that
// screen is MainSpeedo.
void boot_to_last_screen_cb(lv_timer_t *timer);
