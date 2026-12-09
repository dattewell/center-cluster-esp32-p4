#pragma once
#include "nvs.h"
#include "lvgl.h"

typedef enum {
    UI_SCREEN_MAIN_SPEEDO = 0,
    // 1 was the removed OtherData screen; a stored 1 now falls back to
    // MainSpeedo. Keep RPMAFR at 2 so existing NVS values stay valid.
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

// Registers screen_loaded_cb() (persists which of the two gauge screens was
// last active, logs every change) on the gauge and settings screens.
void ui_state_wire_screen_events(void);

// One-shot lv_timer callback: switches from BootScreen to whichever screen
// was last selected, kicking off the speedo needle sweep only when that
// screen is MainSpeedo.
void boot_to_last_screen_cb(lv_timer_t *timer);
