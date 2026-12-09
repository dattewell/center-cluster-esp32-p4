// Set Odo screen (ui_SetOdo, designed in SquareLine): view and change the
// odometer by hand. Opened from Settings > OdoButton.
//
//   - lblNewOdo shows the current odometer when the screen opens.
//   - Miles / KMs choose the units shown and typed. They start on, and
//     change, the system Settings1 > Odometer unit (display_units.h).
//   - Digits only work after CLR has been pressed. Up to 6 digits.
//   - SET saves the typed number (if any digits were typed) and goes back to
//     Settings. With nothing typed it just goes back, odometer unchanged - so
//     SET is also the way out.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lvgl.h"
#include "ui.h"
#include "ui_helpers.h"
#include "odometer/odometer.h"
#include "odo_set.h"
#include "display_units.h"

#define METERS_PER_MILE  1609.344
#define MAX_DIGITS       6        // 999999 - the odometer rolls over at 1,000,000 miles

static bool s_entering;           // CLR pressed: digits are being typed
static char s_digits[MAX_DIGITS + 1];

// lblNewOdo uses the DSEG7 seven-segment font, which can only draw digits and
// '-' cleanly (letters come out as segment shapes, e.g. "miles" -> "N.LE"), so
// it shows the number only. The highlighted Miles/KMs button shows the units.
static void refresh(void) {
    char text[16];
    if (s_entering) {
        // What's been typed so far; "-" until the first digit.
        snprintf(text, sizeof(text), "%s", s_digits[0] ? s_digits : "-");
    } else {
        double m = (double)odometer_get_meters();
        long shown = (long)(m / (display_odo_km() ? 1000.0 : METERS_PER_MILE) + 0.5);
        snprintf(text, sizeof(text), "%ld", shown);
    }
    lv_label_set_text(ui_lblNewOdo, text);

    // Highlight the selected unit button.
    if (display_odo_km()) { lv_obj_add_state(ui_btbKMs, LV_STATE_CHECKED);    lv_obj_remove_state(ui_btnMiles, LV_STATE_CHECKED); }
    else                  { lv_obj_add_state(ui_btnMiles, LV_STATE_CHECKED);  lv_obj_remove_state(ui_btbKMs, LV_STATE_CHECKED); }
}

// Every time the screen opens: show the current odometer, nothing typed.
static void screen_load_cb(lv_event_t *e) {
    s_entering = false;
    s_digits[0] = '\0';
    refresh();
}

static void digit_cb(lv_event_t *e) {
    if (!s_entering) return;                       // CLR first
    size_t len = strlen(s_digits);
    if (len >= MAX_DIGITS) return;
    s_digits[len] = (char)('0' + (int)(intptr_t)lv_event_get_user_data(e));
    s_digits[len + 1] = '\0';
    refresh();
}

static void clear_cb(lv_event_t *e) {
    s_entering = true;
    s_digits[0] = '\0';
    refresh();
}

static void units_cb(lv_event_t *e) {
    display_set_odo_km((bool)(intptr_t)lv_event_get_user_data(e));
    refresh();   // typed digits keep their number; they're now read in the new units
}

static void set_cb(lv_event_t *e) {
    if (s_entering && s_digits[0] != '\0') {
        double value = (double)strtoul(s_digits, NULL, 10);
        odometer_set_meters((uint64_t)(value * (display_odo_km() ? 1000.0 : METERS_PER_MILE) + 0.5));
    }
    s_entering = false;
    s_digits[0] = '\0';
    _ui_screen_change(&ui_Settings1, LV_SCREEN_LOAD_ANIM_FADE_ON, 300, 0, &ui_Settings1_screen_init);
}

static void open_cb(lv_event_t *e) {
    _ui_screen_change(&ui_SetOdo, LV_SCREEN_LOAD_ANIM_FADE_ON, 300, 0, &ui_SetOdo_screen_init);
}

void odo_set_init(void) {
    lv_obj_t *digits[10] = {
        ui_BtnZero, ui_BtnOne, ui_BtnTwo, ui_BtnThree, ui_BtnFour,
        ui_BtnFive, ui_BtnSix, ui_BtnSeven, ui_BtnEight, ui_BtnNine,
    };
    for (int i = 0; i < 10; i++) {
        lv_obj_add_event_cb(digits[i], digit_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    lv_obj_add_event_cb(ui_BtbClearOdo, clear_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_btnMiles, units_cb, LV_EVENT_CLICKED, (void *)(intptr_t)false);
    lv_obj_add_event_cb(ui_btbKMs,  units_cb, LV_EVENT_CLICKED, (void *)(intptr_t)true);
    lv_obj_add_event_cb(ui_BtbSetOdo, set_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_SetOdo, screen_load_cb, LV_EVENT_SCREEN_LOAD_START, NULL);
    lv_obj_add_event_cb(ui_OdoButton, open_cb, LV_EVENT_CLICKED, NULL);
}
