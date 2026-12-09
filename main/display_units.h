#pragma once
#include <stdbool.h>

// Settings1 > Speed (ui_SpeedOption) and Odometer (ui_OdometerOption)
// dropdowns. Each choice is saved in NVS and survives a reboot; both default
// to imperial (MPH, Miles). Only the display changes: speed is still carried
// in mph and distance in metres internally.
//
// Speed in km/h also swaps the MainSpeedo dial artwork (ui_MainBackgroundKM
// instead of ui_MainBackgroundMPH) and the needle scale.

// true when speed is shown in km/h, false for mph.
bool display_speed_kmh(void);

// true when the odometer is shown in kilometres, false for miles.
bool display_odo_km(void);

// Changes and saves the odometer unit from elsewhere (the Set Odo screen's
// Miles/KMs buttons), keeping the Settings1 dropdown in step. LVGL task only.
void display_set_odo_km(bool km);

// Loads the saved choices, applies them and wires up both dropdowns. Call
// with the LVGL lock held, after ui_init() and ui_state_init().
void display_units_init(void);
