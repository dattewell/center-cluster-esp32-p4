#pragma once

// Settings > Time Zone dropdown (ui_TimeZone, made in SquareLine). Fills the
// dropdown with the zone list, applies the saved zone (default New Zealand)
// and saves each new choice to NVS so it survives a reboot. The on-screen
// clock and the SD log's times follow it straight away.
//
// Call with the LVGL lock held, after ui_init() and ui_state_init().
void timezone_init(void);
