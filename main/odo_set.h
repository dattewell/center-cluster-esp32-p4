#pragma once

// Wires up Settings > OdoButton and the Set Odo screen (see odo_set.c).
// Call with the LVGL lock held, after ui_init() and odometer_init().
void odo_set_init(void);
