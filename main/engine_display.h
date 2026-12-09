#pragma once
#include <stdbool.h>

// Refreshes the RPM needle from the latest sample.
void update_rpm(int rpm);

// Refreshes the coolant temp label (0 dp) and thermometer (column height,
// position and colour band), or shows "--" and a grey, empty column while
// the sender reads as disconnected.
void update_water_temp(float new_value, bool valid);
