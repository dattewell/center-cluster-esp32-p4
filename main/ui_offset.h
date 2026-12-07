#pragma once

// Shifts the whole SquareLine UI to line it up with the bezel. The panel sits
// off-centre behind the bezel, so everything is moved by a fixed number of
// pixels. 800 px / 86.4 mm = 9.26 px/mm.
//
// Tune these two values to adjust the position. They're in pixels.
// +X = right, +Y = down.
#define UI_OFFSET_X   49    // 5.5 mm right
#define UI_OFFSET_Y   21  // 2.5 mm up

// Call once, straight after ui_init(), with the LVGL lock held.
void ui_offset_init(void);
