#pragma once
#include <stdbool.h>

// Day/night colouring for the RPMAFR screen, switched by the headlights
// (the same debounced GPIO50 state that dims the backlight, brightness.c).
//
//   Night (headlights on): the colours designed in SquareLine.
//   Day   (headlights off): cream background, dark brown text, lighter brown
//                           captions; the tach markings and thermometer icon
//                           are tinted brown. The red/amber tach zone and the
//                           red needle keep their own colours.
//
// MainSpeedo is not affected.

// true while the day palette is in use.
bool day_night_is_day(void);

// Remembers the SquareLine (night) colours. Call once with the LVGL lock
// held, after ui_init().
void day_night_init(void);

// Applies the palette when the headlight state changes. Call every
// gauge_timer tick, after update_brightness().
void day_night_update(void);
