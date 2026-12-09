#pragma once
#include <stdbool.h>

// Day/night colouring for the RPMAFR screen, switched by the headlights
// (headlights_on(), the same state that dims the backlight in brightness.c).
//
//   Night (headlights on): the colours designed in SquareLine.
//   Day   (headlights off): cream background, dark brown text, lighter brown
//                           captions, the day tach scale image
//                           (ui_TachScaleDay instead of ui_TachScaleNight) and
//                           the thermometer icon tinted brown. The red needle
//                           keeps its own colour.
//
// MainSpeedo is not affected.

// true while the day palette is in use.
bool day_night_is_day(void);

// Remembers the SquareLine (night) colours. Call once with the LVGL lock
// held, after ui_init().
void day_night_init(void);

// Applies the palette when the headlight state changes. Call every
// gauge_timer tick, after headlights_update().
void day_night_update(void);
