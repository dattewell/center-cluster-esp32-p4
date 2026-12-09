#pragma once
#include "lvgl.h"

// Always running (started unconditionally in app_main()), but only writes
// to the shared gauge data bus while g_demo_mode is on.
void demo_task(void *arg);

// Creates the persistent "DEMO" badge (lv_layer_top(), visible on every
// screen whenever g_demo_mode is on). Call once from app_main(), before
// cpu_stats_init() (which anchors itself to this badge's position).
void demo_badge_init(void);

// The DEMO badge widget, for other UI init code (currently cpu_stats.c) to
// position itself relative to.
lv_obj_t *demo_badge_widget(void);

// Registers the demo-mode switch handler on ui_DemoSwitch (Settings3 screen).
void demo_ui_wire_events(void);
