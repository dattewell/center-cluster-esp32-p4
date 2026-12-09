#pragma once

// Refreshes the GPS local-time label (ui_TimeV2, RPMAFR screen), blanking it
// while GPS doesn't have a valid time yet. Called every gauge_timer tick.
void update_gps_time_display(void);

// Refreshes the on-screen GPS status text. Call only from the LVGL task
// (gauge_timer).
void update_gps_debug_label(void);
