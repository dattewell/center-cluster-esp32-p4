#pragma once
#include "afr.h"

// Refreshes the AFR value label and mixture-quality dot (RPMAFR screen).
// Hides the value, ui_AFRStatus and ui_AFRLabel while there is no
// communication with the AFR unit (no valid reply for 1 s - includes the
// sensor being powered off), and blanks the value whenever the temperature
// state means the reading is unreliable. Takes the already-classified
// temperature state (see gauge_timer) rather than reclassifying it itself,
// since update_afr_status() needs the same classification.
void update_afr(float new_value, afr_temp_state_t afr_state);

// Drives the AFR sensor-temperature status label (ui_AFRStatus).
void update_afr_status(float temp_c, afr_temp_state_t state);
