#pragma once
#include <stdint.h>
#include <stdbool.h>

//-------------AFR power gating (BTS7004 PROFET)-------------//
// The only thing switched here is the sensor's 12 V supply, through
// AFR_ENABLE_GPIO (PROFET IN). AFR_DEN_GPIO (PROFET DEN) follows it, so the
// current-sense output is valid whenever the heater is on - though reading
// it (AFR_IS_ADC_CHANNEL) isn't implemented yet. Pins are in pins.h.
//
// The two UART level shifters (U4, U5) are always active - there is no
// enable pin for firmware to drive (CLAUDE.md Sec.7).
#define RPM_MIN_RUNNING      500    // must be at/above this to start qualifying AFR power-on
#define RPM_QUALIFY_MS       30000  // sustained duration above RPM_MIN_RUNNING before AFR powers on
#define RPM_STOPPED_BELOW    100    // below this is treated as "engine stopped", not just idling low
#define RPM_STOPPED_HOLD_MS  5000   // sustained duration below RPM_STOPPED_BELOW before AFR powers back off
//-------------------------------------------------------------------------------------//

//-------------AFR UART (14point7 Spartan)-------------//
// Pins and UART number are in pins.h (TX via U4, RX via U5).
#define AFR_BAUD_RATE  9600
//--------------------------------------------------------------------//

//-------------------------AFR sensor (LSU ADV) temperature status-------------------------//
// Thresholds per the LSU ADV element's operating spec: below 350C the
// controller is still waiting out the condensation phase (no valid data);
// 350-730C the heater is ramping; 730-820C is the element's rated operating
// range (AFR valid); 820-900C the heater has backed off and exhaust heat
// alone is pushing the cell hotter than rated, so AFR is still shown but
// flagged; above 900C is an alarm condition and AFR should be treated as
// unreliable.
typedef enum {
    AFR_TEMP_STATE_COLD,
    AFR_TEMP_STATE_HEATING,
    AFR_TEMP_STATE_OPERATING,
    AFR_TEMP_STATE_WARNING_HOT,
    AFR_TEMP_STATE_TOO_HOT,
} afr_temp_state_t;

afr_temp_state_t afr_classify_temp(float temp_c);

// True while the Spartan has sent a valid reading within the last second
// (always true in demo mode). Drives whether the AFR widgets are shown.
bool afr_link_up(void);

// Enables the AFR sensor's power once RPM has been sustained above
// RPM_MIN_RUNNING for RPM_QUALIFY_MS, and keeps it on through brief dips -
// only powering back off once RPM has been genuinely near zero (engine
// stopped) for RPM_STOPPED_HOLD_MS. Called from adc_task (sensors.c) each
// time a fresh RPM sample is available.
void update_afr_power_gate(int rpm);

// Request/response protocol task, talking to the 14point7 Spartan 3 Lite
// over UART only while the AFR sensor is powered (update_afr_power_gate()).
void afr_task(void *arg);
