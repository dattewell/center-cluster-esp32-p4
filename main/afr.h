#pragma once
#include <stdint.h>

//-------------AFR power gating (BTS7004 on GPIO51)-------------//
// The AFR UART level shifter used to be a single TXB0104D with a
// software-controlled OE pin (AFR_OE_GPIO, was GPIO28). The schematic now
// uses two single-bit SN74LVC1T45 shifters (one per UART direction) with
// their DIR pins hardwired to GND - fixed-direction, no enable pin at all,
// so translation just follows whichever side has power. That power already
// comes from the same BTS7004 rail this gate switches, so there's nothing
// left for a GPIO to enable here.
//
// GPIO51 drives U3 (BTS7004-1EPP) pin 2, IN, per netlist (Net-(J3-51):
// R14.2, R6.1 -> U3.2). GPIO4 was tried earlier and is physically
// unconnected on this board (terminates at J3 pin 18, no further net) - it
// would have silently done nothing.
#define AFR_ENABLE_GPIO      51     // BTS7004-1EPP IN - powers the AFR sensor
// Driven LOW at boot (app_main) and raised/lowered alongside AFR_ENABLE_GPIO
// in update_afr_power_gate(). Reading IS (GPIO21) isn't implemented yet.
#define AFR_DEN_GPIO         49     // BTS7004-1EPP DEN - HIGH enables IS output
#define RPM_MIN_RUNNING      500    // must be at/above this to start qualifying AFR power-on
#define RPM_QUALIFY_MS       30000  // sustained duration above RPM_MIN_RUNNING before AFR powers on
#define RPM_STOPPED_BELOW    100    // below this is treated as "engine stopped", not just idling low
#define RPM_STOPPED_HOLD_MS  5000   // sustained duration below RPM_STOPPED_BELOW before AFR powers back off
//-------------------------------------------------------------------------------------//

//-------------AFR UART (14point7 Spartan)-------------//
// TX/RX assignment per schematic: AFR_TX on U4 (GPIO52), AFR_RX on U5 (GPIO48).
#define AFR_UART_NUM   UART_NUM_1
#define AFR_TX_PIN     52
#define AFR_RX_PIN     48
#define AFR_BAUD_RATE  9600
//--------------------------------------------------------------------//

// AFR gauge angle range, calibrated against the dial artwork. Shared with
// demo.c's synthetic sweep.
#define AFR_GAUGE_MIN_VALUE    10.0f
#define AFR_GAUGE_MAX_VALUE    18.0f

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

// Converts the latest AFR reading to the AFR needle's angle range and
// refreshes the AFR label/needle/quality-dot. Shows "--" instead while the
// AFR sensor isn't powered on at all, or blanks it whenever the temperature
// state means the reading is unreliable. Takes the already-classified
// temperature state (see gauge_timer) rather than reclassifying it itself,
// since update_afr_status() needs the same classification.
void update_afr(float new_value, afr_temp_state_t afr_state);

// Drives the three AFR sensor-temperature widgets (ui_AFRStatusBad/Good and
// the combined ui_AFRStatus) from one classification.
void update_afr_status(float temp_c, afr_temp_state_t state);

// Enables the AFR sensor's power once RPM has been sustained above
// RPM_MIN_RUNNING for RPM_QUALIFY_MS, and keeps it on through brief dips -
// only powering back off once RPM has been genuinely near zero (engine
// stopped) for RPM_STOPPED_HOLD_MS. Called from adc_task (sensors.c) each
// time a fresh RPM sample is available.
void update_afr_power_gate(int rpm);

// Request/response protocol task, talking to the 14point7 Spartan 3 Lite
// over UART only while the AFR sensor is powered (update_afr_power_gate()).
void afr_task(void *arg);
