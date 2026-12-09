#pragma once
#include "driver/uart.h"
#include "hal/adc_types.h"

// Every pin and peripheral the firmware uses on the DashRPM carrier board.
// Laid out like CLAUDE.md Sec.2, which is the single source of truth: if the
// two ever disagree, CLAUDE.md is right and this file is wrong.
//
// "J3" is the module-side (Waveshare / Pi-header) pin number.

//                                             GPIO  J3  Dir     Function
#define WATER_TEMP_ADC_CHANNEL  ADC_CHANNEL_4  // 20    13  analog  coolant temperature (ADC1)
#define AFR_IS_ADC_CHANNEL      ADC_CHANNEL_5  // 21    11  analog  PROFET current sense (ADC1) - not read yet
#define GPS_TX_PIN              28             // 28    15  out     GPS UART TX (ESP -> module)
#define GPS_RX_PIN              29             // 29     7  in      GPS UART RX (module -> ESP)
#define RPM_PULSE_GPIO          47             // 47    37  in      spark pulse from coil, active LOW
#define AFR_RX_PIN              48             // 48    33  in      AFR UART RX (Spartan -> ESP), via U5
#define AFR_DEN_GPIO            49             // 49    26  out     PROFET DEN, HIGH enables current sense
#define HEADLIGHT_GPIO          50             // 50    23  in      headlight sense, active LOW
#define AFR_ENABLE_GPIO         51             // 51    29  out     PROFET IN, HIGH = AFR heater on
#define AFR_TX_PIN              52             // 52    35  out     AFR UART TX (ESP -> Spartan), via U4

// UART peripherals. These are firmware choices, not wiring.
#define AFR_UART_NUM            UART_NUM_1
#define GPS_UART_NUM            UART_NUM_3

// Hazards (CLAUDE.md Sec.2):
//   GPIO21 (AFR_IS) and GPIO20 (coolant) are input/ADC only - never outputs.
//   GPIO51 (AFR_ENABLE) turns on the heater: it must stay LOW until
//   update_afr_power_gate() decides otherwise (forced LOW first thing in
//   app_main()).
//   GPIO4 is NOT the heater enable - it is unconnected on this board.
