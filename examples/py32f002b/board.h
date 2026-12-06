#ifndef PY32_MOTOR_BOARD_H
#define PY32_MOTOR_BOARD_H

#include "py32f002bx5.h"
#include "edev_foc.h"

/* Example values for a 12 V board. Match these to the schematic and motor. */
#define BOARD_TIMER_HZ           24000000u
#define BOARD_PWM_HZ             2000u
#define BOARD_DEADTIME_DTG       12u      /* CKD=DIV1: 500 ns at 24 MHz */
#define BOARD_HIGH_ACTIVE_LOW    0        /* Levels at the translator INPUT */
#define BOARD_LOW_ACTIVE_LOW     0
#define BOARD_BREAK_ACTIVE_LOW   0
#define BOARD_HALL_INVERT        0
#define BOARD_SAMPLE_TIMEOUT_MS  3u

#define BOARD_ADC_VREF_V         3.3f
#define BOARD_CURRENT_V_PER_A    0.5f     /* Bidirectional, zero near Vref/2 */
#define BOARD_BUS_DIVIDER_GAIN   11.0f    /* Vbus / Vadc */
#define BOARD_NTC_PULLUP_OHM     10000.0f /* Vref -- pullup -- ADC -- NTC -- GND */
#define BOARD_NTC_R25_OHM        10000.0f
#define BOARD_NTC_BETA_K         3950.0f
#define BOARD_WINDING_NTC        0        /* Fit PA7 NTC before enabling */
#define BOARD_RUN_CURRENT_A      0.20f
#define BOARD_MAX_COMMAND_A      0.50f
#define BOARD_TRIP_CURRENT_A     1.20f
#define BOARD_BUS_MIN_V          9.0f
#define BOARD_BUS_MAX_V          15.0f

extern const edev_foc_ops_t board_ops;
bool board_bridge_init(void);
void board_inhibit(void);
bool board_break_active(void);
bool board_rearm_break(void);
bool board_adc_start(void);
bool board_sample_fresh(void);
void board_temperatures(edev_foc_temperatures_t *out);
uint32_t board_millis(void);
void app_sample(const edev_foc_sample_t *sample);

#endif
