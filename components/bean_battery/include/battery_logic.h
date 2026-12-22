#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// The battery decisions of FSD 6.2 (BAT-01 ... BAT-06), based on the averaged voltage.
// Pure C: no RTOS, no hardware, no configuration access, so the PC tests run the exact same
// code as the device (tests/host/test_battery.py).

typedef enum
{
    BATTERY_NORMAL = 0,
    BATTERY_LOW, // BAT-01: the average stayed below low_voltage_v for 5 s
    BATTERY_CRITICAL // BAT-02: below critical_voltage_v
} battery_state_t;

typedef struct
{
    int low_mv; // low_voltage_v, in millivolts
    int critical_mv; // critical_voltage_v, in millivolts
    int64_t shutdown_ms; // shutdown_delay_s, in milliseconds (BAT-03); <= 0: no shutdown
} battery_limits_t;

typedef struct
{
    battery_state_t state;
    int64_t below_low_ms; // how long the average stayed below low_mv
    int64_t remaining_ms; // shutdown countdown; -1: no shutdown pending
} battery_logic_t;

void battery_logic_init(battery_logic_t *logic);

// One call per averaged voltage reading, from a single task.
//   mv: the smoothed average in millivolts; < 0: no reading yet, nothing changes
//   usb: powered from the connector; BAT-06: no signals and never a shutdown
//   in_flight: armed or in flight; BAT-04: the countdown pauses, it does not reset
//   dt_ms: elapsed time since the previous call
// Returns the shutdown countdown in milliseconds: -1: no shutdown pending, 0: shut down now (BAT-03).
int64_t battery_logic_step(battery_logic_t *logic,
                           int mv,
                           bool usb,
                           bool in_flight,
                           int64_t dt_ms,
                           const battery_limits_t *limits);

const char *battery_state_name(battery_state_t state);
