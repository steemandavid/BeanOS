#include "battery_logic.h"

#define BATTERY_HYSTERESIS_MV 50 // BAT-01 and BAT-05: a signal and the countdown end 0.05 V above the limit
#define BATTERY_LOW_HOLD_MS   5000 // BAT-01: the signal starts when the average has been below the limit for 5 s

void battery_logic_init(battery_logic_t *logic)
{
    logic->state        = BATTERY_NORMAL;
    logic->below_low_ms = 0;
    logic->remaining_ms = -1;
}

int64_t battery_logic_step(battery_logic_t *logic,
                           int mv,
                           bool usb,
                           bool in_flight,
                           int64_t dt_ms,
                           const battery_limits_t *limits)
{
    if (usb)
    {
        // BAT-06: on the connector there are no battery signals and no shutdown
        logic->state        = BATTERY_NORMAL;
        logic->below_low_ms = 0;
        logic->remaining_ms = -1;
        return -1;
    }
    if (mv < 0 || limits == NULL)
    {
        // no reading yet: nothing changes
        return logic->remaining_ms;
    }

    bool under_critical = mv < limits->critical_mv;
    bool under_low      = mv < limits->low_mv;
    bool above_critical = mv >= limits->critical_mv + BATTERY_HYSTERESIS_MV;
    bool above_low      = mv >= limits->low_mv + BATTERY_HYSTERESIS_MV;

    if (under_critical)
    {
        if (logic->state != BATTERY_CRITICAL)
        {
            logic->state        = BATTERY_CRITICAL;
            logic->below_low_ms = 0;
            logic->remaining_ms = limits->shutdown_ms > 0 ? limits->shutdown_ms : -1;
        }
    }
    else if (logic->state == BATTERY_CRITICAL && above_critical)
    {
        // BAT-05: the count restarts when the average is back above critical + 0.05 V
        logic->state        = under_low ? BATTERY_LOW : BATTERY_NORMAL;
        logic->remaining_ms = -1;
        logic->below_low_ms = 0;
    }
    else if (logic->state != BATTERY_CRITICAL)
    {
        if (under_low)
        {
            logic->below_low_ms += dt_ms;
            if (logic->below_low_ms >= BATTERY_LOW_HOLD_MS)
            {
                logic->state = BATTERY_LOW;
            }
        }
        else if (above_low)
        {
            logic->state        = BATTERY_NORMAL;
            logic->below_low_ms = 0;
        }
        else if (logic->state == BATTERY_NORMAL)
        {
            logic->below_low_ms = 0; // BAT-01: 5 s without interruption. Separate dips do not add up
        }
    }

    if (logic->state == BATTERY_CRITICAL && logic->remaining_ms > 0 && !in_flight)
    {
        // BAT-04: while armed or in flight the countdown pauses; it never resets
        logic->remaining_ms -= dt_ms;
        if (logic->remaining_ms < 0)
        {
            logic->remaining_ms = 0;
        }
    }
    return logic->remaining_ms;
}

const char *battery_state_name(battery_state_t state)
{
    switch (state)
    {
    case BATTERY_LOW:
        return "LOW";
    case BATTERY_CRITICAL:
        return "CRITICAL";
    default:
        return "NORMAL";
    }
}
