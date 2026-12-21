#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include "bean_context.h"
#include "battery_logic.h"

esp_err_t bean_battery_init(bean_context_t *ctx);
bool bean_battery_is_usb_powered(void);
int bean_battery_get_voltage_mv(void); // -1 until the first measurement completes

// Battery management (BAT-01..BAT-06): the smoothed average decides, not single readings
battery_state_t bean_battery_get_state(void);
int64_t bean_battery_shutdown_remaining_ms(void); // -1: none pending, 0: shut down now
bool bean_battery_shutdown_due(void);

#ifdef BEAN_BATTERY_SIM
// Test hooks: -1: use the real reading/pin, otherwise force it (mv: voltage; usb: 1 = USB in, 0 = battery)
void bean_battery_sim_set_mv(int mv);
void bean_battery_sim_set_usb(int usb);
#endif
