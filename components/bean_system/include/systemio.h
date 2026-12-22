#pragma once

#include <stdio.h>
#include "esp_err.h"
#include "esp_log.h"
#include "hal/gpio_types.h"
#include "driver/i2c_master.h"

// Drives all four pyro outputs low and latches the pads (SAF-01, SAF-02). Must be the first call in app_main.
// While latched, a later gpio_set_level() on a pyro pin has no effect. V1 and V2 never release the latch.
esp_err_t io_lock_pyros(void);

// S0 and S1 as outputs at a low level, so a connected servo gets no pulses. Nothing drives them yet.
esp_err_t io_servos_low(void);

// Last step before deep sleep: pyro and servo pins low, and held low while asleep (SAF-01).
// io_lock_pyros() and io_servos_low() at the next boot take the pins over again without a gap.
esp_err_t io_prepare_deep_sleep(void);

esp_err_t io_init();
esp_err_t io_get_i2c_bus(i2c_master_bus_handle_t *out_bus);

// Frees the bus when a sensor still holds it, for example after a reset in the middle of a message
esp_err_t io_reset_i2c_bus(void);
