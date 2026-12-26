# Bean System component

The I2C bus of the two sensors, and the safe state of the outputs.

| Function | |
|---|---|
| `io_lock_pyros()` | Drives P0 to P3 low and holds them. **The first call in `app_main`** |
| `io_servos_low()` | S0 and S1 as low outputs |
| `io_prepare_deep_sleep()` | Holds all six low during deep sleep |
| `io_init()`, `io_get_i2c_bus()` | The bus, 400 kHz |
| `io_reset_i2c_bus()` | Frees the bus when a sensor still holds it, for example after a reset in the middle of a message |
