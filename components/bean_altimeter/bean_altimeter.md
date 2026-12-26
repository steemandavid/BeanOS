# Bean Altimeter component

Driver for the BMP390 barometer on the shared I2C bus. It uses the driver of Bosch (`BMP3`, a git submodule).

```c
bean_altimeter_init();                          // after io_init()
if (bean_altimeter_update() == ESP_OK)          // one reading
    double pa = bean_altimeter_get_pressure();  // Pa. bean_altimeter_get_temperature(): degrees Celsius
```

- `bean_altimeter_sleep()` is for deep sleep. After it, `bean_altimeter_update()` fails until `bean_altimeter_wake()` or a new init.
- The height is calculated in `flight_logic_altitude()`, from the pressure on the ground.
- In flight only the flight task may read the sensor.
