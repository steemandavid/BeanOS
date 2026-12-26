# Bean IMU component

Driver for the BMI088 accelerometer (up to 24 g) and gyroscope (up to 2000 degrees per second) on the shared I2C bus. It uses the driver of Bosch in `BMI08X`.

```c
bean_imu_init();                                // after io_init()
int16_t a[3], g[3];
if (bean_imu_read_raw(a, g) == ESP_OK)          // both sensors, as the flight task does it
    float x = a[0] * bean_imu_accel_lsb();      // m/s2. bean_imu_gyro_lsb(): degrees per second per step
```

- The x axis lies along the board, so along the rocket.
- The log keeps the raw steps. The scale is in the header of the file.
- In flight only the flight task may read the sensor.
