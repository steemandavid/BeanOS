idf_component_register(SRCS "bench.c"
                    PRIV_REQUIRES bean_system bean_context bean_storage bean_IMU bean_altimeter esp_timer fatfs esp_driver_i2c)
