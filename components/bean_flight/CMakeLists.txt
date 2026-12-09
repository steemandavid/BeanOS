set(priv_requires "bean_context" "esp_driver_gpio" "freertos" "bean_IMU" "bean_LED" "bean_altimeter" "esp_timer")
idf_component_register(SRCS "bean_flight.c" "flight_logic.c" "flight_log.c"
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES ${priv_requires})
