set(priv_requires "bean_context" "freertos" "esp_driver_i2c" "esp_driver_gpio")
idf_component_register(SRCS "systemio.c"
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES ${priv_requires})
