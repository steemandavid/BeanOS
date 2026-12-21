set(priv_requires "bean_context" "freertos" "esp_adc" "esp_driver_gpio")
idf_component_register(SRCS "bean_battery.c" "battery_logic.c"
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES ${priv_requires})
if(BEAN_BATTERY_SIM)
target_compile_definitions(${COMPONENT_LIB} PRIVATE BEAN_BATTERY_SIM=1)
endif()
