set(priv_requires "freertos" "bean_IMU" "bean_LED" "bean_beep" "bean_altimeter" "bean_battery" "bean_act" "bean_ota" "bean_pyro" "bean_servo" "bean_storage"
                  "esp_timer" "esp_driver_gptimer" "esp_hw_support" "esp_rom" "esp_partition" "esp_system" "esp_app_format" "hal" "nvs_flash")
idf_component_register(SRCS "bean_flight.c" "attitude.c" "bean_signals.c" "flight_logic.c" "flight_log.c" "flight_recorder.c"
                            "flight_sim.c"
                    INCLUDE_DIRS "include"
                    REQUIRES "bean_context"
                    PRIV_REQUIRES ${priv_requires})

# Bench test only, see flight_sim.h
if(BEAN_FLIGHT_SIM)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE BEAN_FLIGHT_SIM=1)
endif()
if(BEAN_BATTERY_SIM) # the battery commands of the simulation console
    target_compile_definitions(${COMPONENT_LIB} PRIVATE BEAN_BATTERY_SIM=1)
endif()
