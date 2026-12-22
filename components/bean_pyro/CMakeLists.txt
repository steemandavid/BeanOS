# Pyro fire decisions and executor (SAF-02..SAF-08).
#
# pyro_logic.c is pure: no RTOS, no hardware, no configuration access, so it builds
# on the device and on the PC alike (tests/host/test_pyro.py).
#
# bean_pyro.c is the device-only executor: the dedicated fire task, the one-channel
# mutex and the GPIO drive. It needs the pin map (bean_context), the USB check for
# SAF-02 (bean_battery) and the GPIO driver.
set(priv_requires "bean_context" "bean_battery" "freertos" "esp_driver_gpio" "esp_timer")
idf_component_register(
    SRCS "pyro_logic.c" "bean_pyro.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES ${priv_requires}
)

if(BEAN_PYRO_SIM)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE BEAN_PYRO_SIM=1)
endif()
