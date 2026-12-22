# Servo decisions and wrapper (FSD 13.1, ACT-05 / ACT-06 / ACT-07, servo half of ACT-03).
#
# servo_logic.c is pure: no RTOS, no hardware, no configuration access, so it builds
# on the device and on the PC alike (tests/host/test_servo.py).
#
# bean_servo.c is the device-side wrapper. It owns the per-servo ACT-06 "moved" latch
# and the ACT-05 config, and is the single point that would drive a servo pin. Because
# the S0/S1 connector parts ran hot (FSD 703, O2/O15), the pin drive is gated OFF by
# default: there is no task, GPIO or pin map yet, so this component only needs
# esp_err (esp_common), esp_log (log), a mutex (freertos) and esp_timer to end a test. When O2/O15 are resolved the drive is added
# in exactly one function (servo_would_drive), which is the only place a pin appears.
set(priv_requires "esp_common" "log" "freertos" "esp_timer")
idf_component_register(
    SRCS "servo_logic.c" "bean_servo.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES ${priv_requires}
)

if(BEAN_SERVO_SIM)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE BEAN_SERVO_SIM=1)
endif()
