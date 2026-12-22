# The per-channel decisions of FSD 13.1 (V5 part 2, ACT-01..ACT-04, ACT-09).
#
# act_logic.c is pure: no RTOS, no hardware, no configuration access, so it
# builds for the device and on the PC alike (tests/host/test_act.py). The
# glue that wires it into the flight task comes with V5 part 4.

idf_component_register(
    SRCS "act_logic.c"
    INCLUDE_DIRS "include"
)
