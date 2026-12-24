# The per-channel decisions of FSD 13.1 (V5 part 2, ACT-01..ACT-04, ACT-09).
#
# act_logic.c is pure: no RTOS, no hardware, no configuration access, so it
# builds for the device and on the PC alike (tests/host/test_act.py).
#
# act_run.c is the pure half of the glue to the pyro executor (V5 part 5): the back-up and the free
# actions on the pyro channels. It needs the pyro reasons of pyro_logic.h (a header only).

idf_component_register(
    SRCS "act_logic.c" "act_run.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES "bean_pyro"
)
