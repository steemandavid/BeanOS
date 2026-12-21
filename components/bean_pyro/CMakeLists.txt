# Pure pyro fire decisions (SAF-02..SAF-05). No RTOS, no hardware, no configuration access,
# so it builds on the device and on the PC alike (tests/host/test_pyro.py).

idf_component_register(
    SRCS "pyro_logic.c"
    INCLUDE_DIRS "include"
)
