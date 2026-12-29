idf_component_register(
    SRCS "bean_telemetry.c" "tel_logic.c" "tel_sha256.c" "tel_link.c" "tel_control.c"
    INCLUDE_DIRS "include"
    REQUIRES bean_context
    PRIV_REQUIRES bean_flight bean_pyro bean_servo bean_battery esp_wifi esp_netif esp_event esp_timer lwip log freertos
)
