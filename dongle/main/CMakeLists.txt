# The dongle reuses the pure frame code from the device component (tel_logic.c,
# tel_sha256.c) by path, instead of depending on the bean_telemetry component:
# that component drags in bean_context and the whole configuration stack, which
# the dongle must not carry (TEL-02: the dongle decides nothing about flight).
# The same two files therefore compile into both the craft and the dongle, and
# both sides derive the same ESP-NOW LMK: SHA-256(telemetry.key)[0:16].
idf_component_register(
    SRCS "dongle_main.c"
         "../../components/bean_telemetry/tel_logic.c"
         "../../components/bean_telemetry/tel_sha256.c"
         "../../components/bean_telemetry/tel_link.c"
    INCLUDE_DIRS "." "../../components/bean_telemetry/include"
    REQUIRES esp_wifi esp_netif nvs_flash esp_timer freertos
)