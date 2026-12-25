# bean_ota_verify.c is pure C (no ESP-IDF): tests/host/test_ota.py compiles the
# same file with the host compiler and checks it against real signatures.
# IDF 6 names the log component "log" (the header is still esp_log.h)
set(priv_requires "app_update" "nvs_flash" "mbedtls" "log" "esp_system")
idf_component_register(SRCS "bean_ota.c" "bean_ota_verify.c"
                            INCLUDE_DIRS "include"
                            PRIV_REQUIRES ${priv_requires})