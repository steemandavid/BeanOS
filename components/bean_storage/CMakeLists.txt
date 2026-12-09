set(priv_requires "bean_context" "fatfs" "esp_partition" "esp_rom" "spi_flash" "vfs" "soc" "espressif__esp_tinyusb")
idf_component_register(SRCS "bean_storage.c" "bean_storage_usb.c" "safe_sector.c" "storage_safe.c"
                    INCLUDE_DIRS "include"
                    EMBED_FILES "conf_help.txt"
                    PRIV_REQUIRES ${priv_requires})
