set(priv_requires "bean_context" "fatfs" "esp_partition" "esp_rom" "spi_flash" "vfs" "soc" "espressif__esp_tinyusb")
idf_component_register(SRCS "bean_storage.c" "bean_storage_usb.c" "safe_sector.c" "storage_safe.c"
                    INCLUDE_DIRS "include"
                    EMBED_FILES "conf_help.txt"
                    PRIV_REQUIRES ${priv_requires})

# USB stick writes go through the journal, see bean_storage_usb.c
idf_component_get_property(tinyusb_dir espressif__esp_tinyusb COMPONENT_DIR)
target_include_directories(${COMPONENT_LIB} PRIVATE "${tinyusb_dir}/include_private")
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=storage_spiflash_open_medium")
