#pragma once
#include "bean_context.h"
#include "esp_err.h"

#define STORAGE_BASE_PATH "/extflash"

typedef void (*storage_file_cb_t)(const char *name, size_t size, void *arg);

esp_err_t bean_storage_init(bean_context_t *ctx); // reads the settings, and writes nothing to conf.json
// Writes the repaired or converted settings and the help file. Only after bean_ota_boot_check(): firmware that is
// rejected at its first start must leave the settings of the previous firmware as they were (B33)
void bean_storage_keep_settings(void);
bool bean_storage_ok(void); // file system mounted
bool bean_storage_journal_ok(void); // false: a power loss while files change can damage the file list
uint32_t bean_storage_free_kb(void);
esp_err_t storage_iterate_files(storage_file_cb_t cb, void *arg);
esp_err_t storage_delete_file(const char *filename);
esp_err_t storage_save_config(const cJSON *config); // by the user: to conf.json, the old file becomes conf.bak
cJSON *storage_previous_config(void); // conf.bak, or NULL
esp_err_t storage_enable_usb_msc(void);
