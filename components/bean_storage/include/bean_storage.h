#pragma once
#include "bean_context.h"
#include "esp_err.h"

#define STORAGE_BASE_PATH "/extflash"

typedef void (*storage_file_cb_t)(const char *name, size_t size, void *arg);

esp_err_t bean_storage_init(bean_context_t *ctx);
bool bean_storage_ok(void); // file system mounted
uint32_t bean_storage_free_kb(void);
esp_err_t storage_write_file(char *filename, const char *data);
esp_err_t storage_list_files();
esp_err_t storage_iterate_files(storage_file_cb_t cb, void *arg);
esp_err_t storage_read_file(char *filename);
esp_err_t storage_append_file(char *filename, const char *data);
esp_err_t storage_delete_file(const char *filename);
esp_err_t storage_save_config(void); // persist the live config store to conf.json
esp_err_t storage_enable_usb_msc(void);
