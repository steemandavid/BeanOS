#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "wear_levelling.h"
// Call right after mounting and before any file access: repairs an interrupted write and protects the next ones
esp_err_t storage_safe_start(wl_handle_t wl);
bool storage_safe_journal_ok(void);
// Writes whole sectors with the same protection as the file system. For the USB stick
bool storage_safe_write(uint32_t sector, const void *data, size_t count);
