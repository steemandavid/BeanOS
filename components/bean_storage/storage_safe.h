#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "wear_levelling.h"
// Call before mounting: completes a write that a power loss interrupted. blank: the chip was erased or never used, so
// an old copy in the journal belongs to another file system and is thrown away
void storage_safe_repair(wl_handle_t wl, bool blank);
// Call right after mounting and before any file access: protects the next writes
esp_err_t storage_safe_start(wl_handle_t wl);
bool storage_safe_journal_ok(void);
// Writes whole sectors with the same protection as the file system. For the USB stick
bool storage_safe_write(uint32_t sector, const void *data, size_t count);
