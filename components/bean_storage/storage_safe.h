#pragma once
#include "esp_err.h"
#include "wear_levelling.h"
// Call right after mounting and before any file access: repairs an interrupted write and protects the next ones
esp_err_t storage_safe_start(wl_handle_t wl);
