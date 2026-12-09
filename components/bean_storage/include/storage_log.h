#pragma once
// Log file that can be written in flight without touching the file list. The space is reserved on the ground, the
// data then goes straight to the flash sectors of the file, and the final size is set after landing.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define STORAGE_LOG_SECTOR      4096
#define STORAGE_LOG_MAX_SECTORS 300 // 1200 kB

typedef struct
{
    char name[24]; // flight_001.tmp while open
    uint16_t sectors[STORAGE_LOG_MAX_SECTORS];
    size_t count;
    size_t length; // bytes written
} storage_log_t;

esp_err_t storage_log_create(storage_log_t *log, const char *name, size_t max_bytes); // ready for the first write
esp_err_t storage_log_open(storage_log_t *log, const char *name); // unfinished log, length is the end of the data
esp_err_t storage_log_append(storage_log_t *log, const void *data, size_t length);
esp_err_t storage_log_restart(storage_log_t *log); // empty again
esp_err_t storage_log_read(const storage_log_t *log, size_t offset, void *data, size_t length); // within one sector
esp_err_t storage_log_close(storage_log_t *log, const char *final_name); // cut to length and rename
