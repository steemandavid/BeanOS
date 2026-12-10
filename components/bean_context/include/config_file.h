#pragma once
// conf.json on a file system, written so that a power loss always leaves a complete file (CFG-12). Needs only cJSON
// and the standard file functions, so the PC tests run the same code.
#include <stdbool.h>
#include "cJSON.h"

typedef enum
{
    CONFIG_FILE_OK,
    CONFIG_FILE_MISSING,
    CONFIG_FILE_DAMAGED, // moved to conf.bad
} config_file_result_t;

// directory without a slash at the end. *config is NULL unless the result is OK
config_file_result_t config_file_load(const char *directory, cJSON **config);
bool config_file_save(const char *directory, const cJSON *config); // the old file becomes conf.bak
cJSON *config_file_previous(const char *directory); // conf.bak, or NULL
