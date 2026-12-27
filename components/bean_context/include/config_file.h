#pragma once
// conf.json on a file system, written so that a power loss always leaves a complete file (CFG-12). Needs only cJSON
// and the standard file functions, so the PC tests run the same code.
#include <stdbool.h>
#include "cJSON.h"

typedef enum
{
    CONFIG_FILE_OK,
    CONFIG_FILE_MISSING,
    CONFIG_FILE_DAMAGED, // still there: config_file_set_aside() moves it away
} config_file_result_t;

// directory without a slash at the end. *config is NULL unless the result is OK
config_file_result_t config_file_load(const char *directory, cJSON **config);
// CFG-03: keeps a damaged conf.json for the user as conf.bad, marked for review. False without a mark (disk full): the
// file then stays, so the next start finds the fault again
bool config_file_set_aside(const char *directory);
// CFG-03: the file conf.chk marks settings that the user must check. A separate file, because conf.json itself is
// replaced by the repaired one at once, and can also be replaced from the USB stick
bool config_file_needs_review(const char *directory);
bool config_file_set_review(const char *directory);
void config_file_clear_review(const char *directory);

bool config_file_save(const char *directory, const cJSON *config); // the old file becomes conf.bak
cJSON *config_file_previous(const char *directory); // conf.bak, or NULL
