// Flat interface to the settings code for the Python tests. The power can fail before any file operation
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "config_rules.h"

static int cut, op;
static jmp_buf off;

static void step(void)
{
    if (++op == cut)
    {
        longjmp(off, 1);
    }
}

static int cut_rename(const char *a, const char *b)
{
    step();
    return access(b, F_OK) == 0 ? -1 : rename(a, b); // FAT refuses an existing name
}

static int cut_unlink(const char *a)
{
    step();
    return unlink(a);
}

static FILE *cut_fopen(const char *path, const char *mode)
{
    step();
    return fopen(path, mode);
}

static size_t cut_fwrite(const void *data, size_t size, size_t n, FILE *f)
{
    fwrite(data, size, n / 2, f); // half of it reaches the flash
    fflush(f);
    step();
    return n / 2 + fwrite((const char *)data + n / 2 * size, size, n - n / 2, f);
}

#define rename cut_rename
#define unlink cut_unlink
#define fopen  cut_fopen
#define fwrite cut_fwrite
#include "config_file.c"

// All of these return JSON that the caller frees with cfg_free. Text "null" = NULL
static char *text_of(cJSON *json)
{
    char *t = json != NULL ? cJSON_PrintUnformatted(json) : strdup("null");
    cJSON_Delete(json);
    return t;
}

void cfg_free(char *text)
{
    free(text);
}

char *cfg_parse(const char *text, int length)
{
    return text_of(config_parse(text, (size_t)length));
}

char *cfg_update(const char *current, const char *defaults, const char *incoming, int fix)
{
    cJSON *c = cJSON_Parse(current), *d = cJSON_Parse(defaults), *i = config_parse(incoming, strlen(incoming));
    config_update_t u;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", config_update(c, d, i, fix, &u));
    cJSON_AddBoolToObject(o, "restart", u.restart);
    cJSON_AddBoolToObject(o, "review", u.review);
    cJSON_AddItemToObject(o, "config", cJSON_Duplicate(u.config, 1));
    cJSON_AddItemToObject(o, "errors", cJSON_Duplicate(u.errors, 1));
    cJSON_AddItemToObject(o, "changes", cJSON_Duplicate(u.changes, 1));
    cJSON_AddItemToObject(o, "notes", cJSON_Duplicate(u.notes, 1));
    cJSON_AddItemToObject(o, "warnings", cJSON_Duplicate(u.warnings, 1));
    config_update_free(&u);
    cJSON_Delete(c);
    cJSON_Delete(d);
    cJSON_Delete(i);
    return text_of(o);
}

char *cfg_public(const char *config)
{
    cJSON *c = cJSON_Parse(config);
    char *t  = text_of(config_without_passwords(c));
    cJSON_Delete(c);
    return t;
}

char *cfg_for_log(const char *config)
{
    cJSON *c = cJSON_Parse(config);
    char *t  = config_for_log(c);
    cJSON_Delete(c);
    return t;
}

char *cfg_describe(const char *config, const char *defaults)
{
    cJSON *c = cJSON_Parse(config), *d = cJSON_Parse(defaults);
    char *t = text_of(config_describe(c, d));
    cJSON_Delete(c);
    cJSON_Delete(d);
    return t;
}

// 1 = saved, 0 = refused, -1 = the power went off. *ops is the number of file operations
int cfg_save(const char *directory, const char *config, int cut_at, int *ops)
{
    static cJSON *c;
    static int result;
    c   = cJSON_Parse(config);
    cut = cut_at;
    op  = 0;
    if (setjmp(off) == 0)
    {
        result = config_file_save(directory, c);
    }
    else
    {
        result = -1;
    }
    cut  = 0;
    *ops = op;
    cJSON_Delete(c);
    return result;
}

char *cfg_load(const char *directory, int *result, int keep)
{
    cJSON *c = NULL;
    cut      = 0;
    *result  = (int)config_file_load(directory, &c);
    if (*result == CONFIG_FILE_DAMAGED && keep)
    { // as bean_storage_keep_settings() does
        config_file_set_aside(directory);
    }
    return text_of(c);
}

int cfg_review(const char *directory, int clear)
{
    cut = 0;
    if (clear)
    {
        config_file_clear_review(directory);
    }
    return config_file_needs_review(directory);
}

// Loading with a power cut. 1 = finished
int cfg_load_cut(const char *directory, int cut_at)
{
    static cJSON *c;
    static int done;
    c    = NULL;
    done = 0;
    cut  = cut_at;
    op   = 0;
    if (setjmp(off) == 0)
    {
        if (config_file_load(directory, &c) == CONFIG_FILE_DAMAGED)
        {
            config_file_set_aside(directory);
        }
        done = 1;
    }
    cut = 0;
    cJSON_Delete(c);
    return done;
}

char *cfg_previous(const char *directory)
{
    cut = 0;
    return text_of(config_file_previous(directory));
}
