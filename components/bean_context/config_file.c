#include "config_file.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "config_rules.h"

#define MAX_PATH 64

static const char *full(char *out, const char *directory, const char *name)
{
    snprintf(out, MAX_PATH, "%s/%s", directory, name);
    return out;
}

static char *read_text(const char *path, bool *exists)
{
    errno   = 0;
    FILE *f = fopen(path, "rb");
    // CFG-03: only a file that is really not there is missing. One that cannot be opened is damaged
    *exists = f != NULL || errno != ENOENT;
    if (f == NULL)
    {
        return NULL;
    }
    char *text = NULL;
    long size  = fseek(f, 0, SEEK_END) == 0 ? ftell(f) : -1;
    if (size > 0 && size <= CONFIG_MAX_TEXT && fseek(f, 0, SEEK_SET) == 0)
    {
        text = malloc((size_t)size + 1);
        if (text != NULL && fread(text, 1, (size_t)size, f) == (size_t)size)
        {
            text[size] = '\0';
        }
        else
        {
            free(text);
            text = NULL;
        }
    }
    fclose(f);
    return text;
}

static cJSON *read_config(const char *path, bool *exists)
{
    char *text    = read_text(path, exists);
    cJSON *json   = NULL;
    const char *t = text;
    if (t != NULL)
    {
        t += strncmp(t, "\xEF\xBB\xBF", 3) == 0 ? 3 : 0; // some Windows editors add this mark
        json = config_parse(t, strlen(t));
    }
    free(text);
    return json;
}

bool config_file_needs_review(const char *directory)
{
    char path[MAX_PATH];
    return access(full(path, directory, "conf.chk"), F_OK) == 0;
}

bool config_file_set_review(const char *directory)
{
    static const char text[] = "Settings were repaired. Check them and save them on the web page before arming a "
                               "parachute.\n";
    char path[MAX_PATH];
    if (config_file_needs_review(directory))
    {
        return true;
    }
    FILE *f = fopen(full(path, directory, "conf.chk"), "wb");
    if (f == NULL)
    {
        return false;
    }
    fwrite(text, 1, sizeof(text) - 1, f); // the file itself is the mark, so the text may fail
    fclose(f);
    return config_file_needs_review(directory);
}

void config_file_clear_review(const char *directory)
{
    char path[MAX_PATH];
    if (config_file_needs_review(directory))
    {
        unlink(full(path, directory, "conf.chk"));
    }
}

config_file_result_t config_file_load(const char *directory, cJSON **config)
{
    char path[MAX_PATH], other[MAX_PATH];
    bool exists, new_exists;
    full(path, directory, "conf.json");
    *config = read_config(path, &exists);
    if (!exists)
    {
        // conf.tmp without conf.json: the power went off between the last two steps of a save, and conf.tmp was
        // already checked. Without it the user removed conf.json to get the defaults, so do not use conf.bak
        full(other, directory, "conf.tmp");
        *config = read_config(other, &new_exists);
        if (*config == NULL)
        {
            return CONFIG_FILE_MISSING;
        }
        rename(other, path);
        return CONFIG_FILE_OK;
    }
    if (*config == NULL)
    {
        return CONFIG_FILE_DAMAGED;
    }
    // Left by an interrupted save. It must not come back when the user removes conf.json later
    if (access(full(other, directory, "conf.tmp"), F_OK) == 0)
    {
        unlink(other);
    }
    return CONFIG_FILE_OK;
}

bool config_file_set_aside(const char *directory)
{
    char path[MAX_PATH], other[MAX_PATH];
    // The mark first: after a power loss conf.json is only missing, not damaged
    if (!config_file_set_review(directory))
    {
        return false;
    }
    full(other, directory, "conf.bad");
    unlink(other);
    rename(full(path, directory, "conf.json"), other);
    unlink(full(other, directory, "conf.tmp"));
    return true;
}

static bool write_text(const char *path, const char *text)
{
    FILE *f = fopen(path, "wb");
    if (f == NULL)
    {
        return false;
    }
    size_t n = strlen(text);
    bool ok  = fwrite(text, 1, n, f) == n && fflush(f) == 0 && fsync(fileno(f)) == 0;
    ok       = fclose(f) == 0 && ok;
    if (ok)
    {
        bool exists;
        char *back = read_text(path, &exists);
        ok         = back != NULL && strcmp(back, text) == 0;
        free(back);
    }
    return ok;
}

bool config_file_save(const char *directory, const cJSON *config)
{
    char path[MAX_PATH], temporary[MAX_PATH], previous[MAX_PATH];
    full(path, directory, "conf.json");
    full(temporary, directory, "conf.tmp");
    full(previous, directory, "conf.bak");
    char *text = cJSON_Print(config);
    bool ok    = text != NULL && write_text(temporary, text);
    free(text);
    if (!ok)
    {
        unlink(temporary);
        return false;
    }
    if (access(path, F_OK) == 0)
    {
        unlink(previous);
        if (rename(path, previous) != 0)
        {
            unlink(temporary);
            return false;
        }
    }
    if (rename(temporary, path) != 0)
    {
        rename(previous, path);
        return false;
    }
    return true;
}

cJSON *config_file_previous(const char *directory)
{
    char path[MAX_PATH];
    bool exists;
    return read_config(full(path, directory, "conf.bak"), &exists);
}
