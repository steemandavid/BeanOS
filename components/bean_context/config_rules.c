#include "config_rules.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MAX_DEPTH  8
#define MAX_PATH   96
#define MAX_ITEMS  400 // in a file. The largest one of older firmware has 159
#define MAX_ERRORS 25 // listed, also for notes. A list without end would fill the memory

typedef enum
{
    RULE_BOOL,
    RULE_NUMBER, // min to max, or one of list
    RULE_OPTION, // one of options
    RULE_TEXT, // min to max bytes
    RULE_HOSTNAME,
    RULE_PASSWORD, // empty, or 8 to 63 characters
    RULE_MAC, // empty, or aa:bb:cc:dd:ee:ff with a unicast first octet (B29)
} rule_type_t;

typedef struct
{
    const char *path;
    rule_type_t type;
    bool restart; // works after a restart
    bool whole;
    double min, max;
    double list[4];
    const char *options[7]; // 6 real options at most, plus the NULL that ends the lists
} rule_t;

// CFG-02. The defaults are in default.json. Also describe a new setting in conf_help.txt and in web/index.html
static const rule_t rules[] = {
    { "flight.auto_arm_on_boot", RULE_BOOL, .restart = false },
    { "flight.launch_accel_g", RULE_NUMBER, .min = 1.5, .max = 5 },
    { "flight.imu_fast_hz", RULE_NUMBER, .whole = true, .min = 100, .max = 400, .list = { 100, 200, 400 } },
    { "flight.imu_slow_hz", RULE_NUMBER, .whole = true, .min = 10, .max = 100, .list = { 10, 25, 50, 100 } },
    { "flight.main_altitude_m", RULE_NUMBER, .whole = true, .min = 15, .max = 500 }, // FL-08, FSD 256-265
    { "flight.fl17", RULE_BOOL, .restart = false }, // FL-17 (FSD 265): fire the main on fast descent; default off
    { "flight.pulse_ms", RULE_NUMBER, .whole = true, .min = 100, .max = 2000 },
    { "flight.auto_arm_pyros", RULE_BOOL, .restart = false },
    { "flight.apogee_lock_s", RULE_NUMBER, .whole = true, .min = 0, .max = 30 },
    { "flight.apogee_delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 5 },
    { "flight.wifi_off_in_flight", RULE_BOOL, .restart = false },
    // ACT-01: a function per channel; ACT-02: a free action starts at one event, with a delay and a minimum altitude
    { "act.p0.function", RULE_OPTION, .options = { "off", "drogue", "main", "backup", "free" } },
    { "act.p1.function", RULE_OPTION, .options = { "off", "drogue", "main", "backup", "free" } },
    { "act.p2.function", RULE_OPTION, .options = { "off", "drogue", "main", "backup", "free" } },
    { "act.p3.function", RULE_OPTION, .options = { "off", "drogue", "main", "backup", "free" } },
    { "act.p0.backup_of", RULE_OPTION, .options = { "drogue", "main" } },
    { "act.p1.backup_of", RULE_OPTION, .options = { "drogue", "main" } },
    { "act.p2.backup_of", RULE_OPTION, .options = { "drogue", "main" } },
    { "act.p3.backup_of", RULE_OPTION, .options = { "drogue", "main" } },
    { "act.s0.function", RULE_OPTION, .options = { "off", "free" } },
    { "act.s1.function", RULE_OPTION, .options = { "off", "free" } },
    { "act.p0.trigger",
      RULE_OPTION,
      .options = { "start", "burnout", "apogee", "altitude_up", "altitude_down" } }, // B26: no pyro after landing
    { "act.p1.trigger",
      RULE_OPTION,
      .options = { "start", "burnout", "apogee", "altitude_up", "altitude_down" } }, // B26: no pyro after landing
    { "act.p2.trigger",
      RULE_OPTION,
      .options = { "start", "burnout", "apogee", "altitude_up", "altitude_down" } }, // B26: no pyro after landing
    { "act.p3.trigger",
      RULE_OPTION,
      .options = { "start", "burnout", "apogee", "altitude_up", "altitude_down" } }, // B26: no pyro after landing
    { "act.s0.trigger",
      RULE_OPTION,
      .options = { "start", "burnout", "apogee", "altitude_up", "altitude_down", "landing" } },
    { "act.s1.trigger",
      RULE_OPTION,
      .options = { "start", "burnout", "apogee", "altitude_up", "altitude_down", "landing" } },
    { "act.p0.delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 60 },
    { "act.p1.delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 60 },
    { "act.p2.delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 60 },
    { "act.p3.delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 60 },
    { "act.s0.delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 60 },
    { "act.s1.delay_s", RULE_NUMBER, .whole = true, .min = 0, .max = 60 },
    { "act.p0.min_altitude_m", RULE_NUMBER, .whole = true, .min = 0, .max = 1000 },
    { "act.p1.min_altitude_m", RULE_NUMBER, .whole = true, .min = 0, .max = 1000 },
    { "act.p2.min_altitude_m", RULE_NUMBER, .whole = true, .min = 0, .max = 1000 },
    { "act.p3.min_altitude_m", RULE_NUMBER, .whole = true, .min = 0, .max = 1000 },
    { "act.s0.min_altitude_m", RULE_NUMBER, .whole = true, .min = 0, .max = 1000 },
    { "act.s1.min_altitude_m", RULE_NUMBER, .whole = true, .min = 0, .max = 1000 },
    // ACT-05: servo rest position, active (free action) position, and how long a move takes
    { "act.s0.rest_us", RULE_NUMBER, .whole = true, .min = 500, .max = 2500 },
    { "act.s0.active_us", RULE_NUMBER, .whole = true, .min = 500, .max = 2500 },
    { "act.s0.motion_ms", RULE_NUMBER, .whole = true, .min = 50, .max = 10000 },
    { "act.s1.rest_us", RULE_NUMBER, .whole = true, .min = 500, .max = 2500 },
    { "act.s1.active_us", RULE_NUMBER, .whole = true, .min = 500, .max = 2500 },
    { "act.s1.motion_ms", RULE_NUMBER, .whole = true, .min = 50, .max = 10000 },
    { "bean_webui.enabled", RULE_BOOL, .restart = true },
    { "bean_webui.mdns_hostname", RULE_HOSTNAME, .restart = true, .min = 1, .max = 31 },
    { "bean_webui.sensor_update_hz", RULE_NUMBER, .whole = true, .min = 1, .max = 10 },
    { "bean_webui.wifi.mode", RULE_OPTION, .restart = true, .options = { "ap", "apsta", "sta" } },
    { "bean_webui.wifi.ap.ssid", RULE_TEXT, .restart = true, .max = 32 },
    { "bean_webui.wifi.ap.password", RULE_PASSWORD, .restart = true, .min = 8, .max = 63 },
    { "bean_webui.wifi.ap.channel", RULE_NUMBER, .restart = true, .whole = true, .min = 1, .max = 13 },
    { "bean_webui.wifi.ap.max_connections", RULE_NUMBER, .restart = true, .whole = true, .min = 1, .max = 4 },
    { "bean_webui.wifi.sta.ssid", RULE_TEXT, .restart = true, .max = 32 },
    { "bean_webui.wifi.sta.password", RULE_PASSWORD, .restart = true, .min = 8, .max = 63 },
    { "bean_battery.low_voltage_v", RULE_NUMBER, .min = 3.0, .max = 4.2 },
    { "bean_battery.critical_voltage_v", RULE_NUMBER, .min = 3.0, .max = 4.2 },
    { "bean_battery.shutdown_delay_s", RULE_NUMBER, .whole = true, .min = 5, .max = 60 },
    // V6 telemetry (FSD 13.2): ESP-NOW frames to the dongle. hz is live; the rest needs a
    // restart because the radio peer and the channel are set up at boot. With telemetry.key
    // set, frames go to telemetry.dongle_mac as an encrypted unicast peer (B29); an empty
    // dongle_mac keeps the open broadcast.
    { "telemetry.enabled", RULE_BOOL, .restart = true },
    { "telemetry.hz", RULE_NUMBER, .whole = true, .min = 1, .max = 10 },
    { "telemetry.channel", RULE_NUMBER, .whole = true, .restart = true, .min = 1, .max = 13 },
    { "telemetry.key", RULE_PASSWORD, .restart = true, .min = 8, .max = 63 },
    { "telemetry.dongle_mac", RULE_MAC, .restart = true },
    { "signals.leds", RULE_BOOL, .restart = false }, // B44
    { "signals.buzzer", RULE_BOOL, .restart = false },
};
#define RULES (sizeof(rules) / sizeof(rules[0]))

// Names that changed, with the first version that has the new name (CFG-13)
static const struct
{
    int version;
    const char *old_path, *new_path;
} renamed[] = {
    { 2, "bean_battery.low_voltage", "bean_battery.low_voltage_v" },
    { 2, "bean_battery.critical_voltage", "bean_battery.critical_voltage_v" },
};

typedef struct
{
    config_update_t *out;
    const cJSON *defaults;
    int version; // of the incoming file
    bool fix, no_memory;
    char path[MAX_PATH]; // of the item being handled
} work_t;

cJSON *config_parse(const char *text, size_t length)
{
    int depth = 0, items = 0;
    bool quoted = false;
    for (size_t i = 0; i < length; i++)
    {
        char c = text[i];
        if (quoted)
        {
            i += c == '\\';
            quoted = c != '"';
        }
        else if (c == '"')
        {
            quoted = true;
        }
        else if (c == '{' || c == '[')
        {
            if (++depth > MAX_DEPTH)
            {
                return NULL;
            }
        }
        else if (c == '}' || c == ']')
        {
            depth--;
        }
        else if (c == ',' && ++items > MAX_ITEMS)
        {
            return NULL;
        }
    }
    const char *end = NULL;
    cJSON *json     = cJSON_ParseWithLengthOpts(text, length, &end, false);
    while (json != NULL && end < text + length && *end != '\0')
    { // a cut or doubled file must not pass for a complete one
        if (strchr(" \t\r\n", *end++) == NULL)
        {
            cJSON_Delete(json);
            json = NULL;
        }
    }
    if (!cJSON_IsObject(json))
    {
        cJSON_Delete(json);
        return NULL;
    }
    return json;
}

const cJSON *config_find(const cJSON *item, const char *path)
{
    while (item != NULL && *path != '\0')
    {
        char part[32];
        size_t n = strcspn(path, ".");
        if (n >= sizeof(part))
        {
            return NULL;
        }
        memcpy(part, path, n);
        part[n] = '\0';
        item    = cJSON_GetObjectItemCaseSensitive(item, part);
        path += n + (path[n] == '.');
    }
    return item;
}

static const rule_t *find_rule(const char *path)
{
    for (size_t i = 0; i < RULES; i++)
    {
        if (strcmp(rules[i].path, path) == 0)
        {
            return &rules[i];
        }
    }
    return NULL;
}

// CFG-03: the settings that decide whether, when and on which channel a charge fires. "flight" and "act" are the whole
// groups: their values are lost when they are not a group. The last three names are from version 3
static bool decides_pyros(const char *path)
{
    static const char *const names[] = { "act",
                                         "flight",
                                         "flight.main_altitude_m",
                                         "flight.pulse_ms",
                                         "flight.apogee_lock_s",
                                         "flight.apogee_delay_s",
                                         "flight.fl17",
                                         "flight.recovery",
                                         "flight.apogee_channel",
                                         "flight.main_channel" };
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++)
    {
        if (strcmp(path, names[i]) == 0)
        {
            return true;
        }
    }
    return strncmp(path, "act.", 4) == 0;
}

// CFG-03: a name that is not known in a file at the start. It is a typing mistake, so what the user meant is lost: "Act",
// "act.P0" or "flight.main_altitude" would silently give a flight without that parachute, and "apogee_chanel" in an older
// file moves the drogue to another channel. Only the groups that version 1 really had are left out in silence.
static bool unknown_needs_review(int version, const char *path)
{
    static const char *const old_groups[] = { "bean_beep", "bean_core", "bean_leds" };
    for (size_t i = 0; version < 2 && i < sizeof(old_groups) / sizeof(old_groups[0]); i++)
    {
        if (strcmp(path, old_groups[i]) == 0)
        {
            return false;
        }
    }
    return strchr(path, '.') == NULL || strncmp(path, "act.", 4) == 0 || strncmp(path, "flight.", 7) == 0;
}

static void add_error(work_t *w, const char *path, const char *text)
{
    w->out->review |= decides_pyros(path); // before the limit, so a long list cannot hide it
    int n = cJSON_GetArraySize(w->out->errors);
    if (n > MAX_ERRORS)
    {
        return;
    }
    if (n == MAX_ERRORS)
    {
        path = "";
        text = "there are more errors";
    }
    cJSON *e = cJSON_CreateObject();
    if (cJSON_AddStringToObject(e, "path", path) == NULL || cJSON_AddStringToObject(e, "text", text) == NULL ||
        !cJSON_AddItemToArray(w->out->errors, e))
    {
        cJSON_Delete(e);
        w->no_memory = true;
    }
}

static void add_note(work_t *w, const char *path, const char *text)
{
    if (cJSON_GetArraySize(w->out->notes) >= MAX_ERRORS)
    {
        return;
    }
    char line[420];
    snprintf(line, sizeof(line), "%s %s", path, text);
    cJSON *note = cJSON_CreateString(line);
    if (note == NULL || !cJSON_AddItemToArray(w->out->notes, note))
    {
        cJSON_Delete(note);
        w->no_memory = true;
    }
}

// ACT-08: allowed, but the user should think it over; never blocks saving
static void add_warning(work_t *w, const char *text)
{
    if (cJSON_GetArraySize(w->out->warnings) >= MAX_ERRORS)
    {
        return;
    }
    cJSON *warning = cJSON_CreateString(text);
    if (warning == NULL || !cJSON_AddItemToArray(w->out->warnings, warning))
    {
        cJSON_Delete(warning);
        w->no_memory = true;
    }
}

static bool printable(const char *text, bool ascii_only)
{
    for (const unsigned char *c = (const unsigned char *)text; *c != '\0'; c++)
    {
        if (*c < 0x20 || *c == 0x7F || (ascii_only && *c > 0x7E))
        {
            return false;
        }
    }
    return true;
}

static bool hostname_ok(const char *text)
{
    size_t n = strlen(text);
    for (size_t i = 0; i < n; i++)
    {
        char c = text[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-'))
        {
            return false;
        }
    }
    return n > 0 && text[0] != '-' && text[n - 1] != '-';
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

// B29: telemetry.dongle_mac is empty, or a unicast MAC "aa:bb:cc:dd:ee:ff". The multicast
// bit of the first octet rules out multicast and broadcast addresses, which ESP-NOW cannot
// encrypt, and the all-zero address is not a destination (same rules as tel_mac_parse).
static bool mac_ok(const char *text)
{
    if (strlen(text) != 17)
        return false;
    bool any = false;
    for (int i = 0; i < 6; i++)
    {
        if (i > 0 && text[i * 3 - 1] != ':')
            return false;
        int hi = hex_nibble(text[i * 3]);
        int lo = hex_nibble(text[i * 3 + 1]);
        if (hi < 0 || lo < 0)
            return false;
        any |= (hi != 0 || lo != 0);
        if (i == 0 && (lo & 0x1) != 0)
            return false; // multicast bit of the first octet: not a unicast peer
    }
    return any;
}

// Empty text when the value is allowed
static void check_value(const rule_t *r, const cJSON *item, char *text, size_t size)
{
    text[0] = '\0';
    if (r->type == RULE_BOOL)
    {
        if (!cJSON_IsBool(item))
        {
            snprintf(text, size, "must be true or false");
        }
        return;
    }
    if (r->type == RULE_NUMBER)
    {
        double v = cJSON_IsNumber(item) ? item->valuedouble : NAN;
        bool ok  = v >= r->min && v <= r->max && (!r->whole || v == floor(v));
        if (r->list[0] != 0)
        {
            bool listed = false;
            size_t n    = (size_t)snprintf(text, size, "must be one of");
            for (int i = 0; i < 4 && r->list[i] != 0; i++)
            {
                listed |= v == r->list[i];
                n += (size_t)snprintf(text + n, size - n, "%s %g", i > 0 ? "," : "", r->list[i]);
            }
            if (ok && listed)
            {
                text[0] = '\0';
            }
        }
        else if (!ok)
        {
            snprintf(text, size, "must be a %snumber from %g to %g", r->whole ? "whole " : "", r->min, r->max);
        }
        return;
    }
    if (!cJSON_IsString(item))
    {
        snprintf(text, size, "must be text between quotes");
        return;
    }
    const char *s = item->valuestring;
    size_t length = strlen(s);
    switch (r->type)
    {
    case RULE_OPTION:
    {
        for (int i = 0; r->options[i] != NULL; i++)
        {
            if (strcmp(s, r->options[i]) == 0)
            {
                return;
            }
        }
        size_t n = (size_t)snprintf(text, size, "must be one of");
        for (int i = 0; r->options[i] != NULL; i++)
        {
            n += (size_t)snprintf(text + n, size - n, "%s %s", i > 0 ? "," : "", r->options[i]);
        }
        break;
    }
    case RULE_HOSTNAME:
        if (length > r->max || !hostname_ok(s))
        {
            snprintf(text, size, "must be 1 to %g letters, digits or hyphens", r->max);
        }
        break;
    case RULE_PASSWORD:
        if (length > 0 && (length < r->min || length > r->max || !printable(s, true)))
        {
            snprintf(text, size, "must be empty or %g to %g plain characters", r->min, r->max);
        }
        break;
    case RULE_MAC:
        if (length > 0 && !mac_ok(s))
        {
            snprintf(text, size, "must be empty or a unicast MAC like aa:bb:cc:dd:ee:ff");
        }
        break;
    default:
        if (length > r->max || !printable(s, false))
        {
            snprintf(text, size, "must be at most %g bytes", r->max);
        }
        break;
    }
}

static bool same(const cJSON *a, const cJSON *b)
{
    return cJSON_Compare(a, b, true);
}

static void set_value(work_t *w, cJSON *target, const cJSON *value)
{
    if (cJSON_IsNumber(value))
    {
        cJSON_SetNumberValue(target, value->valuedouble);
    }
    else if (cJSON_IsBool(value))
    {
        target->type = (target->type & ~(cJSON_True | cJSON_False)) | (value->type & 0xFF);
    }
    else if (cJSON_SetValuestring(target, value->valuestring) == NULL)
    {
        w->no_memory = true;
    }
}

static void apply_leaf(work_t *w, const rule_t *r, cJSON *target, const cJSON *value)
{
    char text[128]; // the longest message lists all six triggers
    check_value(r, value, text, sizeof(text));
    if (text[0] == '\0')
    {
        set_value(w, target, value);
        return;
    }
    add_error(w, r->path, text);
    if (w->fix)
    {
        set_value(w, target, config_find(w->defaults, r->path));
    }
}

static const char *new_name(const work_t *w, const char *path)
{
    for (size_t i = 0; i < sizeof(renamed) / sizeof(renamed[0]); i++)
    {
        if (w->version < renamed[i].version && strcmp(renamed[i].old_path, path) == 0)
        {
            return renamed[i].new_path;
        }
    }
    return NULL;
}

static void apply_object(work_t *w, const cJSON *root, const cJSON *incoming)
{
    size_t length = strlen(w->path);
    const cJSON *item;
    cJSON_ArrayForEach(item, incoming)
    {
        int n = snprintf(w->path + length, MAX_PATH - length, "%s%s", length > 0 ? "." : "", item->string);
        if (n < 0 || (size_t)n >= MAX_PATH - length)
        {
            w->path[length] = '\0';
            add_error(w, w->path, "contains a name that is too long");
            continue;
        }
        const char *name = new_name(w, w->path);
        if (name != NULL)
        {
            add_note(w, w->path, "has a new name");
            if (config_find(root, name) != NULL)
            { // the file also has the new name, which wins
                w->path[length] = '\0';
                continue;
            }
        }
        const char *path  = name != NULL ? name : w->path;
        cJSON *target     = (cJSON *)config_find(w->out->config, path);
        const rule_t *r   = find_rule(path);
        bool version_item = strcmp(path, "config_version") == 0;
        if (r != NULL && target != NULL)
        {
            apply_leaf(w, r, target, item);
        }
        else if (target != NULL && !version_item)
        {
            if (cJSON_IsObject(item))
            {
                apply_object(w, root, item);
            }
            else
            {
                add_error(w, w->path, "must be a group of settings between braces");
            }
        }
        else if (!version_item)
        {
            if (w->version == CONFIG_VERSION && !w->fix)
            { // probably a typing mistake
                add_error(w, w->path, "is not a known setting");
            }
            else
            {
                w->out->review |= unknown_needs_review(w->version, w->path);
                add_note(w, w->path, "is not used and was left out");
            }
        }
        w->path[length] = '\0';
    }
    w->path[length] = '\0';
}

static void check_version(work_t *w, const cJSON *incoming)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(incoming, "config_version");
    w->version        = 1; // files without a number are from before version 2
    if (item == NULL)
    {
        return;
    }
    if (!cJSON_IsNumber(item) || !(item->valuedouble >= 1 && item->valuedouble < 1e6) ||
        item->valuedouble != floor(item->valuedouble))
    {
        add_error(w, "config_version", "must be a whole number from 1");
    }
    else
    {
        w->version = item->valueint;
        if (w->version > CONFIG_VERSION)
        {
            add_error(w, "config_version", "is from newer firmware");
        }
    }
}

static void check_together(work_t *w)
{
    static const char low[] = "bean_battery.low_voltage_v", critical[] = "bean_battery.critical_voltage_v";
    cJSON *a = (cJSON *)config_find(w->out->config, low), *b = (cJSON *)config_find(w->out->config, critical);
    if (a != NULL && b != NULL && b->valuedouble >= a->valuedouble)
    {
        add_error(w, critical, "must be lower than low_voltage_v");
        if (w->fix)
        {
            set_value(w, a, config_find(w->defaults, low));
            set_value(w, b, config_find(w->defaults, critical));
        }
    }

    // Arming the parachutes by itself only makes sense when one of them flies (SAF-06),
    // and a back-up has something to back up. Count the functions of the six channels
    static const char arm_pyros[] = "flight.auto_arm_pyros";
    static const char *channels[] = { "p0", "p1", "p2", "p3", "s0", "s1" };
    cJSON *p                      = (cJSON *)config_find(w->out->config, arm_pyros);
    int drogue = 0, main_par = 0, backup = 0;
    int free_pyro           = 0; // free actions on P0..P3: a pyro flight too (B25)
    int backup_of_main[6]   = { 0 }; // the channels that are a back-up of the main parachute (ACT-10)
    int backup_of_drogue[6] = { 0 }; // the channels that are a back-up of the drogue parachute (ACT-10)
    for (size_t i = 0; i < 6; i++)
    {
        char path[96];
        snprintf(path, sizeof(path), "act.%s.function", channels[i]);
        const cJSON *fn = config_find(w->out->config, path);
        if (fn == NULL || !cJSON_IsString(fn))
        {
            continue;
        }
        if (i < 4 && strcmp(fn->valuestring, "backup") == 0)
        {
            char of_path[96];
            snprintf(of_path, sizeof(of_path), "act.%s.backup_of", channels[i]);
            const cJSON *of     = config_find(w->out->config, of_path);
            int is_string       = of != NULL && cJSON_IsString(of);
            backup_of_main[i]   = is_string && strcmp(of->valuestring, "main") == 0;
            backup_of_drogue[i] = is_string && strcmp(of->valuestring, "drogue") == 0;
        }
        free_pyro += i < 4 && strcmp(fn->valuestring, "free") == 0;
        if (strcmp(fn->valuestring, "drogue") == 0)
        {
            drogue++;
        }
        else if (strcmp(fn->valuestring, "main") == 0)
        {
            main_par++;
        }
        else if (strcmp(fn->valuestring, "backup") == 0)
        {
            backup++;
        }
    }
    if (p != NULL && cJSON_IsTrue(p) && drogue == 0 && main_par == 0 && free_pyro == 0)
    {
        add_error(w, arm_pyros, "needs at least one drogue, main or free pyro function");
        if (w->fix)
        {
            set_value(w, p, config_find(w->defaults, arm_pyros));
        }
    }

    // ACT-10: a back-up follows the drogue or the main. A back-up of the main needs a main
    for (size_t i = 0; i < 4; i++)
    {
        if (!backup_of_main[i] || main_par > 0)
        {
            continue;
        }
        char path[96];
        snprintf(path, sizeof(path), "act.%s.backup_of", channels[i]);
        add_error(w, path, "needs a channel with the main parachute function");
        if (w->fix)
        {
            char def_path[96];
            snprintf(def_path, sizeof(def_path), "act.%s.backup_of", channels[i]);
            set_value(w, (cJSON *)config_find(w->out->config, path), config_find(w->defaults, def_path));
        }
    }

    // ACT-08: allowed combinations that warn in plain language, never errors
    if (drogue >= 2)
    {
        add_warning(w, "more than one drogue: only the first channel fires, make the other a back-up");
    }
    if (main_par >= 2)
    {
        add_warning(w, "more than one main parachute: only the first channel fires, make the other a back-up");
    }
    for (size_t i = 0; i < 4; i++)
    { // B36: such an action would never fire
        char path[96];
        snprintf(path, sizeof(path), "act.%s.function", channels[i]);
        const cJSON *fn = config_find(w->out->config, path);
        snprintf(path, sizeof(path), "act.%s.trigger", channels[i]);
        const cJSON *trigger = config_find(w->out->config, path);
        snprintf(path, sizeof(path), "act.%s.min_altitude_m", channels[i]);
        const cJSON *height = config_find(w->out->config, path);
        if (cJSON_IsString(fn) && strcmp(fn->valuestring, "free") == 0 && cJSON_IsString(trigger) &&
            strcmp(trigger->valuestring, "altitude_down") == 0 && cJSON_IsNumber(height) && height->valuedouble <= 15)
        {
            add_warning(w, "a free pyro action never fires below 15 m during the descent");
            break;
        }
    }
    if (backup > 0 && drogue == 0 && main_par == 0)
    {
        add_warning(w, "a back-up function without a drogue or main parachute to back up");
    }
    // FL-08: the main follows the drogue, so a main without a drogue is armed but never fires
    if (main_par > 0 && drogue == 0)
    {
        add_warning(w, "a main parachute without a drogue never fires");
    }
    // B43: allowed down to 15 m, but then a parachute has little time to open
    const cJSON *main_alt = config_find(w->out->config, "flight.main_altitude_m");
    if (main_par > 0 && cJSON_IsNumber(main_alt) && main_alt->valuedouble < 40)
    {
        add_warning(w, "the main parachute opens below 40 m: it may not open in time");
    }
    // ACT-08: a back-up of the drogue with no drogue never fires either. The warning above only
    // covers a back-up with nothing at all to back up; this one is the targeted case.
    if (drogue == 0 && main_par > 0)
    {
        for (size_t i = 0; i < 4; i++)
        {
            if (backup_of_drogue[i])
            {
                add_warning(w, "a back-up of the drogue without a drogue never fires");
                break;
            }
        }
    }
    // B29: ESP-NOW cannot encrypt broadcast frames, so a telemetry key without a dongle MAC
    // sends open broadcast frames. Allowed (the link stays alive), but say so in plain words.
    {
        static const char key_path[] = "telemetry.key", mac_path[] = "telemetry.dongle_mac";
        const cJSON *k = config_find(w->out->config, key_path);
        const cJSON *m = config_find(w->out->config, mac_path);
        if (k != NULL && cJSON_IsString(k) && k->valuestring[0] != '\0' &&
            (m == NULL || !cJSON_IsString(m) || m->valuestring[0] == '\0'))
        {
            add_warning(w, "a telemetry key without a dongle MAC sends open broadcast frames");
        }
    }
}

// CFG-13: settings that the older file did not have yet
static void list_new(work_t *w, const cJSON *incoming)
{
    if (w->version >= CONFIG_VERSION ||
        (!w->fix && cJSON_GetObjectItemCaseSensitive(incoming, "config_version") == NULL))
    { // without a number the web page sends a part of the settings, not an older file
        return;
    }
    char line[400];
    size_t n = 0;
    for (size_t i = 0; i < RULES; i++)
    {
        const char *path = rules[i].path;
        bool present     = config_find(incoming, path) != NULL;
        for (size_t k = 0; k < sizeof(renamed) / sizeof(renamed[0]); k++)
        {
            present |= w->version < renamed[k].version && strcmp(renamed[k].new_path, path) == 0 &&
                       config_find(incoming, renamed[k].old_path) != NULL;
        }
        if (present)
        {
            continue;
        }
        if (n + strlen(path) + 8 > sizeof(line))
        {
            n += (size_t)snprintf(line + n, sizeof(line) - n, ", ...");
            break;
        }
        n += (size_t)snprintf(line + n, sizeof(line) - n, "%s%s", n > 0 ? ", " : "", path);
    }
    if (n > 0)
    {
        add_note(w, "new settings:", line);
    }
}

static void list_changes(work_t *w, const cJSON *current)
{
    for (size_t i = 0; i < RULES; i++)
    {
        const cJSON *from = config_find(current, rules[i].path), *to = config_find(w->out->config, rules[i].path);
        if (from == NULL || to == NULL || same(from, to))
        {
            continue;
        }
        cJSON *c = cJSON_CreateObject();
        bool ok  = cJSON_AddStringToObject(c, "path", rules[i].path) != NULL;
        if (rules[i].type != RULE_PASSWORD)
        {
            ok = ok && cJSON_AddItemToObject(c, "from", cJSON_Duplicate(from, true)) &&
                 cJSON_AddItemToObject(c, "to", cJSON_Duplicate(to, true));
        }
        if (!ok || !cJSON_AddItemToArray(w->out->changes, c))
        {
            cJSON_Delete(c);
            w->no_memory = true;
        }
        w->out->restart |= rules[i].restart;
    }
}

// Version 3 chose the parachutes by mode and channel numbers; version 4 has a function per channel (ACT-01)
static void set_channel_function(cJSON *incoming, const char *channel, const char *function)
{
    cJSON *act = cJSON_GetObjectItemCaseSensitive(incoming, "act");
    if (act == NULL || !cJSON_IsObject(act))
    {
        act = cJSON_CreateObject();
        if (act == NULL || !cJSON_AddItemToObject(incoming, "act", act))
        {
            return;
        }
    }
    cJSON *ch = cJSON_GetObjectItemCaseSensitive(act, channel);
    if (ch == NULL || !cJSON_IsObject(ch))
    {
        ch = cJSON_CreateObject();
        if (ch == NULL || !cJSON_AddItemToObject(act, channel, ch))
        {
            return;
        }
    }
    cJSON *fn = cJSON_CreateString(function);
    if (fn == NULL)
    {
        return;
    }
    /* replace does not add a missing key, it only swaps an existing one */
    if (cJSON_GetObjectItemCaseSensitive(ch, "function") == NULL)
    {
        if (!cJSON_AddItemToObjectCS(ch, "function", fn))
        {
            cJSON_Delete(fn);
        }
    }
    else if (!cJSON_ReplaceItemInObjectCaseSensitive(ch, "function", fn))
    {
        cJSON_Delete(fn);
    }
}

// A channel that is present but wrong is an error, never a silent other channel: the charge is wired somewhere
static int channel_number(work_t *w, const cJSON *flight, const char *name, int default_channel)
{
    const cJSON *ch = cJSON_GetObjectItemCaseSensitive(flight, name);
    if (ch == NULL)
    {
        return default_channel;
    }
    if (!cJSON_IsNumber(ch) || ch->valuedouble != floor(ch->valuedouble) || ch->valueint < 0 || ch->valueint > 3)
    {
        char path[MAX_PATH];
        snprintf(path, sizeof(path), "flight.%s", name);
        add_error(w, path, "must be a whole number from 0 to 3");
        return -1;
    }
    return ch->valueint;
}

// Moves a version 3 flight group to the version 4 act group, in the incoming file itself
static void convert_old(work_t *w, cJSON *incoming)
{
    cJSON *flight = cJSON_GetObjectItemCaseSensitive(incoming, "flight");
    if (flight == NULL || !cJSON_IsObject(flight) || cJSON_GetObjectItemCaseSensitive(flight, "recovery") == NULL)
    {
        return;
    }
    // The old file describes all parachutes, so nothing of the current channel functions may stay (CFG-13)
    static const char *const channels[] = { "p0", "p1", "p2", "p3" };
    for (int i = 0; i < 4; i++)
    {
        set_channel_function(incoming, channels[i], "off");
    }
    const cJSON *mode = cJSON_GetObjectItemCaseSensitive(flight, "recovery");
    int drogue = -1, main_par = -1;
    if (cJSON_IsString(mode) && strcmp(mode->valuestring, "single") == 0)
    {
        drogue = channel_number(w, flight, "apogee_channel", 0);
    }
    else if (cJSON_IsString(mode) && strcmp(mode->valuestring, "dual") == 0)
    {
        drogue   = channel_number(w, flight, "apogee_channel", 0);
        main_par = channel_number(w, flight, "main_channel", 1);
        if (drogue >= 0 && drogue == main_par)
        {
            add_error(w, "flight.main_channel", "must differ from apogee_channel");
            main_par = -1;
        }
    }
    else if (!cJSON_IsString(mode) || strcmp(mode->valuestring, "logger") != 0)
    {
        add_error(w, "flight.recovery", "must be one of logger, single, dual");
    }
    if (drogue >= 0)
    {
        set_channel_function(incoming, channels[drogue], "drogue");
    }
    if (main_par >= 0)
    {
        set_channel_function(incoming, channels[main_par], "main");
    }
    add_note(w, "flight.recovery", "is now a function per channel in the act group");
    cJSON_DeleteItemFromObjectCaseSensitive(flight, "recovery");
    cJSON_DeleteItemFromObjectCaseSensitive(flight, "apogee_channel");
    cJSON_DeleteItemFromObjectCaseSensitive(flight, "main_channel");
}

bool config_update(const cJSON *current, const cJSON *defaults, const cJSON *incoming, bool fix, config_update_t *out)
{
    *out     = (config_update_t){ .config   = cJSON_Duplicate(current, true),
                                  .errors   = cJSON_CreateArray(),
                                  .changes  = cJSON_CreateArray(),
                                  .notes    = cJSON_CreateArray(),
                                  .warnings = cJSON_CreateArray() };
    work_t w = { .out = out, .defaults = defaults, .fix = fix };
    if (out->config == NULL || out->errors == NULL || out->changes == NULL || out->notes == NULL ||
        out->warnings == NULL)
    {
        return false;
    }
    check_version(&w, incoming);
    if (w.version < CONFIG_VERSION)
    {
        convert_old(&w, (cJSON *)incoming); // moves old settings into the file, in place
    }
    apply_object(&w, incoming, incoming);
    check_together(&w);
    list_new(&w, incoming);
    list_changes(&w, current);
    return !w.no_memory && (fix || cJSON_GetArraySize(out->errors) == 0);
}

void config_update_free(config_update_t *u)
{
    cJSON_Delete(u->config);
    cJSON_Delete(u->errors);
    cJSON_Delete(u->changes);
    cJSON_Delete(u->notes);
    cJSON_Delete(u->warnings);
    *u = (config_update_t){ 0 };
}

cJSON *config_without_passwords(const cJSON *config)
{
    cJSON *copy = cJSON_Duplicate(config, true);
    for (size_t i = 0; i < RULES && copy != NULL; i++)
    {
        const char *name = strrchr(rules[i].path, '.');
        if (rules[i].type == RULE_PASSWORD && name != NULL)
        {
            char parent[MAX_PATH];
            snprintf(parent, sizeof(parent), "%.*s", (int)(name - rules[i].path), rules[i].path);
            cJSON_DeleteItemFromObjectCaseSensitive((cJSON *)config_find(copy, parent), name + 1);
        }
    }
    return copy;
}

char *config_for_log(const cJSON *config)
{
    cJSON *copy = config_without_passwords(config);
    cJSON_DeleteItemFromObjectCaseSensitive((cJSON *)config_find(copy, "bean_webui"), "wifi");
    cJSON_DeleteItemFromObjectCaseSensitive((cJSON *)config_find(copy, "telemetry"), "dongle_mac");
    char *text = copy != NULL ? cJSON_PrintUnformatted(copy) : NULL;
    cJSON_Delete(copy);
    return text;
}

static bool describe(cJSON *o, const rule_t *r, const cJSON *config, const cJSON *defaults)
{
    static const char *const types[] = { "bool", "number", "option", "text", "hostname", "password", "mac" };
    bool ok                          = cJSON_AddStringToObject(o, "path", r->path) != NULL &&
              cJSON_AddStringToObject(o, "type", types[r->type]) != NULL &&
              cJSON_AddBoolToObject(o, "restart", r->restart) != NULL;
    if (r->type == RULE_PASSWORD)
    {
        const cJSON *value = config_find(config, r->path);
        ok = ok && cJSON_AddBoolToObject(o, "set", cJSON_IsString(value) && value->valuestring[0] != '\0') != NULL;
    }
    else
    {
        ok = ok && cJSON_AddItemToObject(o, "default", cJSON_Duplicate(config_find(defaults, r->path), true));
    }
    if (r->type != RULE_BOOL && r->type != RULE_OPTION)
    {
        ok = ok && cJSON_AddNumberToObject(o, "min", r->min) != NULL &&
             cJSON_AddNumberToObject(o, "max", r->max) != NULL && cJSON_AddBoolToObject(o, "whole", r->whole) != NULL;
    }
    if (r->type == RULE_OPTION || r->list[0] != 0)
    {
        cJSON *options = cJSON_AddArrayToObject(o, "options");
        ok             = ok && options != NULL;
        for (int i = 0; r->options[i] != NULL; i++)
        {
            ok = ok && cJSON_AddItemToArray(options, cJSON_CreateString(r->options[i]));
        }
        for (int i = 0; i < 4 && r->list[i] != 0; i++)
        {
            ok = ok && cJSON_AddItemToArray(options, cJSON_CreateNumber(r->list[i]));
        }
    }
    return ok;
}

cJSON *config_describe(const cJSON *config, const cJSON *defaults)
{
    cJSON *list = cJSON_CreateArray();
    for (size_t i = 0; i < RULES && list != NULL; i++)
    {
        cJSON *o = cJSON_CreateObject();
        if (!describe(o, &rules[i], config, defaults) || !cJSON_AddItemToArray(list, o))
        {
            cJSON_Delete(o);
            cJSON_Delete(list);
            return NULL;
        }
    }
    return list;
}
