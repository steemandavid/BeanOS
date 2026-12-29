#include "flight_recorder.h"
#include <dirent.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>
#include "bean_storage.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "storage_log.h"

#define RING_SIZE      (64 * 1024) // 7.8 s at full speed
#define CHUNK_SIZE     2048
#define PAGE_SIZE      256
#define FLUSH_US       250000 // LOG-05: at most the last second may be lost
#define KEEP_FREE_KB   48 // for conf.json and events.txt
#define SLOW_RESERVE   (110 * 1024) // file space kept for slow logging, about 2 min. At most half of the file
#define SLOW_BARO      1000 // ticks between barometer records in slow logging, 10 Hz
#define HEADER_TRIES   5
#define NOTES_RETRY_US 5000000
#define NOTE_SIZE      128
#define SETTINGS_SIZE  ((CHUNK_SIZE - FLOG_HEADER_SIZE) / 64 * FLOG_TEXT_PART + 1) // 1681. The defaults are 1.1 kB
#define EVENTS_MAX     (64 * 1024)
#define EVENTS_PATH    STORAGE_BASE_PATH "/events.txt"
#define EVENTS_OLDPATH STORAGE_BASE_PATH "/events.old"

static const char TAG[] = "RECORDER";

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static flog_ring_t ring;
static bool recording, finishing, want_file;
static bool skip_recovery;
static flog_header_t next_header;
static recorder_stats_t stats;
static uint32_t unwritten; // records that left the ring but did not reach the flash
static uint32_t last_imu, last_baro; // times of the last kept records while thinning

static TaskHandle_t task;
static QueueHandle_t notes;
static char active_name[24]; // written by the recorder task under the lock
static char settings_text[SETTINGS_SIZE]; // under the lock

// Under the lock. A sample that is left out here is not a loss: it is the slow rate
static bool too_soon(const uint8_t *record)
{
    if (!stats.thinned || !recording || (record[0] != FLOG_IMU && record[0] != FLOG_BARO))
    {
        return false;
    }
    uint32_t time =
      (uint32_t)record[1] | (uint32_t)record[2] << 8 | (uint32_t)record[3] << 16 | (uint32_t)record[4] << 24;
    uint32_t *last = record[0] == FLOG_IMU ? &last_imu : &last_baro;
    uint32_t step  = record[0] == FLOG_BARO
                       ? SLOW_BARO
                       : 1000000 / FLOG_TICK_US / (next_header.slow_hz > 0 ? next_header.slow_hz : 25);
    if (time - *last < step - step / 8) // some room for uneven sample times
    {
        return true;
    }
    *last = time;
    return false;
}

void recorder_put(const uint8_t *record, size_t length)
{
    taskENTER_CRITICAL(&lock);
    if (ring.data != NULL && !finishing && !too_soon(record))
    {
        flog_ring_put(&ring, record, length, !recording);
        if (recording && ring.used > stats.highest_fill)
        {
            stats.highest_fill = ring.used;
        }
    }
    taskEXIT_CRITICAL(&lock);
}

void recorder_set_settings(const char *json)
{
    if (strlen(json) >= SETTINGS_SIZE)
    {
        ESP_LOGE(TAG, "The settings do not fit in the log");
        json = "";
    }
    taskENTER_CRITICAL(&lock);
    strlcpy(settings_text, json, SETTINGS_SIZE);
    taskEXIT_CRITICAL(&lock);
}

static void empty(bool reserve)
{
    taskENTER_CRITICAL(&lock);
    recording = finishing = false;
    want_file             = reserve;
    stats.write_failed = stats.thinned = false;
    unwritten                          = 0;
    flog_ring_reset(&ring);
    taskEXIT_CRITICAL(&lock);
}

void recorder_prepare(void)
{
    empty(true);
}

void recorder_discard(void)
{
    empty(false);
}

void recorder_start(const flog_header_t *header, uint32_t oldest_time)
{
    taskENTER_CRITICAL(&lock);
    flog_ring_trim(&ring, oldest_time);
    next_header = *header;
    recording = want_file = true;
    finishing             = false;
    stats.highest_fill    = ring.used;
    taskEXIT_CRITICAL(&lock);
}

void recorder_finish(void)
{
    taskENTER_CRITICAL(&lock);
    finishing = recording;
    taskEXIT_CRITICAL(&lock);
}

static void lose_notes(uint32_t n)
{
    taskENTER_CRITICAL(&lock);
    stats.lost_notes += n;
    taskEXIT_CRITICAL(&lock);
}

void recorder_note(const char *format, ...)
{
    char line[NOTE_SIZE];
    int n = snprintf(line, sizeof(line), "%.1f ", esp_timer_get_time() / 1e6);
    va_list args;
    va_start(args, format);
    vsnprintf(line + n, sizeof(line) - n, format, args);
    va_end(args);
    if (notes == NULL || xQueueSend(notes, line, 0) != pdTRUE)
    {
        lose_notes(1);
    }
}

void recorder_get_stats(recorder_stats_t *out)
{
    taskENTER_CRITICAL(&lock);
    *out         = stats;
    out->dropped = ring.dropped + unwritten;
    taskEXIT_CRITICAL(&lock);
}

bool recorder_file_active(const char *name)
{
    taskENTER_CRITICAL(&lock);
    bool active = active_name[0] != '\0' && strcasecmp(name, active_name) == 0;
    taskEXIT_CRITICAL(&lock);
    return active;
}

bool recorder_busy(void)
{
    taskENTER_CRITICAL(&lock);
    bool busy = recording || finishing;
    taskEXIT_CRITICAL(&lock);
    return busy;
}

static void set_active(const char *name)
{
    taskENTER_CRITICAL(&lock);
    strlcpy(active_name, name, sizeof(active_name));
    taskEXIT_CRITICAL(&lock);
}

// B48: a number is never used again, also when all files are deleted. The highest one is kept outside the file system
static int kept_number(void)
{
    nvs_handle_t h;
    int32_t number = 0;
    if (nvs_open("recorder", NVS_READONLY, &h) == ESP_OK)
    {
        nvs_get_i32(h, "number", &number);
        nvs_close(h);
    }
    return number;
}

static void keep_number(int number)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("recorder", NVS_READWRITE, &h);
    if (err == ESP_OK)
    {
        err = nvs_set_i32(h, "number", number);
        err = err == ESP_OK ? nvs_commit(h) : err;
        nvs_close(h);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "The flight number is not kept: %s", esp_err_to_name(err));
    }
}

// The first time with this firmware: the flights that were deleted before are still in the list of events
static int number_in_events(const char *path, int highest)
{
    char line[NOTE_SIZE];
    FILE *f = fopen(path, "r");
    while (f != NULL && fgets(line, sizeof(line), f) != NULL)
    {
        highest = flog_highest_number(line, highest);
    }
    if (f != NULL)
    {
        fclose(f);
    }
    return highest;
}

static int next_number(void)
{
    static int kept;
    if (kept == 0)
    {
        kept = kept_number();
    }
    int highest = kept;
    DIR *dir    = opendir(STORAGE_BASE_PATH);
    for (struct dirent *e = dir != NULL ? readdir(dir) : NULL; e != NULL; e = readdir(dir))
    {
        if (strncasecmp(e->d_name, "flight_", 7) == 0)
        {
            highest = flog_highest_number(e->d_name, highest);
        }
    }
    if (dir != NULL)
    {
        closedir(dir);
    }
    if (kept == 0)
    {
        highest = number_in_events(EVENTS_PATH, number_in_events(EVENTS_OLDPATH, highest));
    }
    if (highest != kept)
    {
        keep_number(highest);
        kept = highest;
    }
    return highest + 1;
}

static void write_notes(void)
{
    static int64_t retry_at;
    static uint32_t reported; // lost lines that events.txt mentions
    char line[NOTE_SIZE];
    if (uxQueueMessagesWaiting(notes) == 0 || esp_timer_get_time() < retry_at)
    {
        return;
    }
    struct stat st;
    if (stat(EVENTS_PATH, &st) == 0 && st.st_size > EVENTS_MAX)
    {
        unlink(EVENTS_OLDPATH);
        rename(EVENTS_PATH, EVENTS_OLDPATH);
    }
    FILE *f          = fopen(EVENTS_PATH, "a");
    uint32_t written = 0;
    bool ok          = f != NULL;
    if (ok && reported != stats.lost_notes)
    {
        uint32_t lost = stats.lost_notes;
        ok = fprintf(f, "%lu earlier lines are missing here\n", (unsigned long)(lost - reported)) > 0 && fflush(f) == 0;
        reported = ok ? lost : reported;
    }
    // A line leaves the queue only after it was written. With a full flash the queue fills up and counts the rest
    while (ok && xQueuePeek(notes, line, 0) == pdTRUE)
    {
        ok = fprintf(f, "%s\n", line) > 0 && fflush(f) == 0;
        if (ok)
        {
            xQueueReceive(notes, line, 0);
            written++;
        }
    }
    if (f != NULL && fclose(f) != 0)
    {
        ok = false;
        lose_notes(written);
    }
    if (!ok)
    {
        ESP_LOGE(TAG, "Cannot write to events.txt, %lu lines lost so far", (unsigned long)stats.lost_notes);
        retry_at = esp_timer_get_time() + NOTES_RETRY_US;
    }
}

static storage_log_t log_file; // only used by the recorder task

static void final_name(char *out, size_t size)
{
    strlcpy(out, log_file.name, size);
    char *dot = strrchr(out, '.');
    if (dot != NULL)
    {
        strcpy(dot, ".bin");
    }
}

static bool read_header(flog_header_t *header)
{
    uint8_t raw[FLOG_HEADER_SIZE];
    return log_file.length >= sizeof(raw) && storage_log_read(&log_file, 0, raw, sizeof(raw)) == ESP_OK &&
           flog_decode_header(raw, header);
}

static bool find_unfinished(char *name, size_t size, int skip)
{
    bool found = false;
    DIR *dir   = opendir(STORAGE_BASE_PATH);
    for (struct dirent *e = dir != NULL ? readdir(dir) : NULL; e != NULL && !found; e = readdir(dir))
    {
        size_t n = strlen(e->d_name);
        if (n > 4 && n < size && strncasecmp(e->d_name, "flight_", 7) == 0 &&
            strcasecmp(e->d_name + n - 4, ".tmp") == 0)
        {
            found = skip-- == 0;
            strlcpy(name, e->d_name, size);
        }
    }
    if (dir != NULL)
    {
        closedir(dir);
    }
    return found;
}

// LOG-05: the power went off while armed or in flight. Keep what was written
static void recover_files(void)
{
    char name[24], target[24];
    flog_header_t header;
    int skip = 0;
    while (find_unfinished(name, sizeof(name), skip))
    {
        if (storage_log_open(&log_file, name) != ESP_OK)
        {
            skip++; // leave it: there may be data in it
            continue;
        }
        if (log_file.length == 0)
        { // reserved, but never launched
            if (storage_delete_file(name) != ESP_OK)
            {
                skip++; // otherwise the search finds it again, without end
            }
            continue;
        }
        bool valid = read_header(&header);
        final_name(target, sizeof(target));
        if (storage_log_close(&log_file, target) != ESP_OK)
        {
            skip++;
            continue;
        }
        ESP_LOGW(TAG, "%s recovered after power loss, %u bytes", target, (unsigned)log_file.length);
        recorder_note("%s recovered after power loss%s", target, valid ? "" : ", damaged");
    }
}

static bool continue_file(uint32_t launch_time)
{
    char name[24];
    flog_header_t header;
    for (int skip = 0; find_unfinished(name, sizeof(name), skip); skip++)
    {
        if (storage_log_open(&log_file, name) == ESP_OK && read_header(&header) && header.launch_time == launch_time)
        {
            return true;
        }
    }
    return false;
}

static bool reserve_file(int *number)
{
    uint32_t free_kb = bean_storage_free_kb();
    size_t bytes     = free_kb > KEEP_FREE_KB ? (free_kb - KEEP_FREE_KB) * 1024u : 0;
    for (int tries = 0; tries < 3 && bytes > 2 * STORAGE_LOG_SECTOR; tries++)
    {
        char name[24];
        snprintf(name, sizeof(name), "flight_%03d.tmp", *number);
        if (storage_log_create(&log_file, name, bytes) == ESP_OK)
        {
            recorder_note("the next log is flight_%03d", *number);
            return true;
        }
        *number = next_number() + tries;
    }
    return false;
}

static uint32_t session; // of the ring, as the recorder task knows it

static void set_failed(void)
{
    taskENTER_CRITICAL(&lock);
    if (session == ring.session) // not for the next flight
    {
        stats.write_failed = true;
    }
    taskEXIT_CRITICAL(&lock);
}

// Counts the records that start in data. The ring gives whole records one after the other, cut at any place
static uint32_t count_records(const uint8_t *data, size_t length, size_t *rest)
{
    uint32_t n = 0;
    size_t at  = *rest;
    while (at < length)
    {
        size_t size = flog_record_size(data[at]);
        at += size > 0 ? size : 1;
        n++;
    }
    *rest = at - length;
    return n;
}

static void add_unwritten(uint32_t records)
{
    taskENTER_CRITICAL(&lock);
    if (session == ring.session)
    {
        unwritten += records;
    }
    taskEXIT_CRITICAL(&lock);
}

// LOG-07: keep the last part of the file for slow logging
static void check_space(void)
{
    size_t size = log_file.count * STORAGE_LOG_SECTOR;
    size_t keep = size / 2 < SLOW_RESERVE ? size / 2 : SLOW_RESERVE;
    taskENTER_CRITICAL(&lock);
    bool now = session == ring.session && !stats.thinned && log_file.length + ring.used + keep > size;
    if (now)
    {
        stats.thinned = true;
    }
    taskEXIT_CRITICAL(&lock);
    if (now)
    {
        ESP_LOGW(TAG, "%s is nearly full, slow logging from here", log_file.name);
    }
}

static esp_err_t append(const uint8_t *data, size_t length)
{
    uint32_t skipped = log_file.skipped;
    int64_t start    = esp_timer_get_time();
    esp_err_t err    = storage_log_append(&log_file, data, length);
    uint32_t ms      = (uint32_t)((esp_timer_get_time() - start) / 1000);
    taskENTER_CRITICAL(&lock);
    stats.longest_write_ms = ms > stats.longest_write_ms ? ms : stats.longest_write_ms;
    taskEXIT_CRITICAL(&lock);
    if (err != ESP_OK || log_file.skipped != skipped)
    {
        ESP_LOGE(TAG, "%s write error at %u bytes: %s", log_file.name, (unsigned)log_file.length, esp_err_to_name(err));
        set_failed();
    }
    return err;
}

static void recorder_task(void *arg)
{
    static uint8_t chunk[CHUNK_SIZE];
    bool have_file = false, writable = false, refused = false;
    int header_tries   = 0;
    size_t rest        = 0; // bytes at the start of the next chunk that belong to a record of the last one
    int64_t last_write = 0;
    if (!skip_recovery)
    {
        recover_files();
    }
    int number = next_number(); // now, because reading the directory takes time

    while (1)
    {
        taskENTER_CRITICAL(&lock);
        bool active = recording, closing = finishing, wanted = want_file;
        uint32_t ring_session = ring.session;
        size_t waiting        = ring.used;
        flog_header_t header  = next_header;
        taskEXIT_CRITICAL(&lock);

        if (session != ring_session)
        {
            session = ring_session;
            refused = false;
            rest = header_tries = 0;
            if (have_file && wanted && (log_file.length > 0 || !writable))
            { // LOG-10: false launch, use the same file again
                writable = storage_log_restart(&log_file) == ESP_OK;
                if (!writable)
                {
                    ESP_LOGE(TAG, "Cannot use %s again", log_file.name);
                    set_failed();
                }
            }
        }
        if (have_file && !wanted)
        {
            storage_delete_file(log_file.name);
            have_file = false;
            set_active("");
        }
        if (wanted && !have_file && !refused)
        {
            have_file = (active && (header.flags & 1) && continue_file(header.launch_time)) || reserve_file(&number);
            writable  = have_file;
            refused   = !have_file;
            set_active(have_file ? log_file.name : "");
            if (refused)
            {
                ESP_LOGE(TAG, "Cannot reserve a flight file");
                set_failed();
            }
            continue;
        }
        if (!active)
        {
            write_notes();
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (writable && log_file.length == 0)
        {
            flog_encode_header(&header, chunk);
            size_t length = FLOG_HEADER_SIZE;
            // Together with the header, so a failed write starts both again
            for (size_t part = 0, n = 1; n > 0 && length + FLOG_MAX_RECORD <= CHUNK_SIZE; part++)
            {
                taskENTER_CRITICAL(&lock);
                n = flog_settings(chunk + length, header.launch_time, settings_text, part);
                taskEXIT_CRITICAL(&lock);
                length += n;
            }
            if (append(chunk, length) != ESP_OK)
            { // the records wait in RAM
                writable = ++header_tries < HEADER_TRIES && storage_log_restart(&log_file) == ESP_OK;
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
        }
        size_t got = 0;
        if (waiting >= PAGE_SIZE || closing || esp_timer_get_time() - last_write > FLUSH_US)
        {
            taskENTER_CRITICAL(&lock);
            got = flog_ring_get(&ring, session, chunk, CHUNK_SIZE);
            taskEXIT_CRITICAL(&lock);
            last_write       = esp_timer_get_time();
            uint32_t records = count_records(chunk, got, &rest);
            esp_err_t err    = got == 0 ? ESP_OK : (writable ? append(chunk, got) : ESP_FAIL);
            if (err != ESP_OK)
            { // LOG-04. Only a full file ends the log, after another error the next chunk can work
                add_unwritten(records);
                writable = writable && err != ESP_ERR_NO_MEM;
            }
            if (writable)
            {
                check_space();
            }
        }
        if (closing && got == waiting)
        {
            char target[24];
            if (have_file)
            {
                final_name(target, sizeof(target));
                bool ok = storage_log_close(&log_file, target) == ESP_OK;
                ESP_LOGI(TAG, "%s %s, %u bytes", target, ok ? "complete" : "NOT CLOSED", (unsigned)log_file.length);
                recorder_stats_t s;
                recorder_get_stats(&s);
                recorder_note("%s %s, %lu records lost%s%s",
                              target,
                              ok ? "complete" : "not closed",
                              (unsigned long)s.dropped,
                              s.write_failed ? ", write errors" : "",
                              s.thinned ? ", slow at the end: file nearly full" : "");
                number = next_number();
            }
            else
            {
                recorder_note("flight without a log: no file could be reserved");
            }
            have_file = false;
            set_active("");
            taskENTER_CRITICAL(&lock);
            if (session == ring.session)
            {
                recording = finishing = want_file = false;
                uint32_t dropped                  = ring.dropped;
                flog_ring_reset(&ring);
                ring.dropped = dropped;
            }
            taskEXIT_CRITICAL(&lock);
            recover_files();
            continue;
        }
        if (got < CHUNK_SIZE)
        {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

esp_err_t recorder_init(bool in_flight)
{
    skip_recovery = in_flight;
    uint8_t *data = heap_caps_malloc(RING_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    notes         = xQueueCreate(16, NOTE_SIZE);
    if (data == NULL || notes == NULL)
    {
        return ESP_ERR_NO_MEM;
    }
    flog_ring_init(&ring, data, RING_SIZE);
    if (!bean_storage_ok())
    {
        return ESP_ERR_INVALID_STATE;
    }
    // Core 0: the flight task has core 1 for itself
    return xTaskCreatePinnedToCore(recorder_task, "recorder", 5120, NULL, 6, &task, 0) == pdPASS ? ESP_OK : ESP_FAIL;
}
