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
#include "storage_log.h"

#define RING_SIZE      (64 * 1024) // 7.8 s at full speed
#define CHUNK_SIZE     2048
#define PAGE_SIZE      256
#define FLUSH_US       250000 // LOG-05: at most the last second may be lost
#define KEEP_FREE_KB   48 // for conf.json and events.txt
#define NOTE_SIZE      96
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

static TaskHandle_t task;
static QueueHandle_t notes;
static char active_name[24]; // written by the recorder task under the lock

void recorder_put(const uint8_t *record, size_t length)
{
    taskENTER_CRITICAL(&lock);
    if (ring.data != NULL && !finishing)
    {
        flog_ring_put(&ring, record, length, !recording);
        if (recording && ring.used > stats.highest_fill)
        {
            stats.highest_fill = ring.used;
        }
    }
    taskEXIT_CRITICAL(&lock);
}

static void empty(bool reserve)
{
    taskENTER_CRITICAL(&lock);
    recording = finishing = false;
    want_file             = reserve;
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
    stats.write_failed    = false;
    taskEXIT_CRITICAL(&lock);
}

void recorder_finish(void)
{
    taskENTER_CRITICAL(&lock);
    finishing = recording;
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
    if (notes != NULL)
    {
        xQueueSend(notes, line, 0);
    }
}

void recorder_get_stats(recorder_stats_t *out)
{
    taskENTER_CRITICAL(&lock);
    *out         = stats;
    out->dropped = ring.dropped;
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

static int next_number(void)
{
    int highest = 0, number;
    DIR *dir    = opendir(STORAGE_BASE_PATH);
    if (dir == NULL)
    {
        return 1;
    }
    for (struct dirent *e = readdir(dir); e != NULL; e = readdir(dir))
    {
        if (strncasecmp(e->d_name, "flight_", 7) == 0 && sscanf(e->d_name + 7, "%d", &number) == 1 && number > highest)
        {
            highest = number;
        }
    }
    closedir(dir);
    return highest + 1;
}

static void write_notes(void)
{
    char line[NOTE_SIZE];
    if (uxQueueMessagesWaiting(notes) == 0)
    {
        return;
    }
    struct stat st;
    if (stat(EVENTS_PATH, &st) == 0 && st.st_size > EVENTS_MAX)
    {
        unlink(EVENTS_OLDPATH);
        rename(EVENTS_PATH, EVENTS_OLDPATH);
    }
    FILE *f = fopen(EVENTS_PATH, "a");
    while (xQueueReceive(notes, line, 0) == pdTRUE)
    {
        if (f != NULL)
        {
            fprintf(f, "%s\n", line);
        }
    }
    if (f != NULL)
    {
        fclose(f);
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
            storage_delete_file(name);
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
            return true;
        }
        *number = next_number() + tries;
    }
    return false;
}

static void set_failed(void)
{
    taskENTER_CRITICAL(&lock);
    stats.write_failed = true;
    taskEXIT_CRITICAL(&lock);
}

static bool append(const uint8_t *data, size_t length)
{
    int64_t start = esp_timer_get_time();
    esp_err_t err = storage_log_append(&log_file, data, length);
    uint32_t ms   = (uint32_t)((esp_timer_get_time() - start) / 1000);
    taskENTER_CRITICAL(&lock);
    stats.longest_write_ms = ms > stats.longest_write_ms ? ms : stats.longest_write_ms;
    taskEXIT_CRITICAL(&lock);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "%s stops at %u bytes: %s", log_file.name, (unsigned)log_file.length, esp_err_to_name(err));
        set_failed();
    }
    return err == ESP_OK;
}

static void recorder_task(void *arg)
{
    static uint8_t chunk[CHUNK_SIZE];
    bool have_file = false, writable = false, refused = false;
    uint32_t session   = 0;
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
            if (have_file && wanted && log_file.length > 0)
            { // LOG-10: false launch, use the same file again
                writable = storage_log_restart(&log_file) == ESP_OK;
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
            writable = append(chunk, FLOG_HEADER_SIZE);
        }
        size_t got = 0;
        if (waiting >= PAGE_SIZE || closing || esp_timer_get_time() - last_write > FLUSH_US)
        {
            taskENTER_CRITICAL(&lock);
            got = flog_ring_get(&ring, session, chunk, CHUNK_SIZE);
            taskEXIT_CRITICAL(&lock);
            last_write = esp_timer_get_time();
            if (got > 0 && writable)
            {
                writable = append(chunk, got);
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
                recorder_note("%s %s", target, ok ? "complete" : "not closed");
                number = next_number();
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
