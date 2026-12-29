// The number of the next flight, from the real flight_recorder.c. The folder and the kept number are files.
// Arguments: folder, file with the kept number (B48). Prints the number
#include <stdio.h>
#include <stdlib.h>
static const char *folder;
#define STORAGE_BASE_PATH "/storage"
#include <dirent.h>
#include "stub.h"
const char *esp_err_to_name(esp_err_t e);
// Only declared: next_number() does not use them
int uxQueueMessagesWaiting(QueueHandle_t q);
int xQueuePeek(QueueHandle_t q, void *item, TickType_t wait);
esp_err_t storage_delete_file(const char *name);
static const char *real_path(const char *path)
{
    static char out[512];
    snprintf(out, sizeof(out), "%s%s", folder, path + sizeof(STORAGE_BASE_PATH) - 1);
    return out;
}
#define opendir(p)  opendir(real_path(p))
#define fopen(p, m) fopen(real_path(p), m)
#include "flight_recorder.c"
#undef fopen
static const char *kept_path;
esp_err_t nvs_open(const char *name, int mode, nvs_handle_t *h)
{
    return ESP_OK;
}
esp_err_t nvs_get_i32(nvs_handle_t h, const char *key, int32_t *value)
{
    FILE *f = fopen(kept_path, "r");
    if (f == NULL)
        return ESP_FAIL;
    int n = fscanf(f, "%d", value);
    fclose(f);
    return n == 1 ? ESP_OK : ESP_FAIL;
}
esp_err_t nvs_set_i32(nvs_handle_t h, const char *key, int32_t value)
{
    FILE *f = fopen(kept_path, "w");
    fprintf(f, "%d", value);
    fclose(f);
    return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t h)
{
    return ESP_OK;
}
void nvs_close(nvs_handle_t h) {}
const char *esp_err_to_name(esp_err_t e)
{
    return "error";
}
void hw_log(const char *tag, const char *format, ...) {}
int main(int n, char **v)
{
    folder    = v[1];
    kept_path = v[2];
    printf("%d", next_number());
    return 0;
}
