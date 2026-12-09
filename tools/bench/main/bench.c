// Bench measurements for FSD open points O7 (flash), O9 (IMU axes), O10 (barometer noise) and O11 (gyro drift).
// Only adds and removes its own file bench.tmp on the external flash. The pyro outputs stay locked.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "systemio.h"
#include "bean_context.h"
#include "bean_storage.h"
#include "bean_imu.h"
#include "bean_altimeter.h"

#define FILE_PATH  STORAGE_BASE_PATH "/bench.tmp"
#define CHUNK      4096
#define MAX_CHUNKS 160

static char report[1600];
static int report_len;
static uint8_t chunk[CHUNK];

#define REPORT(...) report_len += snprintf(report + report_len, sizeof(report) - (size_t)report_len, __VA_ARGS__)

typedef struct
{
    double sum, sum2;
    int n;
} stat_t;

static void add(stat_t *s, double x)
{
    s->sum += x;
    s->sum2 += x * x;
    s->n++;
}

static double mean(const stat_t *s)
{
    return s->n ? s->sum / s->n : 0;
}

static double deviation(const stat_t *s)
{
    double m = mean(s);
    return s->n ? sqrt(fmax(0, s->sum2 / s->n - m * m)) : 0;
}

// Writes as fast as possible, with an fsync every sync_every chunks
static void flash_run(const char *name, int chunks, int sync_every, bool check)
{
    FILE *f = fopen(FILE_PATH, "wb");
    if (f == NULL)
    {
        REPORT("FLASH %s open failed\n", name);
        return;
    }
    setvbuf(f, NULL, _IONBF, 0);
    int64_t start = esp_timer_get_time(), worst_write = 0, worst_sync = 0;
    int written = 0, slow = 0;
    for (int i = 0; i < chunks; i++)
    {
        for (int k = 0; k < CHUNK; k++)
        {
            chunk[k] = (uint8_t)(k * 7 + i * 13);
        }
        int64_t t0 = esp_timer_get_time();
        if (fwrite(chunk, 1, CHUNK, f) != CHUNK)
        {
            break;
        }
        int64_t t1 = esp_timer_get_time();
        if ((i + 1) % sync_every == 0)
        {
            fsync(fileno(f));
        }
        int64_t t2  = esp_timer_get_time();
        worst_write = t1 - t0 > worst_write ? t1 - t0 : worst_write;
        worst_sync  = t2 - t1 > worst_sync ? t2 - t1 : worst_sync;
        slow += t2 - t0 > 500000;
        written++;
        vTaskDelay(1);
    }
    fclose(f);
    double s = (double)(esp_timer_get_time() - start) * 1e-6;
    int bad  = 0;
    f        = check ? fopen(FILE_PATH, "rb") : NULL;
    for (int i = 0; f != NULL && i < written; i++)
    {
        bad += fread(chunk, 1, CHUNK, f) != CHUNK;
        for (int k = 0; k < CHUNK; k++)
        {
            bad += chunk[k] != (uint8_t)(k * 7 + i * 13);
        }
    }
    if (f != NULL)
    {
        fclose(f);
    }
    REPORT("FLASH %s: %d of %d kB in %.1f s = %.1f kB/s, worst write %lld ms, worst sync %lld ms, over 0.5 s: %d, bad "
           "bytes %d\n",
           name,
           written * 4,
           chunks * 4,
           s,
           written * 4 / s,
           worst_write / 1000,
           worst_sync / 1000,
           slow,
           bad);
    unlink(FILE_PATH);
}

static void sensor_timing(void)
{
    stat_t accel = { 0 }, gyro = { 0 }, baro = { 0 };
    for (int i = 0; i < 200; i++)
    {
        int64_t t0 = esp_timer_get_time();
        bean_imu_update_accel();
        int64_t t1 = esp_timer_get_time();
        bean_imu_update_gyro();
        int64_t t2 = esp_timer_get_time();
        bean_altimeter_update();
        int64_t t3 = esp_timer_get_time();
        add(&accel, (double)(t1 - t0));
        add(&gyro, (double)(t2 - t1));
        add(&baro, (double)(t3 - t2));
        vTaskDelay(1);
    }
    double busy = (400 * (mean(&accel) + mean(&gyro)) + 100 * mean(&baro)) / 1e4;
    REPORT("I2C accel %.0f us, gyro %.0f us, baro %.0f us -> bus load at 400/100 Hz: %.0f %%\n",
           mean(&accel),
           mean(&gyro),
           mean(&baro),
           busy);
}

void app_main(void)
{
    ESP_ERROR_CHECK(io_lock_pyros());
    bean_context_t *ctx = NULL;
    bool storage        = bean_context_init(&ctx) == ESP_OK && io_init() == ESP_OK && bean_storage_init(ctx) == ESP_OK;
    bool altimeter      = bean_altimeter_init() == ESP_OK;
    bool imu            = bean_imu_init() == ESP_OK;
    REPORT("INIT storage %d, barometer %d, imu %d\n", storage, altimeter, imu);
    if (storage)
    {
        uint64_t total = 0, available = 0;
        esp_vfs_fat_info(STORAGE_BASE_PATH, &total, &available);
        int chunks = (int)(available / CHUNK) - 4;
        chunks     = chunks > MAX_CHUNKS ? MAX_CHUNKS : chunks;
        REPORT("FLASH total %llu kB, free %llu kB\n", total / 1024, available / 1024);
        flash_run("sync per 8 kB", chunks, 2, true);
        flash_run("sync per 4 kB", chunks, 1, true);
        flash_run("no sync", chunks, 1 << 20, false);
    }
    if (imu && altimeter)
    {
        sensor_timing();
    }
    REPORT("READY\n");

    for (int round = 0;; round++)
    {
        stat_t s[8] = { 0 };
        for (int i = 0; i < 200 && imu && altimeter; i++)
        { // 100 Hz for 2 s
            bool ok = bean_imu_update_accel() == ESP_OK && bean_imu_update_gyro() == ESP_OK &&
                      bean_altimeter_update() == ESP_OK;
            const double v[8] = { get_x_accel_data(),
                                  get_y_accel_data(),
                                  get_z_accel_data(),
                                  get_x_gyro_data(),
                                  get_y_gyro_data(),
                                  get_z_gyro_data(),
                                  bean_altimeter_get_pressure(),
                                  bean_altimeter_get_temperature() };
            for (int k = 0; k < 8 && ok; k++)
            {
                add(&s[k], v[k]);
            }
            vTaskDelay(1);
        }
        if (round % 5 == 0)
        { // The report is repeated, so the port can be opened at any time
            printf("\n--- REPORT\n%s--- END\n", report);
        }
        printf(
          "S t=%.1f n=%d a=%.3f,%.3f,%.3f sa=%.3f,%.3f,%.3f g=%.4f,%.4f,%.4f sg=%.4f,%.4f,%.4f p=%.2f sp=%.2f T=%.2f\n",
          esp_timer_get_time() * 1e-6,
          s[0].n,
          mean(&s[0]),
          mean(&s[1]),
          mean(&s[2]),
          deviation(&s[0]),
          deviation(&s[1]),
          deviation(&s[2]),
          mean(&s[3]),
          mean(&s[4]),
          mean(&s[5]),
          deviation(&s[3]),
          deviation(&s[4]),
          deviation(&s[5]),
          mean(&s[6]),
          deviation(&s[6]),
          mean(&s[7]));
        fflush(stdout);
        vTaskDelay(1);
    }
}
