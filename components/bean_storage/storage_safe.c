#include "storage_safe.h"
#include <stdio.h>
#include <string.h>
#include "bean_storage.h"
#include "diskio_impl.h"
#include "diskio_wl.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "ff.h"
#include "safe_sector.h"
#include "storage_log.h"

static const char TAG[] = "STORAGE_SAFE";

static wl_handle_t handle = WL_INVALID_HANDLE;
static const esp_partition_t *journal;
static safe_sector_t safe;
static bool safe_ok; // the journal works
static bool started; // the file system is mounted and its writes go through the journal
static FATFS *fat;
static uint32_t first_data; // sector after the file list. A copy: esp_tinyusb can free the FATFS object on an eject
static char drive[3];

static bool journal_read(size_t address, void *data, size_t length)
{
    return esp_partition_read(journal, address, data, length) == ESP_OK;
}

static bool journal_erase(size_t address)
{
    return esp_partition_erase_range(journal, address, SAFE_SECTOR_SIZE) == ESP_OK;
}

static bool journal_write(size_t address, const void *data, size_t length)
{
    return esp_partition_write(journal, address, data, length) == ESP_OK;
}

static bool target_read(uint32_t sector, void *data)
{
    return wl_read(handle, sector * SAFE_SECTOR_SIZE, data, SAFE_SECTOR_SIZE) == ESP_OK;
}

static bool target_rewrite(uint32_t sector, const void *data)
{
    return wl_erase_range(handle, sector * SAFE_SECTOR_SIZE, SAFE_SECTOR_SIZE) == ESP_OK &&
           wl_write(handle, sector * SAFE_SECTOR_SIZE, data, SAFE_SECTOR_SIZE) == ESP_OK;
}

static DSTATUS disk_ok(BYTE pdrv)
{
    return 0;
}

static DRESULT disk_read_sectors(BYTE pdrv, BYTE *data, DWORD sector, UINT count)
{
    return wl_read(handle, sector * SAFE_SECTOR_SIZE, data, count * SAFE_SECTOR_SIZE) == ESP_OK ? RES_OK : RES_ERROR;
}

bool storage_safe_write(uint32_t sector, const void *content, size_t count)
{
    const uint8_t *data = content;
    for (size_t i = 0; i < count; i++, data += SAFE_SECTOR_SIZE)
    {
        // Everything before first_data is the allocation table and the file list
        bool listing = safe_ok && (first_data == 0 || sector + i < first_data);
        if (!(listing ? safe_sector_write(&safe, sector + i, data) : target_rewrite(sector + i, data)))
        {
            return false;
        }
    }
    return true;
}

static DRESULT disk_write_sectors(BYTE pdrv, const BYTE *data, DWORD sector, UINT count)
{
    return storage_safe_write(sector, data, count) ? RES_OK : RES_ERROR;
}

static DRESULT disk_control(BYTE pdrv, BYTE command, void *data)
{
    switch (command)
    {
    case CTRL_SYNC:
        return RES_OK;
    case GET_SECTOR_COUNT:
        *(DWORD *)data = wl_size(handle) / SAFE_SECTOR_SIZE;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)data = SAFE_SECTOR_SIZE;
        return RES_OK;
    default:
        return RES_ERROR;
    }
}

void storage_safe_repair(wl_handle_t wl, bool blank)
{
    static const safe_sector_io_t io_template = { journal_read, journal_erase,  journal_write,
                                                  target_read,  target_rewrite, 0 };
    static safe_sector_io_t io;

    handle  = wl;
    safe_ok = false;
    journal = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "journal");
    if (journal != NULL && wl_sector_size(wl) == SAFE_SECTOR_SIZE && (!blank || journal_erase(0)))
    {
        io                 = io_template;
        io.journal_sectors = journal->size / SAFE_SECTOR_SIZE;
        safe_ok            = safe_sector_start(&safe, &io);
    }
    if (!safe_ok)
    {
        ESP_LOGE(TAG, "No journal: a power loss while files change can damage the file list");
    }
}

esp_err_t storage_safe_start(wl_handle_t wl)
{
    static const ff_diskio_impl_t disk = { disk_ok, disk_ok, disk_read_sectors, disk_write_sectors, disk_control };

    ESP_RETURN_ON_FALSE(wl_sector_size(wl) == SAFE_SECTOR_SIZE, ESP_ERR_INVALID_SIZE, TAG, "sector size");
    handle    = wl;
    BYTE pdrv = ff_diskio_get_pdrv_wl(wl);
    ESP_RETURN_ON_FALSE(pdrv != 0xFF, ESP_ERR_INVALID_STATE, TAG, "not mounted");
    snprintf(drive, sizeof(drive), "%c:", '0' + pdrv);

    ff_diskio_register(pdrv, &disk);
    DWORD clusters;
    ESP_RETURN_ON_FALSE(f_getfree(drive, &clusters, &fat) == FR_OK, ESP_FAIL, TAG, "file system not readable");
    first_data = (uint32_t)fat->database;
    started    = true;
    return ESP_OK;
}

bool storage_safe_journal_ok(void)
{
    return safe_ok && started;
}

/* ---------- log files ---------- */

#define LOG_TRIES       3 // for each write or erase
#define LOG_BAD_SECTORS 3 // one after the other, then the data is given up

static void full_name(char *out, size_t size, const char *name)
{
    snprintf(out, size, "%s/%s", drive, name);
}

static esp_err_t find_sectors(storage_log_t *log, size_t *size)
{
    char path[32];
    FIL *file = malloc(sizeof(FIL));
    ESP_RETURN_ON_FALSE(file != NULL, ESP_ERR_NO_MEM, TAG, "memory");
    full_name(path, sizeof(path), log->name);
    log->count = 0;
    FRESULT r  = f_open(file, path, FA_READ);
    if (r == FR_OK)
    {
        *size = f_size(file);
        while (log->count < STORAGE_LOG_MAX_SECTORS && log->count * STORAGE_LOG_SECTOR + 1 < *size)
        {
            // Not on the edge, so sect is this sector. The chain can be shorter than the size when the power went
            // off while the file was being cut: use what is there
            if (f_lseek(file, log->count * STORAGE_LOG_SECTOR + 1) != FR_OK || file->sect < first_data ||
                file->sect >= wl_size(handle) / STORAGE_LOG_SECTOR)
            {
                break;
            }
            log->sectors[log->count++] = (uint16_t)file->sect;
        }
        f_close(file);
    }
    free(file);
    return r == FR_OK ? ESP_OK : ESP_FAIL;
}

static esp_err_t erase(const storage_log_t *log, size_t index)
{
    esp_err_t err = ESP_OK;
    for (int tries = 0; index < log->count && tries < LOG_TRIES; tries++)
    {
        err = wl_erase_range(handle, log->sectors[index] * STORAGE_LOG_SECTOR, STORAGE_LOG_SECTOR);
        if (err == ESP_OK)
        {
            break;
        }
    }
    return err;
}

esp_err_t storage_log_restart(storage_log_t *log)
{
    log->length   = 0;
    log->dirty    = false;
    log->skipped  = 0;
    esp_err_t err = erase(log, 0);
    return err != ESP_OK ? err : erase(log, 1);
}

esp_err_t storage_log_create(storage_log_t *log, const char *name, size_t max_bytes)
{
    char path[32];
    strlcpy(log->name, name, sizeof(log->name));
    full_name(path, sizeof(path), name);
    size_t limit = (size_t)STORAGE_LOG_MAX_SECTORS * STORAGE_LOG_SECTOR;
    size_t size  = (max_bytes < limit ? max_bytes : limit) / STORAGE_LOG_SECTOR * STORAGE_LOG_SECTOR;
    FIL *file    = malloc(sizeof(FIL));
    void *blank  = malloc(STORAGE_LOG_SECTOR);
    if (file == NULL || blank == NULL)
    {
        free(file);
        free(blank);
        return ESP_ERR_NO_MEM;
    }
    FRESULT r = f_open(file, path, FA_WRITE | FA_CREATE_NEW); // LOG-06: never over an existing file
    if (r == FR_OK)
    {
        // First one blank sector, so the file list points to the space before the rest is reserved. Otherwise a
        // power loss in between would keep that space occupied without a file
        UINT written;
        memset(blank, 0xFF, STORAGE_LOG_SECTOR);
        r = f_write(file, blank, STORAGE_LOG_SECTOR, &written);
        r = r == FR_OK ? f_sync(file) : r;
        r = r == FR_OK ? f_lseek(file, size) : r; // reserves the space without writing it
        if (r == FR_OK && f_tell(file) != size)
        {
            r = FR_DENIED;
        }
        FRESULT closed = f_close(file);
        r              = r == FR_OK ? closed : r;
        if (r != FR_OK)
        {
            f_unlink(path);
        }
    }
    free(file);
    free(blank);
    ESP_RETURN_ON_FALSE(r == FR_OK, ESP_FAIL, TAG, "cannot reserve %s (%d)", name, r);
    ESP_RETURN_ON_ERROR(find_sectors(log, &size), TAG, "sectors of %s", name);
    ESP_RETURN_ON_FALSE(log->count >= 2, ESP_FAIL, TAG, "%s too short", name);
    return storage_log_restart(log);
}

esp_err_t storage_log_read(const storage_log_t *log, size_t offset, void *data, size_t length)
{
    size_t index = offset / STORAGE_LOG_SECTOR, at = offset % STORAGE_LOG_SECTOR;
    ESP_RETURN_ON_FALSE(index < log->count && at + length <= STORAGE_LOG_SECTOR, ESP_ERR_INVALID_ARG, TAG, "range");
    return wl_read(handle, log->sectors[index] * STORAGE_LOG_SECTOR + at, data, length);
}

esp_err_t storage_log_open(storage_log_t *log, const char *name)
{
    uint8_t part[64];
    size_t size;
    log->dirty   = false;
    log->skipped = 0;
    strlcpy(log->name, name, sizeof(log->name));
    ESP_RETURN_ON_ERROR(find_sectors(log, &size), TAG, "sectors of %s", name);
    // The sector after the current one is always erased first, so the first one with a blank start is the end.
    // What follows can be old data of a deleted file
    size_t used = 0;
    for (; used < log->count; used++)
    {
        ESP_RETURN_ON_ERROR(storage_log_read(log, used * STORAGE_LOG_SECTOR, part, sizeof(part)), TAG, "read");
        size_t i = 0;
        while (i < sizeof(part) && part[i] == 0xFF)
        {
            i++;
        }
        if (i == sizeof(part))
        {
            break;
        }
    }
    log->length = used * STORAGE_LOG_SECTOR;
    size_t stop = used > 0 ? (used - 1) * STORAGE_LOG_SECTOR : 0;
    while (log->length > stop)
    {
        ESP_RETURN_ON_ERROR(storage_log_read(log, log->length - sizeof(part), part, sizeof(part)), TAG, "read");
        for (size_t i = sizeof(part); i > 0; i--, log->length--)
        {
            if (part[i - 1] != 0xFF)
            {
                log->length = log->length < size ? log->length : size; // already cut
                return ESP_OK;
            }
        }
    }
    return ESP_OK;
}

// Go on in the next sector. Zeros need no erase: they wipe what an older flight left here, and show storage_log_open
// that the log continues after this sector
static void skip_sector(storage_log_t *log)
{
    static const uint8_t zeros[256];
    size_t index = log->length / STORAGE_LOG_SECTOR;
    for (size_t at = log->length % STORAGE_LOG_SECTOR; at < STORAGE_LOG_SECTOR;)
    {
        size_t n = sizeof(zeros) - at % sizeof(zeros);
        wl_write(handle, log->sectors[index] * STORAGE_LOG_SECTOR + at, zeros, n);
        at += n;
    }
    log->length = (index + 1) * STORAGE_LOG_SECTOR;
    log->skipped++;
}

esp_err_t storage_log_append(storage_log_t *log, const void *data, size_t length)
{
    const uint8_t *p = data;
    int bad          = 0;
    while (length > 0)
    {
        size_t index = log->length / STORAGE_LOG_SECTOR, at = log->length % STORAGE_LOG_SECTOR;
        if (index >= log->count)
        {
            return ESP_ERR_NO_MEM;
        }
        if (at == 0 && index > 0)
        {
            bool here  = log->dirty; // the erase of this sector failed when the previous one was started
            log->dirty = erase(log, index + 1) != ESP_OK;
            if (here && erase(log, index) != ESP_OK)
            {
                skip_sector(log);
                ESP_RETURN_ON_FALSE(++bad < LOG_BAD_SECTORS, ESP_FAIL, TAG, "erase");
                continue;
            }
        }
        size_t n      = STORAGE_LOG_SECTOR - at < length ? STORAGE_LOG_SECTOR - at : length;
        esp_err_t err = ESP_FAIL;
        for (int tries = 0; tries < LOG_TRIES && err != ESP_OK; tries++)
        { // writing the same bytes once more over a partial write is allowed
            err = wl_write(handle, log->sectors[index] * STORAGE_LOG_SECTOR + at, p, n);
        }
        if (err != ESP_OK)
        {
            if (log->length == 0)
            { // the header must be at the start of the file
                return err;
            }
            skip_sector(log);
            ESP_RETURN_ON_FALSE(++bad < LOG_BAD_SECTORS, err, TAG, "write");
            continue;
        }
        log->length += n;
        p += n;
        length -= n;
    }
    return ESP_OK;
}

esp_err_t storage_log_close(storage_log_t *log, const char *final_name)
{
    char path[32], target[32];
    full_name(path, sizeof(path), log->name);
    full_name(target, sizeof(target), final_name);
    FIL *file = malloc(sizeof(FIL));
    ESP_RETURN_ON_FALSE(file != NULL, ESP_ERR_NO_MEM, TAG, "memory");
    FRESULT r = f_open(file, path, FA_READ | FA_WRITE | FA_OPEN_EXISTING);
    if (r == FR_OK)
    {
        r              = f_lseek(file, log->length);
        r              = r == FR_OK ? f_truncate(file) : r;
        FRESULT closed = f_close(file);
        r              = r == FR_OK ? closed : r;
    }
    free(file);
    r = r == FR_OK ? f_rename(path, target) : r;
    ESP_RETURN_ON_FALSE(r == FR_OK, ESP_FAIL, TAG, "cannot close %s (%d)", log->name, r);
    return ESP_OK;
}

esp_err_t storage_delete_file(const char *filename)
{
    // Deleting first removes the name and then frees the space. A power loss in between would lose that space, so
    // make the file small first
    char path[300];
    full_name(path, sizeof(path), filename);
    FIL *file = malloc(sizeof(FIL));
    if (file != NULL && f_open(file, path, FA_READ | FA_WRITE | FA_OPEN_EXISTING) == FR_OK)
    {
        if (f_size(file) > STORAGE_LOG_SECTOR && f_lseek(file, STORAGE_LOG_SECTOR) == FR_OK)
        {
            f_truncate(file);
        }
        f_close(file);
    }
    free(file);
    return f_unlink(path) == FR_OK ? ESP_OK : ESP_FAIL;
}
