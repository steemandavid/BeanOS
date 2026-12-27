#include "bean_storage.h"
#include "bean_context.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/unistd.h>
#include "esp_check.h"
#include "esp_flash.h"
#include "esp_flash_spi_init.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_vfs_fat.h"
#include "bean_storage_usb.h"
#include "config_file.h"
#include "storage_safe.h"

#define HOST_ID      SPI2_HOST //SPI3_HOST
#define SPI_DMA_CHAN SPI_DMA_CH_AUTO

static esp_flash_t *flash;
const char *partition_label = "storage";

static const char *TAG         = "BEAN_STORAGE";
const char *base_path          = STORAGE_BASE_PATH;
static wl_handle_t s_wl_handle = WL_INVALID_HANDLE;

static bool mounted = false;

extern const char conf_help_start[] asm("_binary_conf_help_txt_start");
extern const char conf_help_end[] asm("_binary_conf_help_txt_end");

static void write_config_help(void);
static void load_config(void);

static esp_flash_t *init_ext_flash(void)
{
    const spi_bus_config_t bus_config = {
        .mosi_io_num   = PIN_FLASH_MOSI,
        .miso_io_num   = PIN_FLASH_MISO,
        .sclk_io_num   = PIN_FLASH_CLK,
        .quadhd_io_num = -1,
        .quadwp_io_num = -1,
    };

    const esp_flash_spi_device_config_t device_config = {
        .host_id   = HOST_ID,
        .cs_id     = 0,
        .cs_io_num = PIN_FLASH_CS,
        .io_mode   = SPI_FLASH_DIO,
        .freq_mhz  = 40,
    };

    ESP_LOGI(TAG, "Initializing external SPI Flash");
    ESP_LOGI(TAG, "Pin assignments:");
    ESP_LOGI(TAG,
             "MOSI: %2d   MISO: %2d   SCLK: %2d   CS: %2d",
             bus_config.mosi_io_num,
             bus_config.miso_io_num,
             bus_config.sclk_io_num,
             device_config.cs_io_num);

    // Initialize the SPI bus
    ESP_LOGI(TAG, "DMA CHANNEL: %d", SPI_DMA_CHAN);
    ESP_RETURN_ON_FALSE(spi_bus_initialize(HOST_ID, &bus_config, SPI_DMA_CHAN) == ESP_OK, NULL, TAG, "SPI bus failed");

    // Add device to the SPI bus
    esp_flash_t *ext_flash;
    ESP_RETURN_ON_FALSE(
      spi_bus_add_flash_device(&ext_flash, &device_config) == ESP_OK, NULL, TAG, "Flash device failed");

    // Probe the Flash chip and initialize it
    esp_err_t err = esp_flash_init(ext_flash);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize external Flash: %s (0x%x)", esp_err_to_name(err), err);
        return NULL;
    }

    // Print out the ID and size
    uint32_t id         = 0;
    uint32_t flash_size = 0;
    ESP_RETURN_ON_FALSE(esp_flash_read_id(ext_flash, &id) == ESP_OK &&
                          esp_flash_get_size(ext_flash, &flash_size) == ESP_OK,
                        NULL,
                        TAG,
                        "Flash size unknown");
    ESP_LOGI(TAG, "Initialized external Flash, size=%" PRIu32 " KB, ID=0x%" PRIx32, flash_size / 1024, id);

    return ext_flash;
}

static const esp_partition_t *add_partition(esp_flash_t *ext_flash, const char *partition_label)
{
    uint32_t flash_size = 0;
    ESP_RETURN_ON_FALSE(esp_flash_get_size(ext_flash, &flash_size) == ESP_OK, NULL, TAG, "Flash size unknown");

    ESP_LOGI(TAG,
             "Adding external Flash as a partition, label=\"%s\", size=%" PRIu32 " KB",
             partition_label,
             flash_size / 1024);
    const esp_partition_t *fat_partition;
    const size_t offset = 0;
    ESP_RETURN_ON_FALSE(esp_partition_register_external(ext_flash,
                                                        offset,
                                                        flash_size,
                                                        partition_label,
                                                        ESP_PARTITION_TYPE_DATA,
                                                        ESP_PARTITION_SUBTYPE_DATA_FAT,
                                                        &fat_partition) == ESP_OK,
                        NULL,
                        TAG,
                        "Partition failed");
    return fat_partition;
}

static bool is_blank(const esp_partition_t *partition)
{
    uint32_t words[64];
    for (size_t offset = 0; offset < 64 * 1024; offset += sizeof(words))
    {
        if (esp_partition_read(partition, offset, words, sizeof(words)) != ESP_OK)
        {
            return false;
        }
        for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); i++)
        {
            if (words[i] != 0xFFFFFFFF)
            {
                return false;
            }
        }
    }
    return true;
}

static bool mount_fatfs(const esp_partition_t *partition)
{
    if (partition == NULL)
    {
        return false;
    }
    // Only a chip that was never used is formatted. A damaged file system may still hold flights (LOG-06)
    const bool blank = is_blank(partition);
    // LOG-05: first complete a write that a power loss interrupted. If that was the first sector, the file system
    // cannot be mounted without it
    if (wl_mount(partition, &s_wl_handle) == ESP_OK)
    {
        storage_safe_repair(s_wl_handle, blank);
        wl_unmount(s_wl_handle);
    }
    s_wl_handle                                   = WL_INVALID_HANDLE;
    const esp_vfs_fat_mount_config_t mount_config = { .max_files              = 6,
                                                      .format_if_mount_failed = blank,
                                                      .allocation_unit_size   = CONFIG_WL_SECTOR_SIZE };
    esp_err_t err = esp_vfs_fat_spiflash_mount_rw_wl(base_path, partition->label, &mount_config, &s_wl_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to mount FATFS (%s). Repair or format it on a PC over USB", esp_err_to_name(err));
        if (wl_mount(partition, &s_wl_handle) != ESP_OK)
        {
            s_wl_handle = WL_INVALID_HANDLE;
        }
        return false;
    }
    return true;
}

esp_err_t bean_storage_init(bean_context_t *ctx)
{
    // Set up SPI bus and initialize the external SPI Flash chip
    flash = init_ext_flash();
    if (flash == NULL)
    {
        ESP_LOGE(TAG, "Failed to initialize external Flash");
        return ESP_FAIL;
    }
    if (!mount_fatfs(add_partition(flash, partition_label)))
    {
        return ESP_FAIL;
    }
    if (storage_safe_start(s_wl_handle) != ESP_OK)
    {
        return ESP_FAIL;
    }
    mounted = true;

    load_config();
    if (!bean_storage_journal_ok())
    {
        config_store_add_warning("no journal: a power loss while files change can damage the file list. Flash the "
                                 "firmware again with its partition table");
    }
    return ESP_OK;
}

bool bean_storage_ok(void)
{
    return mounted;
}

bool bean_storage_journal_ok(void)
{
    return mounted && storage_safe_journal_ok();
}

uint32_t bean_storage_free_kb(void)
{
    uint64_t total = 0, available = 0;
    if (!mounted || esp_vfs_fat_info(base_path, &total, &available) != ESP_OK)
    {
        return 0;
    }
    return (uint32_t)(available / 1024);
}

esp_err_t storage_iterate_files(storage_file_cb_t cb, void *arg)
{
    DIR *dir = opendir(base_path);
    if (dir == NULL)
    {
        ESP_LOGE(TAG, "Failed to open directory");
        return ESP_FAIL;
    }

    struct dirent *pDirent;
    struct stat st;
    char full_path[strlen(base_path) + sizeof(pDirent->d_name) + 2];
    while ((pDirent = readdir(dir)) != NULL)
    {
        if (pDirent->d_type != DT_REG)
            continue;
        snprintf(full_path, sizeof(full_path), "%s/%s", base_path, pDirent->d_name);
        size_t size = (stat(full_path, &st) == 0) ? st.st_size : 0;
        cb(pDirent->d_name, size, arg);
    }
    closedir(dir);
    return ESP_OK;
}

static bool settings_changed, settings_damaged; // the file differs from what is in use

// Only reads, see bean_storage_keep_settings()
static void load_config(void)
{
    cJSON *stored               = NULL;
    bool marked                 = config_file_needs_review(base_path); // by an earlier start
    config_file_result_t result = config_file_load(base_path, &stored);
    settings_changed            = true;
    settings_damaged            = result == CONFIG_FILE_DAMAGED;
    if (result == CONFIG_FILE_OK)
    {
        settings_changed = config_store_load(stored);
        cJSON_Delete(stored);
    }
    else if (result == CONFIG_FILE_DAMAGED)
    {
        config_store_set_needs_review();
        config_store_add_warning("conf.json was not readable and is kept as conf.bad, using the defaults");
    }
    if (!config_store_needs_review() && marked)
    {
        config_store_set_needs_review();
        config_store_add_warning("the settings were repaired earlier: check them and save them on the web page");
    }
}

void bean_storage_keep_settings(void)
{
    if (!mounted)
    {
        return;
    }
    bool save = settings_changed;
    if (settings_damaged)
    {
        save = config_file_set_aside(base_path);
    }
    else if (config_store_needs_review())
    { // CFG-03. Without the mark the bad file must stay, so the next start finds the fault again
        save = config_file_set_review(base_path) && save;
    }
    if (save && !config_file_save(base_path, config_store_get()))
    { // the settings are in use all the same
        ESP_LOGE(TAG, "Failed to write the configuration");
    }
    settings_changed = settings_damaged = false;
    write_config_help();
}

static void write_config_help(void)
{
    const char *path    = STORAGE_BASE_PATH "/conf_help.txt";
    const size_t length = (size_t)(conf_help_end - conf_help_start);
    struct stat st;
    if (stat(path, &st) == 0 && st.st_size == (off_t)length)
    {
        return;
    }
    FILE *f = fopen(path, "wb");
    if (f != NULL)
    {
        fwrite(conf_help_start, 1, length, f);
        fclose(f);
    }
}

esp_err_t storage_save_config(const cJSON *config)
{
    if (!mounted || !config_file_save(base_path, config))
    {
        return ESP_FAIL;
    }
    config_file_clear_review(base_path); // CFG-03: the user has checked them
    return ESP_OK;
}

cJSON *storage_previous_config(void)
{
    return mounted ? config_file_previous(base_path) : NULL;
}

esp_err_t storage_enable_usb_msc(void)
{
    if (s_wl_handle == WL_INVALID_HANDLE)
    {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "Enabling USB MSC");
    return bean_storage_usb_init(s_wl_handle);
}
