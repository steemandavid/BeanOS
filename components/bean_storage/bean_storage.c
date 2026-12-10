#include "bean_storage.h"
#include "bean_context.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/unistd.h>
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
static esp_err_t load_config(void);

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
    ESP_ERROR_CHECK(spi_bus_initialize(HOST_ID, &bus_config, SPI_DMA_CHAN));

    // Add device to the SPI bus
    esp_flash_t *ext_flash;
    ESP_ERROR_CHECK(spi_bus_add_flash_device(&ext_flash, &device_config));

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
    ESP_ERROR_CHECK(esp_flash_read_id(ext_flash, &id));
    ESP_ERROR_CHECK(esp_flash_get_size(ext_flash, &flash_size));
    ESP_LOGI(TAG, "Initialized external Flash, size=%" PRIu32 " KB, ID=0x%" PRIx32, flash_size / 1024, id);

    return ext_flash;
}

static const esp_partition_t *add_partition(esp_flash_t *ext_flash, const char *partition_label)
{
    uint32_t flash_size = 0;
    ESP_ERROR_CHECK(esp_flash_get_size(ext_flash, &flash_size));

    ESP_LOGI(TAG,
             "Adding external Flash as a partition, label=\"%s\", size=%" PRIu32 " KB",
             partition_label,
             flash_size / 1024);
    const esp_partition_t *fat_partition;
    const size_t offset = 0;
    ESP_ERROR_CHECK(esp_partition_register_external(ext_flash,
                                                    offset,
                                                    flash_size,
                                                    partition_label,
                                                    ESP_PARTITION_TYPE_DATA,
                                                    ESP_PARTITION_SUBTYPE_DATA_FAT,
                                                    &fat_partition));

    // Erase space of partition on the external flash chip
    //ESP_LOGI(TAG, "Erasing partition range, offset=%u size=%" PRIu32 " KB", offset, ext_flash->size / 1024);
    //ESP_ERROR_CHECK(esp_partition_erase_range(fat_partition, offset, ext_flash->size));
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
    // Only a chip that was never used is formatted. A damaged file system may still hold flights (LOG-06)
    const esp_vfs_fat_mount_config_t mount_config = { .max_files              = 6,
                                                      .format_if_mount_failed = is_blank(partition),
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

    if (load_config() != ESP_OK)
    { // the defaults are in use, so the device still works
        ESP_LOGE(TAG, "Failed to write the configuration");
    }
    write_config_help();
    return ESP_OK;
}

bool bean_storage_ok(void)
{
    return mounted;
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

esp_err_t storage_write_file(char *filename, const char *data)
{
    char *abs_filename = malloc(strlen(base_path) + strlen(filename) + 2);
    strcpy(abs_filename, base_path);
    strcat(abs_filename, "/");
    strcat(abs_filename, filename);
    FILE *f = fopen(abs_filename, "wb");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open file for writing");
        free(abs_filename);
        return ESP_FAIL;
    }
    fprintf(f, "%s", data);
    fclose(f);
    free(abs_filename);
    return ESP_OK;
}

esp_err_t storage_append_file(char *filename, const char *data)
{
    char *abs_filename = malloc(strlen(base_path) + strlen(filename) + 2);
    strcpy(abs_filename, base_path);
    strcat(abs_filename, "/");
    strcat(abs_filename, filename);
    FILE *f = fopen(abs_filename, "a");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open file for writing (append))");
        free(abs_filename);
        return ESP_FAIL;
    }
    fprintf(f, "%s", data);
    fclose(f);
    free(abs_filename);
    return ESP_OK;
}

esp_err_t storage_list_files()
{
    DIR *dir;
    struct dirent *pDirent;
    dir = opendir(base_path);
    if (dir == NULL)
    {
        ESP_LOGE(TAG, "Failed to open directory");
        return ESP_FAIL;
    }

    while ((pDirent = readdir(dir)) != NULL)
    {
        ESP_LOGI(TAG, "File: %s", pDirent->d_name);
    }
    closedir(dir);
    return ESP_OK;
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

esp_err_t storage_read_file(char *filename)
{
    char *abs_filename = malloc(strlen(base_path) + strlen(filename) + 2);
    strcpy(abs_filename, base_path);
    strcat(abs_filename, "/");
    strcat(abs_filename, filename);
    FILE *f = fopen(abs_filename, "rb");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open file for reading");
        free(abs_filename);
        return ESP_FAIL;
    }
    char data[64];
    while (fgets(data, 64, f) != NULL)
    {
        printf("%s", data);
    }
    fclose(f);
    free(abs_filename);
    return ESP_OK;
}

// The defaults stay in use when this fails
static esp_err_t load_config(void)
{
    cJSON *stored               = NULL;
    config_file_result_t result = config_file_load(base_path, &stored);
    bool save                   = true;
    if (result == CONFIG_FILE_OK)
    {
        save = config_store_load(stored);
        cJSON_Delete(stored);
    }
    else if (result == CONFIG_FILE_DAMAGED)
    {
        config_store_add_warning("conf.json was not readable and is kept as conf.bad, using the defaults");
    }
    return save ? storage_save_config(config_store_get()) : ESP_OK;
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
    return mounted && config_file_save(base_path, config) ? ESP_OK : ESP_FAIL;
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
