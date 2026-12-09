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
esp_err_t init_config_file(bean_context_t *ctx);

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

    if (init_config_file(ctx) != ESP_OK)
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

static esp_err_t write_config_file(bean_context_t *ctx, const char *filename)
{
    const cJSON *conf = config_store_get();
    if (conf == NULL)
    {
        ESP_LOGE(TAG, "Failed to get config from context");
        return ESP_FAIL;
    }

    char *json_string = cJSON_Print(conf);
    if (json_string == NULL)
    {
        ESP_LOGE(TAG, "Failed to convert config to JSON string");
        return ESP_FAIL;
    }

    FILE *f = fopen(filename, "w");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open config file for writing");
        free(json_string);
        return ESP_FAIL;
    }

    // Write all config values
    fprintf(f, "%s", json_string);
    fclose(f);
    free(json_string);

    return ESP_OK;
}

static esp_err_t read_config_file(const char *filename, cJSON **config_json)
{

    FILE *f = fopen(filename, "r");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open config file for reading");
        return ESP_FAIL;
    }

    // Get file size
    fseek(f, 0, SEEK_END);
    long file_size = ftell(f);
    fseek(f, 0, SEEK_SET);

    if (file_size <= 0)
    {
        ESP_LOGE(TAG, "Config file is empty or invalid");
        fclose(f);
        return ESP_FAIL;
    }

    // Allocate buffer for file contents
    char *json_buffer = malloc(file_size + 1);
    if (json_buffer == NULL)
    {
        ESP_LOGE(TAG, "Failed to allocate memory for config file");
        fclose(f);
        return ESP_FAIL;
    }

    // Read entire file
    size_t bytes_read = fread(json_buffer, 1, file_size, f);
    fclose(f);

    if (bytes_read != file_size)
    {
        ESP_LOGE(TAG, "Failed to read complete config file");
        free(json_buffer);
        return ESP_FAIL;
    }

    json_buffer[file_size] = '\0';

    // Parse JSON
    *config_json = cJSON_Parse(json_buffer);
    free(json_buffer);

    if (*config_json == NULL)
    {
        ESP_LOGE(TAG, "Failed to parse config file as JSON");
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t init_config_file(bean_context_t *ctx)
{
    char *abs_filename = malloc(strlen(base_path) + strlen(CONFIG_FILE_NAME) + 2);
    strcpy(abs_filename, base_path);
    strcat(abs_filename, "/");
    strcat(abs_filename, CONFIG_FILE_NAME);

    cJSON *config_json        = NULL;
    bool needs_storage_update = true;

    if (read_config_file(abs_filename, &config_json) == ESP_OK)
    {
        // Merge the loaded JSON config with bean context
        config_merge_result_t result = bean_context_initialize_config(config_json);

        ESP_LOGI(TAG,
                 "Config loaded: %d items updated, %d ignored, %d type mismatches",
                 result.items_updated,
                 result.items_ignored,
                 result.type_mismatches);

        // Clean up the JSON object
        // cJSON_Delete(config_json); // crashes
        needs_storage_update = result.needs_storage_update;
    }
    else
    {
        struct stat st;
        if (stat(abs_filename, &st) == 0)
        { // CFG-03: start with the defaults, but keep the damaged file for the user
            ESP_LOGE(TAG, "conf.json is not valid JSON, kept as conf.bad. Using defaults");
            config_store_add_warning("conf.json was not readable, kept as conf.bad");
            unlink(STORAGE_BASE_PATH "/conf.bad");
            rename(abs_filename, STORAGE_BASE_PATH "/conf.bad");
        }
    }

    if (needs_storage_update)
    {
        // Write default config file
        if (write_config_file(ctx, abs_filename) != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to create default config file");
            free(abs_filename);
            return ESP_FAIL;
        }
    }

    free(abs_filename);
    return ESP_OK;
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

esp_err_t storage_save_config(void)
{
    char *abs_filename = malloc(strlen(base_path) + strlen(CONFIG_FILE_NAME) + 2);
    strcpy(abs_filename, base_path);
    strcat(abs_filename, "/");
    strcat(abs_filename, CONFIG_FILE_NAME);
    esp_err_t err = write_config_file(NULL, abs_filename);
    free(abs_filename);
    return err;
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
