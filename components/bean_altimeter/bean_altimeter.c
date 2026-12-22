#include <stdio.h>
#include "bean_altimeter.h"
#include "systemio.h"
#include "bmp3_defs.h"
#include "esp_err.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_TIMEOUT_MS 20 // the flight task waits for this, see bean_imu.c

uint8_t _i2caddr;
int32_t _sensorID;
int8_t _cs;

double bmp390_pressure    = 0;
double bmp390_temperature = 0;

int8_t bmp390_address = 0x76;
struct bmp3_dev *sensor;
struct bmp3_settings *settings;
static i2c_master_dev_handle_t bmp390_i2c_dev;
static volatile bool shut_down; // set by bean_altimeter_sleep(): the flight task must not wake the sensor again
static bool check_mode; // the mode register could be read back after init
static int discard; // readings to skip after waking

static const char *TAG                   = "BMP390";
static altimeter_state_t altimeter_state = ALTIMETER_STATE_UNINITIALIZED;

altimeter_state_t bean_altimeter_get_state(void)
{
    return altimeter_state;
}

// Our hardware interface functions

static int8_t i2c_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = (i2c_master_dev_handle_t)intf_ptr;
    uint8_t *buf                = (uint8_t *)malloc(len + 1);
    buf[0]                      = reg_addr;
    memcpy(buf + 1, reg_data, len);
    esp_err_t ret = i2c_master_transmit(dev, buf, len + 1, I2C_TIMEOUT_MS);
    free(buf);
    if (ret == ESP_OK)
    {
        return BMP3_OK;
    }
    ESP_LOGE(TAG, "I2C write failed with error %d", ret);
    return BMP3_E_COMM_FAIL;
}

static int8_t i2c_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = (i2c_master_dev_handle_t)intf_ptr;
    esp_err_t ret               = i2c_master_transmit_receive(dev, &reg_addr, 1, reg_data, len, I2C_TIMEOUT_MS);
    if (ret == ESP_OK)
    {
        return BMP3_OK;
    }
    ESP_LOGD(TAG, "I2C read failed with error %d", ret);
    return BMP3_E_COMM_FAIL;
}

static void delay_usec(uint32_t us, void *intf_ptr)
{
    ets_delay_us(us);
}

static int8_t cal_crc(uint8_t seed, uint8_t data)
{
    int8_t poly = 0x1D;
    int8_t var2;
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        if ((seed & 0x80) ^ (data & 0x80))
        {
            var2 = 1;
        }
        else
        {
            var2 = 0;
        }

        seed = (seed & 0x7F) << 1;
        data = (data & 0x7F) << 1;
        seed = seed ^ (uint8_t)(poly * var2);
    }

    return (int8_t)seed;
}

static int8_t validate_trimming_param(struct bmp3_dev *dev)
{
    int8_t rslt;
    uint8_t crc = 0xFF;
    uint8_t stored_crc;
    uint8_t trim_param[21];
    uint8_t i;

    rslt = bmp3_get_regs(BMP3_REG_CALIB_DATA, trim_param, 21, dev);
    if (rslt == BMP3_OK)
    {
        for (i = 0; i < 21; i++)
        {
            crc = (uint8_t)cal_crc(crc, trim_param[i]);
        }

        crc  = (crc ^ 0xFF);
        rslt = bmp3_get_regs(0x30, &stored_crc, 1, dev);
        if (stored_crc != crc)
        {
            rslt = -1;
        }
    }

    return rslt;
}

esp_err_t bean_altimeter_sleep(void)
{
    if (settings == NULL || sensor == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }
    shut_down = true;
    vTaskDelay(pdMS_TO_TICKS(50)); // a reading that already started can finish first
    settings->op_mode = BMP3_MODE_SLEEP;
    int8_t rslt       = bmp3_set_op_mode(settings, sensor);
    if (rslt != BMP3_OK)
    {
        ESP_LOGE(TAG, "Failed to set sleep mode");
        return ESP_FAIL;
    }
    altimeter_state = ALTIMETER_STATE_SLEEPING;
    return ESP_OK;
}

esp_err_t bean_altimeter_wake(void)
{
    ESP_LOGI(TAG, "Activating altimeter");
    shut_down         = false;
    settings->op_mode = BMP3_MODE_NORMAL;
    int8_t rslt       = bmp3_set_op_mode(settings, sensor);
    if (rslt != BMP3_OK)
    {
        ESP_LOGE(TAG, "Failed to wake sensor");
        return ESP_FAIL;
    }
    altimeter_state = ALTIMETER_STATE_ACTIVE;
    return ESP_OK;
}

// Leaves the sensor in sleep mode with our settings. Also used after a sensor reset
static int8_t configure(void)
{
    setTemperatureOversampling(BMP3_NO_OVERSAMPLING);
    setPressureOversampling(BMP3_NO_OVERSAMPLING);
    setIIRFilterCoeff(BMP3_IIR_FILTER_DISABLE);
    setOutputDataRate(BMP3_ODR_200_HZ);
    settings->temp_en  = BMP3_ENABLE;
    settings->press_en = BMP3_ENABLE;
    settings->op_mode  = BMP3_MODE_SLEEP;

    // Always write all of them: "off" is a value too, and the reset value of the oversampling register is not
    // "none" according to the datasheet
    const uint16_t selection = BMP3_SEL_TEMP_EN | BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_OS | BMP3_SEL_PRESS_OS |
                               BMP3_SEL_IIR_FILTER | BMP3_SEL_ODR;
    return bmp3_set_sensor_settings(selection, settings, sensor);
}

esp_err_t bean_altimeter_init()
{
    i2c_master_bus_handle_t i2c_bus = NULL;
    ESP_RETURN_ON_ERROR(io_get_i2c_bus(&i2c_bus), TAG, "Failed to get I2C bus");

    const i2c_device_config_t bmp390_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = bmp390_address,
        .scl_speed_hz    = 400000,
    };
    if (bmp390_i2c_dev == NULL)
    {
        ESP_RETURN_ON_ERROR(
          i2c_master_bus_add_device(i2c_bus, &bmp390_cfg, &bmp390_i2c_dev), TAG, "Failed to add BMP390 I2C device");
    }

    // Init is tried again after a failure: keep the first allocation
    if (sensor == NULL)
        sensor = (struct bmp3_dev *)calloc(1, sizeof(struct bmp3_dev));
    if (settings == NULL)
        settings = (struct bmp3_settings *)calloc(1, sizeof(struct bmp3_settings));
    if (sensor == NULL || settings == NULL)
        return ESP_ERR_NO_MEM;
    check_mode         = false;
    sensor->chip_id    = bmp390_address;
    sensor->intf       = BMP3_I2C_INTF;
    sensor->read       = &i2c_read;
    sensor->write      = &i2c_write;
    sensor->delay_us   = &delay_usec;
    sensor->intf_ptr   = (void *)bmp390_i2c_dev;
    sensor->dummy_byte = 0x00;

    int8_t rslt = BMP3_OK;

    rslt = bmp3_init(sensor);
    if (rslt != BMP3_OK)
    {
        ESP_LOGE(TAG, "BMP3 initialization failed with code %hhi", rslt);
        return ESP_FAIL;
    }

    rslt = validate_trimming_param(sensor);
    if (rslt != BMP3_OK)
    {
        ESP_LOGE(TAG, "BMP3 trimming parameters validation failed");
        return ESP_FAIL;
    }

    rslt = configure();
    if (rslt != BMP3_OK)
    {
        ESP_LOGE(TAG, "BMP3 set sensor settings failed");
        return ESP_FAIL;
    }

    // don't do anything till we request a reading
    settings->op_mode = BMP3_MODE_SLEEP;

    rslt = bmp3_set_op_mode(settings, sensor);
    if (rslt != BMP3_OK)
    {
        ESP_LOGE(TAG, "BMP3 set operation mode failed");
        return ESP_FAIL;
    }

    altimeter_state = ALTIMETER_STATE_SLEEPING;

    // The first reading after waking is the reset value of the registers, about 1500 m off. Never hand it out
    ESP_RETURN_ON_ERROR(bean_altimeter_wake(), TAG, "Wake failed");
    for (int i = 0; i < 2; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(20));
        ESP_RETURN_ON_ERROR(bean_altimeter_update(), TAG, "First reading failed");
    }
    uint8_t mode;
    check_mode = bmp3_get_op_mode(&mode, sensor) == BMP3_OK && mode == BMP3_MODE_NORMAL;
    return ESP_OK;
}

esp_err_t bean_altimeter_update()
{
    int8_t rslt;

    if (shut_down)
    {
        return ESP_FAIL;
    }
    if (altimeter_state == ALTIMETER_STATE_SLEEPING)
    {
        if (bean_altimeter_wake() != ESP_OK)
        {
            return ESP_FAIL;
        }
    }
    /* Variable used to select the sensor component */
    uint8_t sensor_comp = 0;

    /* Select the pressure and temperature sensor to be enabled */
    // settings->temp_en = BMP3_ENABLE;
    sensor_comp |= BMP3_TEMP;

    // settings->press_en = BMP3_ENABLE;
    sensor_comp |= BMP3_PRESS;

    struct bmp3_data data;
    rslt = bmp3_get_sensor_data(sensor_comp, &data, sensor);
    if (rslt != BMP3_OK)
    {
        ESP_LOGD(TAG, "BMP3 get sensor data failed");
        return ESP_FAIL;
    }

    // A sensor that restarted (supply dip) has lost its settings and returns a constant, wrong value.
    // Checked after the reading, so a value from after the restart is never used
    if (check_mode)
    {
        uint8_t mode;
        if (bmp3_get_op_mode(&mode, sensor) != BMP3_OK)
        {
            return ESP_FAIL;
        }
        if (mode != BMP3_MODE_NORMAL)
        {
            ESP_LOGW(TAG, "Barometer has restarted, configuring it again");
            discard = 4; // the first readings are the reset value of the registers
            if (configure() == BMP3_OK && !shut_down)
            {
                bean_altimeter_wake();
            }
            return ESP_FAIL;
        }
    }
    if (discard > 0)
    {
        discard--;
        return ESP_FAIL;
    }

    bmp390_pressure    = data.pressure;
    bmp390_temperature = data.temperature;
    return ESP_OK;
}

double bean_altimeter_get_temperature()
{
    return bmp390_temperature;
}

double bean_altimeter_get_pressure()
{
    return bmp390_pressure;
}

esp_err_t setTemperatureOversampling(uint8_t oversample)
{
    if (oversample > BMP3_OVERSAMPLING_32X)
    {
        return ESP_FAIL;
    }
    settings->odr_filter.temp_os = oversample;
    return ESP_OK;
}

esp_err_t setPressureOversampling(uint8_t oversample)
{
    if (oversample > BMP3_OVERSAMPLING_32X)
    {
        return ESP_FAIL;
    }
    settings->odr_filter.press_os = oversample;
    return ESP_OK;
}

esp_err_t setIIRFilterCoeff(uint8_t coef)
{
    if (coef > BMP3_IIR_FILTER_COEFF_7)
    {
        return ESP_FAIL;
    }
    settings->odr_filter.iir_filter = coef;
    return ESP_OK;
}

esp_err_t setOutputDataRate(uint8_t odr)
{
    if (odr > BMP3_ODR_0_001_HZ)
    {
        return ESP_FAIL;
    }

    settings->odr_filter.odr = odr;
    return ESP_OK;
}
