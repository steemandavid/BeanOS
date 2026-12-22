#include "systemio.h"
#include "bean_context.h"
#include "esp_check.h"
#include "driver/gpio.h"
static char tag[] = "systemio";
static i2c_master_bus_handle_t s_i2c_bus;

esp_err_t io_lock_pyros(void)
{
    const gpio_num_t pins[] = { PIN_PYRO_0, PIN_PYRO_1, PIN_PYRO_2, PIN_PYRO_3 };
    esp_err_t result        = ESP_OK;

    // Keep going after an error: one bad pin must not leave the others floating
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++)
    {
        gpio_config_t config = {
            .pin_bit_mask = 1ULL << pins[i],
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        // The output register is written before the pin becomes an output, so it never drives high.
        // The latch survives a software reset; release it only after the register is low.
        esp_err_t err = gpio_set_level(pins[i], 0);
        err           = (err != ESP_OK) ? err : gpio_config(&config);
        err           = (err != ESP_OK) ? err : gpio_hold_dis(pins[i]);
        err           = (err != ESP_OK) ? err : gpio_hold_en(pins[i]);
        if (err != ESP_OK)
        {
            ESP_LOGE(tag, "Pyro pin %d could not be locked: %s", (int)pins[i], esp_err_to_name(err));
            result = err;
        }
    }
    // Only matters in deep sleep, and this boot is past that. After the pins are latched one by one above
    gpio_deep_sleep_hold_dis();
    return result;
}

esp_err_t io_servos_low(void)
{
    const gpio_num_t pins[] = { PIN_SERVO1, PIN_SERVO2 };
    esp_err_t result        = ESP_OK;
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++)
    {
        gpio_config_t config = {
            .pin_bit_mask = 1ULL << pins[i],
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        esp_err_t err = gpio_set_level(pins[i], 0);
        err           = (err != ESP_OK) ? err : gpio_config(&config);
        err           = (err != ESP_OK) ? err : gpio_hold_dis(pins[i]); // held if we come out of deep sleep
        if (err != ESP_OK)
        {
            ESP_LOGE(tag, "Servo pin %d could not be set low: %s", (int)pins[i], esp_err_to_name(err));
            result = err;
        }
    }
    return result;
}

esp_err_t io_prepare_deep_sleep(void)
{
    esp_err_t result = io_lock_pyros();
    esp_err_t servos = io_servos_low();
    if (servos == ESP_OK)
    {
        servos        = gpio_hold_en(PIN_SERVO1);
        esp_err_t err = gpio_hold_en(PIN_SERVO2);
        servos        = (servos != ESP_OK) ? servos : err;
    }
    // P0, P1 and S1 are digital pads: on the S3 their own hold does not work in deep sleep without this
    gpio_deep_sleep_hold_en();
    return (result != ESP_OK) ? result : servos;
}

esp_err_t io_init()
{
    if (s_i2c_bus != NULL)
    {
        return ESP_OK;
    }

    i2c_master_bus_config_t conf = {
        .i2c_port                     = I2C_NUM_0,
        .sda_io_num                   = PIN_I2C_SDA,
        .scl_io_num                   = PIN_I2C_SCL,
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&conf, &s_i2c_bus), tag, "Failed to initialize I2C master bus");
    // A bus that stays stuck only costs the sensors, so it must not stop the rest
    if (io_reset_i2c_bus() != ESP_OK)
        ESP_LOGE(tag, "I2C bus is stuck, continuing");
    return ESP_OK;
}

esp_err_t io_reset_i2c_bus(void)
{
    return i2c_master_bus_reset(s_i2c_bus);
}

esp_err_t io_get_i2c_bus(i2c_master_bus_handle_t *out_bus)
{
    if (out_bus == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(io_init(), tag, "Failed to initialize I2C bus");
    *out_bus = s_i2c_bus;
    return ESP_OK;
}
