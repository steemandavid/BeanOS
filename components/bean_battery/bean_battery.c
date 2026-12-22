#include <stdint.h>
#include <stdio.h>
#include "bean_bits.h"
#include "battery_logic.h"
#include "bean_context.h"
#include "esp_log.h"
#include "esp_check.h"
#include "bean_battery.h"
#include "driver/gpio.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

const static char TAG[] = "bean_battery";

const float resistor_voltage_divider = 2.0f; // Could later be part of the configuration.

void vtask_battery_monitor(void *pvParameter);

static adc_channel_t vbat_adc_channel;
static adc_unit_t vbat_adc_unit;
static adc_oneshot_unit_handle_t vbat_adc_handle;
static adc_cali_handle_t vbat_adc_cali_handle;
static bool vbat_adc_cali_enabled;

#define VBAT_INTERVAL_MS 1000
#define VBAT_CONVERSIONS 16 // averaged per reading
#define VBAT_SMOOTHING   8 // readings. WiFi peaks make single readings vary by up to 0.2 V

static int last_voltage_mv = -1;
static battery_logic_t logic;

TaskHandle_t battery_monitor_task_handle;

#ifdef BEAN_BATTERY_SIM
static int sim_mv  = -1; // -1: real reading
static int sim_usb = -1; // -1: real pin level
void bean_battery_sim_set_mv(int mv)
{
    sim_mv = mv;
}
void bean_battery_sim_set_usb(int usb)
{
    sim_usb = usb;
}
#endif

esp_err_t bean_battery_init(bean_context_t *ctx)
{
    ESP_RETURN_ON_ERROR(gpio_set_direction(PIN_USB_DET, GPIO_MODE_INPUT), TAG, "Set USB DET pin direction failed");
    ESP_RETURN_ON_ERROR(gpio_set_direction(PIN_CHRG_STAT, GPIO_MODE_INPUT), TAG, "Set CHRG STAT pin direction failed");
    ESP_RETURN_ON_ERROR(gpio_set_direction(PIN_VBAT_ADC, GPIO_MODE_INPUT), TAG, "Set VBAT ADC pin direction failed");

    ESP_RETURN_ON_ERROR(adc_oneshot_io_to_channel(PIN_VBAT_ADC, &vbat_adc_unit, &vbat_adc_channel),
                        TAG,
                        "VBAT I/O pin is not a valid ADC channel");

    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id  = vbat_adc_unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&init_config1, &vbat_adc_handle), TAG, "Failed to create VBAT ADC unit");

    adc_oneshot_chan_cfg_t chan_config = { .bitwidth = ADC_BITWIDTH_12, .atten = ADC_ATTEN_DB_12 };
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(vbat_adc_handle, vbat_adc_channel, &chan_config),
                        TAG,
                        "Failed to configure VBAT ADC channel");

    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id  = vbat_adc_unit,
        .chan     = vbat_adc_channel,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    esp_err_t cali_ret = adc_cali_create_scheme_curve_fitting(&cali_config, &vbat_adc_cali_handle);
    if (cali_ret == ESP_OK)
    {
        vbat_adc_cali_enabled = true;
    }
    else if (cali_ret == ESP_ERR_NOT_SUPPORTED)
    {
        vbat_adc_cali_enabled = false;
        ESP_LOGW(TAG, "ADC calibration not supported on this target, using raw readings");
    }
    else
    {
        ESP_RETURN_ON_ERROR(cali_ret, TAG, "Failed to create VBAT ADC calibration handle");
    }

    battery_logic_init(&logic);

    xTaskCreate(
      &vtask_battery_monitor, "battery_monitor", 2560, (void *)ctx, tskIDLE_PRIORITY, &battery_monitor_task_handle);
    if (battery_monitor_task_handle == NULL)
    {
        ESP_LOGE(TAG, "Failed to create battery monitor task");
        return ESP_FAIL;
    }
    return ESP_OK;
}

void vtask_battery_monitor(void *pvParameter)
{
    ESP_LOGI(TAG, "Battery monitor task started");
    int voltage_raw = 0, voltage_mv = 0;
    float smoothed_mv   = -1;
    bean_context_t *ctx = (bean_context_t *)pvParameter;
    if (ctx == NULL)
    {
        ESP_LOGE(TAG, "Battery monitor task: context is NULL");
        vTaskDelete(NULL);
        return;
    }
    while (1)
    {
        int sum       = 0;
        esp_err_t ret = ESP_OK;
        for (int i = 0; i < VBAT_CONVERSIONS && ret == ESP_OK; i++)
        {
            ret = adc_oneshot_read(vbat_adc_handle, vbat_adc_channel, &voltage_raw);
            sum += voltage_raw;
        }
        voltage_raw = sum / VBAT_CONVERSIONS;
        if (ret == ESP_OK)
        {
            if (vbat_adc_cali_enabled)
            {
                adc_cali_raw_to_voltage(vbat_adc_cali_handle, voltage_raw, &voltage_mv);
            }
            else
            {
                voltage_mv = voltage_raw;
            }

            float reading   = (float)voltage_mv * resistor_voltage_divider;
            smoothed_mv     = smoothed_mv < 0 ? reading : smoothed_mv + (reading - smoothed_mv) / VBAT_SMOOTHING;
            last_voltage_mv = (int)(smoothed_mv + 0.5f);
        }
        else
        {
            ESP_LOGE(TAG, "Failed to read battery voltage!");
        }

#ifdef BEAN_BATTERY_SIM
        if (sim_mv >= 0)
        {
            last_voltage_mv = sim_mv;
        }
#endif
        bool usb_powered = bean_battery_is_usb_powered();
        if (usb_powered)
        {
            xEventGroupSetBits(ctx->system_event_group, BEAN_SYSTEM_USB_POWERED);
        }
        else
        {
            xEventGroupClearBits(ctx->system_event_group, BEAN_SYSTEM_USB_POWERED);
        }

        // BAT-01..BAT-06: decide on the smoothed average
        config_live_t live      = config_store_live();
        bool in_flight          = (xEventGroupGetBits(ctx->system_event_group) & BEAN_SYSTEM_ARMED) != 0;
        battery_limits_t limits = {
            .low_mv      = live.low_mv,
            .critical_mv = live.critical_mv,
            .shutdown_ms = live.shutdown_ms,
        };
        battery_logic_step(&logic, last_voltage_mv, usb_powered, in_flight, VBAT_INTERVAL_MS, &limits);
        if (logic.state == BATTERY_CRITICAL)
        {
            xEventGroupSetBits(ctx->system_event_group, BEAN_SYSTEM_BATTERY_LOW | BEAN_SYSTEM_BATTERY_CRITICAL);
        }
        else if (logic.state == BATTERY_LOW)
        {
            xEventGroupSetBits(ctx->system_event_group, BEAN_SYSTEM_BATTERY_LOW);
            xEventGroupClearBits(ctx->system_event_group, BEAN_SYSTEM_BATTERY_CRITICAL);
        }
        else
        {
            xEventGroupClearBits(ctx->system_event_group, BEAN_SYSTEM_BATTERY_LOW | BEAN_SYSTEM_BATTERY_CRITICAL);
        }

        // there needs to be more logic for the charging. Because the skybean can start-up without battery and then the CHRG_STAT is LOW.
        //int chrg_stat = gpio_get_level(PIN_CHRG_STAT);
        //ESP_LOGI(TAG, "Charge status: %d", chrg_stat);

        // Delay before the next reading
        vTaskDelay(pdMS_TO_TICKS(VBAT_INTERVAL_MS));
    }
}

int bean_battery_get_voltage_mv(void)
{
    return last_voltage_mv;
}

bool bean_battery_is_usb_powered(void)
{
#ifdef BEAN_BATTERY_SIM
    if (sim_usb >= 0) // test hook wins so the shutdown gate, monitor and MSC block all agree
        return sim_usb == 1;
#endif
    // Read the USB detection pin
    return gpio_get_level(PIN_USB_DET) == 1;
}

battery_state_t bean_battery_get_state(void)
{
    return logic.state;
}

int64_t bean_battery_shutdown_remaining_ms(void)
{
    return logic.remaining_ms;
}

bool bean_battery_shutdown_due(void)
{
    return logic.remaining_ms == 0;
}
