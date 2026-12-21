#include <stdio.h>
#include <esp_log.h>
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include <freertos/task.h>
#include "systemio.h"
#include "bean_altimeter.h"
#include "bean_storage.h"
#include <string.h>
#include "nvs_flash.h"
#include "bean_led.h"
#include "bean_imu.h"
#include "bean_beep.h"
#include "bean_storage.h"
#include "bean_battery.h"
#include "bean_context.h"
#include "bean_flight.h"
#include "bean_pyro.h"
#include "pins.h"
#include "driver/gpio.h"
#include "bean_webui.h"
#include "flight_recorder.h"
#include "esp_sleep.h"
#include "hal/usb_serial_jtag_ll.h"

static char TAG[] = "MAIN";

static bool imu_ok, baro_ok;
static bool webui_started = false, webui_radio = false; // file-scope so the battery shutdown can stop the radio (BAT-03/07)
static bean_context_t *bean_context = NULL; // The main bean context that is shared between components

// Survives soft resets (not power cycles): set when USB MSC failed so the next
// boot skips MSC instead of retrying it into a reboot loop
RTC_NOINIT_ATTR static uint32_t msc_failed_marker;
#define MSC_FAILED_MAGIC 0xB5C0FA11u

// Sensors and storage may fail without stopping the rest: arming is then refused and the web page tells why
static esp_err_t bean_init(void)
{
    ESP_RETURN_ON_ERROR(bean_context_init(&bean_context), TAG, "Bean Context Init failed");
    ESP_RETURN_ON_ERROR(io_init(), TAG, "IO Init failed");
    if (bean_storage_init(bean_context) != ESP_OK)
        ESP_LOGE(TAG, "Storage Init failed");
    ESP_RETURN_ON_ERROR(bean_led_init(), TAG, "LEDs Init failed");
    if (bean_beep_init() != ESP_OK)
        ESP_LOGE(TAG, "Beep Init failed");
    if (bean_battery_init(bean_context) != ESP_OK)
        ESP_LOGE(TAG, "Battery Init failed");
    if (bean_pyro_init() != ESP_OK)
        ESP_LOGE(TAG, "Pyro Init failed");
    for (int tries = 0; tries < 3 && !(baro_ok && imu_ok); tries++)
    {
        if (tries > 0)
            io_reset_i2c_bus();
        baro_ok = baro_ok || bean_altimeter_init() == ESP_OK;
        imu_ok  = imu_ok || bean_imu_init() == ESP_OK;
    }
    return ESP_OK;
}

// BAT-03/07: critical battery countdown expired. Save and close the recorder,
// drop the radio, kill the LEDs and buzzer, then deep-sleep until USB is
// re-plugged. BAT-04: never do it while armed or in flight.
static void battery_shutdown(void)
{
    bean_flight_status_t status;
    bean_flight_get_status(&status);
    bool on_pad = status.state == FLIGHT_STATE_PRELAUNCH || status.state == FLIGHT_STATE_LANDED;
    if (!on_pad)
    {
        // BAT-04: in flight or armed, only the BAT-02 signal plays; no power-off
        return;
    }

    ESP_LOGW(TAG, "Battery critical, shutting down (BAT-03)");
    recorder_note("battery critical: shutting down");
    recorder_finish();
    for (int i = 0; i < 200 && recorder_busy(); i++) // up to ~2 s for the close
        vTaskDelay(pdMS_TO_TICKS(10));

    if (webui_started)
        bean_webui_set_radio(false);
    bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 0, 0, 0 });
    bean_beep_tone(0, false);
    vTaskDelay(pdMS_TO_TICKS(200)); // let the close really finish before power-off

    esp_sleep_enable_ext0_wakeup(PIN_USB_DET, 1); // USB re-plug wakes (battery re-connect is a power-on reset)
    esp_deep_sleep(-1);
}

void app_main()
{
    // Before anything else: no pyro output may ever go high in V1 and V2
    esp_err_t pyro_lock = io_lock_pyros();

    ESP_LOGI(TAG, "Starting up...");
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(nvs_flash_init());

    if (pyro_lock != ESP_OK || bean_init() != ESP_OK)
    {
        ESP_LOGE(TAG, "Bean Init failed");
        bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 255, 0, 0 });
        return;
    }

    // FL-12: after a reset in flight there is no time for the melody or USB
    bool interrupted = bean_flight_interrupted();
    if (interrupted)
    {
        ESP_ERROR_CHECK(bean_flight_init(bean_context, imu_ok, baro_ok));
        ESP_LOGW(TAG, "Restarted in flight, running again %lld ms after boot", esp_timer_get_time() / 1000);
    }
    else
    {
        bean_beep_sound(NOTE_C6, 100);
        bean_beep_sound(NOTE_E4, 100);
        bean_beep_sound(NOTE_G4, 100);
        bean_beep_sound(NOTE_C5, 100);
        bean_beep_sound(NOTE_E5, 100);
    }

    // If powered by USB and not in development mode
    if (!interrupted && bean_battery_is_usb_powered() && !usb_serial_jtag_ll_txfifo_writable() &&
        msc_failed_marker != MSC_FAILED_MAGIC)
    {
        ESP_LOGI(TAG, "Powered by USB: switching to MSC mode");
        vTaskDelay(8000 / portTICK_PERIOD_MS);
        if (storage_enable_usb_msc() == ESP_OK)
        {
            // Prevent it from continuing in the code
            // The device should now only work as an USB MSC device
            while (1)
            {
                // Display slow flashing soft white LED
                vTaskDelay(1000 / portTICK_PERIOD_MS);
                bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 50, 50, 50 });
                vTaskDelay(1000 / portTICK_PERIOD_MS);
                bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 0, 0, 0 });
            }
        }
        // A failed MSC handover leaves the filesystem in a broken state, so
        // continuing in place is not safe. Restart once; the marker makes the
        // next boot skip MSC and come up as a normal logger with the web UI.
        ESP_LOGE(TAG, "USB MSC failed to start, restarting into normal mode");
        msc_failed_marker = MSC_FAILED_MAGIC;
        esp_restart();
    }

    if (!interrupted)
    {
        ESP_ERROR_CHECK(bean_flight_init(bean_context, imu_ok, baro_ok));
    }

    // WiFi follows the flight from here on (ARM-05). A failing web UI must never stop logging, so it only warns
    while (1)
    {
        // BAT-03: the countdown is only allowed to fire off USB and on the pad (BAT-04)
        if (bean_battery_shutdown_due() && !bean_battery_is_usb_powered())
        {
            battery_shutdown();
            continue; // returns only if we were not on the pad; re-check next tick
        }

        bean_flight_status_t status;
        bean_flight_get_status(&status);
        bool want = !bean_flight_in_flight(status.state) || (!interrupted && !config_store_live().wifi_off_in_flight);
        if (want && !webui_started)
        {
            webui_started = webui_radio = true;
            if (bean_webui_init(bean_context) != ESP_OK)
                ESP_LOGW(TAG, "Web UI failed to start; continuing without it");
        }
        else if (want != webui_radio && webui_started)
        {
            webui_radio = want;
            bean_webui_set_radio(want);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
