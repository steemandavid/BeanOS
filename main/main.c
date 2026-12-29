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
#include "bean_servo.h"
#include "bean_ota.h"
#include "bean_telemetry.h"
#include "pins.h"
#include "driver/gpio.h"
#include "bean_webui.h"
#include "flight_recorder.h"
#include "esp_sleep.h"
#include "hal/usb_serial_jtag_ll.h"

static char TAG[] = "MAIN";

static bool imu_ok, baro_ok;
static bean_webui_radio_t radio     = BEAN_WEBUI_RADIO_OFF; // what WiFi really does, also for the battery shutdown
static bean_context_t *bean_context = NULL; // The main bean context that is shared between components

// Survives soft resets (not power cycles): set when USB MSC failed so the next
// boot skips MSC instead of retrying it into a reboot loop
RTC_NOINIT_ATTR static uint32_t msc_failed_marker;
#define MSC_FAILED_MAGIC 0xB5C0FA11u

// Sensors and storage may fail without stopping the rest: arming is then refused and the web page tells why
static esp_err_t bean_init(void)
{
    ESP_RETURN_ON_ERROR(bean_context_init(&bean_context), TAG, "Bean Context Init failed");
    ESP_RETURN_ON_ERROR(bean_led_init(), TAG, "LEDs Init failed"); // first, so that later errors can be shown
    if (io_init() != ESP_OK)
        ESP_LOGE(TAG, "IO Init failed, no sensors");
    if (bean_storage_init(bean_context) != ESP_OK)
        ESP_LOGE(TAG, "Storage Init failed");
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

// BAT-04, BAT-05, BAT-06: checked again after every wait, because arming or USB can come in between
static bool may_shut_down(void)
{
    bean_flight_status_t status;
    bean_flight_get_status(&status);
    return (status.state == FLIGHT_STATE_PRELAUNCH || status.state == FLIGHT_STATE_LANDED) &&
           bean_battery_shutdown_due() && !bean_battery_is_usb_powered();
}

// Remembers what WiFi really does, so a failed start or switch is tried again by the main loop
static esp_err_t switch_radio(bean_webui_radio_t want)
{
    esp_err_t err = bean_webui_set_radio(want);
    if (err == ESP_OK)
        radio = want;
    else
        ESP_LOGW(TAG, "Switching WiFi to mode %d failed: %s", (int)want, esp_err_to_name(err));
    return err;
}

// ARM-05, B30: WiFi follows the flight. In flight telemetry needs the radio for itself: an access point or a search
// for the home network would take it to another channel
static bean_webui_radio_t wanted_radio(bool interrupted)
{
    bean_flight_status_t status;
    bean_flight_get_status(&status);
    if (!bean_flight_in_flight(status.state))
        return BEAN_WEBUI_RADIO_ON;
    if (bean_telemetry_enabled())
        return BEAN_WEBUI_RADIO_TELEMETRY;
    return interrupted || config_store_live().wifi_off_in_flight ? BEAN_WEBUI_RADIO_OFF : BEAN_WEBUI_RADIO_ON;
}

// BAT-03/07: critical battery countdown expired. Save and close the recorder,
// drop the radio, put the sensors to sleep, kill the LEDs and buzzer, then
// deep-sleep until USB is re-plugged. Returns only when it may not shut down (BAT-04).
static void battery_shutdown(void)
{
    if (!may_shut_down())
        return;

    ESP_LOGW(TAG, "Battery critical, shutting down (BAT-03)");
    recorder_note("battery critical: shutting down");
    recorder_finish();
    for (int i = 0; i < 1000 && recorder_busy(); i++) // up to 10 s for the close (BAT-07)
        vTaskDelay(pdMS_TO_TICKS(10));
    if (!may_shut_down())
        return;
    if (recorder_busy())
        ESP_LOGE(TAG, "Log still not closed after 10 s, shutting down anyway");

    for (int i = 0; i < 3 && switch_radio(BEAN_WEBUI_RADIO_OFF) != ESP_OK; i++)
        vTaskDelay(pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(200)); // the line in events.txt
    if (!may_shut_down())
        return; // the main loop switches WiFi on again

    // From here on there is no way back
    if (baro_ok && bean_altimeter_sleep() != ESP_OK)
        ESP_LOGW(TAG, "Barometer does not sleep");
    if (imu_ok && bean_imu_sleep() != ESP_OK)
        ESP_LOGW(TAG, "IMU does not sleep");
    bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 0, 0, 0 });
    bean_beep_tone(0, false);

    if (io_prepare_deep_sleep() != ESP_OK)
        ESP_LOGE(TAG, "Not all outputs are held low in deep sleep");
    esp_sleep_enable_ext0_wakeup(PIN_USB_DET, 1); // USB re-plug wakes (battery re-connect is a power-on reset)
    esp_deep_sleep_start();
}

// Shows the error light and stops. Works before anything else has been initialized
static void stop_with_error(const char *what)
{
    ESP_LOGE(TAG, "%s failed", what);
    if (bean_led_init() == ESP_OK)
        bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 255, 0, 0 });
}

// Only WiFi and the update flag use NVS, and they may fail without stopping the rest
static void init_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS is full or from another version, erasing it");
        err = nvs_flash_erase();
        if (err == ESP_OK)
            err = nvs_flash_init();
        if (err == ESP_OK)
            bean_ota_confirm_hold(); // B32: the erased flag may have been set
    }
    if (err != ESP_OK)
        ESP_LOGE(TAG, "NVS Init failed: %s", esp_err_to_name(err));
}

// The device is only a USB stick, until USB has been unplugged for 2 s. Then it restarts as a logger, so the
// battery signals and the shutdown work again (BAT-01 to BAT-03).
// The restart is also the clean way to close the storage: the PC's writes are in the flash by then, and the file
// system is not mounted here. Do not mount it first: esp_tinyusb formats a file system that it cannot read.
static void usb_stick_mode(void)
{
    const int step_ms = 100, unplugged_ms = 2000;
    for (int ms = 0, off_ms = 0; off_ms < unplugged_ms; ms += step_ms)
    {
        vTaskDelay(pdMS_TO_TICKS(step_ms));
        off_ms = bean_battery_is_usb_powered() ? 0 : off_ms + step_ms;
        // Slow flashing soft white LED
        uint8_t level = ms % 2000 < 1000 ? 0 : 50;
        bean_led_set_color(LED_BOTH, (led_color_rgb_t){ level, level, level });
    }
    ESP_LOGI(TAG, "USB unplugged, restarting into normal mode");
    esp_restart();
}

// Without the flight task there is no logging and no parachute, but the web page can still tell that
static void start_flight(void)
{
    if (bean_flight_init(bean_context, imu_ok, baro_ok) != ESP_OK)
    {
        ESP_LOGE(TAG, "Flight Init failed");
        bean_led_set_color(LED_BOTH, (led_color_rgb_t){ 255, 0, 0 });
    }
}

void app_main()
{
    // Before anything else: no pyro output may ever go high in V1 and V2
    esp_err_t pyro_lock = io_lock_pyros();
    io_servos_low(); // logs its own errors

    ESP_LOGI(TAG, "Starting up...");
    if (pyro_lock != ESP_OK)
    {
        stop_with_error("Pyro lock");
        return;
    }
    if (esp_event_loop_create_default() != ESP_OK)
    {
        stop_with_error("Event loop");
        return;
    }
    init_nvs();
    if (bean_init() != ESP_OK)
    {
        stop_with_error("Bean Init");
        return;
    }

    // FL-12: after a reset in flight there is no time for the melody or USB
    bool interrupted = bean_flight_interrupted();
    // ACT-05/ACT-06: the servo wrapper must be ready before the flight loads its settings, because
    // bean_servo_set_cfg() drops the config while the wrapper is not ready. After a restart in flight a
    // moved servo does not return, so this boot is not fresh.
    // A failure here must not restart the device: that would only end in the same failure, also in flight
    if (bean_servo_init(!interrupted) != ESP_OK)
        ESP_LOGE(TAG, "Servo Init failed, no servos");
    if (interrupted)
    {
        start_flight();
        ESP_LOGW(TAG, "Restarted in flight, running again %lld ms after boot", esp_timer_get_time() / 1000);
    }
    else
    {
        // V7 OTA-05: confirms a new firmware, or goes back to the previous one. This must come before the USB stick
        // mode, which ends in a restart: a restart without the confirmation undoes the update
        bean_ota_boot_check(imu_ok, baro_ok, bean_storage_ok() && !config_store_needs_review());
        bean_storage_keep_settings(); // not after a restart in flight: the next start does it

        if (config_store_live().buzzer) // B44
        {
            bean_beep_sound(NOTE_C6, 100);
            bean_beep_sound(NOTE_E4, 100);
            bean_beep_sound(NOTE_G4, 100);
            bean_beep_sound(NOTE_C5, 100);
            bean_beep_sound(NOTE_E5, 100);
        }
    }

    // If powered by USB and not in development mode
    if (!interrupted && bean_battery_is_usb_powered() && !usb_serial_jtag_ll_txfifo_writable() &&
        msc_failed_marker != MSC_FAILED_MAGIC)
    {
        ESP_LOGI(TAG, "Powered by USB: switching to MSC mode");
        vTaskDelay(8000 / portTICK_PERIOD_MS);
        if (storage_enable_usb_msc() == ESP_OK)
        {
            usb_stick_mode(); // never returns
        }
        // A failed MSC handover leaves the filesystem in a broken state, so
        // continuing in place is not safe. Restart once; the marker makes the
        // next boot skip MSC and come up as a normal logger with the web UI.
        ESP_LOGE(TAG, "USB MSC failed to start, restarting into normal mode");
        msc_failed_marker = MSC_FAILED_MAGIC;
        esp_restart();
    }

    if (!interrupted)
        start_flight();

    // V6 telemetry: the settings are loaded by now. When the web UI is off, it brings the radio up itself
    if (bean_telemetry_init(bean_context) != ESP_OK)
        ESP_LOGE(TAG, "Telemetry Init failed, no telemetry");
    bean_webui_init(bean_context);

    // WiFi follows the flight from here on (ARM-05). A failing web UI must never stop logging: it is tried again
    TickType_t radio_retry_at = xTaskGetTickCount();
    while (1)
    {
        // BAT-03: the countdown is only allowed to fire off USB and on the pad (BAT-04)
        if (bean_battery_shutdown_due() && !bean_battery_is_usb_powered())
        {
            battery_shutdown(); // returns only if it may not shut down now
        }

        bean_webui_radio_t want = wanted_radio(interrupted);
        if (want != radio && (int32_t)(xTaskGetTickCount() - radio_retry_at) >= 0 && switch_radio(want) != ESP_OK)
            radio_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
