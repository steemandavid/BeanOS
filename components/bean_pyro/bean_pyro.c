// bean_pyro.c — the device-side pyro executor (SAF-01..SAF-08).
//
// pyro_logic.c already decides, purely and PC-tested, whether a channel may fire.
// This file is the only code in the image that touches a pyro pin, and it does the
// driving from exactly one dedicated task, so:
//   * only one channel is ever active at a time (SAF-04) — guarded by a mutex;
//   * the pulse always stops after the set duration even if the flight task hangs
//     (SAF-04) — the fire task runs one priority above the flight task and simply
//     drives the line back low;
//   * no unexpected path can leave a line high (SAF-01/SAF-02) — the pin is latched
//     low by io_lock_pyros(), the fire task releases it only to drive the pulse, and
//     re-applies the latch the moment the pulse is done.

#include "bean_pyro.h"
#include "pyro_logic.h"
#include "bean_context.h" // PIN_PYRO_*
#include "bean_battery.h" // SAF-02: bean_battery_is_usb_powered()
#include <stdint.h>
#include <driver/gpio.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

const static char *TAG = "bean_pyro";

// One above the flight task (FLIGHT_TASK_PRIORITY 20), so a hung flight task cannot
// hold the line high. Core 1 with the flight; core 0 is for WiFi, lwIP and storage.
#define PYRO_FIRE_TASK_PRIORITY 21
#define PYRO_FIRE_TASK_CORE     1

// The four channels, low-to-high P0..P3. P0 is the V3 parachute channel.
// Device-only: the sim build never touches a pin (it records the request).
#ifndef BEAN_PYRO_SIM
static const gpio_num_t pyro_pins[PYRO_CHANNELS] = {
    PIN_PYRO_0, PIN_PYRO_1, PIN_PYRO_2, PIN_PYRO_3
};
#endif

// Two armed slots: the drogue (V3 path, fires at the apogee) and, for a dual deploy
// (V4), the main parachute, which fires on the altitude decision below it. Each slot
// has its own SAF-04 "fired in this session" latch and its own armed channel.
static pyro_logic_t py;
static pyro_logic_t py_main;
static SemaphoreHandle_t fire_mutex; // one channel at a time (SAF-04)
static QueueHandle_t   fire_queue;   // fire requests, depth PYRO_CHANNELS
static TaskHandle_t    fire_task_handle;
static bool            pyro_ready = false; // false until init succeeded; SAFE if false

typedef struct
{
    int channel;
    int pulse_ms;
    uint32_t delay_ms; // wait this long before driving (apogee_lock_s / apogee_delay_s), 0 = now
    bool main_slot;    // re-check against py_main; the drogue path (false) is unchanged
} pyro_request_t;

#ifdef BEAN_PYRO_SIM
// Instead of driving the GPIO, record what would have been driven.
static int sim_last_channel = -1;
static int sim_last_pulse   = -1;
static int sim_fire_count   = 0;
#endif

// The only place a pyro pin is ever driven. Runs on the dedicated fire task.
// Device-only: the sim build records the request instead of touching a pin.
#ifndef BEAN_PYRO_SIM
static void pyro_drive(int channel, int pulse_ms)
{
    gpio_num_t pin = pyro_pins[channel];
    // The pin is already output + pulled low + latched low (io_lock_pyros); the
    // register was written low before it became an output, so releasing the latch
    // to drive it can never spike it high by accident.
    gpio_hold_dis(pin);
    gpio_set_level(pin, 1); // fire is high (SAF-01)
    vTaskDelay(pdMS_TO_TICKS(pulse_ms));
    gpio_set_level(pin, 0); // back to safe
    gpio_hold_en(pin); // re-latch: SAFE even if the next instruction never runs
}
#endif

static void fire_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        pyro_request_t req;
        if (xQueueReceive(fire_queue, &req, portMAX_DELAY) != pdPASS)
            continue;
        if (req.channel < 0 || req.channel >= PYRO_CHANNELS)
            continue; // never drive an unknown pin (SAF-01)

        // One channel at a time (SAF-04). Held for the whole delay plus pulse.
        if (xSemaphoreTake(fire_mutex, portMAX_DELAY) != pdPASS)
            continue;
        if (req.delay_ms)
            vTaskDelay(pdMS_TO_TICKS(req.delay_ms)); // apogee lock / post-apogee delay
        // Re-check right before driving: a disarm or USB power during the wait cancels.
        pyro_logic_t *slot = req.main_slot ? &py_main : &py;
        if (slot->armed && !bean_battery_is_usb_powered())
        {
#ifdef BEAN_PYRO_SIM
            sim_last_channel = req.channel;
            sim_last_pulse   = req.pulse_ms;
            sim_fire_count++;
#else
            pyro_drive(req.channel, req.pulse_ms);
#endif
        }
        xSemaphoreGive(fire_mutex);
    }
}

esp_err_t bean_pyro_init(void)
{
    pyro_logic_init(&py);
    pyro_logic_init(&py_main);
    fire_mutex = xSemaphoreCreateMutex();
    fire_queue = xQueueCreate(PYRO_CHANNELS, sizeof(pyro_request_t));
    if (fire_mutex == NULL || fire_queue == NULL)
    {
        ESP_LOGE(TAG, "Mutex or queue create failed; pyro stays SAFE (SAF-02)");
        return ESP_FAIL;
    }
    if (xTaskCreatePinnedToCore(fire_task, "pyro_fire", 2560, NULL, PYRO_FIRE_TASK_PRIORITY,
                                &fire_task_handle, PYRO_FIRE_TASK_CORE) != pdPASS)
    {
        ESP_LOGE(TAG, "Fire task create failed; pyro stays SAFE (SAF-02)");
        vQueueDelete(fire_queue);
        fire_queue = NULL;
        vSemaphoreDelete(fire_mutex);
        fire_mutex = NULL;
        return ESP_FAIL;
    }
    pyro_ready = true;
    ESP_LOGI(TAG, "Pyro executor ready: fire task core %d prio %d", PYRO_FIRE_TASK_CORE, PYRO_FIRE_TASK_PRIORITY);
    return ESP_OK;
}

bool bean_pyro_arm(int channel, int pulse_ms)
{
    if (!pyro_ready)
        return false;
    return pyro_logic_arm(&py, channel, pulse_ms);
}

// Arm the main parachute of a dual deploy on its own channel (V4, FSD 256-265).
// Same session rules as bean_pyro_arm() but a separate slot, so drogue and main
// each keep their own fired latch (B20) and can never be armed onto one channel.
bool bean_pyro_arm_main(int channel, int pulse_ms)
{
    if (!pyro_ready)
        return false;
    return pyro_logic_arm(&py_main, channel, pulse_ms);
}

void bean_pyro_disarm(void)
{
    if (pyro_ready)
    {
        pyro_logic_disarm(&py);
        pyro_logic_disarm(&py_main);
    }
}

pyro_reason_t bean_pyro_on_apogee(bool recovery_set, uint32_t delay_ms)
{
    if (!pyro_ready)
        return PYRO_NOT_ARMED;

    pyro_context_t ctx;
    ctx.recovery_set     = recovery_set;
    ctx.flight_confirmed = true; // the flight only calls this at a confirmed apogee (DESCENT)
    ctx.at_apogee        = true;
    // SAF-02 enforced here, independently of the caller: USB power never fires, even
    // if a caller passes usb_powered=false. This is defence in depth over pyro_logic.
    ctx.usb_powered = bean_battery_is_usb_powered();

    pyro_reason_t reason = pyro_logic_event(&py, &ctx);
    if (reason == PYRO_FIRED)
    {
        // Armed channel and pulse, set by pyro_logic_arm(); read back to queue them.
        pyro_request_t req = { .channel = py.channel, .pulse_ms = py.pulse_ms, .delay_ms = delay_ms };
        // Non-blocking: never stall the flight. A fired channel cannot re-fire
        // (SAF-04), so a full queue means the pulse is already in flight, and we
        // report it as such rather than blocking the flight task.
        if (xQueueSend(fire_queue, &req, 0) != pdPASS)
            return PYRO_ALREADY_FIRED;
    }
    return reason;
}

pyro_reason_t bean_pyro_on_main(bool dual_set, uint32_t delay_ms)
{
    if (!pyro_ready)
        return PYRO_NOT_ARMED;

    pyro_context_t ctx;
    ctx.recovery_set = dual_set; // the gate here is "dual deploy selected" (SAF-03)
    ctx.flight_confirmed = true; // the flight only calls this mid-descent after a confirmed apogee
    ctx.at_apogee    = false; // ignored by pyro_logic_event_main(); the timing is the altitude decision
    ctx.usb_powered  = bean_battery_is_usb_powered(); // SAF-02, enforced here regardless of the caller

    pyro_reason_t reason = pyro_logic_event_main(&py_main, &ctx);
    if (reason == PYRO_FIRED)
    {
        pyro_request_t req = { .channel = py_main.channel, .pulse_ms = py_main.pulse_ms,
                               .delay_ms = delay_ms, .main_slot = true };
        if (xQueueSend(fire_queue, &req, 0) != pdPASS)
            return PYRO_ALREADY_FIRED;
    }
    return reason;
}

pyro_state_t bean_pyro_state(void)
{
    if (!pyro_ready)
        return PYRO_STATE_SAFE;
    // The worse of the two slots: FIRED > ARMED > SAFE, so a fired main reads as FIRED
    // even while the drogue slot still shows ARMED.
    pyro_state_t drogue = pyro_logic_state(&py);
    pyro_state_t main   = pyro_logic_state(&py_main);
    return drogue > main ? drogue : main;
}

bool bean_pyro_fired(void)
{
    if (!pyro_ready)
        return false;
    return py.fired || py_main.fired;
}

#ifdef BEAN_PYRO_SIM
void bean_pyro_sim_reset(void)
{
    sim_last_channel = -1;
    sim_last_pulse   = -1;
    sim_fire_count   = 0;
}
int bean_pyro_sim_last_channel(void)
{
    return sim_last_channel;
}
int bean_pyro_sim_last_pulse_ms(void)
{
    return sim_last_pulse;
}
int bean_pyro_sim_fire_count(void)
{
    return sim_fire_count;
}
#endif
