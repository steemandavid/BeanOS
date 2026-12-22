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
#include "esp_timer.h"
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
static portMUX_TYPE    slot_lock = portMUX_INITIALIZER_UNLOCKED; // both slots and their results
static bool            pyro_ready = false; // false until init succeeded; SAFE if false

typedef struct
{
    int channel;
    int pulse_ms;
    pyro_fire_t fire; // delay (apogee_lock_s / apogee_delay_s), USB check and session
    bool main_slot;
} pyro_request_t;

// What became of the last request of each slot, for the flight task
typedef struct
{
    pyro_reason_t reason;
    uint64_t at_us;
} pyro_result_t;
static pyro_result_t results[2] = { { .reason = PYRO_NOT_ARMED }, { .reason = PYRO_NOT_ARMED } }; // drogue, main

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
        // Disarm, landing and USB are checked every tick until the pulse starts. A high USB reading
        // postpones the fire; it does not cancel it at once (SAF-02, M1).
        pyro_logic_t *slot = req.main_slot ? &py_main : &py;
        pyro_reason_t reason;
        while (1)
        {
            bool usb     = bean_battery_is_usb_powered();
            uint64_t now = (uint64_t)esp_timer_get_time();
            taskENTER_CRITICAL(&slot_lock);
            reason = pyro_fire_step(&req.fire, slot, usb, now);
            if (reason != PYRO_PENDING && reason != PYRO_CANCELLED)
            { // a cancelled request was already reported by the disarm
                results[req.main_slot] = (pyro_result_t){ .reason = reason, .at_us = now };
            }
            taskEXIT_CRITICAL(&slot_lock);
            if (reason != PYRO_PENDING)
                break;
            vTaskDelay(1);
        }
        if (reason == PYRO_FIRED)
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

bool bean_pyro_can_arm(bool dual, int channel, int main_channel, int pulse_ms)
{
    if (!pyro_ready)
        return false;
    taskENTER_CRITICAL(&slot_lock);
    bool ok = pyro_flight_can_arm(&py, &py_main, dual, channel, main_channel, pulse_ms);
    taskEXIT_CRITICAL(&slot_lock);
    return ok;
}

// Both slots of a flight, or none: a dual deploy never flies with only one of them armed.
bool bean_pyro_arm_flight(bool dual, int channel, int main_channel, int pulse_ms)
{
    if (!pyro_ready)
        return false;
    taskENTER_CRITICAL(&slot_lock);
    bool ok = pyro_flight_can_arm(&py, &py_main, dual, channel, main_channel, pulse_ms) &&
              pyro_logic_arm(&py, channel, pulse_ms) &&
              (!dual || pyro_logic_arm(&py_main, main_channel, pulse_ms));
    taskEXIT_CRITICAL(&slot_lock);
    return ok;
}

void bean_pyro_disarm(void)
{
    if (!pyro_ready)
        return;
    taskENTER_CRITICAL(&slot_lock);
    pyro_logic_disarm(&py);
    pyro_logic_disarm(&py_main);
    for (int i = 0; i < 2; i++)
    {
        if (results[i].reason == PYRO_PENDING)
            results[i].reason = PYRO_CANCELLED;
    }
    taskEXIT_CRITICAL(&slot_lock);
}

// Non-blocking: never stall the flight. The fire task does the waiting, the USB check and the latch.
static pyro_reason_t request_fire(bool main_slot, bool recovery_set, uint32_t delay_ms)
{
    if (!pyro_ready)
        return PYRO_NOT_ARMED;
    const pyro_context_t ctx = {
        .recovery_set     = recovery_set,
        .flight_confirmed = true, // the flight only calls this after a confirmed apogee
        .at_apogee        = !main_slot,
    };
    pyro_logic_t *slot = main_slot ? &py_main : &py;
    pyro_request_t req = { .main_slot = main_slot };
    uint64_t now       = (uint64_t)esp_timer_get_time();
    taskENTER_CRITICAL(&slot_lock);
    pyro_reason_t reason = pyro_fire_request(&req.fire, slot, &ctx, main_slot, now, delay_ms);
    req.channel          = slot->channel;
    req.pulse_ms         = slot->pulse_ms;
    if (reason == PYRO_PENDING)
        results[main_slot].reason = PYRO_PENDING; // before the queue: the fire task preempts this one
    taskEXIT_CRITICAL(&slot_lock);
    if (reason == PYRO_PENDING && xQueueSend(fire_queue, &req, 0) != pdPASS)
        return PYRO_BUSY;
    return reason;
}

pyro_reason_t bean_pyro_on_apogee(bool recovery_set, uint32_t delay_ms)
{
    return request_fire(false, recovery_set, delay_ms);
}

pyro_reason_t bean_pyro_on_main(bool dual_set, uint32_t delay_ms)
{
    return request_fire(true, dual_set, delay_ms);
}

pyro_reason_t bean_pyro_result(bool main_slot, uint64_t *at_us)
{
    taskENTER_CRITICAL(&slot_lock);
    pyro_result_t r = results[main_slot];
    taskEXIT_CRITICAL(&slot_lock);
    if (at_us != NULL)
        *at_us = r.at_us;
    return r.reason;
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
