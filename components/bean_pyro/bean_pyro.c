// bean_pyro.c — the device-side pyro executor (SAF-01..SAF-08).
//
// pyro_logic.c already decides, purely and PC-tested, whether a channel may fire.
// This file is the only code in the image that touches a pyro pin, and it does the
// driving from exactly one dedicated task, so:
//   * only one channel is ever active at a time (SAF-04) — one task drives every pulse, one
//     request after another, so a second pulse can only start when the last one ended;
//   * the pulse always stops after the set duration even if the flight task hangs
//     (SAF-04) — the fire task runs one priority above the flight task and simply
//     drives the line back low;
//   * no unexpected path can leave a line high (SAF-01/SAF-02) — the pin is latched
//     low by io_lock_pyros(), the fire task releases it only to drive the pulse, and
//     re-applies the latch the moment the pulse is done.

#include "bean_pyro.h"
#include "pyro_logic.h"
#include "bean_context.h" // PIN_PYRO_*
#include <stdint.h>
#include <string.h>
#include <driver/gpio.h>
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_rom_crc.h"
#include "esp_rtc_time.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

const static char *TAG = "bean_pyro";

// One above the flight task (FLIGHT_TASK_PRIORITY 20), so a hung flight task cannot
// hold the line high. Core 1 with the flight; core 0 is for WiFi, lwIP and storage.
#define PYRO_FIRE_TASK_PRIORITY 21
#define PYRO_FIRE_TASK_CORE     1

// The four channels, low-to-high P0..P3.
// Device-only: the sim build never touches a pin (it records the request).
#ifndef BEAN_PYRO_SIM
static const gpio_num_t pyro_pins[PYRO_CHANNELS] = { PIN_PYRO_0, PIN_PYRO_1, PIN_PYRO_2, PIN_PYRO_3 };
#endif

// V5 (FSD 13.1): one slot per pyro channel, named by its channel number. The drogue (V3 path, fires
// at the apogee), the main parachute of a dual deploy (V4, on the altitude decision below it), the
// back-up and the free actions each use the slot of their own channel. Every slot has its own
// SAF-04 "fired in this session" latch. A channel has one function, so it never needs two slots.
static pyro_set_t slots;
static QueueHandle_t fire_queue; // fire requests, depth PYRO_CHANNELS: at most one per channel
static TaskHandle_t fire_task_handle;
static portMUX_TYPE slot_lock = portMUX_INITIALIZER_UNLOCKED; // the slots and their results
static bool pyro_ready        = false; // false until init succeeded; SAFE if false

typedef struct
{
    int channel;
    int pulse_ms;
    bool recovery; // drogue, main or back-up; false for a free action
    pyro_fire_t fire; // delay (apogee_lock_s / apogee_delay_s) and session
} pyro_request_t;

// ACT-04: a parachute never waits for a free action. A free action is only taken when nothing else is on its way, so
// it is never queued in front of a parachute, and its pulse is cut short when a parachute is due meanwhile.
// Both change under slot_lock
static int requests_open; // taken by the executor, until the end of the pulse
static uint64_t
  recovery_due[PYRO_CHANNELS]; // of the parachute requests that the fire task has not picked up yet, 0 = none

// What became of the last request of each channel, for the flight task
typedef struct
{
    pyro_reason_t reason;
    uint64_t at_us;
} pyro_result_t;
#define NO_REQUEST { .reason = PYRO_NOT_ARMED }
static pyro_result_t results[PYRO_CHANNELS] = { NO_REQUEST, NO_REQUEST, NO_REQUEST, NO_REQUEST };

// Copy of every slot for a reset in flight (FL-12). Written in turn, so a reset during a write leaves the previous
// one. RTC memory keeps its content over a reset, not over a power loss
typedef struct
{
    uint32_t crc;
    uint32_t count;
    pyro_set_t slots; // one slot per pyro channel
    uint64_t fired_rtc_us[PYRO_CHANNELS];
} kept_t;
RTC_NOINIT_ATTR static kept_t kept[2];
static uint32_t kept_count;
static uint64_t fired_rtc_us[PYRO_CHANNELS];

static uint32_t kept_crc(const kept_t *k)
{
    return esp_rom_crc32_le(0x71, (const uint8_t *)k + sizeof(k->crc), sizeof(*k) - sizeof(k->crc));
}

// Under slot_lock, after every change of a slot. For a fire this is done before the pulse starts, so a brownout by
// the pulse can never fire the same channel again
static void keep_slots(void)
{
    kept_t *k = &kept[++kept_count & 1];
    memset(k, 0, sizeof(*k)); // padding too, for the CRC
    k->count           = kept_count;
    k->slots           = slots;
    k->fired_rtc_us[0] = fired_rtc_us[0];
    k->fired_rtc_us[1] = fired_rtc_us[1];
    k->fired_rtc_us[2] = fired_rtc_us[2];
    k->fired_rtc_us[3] = fired_rtc_us[3];
    k->crc             = kept_crc(k);
}

// A simulated flight never drives real pins, on USB or on the battery
static bool on_bench(void)
{
#if defined(BEAN_FLIGHT_SIM) && !defined(BEAN_PYRO_SIM)
    return true;
#else
    return false;
#endif
}

#ifdef BEAN_PYRO_SIM
// Instead of driving the GPIO, record what would have been driven.
static int sim_last_channel = -1;
static int sim_last_pulse   = -1;
static int sim_fire_count   = 0;
#endif

// The only place a pyro pin is ever driven. Runs on the dedicated fire task.
// Device-only: the sim build records the request instead of touching a pin.
#ifndef BEAN_PYRO_SIM
static bool parachute_due(void)
{
    uint64_t now = (uint64_t)esp_timer_get_time();
    bool due     = false;
    taskENTER_CRITICAL(&slot_lock);
    for (int i = 0; i < PYRO_CHANNELS; i++)
    {
        due |= recovery_due[i] != 0 && now >= recovery_due[i] && slots.ch[i].armed;
    }
    taskEXIT_CRITICAL(&slot_lock);
    return due;
}

static void pyro_drive(int channel, int pulse_ms, bool recovery)
{
    gpio_num_t pin = pyro_pins[channel];
    // The pin is already output + pulled low + latched low (io_lock_pyros); the
    // register was written low before it became an output, so releasing the latch
    // to drive it can never spike it high by accident.
    gpio_hold_dis(pin);
    gpio_set_level(pin, 1); // fire is high (SAF-01)
    if (recovery)
    {
        vTaskDelay(pdMS_TO_TICKS(pulse_ms));
    }
    else
    { // ACT-04: make way for a parachute, but not before the shortest pulse the settings allow
        const TickType_t whole = pdMS_TO_TICKS(pulse_ms), least = pdMS_TO_TICKS(PYRO_PULSE_MIN_MS);
        for (TickType_t t = 0; t < whole && (t < least || !parachute_due()); t++)
        {
            vTaskDelay(1);
        }
    }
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
            continue; // never drive an unknown pin (SAF-01). request_fire() never queues one
        taskENTER_CRITICAL(&slot_lock);
        if (req.recovery)
            recovery_due[req.channel] = 0;
        taskEXIT_CRITICAL(&slot_lock);

        // One channel at a time (SAF-04): this task handles one request at a time, for the whole
        // delay plus pulse, so a second pulse can only start after the last one has ended.
        // Disarm and landing are checked every tick until the pulse starts
        pyro_logic_t *slot = &slots.ch[req.channel];
        pyro_reason_t reason;
        while (1)
        {
            bool bench   = on_bench();
            uint64_t now = (uint64_t)esp_timer_get_time(), rtc = esp_rtc_get_time_us();
            taskENTER_CRITICAL(&slot_lock);
            reason = pyro_fire_step(&req.fire, slot, bench, now);
            if (reason == PYRO_FIRED)
            {
                fired_rtc_us[req.channel] = rtc;
                keep_slots();
            }
            if (reason != PYRO_PENDING && reason != PYRO_CANCELLED)
            { // a cancelled request was already reported by the disarm
                results[req.channel] = (pyro_result_t){ .reason = reason, .at_us = now };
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
            pyro_drive(req.channel, req.pulse_ms, req.recovery);
#endif
        }
        taskENTER_CRITICAL(&slot_lock);
        requests_open--;
        taskEXIT_CRITICAL(&slot_lock);
    }
}

esp_err_t bean_pyro_init(void)
{
    pyro_set_init(&slots);
    fire_queue = xQueueCreate(PYRO_CHANNELS, sizeof(pyro_request_t));
    if (fire_queue == NULL)
    {
        ESP_LOGE(TAG, "Queue create failed; pyro stays SAFE (SAF-02)");
        return ESP_FAIL;
    }
    if (xTaskCreatePinnedToCore(
          fire_task, "pyro_fire", 2560, NULL, PYRO_FIRE_TASK_PRIORITY, &fire_task_handle, PYRO_FIRE_TASK_CORE) !=
        pdPASS)
    {
        ESP_LOGE(TAG, "Fire task create failed; pyro stays SAFE (SAF-02)");
        vQueueDelete(fire_queue);
        fire_queue = NULL;
        return ESP_FAIL;
    }
    pyro_ready = true;
    ESP_LOGI(TAG, "Pyro executor ready: fire task core %d prio %d", PYRO_FIRE_TASK_CORE, PYRO_FIRE_TASK_PRIORITY);
    return ESP_OK;
}

bool bean_pyro_resume(bool in_flight, float outage_s)
{
    uint64_t now = (uint64_t)esp_timer_get_time(), rtc = esp_rtc_get_time_us();
    bool armed = false;
    taskENTER_CRITICAL(&slot_lock);
    const kept_t *best = NULL;
    for (int i = 0; in_flight && pyro_ready && i < 2; i++)
    {
        if (kept[i].count != 0 && kept[i].crc == kept_crc(&kept[i]) &&
            (best == NULL || (int32_t)(kept[i].count - best->count) > 0))
        {
            best = &kept[i];
        }
    }
    if (best != NULL)
    {
        kept_count = best->count;
        for (int i = 0; i < PYRO_CHANNELS; i++)
        {
            pyro_logic_t *slot = &slots.ch[i];
            pyro_logic_resume(slot, &best->slots.ch[i], outage_s);
            armed |= slot->armed;
            if (slot->fired)
            {
                fired_rtc_us[i] = best->fired_rtc_us[i];
                uint64_t ago    = rtc >= fired_rtc_us[i] ? rtc - fired_rtc_us[i] : 0;
                // Can lie before the zero of the new clock and then wraps around: only use differences (FL-09)
                results[i] = (pyro_result_t){ .reason = PYRO_FIRED, .at_us = now - ago };
            }
        }
        keep_slots();
    }
    else
    {
        memset(kept, 0, sizeof(kept));
    }
    taskEXIT_CRITICAL(&slot_lock);
    return armed;
}

bool bean_pyro_can_arm(const bool used[PYRO_CHANNELS], int pulse_ms)
{
    if (!pyro_ready)
        return false;
    taskENTER_CRITICAL(&slot_lock);
    bool ok = pyro_set_can_arm(&slots, used, pulse_ms);
    taskEXIT_CRITICAL(&slot_lock);
    return ok;
}

// Every channel this flight needs, or none: a dual deploy never flies with only one of them armed
bool bean_pyro_arm_flight(const bool used[PYRO_CHANNELS], int pulse_ms)
{
    if (!pyro_ready)
        return false;
    taskENTER_CRITICAL(&slot_lock);
    bool ok = pyro_set_arm(&slots, used, pulse_ms);
    keep_slots();
    taskEXIT_CRITICAL(&slot_lock);
    return ok;
}

void bean_pyro_disarm(void)
{
    if (!pyro_ready)
        return;
    taskENTER_CRITICAL(&slot_lock);
    pyro_set_disarm(&slots);
    for (int i = 0; i < PYRO_CHANNELS; i++)
    {
        if (results[i].reason == PYRO_PENDING)
            results[i].reason = PYRO_CANCELLED;
    }
    keep_slots();
    taskEXIT_CRITICAL(&slot_lock);
}

// Non-blocking: never stall the flight. The fire task does the waiting and the latch.
static pyro_reason_t request_fire(int channel, bool recovery_set, bool apogee_gate, uint32_t delay_ms, bool recovery)
{
    if (!pyro_ready || channel < 0 || channel >= PYRO_CHANNELS)
        return PYRO_BAD_CONFIG;
    const pyro_context_t ctx = {
        .recovery_set     = recovery_set,
        .flight_confirmed = true, // the flight only calls this in a confirmed flight
        .at_apogee        = apogee_gate,
    };
    pyro_request_t req = { .channel = channel, .recovery = recovery };
    uint64_t now       = (uint64_t)esp_timer_get_time();
    taskENTER_CRITICAL(&slot_lock);
    pyro_reason_t reason;
    if (results[channel].reason == PYRO_PENDING)
    {
        reason = PYRO_BUSY; // a request of this channel is already on its way: never two pulses (SAF-04)
    }
    else if (!recovery && requests_open > 0)
    {
        reason = PYRO_BUSY; // ACT-04: a free action never queues, the flight task asks again
    }
    else
    {
        pyro_logic_t *slot = &slots.ch[channel];
        reason             = pyro_fire_request(&req.fire, slot, &ctx, apogee_gate, now, delay_ms);
        req.pulse_ms       = slot->pulse_ms;
        if (reason == PYRO_PENDING)
        {
            results[channel].reason = PYRO_PENDING; // before the queue: the fire task preempts this one
            requests_open++;
            if (recovery)
                recovery_due[channel] = req.fire.due_us;
        }
    }
    taskEXIT_CRITICAL(&slot_lock);
    if (reason == PYRO_PENDING && xQueueSend(fire_queue, &req, 0) != pdPASS)
    {
        taskENTER_CRITICAL(&slot_lock);
        requests_open--;
        recovery_due[channel] = 0;
        if (results[channel].reason == PYRO_PENDING) // the flight task asks again
            results[channel].reason = PYRO_BUSY;
        taskEXIT_CRITICAL(&slot_lock);
        return PYRO_BUSY;
    }
    return reason;
}

pyro_reason_t bean_pyro_on_apogee(int channel, bool recovery_set, uint32_t delay_ms)
{
    // The drogue (or the only parachute) fires at the confirmed apogee (SAF-03)
    return request_fire(channel, recovery_set, true, delay_ms, true);
}

pyro_reason_t bean_pyro_on_main(int channel, bool dual_set, uint32_t delay_ms)
{
    // The main parachute fires on its altitude decision: the apogee gate does not apply
    return request_fire(channel, dual_set, false, delay_ms, true);
}

pyro_reason_t bean_pyro_fire(int channel, bool recovery_set, uint32_t delay_ms, bool backup)
{
    // V5 (FSD 13.1): the back-up of a parachute (ACT-10) and a free action on a pyro channel
    // (ACT-02, ACT-03). The flight decided the moment, so there is no phase gate here; every other
    // SAF gate is the same as for a parachute: recovery set, armed, confirmed, not fired before.
    return request_fire(channel, recovery_set, false, delay_ms, backup);
}

pyro_reason_t bean_pyro_result(int channel, uint64_t *at_us)
{
    if (channel < 0 || channel >= PYRO_CHANNELS)
        return PYRO_BAD_CONFIG;
    taskENTER_CRITICAL(&slot_lock);
    pyro_result_t r = results[channel];
    taskEXIT_CRITICAL(&slot_lock);
    if (at_us != NULL)
        *at_us = r.at_us;
    return r.reason;
}

pyro_state_t bean_pyro_channel_state(int channel)
{
    if (!pyro_ready || channel < 0 || channel >= PYRO_CHANNELS)
        return PYRO_STATE_SAFE;
    return pyro_logic_state(&slots.ch[channel]);
}

pyro_state_t bean_pyro_state(void)
{
    if (!pyro_ready)
        return PYRO_STATE_SAFE;
    // The worst of the slots: FIRED > ARMED > SAFE, so a fired main reads as FIRED
    // even while the drogue slot still shows ARMED.
    return pyro_set_state(&slots);
}

bool bean_pyro_fired(void)
{
    if (!pyro_ready)
        return false;
    return pyro_set_any_fired(&slots);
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
