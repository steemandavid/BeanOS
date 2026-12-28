#include "bean_flight.h"
#include "attitude.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bean_altimeter.h"
#include "bean_battery.h"
#include "bean_bits.h"
#include "bean_pyro.h"
#include "bean_imu.h"
#include "bean_ota.h"
#include "bean_servo.h"
#include "bean_signals.h"
#include "bean_storage.h"
#include "act_logic.h"
#include "act_run.h"
#include "driver/gptimer.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_rom_crc.h"
#include "esp_rtc_time.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "flight_log.h"
#include "flight_recorder.h"
#include "flight_sim.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#define FLIGHT_TASK_PRIORITY 20
#define FLIGHT_TASK_CORE     1 // WiFi, lwip and the recorder run on core 0

#define SAMPLE_HZ         400
#define SAMPLES_PER_RUN   4 // the flight logic runs at 100 Hz
#define BARO_SLOW_RUNS    5 // 20 Hz
#define ESTIMATE_RUNS     10 // 10 Hz
#define BATTERY_RUNS      100 // 1 Hz
#define PYRO_HOLD_STEP_US 10000 // SAF-06: one flight-logic run = 10 ms, the dt fed to the auto-arm hold

#define PRE_LAUNCH_US  3050000 // LOG-03
#define FAST_AFTER_US  3000000 // after apogee
#define FAST_LIMIT_US  60000000 // LOG-08
#define SENSOR_FAILED  40 // failed reads in a row
#define SENSOR_RETRY   40 // after that, try only every n-th time: a dead bus costs up to 20 ms per try
#define SENSOR_STUCK   10 // FL-13: a try that waited for the bus counts for this many, so it stops after 80 ms
#define STUCK_US       5000
#define GYRO_LIMIT_RAW 32000
#define FREE_REFUSE_KB 150
#define FREE_WARN_KB   1200
#define BATTERY_MIN_MV 3500
#define TILT_WARN_DEG  PYRO_ARM_MAX_TILT_DEG // FL-16: the 20 deg of FSD 264, single-sourced in pyro_logic.h
#define STABLE_SECONDS 3
#define STABLE_PA      12.0f // 1 m
#define DEG            0.0174532925f

static const char TAG[] = "BEAN_FLIGHT";

typedef struct
{
    flight_config_t logic;
    int fast_hz, slow_hz;
    bool auto_arm;
    // pyro / recovery (V3): which channel fires, with which pulse, and when
    bool recovery_single; // true when flight.recovery is "single" (one parachute flies)
    int apogee_channel; // 0..3, the configured apogee channel
    // pyro / recovery (V4): the dual deploy
    bool recovery_dual; // true when flight.recovery is "dual" (drogue + main)
    float main_altitude_m; // 50..500, the main parachute altitude (FL-08)
    int main_channel; // 0..3, the configured main parachute channel
    bool fl17; // FL-17 (FSD 265): fire the main on fast descent 3 s after the drogue; default off
    int pulse_ms; // 100..2000, the configured pulse
    int apogee_lock_s; // 0..30, min seconds since launch before the pyro may fire
    int apogee_delay_s; // 0..5, seconds to wait after apogee before the pyro fires
    bool auto_arm_pyros; // SAF-06: auto-arm the pyros after 30 s still and upright
    // V5 (FSD 13.1): the six channel functions of this flight, and the pyro channels they let fire
    act_cfg_t act[ACT_CHANNELS]; // drogue, main, back-up and free actions, with trigger, delay and minimum altitude
    bool pyro_used[PYRO_CHANNELS]; // true for every P0..P3 with a function (only when there is a drogue)
} settings_t;

typedef enum
{
    REQUEST_NONE = 0,
    REQUEST_ARM,
    REQUEST_ARM_SLOW,
    REQUEST_DISARM, // an arm never replaces a waiting disarm
} request_t;

// Copy for a restart in flight. RTC memory keeps its content over a reset, not over a power loss
typedef struct
{
    uint32_t crc;
    uint32_t count;
    uint64_t rtc_us;
    uint32_t launch_tick;
    bool slow_only;
    uint64_t since_apogee_us; // from DESCENT or DROGUE on
    uint64_t saved_us; // esp_timer clock of this copy
    uint32_t tries; // starts that did not come far enough to save again
    act_t act; // what already triggered or fired, and since when
    settings_t settings; // a damaged conf.json must not change a flight that is under way
    flight_logic_t fl;
} saved_t;
RTC_NOINIT_ATTR static saved_t saved[2]; // written in turn, so one is always complete
#define RESUME_TRIES 3 // a crash loop must end

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED; // settings, status and request
static bean_context_t *context;
static TaskHandle_t flight_task_handle;
static settings_t settings;
static bean_flight_status_t status;
static volatile request_t request;
static uint32_t disarm_count; // a disarm during the checks of an arm cancels that arm
static bool arming_held; // an update or a restart is about to happen

// Only used by the flight task after init
static flight_logic_t fl;
static settings_t active;
static bool slow_only;
static bool interrupted;
static saved_t resume_copy;

// SAF-06: whether this ARMED session came from the auto path (service_task) or the manual path
// (web/serial). Written by arm() before it requests the state change; read by the flight task.
static bool pyro_arm_auto;
static pyro_auto_arm_t pyro_hold; // the 30 s still-and-upright hold; only the flight task touches it
static pyro_disarm_hold_t pyro_disarm; // SAF-10: the 5 s laid-down still hold; only the flight task touches it
static pyro_arm_code_t arm_code; // SAF-12: the pending 4-digit arm code the craft displays
static uint32_t save_count;
static uint64_t descent_us;
static uint64_t apogee_us; // not changed by a restart, may then lie before the zero of the clock
static bool resumed; // this flight went through a restart
static pyro_dual_t dual; // V4: the main-parachute decision; only the flight task touches it
// V5 (FSD 13.1): the per-channel decisions of this flight (the back-up and the free actions) and the
// request each pyro channel has pending. Only the flight task touches them.
static act_t act;
static act_run_t act_run;
static uint64_t main_us; // V4: when the main parachute fired, for the fast-logging window
typedef enum
{
    FIRE_IDLE = 0,
    FIRE_ASK, // hand the request to the pyro executor
    FIRE_WAIT, // accepted, wait for the result
} fire_step_t;
static fire_step_t drogue_step, main_step; // only the flight task touches these
static uint64_t drogue_due_us;
static bool drogue_before, main_before; // it fired before a restart: the log must not show a second pulse

static uint32_t launch_tick;
static uint32_t tick_offset; // after a restart the log continues on the clock of before

static uint32_t ticks(uint64_t us)
{
    return (uint32_t)(us / FLOG_TICK_US) + tick_offset;
}

bool bean_flight_in_flight(flight_state_t state)
{
    return state >= FLIGHT_STATE_ASCENT && state <= FLIGHT_STATE_MAIN;
}

bool bean_flight_file_active(const char *name)
{
    return recorder_file_active(name);
}

/* ---------- restart in flight ---------- */

static uint32_t saved_crc(const saved_t *s)
{
    return esp_rom_crc32_le(0x5B, (const uint8_t *)s + sizeof(s->crc), sizeof(*s) - sizeof(s->crc));
}

static void save_state(void)
{
    saved_t *s = &saved[++save_count & 1];
    memset(s, 0, sizeof(*s)); // padding too, for the CRC
    s->count           = save_count;
    s->rtc_us          = esp_rtc_get_time_us();
    s->launch_tick     = launch_tick;
    s->slow_only       = slow_only;
    s->saved_us        = (uint64_t)esp_timer_get_time();
    s->since_apogee_us = s->saved_us - apogee_us;
    s->act             = act;
    s->settings        = active;
    s->fl              = fl;
    s->crc             = saved_crc(s);
}

static void forget_state(void)
{
    memset(saved, 0, sizeof(saved));
}

bool bean_flight_interrupted(void)
{
    static bool checked = false;
    if (checked)
    {
        return interrupted;
    }
    checked = true;
    if (esp_reset_reason() != ESP_RST_POWERON && !flight_sim_power_loss())
    {
        const saved_t *best = NULL;
        for (int i = 0; i < 2; i++)
        {
            if (saved[i].count != 0 && saved[i].crc == saved_crc(&saved[i]) &&
                (best == NULL || (int32_t)(saved[i].count - best->count) > 0))
            {
                best = &saved[i];
            }
        }
        if (best != NULL && esp_rtc_get_time_us() >= best->rtc_us && best->tries < RESUME_TRIES)
        {
            resume_copy = *best;
            interrupted = true;
        }
    }
    forget_state();
    if (interrupted)
    { // A second reset during this start may continue too, but a crash loop must not resume the same moment for ever
        saved[0] = resume_copy;
        saved[0].tries++;
        saved[0].crc = saved_crc(&saved[0]);
    }
    return interrupted;
}

/* ---------- settings and status ---------- */

// V5 (ACT-01/ACT-02): the "act" group names a function, trigger, delay and minimum
// altitude per channel. Map the stored value strings to the act layer's enums; an
// unknown or missing value is OFF (safe) so a value that slipped past config_rules
// can never name a channel it does not mean.
static act_fn_t act_fn_of(const cJSON *item)
{
    if (cJSON_IsString(item))
    {
        const char *s = item->valuestring;
        if (strcmp(s, "drogue") == 0)
            return ACT_FN_DROGUE;
        if (strcmp(s, "main") == 0)
            return ACT_FN_MAIN;
        if (strcmp(s, "backup") == 0)
            return ACT_FN_BACKUP;
        if (strcmp(s, "free") == 0)
            return ACT_FN_FREE;
    }
    return ACT_FN_OFF;
}

static act_trigger_t act_trig_of(const cJSON *item)
{
    if (cJSON_IsString(item))
    {
        const char *s = item->valuestring;
        if (strcmp(s, "burnout") == 0)
            return ACT_TRIG_BURNOUT;
        if (strcmp(s, "apogee") == 0)
            return ACT_TRIG_APOGEE;
        if (strcmp(s, "altitude_up") == 0)
            return ACT_TRIG_ALT_UP;
        if (strcmp(s, "altitude_down") == 0)
            return ACT_TRIG_ALT_DOWN;
        if (strcmp(s, "landing") == 0)
            return ACT_TRIG_LANDED;
    }
    return ACT_TRIG_START;
}

// The six channel configs from the "act" group (V5 part 4). act_deploy needs only the
// function; the trigger, delay and minimum altitude are for the free actions (V5 part 5)
// and the servos. A missing group or channel is OFF (safe).
static void act_cfgs_from_store(act_cfg_t *cfgs)
{
    static const char *chans[ACT_CHANNELS] = { "p0", "p1", "p2", "p3", "s0", "s1" };
    const cJSON *group                     = cJSON_GetObjectItem(config_store_get(), "act");
    for (int i = 0; i < ACT_CHANNELS; i++)
    {
        cfgs[i]            = (act_cfg_t){ ACT_FN_OFF, ACT_TRIG_START, 0, 0.0f, ACT_BACKUP_DROGUE };
        const cJSON *ch    = cJSON_GetObjectItem(group, chans[i]);
        cfgs[i].fn         = act_fn_of(cJSON_GetObjectItem(ch, "function"));
        cfgs[i].trig       = act_trig_of(cJSON_GetObjectItem(ch, "trigger"));
        const cJSON *delay = cJSON_GetObjectItem(ch, "delay_s");
        if (cJSON_IsNumber(delay) && delay->valueint >= 0 && delay->valueint <= 60)
            cfgs[i].delay_ms = (uint32_t)delay->valueint * 1000u;
        const cJSON *alt = cJSON_GetObjectItem(ch, "min_altitude_m");
        if (cJSON_IsNumber(alt) && alt->valuedouble >= 0.0 && alt->valuedouble <= 1000.0)
            cfgs[i].min_alt_m = (float)alt->valuedouble;
        // ACT-10: which parachute a back-up backs up. A missing or unknown value is the drogue (the default)
        const cJSON *of = cJSON_GetObjectItem(ch, "backup_of");
        cfgs[i].backup_of =
          cJSON_IsString(of) && strcmp(of->valuestring, "main") == 0 ? ACT_BACKUP_MAIN : ACT_BACKUP_DROGUE;
    }
}

// ACT-05: the servo rest position, the active (free action) position and the motion time, per servo
// channel. bean_servo_set_cfg clamps, so even a hand-edited conf.json yields a safe position. A
// missing group, channel or key falls back to the servo defaults. This is dropped while the servo
// wrapper is not ready yet: main calls bean_servo_init() before bean_flight_init() for that reason.
static void servo_cfgs_from_store(void)
{
    static const char *chans[SERVO_CHANNELS] = { "s0", "s1" };
    const cJSON *group                       = cJSON_GetObjectItem(config_store_get(), "act");
    for (int i = 0; i < SERVO_CHANNELS; i++)
    {
        const cJSON *ch     = cJSON_GetObjectItem(group, chans[i]);
        const cJSON *rest   = cJSON_GetObjectItem(ch, "rest_us");
        const cJSON *moved  = cJSON_GetObjectItem(ch, "active_us");
        const cJSON *motion = cJSON_GetObjectItem(ch, "motion_ms");
        bean_servo_set_cfg(i,
                           cJSON_IsNumber(rest) ? (int32_t)rest->valuedouble : SERVO_REST_DEFAULT_US,
                           cJSON_IsNumber(moved) ? (int32_t)moved->valuedouble : SERVO_ACTIVE_DEFAULT_US,
                           cJSON_IsNumber(motion) ? (uint32_t)motion->valuedouble : SERVO_MOTION_DEFAULT_MS);
    }
}

void bean_flight_load_settings(void)
{
    settings_t s = {
        .logic = flight_logic_default_config(), .fast_hz = 400, .slow_hz = 25, .pulse_ms = PYRO_PULSE_DEFAULT_MS
    };
    const cJSON *section = cJSON_GetObjectItem(config_store_get(), "flight");
    const cJSON *item    = cJSON_GetObjectItem(section, "launch_accel_g");
    if (cJSON_IsNumber(item))
    {
        s.logic.launch_accel_g = (float)item->valuedouble;
    }
    item = cJSON_GetObjectItem(section, "imu_fast_hz");
    if (cJSON_IsNumber(item) && item->valueint > 0 && SAMPLE_HZ % item->valueint == 0)
    {
        s.fast_hz = item->valueint;
    }
    item = cJSON_GetObjectItem(section, "imu_slow_hz");
    if (cJSON_IsNumber(item) && item->valueint > 0 && SAMPLE_HZ % item->valueint == 0)
    {
        s.slow_hz = item->valueint;
    }
    s.auto_arm = cJSON_IsTrue(cJSON_GetObjectItem(section, "auto_arm_on_boot"));

    // V5 (ACT-01): the drogue and main channels come from the per-channel "act" group,
    // not the old flight.recovery fields (removed in config version 4). The drogue is
    // the apogee slot and the main follows it (FL-08): a main without one is no deploy and never
    // fires. Any pyro channel with a function makes it a pyro flight (B25), see act_used_pyros().
    act_cfg_t act_cfgs[ACT_CHANNELS];
    act_cfgs_from_store(act_cfgs);
    act_deploy_t deploy = act_deploy(act_cfgs);
    s.recovery_single   = deploy.has_pyros && !deploy.dual;
    s.recovery_dual     = deploy.dual;
    s.apogee_channel    = deploy.drogue_ch; // -1 only when !has_pyros, then never used
    s.main_channel      = deploy.main_ch; // -1 only when !dual, then never used
    s.main_altitude_m   = PYRO_DUAL_MAIN_ALT_DEFAULT_M;
    item                = cJSON_GetObjectItem(section, "main_altitude_m");
    if (cJSON_IsNumber(item) && item->valuedouble >= PYRO_DUAL_MAIN_ALT_MIN_M &&
        item->valuedouble <= PYRO_DUAL_MAIN_ALT_MAX_M)
    {
        s.main_altitude_m = (float)item->valuedouble;
    }
    // V5 part 5: the same six configs decide which pyro channels may fire: the drogue, the main, the
    // back-up and the free actions. Any of them makes it a pyro flight (B25, SAF-03).
    memcpy(s.act, act_cfgs, sizeof(s.act));
    act_used_pyros(act_cfgs, s.pyro_used);
    servo_cfgs_from_store(); // ACT-05: the servo positions and motion time follow the same save
    s.fl17 = cJSON_IsTrue(cJSON_GetObjectItem(section, "fl17")); // FL-17 (FSD 265): default off
    item   = cJSON_GetObjectItem(section, "pulse_ms");
    if (cJSON_IsNumber(item) && item->valueint >= PYRO_PULSE_MIN_MS && item->valueint <= PYRO_PULSE_MAX_MS)
    {
        s.pulse_ms = item->valueint;
    }
    item = cJSON_GetObjectItem(section, "apogee_lock_s");
    if (cJSON_IsNumber(item) && item->valueint >= 0 && item->valueint <= 30)
    {
        s.apogee_lock_s = item->valueint;
    }
    item = cJSON_GetObjectItem(section, "apogee_delay_s");
    if (cJSON_IsNumber(item) && item->valueint >= 0 && item->valueint <= 5)
    {
        s.apogee_delay_s = item->valueint;
    }
    s.auto_arm_pyros = cJSON_IsTrue(cJSON_GetObjectItem(section, "auto_arm_pyros"));

    // B32 / OTA-07: after an OTA update the confirm flag is pending, so auto-arm stays
    // off for this boot no matter what the settings say. The first settings save clears
    // the flag (save_and_use), after which auto-arm follows the settings again.
    if (bean_ota_confirm_pending())
    {
        s.auto_arm       = false;
        s.auto_arm_pyros = false;
    }

    taskENTER_CRITICAL(&lock);
    settings = s;
    taskEXIT_CRITICAL(&lock);
}

void bean_flight_get_status(bean_flight_status_t *out)
{
    recorder_stats_t rec;
    recorder_get_stats(&rec);
    taskENTER_CRITICAL(&lock);
    *out = status;
    taskEXIT_CRITICAL(&lock);
    out->dropped_records = rec.dropped;
    if (rec.write_failed)
    {
        out->problems |= BEAN_FAULT_STORAGE;
    }
}

void bean_flight_problem_text(uint32_t problems, char *text, size_t size)
{
    static const struct
    {
        uint32_t bit;
        const char *text;
    } names[] = {
        { BEAN_FAULT_IMU, "accelerometer or gyroscope not working" },
        { BEAN_FAULT_BARO, "barometer not working" },
        { BEAN_FAULT_STORAGE, "storage not working" },
        { BEAN_FAULT_BATTERY, "battery below 3.5 V" },
        { BEAN_FAULT_SPACE, "less than 150 kB free, delete flights" },
        { BEAN_FAULT_GROUND, "ground level not ready, wait a few seconds and keep the rocket still" },
        { BEAN_FAULT_PYRO, "pyros cannot be armed: already fired or not working, restart the device" },
        { BEAN_FAULT_CONFIG, "settings were damaged or repaired, check and save them first" },
        { BEAN_WARN_SPACE, "less than 1.2 MB free, a very long flight may not fit" },
        { BEAN_WARN_TILT, "more than 20 degrees from vertical, the LEDs must point up" },
        { BEAN_WARN_AUTO_PYRO, "automatic arming is not enabled for pyros, arm by hand" },
    };
    size_t n = 0;
    text[0]  = '\0';
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++)
    {
        if ((problems & names[i].bit) && n < size)
        {
            n += snprintf(text + n, size - n, "%s%s", n > 0 ? "; " : "", names[i].text);
        }
    }
}

/* ---------- flight task ---------- */

static bool IRAM_ATTR on_timer(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(flight_task_handle, &woken);
    return woken == pdTRUE;
}

static esp_err_t start_timer(void)
{ // called from the flight task, so the interrupt runs on its core
    gptimer_handle_t timer;
    const gptimer_config_t config = {
        .clk_src       = GPTIMER_CLK_SRC_DEFAULT,
        .direction     = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    const gptimer_alarm_config_t alarm = {
        .alarm_count                = 1000000 / SAMPLE_HZ,
        .flags.auto_reload_on_alarm = true,
    };
    const gptimer_event_callbacks_t callbacks = { .on_alarm = on_timer };
    ESP_RETURN_ON_ERROR(gptimer_new_timer(&config, &timer), TAG, "timer");
    ESP_RETURN_ON_ERROR(gptimer_set_alarm_action(timer, &alarm), TAG, "timer alarm");
    ESP_RETURN_ON_ERROR(gptimer_register_event_callbacks(timer, &callbacks, NULL), TAG, "timer callback");
    ESP_RETURN_ON_ERROR(gptimer_enable(timer), TAG, "timer enable");
    return gptimer_start(timer);
}

static void start_recording(uint64_t now, uint8_t flags)
{
    if (!(flags & 1))
    {
        launch_tick = ticks(now) - (uint32_t)((now - fl.launch_us) / FLOG_TICK_US);
    }
    flog_header_t h = {
        .mounting        = (int8_t)((fl.config.long_axis + 1) * (fl.config.up_sign < 0 ? -1 : 1)),
        .flags           = (uint8_t)(flags | (slow_only ? 2 : 0)),
        .accel_lsb       = bean_imu_accel_lsb(),
        .gyro_lsb        = bean_imu_gyro_lsb() * DEG,
        .ground_pressure = fl.ground_pressure,
        .launch_time     = launch_tick,
        .fast_hz         = (uint16_t)active.fast_hz,
        .slow_hz         = (uint16_t)active.slow_hz,
        .launch_accel_g  = fl.config.launch_accel_g,
    };
    strlcpy(h.firmware, esp_app_get_description()->version, sizeof(h.firmware));
    esp_read_mac(h.device_id, ESP_MAC_WIFI_STA);
    recorder_start(&h, ticks(now) - PRE_LAUNCH_US / FLOG_TICK_US);
}

// B25 (David, 2026-12-24): a pyro flight is any flight in which a pyro channel has a function. A free
// action alone counts, so every gate of FSD 8 applies to it (arm code, tilt, laid down, auto-arm option).
static bool has_pyros(const settings_t *s)
{
    for (int i = 0; i < PYRO_CHANNELS; i++)
    {
        if (s->pyro_used[i])
        {
            return true;
        }
    }
    return false;
}

// Why a flight with these settings may not be armed. Never arm a parachute flight that cannot fire (C2)
static uint32_t pyro_problems(const settings_t *s)
{
    if (!has_pyros(s))
    {
        return 0;
    }
    bool ok = bean_pyro_can_arm(s->pyro_used, s->pulse_ms);
    return (ok ? 0 : BEAN_FAULT_PYRO) | (s->auto_arm && !s->auto_arm_pyros ? BEAN_WARN_AUTO_PYRO : 0);
}

static bool arm_pyros(void)
{
    return bean_pyro_arm_flight(active.pyro_used, active.pulse_ms);
}

// Disarm the pyros and forget everything about this session: PRELAUNCH and LANDED
static void end_pyro_session(void)
{
    bean_pyro_disarm(); // SAF-05, also cancels a fire that still waits
    drogue_step = main_step = FIRE_IDLE;
    act_run_init(&act_run); // their pending requests read CANCELLED from now on
    resumed = false;
    pyro_auto_arm_reset(&pyro_hold);
    pyro_disarm_hold_reset(&pyro_disarm);
    pyro_dual_reset(&dual);
}

// An arming that failed or ended by itself: shown and sounded until the next arm or disarm
static void show_refused(uint32_t problems)
{
    taskENTER_CRITICAL(&lock);
    status.refused = true;
    status.problems |= problems;
    taskEXIT_CRITICAL(&lock);
}

// After a restart in flight: first a fresh height, and never on the ground
static bool may_fire(uint64_t now)
{
    return !resumed || pyro_resume_may_fire(
                         flight_logic_baro_ok(&fl), fl.baro_count >= FLIGHT_BARO_WINDOW, now - fl.resume_us, fl.h);
}

/* ---------- V5: the back-up and the free actions (FSD 13.1) ---------- */

// A fresh set of decisions for the six channel functions of this flight
static void start_act(void)
{
    act_init(&act, active.act);
    act_run_init(&act_run);
}

static act_phase_t act_phase_of(flight_state_t state)
{
    switch (state)
    {
    case FLIGHT_STATE_PRELAUNCH:
    case FLIGHT_STATE_ARMED:
        return ACT_PHASE_GROUND;
    case FLIGHT_STATE_LAUNCH:
    case FLIGHT_STATE_ASCENT:
        return ACT_PHASE_ASCENT;
    case FLIGHT_STATE_LANDED:
        return ACT_PHASE_LANDED;
    default:
        return ACT_PHASE_DESCENT;
    }
}

// What the act layer may see of the flight. confirmed from the confirmation (ASCENT) on, and it stays
// true after landing: the landing of a real flight belongs to a confirmed flight (ACT-03).
static act_ctx_t act_context(uint64_t now, bool recovery_active)
{
    act_ctx_t ctx = {
        .time_us         = now,
        .height_m        = fl.h,
        .phase           = act_phase_of(fl.state),
        .confirmed       = fl.state >= FLIGHT_STATE_ASCENT,
        .recovery_active = recovery_active,
        .height_ok       = flight_logic_baro_ok(&fl),
    };
    return ctx;
}

// LOG-01, LOG-05: in the flight log itself, because the notes for events.txt stay in memory until the landing. With a
// battery reading, to see what the pulse does to the supply (SAF-08)
static void log_pyro(int channel, act_fn_t fn, pyro_reason_t result, uint64_t now)
{
    uint8_t record[FLOG_MAX_RECORD];
    const flight_event_t e = {
        .type              = FLIGHT_EVENT_PYRO,
        .from              = (flight_state_t)channel,
        .to                = (flight_state_t)fn,
        .reason            = (flight_reason_t)result,
        .height            = fl.h,
        .velocity          = fl.v,
        .inertial_velocity = fl.vi,
        .baro_velocity     = fl.baro_velocity,
    };
    recorder_put(record, flog_event(record, ticks(now), &e));
    recorder_put(record, flog_battery(record, ticks(now), bean_battery_get_voltage_mv()));
}

// ACT-10 (B24): the drogue or the main fired, or should have fired and could not. Either way every
// back-up of it is due one second after that moment: when the pulse started, or now when it could not.
static void recovery_result(bool main, bool ok, uint64_t when_us)
{
    if (active.apogee_channel < 0)
    {
        return; // no drogue: there is no drogue fire for a back-up to follow
    }
    act_ctx_t ctx = act_context(when_us, false); // the moment the back-ups count from
    act_event(&act, &ctx, main ? ACT_EV_MAIN_FIRED : ACT_EV_DROGUE_FIRED);
}

// Every flight event the act layer waits for (ACT-02): start, burnout, apogee, landing, a false launch and
// a disarm. A restart is handled where the flight is resumed.
static void act_on_event(const flight_event_t *e, uint64_t now)
{
    act_ctx_t ctx = act_context(now, false);
    if (e->type == FLIGHT_EVENT_BURNOUT)
    {
        if (e->reason == FLIGHT_REASON_SENSOR_FAILED)
        { // Not a burnout: the accelerometer failed and the motor may still burn. The moment is unknown
            recorder_note("burnout not measured, its free actions are left out");
            return;
        }
        act_event(&act, &ctx, ACT_EV_BURNOUT);
        return;
    }
    if (e->type != FLIGHT_EVENT_STATE || e->reason == FLIGHT_REASON_RESTART)
    {
        return;
    }
    switch (e->to)
    {
    case FLIGHT_STATE_ARMED:
        if (e->from == FLIGHT_STATE_LAUNCH)
        {
            act_event(&act, &ctx, ACT_EV_FALSE_LAUNCH); // the flight is void: nothing may come of it
        }
        else
        {
            start_act(); // a new session on the ground
        }
        break;
    case FLIGHT_STATE_LAUNCH:
        act_event(&act, &ctx, ACT_EV_START);
        break;
    case FLIGHT_STATE_DESCENT:
    case FLIGHT_STATE_DROGUE:
        act_event(&act, &ctx, ACT_EV_APOGEE);
        break;
    case FLIGHT_STATE_LANDED:
        act_event(&act, &ctx, ACT_EV_LANDED); // before the pyros are disarmed: a pending pyro is consumed
        break;
    case FLIGHT_STATE_PRELAUNCH:
        act_event(&act, &ctx, ACT_EV_DISARM);
        break;
    default: // ASCENT and MAIN: no act trigger of their own
        break;
    }
}

// act_run_step lists what to ask of the executor and which pending request to read (act_run.h). Recovery
// has the right of way (ACT-04): a free action is not even listed while the drogue, the main or a back-up
// fire is asked or pending. Only the delay of the drogue runs inside the executor; a back-up and a free
// action are due when the act layer lists them. Servos move on their own gate (servo_allowed): a servo
// free action runs in a confirmed flight and after landing (ACT-03), and the servo layer decides per move.
static servo_phase_t servo_phase_of(flight_state_t state)
{
    if (state == FLIGHT_STATE_LANDED)
        return SERVO_PHASE_LANDED;
    if (bean_flight_in_flight(state))
        return SERVO_PHASE_INFLIGHT;
    return SERVO_PHASE_PRELAUNCH; // defensive: no move is listed on the ground anyway
}

static void poll_actions(uint64_t now)
{
    // A back-up counts from the moment its parachute fired: during its second, while its request is
    // pending, and while the drogue or the main is asked or pending
    bool recovery_active = drogue_step != FIRE_IDLE || main_step != FIRE_IDLE || act_backup_pending(&act);
    for (int i = 0; i < PYRO_CHANNELS && !recovery_active; i++)
    {
        recovery_active = act_run_waiting(&act_run, i) && act_cfg_of(&act, i)->fn == ACT_FN_BACKUP;
    }
    act_ctx_t ctx = act_context(now, recovery_active);
    // After a restart nothing fires before the height is fresh, and after landing no pyro fires at all
    // (SAF-03): the landing itself disarms them.
    bool allowed = bean_flight_in_flight(fl.state) && may_fire(now);
    // A servo may move in a confirmed flight and again after landing (ACT-03). The servo layer
    // decides per move (ACT-06); the pin drive itself stays gated off (FSD 703, O2/O15).
    bool servo_allowed = allowed || fl.state == FLIGHT_STATE_LANDED;
    act_run_cmd_t cmd[2 * ACT_RUN_CHANNELS + SERVO_CHANNELS];
    int n = act_run_step(&act_run, &act, &ctx, allowed, servo_allowed, cmd, (int)(sizeof(cmd) / sizeof(cmd[0])));
    for (int k = 0; k < n; k++)
    {
        int ch           = cmd[k].channel;
        const char *what = cmd[k].backup ? "back-up" : "free action";
        act_run_answer_t answer;
        pyro_reason_t reason;
        if (cmd[k].op == ACT_RUN_MOVE)
        {
            // A servo free action: the servo layer decides (ACT-03/ACT-06) and reports. A refusal
            // cannot change for this flight (a restart in flight, or the servo already moved), so
            // like a refused pyro it consumes the action instead of asking again every sample.
            bool moved = bean_servo_free_action(ch - ACT_PYRO_CHANNELS, servo_phase_of(fl.state));
            if (moved)
            {
                act_settled(&act, ch, true);
            }
            else
            {
                act_abandon(&act, ch);
            }
            recorder_note("servo S%d %s: %s", ch - ACT_PYRO_CHANNELS, what, moved ? "moved" : "refused");
            continue;
        }
        if (cmd[k].op == ACT_RUN_ASK)
        {
            reason = bean_pyro_fire(ch, has_pyros(&active), 0, cmd[k].backup);
            answer = act_run_asked(&act_run, &act, ch, reason);
        }
        else
        {
            reason = bean_pyro_result(ch, NULL);
            answer = act_run_polled(&act_run, &act, ch, reason);
        }
        if (answer != ACT_RUN_QUIET && answer != ACT_RUN_ACCEPTED && answer != ACT_RUN_BUSY)
        {
            log_pyro(ch, cmd[k].backup ? ACT_FN_BACKUP : ACT_FN_FREE, reason, now);
        }
        switch (answer)
        {
        case ACT_RUN_ACCEPTED:
            recorder_note("pyro P%d %s: taken", ch, what);
            break;
        case ACT_RUN_FIRED:
        case ACT_RUN_BENCH:
            recorder_note("pyro P%d %s: %s", ch, what, answer == ACT_RUN_FIRED ? "FIRED" : "USB (bench)");
            break;
        case ACT_RUN_ALREADY_FIRED:
            recorder_note("pyro P%d %s: already fired before a restart", ch, what);
            break;
        case ACT_RUN_ENDED:
            recorder_note("pyro P%d %s: ended without a pulse", ch, what);
            break;
        case ACT_RUN_BUSY:
            break; // again on the next run
        case ACT_RUN_REFUSED:
            recorder_note("pyro P%d %s refused, not asked again", ch, what);
            break;
        default:
            break;
        }
    }
}

static void poll_drogue(uint64_t now)
{
    if (drogue_step == FIRE_ASK)
    {
        // Asking about a pulse from before a restart does not have to wait: the clock of the main starts then (FL-09)
        if (!may_fire(now) && bean_pyro_result(active.apogee_channel, NULL) != PYRO_FIRED)
        {
            return;
        }
        uint32_t wait_ms = drogue_due_us > now ? (uint32_t)((drogue_due_us - now) / 1000) : 0;
        pyro_reason_t r  = bean_pyro_on_apogee(active.apogee_channel, has_pyros(&active), wait_ms);
        if (r == PYRO_BUSY)
        {
            return; // again on the next run
        }
        // Already fired: before a restart. The result tells when, so the main can follow
        drogue_step   = r == PYRO_PENDING || r == PYRO_ALREADY_FIRED ? FIRE_WAIT : FIRE_IDLE;
        drogue_before = r == PYRO_ALREADY_FIRED;
        recorder_note("pyro at apogee: %s, wait %u ms", pyro_reason_name(r), (unsigned)wait_ms);
        if (drogue_step == FIRE_IDLE)
        {
            log_pyro(active.apogee_channel, ACT_FN_DROGUE, r, now);
            recovery_result(false, false, now); // could not fire: its back-ups still follow (ACT-10)
            return;
        }
    }
    if (drogue_step != FIRE_WAIT)
    {
        return;
    }
    uint64_t at_us  = now;
    pyro_reason_t r = bean_pyro_result(active.apogee_channel, &at_us);
    if (r == PYRO_PENDING)
    {
        return;
    }
    drogue_step                = FIRE_IDLE;
    const pyro_reason_t report = drogue_before ? PYRO_ALREADY_FIRED : r;
    recorder_note("pyro drogue: %s", pyro_reason_name(report));
    log_pyro(active.apogee_channel, ACT_FN_DROGUE, report, now);
    if (r == PYRO_FIRED || r == PYRO_USB)
    { // FL-09 and FL-17 count from the real pulse. PYRO_USB only exists in a bench simulation
        pyro_dual_drogue_fired(&dual, at_us);
        recovery_result(false, true, at_us); // its back-ups follow one second after the pulse (ACT-10)
    }
    else
    {
        recovery_result(false, false, now);
    }
}

static void handle_event(uint64_t now)
{
    const flight_event_t *e = &fl.event;
    uint8_t record[FLOG_MAX_RECORD];
    bool state_change = e->type == FLIGHT_EVENT_STATE;

    act_on_event(e, now);
    if (state_change && e->to == FLIGHT_STATE_ARMED)
    {
        recorder_prepare();
        // The pyros were armed by handle_request(), or arm later on the auto path (SAF-06). A false
        // launch comes back here with its pyros still armed. A restart in flight does not come here.
        pyro_auto_arm_reset(&pyro_hold);
    }
    else if (state_change && e->to == FLIGHT_STATE_PRELAUNCH)
    {
        recorder_discard();
        end_pyro_session();
        bean_servo_session_init(); // ACT-06: a new session, the servo rests again before start
        if (e->reason != FLIGHT_REASON_USER)
        { // The flight logic gave up by itself, for example on a failed barometer
            show_refused(0);
        }
    }
    recorder_put(record, flog_event(record, ticks(now), e));
    if (!state_change)
    {
        return;
    }
    if (e->reason == FLIGHT_REASON_RESTART)
    {
        start_recording(now, 1);
    }
    else if (e->to == FLIGHT_STATE_LAUNCH)
    {
        start_recording(now, 0);
    }
    if (e->to == FLIGHT_STATE_DESCENT || e->to == FLIGHT_STATE_DROGUE)
    {
        descent_us = now;
        if (e->reason != FLIGHT_REASON_RESTART)
        {
            apogee_us = now;
        }
        // Apogee: fire the drogue, or the only parachute (SAF-03). The longest of two waits applies
        // (FSD 452/453): apogee_lock_s since launch, apogee_delay_s after the highest point. The
        // executor waits and fires; poll_drogue() hears what really happened. After a restart this asks again,
        // and the executor knows what already fired. Both times can then lie before the zero of the clock, so only
        // use differences.
        uint64_t lock_us         = (uint64_t)active.apogee_lock_s * 1000000ULL;
        uint64_t since_launch_us = now - fl.launch_us, since_apogee_us = now - apogee_us;
        uint64_t wait_lock_us  = (since_launch_us < lock_us) ? (lock_us - since_launch_us) : 0;
        uint64_t delay_us      = (uint64_t)active.apogee_delay_s * 1000000ULL;
        uint64_t wait_delay_us = (since_apogee_us < delay_us) ? (delay_us - since_apogee_us) : 0;
        uint64_t wait_us       = (wait_lock_us > wait_delay_us) ? wait_lock_us : wait_delay_us;
        if (active.apogee_channel >= 0) // without a drogue (a free action alone, B25) nothing fires here
        {
            drogue_due_us = now + wait_us;
            drogue_step   = FIRE_ASK;
            poll_drogue(now);
        }
    }
    else if (e->to == FLIGHT_STATE_LANDED)
    {
        end_pyro_session(); // a delayed drogue must never fire on the ground (SAF-03)
        recorder_finish();
    }
    if (e->to == FLIGHT_STATE_PRELAUNCH || e->to == FLIGHT_STATE_ARMED || e->to == FLIGHT_STATE_LANDED)
    {
        forget_state();
    }
    else
    {
        save_state();
    }
    if (e->to == FLIGHT_STATE_ARMED)
    {
        xEventGroupSetBits(context->system_event_group, BEAN_SYSTEM_ARMED);
    }
    else if (e->to == FLIGHT_STATE_PRELAUNCH || e->to == FLIGHT_STATE_LANDED)
    {
        xEventGroupClearBits(context->system_event_group, BEAN_SYSTEM_ARMED);
    }
    recorder_note("%s -> %s (%s), %.1f m, max %.1f m",
                  flight_logic_state_name(e->from),
                  flight_logic_state_name(e->to),
                  flight_logic_reason_name(e->reason),
                  e->height,
                  fl.max_height);
}

static void handle_request(uint64_t now)
{
    request_t r = request;
    if (r == REQUEST_NONE)
    {
        return;
    }
    bool event = false;
    if (r == REQUEST_DISARM && fl.state == FLIGHT_STATE_LANDED)
    { // Ready for the next flight: measure the pad from zero. Pyros that fired need a restart first
        end_pyro_session();
        bean_servo_session_init(); // flight_logic_init() raises no event, so the servo session needs its own hook
        flight_logic_init(&fl, &active.logic);
    }
    else if (r == REQUEST_DISARM)
    {
        event = flight_logic_disarm(&fl);
    }
    else if (fl.state == FLIGHT_STATE_PRELAUNCH)
    {
        taskENTER_CRITICAL(&lock);
        active                = settings;
        status.longest_gap_us = status.missed_samples = 0;
        taskEXIT_CRITICAL(&lock);
        fl.config = active.logic;
        slow_only = r == REQUEST_ARM_SLOW;
        // V4: the decision layer follows the config of THIS session (a resumed flight keeps its own).
        fl.dual = active.recovery_dual;
        pyro_dual_init(&dual, active.main_altitude_m, active.fl17); // FL-17 (FSD 265): on when flight.fl17 is set
        // SAF-06 (FSD 480): by hand the pyros arm now, on the auto path after 30 s still and upright.
        // Never reach ARMED when they cannot be armed.
        uint32_t refused = pyro_problems(&active) & (BEAN_FAULT_PYRO | (pyro_arm_auto ? BEAN_WARN_AUTO_PYRO : 0));
        if (refused == 0 && has_pyros(&active) && !pyro_arm_auto && !arm_pyros())
        {
            refused = BEAN_FAULT_PYRO;
        }
        if (refused != 0)
        {
            bean_pyro_disarm();
            show_refused(refused);
        }
        else if (!(event = flight_logic_arm(&fl)))
        {
            bean_pyro_disarm();
        }
    }
    if (event)
    {
        handle_event(now);
    }
    taskENTER_CRITICAL(&lock);
    if (request == r)
    { // a disarm that arrived meanwhile stays for the next run
        request = REQUEST_NONE;
    }
    status.state = fl.state;
    taskEXIT_CRITICAL(&lock);
}

// V4 (FL-08, FL-09, FL-17): pyro_dual_sample() decides when, the executor fires. The phase only
// changes to MAIN after a real pulse. The sign flips because the flight logic counts up as positive.
static void poll_main(uint64_t now)
{
    if (main_step == FIRE_IDLE && pyro_dual_sample(&dual, now, fl.h, -fl.v, flight_logic_baro_ok(&fl)) && may_fire(now))
    {
        pyro_reason_t r = bean_pyro_on_main(active.main_channel, active.recovery_dual, 0);
        if (r == PYRO_BUSY)
        {
            return; // still due on the next run
        }
        pyro_dual_main_requested(&dual);
        recorder_note("pyro main: %s", pyro_reason_name(r));
        if (r != PYRO_PENDING && r != PYRO_ALREADY_FIRED) // already fired: just before a restart
        {
            pyro_dual_main_result(&dual, false);
            log_pyro(active.main_channel, ACT_FN_MAIN, r, now);
            recovery_result(true, false, now); // could not fire: its back-ups still follow (ACT-10)
            return;
        }
        main_step   = FIRE_WAIT;
        main_before = r == PYRO_ALREADY_FIRED;
    }
    if (main_step != FIRE_WAIT)
    {
        return;
    }
    uint64_t at_us  = now;
    pyro_reason_t r = bean_pyro_result(active.main_channel, &at_us);
    if (r == PYRO_PENDING)
    {
        return;
    }
    main_step = FIRE_IDLE;
    pyro_dual_main_result(&dual, r == PYRO_FIRED);
    const pyro_reason_t report = main_before ? PYRO_ALREADY_FIRED : r;
    log_pyro(active.main_channel, ACT_FN_MAIN, report, now);
    recorder_note("pyro main: %s", pyro_reason_name(report));
    recovery_result(true, r == PYRO_FIRED || r == PYRO_USB, at_us);
    if (r == PYRO_FIRED)
    {
        main_us             = at_us;
        flight_reason_t why = dual.baro_lost      ? FLIGHT_REASON_SENSOR_FAILED
                              : dual.fast_descent ? FLIGHT_REASON_FAST_DESCENT
                                                  : FLIGHT_REASON_HEIGHT;
        if (flight_logic_enter_main(&fl, why))
        {
            handle_event(now);
        }
    }
}

static bool log_fast(uint64_t now)
{
    switch (fl.state)
    {
    case FLIGHT_STATE_ARMED:
        return !slow_only;
    case FLIGHT_STATE_LAUNCH:
    case FLIGHT_STATE_ASCENT:
        return !slow_only && now - fl.launch_us < FAST_LIMIT_US;
    case FLIGHT_STATE_DESCENT:
        return !slow_only && now - descent_us < FAST_AFTER_US && now - fl.launch_us < FAST_LIMIT_US;
    case FLIGHT_STATE_DROGUE:
        // V4 (FSD 295): fast for 3 s after the apogee, and again from 1 s before the main can fire
        // David, 2026-12-22: around a main that can really fire also later than the 60 s of LOG-08
        return !slow_only &&
               ((now - fl.launch_us < FAST_LIMIT_US && now - descent_us < FAST_AFTER_US) ||
                ((now - fl.launch_us < FAST_LIMIT_US || dual.drogue_fired) && pyro_dual_log_fast(&dual, fl.h, -fl.v)));
    case FLIGHT_STATE_MAIN: // V4 (FSD 295): fast again around the main, 1 s before to 3 s after.
        return !slow_only && now - main_us < FAST_AFTER_US;
    default:
        return false;
    }
}

static bool try_read(int *failures, uint32_t n)
{ // false: skip this read
    return *failures < SENSOR_FAILED || n % SENSOR_RETRY == 0;
}

static void count_failure(int *failures, int64_t started)
{
    *failures += esp_timer_get_time() - started > STUCK_US ? SENSOR_STUCK : 1;
    if (*failures > SENSOR_FAILED)
    {
        *failures = SENSOR_FAILED;
    }
}

static void flight_task(void *arg)
{
    const float accel_lsb = bean_imu_accel_lsb(), gyro_lsb = bean_imu_gyro_lsb() * DEG;
    const bool imu_present = ((uint32_t)(uintptr_t)arg & 1) != 0, baro_present = ((uint32_t)(uintptr_t)arg & 2) != 0;
    int imu_failures = imu_present ? 0 : SENSOR_FAILED, baro_failures = baro_present ? 0 : SENSOR_FAILED;
    int32_t sum_a[3] = { 0 }, sum_g[3] = { 0 };
    int in_sum     = 0;
    bool saturated = false, gyro_limited = false;
    uint32_t n = 0, run = 0, logged_drops = 0;
    uint64_t last = 0;
    uint8_t record[FLOG_MAX_RECORD];

    static attitude_t attitude; // for the ground station; nothing in this task looks at it
    attitude_init(&attitude, GYRO_LIMIT_RAW * gyro_lsb);

    flight_logic_init(&fl, &active.logic);
    if (interrupted)
    {
        uint64_t now   = (uint64_t)esp_timer_get_time();
        float outage_s = (esp_rtc_get_time_us() - resume_copy.rtc_us) / 1e6f;
        fl             = resume_copy.fl;
        slow_only      = resume_copy.slow_only;
        save_count     = resume_copy.count;
        descent_us     = now; // log fast again for a moment when the reset came after apogee
        if (flight_logic_resume(&fl, now, outage_s))
        {
            active      = resume_copy.settings;
            apogee_us   = now - resume_copy.since_apogee_us - (uint64_t)(outage_s * 1e6f);
            resumed     = true;
            launch_tick = resume_copy.launch_tick;
            tick_offset = launch_tick - (ticks(now) - (uint32_t)((now - fl.launch_us) / FLOG_TICK_US));
            pyro_dual_init(&dual, active.main_altitude_m, active.fl17);
            // FL-12, SAF-08: the pyros continue too, without what already fired (David, 2026-12-22)
            if (has_pyros(&active))
            {
                bool armed = bean_pyro_resume(true, outage_s);
                recorder_note("restart in flight, pyros %s", armed ? "armed again" : "NOT armed");
            }
            // V5: the back-ups and the free actions continue too, with their delays on the new clock
            act_restore(&act, &resume_copy.act, now - (uint64_t)(outage_s * 1e6f) - resume_copy.saved_us);
            act_run_init(&act_run); // a request that was pending is asked again, the executor knows what fired
            handle_event(now);
        }
        else
        {
            bean_pyro_resume(false, 0.0f);
            flight_logic_init(&fl, &active.logic);
            forget_state();
        }
    }
    else
    {
        bean_pyro_resume(false, 0.0f);
    }
    if (start_timer() != ESP_OK)
    {
        ESP_LOGE(TAG, "No sample timer, the device cannot fly");
        taskENTER_CRITICAL(&lock);
        status.problems |= BEAN_FAULT_IMU | BEAN_FAULT_BARO;
        taskEXIT_CRITICAL(&lock);
        vTaskDelete(NULL);
    }
    // Reports a stopped sample timer. The watchdog only prints: CONFIG_ESP_TASK_WDT_PANIC must stay off:
    // a restart in flight costs time and measurements
#ifndef CONFIG_ESP_TASK_WDT_PANIC
    bool watched = esp_task_wdt_add(NULL) == ESP_OK;
#else
    bool watched = false;
#endif

    while (1)
    {
        uint32_t steps = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        uint64_t now   = (uint64_t)esp_timer_get_time();
        if (steps == 0)
        {
            continue;
        }
        if (watched)
        {
            esp_task_wdt_reset();
        }
        uint32_t before = n;
        n += steps; // missed samples count too, so the logic keeps running at 100 Hz

        bool fast       = log_fast(now);
        bool recordable = fl.state != FLIGHT_STATE_PRELAUNCH && fl.state != FLIGHT_STATE_LANDED;
        int16_t a[3], g[3];
        if (imu_present && try_read(&imu_failures, n))
        {
            int64_t started = esp_timer_get_time();
            if (bean_imu_read_raw(a, g) == ESP_OK)
            {
                imu_failures = 0;
                flight_sim_imu(now, accel_lsb, gyro_lsb, a, g);
                for (int i = 0; i < 3; i++)
                {
                    sum_a[i] += a[i];
                    sum_g[i] += g[i];
                }
                in_sum++;
                int long_raw = a[fl.config.long_axis];
                saturated |= long_raw >= FLOG_SATURATED || long_raw <= -FLOG_SATURATED;
                for (int i = 0; i < 3; i++)
                { // here, because the average of a step can hide it
                    gyro_limited |= g[i] >= GYRO_LIMIT_RAW || g[i] <= -GYRO_LIMIT_RAW;
                }
                uint32_t divider = SAMPLE_HZ / (uint32_t)(fast ? active.fast_hz : active.slow_hz);
                if (recordable && n / divider != before / divider)
                {
                    recorder_put(record, flog_imu(record, ticks(now), a, g));
                }
            }
            else
            {
                count_failure(&imu_failures, started);
            }
        }

        if (n / SAMPLES_PER_RUN != before / SAMPLES_PER_RUN)
        {
            flight_sample_t s = { .time_us = now, .accel_saturated = saturated };
            s.accel_valid = s.gyro_valid = in_sum > 0;
            for (int i = 0; i < 3 && in_sum > 0; i++)
            {
                s.accel[i] = sum_a[i] * accel_lsb / in_sum;
                s.gyro[i]  = sum_g[i] * gyro_lsb / in_sum;
            }
            memset(sum_a, 0, sizeof(sum_a));
            memset(sum_g, 0, sizeof(sum_g));
            in_sum    = 0;
            saturated = false;

            float temperature = 0;
            run++;
            if (baro_present && try_read(&baro_failures, run))
            {
                int64_t started = esp_timer_get_time();
                if (bean_altimeter_update() == ESP_OK)
                {
                    baro_failures = 0;
                    s.baro_valid  = true;
                    s.pressure    = (float)bean_altimeter_get_pressure();
                    temperature   = (float)bean_altimeter_get_temperature();
                    flight_sim_baro(now, &s.pressure);
                    if (recordable && (fast || run % BARO_SLOW_RUNS == 0))
                    {
                        recorder_put(record, flog_baro(record, ticks(now), s.pressure, temperature));
                    }
                }
                else
                {
                    count_failure(&baro_failures, started);
                }
            }

            if (flight_logic_step(&fl, &s))
            {
                handle_event(now);
            }
            handle_request(now);

            poll_drogue(now);
            if (fl.state == FLIGHT_STATE_DROGUE)
            {
                poll_main(now);
            }
            poll_actions(now); // V5: the back-up and the free actions on the pyro channels

            // SAF-06 (FSD 480): on the auto path the pyro arms only after the craft has been
            // still and upright (<=20 deg) for 30 s; any movement or tilt restarts the hold.
            // "Bewegen herstart de 30 s". The manual path armed already in the ARMED event.
            if (fl.state == FLIGHT_STATE_ARMED && pyro_arm_auto && active.auto_arm_pyros && has_pyros(&active) &&
                bean_pyro_state() == PYRO_STATE_SAFE && s.accel_valid)
            {
                const bool still_upright = fl.pending_still && flight_logic_pad_tilt_deg(&fl, s.accel) <= TILT_WARN_DEG;
                if (pyro_auto_arm_sample(&pyro_hold, still_upright, PYRO_HOLD_STEP_US))
                {
                    if (arm_pyros())
                    {
                        recorder_note("pyro armed: still and upright 30 s (SAF-06)");
                    }
                    else
                    { // Do not stay armed without a parachute
                        recorder_note("disarmed: the pyros cannot be armed");
                        if (flight_logic_disarm(&fl))
                        {
                            handle_event(now);
                        }
                        show_refused(BEAN_FAULT_PYRO);
                    }
                }
            }

            // SAF-10 (FSD 484): a pyro-armed craft laid down (more than 45 deg, still, in ARMED)
            // disarms itself after 5 s. Only the pyro-ARMED state is watched: while the SAF-06
            // auto path is still SAFE, a laid-down craft is handled by SAF-06's own reset instead.
            // "Opnieuw wapenen gebeurt nooit vanzelf": service_task auto-arms at most once per boot
            // (ARM-02), so a self-disarmed craft stays disarmed until the operator arms it again.
            if (fl.state == FLIGHT_STATE_ARMED && has_pyros(&active) && bean_pyro_state() == PYRO_STATE_ARMED &&
                s.accel_valid)
            {
                const bool tilted_still =
                  fl.pending_still && flight_logic_pad_tilt_deg(&fl, s.accel) > PYRO_DISARM_TILT_DEG;
                if (pyro_disarm_hold_sample(&pyro_disarm, tilted_still, PYRO_HOLD_STEP_US))
                {
                    pyro_disarm_hold_reset(&pyro_disarm);
                    recorder_note("self-disarm: laid down still for 5 s (SAF-10)");
                    if (flight_logic_disarm(&fl))
                    {
                        handle_event(now); // disarms the pyros
                    }
                }
            }

            if (recordable && run % ESTIMATE_RUNS == 0)
            {
                recorder_put(record, flog_estimate(record, ticks(now), &fl));
                recorder_stats_t rec;
                recorder_get_stats(&rec);
                if (rec.dropped != logged_drops)
                { // LOG-04: losses are visible in the log
                    recorder_put(record, flog_dropped(record, ticks(now), rec.dropped));
                    logged_drops = rec.dropped;
                }
                if (fl.state >= FLIGHT_STATE_LAUNCH && fl.state != FLIGHT_STATE_LANDED)
                {
                    save_state();
                }
            }
            if (recordable && run % BATTERY_RUNS == 0)
            {
                recorder_put(record, flog_battery(record, ticks(now), bean_battery_get_voltage_mv()));
            }

            uint32_t problems = (imu_failures >= SENSOR_FAILED ? BEAN_FAULT_IMU : 0) |
                                (baro_failures >= SENSOR_FAILED ||
                                     (fl.ground_pressure > 0.0f && !flight_logic_baro_ok(&fl)) // stuck or out of range
                                   ? BEAN_FAULT_BARO
                                   : 0) |
                                (fl.ground_pressure <= 0.0f || !fl.attitude_ok ? BEAN_FAULT_GROUND : 0);
            bool on_pad = fl.state <= FLIGHT_STATE_ARMED;
            float tilt  = on_pad ? flight_logic_pad_tilt_deg(&fl, s.accel) : flight_logic_tilt_deg(&fl);
            // After every decision of this step, so it can change none of them (TEL-22)
            if (gyro_limited)
            {
                attitude_lost(&attitude);
                gyro_limited = false;
            }
            attitude_step(&attitude,
                          now,
                          s.accel_valid ? s.accel : NULL,
                          s.gyro_valid ? s.gyro : NULL,
                          fl.gyro_bias,
                          on_pad || fl.state == FLIGHT_STATE_LANDED);
            float turned[4]     = { 1.0f, 0.0f, 0.0f, 0.0f };
            bool attitude_known = attitude_rocket(&attitude, fl.config.long_axis, fl.config.up_sign, turned);
            problems |= on_pad && tilt > TILT_WARN_DEG ? BEAN_WARN_TILT : 0;
            taskENTER_CRITICAL(&lock);
            status.state          = fl.state;
            status.attitude_known = attitude_known;
            memcpy(status.attitude, turned, sizeof(status.attitude));
            if (s.accel_valid)
            {
                memcpy(status.accel, s.accel, sizeof(status.accel));
                memcpy(status.gyro, s.gyro, sizeof(status.gyro));
                status.tilt_deg = tilt;
            }
            if (s.baro_valid)
            {
                status.pressure    = s.pressure;
                status.temperature = temperature;
            }
            status.height     = on_pad && s.baro_valid && fl.ground_pressure > 0.0f
                                  ? flight_logic_altitude(s.pressure, fl.ground_pressure)
                                  : fl.h;
            status.velocity   = on_pad ? 0.0f : fl.v;
            status.max_height = fl.max_height;
            status.slow_only  = slow_only;
            // The service task owns the other bits
            const uint32_t mine = BEAN_FAULT_IMU | BEAN_FAULT_BARO | BEAN_FAULT_GROUND | BEAN_WARN_TILT;
            status.problems     = (status.problems & ~mine) | problems;
            taskEXIT_CRITICAL(&lock);
        }

        taskENTER_CRITICAL(&lock);
        if (last != 0 && now - last > status.longest_gap_us)
        {
            status.longest_gap_us = (uint32_t)(now - last);
        }
        status.missed_samples += steps - 1;
        taskEXIT_CRITICAL(&lock);
        last = now;
    }
}

/* ---------- arming ---------- */

static void update_slow_problems(void)
{ // reads the file system, so never from the flight task
    uint32_t free_kb  = bean_storage_free_kb();
    int mv            = bean_battery_get_voltage_mv();
    uint32_t problems = (bean_storage_ok() ? 0 : BEAN_FAULT_STORAGE) | (mv < BATTERY_MIN_MV ? BEAN_FAULT_BATTERY : 0) |
                        (free_kb < FREE_REFUSE_KB ? BEAN_FAULT_SPACE : 0) |
                        (free_kb < FREE_WARN_KB ? BEAN_WARN_SPACE : 0);
    taskENTER_CRITICAL(&lock);
    settings_t s = settings;
    taskEXIT_CRITICAL(&lock);
    problems |= pyro_problems(&s);
    // CFG-03. Also without pyros: an unreadable file falls back to the logger, so the parachute choice is unknown
    problems |= config_store_needs_review() ? BEAN_FAULT_CONFIG : 0;
    const uint32_t mine = BEAN_FAULT_STORAGE | BEAN_FAULT_BATTERY | BEAN_FAULT_SPACE | BEAN_WARN_SPACE |
                          BEAN_FAULT_PYRO | BEAN_FAULT_CONFIG | BEAN_WARN_AUTO_PYRO;
    taskENTER_CRITICAL(&lock);
    status.free_kb  = free_kb;
    status.problems = (status.problems & ~mine) | problems;
    taskEXIT_CRITICAL(&lock);
}

bool bean_flight_hold_arming(bool hold)
{
    taskENTER_CRITICAL(&lock);
    arming_held = hold;
    taskEXIT_CRITICAL(&lock);
    if (!hold)
    {
        return true;
    }
    // A request from just before may still be on its way through the flight task
    for (int i = 0; i < 20 && request != REQUEST_NONE; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(30));
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    bool ground = s.state == FLIGHT_STATE_PRELAUNCH || s.state == FLIGHT_STATE_LANDED;
    if (request != REQUEST_NONE || !ground)
    {
        taskENTER_CRITICAL(&lock);
        arming_held = false;
        taskEXIT_CRITICAL(&lock);
        return false;
    }
    return true;
}

static uint32_t disarms_seen(void)
{
    taskENTER_CRITICAL(&lock);
    uint32_t count = disarm_count;
    taskEXIT_CRITICAL(&lock);
    return count;
}

static esp_err_t wait_request(request_t r, flight_state_t expected)
{
    for (int i = 0; i < 20 && request != REQUEST_NONE; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    taskENTER_CRITICAL(&lock);
    bool done = request == REQUEST_NONE;
    if (!done && r != REQUEST_DISARM && request == r)
    { // reported as failed, so it must not arm later after all
        request = REQUEST_NONE;
    }
    flight_state_t state = status.state;
    taskEXIT_CRITICAL(&lock);
    return done && state == expected ? ESP_OK : ESP_ERR_INVALID_STATE;
}

static uint32_t refused_for; // under lock

uint32_t bean_flight_refused_for(void)
{
    taskENTER_CRITICAL(&lock);
    uint32_t problems = refused_for;
    taskEXIT_CRITICAL(&lock);
    return problems;
}

static esp_err_t arm(const char *who, uint32_t accepted, bool auto_arm_path)
{
    uint32_t disarms = disarms_seen();
    update_slow_problems();
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    if (s.state != FLIGHT_STATE_PRELAUNCH)
    {
        return ESP_ERR_INVALID_STATE;
    }
    // Pyros on the auto path need their own option (B7, SAF-06). Without it the flight would have no parachute
    uint32_t refusing = BEAN_FAULT_MASK | (auto_arm_path ? BEAN_WARN_AUTO_PYRO : 0);
    uint32_t faults   = s.problems & refusing & ~accepted;
    // FL-16 (FSD 264): a pyro flight may only be armed within 20 deg of vertical. A logger flight
    // is not refused for tilt, it only warns (BEAN_WARN_TILT stays in status and shows in the text).
    bool recovery_pyro;
    taskENTER_CRITICAL(&lock);
    recovery_pyro = has_pyros(&settings); // a logger is never refused for tilt
    taskEXIT_CRITICAL(&lock);
    bool tilt_refused = pyro_arm_tilt_refused(recovery_pyro, s.tilt_deg);
    bool first        = !s.refused; // log a repeated refusal once
    esp_err_t err     = ESP_FAIL;
    if (faults == 0 && !tilt_refused)
    {
        // The path (SAF-06) goes with the request. A disarm since the start of this call wins
        request_t r = s.problems & BEAN_FAULT_SPACE ? REQUEST_ARM_SLOW : REQUEST_ARM;
        taskENTER_CRITICAL(&lock);
        bool cancelled = disarm_count != disarms || request != REQUEST_NONE || arming_held;
        if (!cancelled)
        {
            pyro_arm_auto = auto_arm_path;
            request       = r;
        }
        taskEXIT_CRITICAL(&lock);
        if (cancelled)
        {
            return ESP_ERR_INVALID_STATE;
        }
        err = wait_request(r, FLIGHT_STATE_ARMED);
        if (err != ESP_OK)
        { // the flight task may have refused because of the pyros
            bean_flight_get_status(&s);
            faults = s.problems & BEAN_FAULT_PYRO;
            err    = faults != 0 ? ESP_FAIL : err;
        }
    }
    taskENTER_CRITICAL(&lock);
    status.refused = err != ESP_OK;
    refused_for    = faults | (tilt_refused ? BEAN_WARN_TILT : 0);
    taskEXIT_CRITICAL(&lock);

    char text[320];
    bean_flight_problem_text(faults != 0 ? faults : s.problems, text, sizeof(text));
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Armed by %s. %s", who, text);
        recorder_note("armed by %s. %s", who, text);
    }
    else if (first)
    {
        ESP_LOGW(TAG, "Arming by %s refused: %s", who, text);
        recorder_note("arming refused: %s", text);
    }
    return err;
}

esp_err_t bean_flight_arm(const char *who)
{
    // Manual arm (web/serial): the operator verified the craft, so the pyro arms at once.
    return arm(who, 0, false);
}

esp_err_t bean_flight_disarm(const char *who)
{
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    taskENTER_CRITICAL(&lock);
    status.refused = false;
    disarm_count++; // also cancels an arm that is still checking
    bool arming = request != REQUEST_NONE;
    taskEXIT_CRITICAL(&lock);
    if (s.state == FLIGHT_STATE_PRELAUNCH && !arming)
    {
        // An arm can have finished since the status was read
        bean_flight_get_status(&s);
        if (s.state == FLIGHT_STATE_PRELAUNCH)
        {
            return ESP_OK;
        }
    }
    if (bean_flight_in_flight(s.state))
    {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "Disarmed by %s", who);
    taskENTER_CRITICAL(&lock);
    request = REQUEST_DISARM; // replaces an arm that waits
    taskEXIT_CRITICAL(&lock);
    return wait_request(REQUEST_DISARM, FLIGHT_STATE_PRELAUNCH);
}

// SAF-12 (FSD 486): display a fresh 4-digit arm code. The ground shows it to the operator,
// who types it back with the arm command. The 60 s window and the one-click disarm (SAF-05)
// are the contract; the pyro-vs-logger decision lives in bean_flight_arm_code_ok.
void bean_flight_arm_code_request(uint16_t *code, int64_t *valid_ms)
{
    taskENTER_CRITICAL(&lock);
    pyro_arm_code_request(&arm_code, esp_timer_get_time() / 1000);
    uint16_t fresh = arm_code.code;
    taskEXIT_CRITICAL(&lock);
    if (code)
    {
        *code = fresh;
    }
    if (valid_ms)
    {
        *valid_ms = PYRO_ARM_CODE_TTL_MS;
    }
}

// SAF-12: a manual (ground) arm of a pyro flight needs the displayed, unexpired code.
// A correct code is used up, and 5 wrong ones make it invalid, so call this last, after every other check.
// A logger flight has no pyros, so it always passes.
bool bean_flight_arm_code_ok(uint16_t code)
{
    taskENTER_CRITICAL(&lock);
    bool ok = !has_pyros(&settings) || pyro_arm_code_use(&arm_code, code, esp_timer_get_time() / 1000);
    taskEXIT_CRITICAL(&lock);
    return ok;
}

// SAF-07 (FSD 481): a web arm of a pyro flight is refused while the public AP password is still
// the factory default. "Weigering met skybean123". A logger flight has no pyros, so it always passes.
bool bean_flight_web_arm_allowed(const char *ap_password)
{
    taskENTER_CRITICAL(&lock);
    bool ok = !has_pyros(&settings) || !pyro_web_arm_refused_password(ap_password);
    taskEXIT_CRITICAL(&lock);
    return ok;
}

// SAF-09 (FSD 483): a web arm of a pyro flight is refused without the operator's confirmation that
// the mechanical safety switch is in place. "Wapenen zonder bevestiging wordt geweigerd". A logger
// flight has no pyros, so it always passes.
bool bean_flight_web_arm_allowed_switch(bool switch_confirmed)
{
    taskENTER_CRITICAL(&lock);
    bool ok = !pyro_web_arm_refused_switch(has_pyros(&settings), switch_confirmed);
    taskEXIT_CRITICAL(&lock);
    return ok;
}

// SAF-11 (FSD 485): a command carrying an Origin header must come from the page the request
// arrived on (Origin == Host). A request without an Origin header (curl, the ground station)
// is allowed. Pure check, no state: the web server passes the two headers straight through.
bool bean_flight_web_origin_allowed(const char *origin, const char *host)
{
    return pyro_web_origin_allowed(origin, host);
}

// SAF-11 (FSD 485): the presented session token must match the stored one and not be expired.
// Pure check: the web server owns the stored token and the expiry time.
bool bean_flight_web_session_valid(const char *stored, const char *presented, int64_t now_ms, int64_t expiry_ms)
{
    return pyro_web_session_valid(stored, presented, now_ms, expiry_ms);
}

// Slow checks and automatic arming
static void service_task(void *arg)
{
    float mean[STABLE_SECONDS] = { 0 };
    int seconds                = 0;
    bool auto_arm              = settings.auto_arm; // ARM-02: once per boot, so disarming stays disarmed
    const uint32_t disarms     = disarms_seen();
    while (1)
    {
        float sum = 0;
        for (int i = 0; i < 20; i++)
        {
            bean_flight_status_t s;
            bean_flight_get_status(&s);
            sum += s.pressure / 20;
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        bean_flight_status_t s;
        bean_flight_get_status(&s);
        if (s.state == FLIGHT_STATE_LAUNCH || bean_flight_in_flight(s.state))
        {
            auto_arm = false;
            continue; // leave the flash to the recorder
        }
        if (s.state != FLIGHT_STATE_ARMED)
        { // once armed, the space is reserved and no longer counts as free
            update_slow_problems();
        }
        mean[seconds++ % STABLE_SECONDS] = sum;
        auto_arm &= disarms_seen() == disarms; // SAF-05: a disarm also stops an arming that is still to come
        if (!auto_arm || seconds < STABLE_SECONDS)
        {
            continue;
        }
        if (s.state != FLIGHT_STATE_PRELAUNCH)
        {
            auto_arm = false;
            continue;
        }
        float low = mean[0], high = mean[0];
        for (int i = 1; i < STABLE_SECONDS; i++)
        {
            low  = fminf(low, mean[i]);
            high = fmaxf(high, mean[i]);
        }
        if (high - low < STABLE_PA && !(s.problems & BEAN_FAULT_GROUND) &&
            arm("auto", BEAN_FAULT_SPACE, true) == ESP_OK)
        {
            auto_arm = false;
        }
    }
}

esp_err_t bean_flight_init(bean_context_t *ctx, bool imu_ok, bool baro_ok)
{
    context = ctx;
    bean_flight_load_settings();
    active = settings;
    start_act();
    pyro_arm_auto = false; // start on the manual path: no stale auto-arm hold in RAM (B20)
    pyro_auto_arm_reset(&pyro_hold);
    pyro_disarm_hold_reset(&pyro_disarm); // SAF-10: no stale laid-down hold in RAM either
    pyro_arm_code_seed(esp_random()); // SAF-12: fresh code stream each boot
    status.problems = BEAN_FAULT_GROUND;
    if (recorder_init(interrupted) != ESP_OK)
    {
        ESP_LOGE(TAG, "No recorder: flights are not logged");
    }
    uintptr_t sensors = (imu_ok ? 1 : 0) | (baro_ok ? 2 : 0);
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(flight_task,
                                                "flight_task",
                                                6144,
                                                (void *)sensors,
                                                FLIGHT_TASK_PRIORITY,
                                                &flight_task_handle,
                                                FLIGHT_TASK_CORE) == pdPASS,
                        ESP_FAIL,
                        TAG,
                        "Failed to create flight task");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(service_task, "flight_service", 5120, NULL, 2, NULL, 0) == pdPASS,
                        ESP_FAIL,
                        TAG,
                        "Failed to create service task");
    flight_sim_init();
    return bean_signals_start();
}
