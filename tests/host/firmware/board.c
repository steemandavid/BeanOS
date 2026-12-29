// A board with a clock of its own: the real bean_flight.c, bean_pyro.c, bean_servo.c and act_run.c fly a simple rocket.
// Tasks are coroutines (highest priority first), the clock moves in steps of 2.5 ms, and a reset keeps only the RTC
// memory. Settings of a run come from the environment, see firmwarelib.py. Not simulated: the time that code takes,
// preemption, the storage and the radio.
#define _GNU_SOURCE
#include <math.h>
#include <stdlib.h>
#include <ucontext.h>
#include "bean_flight.h"
#include "bean_pyro.h"
#include "bean_servo.h"
#include "flight_log.h"
#include "flight_recorder.h"

#define G       9.80665
#define STEP_US 2500

static uint64_t t_us, boot_us;
static double t0; // moment of launch on the clock of the board

static double seconds(void)
{
    return t_us / 1e6 - t0;
}

void hw_log(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}

static bool arming, scenario_ran, setting_on(const char *name);

/* ---------- FreeRTOS ---------- */

typedef struct
{
    ucontext_t context;
    uint64_t wake;
    int priority, notified;
    bool waiting, dead;
    void *queue;
    void (*run)(void *);
    void *arg;
} thread_t;
static thread_t threads[8];
static int thread_count, current = -1;
static ucontext_t scheduler;

static void yield(void)
{
    swapcontext(&threads[current].context, &scheduler);
}

static void enter(int i)
{
    threads[i].run(threads[i].arg);
    threads[i].dead = true;
    yield();
}

int xTaskCreatePinnedToCore(void (*f)(void *),
                            const char *name,
                            int stack,
                            void *arg,
                            int prio,
                            TaskHandle_t *h,
                            int core)
{
    (void)name;
    (void)stack;
    (void)core;
    thread_t *t = &threads[thread_count];
    t->run      = f;
    t->arg      = arg;
    t->priority = prio;
    getcontext(&t->context);
    t->context.uc_stack.ss_sp   = malloc(1 << 18);
    t->context.uc_stack.ss_size = 1 << 18;
    t->context.uc_link          = &scheduler;
    makecontext(&t->context, (void (*)(void))enter, 1, thread_count);
    if (h != NULL)
    {
        *h = t;
    }
    thread_count++;
    return 1;
}

static void run_ready(void)
{
    while (1)
    {
        int best = -1;
        for (int i = 0; i < thread_count; i++)
        {
            if (!threads[i].dead && threads[i].wake <= t_us &&
                (best < 0 || threads[i].priority > threads[best].priority))
            {
                best = i;
            }
        }
        if (best < 0)
        {
            return;
        }
        current = best;
        swapcontext(&scheduler, &threads[best].context);
        current = -1;
    }
}

static void fly(void);
static bool (*on_alarm)(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *);

static void advance(uint64_t us)
{
    for (uint64_t end = t_us + us; t_us < end;)
    {
        t_us += STEP_US;
        fly();
        if (on_alarm != NULL)
        {
            on_alarm(NULL, NULL, NULL);
        }
        run_ready();
    }
}

void vTaskDelay(TickType_t ticks)
{
    if (current < 0)
    { // called by main() below
        if (setting_on("DISARM_WHILE_ARMING") && arming && !scenario_ran)
        { // another phone, while the arming still waits for the flight task
            scenario_ran = true;
            bean_flight_disarm("other");
        }
        advance(ticks * 10000ULL);
        return;
    }
    threads[current].wake = (t_us / 10000 + ticks) * 10000;
    yield();
}

void vTaskDelete(void *task)
{
    (void)task;
    threads[current].dead = true;
    yield();
}

typedef struct
{
    int length, size, count;
    char *data;
} queue_t;

QueueHandle_t xQueueCreate(int length, int size)
{
    queue_t *q = calloc(1, sizeof(*q));
    q->length  = length;
    q->size    = size;
    q->data    = malloc((size_t)(length * size));
    return q;
}

void vQueueDelete(QueueHandle_t queue)
{
    (void)queue;
}

int xQueueSend(QueueHandle_t queue, const void *item, TickType_t ticks)
{
    (void)ticks;
    queue_t *q = queue;
    if (q->count == q->length)
    {
        return 0;
    }
    memcpy(q->data + q->count++ * q->size, item, (size_t)q->size);
    for (int i = 0; i < thread_count; i++)
    {
        if (threads[i].queue == q)
        {
            threads[i].wake  = 0;
            threads[i].queue = NULL;
        }
    }
    return 1;
}

int xQueueReceive(QueueHandle_t queue, void *item, TickType_t ticks)
{
    (void)ticks;
    queue_t *q = queue;
    while (q->count == 0)
    {
        threads[current].queue = q;
        threads[current].wake  = UINT64_MAX;
        yield();
    }
    memcpy(item, q->data, (size_t)q->size);
    memmove(q->data, q->data + q->size, (size_t)(--q->count * q->size));
    return 1;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    return &scheduler;
}

int xSemaphoreTake(SemaphoreHandle_t s, TickType_t t)
{
    (void)s;
    (void)t;
    return 1;
}

int xSemaphoreGive(SemaphoreHandle_t s)
{
    (void)s;
    return 1;
}

uint32_t ulTaskNotifyTake(int clear, TickType_t ticks)
{
    (void)clear;
    (void)ticks;
    thread_t *t = &threads[current];
    if (t->notified == 0)
    {
        t->waiting = true;
        t->wake    = UINT64_MAX;
        yield();
        t->waiting = false;
    }
    uint32_t n  = (uint32_t)t->notified;
    t->notified = 0;
    return n;
}

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken)
{
    (void)woken;
    thread_t *t = task;
    t->notified++;
    if (t->waiting)
    {
        t->wake = 0;
    }
}

EventBits_t xEventGroupSetBits(EventGroupHandle_t e, EventBits_t b)
{
    (void)e;
    return b;
}

EventBits_t xEventGroupClearBits(EventGroupHandle_t e, EventBits_t b)
{
    (void)e;
    return b;
}

/* ---------- ESP-IDF ---------- */

static esp_reset_reason_t reset_reason = ESP_RST_POWERON;

int64_t esp_timer_get_time(void)
{
    return (int64_t)(t_us - boot_us);
}
uint64_t esp_rtc_get_time_us(void)
{
    return t_us;
}
uint32_t esp_random(void)
{
    return 42;
}
uint32_t esp_rom_crc32_le(uint32_t crc, const uint8_t *data, uint32_t n)
{
    crc = ~crc;
    while (n--)
    {
        crc ^= *data++;
        for (int i = 0; i < 8; i++)
        {
            crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320u : 0);
        }
    }
    return ~crc;
}
const esp_app_desc_t *esp_app_get_description(void)
{
    static const esp_app_desc_t description = { "test" };
    return &description;
}
int esp_read_mac(uint8_t *mac, int type)
{
    (void)mac;
    (void)type;
    return 0;
}
esp_reset_reason_t esp_reset_reason(void)
{
    return reset_reason;
}
int esp_task_wdt_add(void *task)
{
    (void)task;
    return 0;
}
int esp_task_wdt_reset(void)
{
    return 0;
}
int esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *handle)
{
    (void)args;
    *handle = &scheduler;
    return 0;
}
int esp_timer_start_once(esp_timer_handle_t timer, uint64_t us)
{
    (void)timer;
    (void)us;
    return 0;
}
int esp_timer_stop(esp_timer_handle_t timer)
{
    (void)timer;
    return 0;
}
int gptimer_register_event_callbacks(gptimer_handle_t timer, const gptimer_event_callbacks_t *callbacks, void *arg)
{
    (void)timer;
    (void)arg;
    on_alarm = callbacks->on_alarm;
    return 0;
}

/* ---------- the rocket ---------- */

static double height, speed, felt = G; // felt: what the accelerometer measures
static double launch = 1e9, burn_s, thrust, drag_drogue, drag_main;
static int open_parachute; // 1 drogue, 2 main
static double tilt_deg, spin_at = 1e9; // degrees from vertical; moment of one gyro reading at its limit
static double baro_dead, imu_dead, imu_every, vibration, dip_pa, dip_s, wander_pa;
static int channel_drogue, channel_main;

static double setting(const char *name, double otherwise)
{
    const char *text = getenv(name);
    return text != NULL ? atof(text) : otherwise;
}

static bool setting_on(const char *name)
{
    return setting(name, 0) != 0;
}

static double noise(void)
{
    double u = drand48(), w = drand48();
    return sqrt(-2 * log(u + 1e-12)) * cos(6.2831853 * w);
}

static void fly(void)
{
    double t = t_us / 1e6 - launch;
    if (t < 0)
    {
        return;
    }
    double drag = open_parachute == 2 ? drag_main : open_parachute == 1 ? drag_drogue : 0.0009;
    felt        = (t < burn_s ? thrust : 0) - drag * speed * fabs(speed);
    speed += (felt - G) * STEP_US / 1e6;
    height += speed * STEP_US / 1e6;
    if (height <= 0 && (t > burn_s || speed < 0))
    {
        height = speed = 0;
        felt           = G;
    }
}

int gpio_hold_dis(int pin)
{
    (void)pin;
    return 0;
}
int gpio_hold_en(int pin)
{
    (void)pin;
    return 0;
}
int gpio_set_level(int pin, int level)
{
    int channel = pin == PIN_PYRO_0 ? 0 : pin == PIN_PYRO_1 ? 1 : pin == PIN_PYRO_2 ? 2 : pin == PIN_PYRO_3 ? 3 : -1;
    printf("%.3f pin %d %d %.2f\n", seconds(), channel, level, height);
    if (level && channel == channel_drogue && open_parachute < 1)
    {
        open_parachute = 1;
    }
    if (level && channel == channel_main)
    {
        open_parachute = 2;
    }
    return 0;
}

float bean_imu_accel_lsb(void)
{
    return (float)(24 * G / 32768);
}
float bean_imu_gyro_lsb(void)
{
    return 2000 / 32768.0f;
}
esp_err_t bean_imu_read_raw(int16_t a[3], int16_t g[3])
{
    static double shake;
    static uint64_t answered, shaken;
    if (t0 > 0 && (seconds() > imu_dead || (seconds() > 0 && (t_us - answered) / 1e6 < imu_every)))
    {
        return ESP_FAIL;
    }
    answered = t_us;
    if (t_us / 10000 != shaken)
    { // the same for the four readings of one step, so averaging them does not remove it
        shaken = t_us / 10000;
        shake  = t_us / 1e6 - launch > 0 && t_us / 1e6 - launch < burn_s ? vibration * noise() : 0;
    }
    double up[3] = { cos(tilt_deg / 57.29578), sin(tilt_deg / 57.29578), 0 };
    for (int i = 0; i < 3; i++)
    {
        a[i] = (int16_t)((felt + shake) * up[i] / (24 * G / 32768) + noise() * 30);
        g[i] = (int16_t)(noise() * 3);
    }
    if (t0 > 0 && seconds() >= spin_at)
    {
        g[1]    = 32767;
        spin_at = 1e9;
    }
    return ESP_OK;
}

static double pressure;
esp_err_t bean_altimeter_update(void)
{
    static double wander;
    double t = seconds();
    if (t0 > 0 && t > baro_dead)
    {
        return ESP_FAIL;
    }
    wander += -wander * 0.01 / 1.5 + wander_pa * noise() * sqrt(0.02 / 1.5);
    pressure = 101325 * pow(1 - height / 44330.8, 1 / 0.190263) + 3 * noise();
    if (t0 > 0 && t >= 0)
    {
        pressure += wander - (t < dip_s ? dip_pa : 0);
    }
    return ESP_OK;
}
double bean_altimeter_get_pressure(void)
{
    return pressure;
}
double bean_altimeter_get_temperature(void)
{
    return 20;
}

/* ---------- the rest of the device ---------- */

int bean_battery_get_voltage_mv(void)
{
    return (int)setting("BATTERY", 3900);
}
bool bean_battery_is_usb_powered(void)
{
    return false;
}
bool bean_storage_ok(void)
{
    return !setting_on("NO_STORAGE");
}
uint32_t bean_storage_free_kb(void)
{
    if (setting_on("DISARM_BEFORE_ARMING") && arming && !scenario_ran)
    { // the same, while the arming still checks the craft
        scenario_ran = true;
        bean_flight_disarm("other");
    }
    return (uint32_t)setting("FREE_KB", 1900);
}
bool bean_ota_confirm_pending(void)
{
    return false;
}
bool config_store_needs_review(void)
{
    return setting_on("REVIEW");
}
esp_err_t bean_signals_start(void)
{
    return ESP_OK;
}
static cJSON *config;
const cJSON *config_store_get(void)
{
    return config;
}

esp_err_t recorder_init(bool in_flight)
{
    (void)in_flight;
    return ESP_OK;
}
void recorder_put(const uint8_t *r, size_t n)
{
    (void)n;
    if (r[0] == FLOG_EVENT && r[5] == FLIGHT_EVENT_PYRO)
    {
        printf("%.3f log %d %d %d\n", seconds(), r[6], r[7], r[8]);
    }
}
void recorder_prepare(void) {}
void recorder_discard(void) {}
void recorder_set_settings(const char *text) {}
void recorder_start(const flog_header_t *header, uint32_t oldest_time)
{
    (void)header;
    (void)oldest_time;
}
void recorder_finish(void) {}
void recorder_get_stats(recorder_stats_t *out)
{
    memset(out, 0, sizeof(*out));
}
bool recorder_file_active(const char *name)
{
    (void)name;
    return false;
}
void recorder_note(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    printf("%.3f note ", seconds());
    vprintf(format, args);
    printf("\n");
    va_end(args);
}

/* ---------- a run ---------- */

extern char __start_rtcmem[], __stop_rtcmem[]; // everything with RTC_NOINIT_ATTR
static struct
{
    uint64_t t_us;
    double t0, launch, height, speed;
    int open_parachute;
} world;

static void reset_file(const char *path, const char *mode)
{
    FILE *f    = fopen(path, mode);
    size_t rtc = (size_t)(__stop_rtcmem - __start_rtcmem), n;
    if (mode[0] == 'w')
    {
        n = fwrite(__start_rtcmem, 1, rtc, f) + fwrite(&world, 1, sizeof(world), f);
    }
    else
    {
        n = fread(__start_rtcmem, 1, rtc, f) + fread(&world, 1, sizeof(world), f);
    }
    if (fclose(f) != 0 || n != rtc + sizeof(world))
    {
        abort();
    }
}

int main(int argc, char **argv)
{
    if (argc < 3 || (config = cJSON_Parse(argv[1])) == NULL)
    {
        return 2;
    }
    srand48((long)setting("SEED", 1));
    thrust         = setting("THRUST", 75);
    burn_s         = setting("BURN", 1.6);
    drag_drogue    = setting("DRAG_DROGUE", 0.098);
    drag_main      = setting("DRAG_MAIN", 0.8);
    channel_drogue = (int)setting("DROGUE", 0);
    channel_main   = (int)setting("MAIN", 1);
    baro_dead      = setting("BARO_DEAD", 1e9);
    imu_dead       = setting("IMU_DEAD", 1e9);
    imu_every      = setting("IMU_EVERY", 0);
    vibration      = setting("VIBRATION", 0);
    dip_pa         = setting("DIP_PA", 0);
    dip_s          = setting("DIP_S", 0);
    wander_pa      = setting("WANDER_PA", 0);
    bool resume    = setting("RESUME", 0) != 0;
    double stop = setting("STOP", 60), end = setting("END", 60);

    if (resume)
    {
        reset_file(argv[2], "r");
        t_us           = world.t_us;
        t0             = world.t0;
        launch         = world.launch;
        height         = world.height;
        speed          = world.speed;
        open_parachute = world.open_parachute;
        for (double out = setting("OUTAGE", 0.8); out > 0; out -= STEP_US / 1e6)
        {
            t_us += STEP_US;
            fly();
        }
        boot_us      = t_us;
        reset_reason = ESP_RST_BROWNOUT;
    }
    static bean_context_t context;
    bean_pyro_init();
    bool interrupted = bean_flight_interrupted();
    if (setting("START_ONLY", 0) != 0)
    { // reset again before the flight continues
        world.t_us   = t_us;
        world.height = height, world.speed = speed;
        reset_file(argv[2], "w");
        return 0;
    }
    bean_servo_init(!interrupted);
    bean_flight_init(&context, true, true);
    run_ready();
    if (!resume)
    {
        tilt_deg = setting("TILT", 0);
        spin_at  = setting("SPIN_AT", 1e9);
        advance(12000000);
        if (setting_on("HOLD") && !bean_flight_hold_arming(true))
        {
            return 3;
        }
        arming        = true;
        esp_err_t err = setting_on("AUTO") ? ESP_OK : bean_flight_arm("test");
        arming        = false;
        if (err != ESP_OK)
        {
            advance(1000000); // it must not arm later after all
            bean_flight_status_t s;
            bean_flight_get_status(&s);
            printf("0 refused %d %d\n", (int)s.state, (int)bean_pyro_state());
            char why[512] = "";
            if (err == ESP_FAIL)
            { // as the answer of POST /api/arm
                bean_flight_problem_text(bean_flight_refused_for(), why, sizeof(why));
            }
            printf("0 why %s\n", why);
            return 0;
        }
        advance((uint64_t)(setting("PAD", 5) * 1e6));
        t0     = t_us / 1e6;
        launch = setting("STAY", 0) != 0 ? 1e9 : t0;
    }
    int state = -1, pyros = -1;
    bool down = false, known = false;
    double lay_at = setting("LAY_AT", 1e9), disarm_at = setting("DISARM_AT", 1e9);
    while (seconds() < end)
    {
        advance(10000);
        bean_flight_status_t s;
        bean_flight_get_status(&s);
        if ((int)s.state != state)
        {
            state = (int)s.state;
            printf("%.3f state %d %.2f\n", seconds(), state, height);
        }
        if (seconds() >= lay_at)
        { // somebody takes it off the pad
            tilt_deg = 90;
            lay_at   = 1e9;
        }
        if (seconds() >= disarm_at)
        {
            disarm_at = 1e9;
            printf("%.3f disarm %d\n", seconds(), bean_flight_disarm("test"));
        }
        if ((int)bean_pyro_state() != pyros)
        {
            pyros = (int)bean_pyro_state();
            printf("%.3f pyros %d\n", seconds(), pyros);
        }
        if (s.attitude_known != known)
        {
            known = s.attitude_known;
            printf("%.3f attitude %d\n", seconds(), known);
        }
        if (!down && height <= 0 && seconds() > burn_s + 0.5 && launch < 1e8)
        {
            down = true;
            printf("%.3f touchdown\n", seconds());
        }
        if (!resume && seconds() >= stop)
        {
            world.t_us = t_us;
            world.t0 = t0, world.launch = launch;
            world.height = height, world.speed = speed;
            world.open_parachute = open_parachute;
            reset_file(argv[2], "w");
            return 0;
        }
    }
    return 0;
}
