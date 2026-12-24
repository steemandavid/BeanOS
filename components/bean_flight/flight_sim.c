#include "flight_sim.h"
#ifdef BEAN_FLIGHT_SIM
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "bean_flight.h"
#include "bean_pyro.h"
#include "bean_storage.h"
#include "esp_attr.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "esp_rtc_time.h"
#include "esp_system.h"
#include "flight_recorder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/usb_serial_jtag_ll.h"
#ifdef BEAN_BATTERY_SIM
#include "bean_battery.h"
#endif

#define G          9.80665f
#define SIM_FLYING 0x51F11E5Au
// V4 (FSD 256-265): parachute drag. The terminal speed of a chute is sqrt(G / k):
#define SIM_K_FREE   0.0009f // coast, or a drogue that did not open (FL-17): ~104 m/s
#define SIM_K_SINGLE 0.15f // V3 single chute: ~8.1 m/s
#define SIM_K_DROGUE 0.098f // V4 drogue open: ~10 m/s
#define SIM_K_MAIN   0.80f // V4 main open: ~3.5 m/s

// In RTC memory: the calculated rocket keeps flying while the device restarts
RTC_NOINIT_ATTR static struct
{
    uint32_t magic;
    uint64_t start_rtc_us, rtc_us;
    float h, v, burn_s, thrust, ground;
} sim;
RTC_NOINIT_ATTR static uint32_t power_loss;
RTC_NOINIT_ATTR static uint32_t drogue_dead; // V4 (FL-17, FSD 265): the drogue did not open, the craft free-falls
static float specific = G;

bool flight_sim_power_loss(void)
{
    bool result = power_loss == SIM_FLYING;
    power_loss  = 0;
    return result;
}

// V4 (FSD 256-265): which chute is open follows the flight state the real logic has
// decided (the controller is the master; the sim only feeds plausible physics). The
// coefficient k gives a terminal speed of sqrt(G / k). Called once per 100 Hz sample,
// before the sub-stepping; safe because it runs in the flight task with the status
// spinlock not held.
static float chute_k(void)
{
    bean_flight_status_t st;
    bean_flight_get_status(&st);
    if (st.state == FLIGHT_STATE_MAIN)
    {
        return SIM_K_MAIN;
    }
    if (st.state == FLIGHT_STATE_DROGUE)
    {
        return drogue_dead == 0 ? SIM_K_DROGUE : SIM_K_FREE; // open, or dead (FL-17)
    }
    if (st.state == FLIGHT_STATE_DESCENT)
    {
        return SIM_K_SINGLE; // V3 single chute
    }
    return SIM_K_FREE; // coast after apogee, before a chute is up
}

static void step(void)
{
    uint64_t now = esp_rtc_get_time_us();
    float k      = chute_k();
    while (sim.rtc_us + 2500 <= now)
    {
        sim.rtc_us += 2500;
        float t = (sim.rtc_us - sim.start_rtc_us) / 1e6f;
        if (t < sim.burn_s)
        {
            specific = sim.thrust - SIM_K_FREE * sim.v * fabsf(sim.v); // thrust, with air drag
        }
        else
        {
            specific = -k * sim.v * fabsf(sim.v); // chute (or free-fall) drag
        }
        float a = specific - G;
        sim.v += a * 0.0025f;
        sim.h += sim.v * 0.0025f;
        if (sim.h <= 0.0f && (t > sim.burn_s || sim.v < 0.0f))
        {
            sim.h = sim.v = 0.0f;
            specific      = G;
        }
    }
}

void flight_sim_imu(uint64_t now_us, float accel_lsb, float gyro_lsb, int16_t accel[3], int16_t gyro[3])
{ // always upright, real noise stays in
    static float rest[3] = { 0 };
    static int seen      = 0;
    if (seen < 400)
    {
        seen++;
        for (int i = 0; i < 3; i++)
        {
            rest[i] += (accel[i] - rest[i]) / seen;
        }
    }
    if (sim.magic == SIM_FLYING)
    {
        step();
    }
    for (int i = 0; i < 3; i++)
    {
        float raw = accel[i] - rest[i] + (i == 0 ? specific / accel_lsb : 0.0f);
        accel[i]  = (int16_t)fmaxf(-32768.0f, fminf(32767.0f, raw));
    }
}

void flight_sim_baro(uint64_t now_us, float *pressure)
{
    if (sim.magic == SIM_FLYING)
    {
        float noise = *pressure - sim.ground;
        *pressure   = 101325.0f * powf(powf(sim.ground / 101325.0f, 0.190263f) - sim.h / 44330.8f, 1 / 0.190263f);
        *pressure += fabsf(noise) < 50.0f ? noise : 0.0f;
    }
}

static void start(float thrust, float burn_s)
{
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    sim.ground = s.pressure;
    sim.thrust = thrust;
    sim.burn_s = burn_s;
    sim.h = sim.v    = 0;
    sim.start_rtc_us = sim.rtc_us = esp_rtc_get_time_us();
    sim.magic                     = SIM_FLYING;
    drogue_dead                   = 0; // a fresh flight starts with the drogue assumed open (FL-17: press D)
}

static void dump(char *args)
{ // "g name offset": one line with up to 512 bytes and a checksum
    char name[32], path[48];
    long offset;
    static uint8_t data[512];
    static char line[1100];
    if (sscanf(args, "%31s %ld", name, &offset) != 2)
    {
        return;
    }
    snprintf(path, sizeof(path), "%s/%s", STORAGE_BASE_PATH, name);
    FILE *f  = fopen(path, "rb");
    size_t n = 0;
    if (f != NULL)
    {
        fseek(f, offset, SEEK_SET);
        n = fread(data, 1, sizeof(data), f);
        fclose(f);
    }
    for (size_t i = 0; i < n; i++)
    {
        sprintf(line + 2 * i, "%02x", data[i]);
    }
    line[2 * n] = '\0';
    printf("\n@G %ld %u %08lx %s\n", offset, (unsigned)n, (unsigned long)esp_rom_crc32_le(0, data, n), line);
}

static void list_cb(const char *name, size_t size, void *arg)
{
    printf("@L %s %u\n", name, (unsigned)size);
}

static unsigned stack_left(const char *task)
{
    TaskHandle_t handle = xTaskGetHandle(task);
    return handle != NULL ? (unsigned)uxTaskGetStackHighWaterMark(handle) : 0;
}

#ifdef BEAN_BATTERY_SIM
static void bat_report(void)
{
    printf("\n@B mv=%d usb=%d state=%s rem_ms=%lld\n",
           bean_battery_get_voltage_mv(),
           (int)bean_battery_is_usb_powered(),
           battery_state_name(bean_battery_get_state()),
           (long long)bean_battery_shutdown_remaining_ms());
}
#endif

static void run(char *c)
{
    bean_flight_status_t s;
    recorder_stats_t r;
    switch (c[0])
    {
    case 'a':
        printf("\n@A %s\n", esp_err_to_name(bean_flight_arm("serial")));
        break;
    case 'd':
        sim.magic = 0;
        specific  = G;
        printf("\n@A %s\n", esp_err_to_name(bean_flight_disarm("serial")));
        break;
    case 'D': // V4 (FL-17, FSD 265): toggle the dead-drogue scenario, "the drogue did not open"
        drogue_dead ^= 1;
        printf("\n@D drogue_dead=%d (1: the drogue did not open, the craft free-falls for FL-17)\n", (int)drogue_dead);
        break;
    case 's': // "s thrust burn": flight, "s 60 0.3" is a false launch
    {
        float thrust = 75, burn = 1.6f;
        sscanf(c + 1, "%f %f", &thrust, &burn);
        start(thrust, burn);
        printf("\n@S ok\n");
        break;
    }
    case 'g':
        dump(c + 1);
        break;
    case 'l':
        printf("\n");
        storage_iterate_files(list_cb, NULL);
        printf("@E\n");
        break;
    case 'x': // "x name": delete
        while (*++c == ' ')
        {
        }
        printf("\n@X %s\n", esp_err_to_name(storage_delete_file(c)));
        break;
    case 'f': // "f kb": fill the flash with a file
    {
        int kb = atoi(c + 1);
        static uint8_t zero[1024];
        FILE *f = fopen(STORAGE_BASE_PATH "/fill.tmp", "wb");
        while (f != NULL && kb-- > 0 && fwrite(zero, 1, sizeof(zero), f) == sizeof(zero))
        {
        }
        printf("\n@F %d\n", f != NULL ? fclose(f) : -1);
        break;
    }
    case 'w': // "w name hex": append
    {
        char name[32], path[48];
        int at = 0;
        if (sscanf(c + 1, "%31s %n", name, &at) == 1)
        {
            snprintf(path, sizeof(path), "%s/%s", STORAGE_BASE_PATH, name);
            FILE *f = fopen(path, "ab");
            unsigned value;
            int n = 0;
            for (const char *h = c + 1 + at; f != NULL && sscanf(h, "%2x", &value) == 1; h += 2, n++)
            {
                fputc((int)value, f);
            }
            printf("\n@W %d\n", f != NULL && fclose(f) == 0 ? n : -1);
        }
        break;
    }
    case 'E': // wipe the start of the external flash: the next start sees a new chip
    {
        const esp_partition_t *p =
          esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "storage");
        printf("\n@E %s\n", esp_err_to_name(esp_partition_erase_range(p, 0, p->size)));
        fflush(stdout);
        vTaskDelay(10);
        esp_restart();
    }
    case 'n':
        power_loss = SIM_FLYING;
        printf("\n@N ok\n");
        break;
    case 'r':
        esp_restart();
        break;
    case 'p':
        abort();
        break;
#ifdef BEAN_BATTERY_SIM
    case 'b': // "b <mv>": force the battery voltage, "b -1" back to the real reading
    {
        int mv = atoi(c + 1);
        bean_battery_sim_set_mv(mv);
        bat_report();
        break;
    }
    case 'u': // "u <0|1>": force USB power (1 in / 0 battery), "u -1" back to the real pin
    {
        bean_battery_sim_set_usb(atoi(c + 1));
        bat_report();
        break;
    }
    case 'q': // battery state
        bat_report();
        break;
#endif
    case '?':
        bean_flight_get_status(&s);
        recorder_get_stats(&r);
        char pyro[PYRO_CHANNELS + 1]; // V5: the state of every pyro channel, S A F
        for (int i = 0; i < PYRO_CHANNELS; i++)
            pyro[i] = "SAF"[bean_pyro_channel_state(i)];
        pyro[PYRO_CHANNELS] = '\0';
        printf("\n@? %s h=%.1f v=%.1f max=%.1f tilt=%.1f problems=%lx free=%lu gap=%lu missed=%lu dropped=%lu fill=%lu "
               "write=%lu failed=%d sim=%.1f dead=%d heap=%lu slow=%d minheap=%lu main=%u httpd=%u pyro=%s\n",
               flight_logic_state_name(s.state),
               s.height,
               s.velocity,
               s.max_height,
               s.tilt_deg,
               (unsigned long)s.problems,
               (unsigned long)s.free_kb,
               (unsigned long)s.longest_gap_us,
               (unsigned long)s.missed_samples,
               (unsigned long)r.dropped,
               (unsigned long)r.highest_fill,
               (unsigned long)r.longest_write_ms,
               r.write_failed,
               sim.magic == SIM_FLYING ? sim.h : 0.0f,
               (int)drogue_dead,
               (unsigned long)esp_get_free_heap_size(),
               s.slow_only,
               (unsigned long)esp_get_minimum_free_heap_size(),
               stack_left("main"),
               stack_left("httpd"),
               pyro);
        break;
    default:
        break;
    }
    fflush(stdout);
}

static void console_task(void *arg)
{
    static char line[600];
    int n = 0;
    while (1)
    {
        uint8_t c;
        while (usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1)
        {
            if (c == '\n')
            {
                line[n] = '\0';
                n       = 0;
                run(line);
            }
            else if (n < (int)sizeof(line) - 1)
            {
                line[n++] = (char)c;
            }
        }
        vTaskDelay(1);
    }
}

void flight_sim_init(void)
{
    if (esp_reset_reason() == ESP_RST_POWERON || !bean_flight_interrupted())
    {
        sim.magic = 0;
    }
    printf("\n*** SIMULATION BUILD, DO NOT FLY ***\n");
    xTaskCreatePinnedToCore(console_task, "sim_console", 6144, NULL, 3, NULL, 0);
}
#endif
