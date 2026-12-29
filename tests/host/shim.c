// Flat interface to flight_logic.c for the Python tests
#include "flight_logic.h"
#include "flight_log.h"
#include "safe_sector.h"
#include <stdlib.h>
#include <string.h>

flight_logic_t *shim_new(int axis, int stuck, int imu_stuck, int sign)
{
    flight_logic_t *fl        = malloc(sizeof(*fl));
    flight_config_t config    = flight_logic_default_config();
    config.long_axis          = axis;
    config.up_sign            = (float)sign;
    config.baro_stuck_samples = stuck;
    config.imu_stuck_samples  = imu_stuck;
    flight_logic_init(fl, &config);
    return fl;
}

// The mounting that the device uses: axis + 1, negative when that axis points to the tail
int shim_default_mounting(void)
{
    flight_config_t config = flight_logic_default_config();
    return (config.long_axis + 1) * (config.up_sign < 0 ? -1 : 1);
}

double shim_pad_tilt(const flight_logic_t *fl, double x, double y, double z)
{
    const float accel[3] = { (float)x, (float)y, (float)z };
    return flight_logic_pad_tilt_deg(fl, accel);
}

void shim_free(flight_logic_t *fl)
{
    free(fl);
}

// flags: 1 accel ok, 2 accel saturated, 4 gyro ok, 8 barometer ok
int shim_step(flight_logic_t *fl,
              double t,
              double p,
              double ax,
              double ay,
              double az,
              double gx,
              double gy,
              double gz,
              int flags)
{
    flight_sample_t s = { .time_us         = (uint64_t)(t * 1e6 + 0.5),
                          .accel           = { (float)ax, (float)ay, (float)az },
                          .gyro            = { (float)gx, (float)gy, (float)gz },
                          .pressure        = (float)p,
                          .accel_valid     = flags & 1,
                          .accel_saturated = flags & 2,
                          .gyro_valid      = flags & 4,
                          .baro_valid      = flags & 8 };
    return flight_logic_step(fl, &s);
}

int shim_arm(flight_logic_t *fl, int armed)
{
    return armed ? flight_logic_arm(fl) : flight_logic_disarm(fl);
}

int shim_dual(flight_logic_t *fl, int on)
{
    fl->dual = on != 0;
    return 1;
}

int shim_enter_main(flight_logic_t *fl, int reason)
{
    return flight_logic_enter_main(fl, (flight_reason_t)reason);
}

int shim_baro_ok(const flight_logic_t *fl)
{
    return flight_logic_baro_ok(fl);
}

// Same as a reset on the device: only the stored copy survives, and the clock restarts
int shim_resume(flight_logic_t *fl, double now, double outage)
{
    return flight_logic_resume(fl, (uint64_t)(now * 1e6), (float)outage);
}

void shim_get(const flight_logic_t *fl, double *out)
{
    const double v[] = { fl->state,
                         fl->h,
                         fl->v,
                         fl->vi,
                         fl->baro_velocity,
                         flight_logic_tilt_deg(fl),
                         fl->max_height,
                         fl->max_velocity,
                         fl->backup_timer_s,
                         fl->saturated,
                         fl->burnout,
                         fl->ground_pressure,
                         fl->accel_unusable };
    memcpy(out, v, sizeof(v));
}

void shim_event(const flight_logic_t *fl, double *out)
{
    const double v[] = { fl->event.type, fl->event.from, fl->event.to, fl->event.reason };
    memcpy(out, v, sizeof(v));
}

const char *shim_reason(int reason)
{
    return flight_logic_reason_name((flight_reason_t)reason);
}

int shim_size(void)
{
    return (int)sizeof(flight_logic_t);
}

// Flight log: the Python side drives the ring and the encoders, and compares the CSV with tools/flightlog.py
static flog_ring_t ring;
static uint8_t ring_data[4096];

void log_reset(int size)
{
    static uint32_t session;
    flog_ring_init(&ring, ring_data, (size_t)size);
    ring.session = session++;
    flog_ring_reset(&ring);
}

int log_put_imu(uint32_t t, const int16_t *v, int overwrite)
{
    uint8_t r[FLOG_MAX_RECORD];
    return flog_ring_put(&ring, r, flog_imu(r, t, v, v + 3), overwrite);
}

int log_put_baro(uint32_t t, double p, double c, int overwrite)
{
    uint8_t r[FLOG_MAX_RECORD];
    return flog_ring_put(&ring, r, flog_baro(r, t, (float)p, (float)c), overwrite);
}

int log_put_battery(uint32_t t, int mv, int overwrite)
{
    uint8_t r[FLOG_MAX_RECORD];
    return flog_ring_put(&ring, r, flog_battery(r, t, mv), overwrite);
}

int log_put_flight(uint32_t t, const flight_logic_t *fl, int event, int overwrite)
{
    uint8_t r[FLOG_MAX_RECORD];
    return flog_ring_put(&ring, r, event ? flog_event(r, t, &fl->event) : flog_estimate(r, t, fl), overwrite);
}

void log_trim(uint32_t t)
{
    flog_ring_trim(&ring, t);
}

int log_get(uint8_t *out, int max, int stale)
{
    return (int)flog_ring_get(&ring, ring.session - (uint32_t)stale, out, (size_t)max);
}

int log_lost(void)
{
    return (int)ring.dropped;
}

void log_header(uint8_t *out, double ground, uint32_t launch)
{
    flog_header_t h = { .firmware        = "test",
                        .device_id       = { 1, 2, 3, 4, 5, 6 },
                        .mounting        = -1,
                        .accel_lsb       = 24 * 9.80665f / 32768,
                        .gyro_lsb        = 2000 * 0.0174532925f / 32768,
                        .ground_pressure = (float)ground,
                        .launch_time     = launch,
                        .fast_hz         = 400,
                        .slow_hz         = 25,
                        .launch_accel_g  = 2 };
    flog_encode_header(&h, out);
}

typedef struct
{
    char *out;
    size_t n, max;
} sink_t;

static bool sink(const char *text, size_t n, void *arg)
{
    sink_t *s = arg;
    if (s->n + n > s->max)
    {
        return false;
    }
    memcpy(s->out + s->n, text, n);
    s->n += n;
    return true;
}

int log_csv(const uint8_t *data, int n, int chunk, char *out, int max)
{
    static flog_csv_t c;
    sink_t s = { out, 0, (size_t)max };
    flog_csv_init(&c, sink, &s);
    for (int i = 0; i < n; i += chunk)
    {
        if (!flog_csv_feed(&c, data + i, (size_t)(n - i < chunk ? n - i : chunk)))
        {
            return -1;
        }
    }
    return flog_csv_finish(&c) ? (int)s.n : -1;
}

int log_settings(uint8_t *out, uint32_t time, const char *text)
{
    int n = 0;
    for (size_t part = 0, k = 1; k > 0; part++)
    {
        k = flog_settings(out + n, time, text, part);
        n += (int)k;
    }
    return n;
}

int log_summary(const uint8_t *data, int n, int chunk, double *out)
{
    static flog_summarizer_t s;
    static float heights[4400];
    flog_summary_t r;
    flog_summary_init(&s, heights, 4400);
    for (int i = 0; i < n; i += chunk)
    {
        if (!flog_summary_feed(&s, data + i, (size_t)(n - i < chunk ? n - i : chunk)))
        {
            return 0;
        }
    }
    if (!flog_summary_finish(&s, &r))
    {
        return 0;
    }
    const double v[] = {
        r.max_height, r.apogee_s, r.max_accel, r.accel_limited, r.landed, r.duration_s, r.landing_speed
    };
    memcpy(out, v, sizeof(v));
    return 1;
}

// Flash model for safe_sector: the power fails during operation number `cut`, halfway that operation
#define T_SECTORS 4
static uint8_t flash_j[4][SAFE_SECTOR_SIZE], flash_t[T_SECTORS][SAFE_SECTOR_SIZE];
static int cut, op;
static safe_sector_t safe;

static bool flash_op(uint8_t *at, const uint8_t *data, size_t n)
{ // data NULL = erase
    op++;
    size_t todo = cut == 0 || op < cut ? n : (op == cut ? n / 2 : 0);
    for (size_t i = 0; i < todo; i++)
    {
        at[i] = data != NULL ? at[i] & data[i] : 0xFF;
    }
    return todo == n;
}

static bool j_read(size_t a, void *d, size_t n)
{
    memcpy(d, &flash_j[0][0] + a, n);
    return true;
}

static bool j_erase(size_t a)
{
    return flash_op(&flash_j[0][0] + a, NULL, SAFE_SECTOR_SIZE);
}

static bool j_write(size_t a, const void *d, size_t n)
{
    return flash_op(&flash_j[0][0] + a, d, n);
}

static bool t_read(uint32_t s, void *d)
{
    memcpy(d, flash_t[s], SAFE_SECTOR_SIZE);
    return true;
}

static bool t_rewrite(uint32_t s, const void *d)
{
    return flash_op(flash_t[s], NULL, SAFE_SECTOR_SIZE) && flash_op(flash_t[s], d, SAFE_SECTOR_SIZE);
}

static const safe_sector_io_t safe_io = { j_read, j_erase, j_write, t_read, t_rewrite, 4 };

void safe_wipe(void)
{
    memset(flash_j, 0xFF, sizeof(flash_j));
    memset(flash_t, 0xFF, sizeof(flash_t));
}

int safe_boot(int cut_at)
{
    cut = cut_at;
    op  = 0;
    return safe_sector_start(&safe, &safe_io);
}

int safe_put(int sector, const uint8_t *data, int cut_at, int direct)
{
    cut = cut_at;
    op  = 0;
    return direct ? t_rewrite((uint32_t)sector, data) : safe_sector_write(&safe, (uint32_t)sector, data);
}

void safe_peek(int sector, uint8_t *data)
{
    memcpy(data, flash_t[sector], SAFE_SECTOR_SIZE);
}
