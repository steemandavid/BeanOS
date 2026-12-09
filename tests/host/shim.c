// Flat interface to flight_logic.c for the Python tests
#include "flight_logic.h"
#include <stdlib.h>
#include <string.h>

flight_logic_t *shim_new(int axis, int stuck)
{
    flight_logic_t *fl        = malloc(sizeof(*fl));
    flight_config_t config    = flight_logic_default_config();
    config.long_axis          = axis;
    config.baro_stuck_samples = stuck;
    flight_logic_init(fl, &config);
    return fl;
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
