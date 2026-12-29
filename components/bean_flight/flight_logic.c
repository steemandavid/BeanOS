#include "flight_logic.h"
#include <math.h>
#include <string.h>

#define G             9.80665f
#define RAD_TO_DEG    57.29578f
#define STEP_S        0.01f
#define MAX_STEP_S    0.1f
#define BLOCK_SAMPLES 100 // 1 s

// Pad
#define STILL_ACCEL_STD  0.6f
#define STILL_GYRO       0.15f // rad/s
#define GROUND_AVERAGING 10 // s

// Estimate (FL-07)
#define ACCEL_NOISE           1.5f
#define ACCEL_NOISE_SATURATED 60.0f
#define ACCEL_NOISE_NONE      30.0f // no usable accelerometer: the barometer leads
#define BARO_NOISE_PAD        1.0f
#define BARO_NOISE_FLIGHT     1.5f
#define MACH_START            248.0f
#define MACH_SPAN             80.0f
#define MACH_MIN_WEIGHT       0.1f
#define CLAMP_SPEED           200.0f
#define CLAMP_HEIGHT          30.0f
#define SENSOR_TIMEOUT_US     500000
#define PAD_BARO_FAILED_US    1000000 // armed without a barometer for this long: back to PRELAUNCH
#define IMU_SAME_ACCEL        1e-4f // far below one sensor step, only covers rounding of the average
#define IMU_SAME_GYRO         1e-5f
#define JUMP_PRESSURE         2000.0f // Pa between two readings: impossible below CLAMP_SPEED
#define JUMP_SAMPLES          20 // after this many readings the new level is accepted

// Launch (FL-02, FL-03)
#define LAUNCH_SPEED    5.0f
#define LAUNCH_HEIGHT   20.0f
#define LAUNCH_SAMPLES  5
#define CONFIRM_HEIGHT  15.0f
#define CONFIRM_SAMPLES 5
#define CONFIRM_TIMEOUT 4.0f
// Confirmation without a barometer needs one uninterrupted push that no knock can give: 0.5 s or 40 m/s
#define THRUST_MIN_G    1.0f
#define THRUST_SAMPLES  50
#define THRUST_SPEED    40.0f
#define THRUST_MAX_SAME 5 // identical IMU samples: probably frozen, so no evidence
// B35: a start seen by the barometer only is confirmed when the accelerometer felt a push too: 1.5 m/s gained above
// 0.2 g. Low on purpose: the weakest rocket that can fly gives more, and a pressure change on the pad gives nothing.
// A sum and not a row of samples, because vibration interrupts every row. A sample counts for 2 g at most, so a
// single knock is not enough, and an old push is forgotten within 1.5 s
#define PUSH_LEAK_G     0.2f
#define PUSH_MAX_G      2.0f
#define PUSH_SPEED      1.5f
#define PUSH_SPEED_MAX  3.0f
#define BURNOUT_DECEL   2.5f // FL-05
#define BURNOUT_SAMPLES 10
#define BURNOUT_LATEST  15.0f
#define RELIGHT_MIN_V   30.0f

// Apogee (FL-04, FL-06, FL-18, FL-19)
#define APOGEE_SAMPLES       10
#define MACH_LOCK_SPEED      100.0f
#define BARO_CONFIRM_SPEED   5.0f
#define CONFIRM_WAIT_SAMPLES 200
#define CONFIRM_WAIT_RESET   50 // climbing again for 0.5 s starts a new wait
#define BARO_UNKNOWN_S       1.0f // longest time the barometer speed counts as unknown after a restart
#define BARO_DOWN_SPEED      8.0f
#define BARO_DOWN_SAMPLES    30
#define BARO_DOWN_MAX_V      30.0f
#define TIMER_HOLD_CLIMB     10.0f

// Landing (FL-10)
#define LAND_RANGE   4.0f
#define LAND_TIMEOUT 900.0f

static const char *const state_names[]  = { "PRELAUNCH", "ARMED",  "LAUNCH", "ASCENT",
                                            "DESCENT",   "DROGUE", "MAIN",   "LANDED" };
static const char *const reason_names[] = {
    "none",         "user",         "accel",   "height",   "false_launch",
    "decel",        "time_limit",   "relight", "velocity", "velocity_unconfirmed",
    "baro_descent", "backup_timer", "still",   "restart",  "fast_descent",
    "sensor_failed"
};

const char *flight_logic_state_name(flight_state_t state)
{
    return (unsigned)state < FLIGHT_STATE_COUNT ? state_names[state] : "UNKNOWN";
}

const char *flight_logic_reason_name(flight_reason_t reason)
{
    return (unsigned)reason < FLIGHT_REASON_COUNT ? reason_names[reason] : "unknown";
}

float flight_logic_altitude(float pressure, float ground_pressure)
{
    // Difference of two standard atmosphere heights, so the scale does not depend on the weather at the pad
    return 44330.8f * (powf(ground_pressure / 101325.0f, 0.190263f) - powf(pressure / 101325.0f, 0.190263f));
}

static float clampf(float x, float low, float high)
{
    return x < low ? low : (x > high ? high : x);
}

static float seconds_since(uint64_t now, uint64_t then)
{
    // Signed difference: after a restart launch_us can lie before the zero of the new clock
    int64_t diff = (int64_t)(now - then);
    return diff > 0 ? (float)diff * 1e-6f : 0.0f;
}

static bool in_flight(const flight_logic_t *fl)
{
    return fl->state >= FLIGHT_STATE_LAUNCH && fl->state <= FLIGHT_STATE_MAIN;
}

float flight_logic_tilt_deg(const flight_logic_t *fl)
{
    return acosf(clampf(fl->config.up_sign * fl->up[fl->config.long_axis], -1.0f, 1.0f)) * RAD_TO_DEG;
}

float flight_logic_pad_tilt_deg(const flight_logic_t *fl, const float a[3])
{
    float norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    return norm < 1.0f ? 0.0f
                       : acosf(clampf(fl->config.up_sign * a[fl->config.long_axis] / norm, -1.0f, 1.0f)) * RAD_TO_DEG;
}

flight_config_t flight_logic_default_config(void)
{
    // FL-15 (B40): USB and battery connectors down, LEDs up. The x axis of the sensor then reads +1 g (measured on the
    // SkyBean Nano E2.10, 2026-12-28)
    return (flight_config_t){
        .long_axis = 0, .up_sign = 1.0f, .launch_accel_g = 2.0f, .baro_stuck_samples = 8, .imu_stuck_samples = 50
    };
}

static void reset_estimate(flight_logic_t *fl)
{
    fl->h = fl->v = fl->bias = fl->vi = 0.0f;
    memset(fl->p, 0, sizeof(fl->p));
    fl->p[0][0] = fl->p[1][1] = fl->p[2][2] = 0.1f;
    fl->max_height = fl->max_velocity = 0.0f;
    fl->n_launch_accel = fl->n_launch_height = fl->n_confirm = fl->n_burnout = 0;
    fl->n_relight = fl->n_down = fl->n_baro_down = fl->n_wait = 0;
    fl->saturated = fl->burnout = fl->accel_unusable = false;
    fl->n_reverse                                    = 0;
    fl->reverse_us                                   = 0;
    fl->n_up = fl->n_pad_unsaturated = fl->n_thrust = 0;
    fl->thrust_speed = fl->push_speed = 0.0f;
    fl->pad_saturated = fl->thrust_seen = false;
    fl->axial = fl->vertical = 0.0f;
    fl->inertial_ok          = true;
    fl->backup_timer_s       = 0.0f;
    fl->land_count = fl->land_n = 0;
    fl->land_sum                = 0.0f;
}

void flight_logic_init(flight_logic_t *fl, const flight_config_t *config)
{
    memset(fl, 0, sizeof(*fl));
    fl->config = *config;
    if (fl->config.long_axis < 0 || fl->config.long_axis > 2)
    {
        fl->config.long_axis = 0;
    }
    fl->config.up_sign           = fl->config.up_sign < 0.0f ? -1.0f : 1.0f;
    fl->accel_scale              = 1.0f;
    fl->up[fl->config.long_axis] = fl->config.up_sign;
    reset_estimate(fl);
}

static void emit(flight_logic_t *fl, flight_event_type_t type, flight_state_t to, flight_reason_t reason)
{
    fl->event = (flight_event_t){
        .type              = type,
        .from              = fl->state,
        .to                = to,
        .reason            = reason,
        .time_us           = fl->last_us,
        .height            = fl->h,
        .velocity          = fl->v,
        .inertial_velocity = fl->vi,
        .baro_velocity     = fl->baro_velocity,
        .tilt_deg          = flight_logic_tilt_deg(fl),
        .backup_timer_s    = fl->backup_timer_s,
        .saturated         = fl->saturated,
        .thrust_mismatch   = fl->accel_unusable,
    };
    fl->state = to;
}

bool flight_logic_arm(flight_logic_t *fl)
{
    if (fl->state != FLIGHT_STATE_PRELAUNCH)
    {
        return false;
    }
    reset_estimate(fl);
    emit(fl, FLIGHT_EVENT_STATE, FLIGHT_STATE_ARMED, FLIGHT_REASON_USER);
    return true;
}

bool flight_logic_disarm(flight_logic_t *fl)
{
    // SAF-05: also possible after a launch that is not confirmed yet
    if (fl->state != FLIGHT_STATE_ARMED && fl->state != FLIGHT_STATE_LAUNCH)
    {
        return false;
    }
    reset_estimate(fl);
    emit(fl, FLIGHT_EVENT_STATE, FLIGHT_STATE_PRELAUNCH, FLIGHT_REASON_USER);
    return true;
}

// Ground level, attitude and gyro offset come from 1 s blocks. Ignition can start inside a block, so attitude is
// only taken over one block later, and the ground level FLIGHT_GROUND_BLOCKS later (FL-01).
static void finish_pad_block(flight_logic_t *fl)
{
    if (fl->pending_still)
    {
        memcpy(fl->up, fl->pending_up, sizeof(fl->up));
        fl->accel_scale = fl->pending_scale;
        fl->attitude_ok = true;
        if (fl->pending_gyro_ok)
        {
            memcpy(fl->gyro_bias, fl->pending_gyro, sizeof(fl->gyro_bias));
        }
    }
    fl->pending_still = false;
    if (fl->block_accel_n > BLOCK_SAMPLES / 2)
    {
        float mean2 = 0.0f, gyro2 = 0.0f;
        for (int i = 0; i < 3; i++)
        {
            fl->block_accel[i] /= fl->block_accel_n;
            mean2 += fl->block_accel[i] * fl->block_accel[i];
        }
        fl->pending_gyro_ok = fl->block_gyro_n > BLOCK_SAMPLES / 2;
        for (int i = 0; i < 3 && fl->pending_gyro_ok; i++)
        {
            fl->pending_gyro[i] = fl->block_gyro[i] / fl->block_gyro_n;
            gyro2 += fl->pending_gyro[i] * fl->pending_gyro[i];
        }
        float norm        = sqrtf(mean2);
        float variance    = fl->block_accel2 / fl->block_accel_n - mean2;
        fl->pending_still = norm > 0.85f * G && norm < 1.15f * G && variance < STILL_ACCEL_STD * STILL_ACCEL_STD &&
                            gyro2 < STILL_GYRO * STILL_GYRO;
        for (int i = 0; i < 3 && fl->pending_still; i++)
        {
            fl->pending_up[i] = fl->block_accel[i] / norm;
        }
        fl->pending_scale = fl->pending_still ? G / norm : 1.0f;
    }
    if (fl->block_baro_n > BLOCK_SAMPLES / 2)
    {
        float pressure = fl->block_pressure / fl->block_baro_n;
        if (fl->ground_queued == FLIGHT_GROUND_BLOCKS)
        {
            fl->ground_updates += fl->ground_updates < GROUND_AVERAGING;
            fl->ground_pressure += (fl->ground_queue[0] - fl->ground_pressure) / fl->ground_updates;
            memmove(fl->ground_queue, fl->ground_queue + 1, sizeof(float) * (FLIGHT_GROUND_BLOCKS - 1));
            fl->ground_queued--;
        }
        else if (fl->ground_updates == 0)
        { // Just started: use what is there until the first block is old enough
            fl->ground_pressure = fl->ground_queued == 0 ? pressure : fl->ground_pressure;
        }
        fl->ground_queue[fl->ground_queued++] = pressure;
    }
    memset(fl->block_accel, 0, sizeof(fl->block_accel));
    memset(fl->block_gyro, 0, sizeof(fl->block_gyro));
    fl->block_accel2 = fl->block_pressure = 0.0f;
    fl->block_n = fl->block_accel_n = fl->block_gyro_n = fl->block_baro_n = 0;
}

static void update_pad_reference(flight_logic_t *fl, const flight_sample_t *s)
{
    for (int i = 0; i < 3; i++)
    {
        fl->block_accel[i] += s->accel_valid ? s->accel[i] : 0.0f;
        fl->block_accel2 += s->accel_valid ? s->accel[i] * s->accel[i] : 0.0f;
        fl->block_gyro[i] += s->gyro_valid ? s->gyro[i] : 0.0f;
    }
    fl->block_accel_n += s->accel_valid;
    fl->block_gyro_n += s->gyro_valid;
    if (s->baro_valid)
    {
        fl->block_pressure += s->pressure;
        fl->block_baro_n++;
    }
    if (++fl->block_n >= BLOCK_SAMPLES)
    {
        finish_pad_block(fl);
    }
}

static void predict(flight_logic_t *fl, float a, float noise, float dt)
{
    float(*p)[3] = fl->p;
    fl->h += fl->v * dt + 0.5f * a * dt * dt;
    fl->v += a * dt;
    // P = F P F' with F = [1 dt -dt2/2; 0 1 -dt; 0 0 1]
    float k = -0.5f * dt * dt, f[3][3];
    for (int j = 0; j < 3; j++)
    {
        f[0][j] = p[0][j] + dt * p[1][j] + k * p[2][j];
        f[1][j] = p[1][j] - dt * p[2][j];
        f[2][j] = p[2][j];
    }
    for (int i = 0; i < 3; i++)
    {
        p[i][0] = f[i][0] + dt * f[i][1] + k * f[i][2];
        p[i][1] = f[i][1] - dt * f[i][2];
        p[i][2] = f[i][2];
    }
    float q = noise * noise * dt * dt;
    p[0][0] += 0.25f * q * dt * dt;
    p[0][1] += 0.5f * q * dt;
    p[1][1] += q;
    p[1][0] = p[0][1];
    p[2][0] = p[0][2];
    p[2][1] = p[1][2];
}

static void correct(flight_logic_t *fl, float height)
{
    float weight = 1.0f, noise = in_flight(fl) ? BARO_NOISE_FLIGHT : BARO_NOISE_PAD;
    if (fl->v > MACH_START)
    {
        weight = fmaxf(MACH_MIN_WEIGHT, 1.0f - (fl->v - MACH_START) / MACH_SPAN);
    }
    noise /= weight;
    float(*p)[3]  = fl->p;
    float s       = p[0][0] + noise * noise;
    float gain[3] = { p[0][0] / s, p[1][0] / s, p[2][0] / s };
    float row[3]  = { p[0][0], p[0][1], p[0][2] };
    float error   = height - fl->h;
    if (fl->v > CLAMP_SPEED)
    {
        error = clampf(error, -CLAMP_HEIGHT, CLAMP_HEIGHT);
    }
    fl->h += gain[0] * error;
    fl->v += gain[1] * error;
    if (!in_flight(fl))
    {
        fl->bias = clampf(fl->bias + gain[2] * error, -1.0f, 1.0f);
    }
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            p[i][j] -= gain[i] * row[j];
        }
    }
}

static void update_baro_velocity(flight_logic_t *fl, float height)
{
    fl->baro_height                 = height;
    fl->baro_window[fl->baro_index] = height;
    fl->baro_index                  = (fl->baro_index + 1) % FLIGHT_BARO_WINDOW;
    fl->baro_count += fl->baro_count < FLIGHT_BARO_WINDOW;
    if (fl->baro_count < FLIGHT_BARO_WINDOW)
    {
        return;
    }
    const int half = FLIGHT_BARO_WINDOW / 2;
    float diff     = 0.0f;
    for (int i = 0; i < half; i++)
    { // baro_index is now the oldest sample. Differences keep the float error small at high altitude
        diff += fl->baro_window[(fl->baro_index + half + i) % FLIGHT_BARO_WINDOW] -
                fl->baro_window[(fl->baro_index + i) % FLIGHT_BARO_WINDOW];
    }
    fl->baro_velocity = diff / half / (half * STEP_S);
}

static void rotate_up(flight_logic_t *fl, const float gyro[3], float dt)
{
    float w[3], d[3], *u = fl->up;
    for (int i = 0; i < 3; i++)
    {
        w[i] = (gyro[i] - fl->gyro_bias[i]) * dt;
    }
    d[0] = u[1] * w[2] - u[2] * w[1];
    d[1] = u[2] * w[0] - u[0] * w[2];
    d[2] = u[0] * w[1] - u[1] * w[0];
    // Second order term, needed when the rocket spins fast
    float e[3] = { d[1] * w[2] - d[2] * w[1], d[2] * w[0] - d[0] * w[2], d[0] * w[1] - d[1] * w[0] };
    float norm = 0.0f;
    for (int i = 0; i < 3; i++)
    {
        u[i] += d[i] + 0.5f * e[i];
        norm += u[i] * u[i];
    }
    norm = sqrtf(norm);
    for (int i = 0; i < 3; i++)
    {
        u[i] /= norm;
    }
}

// True when the height stayed within LAND_RANGE for 10 s, based on 1 s means
static bool height_is_steady(flight_logic_t *fl, bool baro_ok)
{
    if (!baro_ok)
    {
        fl->land_count = fl->land_n = 0;
        fl->land_sum                = 0.0f;
        return false;
    }
    fl->land_sum += fl->baro_height;
    if (++fl->land_n < BLOCK_SAMPLES)
    {
        return false;
    }
    if (fl->land_count == FLIGHT_LAND_BLOCKS)
    {
        memmove(fl->land_blocks, fl->land_blocks + 1, sizeof(float) * (FLIGHT_LAND_BLOCKS - 1));
        fl->land_count--;
    }
    fl->land_blocks[fl->land_count++] = fl->land_sum / fl->land_n;
    fl->land_sum                      = 0.0f;
    fl->land_n                        = 0;
    if (fl->land_count < FLIGHT_LAND_BLOCKS)
    {
        return false;
    }
    float low = fl->land_blocks[0], high = fl->land_blocks[0];
    for (int i = 1; i < FLIGHT_LAND_BLOCKS; i++)
    {
        low  = fminf(low, fl->land_blocks[i]);
        high = fmaxf(high, fl->land_blocks[i]);
    }
    return high - low < LAND_RANGE;
}

static bool go(flight_logic_t *fl, flight_state_t to, flight_reason_t reason)
{
    emit(fl, FLIGHT_EVENT_STATE, to, reason);
    return true;
}

bool flight_logic_enter_main(flight_logic_t *fl, flight_reason_t reason)
{
    if (fl->state != FLIGHT_STATE_DROGUE)
    {
        return false;
    }
    return go(fl, FLIGHT_STATE_MAIN, reason);
}

static bool step_armed(flight_logic_t *fl, float net_accel, bool accel_ok, bool baro_ok, uint64_t now)
{
    bool thrust        = accel_ok && net_accel > fl->config.launch_accel_g * G && fl->v > LAUNCH_SPEED;
    fl->n_launch_accel = thrust ? fl->n_launch_accel + 1 : 0;
    // Thrust in the wrong direction: the board was turned after the last measurement at rest (FL-15)
    fl->n_reverse       = accel_ok && net_accel < -(fl->config.launch_accel_g + 1.0f) * G ? fl->n_reverse + 1 : 0;
    fl->reverse_us      = fl->n_reverse >= LAUNCH_SAMPLES ? now : fl->reverse_us;
    fl->n_launch_height = baro_ok && fl->h > LAUNCH_HEIGHT ? fl->n_launch_height + 1 : 0;
    if (fl->n_launch_accel < LAUNCH_SAMPLES && fl->n_launch_height < LAUNCH_SAMPLES)
    {
        return false;
    }
    bool turned =
      fl->n_launch_accel < LAUNCH_SAMPLES && fl->reverse_us != 0 && seconds_since(now, fl->reverse_us) < 10.0f;
    // A logger may leave upside down (FL-16 only warns): the thrust then points to the tail. The barometer still works
    bool upside_down = fl->attitude_ok && fl->config.up_sign * fl->up[fl->config.long_axis] < 0.0f;
    if (turned || upside_down)
    {
        fl->accel_unusable = true;
        accel_ok           = false;
    }
    fl->launch_us     = now;
    fl->vi            = fl->v;
    fl->tilt_ok       = fl->attitude_ok;
    fl->inertial_ok   = accel_ok;
    fl->saturated     = fl->pad_saturated;
    fl->pad_saturated = false;
    fl->push_seen     = fl->n_launch_accel >= LAUNCH_SAMPLES || fl->push_speed > PUSH_SPEED;
    return go(
      fl, FLIGHT_STATE_LAUNCH, fl->n_launch_accel >= LAUNCH_SAMPLES ? FLIGHT_REASON_ACCEL : FLIGHT_REASON_HEIGHT);
}

// Burnout is measured along the rocket axis, so a wrong tilt cannot disturb it (FL-05)
static bool update_burnout(flight_logic_t *fl, float axial_net, bool accel_ok, float flight_s)
{
    fl->n_burnout = accel_ok && axial_net < -BURNOUT_DECEL ? fl->n_burnout + 1 : 0;
    if (!fl->burnout)
    {
        bool measured = fl->n_burnout >= BURNOUT_SAMPLES;
        if (!measured && accel_ok && flight_s < BURNOUT_LATEST)
        {
            return false;
        }
        fl->burnout   = true;
        fl->n_relight = 0;
        fl->backup_timer_s =
          accel_ok && !fl->saturated ? flight_s + 1.1f * fmaxf(fl->v, 0.0f) / G + 1.0f : 0.0f; // FL-06
        emit(fl,
             FLIGHT_EVENT_BURNOUT,
             fl->state,
             measured                                 ? FLIGHT_REASON_DECELERATION
             : !accel_ok && flight_s < BURNOUT_LATEST ? FLIGHT_REASON_SENSOR_FAILED
                                                      : FLIGHT_REASON_TIME_LIMIT);
        return true;
    }
    bool thrust   = accel_ok && axial_net > fl->config.launch_accel_g * G && fl->v > RELIGHT_MIN_V;
    fl->n_relight = thrust && flight_s < BURNOUT_LATEST ? fl->n_relight + 1 : 0;
    if (fl->n_relight >= BURNOUT_SAMPLES)
    {
        fl->burnout        = false;
        fl->backup_timer_s = 0.0f;
        fl->n_down = fl->n_baro_down = fl->n_wait = 0;
        emit(fl, FLIGHT_EVENT_RELIGHT, fl->state, FLIGHT_REASON_RELIGHT);
        return true;
    }
    return false;
}

// Any push along the rocket, counted from before the launch detection. It drains away at rest. Also called without a new
// reading, with the last value: an accelerometer that answers only now and then must not keep a flight unconfirmed
static void update_push(flight_logic_t *fl, float axial_net, float dt)
{
    if (fl->same_imu < THRUST_MAX_SAME)
    {
        float gain     = (fminf(axial_net, PUSH_MAX_G * G) - PUSH_LEAK_G * G) * dt;
        fl->push_speed = clampf(fl->push_speed + gain, 0.0f, PUSH_SPEED_MAX);
    }
}

// An uninterrupted push along the rocket, counted from before the launch detection
static void update_thrust(flight_logic_t *fl, float axial_net, float dt)
{
    if (axial_net <= THRUST_MIN_G * G)
    {
        fl->n_thrust     = 0;
        fl->thrust_speed = 0.0f;
    }
    else if (fl->same_imu < THRUST_MAX_SAME)
    {
        fl->n_thrust++;
        fl->thrust_speed += axial_net * dt;
    }
}

static flight_reason_t find_apogee(flight_logic_t *fl, bool accel_ok, bool baro_ok, float flight_s)
{
    // Just after a restart the barometer speed is unknown, which is not the same as "not climbing"
    bool unknown = baro_ok && fl->baro_count < FLIGHT_BARO_WINDOW && fl->resume_us != 0 &&
                   seconds_since(fl->last_us, fl->resume_us) < BARO_UNKNOWN_S;
    if (fl->backup_timer_s > 0.0f && flight_s > fl->backup_timer_s && !unknown &&
        !(baro_ok && fl->baro_velocity > TIMER_HOLD_CLIMB))
    {
        return FLIGHT_REASON_BACKUP_TIMER;
    }
    bool baro_down  = baro_ok && fl->baro_velocity < -BARO_DOWN_SPEED && fl->v < BARO_DOWN_MAX_V;
    fl->n_down      = fl->v < 0.0f ? fl->n_down + 1 : 0;
    fl->n_baro_down = baro_down ? fl->n_baro_down + 1 : 0;
    fl->n_up        = fl->v > 0.0f ? fl->n_up + 1 : 0;
    if (fl->n_up >= CONFIRM_WAIT_RESET)
    {
        fl->n_wait = 0;
    }
    if (accel_ok && fl->inertial_ok && !fl->saturated && fl->vi > MACH_LOCK_SPEED)
    { // FL-18
        fl->n_wait = 0;
        return FLIGHT_REASON_NONE;
    }
    if (fl->n_down >= APOGEE_SAMPLES)
    { // FL-19
        fl->n_wait++;
        if (!unknown && (!baro_ok || fl->baro_velocity < BARO_CONFIRM_SPEED))
        {
            return FLIGHT_REASON_VELOCITY;
        }
        if (fl->n_wait > CONFIRM_WAIT_SAMPLES)
        {
            return FLIGHT_REASON_VELOCITY_UNCONFIRMED;
        }
    }
    else if (fl->n_baro_down >= BARO_DOWN_SAMPLES)
    {
        return FLIGHT_REASON_BARO_DESCENT;
    }
    return FLIGHT_REASON_NONE;
}

static bool baro_stuck(const flight_logic_t *fl)
{
    return fl->config.baro_stuck_samples > 0 && fl->same_pressure >= fl->config.baro_stuck_samples;
}

bool flight_logic_baro_ok(const flight_logic_t *fl)
{
    return fl->last_pressure > 0.0f && !baro_stuck(fl) && fl->last_us - fl->baro_ok_us < SENSOR_TIMEOUT_US;
}

// FL-11: a working IMU always has some noise. All six values identical for a while means it is frozen
static void update_imu_stuck(flight_logic_t *fl, const flight_sample_t *s)
{
    bool same = true;
    for (int i = 0; i < 6; i++)
    {
        float value = i < 3 ? s->accel[i] : s->gyro[i - 3];
        same &= fabsf(value - fl->last_imu[i]) <= (i < 3 ? IMU_SAME_ACCEL : IMU_SAME_GYRO);
        fl->last_imu[i] = value;
    }
    fl->same_imu = same && fl->config.imu_stuck_samples > 0 ? fl->same_imu + 1 : 0;
}

// A barometer that resets in flight can give wrong readings for a moment. Skip a sudden jump, but not for long:
// if the new level stays, it is used
static bool pressure_jumped(flight_logic_t *fl, float pressure, uint64_t now)
{
    bool jump = in_flight(fl) && fl->v < CLAMP_SPEED && fl->good_pressure > 0.0f &&
                now - fl->baro_ok_us < SENSOR_TIMEOUT_US && fabsf(pressure - fl->good_pressure) > JUMP_PRESSURE;
    fl->n_jump = jump ? fl->n_jump + 1 : 0;
    if (jump && fl->n_jump <= JUMP_SAMPLES)
    {
        return true;
    }
    fl->n_jump        = 0;
    fl->good_pressure = pressure;
    return false;
}

bool flight_logic_step(flight_logic_t *fl, const flight_sample_t *s)
{
    float dt = fl->started ? clampf(seconds_since(s->time_us, fl->last_us), 0.0f, MAX_STEP_S) : STEP_S;
    if (!fl->started)
    {
        fl->accel_ok_us = fl->baro_ok_us = s->time_us;
        fl->started                      = true;
    }
    fl->last_us    = s->time_us;
    const int axis = fl->config.long_axis;
    bool accel_now = s->accel_valid && isfinite(s->accel[0] + s->accel[1] + s->accel[2]);
    bool gyro_now  = s->gyro_valid && isfinite(s->gyro[0] + s->gyro[1] + s->gyro[2]);
    bool baro_now  = s->baro_valid && s->pressure > 1000.0f && s->pressure < 120000.0f;

    if (baro_now)
    { // FL-11: a sensor that keeps repeating one value has failed
        fl->same_pressure = s->pressure == fl->last_pressure ? fl->same_pressure + 1 : 0;
        fl->last_pressure = s->pressure;
        if (baro_stuck(fl) || pressure_jumped(fl, s->pressure, s->time_us))
        {
            baro_now = false;
        }
        else
        {
            fl->baro_ok_us = s->time_us;
        }
    }
    if (accel_now && gyro_now)
    {
        update_imu_stuck(fl, s);
    }
    bool frozen = fl->config.imu_stuck_samples > 0 && fl->same_imu >= fl->config.imu_stuck_samples;
    if (frozen)
    {
        accel_now = gyro_now = false;
    }
    if (accel_now)
    {
        fl->accel_ok_us = s->time_us;
    }
    bool baro_ok = flight_logic_baro_ok(fl) && fl->ground_pressure > 0.0f;
    bool accel_ok =
      !frozen && s->time_us - fl->accel_ok_us < SENSOR_TIMEOUT_US && fl->attitude_ok && !fl->accel_unusable;

    if (fl->state == FLIGHT_STATE_ARMED && s->time_us - fl->baro_ok_us >= PAD_BARO_FAILED_US)
    { // Without a barometer the height drifts, and a knock could then look like a flight
        reset_estimate(fl);
        return go(fl, FLIGHT_STATE_PRELAUNCH, FLIGHT_REASON_SENSOR_FAILED);
    }
    if (fl->state <= FLIGHT_STATE_ARMED)
    {
        flight_sample_t checked = *s;
        checked.accel_valid     = accel_now;
        checked.gyro_valid      = gyro_now;
        checked.baro_valid      = baro_now;
        update_pad_reference(fl, &checked);
    }
    else if (in_flight(fl))
    { // Until the landing, for the log. No decision uses it after the highest point: from there a is 0 below
        if (gyro_now)
        {
            rotate_up(fl, s->gyro, dt);
        }
        else
        {
            fl->tilt_ok = false;
        }
    }
    if (fl->state == FLIGHT_STATE_LANDED || fl->ground_pressure <= 0.0f)
    {
        return false;
    }

    // Vertical acceleration. On the pad all axes count, so a tilted rocket at rest reads zero. In flight only the
    // long axis counts: drag and thrust act along it, and side loads are mostly vibration.
    float noise = ACCEL_NOISE_NONE;
    if (!accel_ok)
    {
        fl->axial = fl->vertical = 0.0f;
        fl->inertial_ok          = false;
    }
    else if (accel_now)
    {
        float axial = fl->config.up_sign * s->accel[axis] * fl->accel_scale;
        if (in_flight(fl))
        {
            fl->vertical = axial * (fl->config.up_sign * fl->up[axis]) - G - fl->bias;
        }
        else
        {
            float sum    = s->accel[0] * fl->up[0] + s->accel[1] * fl->up[1] + s->accel[2] * fl->up[2];
            fl->vertical = sum * fl->accel_scale - G - fl->bias;
        }
        // Only under thrust: an ejection shock must not cancel the checks
        fl->saturated |= s->accel_saturated && in_flight(fl) && !fl->burnout;
        if (fl->state == FLIGHT_STATE_ARMED)
        { // Kept while the push goes on, in either direction (the board may be reversed), so it counts when this
            // becomes a launch. A knock is forgotten after 50 ms
            bool push             = s->accel_saturated || fabsf(fl->vertical) > fl->config.launch_accel_g * G;
            fl->n_pad_unsaturated = push ? 0 : fl->n_pad_unsaturated + 1;
            fl->pad_saturated     = s->accel_saturated || (fl->pad_saturated && fl->n_pad_unsaturated < LAUNCH_SAMPLES);
        }
        fl->axial = axial;
        if (fl->state == FLIGHT_STATE_ARMED || fl->state == FLIGHT_STATE_LAUNCH)
        {
            update_thrust(fl, axial - G, dt);
        }
    } // A short gap keeps the last value, so one missed reading changes nothing
    if (accel_ok && (fl->state == FLIGHT_STATE_ARMED || fl->state == FLIGHT_STATE_LAUNCH))
    {
        update_push(fl, fl->axial - G, dt);
    }
    float a = fl->vertical;
    if (accel_ok)
    {
        noise = (fl->saturated || fl->pad_saturated) && !fl->burnout ? ACCEL_NOISE_SATURATED : ACCEL_NOISE;
    }
    if (fl->state >= FLIGHT_STATE_DESCENT)
    { // Swinging under a parachute (DROGUE and MAIN too): the barometer only
        a     = 0.0f;
        noise = ACCEL_NOISE_NONE;
    }
    predict(fl, a, noise, dt);
    if (in_flight(fl))
    {
        fl->vi += a * dt;
    }
    if (baro_now)
    {
        float height = flight_logic_altitude(s->pressure, fl->ground_pressure);
        correct(fl, height);
        update_baro_velocity(fl, height);
    }
    if (in_flight(fl) && fl->state < FLIGHT_STATE_DESCENT)
    {
        fl->max_height   = fmaxf(fl->max_height, fl->h);
        fl->max_velocity = fmaxf(fl->max_velocity, fl->v);
    }

    float flight_s = seconds_since(s->time_us, fl->launch_us);
    switch (fl->state)
    {
    case FLIGHT_STATE_ARMED:
        return step_armed(fl, a, accel_now && accel_ok, baro_ok, s->time_us);

    case FLIGHT_STATE_LAUNCH:
        if (update_burnout(fl, fl->axial - G, accel_ok, flight_s))
        {
            return true;
        }
        // B35 (David, 2026-12-25): wind or a door can look like 20 m of height. While the accelerometer works it must
        // have felt the launch as well, or a free action or the drogue could fire on the pad
        fl->push_seen |= fl->push_speed > PUSH_SPEED;
        fl->thrust_seen |= fl->n_thrust >= THRUST_SAMPLES || fl->thrust_speed > THRUST_SPEED;
        fl->n_confirm = fl->h > CONFIRM_HEIGHT && (fl->push_seen || !accel_ok) &&
                            (baro_ok ? fl->baro_height > CONFIRM_HEIGHT / 2 : fl->thrust_seen)
                          ? fl->n_confirm + 1
                          : 0;
        if (fl->n_confirm >= CONFIRM_SAMPLES)
        {
            return go(fl, FLIGHT_STATE_ASCENT, FLIGHT_REASON_HEIGHT);
        }
        if (flight_s > CONFIRM_TIMEOUT)
        {
            reset_estimate(fl);
            return go(fl, FLIGHT_STATE_ARMED, FLIGHT_REASON_FALSE_LAUNCH);
        }
        return false;

    case FLIGHT_STATE_ASCENT:
    {
        if (update_burnout(fl, fl->axial - G, accel_ok, flight_s))
        {
            return true;
        }
        flight_reason_t reason = fl->burnout ? find_apogee(fl, accel_ok, baro_ok, flight_s) : FLIGHT_REASON_NONE;
        if (reason != FLIGHT_REASON_NONE)
        {
            return go(fl, fl->dual ? FLIGHT_STATE_DROGUE : FLIGHT_STATE_DESCENT, reason);
        }
        if (height_is_steady(fl, baro_ok) || flight_s > LAND_TIMEOUT)
        { // Apogee was missed. Never report DESCENT here: V3 would fire on the ground
            return go(
              fl, FLIGHT_STATE_LANDED, flight_s > LAND_TIMEOUT ? FLIGHT_REASON_TIME_LIMIT : FLIGHT_REASON_STILL);
        }
        return false;
    }

    case FLIGHT_STATE_DESCENT:
    case FLIGHT_STATE_DROGUE:
    case FLIGHT_STATE_MAIN:
        if (height_is_steady(fl, baro_ok))
        {
            return go(fl, FLIGHT_STATE_LANDED, FLIGHT_REASON_STILL);
        }
        if (flight_s > LAND_TIMEOUT)
        {
            return go(fl, FLIGHT_STATE_LANDED, FLIGHT_REASON_TIME_LIMIT);
        }
        return false;

    default:
        return false;
    }
}

bool flight_logic_resume(flight_logic_t *fl, uint64_t now_us, float outage_s)
{
    if (!in_flight(fl) || !(outage_s >= 0.0f) || outage_s > LAND_TIMEOUT)
    {
        return false;
    }
    // The clock restarted, so shift every stored time. Unsigned wrap-around is intended: only differences are used
    uint64_t flown_us = fl->last_us - fl->launch_us + (uint64_t)(outage_s * 1e6f);
    fl->launch_us     = now_us - flown_us;
    fl->last_us = fl->accel_ok_us = fl->baro_ok_us = now_us;
    fl->baro_count = fl->baro_index = 0;
    fl->baro_velocity               = 0.0f;
    fl->same_pressure = fl->same_imu = fl->n_jump = fl->n_up = 0;
    fl->good_pressure                                        = 0.0f;
    fl->resume_us                                            = now_us;
    fl->n_down = fl->n_baro_down = fl->n_wait = fl->n_burnout = fl->n_relight = fl->n_confirm = 0;
    fl->land_count = fl->land_n = 0;
    fl->land_sum                = 0.0f;
    // Attitude and inertial speed are unknown after the gap: let the barometer take over quickly
    fl->tilt_ok = fl->inertial_ok = false;
    fl->p[0][0] += 1e4f;
    fl->p[1][1] += 1e4f;
    emit(fl, FLIGHT_EVENT_STATE, fl->state, FLIGHT_REASON_RESTART);
    return true;
}
