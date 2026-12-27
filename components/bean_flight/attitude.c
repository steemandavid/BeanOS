// attitude.c — the orientation of the rocket for the ground station (TEL-22), see attitude.h
#include "attitude.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define G              9.80665f
#define GRAVITY_RANGE  1.5f // m/s2 around 1 g: the accelerometer then shows what is up
#define CORRECTION_S   0.5f // time in which gravity takes over from the gyro on the ground
#define LONGEST_HOLE_S 0.1f
#define RAD_TO_DEG     57.29577951f

// a = b * c
static void multiply(float a[4], const float b[4], const float c[4])
{
    float r[4] = { b[0] * c[0] - b[1] * c[1] - b[2] * c[2] - b[3] * c[3],
                   b[0] * c[1] + b[1] * c[0] + b[2] * c[3] - b[3] * c[2],
                   b[0] * c[2] - b[1] * c[3] + b[2] * c[0] + b[3] * c[1],
                   b[0] * c[3] + b[1] * c[2] - b[2] * c[1] + b[3] * c[0] };
    memcpy(a, r, sizeof(r));
}

// Direction v of the sensor (or the rocket) in the world
static void to_world(float out[3], const float q[4], const float v[3])
{
    const float inverse[4] = { q[0], -q[1], -q[2], -q[3] }, p[4] = { 0.0f, v[0], v[1], v[2] };
    float r[4];
    multiply(r, q, p);
    multiply(r, r, inverse);
    memcpy(out, r + 1, 3 * sizeof(float));
}

// The turn around an axis of any length, over angle rad
static void turn(float q[4], const float axis[3], float angle)
{
    float length = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    float s      = length > 1e-9f ? sinf(angle / 2.0f) / length : 0.0f;
    q[0]         = length > 1e-9f ? cosf(angle / 2.0f) : 1.0f;
    for (int i = 0; i < 3; i++)
    {
        q[i + 1] = axis[i] * s;
    }
}

static void normalize(float q[4])
{
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; i++)
    {
        q[i] /= n;
    }
}

// Turns the orientation so that what gravity shows goes a part (0 to 1) of the way to straight up
static void level(float q[4], const float accel[3], float norm, float part)
{
    const float unit[3] = { accel[0] / norm, accel[1] / norm, accel[2] / norm };
    float up[3], correction[4];
    to_world(up, q, unit);
    float c             = fmaxf(-1.0f, fminf(1.0f, up[2]));
    const float axis[3] = { c < -0.9999f ? 1.0f : up[1], c < -0.9999f ? 0.0f : -up[0], 0.0f };
    turn(correction, axis, acosf(c) * part);
    multiply(q, correction, q);
    normalize(q);
}

void attitude_init(attitude_t *at, float gyro_limit)
{
    memset(at, 0, sizeof(*at));
    at->q[0]       = 1.0f;
    at->gyro_limit = gyro_limit;
}

void attitude_lost(attitude_t *at)
{
    at->known = false;
}

static bool usable(const float *v)
{
    return v != NULL && isfinite(v[0] + v[1] + v[2]);
}

void attitude_step(attitude_t *at,
                   uint64_t now_us,
                   const float *accel,
                   const float *gyro,
                   const float bias[3],
                   bool on_ground)
{
    float dt = at->started ? (float)((double)(int64_t)(now_us - at->last_us) / 1e6) : 0.0f;
    if (dt < 0.0f || dt > LONGEST_HOLE_S)
    {
        at->known   = false;
        at->started = false;
        dt          = 0.0f;
    }
    if (usable(gyro))
    {
        float w[3], speed2 = 0.0f;
        for (int i = 0; i < 3; i++)
        {
            at->known &= fabsf(gyro[i]) < at->gyro_limit;
            w[i] = gyro[i] - bias[i];
            speed2 += w[i] * w[i];
        }
        float step[4];
        turn(step, w, sqrtf(speed2) * dt);
        multiply(at->q, at->q, step);
        normalize(at->q);
        at->last_us = now_us;
        at->started = true;
    }
    if (on_ground && usable(accel))
    {
        float norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
        if (fabsf(norm - G) < GRAVITY_RANGE)
        {
            level(at->q, accel, norm, at->known ? fminf(1.0f, dt / CORRECTION_S) : 1.0f);
            at->known = at->started;
        }
    }
    if (!isfinite(at->q[0] + at->q[1] + at->q[2] + at->q[3]))
    {
        attitude_init(at, at->gyro_limit);
    }
}

bool attitude_rocket(const attitude_t *at, int long_axis, float sign, float q[4])
{
    if (!at->known || long_axis < 0 || long_axis > 2)
    {
        return false;
    }
    // The three axes of the rocket in the axes of the sensor, as columns, and then that turn as a quaternion
    float m[3][3]             = { { 0 } };
    m[(long_axis + 1) % 3][0] = 1.0f;
    m[(long_axis + 2) % 3][1] = sign < 0.0f ? -1.0f : 1.0f;
    m[long_axis][2]           = sign < 0.0f ? -1.0f : 1.0f;
    float mount[4], best = -1.0f;
    const float squares[4] = { 1.0f + m[0][0] + m[1][1] + m[2][2],
                               1.0f + m[0][0] - m[1][1] - m[2][2],
                               1.0f - m[0][0] + m[1][1] - m[2][2],
                               1.0f - m[0][0] - m[1][1] + m[2][2] };
    int largest            = 0;
    for (int i = 0; i < 4; i++)
    {
        if (squares[i] > best)
        {
            best    = squares[i];
            largest = i;
        }
    }
    const float x = m[2][1] - m[1][2], y = m[0][2] - m[2][0], z = m[1][0] - m[0][1];
    const float xy = m[0][1] + m[1][0], xz = m[0][2] + m[2][0], yz = m[1][2] + m[2][1];
    const float rows[4][4] = { { best, x, y, z }, { x, best, xy, xz }, { y, xy, best, yz }, { z, xz, yz, best } };
    memcpy(mount, rows[largest], sizeof(mount));
    normalize(mount);
    multiply(q, at->q, mount);
    return true;
}

float attitude_tilt_deg(const float q[4])
{
    return acosf(fmaxf(-1.0f, fminf(1.0f, 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])))) * RAD_TO_DEG;
}
