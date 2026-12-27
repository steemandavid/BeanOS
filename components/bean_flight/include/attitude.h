#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    // The full orientation of the rocket, only for the ground station (TEL-22). Pure, without ESP-IDF, so the PC tests
    // run the same code. The flight logic has its own attitude (fl.up) and never uses this one.
    //
    // World: z up. There is no compass, so the direction around z has no meaning by itself: it is only steady.
    // On the ground gravity corrects the tilt. In flight only the gyro counts: the accelerometer then measures thrust,
    // drag and the parachute, not what is up. So the error grows during the flight.
    typedef struct
    {
        float q[4]; // sensor to world, w x y z
        bool known;
        bool started;
        uint64_t last_us; // of the last gyro sample
        float gyro_limit; // rad/s, from here the gyro is at its limit
    } attitude_t;

    void attitude_init(attitude_t *at, float gyro_limit);

    // One sample. accel (m/s2) or gyro (rad/s) NULL: no value this time. bias: the offset of the gyro. on_ground: gravity
    // may correct. A hole in the samples or a gyro at its limit makes the orientation unknown until the next time on the
    // ground: better nothing than something wrong
    void attitude_step(attitude_t *at,
                       uint64_t now_us,
                       const float *accel,
                       const float *gyro,
                       const float bias[3],
                       bool on_ground);

    // The turn is not known any more, because the gyro was at its limit. Call it before attitude_step()
    void attitude_lost(attitude_t *at);

    // The orientation of the rocket instead of the sensor: its z axis is the nose, its x axis is the sensor axis after
    // long_axis. sign: -1 when the long axis of the sensor points to the tail (FL-15). false: not known
    bool attitude_rocket(const attitude_t *at, int long_axis, float sign, float q[4]);

    // Degrees from vertical of an orientation from attitude_rocket()
    float attitude_tilt_deg(const float q[4]);

#ifdef __cplusplus
}
#endif
