#pragma once
// Flight logic without any hardware or RTOS dependency (FL-14). The same code runs on the device and in the
// PC tests in tests/host. Feed it one averaged sample every 10 ms. Units: m, s, m/s2, rad/s, Pa.
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define FLIGHT_BARO_WINDOW   50 // samples used for the barometric climb rate (0.5 s)
#define FLIGHT_GROUND_BLOCKS 5 // 1 s blocks kept out of the ground level (FL-01)
#define FLIGHT_LAND_BLOCKS   11 // 1 s means that span 10 s (FL-10)

    typedef enum
    {
        FLIGHT_STATE_PRELAUNCH = 0,
        FLIGHT_STATE_ARMED,
        FLIGHT_STATE_LAUNCH, // fast logging, flight not confirmed yet
        FLIGHT_STATE_ASCENT,
        FLIGHT_STATE_DESCENT, // V3 single parachute
        FLIGHT_STATE_DROGUE, // V4 dual: drogue open, waiting for the main
        FLIGHT_STATE_MAIN, // V4 dual: main open
        FLIGHT_STATE_LANDED,
        FLIGHT_STATE_COUNT
    } flight_state_t;

    typedef enum
    {
        FLIGHT_REASON_NONE = 0,
        FLIGHT_REASON_USER,
        FLIGHT_REASON_ACCEL, // launch on acceleration and speed
        FLIGHT_REASON_HEIGHT, // launch or confirmation on height
        FLIGHT_REASON_FALSE_LAUNCH, // not confirmed in time
        FLIGHT_REASON_DECELERATION, // burnout measured
        FLIGHT_REASON_TIME_LIMIT, // burnout or landing on the latest allowed time
        FLIGHT_REASON_RELIGHT, // new thrust after burnout
        FLIGHT_REASON_VELOCITY, // apogee: speed estimate, confirmed by the barometer
        FLIGHT_REASON_VELOCITY_UNCONFIRMED, // apogee: barometer did not confirm within 2 s
        FLIGHT_REASON_BARO_DESCENT, // apogee: barometer clearly descending
        FLIGHT_REASON_BACKUP_TIMER, // apogee: timer computed at burnout
        FLIGHT_REASON_STILL, // landing: height no longer changes
        FLIGHT_REASON_RESTART, // resumed after an unexpected reset
        // The numbers are stored in the logs: only add at the end, and also to tools/flightlog.py
        FLIGHT_REASON_FAST_DESCENT, // main: falling too fast under the drogue (FL-17)
        FLIGHT_REASON_SENSOR_FAILED, // the barometer failed: disarmed on the pad, or the main fired under the drogue
        FLIGHT_REASON_COUNT
    } flight_reason_t;

    typedef enum
    {
        FLIGHT_EVENT_NONE = 0,
        FLIGHT_EVENT_STATE, // state changed
        FLIGHT_EVENT_BURNOUT,
        FLIGHT_EVENT_RELIGHT,
        // Only in the log: what became of a pyro request. from = channel, to = its function (act_fn_t),
        // reason = pyro_reason_t
        FLIGHT_EVENT_PYRO,
    } flight_event_type_t;

    // Everything needed to check a decision afterwards (FL-20)
    typedef struct
    {
        flight_event_type_t type;
        flight_state_t from;
        flight_state_t to;
        flight_reason_t reason;
        uint64_t time_us;
        float height;
        float velocity; // Kalman estimate
        float inertial_velocity; // IMU only
        float baro_velocity; // barometer only, over 0.5 s
        float tilt_deg;
        float backup_timer_s; // time from launch to the backup timer, 0 = none
        bool saturated;
        bool thrust_mismatch; // thrust did not point along the mounting direction (FL-15)
    } flight_event_t;

    typedef struct
    {
        int long_axis; // sensor axis along the rocket: 0 = x, 1 = y, 2 = z
        float
          up_sign; // 1 when that axis points to the nose, -1 when it points to the tail. Fixed, never measured (FL-15)
        float launch_accel_g; // net, default 2
        int baro_stuck_samples; // identical readings before the barometer counts as failed, 0 = off
        int imu_stuck_samples; // the same for all six IMU values together, 0 = off
    } flight_config_t;

    typedef struct
    {
        uint64_t time_us;
        float accel[3];
        float gyro[3];
        float pressure;
        bool accel_valid;
        bool accel_saturated; // any raw sample of the long axis at the sensor limit
        bool gyro_valid;
        bool baro_valid;
    } flight_sample_t;

    typedef struct
    {
        flight_config_t config;
        flight_state_t state;
        bool dual; // V4: two parachutes. Set by the caller before the flight (V3 leaves it false)
        uint64_t last_us, launch_us, burnout_us, accel_ok_us, baro_ok_us;
        bool started;

        // Pad reference
        float block_accel[3], block_accel2, block_gyro[3], block_pressure;
        int block_n, block_accel_n, block_gyro_n, block_baro_n;
        float pending_up[3], pending_scale, pending_gyro[3];
        bool pending_still, pending_gyro_ok;
        float ground_queue[FLIGHT_GROUND_BLOCKS];
        int ground_queued, ground_updates;
        float ground_pressure;
        float up[3], accel_scale, gyro_bias[3];
        bool attitude_ok; // pad attitude known
        bool tilt_ok; // attitude tracked without gaps since launch

        // Estimate
        float h, v, bias, vi;
        float axial, vertical; // last acceleration along the rocket and vertical
        float p[3][3];
        float baro_window[FLIGHT_BARO_WINDOW];
        int baro_count, baro_index;
        float baro_velocity, baro_height;
        float last_pressure;
        int same_pressure;
        float good_pressure; // last pressure that was used, 0 = none
        int n_jump; // readings skipped in a row after a sudden jump
        float last_imu[6];
        int same_imu;
        float max_height, max_velocity;

        // Decisions
        int n_launch_accel, n_launch_height, n_confirm, n_burnout, n_relight, n_down, n_baro_down, n_wait, n_reverse;
        int n_up, n_pad_unsaturated, n_thrust;
        float thrust_speed; // speed gained during n_thrust
        bool thrust_seen; // pushed longer or harder than any knock
        float push_speed; // speed gained by any push along the rocket, drains away at rest
        bool push_seen; // B35: the accelerometer saw this launch too
        bool pad_saturated; // saturation that may belong to a launch being detected
        uint64_t reverse_us, resume_us;
        bool saturated, burnout, accel_unusable, inertial_ok;
        float backup_timer_s;
        float land_blocks[FLIGHT_LAND_BLOCKS];
        float land_sum;
        int land_n, land_count;

        flight_event_t event;
    } flight_logic_t;

    flight_config_t flight_logic_default_config(void);
    void flight_logic_init(flight_logic_t *fl, const flight_config_t *config);

    // Both return false when the current state does not allow the change
    bool flight_logic_arm(flight_logic_t *fl);
    bool flight_logic_disarm(flight_logic_t *fl);

    // Returns true when fl->event holds a new event
    bool flight_logic_step(flight_logic_t *fl, const flight_sample_t *sample);

    // False when the barometer is stuck, out of range, timed out, or never gave a reading
    bool flight_logic_baro_ok(const flight_logic_t *fl);

    // V4: the main parachute fired. Only from DROGUE. False otherwise, and only once. The reason goes to the log:
    // FLIGHT_REASON_HEIGHT (FL-08) or FLIGHT_REASON_FAST_DESCENT (FL-17)
    bool flight_logic_enter_main(flight_logic_t *fl, flight_reason_t reason);

    // Continue after an unexpected reset with a stored copy of flight_logic_t (FL-12). now_us is the new clock,
    // outage_s the estimated time without data. Returns false when the stored state was not in flight.
    bool flight_logic_resume(flight_logic_t *fl, uint64_t now_us, float outage_s);

    float flight_logic_tilt_deg(const flight_logic_t *fl);
    // Degrees from vertical at rest, from one acceleration: 0 = nose up, 180 = nose down
    float flight_logic_pad_tilt_deg(const flight_logic_t *fl, const float accel[3]);
    float flight_logic_altitude(float pressure, float ground_pressure);
    const char *flight_logic_state_name(flight_state_t state);
    const char *flight_logic_reason_name(flight_reason_t reason);

#ifdef __cplusplus
}
#endif
