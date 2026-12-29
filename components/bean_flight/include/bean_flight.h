#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "bean_context.h"
#include "esp_err.h"
#include "flight_logic.h"

// Reasons to refuse arming (ARM-03, LOG-07)
#define BEAN_FAULT_IMU     (1u << 0)
#define BEAN_FAULT_BARO    (1u << 1)
#define BEAN_FAULT_STORAGE (1u << 2)
#define BEAN_FAULT_BATTERY (1u << 3)
#define BEAN_FAULT_SPACE   (1u << 4) // less than 150 kB free
#define BEAN_FAULT_GROUND  (1u << 5) // ground level not known yet
#define BEAN_FAULT_PYRO    (1u << 6) // a pyro this flight needs cannot be armed, usually because it fired: restart
#define BEAN_FAULT_CONFIG  (1u << 7) // the settings were repaired or unreadable and not reviewed yet (CFG-03)
// Warnings
#define BEAN_WARN_SPACE     (1u << 8) // less than 1.2 MB free: the longest flights do not fit
#define BEAN_WARN_TILT      (1u << 9) // more than 20 degrees from vertical (FL-16)
#define BEAN_WARN_AUTO_PYRO (1u << 10) // auto_arm_on_boot without auto_arm_pyros: only automatic arming is refused
#define BEAN_FAULT_MASK     0xFFu

typedef struct
{
    flight_state_t state;
    float accel[3]; // m/s2
    float gyro[3]; // rad/s
    float pressure, temperature;
    float height, velocity, max_height;
    float
      tilt_deg; // from vertical, on the ground or in flight. The flight logic follows it only up to the highest point
    bool attitude_known;
    float attitude[4]; // rocket to world, w x y z, see attitude_rocket(). For the ground station only (TEL-22)
    uint32_t problems; // BEAN_FAULT_ and BEAN_WARN_ bits
    bool slow_only; // armed with too little space: slow logging only
    bool refused; // the last attempt to arm failed, or the device disarmed itself on a fault
    uint32_t free_kb;
    uint32_t longest_gap_us; // between two samples since arming
    uint32_t missed_samples; // since arming
    uint32_t dropped_records; // since arming
} bean_flight_status_t;

// Call before anything slow: true when the last reset happened in flight (FL-12)
bool bean_flight_interrupted(void);

// imu_ok and baro_ok: result of the sensor init. A missing sensor blocks arming, not the rest of the device
esp_err_t bean_flight_init(bean_context_t *ctx, bool imu_ok, bool baro_ok);
void bean_flight_load_settings(void); // after a config change; used from the next arming on

// ESP_ERR_INVALID_STATE: not possible in this state. ESP_FAIL: refused, see problems in the status
esp_err_t bean_flight_arm(const char *who);
// Also ends LANDED. A logger is then ready for the next flight; pyros that fired need a restart first
esp_err_t bean_flight_disarm(const char *who);
// Before a restart: refuses every arming, also the automatic one, until hold is false. false: already armed or in
// flight, so nothing is held and the restart must not happen
bool bean_flight_hold_arming(bool hold);

// SAF-12 (FSD 486): the 4-digit arm code the craft displays for a ground arm of the pyros.
// Request shows a fresh code (valid_ms = its 60 s window); Ok checks an entered code against it.
// Ok uses the code up, also when the arm fails afterwards: check everything else first. 5 wrong codes make it invalid.
void bean_flight_arm_code_request(uint16_t *code, int64_t *valid_ms);
bool bean_flight_arm_code_ok(uint16_t code);

// SAF-07 (FSD 481): a web arm of the pyros needs the public AP password changed from the factory
// default. Returns true when the arm is allowed. A logger flight has no pyros, so it always passes.
bool bean_flight_web_arm_allowed(const char *ap_password);

// SAF-11 (FSD 485): web commands that mutate the craft (arm, configure, update) need a login and
// may not come from a foreign page. Origin checks the Origin header against the request's own
// Host header; true when the command may proceed (no Origin = curl/ground station = allowed).
bool bean_flight_web_origin_allowed(const char *origin, const char *host);

// Session: true when the presented token matches the stored one and the session is not expired.
bool bean_flight_web_session_valid(const char *stored, const char *presented, int64_t now_ms, int64_t expiry_ms);

// B47: the sounds of the buzzer. The numbers go over the radio (4 bits) and are in groundstation.html
typedef enum
{
    SOUND_NONE,
    SOUND_ARMED,
    SOUND_ARMED_PYRO,
    SOUND_FAULT,
    SOUND_LOW,
    SOUND_CRITICAL,
    SOUND_SAVED,
    SOUND_DISARMED,
    SOUND_LAUNCH,
    SOUND_APOGEE,
    SOUND_CHUTE,
    SOUND_HEIGHT,
    SOUND_SEARCH,
    SOUND_COUNT
} sound_id_t;

typedef struct
{
    sound_id_t id;
    uint32_t at_ms; // since the start of the device, a multiple of 250
} bean_sound_t;

bean_sound_t bean_flight_sound(void); // the next sound, or the one that plays now

void bean_flight_beep_saved(void); // a few tones going up: the settings are saved. Returns at once
void bean_flight_get_status(bean_flight_status_t *status);
bool bean_flight_in_flight(flight_state_t state); // flight confirmed and not landed
void bean_flight_problem_text(uint32_t problems, char *text, size_t size);
uint32_t bean_flight_refused_for(void); // the problems that made the last arming fail, also the tilt (FL-16)
bool bean_flight_file_active(const char *name);
