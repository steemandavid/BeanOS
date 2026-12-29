#pragma once
// Binary flight log: record format, ring buffer and CSV conversion (FSD 5.4). No hardware or RTOS dependency.
// All numbers are little endian. Every record ends with a CRC-8 over the bytes before it, so a reader can skip
// damaged parts. tools/flightlog.py reads the same format and must give the same CSV (LOG-11).
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "flight_logic.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define FLOG_VERSION     1
#define FLOG_HEADER_SIZE 80
#define FLOG_MAX_RECORD  64
#define FLOG_TEXT_PART   56 // bytes of the settings in one record
#define FLOG_TICK_US     100 // time step in the records
#define FLOG_SATURATED   32100 // raw value that counts as "at the limit" (98 % of the range)

    typedef enum
    {
        FLOG_IMU      = 'I', // 18: time4 accel3x2 gyro3x2
        FLOG_BARO     = 'B', // 12: time4 pressure4 (0.01 Pa) temperature2 (0.01 C)
        FLOG_ESTIMATE = 'E', // 19: time4 height4 (cm) velocity2 inertial2 baro2 (0.1 m/s) tilt2 (0.1 deg) state1
        FLOG_EVENT =
          'V', // 25: time4 type1 from1 to1 reason1 height4 velocity2 inertial2 baro2 tilt2 timer2 (0.1 s) flags1
        FLOG_BATTERY = 'P', // 8: time4 millivolt2
        FLOG_DROPPED = 'D', // 10: time4 total4, records lost so far
        FLOG_SETTINGS =
          'C', // 64: time4 part1 parts1 text56. The settings of this flight as JSON, without secrets, after the header
    } flog_type_t;

    typedef struct
    {
        char firmware[32];
        uint8_t device_id[6];
        int8_t mounting; // long axis + 1, negative when that axis points down
        uint8_t flags; // 1 = continued after a restart, 2 = slow logging only
        float accel_lsb; // m/s2 per step
        float gyro_lsb; // rad/s per step
        float ground_pressure;
        uint32_t launch_time; // ticks
        uint16_t fast_hz, slow_hz;
        float launch_accel_g;
    } flog_header_t;

    void flog_encode_header(const flog_header_t *header, uint8_t out[FLOG_HEADER_SIZE]);
    bool flog_decode_header(const uint8_t in[FLOG_HEADER_SIZE], flog_header_t *header);

    size_t flog_record_size(uint8_t type); // 0 for an unknown type
    size_t flog_imu(uint8_t *out, uint32_t time, const int16_t accel[3], const int16_t gyro[3]);
    size_t flog_baro(uint8_t *out, uint32_t time, float pressure, float temperature);
    size_t flog_estimate(uint8_t *out, uint32_t time, const flight_logic_t *fl);
    size_t flog_event(uint8_t *out, uint32_t time, const flight_event_t *event);
    size_t flog_battery(uint8_t *out, uint32_t time, int millivolt);
    size_t flog_dropped(uint8_t *out, uint32_t time, uint32_t total);
    // Part number part of the settings. 0 = no such part. The rest of the last part is zero
    size_t flog_settings(uint8_t *out, uint32_t time, const char *text, size_t part);

    // Ring buffer of whole records. The caller provides locking.
    typedef struct
    {
        uint8_t *data;
        size_t size, head, used;
        uint32_t dropped;
        uint32_t session; // changes on every reset, so a late reader cannot take records of the next flight
    } flog_ring_t;

    void flog_ring_init(flog_ring_t *ring, uint8_t *data, size_t size);
    void flog_ring_reset(flog_ring_t *ring);
    // overwrite = true removes the oldest records to make room. Otherwise a record that does not fit is dropped.
    bool flog_ring_put(flog_ring_t *ring, const uint8_t *record, size_t length, bool overwrite);
    void flog_ring_trim(flog_ring_t *ring, uint32_t oldest_time);
    // After the first get, use only overwrite = false until the next reset: the start may lie inside a record
    size_t flog_ring_get(flog_ring_t *ring, uint32_t session, uint8_t *out, size_t max);

    // Splits a file into records, fed in parts of any size
    typedef struct
    {
        void (*record)(const uint8_t *record, void *arg);
        void *arg;
        flog_header_t header;
        uint8_t pending[FLOG_HEADER_SIZE];
        size_t pending_n;
        bool have_header;
        uint32_t bad_bytes;
    } flog_reader_t;

    bool flog_reader_feed(flog_reader_t *reader, const uint8_t *data, size_t length); // false = not a log

    // Values of one flight (WEB-03). tools/flightlog.py gives the same
    typedef struct
    {
        float max_height; // m, up to the detected apogee, so without the pressure pulse of the ejection
        float apogee_s; // after launch
        float max_accel; // m/s2 while the motor burns, length of the measured vector, so 9.8 at rest
        bool accel_limited; // the sensor was at its limit: the real value is higher
        bool landed; // the next two are valid
        float duration_s; // launch to touchdown
        float landing_speed; // m/s, over the last 4 s before touchdown. At the touchdown itself when the fall is short
    } flog_summary_t;

    typedef struct
    {
        flog_reader_t reader;
        flog_summary_t result;
        uint8_t state;
        bool thrust;
        float accel2;
        float *heights; // barometer, means of 0.25 s since launch, NAN = no data
        size_t size, count, apogee;
        double sum;
        int n;
    } flog_summarizer_t;

    // heights: work memory. 4 values per second of flight, the rest of a longer flight is not used for the landing
    void flog_summary_init(flog_summarizer_t *s, float *heights, size_t size);
    bool flog_summary_feed(flog_summarizer_t *s, const uint8_t *data, size_t length); // false = not a log
    bool flog_summary_finish(flog_summarizer_t *s, flog_summary_t *result); // false = no launch in this file

    // The highest N of all "flight_N" in a text, at least highest. For the names of files and for events.txt
    int flog_highest_number(const char *text, int highest);

    // Streaming conversion to CSV, one line per IMU record
    typedef bool (*flog_write_t)(const char *text, size_t length, void *arg);
    typedef struct
    {
        flog_write_t write;
        void *arg;
        flog_reader_t reader;
        bool failed;
        bool have_baro, have_battery;
        double pressure, temperature, height;
        int millivolt;
        uint8_t state;
        char out[1024];
        size_t out_n;
    } flog_csv_t;

    void flog_csv_init(flog_csv_t *csv, flog_write_t write, void *arg);
    bool flog_csv_feed(flog_csv_t *csv, const uint8_t *data, size_t length); // false = not a log, or write failed
    bool flog_csv_finish(flog_csv_t *csv);

#ifdef __cplusplus
}
#endif
