#pragma once
//
// tel_logic.h — the V6 telemetry frame (FSD 13.2).
//
// Pure: no RTOS, no hardware, no configuration access, so it builds on the device
// and on the PC alike (tests/host/test_telemetry.py compiles tel_logic.c with gcc).
// The frame is small and fixed, little-endian, one frame per ESP-NOW send:
//
//   magic+version | seq u16 | tBoot u32 ms | staat u8 | vlaggen u8 | batterij u16 mV
//   | hoogte i16 dm | vz i16 dm/s | versnelling u16 dm/s² | helling u8 deg
//   | kanalen u8 | gebeurtenissen u16 | CRC u16
//
// The CRC covers every byte before it (payload + magic), little-endian, so the dongle
// and the ground station throw away a broken frame without looking further (TEL-08).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    // Version 2 (TEL-22): the same fields, and the orientation in front of the CRC
#define TEL_FRAME_VERSION 2

    // magic + version byte: version in the low 5 bits, fixed 0xA0 marker on top, so
    // version 2 gives 0xA2. A frame that does not start with this byte is not ours.
    uint8_t tel_magic_version_byte(void);

    // vlaggen bits (bits 0..6 used, 7 reserved for later)
#define TEL_FLAG_ARMED          0x01u
#define TEL_FLAG_USB_POWER      0x02u
#define TEL_FLAG_CHARGING       0x04u
#define TEL_FLAG_SENSOR_FAULT   0x08u
#define TEL_FLAG_STORAGE_FAULT  0x10u
#define TEL_FLAG_CONFIG_WARNING 0x20u
#define TEL_FLAG_ATTITUDE       0x40u // the orientation in this frame is known; without it, turn is zero

    // kanalen bits: P0..P3 fired in bits 0..3, S0/S1 moved in bits 4..5, 6..7 reserved
#define TEL_CH_P0_FIRED 0x01u
#define TEL_CH_P1_FIRED 0x02u
#define TEL_CH_P2_FIRED 0x04u
#define TEL_CH_P3_FIRED 0x08u
#define TEL_CH_S0_MOVED 0x10u
#define TEL_CH_S1_MOVED 0x20u

    // gebeurtenissen bits: the flight events of the frame (FSD 13.2 table)
#define TEL_EVENT_LAUNCH      0x0001u
#define TEL_EVENT_APOGEE      0x0002u
#define TEL_EVENT_DROGUE      0x0004u
#define TEL_EVENT_MAIN        0x0008u
#define TEL_EVENT_LANDED      0x0010u
#define TEL_EVENT_FALSE_START 0x0020u
#define TEL_EVENT_DISARMED    0x0040u
#define TEL_EVENT_BACKUP      0x0080u

    // The flight states as they go over the air, the same numbers as flight_state_t (checked in bean_telemetry.c)
    enum
    {
        TEL_STATE_PRELAUNCH,
        TEL_STATE_ARMED,
        TEL_STATE_LAUNCH,
        TEL_STATE_ASCENT,
        TEL_STATE_DESCENT,
        TEL_STATE_DROGUE,
        TEL_STATE_MAIN,
        TEL_STATE_LANDED
    };

    // What the events of one frame follow from
    typedef struct
    {
        int previous; // state of the previous tick, -1 at the first one
        int state;
        uint8_t fired; // bit n: pyro channel n really fired
        uint8_t drogue, main, backup; // bit n: pyro channel n has this function
    } tel_moment_t;

    // The TEL_EVENT_* bits of this moment. A parachute event means that a channel fired for it, never only that the
    // flight got that far: after a landing without a pulse the charge is still live
    uint16_t tel_events(const tel_moment_t *m);

    // B47: the next sound of the buzzer for bits 8 to 15 of the events: its number (4 bits) and its start in steps of 0.25 s
    // (4 bits, so it repeats every 4 s). 0 when nothing starts between 1 s ago and 2.75 s from now
    uint16_t tel_sound(uint8_t id, uint32_t at_ms, uint32_t now_ms);

    // One frame as the encoder takes it. Every field maps 1:1 onto the FSD 13.2 table;
    // the wrapper fills it from the flight status, the battery and the act layers.
    typedef struct
    {
        uint16_t seq; // packet number, wraps; the ground station sees loss from it
        uint32_t tboot_ms; // milliseconds since boot: the flight-time base
        uint8_t state; // flight state, same enum as the flight log (0..LANDED)
        uint8_t flags; // TEL_FLAG_* bits
        uint16_t batt_mv; // battery in mV, same source as the log (6.2 smoothed)
        int16_t height_dm; // decimetres above the launch point
        int16_t vz_dm_s; // vertical speed in dm/s
        uint16_t accel_dm_s2; // magnitude of the acceleration in dm/s²
        uint8_t tilt_deg; // degrees from vertical
        uint8_t channels; // TEL_CH_* bits
        uint16_t events; // TEL_EVENT_* bits and tel_sound()
        int16_t turn[3]; // orientation of the rocket, from tel_pack_turn()
    } tel_frame_t;

    // x, y and z of the orientation (rocket to world, w x y z) in steps of 1/32767. q and -q are the same turn, so the
    // sign is chosen with w >= 0 and the receiver calculates w = sqrt(1 - x2 - y2 - z2)
    void tel_pack_turn(const float q[4], int16_t turn[3]);

    // Frame length in bytes: magic+version, twelve fields, CRC. Fixed, so the dongle
    // and the ground station can check the length before the CRC.
#define TEL_FRAME_LEN    29
#define TEL_FRAME_LEN_V1 23 // up to firmware 696d8d8, without the orientation. The dongle still passes these on

    // CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final xor)
    // over len bytes. Same function on device, dongle and ground station.
    uint16_t tel_crc16(const uint8_t *data, size_t len);

    // Build one frame into out (TEL_FRAME_LEN bytes, little-endian fields, CRC at the
    // end over everything before it). Returns TEL_FRAME_LEN. The encoder never fails:
    // every input is taken as-is, the CRC makes a broken frame recognisable.
    size_t tel_build_frame(const tel_frame_t *in, uint8_t out[TEL_FRAME_LEN]);

    // True when the bytes form a complete, well-formed frame of version 1 or 2 with a matching CRC.
    // The ground station uses this to throw away noise from the serial port.
    bool tel_frame_valid(const uint8_t *bytes, size_t len);

    // Parse "aa:bb:cc:dd:ee:ff" (hex, either case) into six bytes. Only a unicast
    // address is accepted (B29): the multicast bit of the first octet rules out
    // multicast and broadcast, which ESP-NOW cannot encrypt, and the all-zero address
    // is not a destination. Returns true and fills out on success, false on any other
    // text. The same rules as the telemetry.dongle_mac config validation.
    bool tel_mac_parse(const char *text, uint8_t out[6]);

#ifdef __cplusplus
}
#endif