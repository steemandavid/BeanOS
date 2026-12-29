# Data formats

For software that reads the data of the SkyBean. All numbers are little endian. The HTTP and WebSocket interface is in the [Web API](../components/bean_webui/api.md).

## Files on the device

| File | Content |
|---|---|
| `flight_NNN.bin` | One flight. A number is never used twice, also not after the files are deleted |
| `flight_NNN.tmp` | A flight that is not closed yet. It gets its name at landing, or at the next start |
| `events.txt` | One line per event, with the seconds since the start of the device |
| `conf.json`, `conf.bak` | [Settings](CONFIGURATION.md), and the ones before the last save |
| `conf_help.txt` | Explanation of the settings |

## Flight file

A header of 80 bytes, then records. Each record begins with a letter and the time, and ends with a checksum, so a reader can skip damaged parts.

- **Time**: steps of 0.1 ms since the start of the device.
- **Checksum**: CRC-8, polynomial 0x31, start value 0xFF, over all bytes before it.

### Header

| Offset | Type | Content |
|---|---|---|
| 0 | 4 bytes | `SKYB` |
| 4 | u16 | Version of the format, 1 |
| 6 | u16 | Size of the header, 80 |
| 8 | 32 bytes | Firmware version, text |
| 40 | 6 bytes | Device number |
| 46 | i8 | Mounting: the long axis plus 1, negative when that axis points to the tail. Always 1 (+x to the nose) since 2026-12-28; before, the device chose the end that was up |
| 47 | u8 | Bit 0: continued after a restart. Bit 1: slow logging only |
| 48 | f32 | Acceleration per step, m/s² |
| 52 | f32 | Rotation per step, rad/s |
| 56 | f32 | Pressure on the ground, Pa |
| 60 | u32 | Time of the launch |
| 64 | u16, u16 | Fast and slow rate, Hz |
| 68 | f32 | Launch threshold, g |
| 79 | u8 | Checksum |

### Records

Every record starts with its letter (1 byte) and the time (u32) and ends with the checksum (1 byte).

| Letter | Size | Content between time and checksum |
|---|---|---|
| `I` | 18 | Motion: 3 x i16 acceleration, 3 x i16 rotation, raw steps |
| `B` | 12 | Barometer: u32 pressure in 0.01 Pa, i16 temperature in 0.01 °C |
| `E` | 19 | Estimate: i32 height in cm; i16 speed, i16 speed without barometer, i16 speed of the barometer, all in 0.1 m/s; i16 tilt in 0.1°; u8 phase |
| `V` | 25 | Event: u8 kind, u8 from, u8 to, u8 reason, then the height, three speeds and tilt as in `E`, i16 backup timer in 0.1 s, u8 flags |
| `P` | 8 | Battery: u16 in mV |
| `D` | 10 | u32 number of records lost so far |
| `C` | 64 | The settings of this flight: u8 part, u8 number of parts, 56 bytes of JSON text (zeros after the end). Without passwords, key, WiFi names and dongle address. Only in logs from 2026-12-28 on |

In `E` and `V`, the speed without barometer stops at the highest point and then repeats its last value: under a parachute it would only drift. The tilt did the same up to firmware `488724b`; now it goes on until the landing. It comes from the gyro alone in flight, so its error grows during a long descent. The height and the two other speeds go on until the landing.

An acceleration of 32100 steps or more is at the limit of the sensor.

### Event numbers

| | Numbers from 0 |
|---|---|
| Phase | `PRELAUNCH`, `ARMED`, `LAUNCH`, `ASCENT`, `DESCENT`, `DROGUE`, `MAIN`, `LANDED` |
| Kind of event | none, change of phase, burnout, new thrust, pyro request |
| Reason | none, user, accel, height, false_launch, decel, time_limit, relight, velocity, velocity_unconfirmed, baro_descent, backup_timer, still, restart, fast_descent, sensor_failed |
| Result of a pyro request | fired, not_armed, bad_config, no_recovery, not_confirmed, not_apogee, already_fired, usb, pending, busy, cancelled |

For a pyro request `from` is the channel, `to` its function (off, drogue, main, backup, free) and `reason` the result.

## CSV

The web page and `tools/flightlog.py` give the same file, with one row per motion sample. The names of the columns are Dutch:

| Column | Meaning |
|---|---|
| `tijd_s` | Time, s |
| `fase` | Phase |
| `druk_pa`, `temp_c` | Pressure, temperature |
| `hoogte_m` | Height above the ground, from the pressure |
| `ax_ms2`, `ay_ms2`, `az_ms2` | Acceleration |
| `gx_rads`, `gy_rads`, `gz_rads` | Rotation |
| `batterij_v` | Battery |
| `begrensd` | 1: a value is at the limit of the sensor |

The x axis lies along the board and points to the LEDs (the nose).

## Radio frame

ESP-NOW, 1 to 10 times per second, from arming to disarming. `components/bean_telemetry/tel_logic.c` builds and checks it, on the device and in the dongle.

| Offset | Type | Content |
|---|---|---|
| 0 | u8 | 0xA0 + version. Version 2: 0xA2 |
| 1 | u16 | Packet number |
| 3 | u32 | Time since the start of the device, ms |
| 7 | u8 | Phase, as above |
| 8 | u8 | Flags |
| 9 | u16 | Battery, mV. 0: unknown |
| 11 | i16 | Height, 0.1 m. Stops at 3276.7 m |
| 13 | i16 | Vertical speed, 0.1 m/s |
| 15 | u16 | Size of the acceleration, 0.1 m/s². About 98 at rest |
| 17 | u8 | Tilt from vertical, degrees |
| 18 | u8 | Channels: bits 0 to 3 P0 to P3 fired, bits 4 and 5 S0 and S1 moved |
| 19 | u8 | Events |
| 20 | u8 | The next sound, or the one that plays now: bits 4 to 7 its number, bits 0 to 3 its start in steps of 0.25 s of the time since the start of the device. So it repeats every 4 s: the start lies between 1 s before and 2.75 s after the time in this frame. 0: no sound soon, or older firmware |
| 21 | 3 x i16 | Orientation: x, y, z of a quaternion in steps of 1/32767, `w = √(1 - x² - y² - z²)` |
| 27 | u16 | CRC-16/CCITT-FALSE over the bytes before it |

Version 1 has no orientation: its CRC is at offset 21 and the frame is 23 bytes. The dongle and the ground station read both.

| Bit | Flag | Event |
|---|---|---|
| 0 | armed | launch |
| 1 | USB power | highest point |
| 2 | charging | drogue fired |
| 3 | sensor fault | main fired |
| 4 | storage fault | landed |
| 5 | settings warning | false start |
| 6 | orientation is known | disarmed |
| 7 | | back-up fired |

Sounds: 1 armed, 2 armed with pyros, 3 fault, 4 battery low, 5 battery critical (starts every whole second), 6 settings saved, 7 disarmed, 8 launch, 9 highest point, 10 parachute, 11 height, 12 search signal.

The orientation turns the axes of the rocket (nose = z) into the world (up = z).

The dongle prints each frame as one line of text, see the [dongle guide](../dongle/README.md#line-format). A binary recording of the ground station is these frames one after another. The settings of the flight can be in between: `SKYC`, a u16 length, JSON text `{"proven", "settings"}` and a CRC-16 over all of it. Skip what you do not know up to the next good frame.
