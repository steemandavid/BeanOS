# Settings

All settings are in one file on the device, `conf.json`. The web page, the [ground station](GROUND_STATION.md) and a text editor on the USB stick all
change the same file.

- Settings change only in `PRELAUNCH`, after the login. The login is the password of the device's own WiFi network.
- Most settings work at once, or from the next arming. Those marked **R** need a restart.
- A value outside its limits is replaced by the default at the start, and the page says so. When you save on a page, one error means that nothing is saved.
- `conf.bak` holds the settings from before the last save. *Previous settings* brings them back.
- An export never contains passwords or the telemetry key. After an import the ones on the device stay.
- After a damaged file, a wrong parachute or channel value, or a name in `act` or `flight` that the firmware does not know (a typing mistake), no pyro can be armed until you have saved the settings once.

`conf_help.txt` on the stick has the same explanation, written by the device.

## Flight: `flight`

| Setting | Values | Default | Meaning |
|---|---|---|---|
| `auto_arm_on_boot` | true, false | false | Arm by itself after switching on, when the ground level is stable for 3 s |
| `auto_arm_pyros` | true, false | false | Arm the pyros too, after 30 s still and upright. Without it, automatic arming is refused for a flight with pyros |
| `launch_accel_g` | 1.5 to 5 | 2 | Net acceleration that counts as a launch, in g |
| `main_altitude_m` | 15 to 500 | 150 | The main opens below this height, in m. Below 40 m you get a warning: it may not open in time |
| `apogee_delay_s` | 0 to 5 | 0 | Wait this long after the highest point, in s |
| `apogee_lock_s` | 0 to 30 | 0 | Do not fire the drogue earlier than this after launch, in s |
| `pulse_ms` | 100 to 2000 | 1000 | How long a pyro channel stays on, in ms |
| `fl17` | true, false | false | Fire the main when the rocket falls faster than 50 m/s, from 3 s after the drogue |
| `imu_fast_hz` | 100, 200, 400 | 400 | Logging from launch to 3 s after the highest point |
| `imu_slow_hz` | 10, 25, 50, 100 | 25 | Logging during the descent |
| `wifi_off_in_flight` | true, false | true | WiFi off in a confirmed flight. With telemetry on, it always goes off |

## Lights and sound: `signals`

| Setting | Values | Default | Meaning |
|---|---|---|---|
| `leds` | true, false | true | Off saves the battery. The lights then do not show either that the craft is armed or that something is wrong |
| `buzzer` | true, false | true | Off: no beeps when armed, in flight, for a fault, at the start or after saving. The battery warnings and the sounds after landing always stay on |

The ground station warns before arming when one of them is off. Two lights stay on whatever you choose: a fatal error at the start, and the USB stick.

## Channels: `act`

`act.p0` to `act.p3` are the pyro outputs, `act.s0` and `act.s1` the servo outputs.

| Setting | Channels | Values | Default |
|---|---|---|---|
| `function` | P | `off`, `drogue`, `main`, `backup`, `free` | `off` |
| | S | `off`, `free` | `off` |
| `backup_of` | P | `drogue`, `main` | `drogue` |
| `trigger` | P | `start`, `burnout`, `apogee`, `altitude_up`, `altitude_down` | `apogee` |
| | S | the same, and `landing` | `landing` |
| `delay_s` | all | 0 to 60 | 0 |
| `min_altitude_m` | all | 0 to 1000 | 0 |
| `rest_us`, `active_us` | S | 500 to 2500 | 1000, 1500 |
| `motion_ms` | S | 50 to 10000 | 500 |

- `trigger`, `delay_s` and `min_altitude_m` are only used by a **free action**. For the two altitude triggers, `min_altitude_m` is the height.
- `backup_of` is only used by a **back-up**.
- A free action happens once, and only in a confirmed flight. It waits while a parachute or a back-up still has to fire. On a pyro channel it never fires
  below 15 m on the way down, nor after landing.
- A back-up of the main needs a channel with the main. Otherwise the settings are refused.
- These are allowed but give a warning: two drogues or two mains, a back-up without a parachute, and a main without a drogue, **which never fires**.
- The servo settings are stored and their actions are logged, but the firmware does not drive the servo pins yet.

### Examples

| Flight | P0 | P1 | P2 | P3 |
|---|---|---|---|---|
| Logger | off | off | off | off |
| One parachute at the top | drogue | off | off | off |
| Two parachutes | drogue | main | off | off |
| Two parachutes, each with a back-up | drogue | main | backup of drogue | backup of main |

## Web page and WiFi: `bean_webui`

| Setting | Values | Default | |
|---|---|---|---|
| `enabled` | true, false | true | **R** Web page and WiFi. After `false`, only `conf.json` on the USB stick can switch them on again |
| `mdns_hostname` | 1 to 31 characters | `skybean` | **R** Gives http://skybean.local |
| `sensor_update_hz` | 1 to 10 | 5 | Live values per second |
| `wifi.mode` | `ap`, `apsta`, `sta` | `apsta` | **R** Own network only; own network and join another; join only, with the own network as a fallback |
| `wifi.ap.ssid` | up to 32 characters | empty | **R** Name of the own network. Empty: `Skybean-XXXX` |
| `wifi.ap.password` | 8 to 63 characters, or empty | `skybean123` | **R** Also the login. Without a password nobody can log in |
| `wifi.ap.channel` | 1 to 13 | 6 | **R** Not used while telemetry is on |
| `wifi.ap.max_connections` | 1 to 4 | 2 | **R** |
| `wifi.sta.ssid`, `wifi.sta.password` | text | empty | **R** The network to join |

## Battery: `bean_battery`

| Setting | Values | Default | Meaning |
|---|---|---|---|
| `low_voltage_v` | 3.0 to 4.2 | 3.5 | Light 2 yellow and a warning signal |
| `critical_voltage_v` | 3.0 to 4.2 | 3.3 | Light 2 red and the countdown to switching off. Must be lower than `low_voltage_v` |
| `shutdown_delay_s` | 5 to 60 | 20 | Length of that countdown, in s |

Arming is always refused below 3.5 V, whatever these settings say.

## Telemetry: `telemetry`

| Setting | Values | Default | |
|---|---|---|---|
| `enabled` | true, false | false | **R** Send frames by radio from arming to disarming |
| `hz` | 1 to 10 | 5 | Frames per second |
| `channel` | 1 to 13 | 1 | **R** Radio channel. 12 and 13 have not been tried on the device yet, so prefer 1 to 11. The own WiFi network uses it too. Set the dongle to the same channel |
| `key` | 8 to 63 characters, or empty | empty | **R** Encrypts the frames. The dongle needs the same key |
| `dongle_mac` | `aa:bb:cc:dd:ee:ff`, or empty | empty | **R** Address of the dongle. **A key without this address does not encrypt**: the device then sends open frames and shows a warning |

When the device has joined your home network, that network decides the channel. With several access points it first tries the one on the telemetry channel. In flight it does not
use a home network, so then the telemetry channel always counts.

## Older files

`config_version` is the layout of the file, now 4. Files of older firmware are converted at the start and the page tells what changed. Do not change this number yourself.

After an update the new firmware writes the settings only once its self-test has passed, so firmware that is rejected at its first start leaves them as they were. Older firmware does not understand the settings
of a later `config_version`: it can then fail its own self-test and the device goes back to the newer firmware. Export the settings before you install older firmware.
