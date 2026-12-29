# BeanOS for the SkyBean Nano

**Open firmware and ground station for a rocket flight computer the size of your thumb.**

BeanOS turns the [SkyBean Nano](https://github.com/7c7engineering/BeanOS), a 60 x 14 mm ESP32-S3 board, into a data
logger, a parachute controller and a live telemetry transmitter for model and high power rockets. You set it up from a
phone or laptop. There is no app to install and no cloud.

![The ground station during a simulated flight](docs/images/gs-flight.png)

*The ground station following a simulated flight. The green band is the prediction imported from OpenRocket.*

> [!WARNING]
> **This firmware has flown twice, only as a logger.** Two low flights (23 and 31 m) with nothing connected to the pyro
> outputs. Beyond that it is tested on the PC, against recorded flights of other rockets, and on the bench. No pyro output
> has been measured with an igniter. Fly it as a logger first, with a recovery that does not depend on it. Read [Safety](docs/SAFETY.md) before you connect anything to P0 to P3.

## What it does

- **Logs everything.** Acceleration and rotation at 400 Hz, pressure at 100 Hz, from 3 seconds *before* launch. A power
  loss costs at most about the last second, and existing flights are never erased by themselves.
- **Needs no simulation or rocket profile.** It measures the burnout and finds the highest point by itself, with
  protection against pressure errors around Mach 1.
- **Controls up to four pyro channels.** Each one is a drogue, a main, a back-up or a free action such as "at 200 m on the
  way down".
- **Carries on after a reset in flight**, in the same phase and the same log file, and never fires a channel twice.
- **Sends live telemetry** over ESP-NOW to an ESP32 board on your laptop, optionally encrypted.
- **Has a ground station in one HTML file.** Settings, a GO / NO-GO list, live charts, a 3D view of the rocket, a verdict
  on the flight, sounds, and a warning for charges that may still be live. It works offline, on Windows and Linux.
- **Can be controlled over the radio.** With a key, settings, arming and disarming also work through the dongle, out of
  reach of WiFi.
- **Updates over WiFi**, only with signed firmware, and goes back to the old version if the new one does not start.
- **Tells you what it is doing** with two lights and a buzzer. After landing it beeps the height it reached. The lights and
  most sounds can be switched off.

## Status

| Part | State |
|---|---|
| Logging, flight phases, settings, web page | Works on the device, bench tested |
| Drogue, main, back-up and free actions | Decisions tested on the PC and in simulated flights on the device. **Outputs not measured, no igniter fired** |
| Servo outputs S0 and S1 | Settings and decisions only. **The firmware does not drive the pins yet** |
| Telemetry, dongle and ground station | Works on the device and received both flights. Range not measured |
| Control over the radio | Works on the desk. Range not measured |
| Firmware updates over WiFi | Works on the device |
| Real flights | Two, to 23 and 31 m, on 2026-12-28. Launch, burnout and highest point were found and the logs are complete. **No flight yet with a parachute opened by the SkyBean** |

The details, with what was tested and what was not, are in [Status and test results](docs/STATUS.md).

## Get started

You need a SkyBean Nano, a USB-C cable that carries data, and [ESP-IDF 6.0.1](https://docs.espressif.com/projects/esp-idf/en/v6.0.1/esp32s3/get-started/).

```bash
git clone --recursive -b develop https://github.com/steemandavid/BeanOS.git
cd BeanOS
. ~/esp/esp-idf-v6.0.1/export.sh        # the place of your own ESP-IDF 6.0.1
idf.py build
ls /dev/serial/by-id/                   # find your board
idf.py -p /dev/serial/by-id/<your board> flash
```

Is there no serial port? After about 12 seconds on USB the device turns into a USB stick. Unplug it for 5 seconds, plug it
in again and start flashing within 8 seconds. [Building and flashing](docs/SETUP.md) has a way to avoid that race.

Then:

1. Unplug USB and power the SkyBean from its battery. **Check the polarity of the plug first**, see [Hardware](docs/HARDWARE.md#battery).
2. Join the WiFi network `Skybean-XXXX` with the password `skybean123`.
3. Open **http://192.168.4.1** in a browser.
4. Change the WiFi password in the settings, save and restart.

You now have a working logger. The [User guide](docs/USER_GUIDE.md) continues from here, up to the first flight.

## The ground station

Open [`tools/groundstation.html`](tools/groundstation.html) from your disk in Chrome or Edge. That is the whole
installation. On the pad it talks to the craft over WiFi. In flight it listens through the
[telemetry dongle](dongle/README.md), an ESP32-S3 or ESP32-C3 board with its own small firmware.

| Before the flight | After the flight |
|---|---|
| ![GO / NO-GO list](docs/images/gs-arming.png) | ![Results of the flight](docs/images/gs-postflight.png) |

Move the mouse over a chart and the 3D rocket shows its orientation at that moment. Every flight is recorded by itself.

More in the [Ground station guide](docs/GROUND_STATION.md).

## Documentation

| I want to... | Read |
|---|---|
| Fly it | [User guide](docs/USER_GUIDE.md) and [Safety](docs/SAFETY.md) |
| Know what a setting does | [Settings](docs/CONFIGURATION.md) |
| Use the laptop on the field | [Ground station](docs/GROUND_STATION.md), [Dongle](dongle/README.md) |
| Wire and mount the board | [Hardware](docs/HARDWARE.md) |
| Know how it decides | [Flight logic](docs/FLIGHT_LOGIC.md) |
| Build, flash, simulate or sign firmware | [Building and flashing](docs/SETUP.md) |
| Read the logs or the radio frames with my own software | [Data formats](docs/DATA_FORMATS.md), [Web API](components/bean_webui/api.md) |
| Change the code | [Architecture](docs/ARCHITECTURE.md), [PC tests](tests/host/README.md), [Style guide](docs/STYLEGUIDE.md) |

The full list is in [docs](docs/README.md).

## Try it without hardware

The web page and the settings run on a PC, with calculated flights:

```bash
pip install cryptography
cd tests/host && python3 fake_device.py      # then open http://localhost:8000
```

This needs Linux, `gcc` and the package `libcjson-dev`.

## Contributing

Issues and pull requests are welcome. Run the [PC tests](tests/host/README.md) and `./format.sh` first. A change to the
flight logic may not make the result on the 34 recorded flights worse; the tests check that. Recorded flights, also failed
ones, are very useful.

## Credits and licence

BeanOS was started by [7c7 Engineering](https://github.com/7c7engineering/BeanOS), who also design the SkyBean Nano. This
repository is a fork that adds the flight logic, logging, recovery, telemetry, ground station and updates, developed
largely with Claude Code.

Licensed under [GPL-3.0](LICENSE). The sensor drivers of Bosch are BSD-3-Clause. The recorded flights in the tests come from
[AerospaceNU/rocket-flight-data](https://github.com/AerospaceNU/rocket-flight-data) (GPL-3.0).

You use this at your own risk. There is no warranty, and no safety code or club has approved this device.
