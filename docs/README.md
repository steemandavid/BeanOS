# Documentation

## For users

| Document | Content |
|---|---|
| [User guide](USER_GUIDE.md) | From the first start to reading a flight, with lights, beeps and troubleshooting |
| [Safety](SAFETY.md) | Read this before you connect anything to a pyro output |
| [Settings](CONFIGURATION.md) | Every setting, with its limits and default |
| [Ground station](GROUND_STATION.md) | The page for the laptop on the field |
| [Telemetry dongle](../dongle/README.md) | The radio receiver on the laptop |
| [Hardware](HARDWARE.md) | Connectors, pins, battery and mounting |

## For the curious and for developers

| Document | Content |
|---|---|
| [Flight logic](FLIGHT_LOGIC.md) | The phases and every threshold |
| [Building and flashing](SETUP.md) | ESP-IDF, flashing, the simulation build, signing updates |
| [Architecture](ARCHITECTURE.md) | Tasks, components, memory and design rules |
| [Data formats](DATA_FORMATS.md) | Flight files, CSV and radio frames |
| [Web API](../components/bean_webui/api.md) | HTTP and WebSocket |
| [PC tests](../tests/host/README.md) | What the tests cover and how to run them |
| [Style guide](STYLEGUIDE.md) | Formatting |
| [Requirement numbers](REQUIREMENTS.md) | What FL-12, SAF-07 or B24 in the code means |

## Test results

[Status](STATUS.md) sums up what is proven and what is not. The records behind it:
[V1 logger](TESTS_V1.md), [V2 settings](TESTS_V2.md), [V4 two parachutes](TESTS_V4.md), [V5 channel functions](TESTS_V5.md),
[V6 telemetry](TESTS_V6.md), [V7 updates](TESTS_V7.md). V3, one parachute, has no file of its own.
