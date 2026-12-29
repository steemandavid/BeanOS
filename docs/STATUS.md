# Status and test results

As of 2026-12-29.

**First flights, 2026-12-28.** Two flights of a Dragonfly rocket on a Klima B4-4 motor, firmware `0ee23c9`, all four channels set up but **nothing connected**:

| | Flight 1 | Flight 2 |
|---|---|---|
| Highest point | 23 m after 2.3 s | 31 m after 2.7 s |
| Decision for the drogue | after 2.5 s | after 2.8 s |
| Impact | after 4.6 s | after 5.4 s |
| Log on the craft | complete, 0 records lost | complete, 0 records lost |

Both came down without an open parachute: the 4 s delay of the motor was too long for this weight. What the logs show:

- **Flight 1** hit the ground at about 21 m/s before the ejection charge fired. The nose pointed 31° from straight down.
- **Flight 2**: the ejection charge fired at 4.65 s, 3.7 s after burnout, at about 16 m. The pressure in the rocket rose by 8 hPa for 0.1 s, which looks like a drop of 66 m. No parachute slowed it down in the 0.7 s that were left: impact at 5.36 s, about 22 m/s, nose 15° from straight down.
- In both the drogue output came within 0.25 s of the highest point, 2 s before the impact.

 The craft and the radio recording survived. Both flights are now in the PC tests.

**After that**, on the PC and the bench: control over the radio (720 of 720 questions answered on the desk, replayed commands refused, a whole simulated flight with only the radio), automatic recording, the settings in the log, and on 2026-12-29 the main from 15 m (fired at 12.0 m in a simulated flight), lights and buzzer that can be switched off, and sounds in the ground station. The sounds of the craft and the page start at the same moment (measured over WiFi: within 1 ms of the announced time, without the delay of the air and the loudspeaker), and flight numbers go on after the files are deleted (the next one on this craft is 008).

<details><summary>Earlier: the review of 2026-12-27</summary>

Firmware `6efa184` on the SkyBean and the dongle. Of the fixes of the major review findings, tried with simulated flights on the device: a slow flight (thrust 18 m/s²) is confirmed, the main fires after a software reset just above its height, and telemetry on channel 13. Only tested on the PC: a slow flight with vibration, and the safe channel when the driver refuses one. A real loss of power in flight is not tried.

After that the 19 minor findings of the same review were fixed. Tried on the device: a client that sends its request very slowly (two of them delay a disarm by 3 s, before there was no limit), an update over WiFi, the radio rhythm in a simulated flight (528 frames, 0 lost, longest pause 0.23 s at 5 per second), the messages for a key without an address, and changing the sender of the dongle ten times. Only tested on the PC: the other ones.

</details>

Everything on hardware was done with **one** SkyBean Nano, board E2.10.

| Word | Meaning |
|---|---|
| PC | The real code ran in the PC tests |
| Bench | Tried on the device. Flights on the bench are calculated by the device itself, with the real sensors, logging and logic |
| Flight | Done in a real rocket: the two flights above |

## What works

| Function | PC | Bench | Remarks |
|---|---|---|---|
| Flight phases, highest point, landing | yes | yes | Also in 2 real flights. 34 recorded flights of other rockets, and simulations |
| Logging at 400 Hz | yes | yes | Since the larger instruction cache no samples are missed from launch to the main. About 20 are missed at the moment of arming and about 15 at disarming |
| Flight goes on after a reset | yes | yes | With resets, not with a real voltage drop |
| Files survive a power loss | yes | partly | With resets, not with a real power cut |
| Settings, import, export, conversion of old files | yes | yes | |
| Login, arm code, other locks | yes | yes | |
| Drogue, main, back-ups, free actions | yes | yes | Simulated flights on the device, where no pin is driven |
| Battery signals and switching off | yes | | |
| Lights and buzzer off, tones after saving | yes | partly | The settings work on the device. Nobody has listened to the tones yet |
| Control over the radio | yes | yes | On the desk |
| Telemetry, dongle, encryption | yes | yes | |
| Orientation of the rocket by radio | yes | yes | Turned by hand, 0 lost packets |
| Ground station | yes | yes | In Chrome on Linux |
| Updates over WiFi | yes | yes | Both slots, tampered files, interrupted uploads, going back to the old version |

## What is not proven

| Item | Why it matters |
|---|---|
| **A real flight with a parachute opened by the SkyBean** | Two flights without anything connected say nothing about igniters and charges |
| A high or fast real flight | The two flights were 23 and 31 m high |
| **The pyro outputs**, measured with an instrument, a load or an igniter | Nobody has seen a pulse of the right length on the right connector |
| The pyro pins during switching on, resetting and flashing | A short pulse there would be dangerous |
| A pyro pulse on the supplied battery | The voltage can drop so far that the device restarts |
| The servo outputs | The firmware does not drive them. On our board parts near them became hot after a reversed battery, so this waits for measurements |
| Control over the radio at a distance | Works on the desk with a real dongle, a replay attack included. Range not measured |
| Range of the radio, with the PCB antenna mounted since 2026-12-27 | It decides if telemetry works for high flights |
| Running time, current in use and asleep | |
| A real power cut during a flight, a save or an update | Only resets were done |
| An update on battery power, and a whole update from the ground station page | Updates were sent by a script, with USB connected |
| The ESP32-C3 dongle | It only builds |
| The normal descent speeds in the ground station | Estimates |

## Not planned

Two-stage flights and motor ignition, GPS, active steering.

## The records

[V1](TESTS_V1.md), [V2](TESTS_V2.md), [V4](TESTS_V4.md), [V5](TESTS_V5.md), [V6](TESTS_V6.md), [V7](TESTS_V7.md). They show the state on their own date. Where they differ from this page, this page is newer.
