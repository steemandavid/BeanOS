# Flight logic

How the device decides. The code is `components/bean_flight/flight_logic.c` for the phases and `components/bean_pyro/pyro_logic.c` and `components/bean_act/act_logic.c` for the channels. It has no hardware
dependency and runs unchanged in the PC tests.

No motor, weight or simulation has to be entered. Everything below follows from the measurements.

## Phases

```mermaid
stateDiagram-v2
    [*] --> PRELAUNCH
    PRELAUNCH --> ARMED: arm
    ARMED --> PRELAUNCH: disarm
    ARMED --> LAUNCH: launch detected
    LAUNCH --> ARMED: false start, no 15 m within 4 s
    LAUNCH --> PRELAUNCH: disarm
    LAUNCH --> ASCENT: flight confirmed
    ASCENT --> DESCENT: highest point, no main
    ASCENT --> DROGUE: highest point, with a main
    DROGUE --> MAIN: main fired
    DESCENT --> LANDED: height is stable
    DROGUE --> LANDED: height is stable
    MAIN --> LANDED: height is stable
    LANDED --> PRELAUNCH: ready for next flight
```

Only from `ASCENT` on can a pyro fire. `DROGUE` starts at the highest point and does not prove that the drogue fired.

## From sensors to height and speed

1. The accelerometer and gyroscope are read 400 times per second, the barometer 100 times. The logic runs 100 times per second on the average of four samples.
2. On the pad the device learns the ground level, the offset of the gyroscope, and which end points up.
3. In flight the gyroscope tells how far the rocket leans. That turns the thrust along the rocket into a vertical acceleration.
4. A Kalman filter with height, vertical speed and accelerometer offset combines this with the barometer.
5. A second speed, from the accelerometer and gyroscope alone, serves as an independent check.

Decisions use these estimates, never a single measurement.

**Around the speed of sound** the pressure is unreliable. From 248 to 328 m/s the weight of the barometer goes down to 10 %. Above 200 m/s one reading can differ by at most 30 m from the
estimate.

## Decisions

| Decision | Rule |
|---|---|
| **Launch** | More than 2 g net (a setting) and faster than 5 m/s, for 50 ms. Or 20 m above the ground for 50 ms |
| **Confirmed** | Above 15 m within 4 s. Without a barometer: an uninterrupted push of 0.5 s, or up to 40 m/s. A launch seen only by the barometer also needs a measured push: 1.5 m/s in total above 0.2 g. It is a sum, so vibration does not hide a slow launch |
| **Burnout** | Slowing down by more than 2.5 m/s² along the rocket for 100 ms, or 15 s after launch. New thrust sets it back |
| **Highest point** | Vertical speed below 0 for 100 ms after burnout, **and** the barometer climbs slower than 5 m/s |
| - without that confirmation | After 2 s it counts anyway |
| - barometer first | Falling faster than 8 m/s for 0.3 s, while the estimated speed is below 30 m/s |
| - never | While the speed without the barometer is above 100 m/s. This lock ends when the accelerometer reached its limit or failed |
| **Backup timer** | At burnout: `1.1 x speed / 9.81 + 1 s`. Then the highest point counts, unless the barometer still climbs faster than 10 m/s. No timer after the accelerometer reached its limit |
| **Main** | Below the set height for 300 ms, at least 2 s after the drogue. After a restart in flight these 2 s still count from the pulse |
| - fast descent (a setting) | Faster than 50 m/s for 300 ms, from 3 s after the drogue |
| - no barometer | After 3 s without a useful value under the drogue, at any height |
| **Landed** | Less than 4 m change in 10 s, or 15 minutes after launch |

Every decision goes into the log with its reason, the height, all three speeds and the tilt. The reasons are listed in [Data formats](DATA_FORMATS.md#event-numbers).

## Channels

- The **drogue** fires at the highest point, after `apogee_delay_s` and not before `apogee_lock_s`.
- A **back-up** follows 1 s after the pulse of its parachute started, or should have started.
- A **free action** waits for its trigger, then its delay. It waits longer while a parachute or back-up still has to fire. A running pulse of a free action is cut short, to 100 ms at least, when a parachute has to fire at that moment; one that still waits for its own delay does not cut it.
- One task drives the pins and handles one request at a time.
- The device remembers a pulse *before* it starts. If the pulse makes the device restart, that channel does not fire again.

## When something fails

| Failure | What happens |
|---|---|
| Barometer fails while armed | Disarms after 1 s |
| Barometer fails in the climb | Accelerometer, gyroscope and backup timer take over |
| Accelerometer fails | The barometer takes over |
| A sensor repeats the same value | It counts as failed |
| Restart in flight | Back in the same phase and the same log file. Nothing fires while the barometer shows less than 15 m |
| More than 10 s without power, or a full power loss | The pyros stay disarmed |
| Storage fails or is slow | The flight logic does not wait for it |

## Logging

| Phase | Motion | Pressure |
|---|---|---|
| Armed | 400 Hz in memory, the last 3 s are kept | 100 Hz |
| Launch to 3 s after the highest point, at most 60 s | 400 Hz | 100 Hz |
| Around the main, from 1 s before to 3 s after | 400 Hz | 100 Hz |
| Descent | 25 Hz | 20 Hz |

## How it was tested

The same code runs on the PC against 34 recorded flights of other rockets, simulated flights of small and large rockets, sensor faults in every phase, false starts, and restarts. A change may not make the
result on the recorded flights worse. See [PC tests](../tests/host/README.md) and [Status](STATUS.md).
