# Architecture

How the firmware is built and why. What it decides in flight is in [Flight logic](FLIGHT_LOGIC.md). Numbers such as FL-12 are explained in [Requirement numbers](REQUIREMENTS.md).

## Overview

```mermaid
flowchart LR
    IMU[BMI088] --> FT
    BARO[BMP390] --> FT
    subgraph core1 [Core 1]
        FT[flight_task<br/>400 Hz] --> FL[flight_logic]
        FL --> ACT[act_logic, act_run]
    end
    ACT --> PY[bean_pyro<br/>fire task] --> P[P0 to P3]
    ACT --> SV[bean_servo<br/>pins not driven]
    FT --> RB[(ring buffer<br/>64 kB)] --> REC[recorder] --> EXT[(external flash<br/>2 MB)]
    FT --> ST[status] --> WEB[bean_webui] <--> UI[web page,<br/>ground station]
    ST --> TEL[bean_telemetry] -. ESP-NOW .-> D[dongle] -- USB --> UI
```

Three rules shape the code:

1. **The flight never waits.** Storage, WiFi, lights and buzzer run in other tasks, on the other core.
2. **Decisions are pure C.** Files that decide have no hardware or RTOS in them, so the PC tests run the same code.
3. **One place drives the pyro pins**, and it asks all conditions again just before the pulse.

## Components

| Component | Task |
|---|---|
| `main` | Start-up, USB stick mode, radio on and off, switching off on a low battery |
| `bean_flight` | Sensors, phases, arming, logging, lights and sounds |
| `bean_act` | Which channel does what, and when |
| `bean_pyro` | Decides about and drives P0 to P3 |
| `bean_servo` | Decides about S0 and S1 |
| `bean_battery` | Voltage, battery state, countdown |
| `bean_storage` | File system, safe writing, USB stick |
| `bean_context` | Settings with their rules, shared state, pins |
| `bean_webui` | WiFi, web server, live data, the page itself |
| `bean_telemetry` | Radio frames |
| `bean_ota` | Signed updates |
| `bean_IMU`, `bean_altimeter`, `bean_LED`, `bean_beep`, `bean_system` | Drivers |

Beside the firmware: `dongle/` (radio receiver), `tools/groundstation.html`, `tools/flightlog.py`, `tools/sign_ota.py`, `tools/bench/` and `tests/host/`.

## Tasks

| Task | Core | Priority | Work |
|---|---|---|---|
| `flight_task` | 1 | 20 | Reads the IMU at 400 Hz and the barometer at 100 Hz on a hardware timer, runs the flight logic at 100 Hz. Never waits for flash, WiFi, LEDs or buzzer |
| `recorder` | 0 | 6 | Moves records from the 64 kB ring buffer to the external flash, writes `events.txt` |
| `flight_service` | 0 | 2 | Free space, battery check and automatic arming |
| `signals` | 0 | 1 | LEDs and buzzer follow the flight state |
| main loop | 0 | 1 | Starts the web UI, switches the radio between web UI, telemetry only and off, tries again when that fails |
| `telemetry` | 0 | 3 | Sends 1 to 10 frames per second while the state is not `PRELAUNCH` (V6) |

`bean_battery` and `bean_webui` have their own low-priority tasks. `bean_pyro` has a fire task that only wakes up for a request.

Both cores share the instruction cache. It is set to 32 KB: with 16 KB the WiFi code pushed the flight code out of it, and the 100 Hz step took up to 5 ms instead of the available 2.5 ms.

## Flight code

Files in `components/bean_flight`. `flight_logic.c`, `flight_log.c` and `attitude.c` have no hardware dependency and also run in the PC tests (`tests/host`).

| File | Content |
|---|---|
| `flight_logic.c` | Estimate, flight states and decisions |
| `flight_log.c` | Record format, ring buffer, CSV |
| `bean_flight.c` | Sensors, arming, restart in flight |
| `flight_recorder.c` | Flight files |
| `attitude.c` | Full orientation, only for the ground station. No decision uses it |
| `bean_signals.c` | Lights and buzzer |
| `flight_sim.c` | Calculated flight for bench tests, only with `-DBEAN_FLIGHT_SIM=1`. Never fly such a build |

After an unexpected reset in flight, the state comes back from RTC memory and the log continues in the same file.

The pyro outputs are locked low at the start of `app_main`. Only the fire task in `components/bean_pyro/bean_pyro.c` can drive them, after a decision by `pyro_logic.c` in a confirmed flight. The USB pin plays no part in a confirmed flight.

After a reset in flight both the flight and the pyros continue. The state of the four pyro slots is kept in RTC memory and is written before each pulse, so a brownout by a pulse never fires the same channel again. The pyros stay unarmed after a power loss or an outage of more than 10 s, and nothing fires after a restart while the barometer shows less than 15 m. A start that only the height shows does not confirm a flight while the accelerometer works and measures no thrust (B35). If the barometer fails for 3 s under the drogue, the main parachute fires at any height.

## Channel functions (V5)

`components/bean_act/act_logic.c` decides which channel does what and when (FSD 13.1). It is pure C and runs in the PC tests (`tests/host/test_act.py`). Each of the six channels has a function: off, drogue, main, back-up or free action. A free action starts on one trigger (start, burnout, apogee, a height while climbing, a height while falling, landing), then waits its delay of 0 to 60 s. It only fires in a confirmed flight, at most once, and never on the ground. Recovery has the right of way: a free action waits while a recovery fire is pending and while a back-up still has to fire.

A back-up parachute always fires (ACT-10, David's decision of 2026-12-24): the device cannot see whether a charge opened a parachute, and a second charge in an open bay does no harm. Each back-up channel says which parachute it backs up (`backup_of`: drogue, the default, or main) and fires one second after that parachute fired, or should have fired and could not.

`components/bean_pyro/pyro_logic.c` holds one slot per pyro channel, named by its channel number. The drogue, the main, a back-up and a free action each use the slot of their own channel. Every slot has its own armed state and its own "fired in this session" latch. Arming arms every channel with a function, or none.

`components/bean_act/act_run.c` is the glue between the two. It is pure C as well, so `tests/host/test_act_run.py` flies whole flights over the real decisions. It lists what to ask of the executor and which pending request to read, and turns each answer of the executor into: taken, fired, ask again (busy), or given up (a final refusal). The code between the flight states and these events (`bean_flight.c`) only runs on the device: it feeds the flight events, reports whether the recovery is pending, and decides when the executor may be asked at all.

Rules that hold in the executor and in the glue:

- A pyro flight is any flight in which a pyro channel has a function, a free action alone included (David's decision of 2026-12-24). Then every gate of FSD 8 applies: the arm code, refusal for tilt, the laid-down self-disarm, the separate option for automatic arming and the confirmation of the switch. What fires is another matter: a main still follows the drogue, and the settings warn about a main without one.
- A back-up always fires, one second after the drogue or the main it backs up. It counts from the start of that pulse. A back-up of the main needs a main channel; the settings refuse it otherwise.
- A back-up is one of the recovery fires: while it waits its second or its request is pending, free actions wait.
- Only the drogue waits inside the executor (the apogee lock and delay). A back-up and a free action are asked when the act layer lists them.
- The fire task handles one request at a time, so a pulse can only start after the previous one ended. A free action is not asked while the drogue, the main or a back-up is pending.
- A free action on a pyro channel never fires below 15 m during the descent (B36).
- Nothing fires after landing: the landing disarms every pyro. The trigger "landing" is therefore not a choice for a pyro channel, only for a servo.
- After a reset in flight the decisions start again with the events that already happened. An action that fired is refused as already fired, one that was still waiting continues after its delay.

## Battery

`components/bean_battery/battery_logic.c` is the decision core. It is pure C with no hardware, config or RTOS dependency, so it runs in the PC tests (`tests/host/test_battery.py`). It moves between `NORMAL`, `LOW` and `CRITICAL` from the configured low and critical voltage limits, using a 0.05 V hysteresis and a 5 s low hold. Its shutdown countdown uses the configured `shutdown_delay_s` (default 20 s), pauses but does not reset while armed or in flight, restarts after the voltage recovers, and is fully suppressed with USB connected.

`bean_battery.c` is a low-priority monitor task: it reads the averaged voltage, the USB-detect pin and the `ARMED` bit, steps `battery_logic.c` on a fixed interval, and raises the `BEAN_SYSTEM_BATTERY_LOW` and `BEAN_SYSTEM_BATTERY_CRITICAL` event bits. The `signals` task plays the beeps (FSD 6.2) and the main loop shuts the device down when the countdown reaches zero (BAT-03, BAT-07): it closes the log (at most 10 s), switches WiFi off, puts the sensors to sleep and holds the pyro and servo pins low in deep sleep.

As a USB stick the device does nothing else. When USB has been unplugged for 2 s it restarts as a logger, so that the battery is watched again.

## Servo

`components/bean_servo/servo_logic.c` is the decision core for the two servos (S0, S1). It is pure C with no hardware or RTOS dependency, so it runs in the PC tests (`tests/host/test_servo.py`). A servo holds a position (unlike a pyro, which pulses high then returns low), so the logic is about *when* a servo may move and *where* it ends up. It clamps the pulse endpoints to 500–2500 µs and the motion time to 50 ms–10 s (ACT-05). Before start the servo sits at its rest position; in flight it moves at most once. A restart in flight erases the record of that movement, so until landing nothing is commanded: no return to rest and no free action (ACT-03, ACT-06). A new session on the ground ends this. A test movement is only allowed in `PRELAUNCH` and returns to rest after the motion time (ACT-07).

`bean_servo.c` is the device executor. It is gated OFF by default: the normal build only logs the decision, and a build with `BEAN_SERVO_SIM` also records it for tests. No build drives the pins, because on this hardware S0 and S1 ran hot and the drive path stays empty until O2/O15 are resolved (FSD 13.1). `app_main` only sets both pins to a low output (`io_servos_low`). `app_main` starts it, and the act layer in `bean_flight.c` asks it for the free actions on S0 and S1.

## Radio, web server and updates (V6, V7)

There is one radio, and one radio has one channel. With telemetry on, the access point therefore uses `telemetry.channel`, and it goes off in a confirmed flight whatever `wifi_off_in_flight` says. A home network can pull the radio to its own channel on the bench; the status then shows it in `telemetry_problem` (B30). In flight the device never searches for a home network.

The web server is one task, so one slow request would hold up a disarm. All handlers go through `dispatch()` in `bean_webui_http.c`, which never waits long for a body and closes the connection when much of it is unread. Two rules keep it alive with several pages open: `session_opened()` always keeps one connection free by closing the one that was idle longest, and the live data uses one fixed buffer with at most one queued job (`bean_webui_ws.c`). The queue of the server drops jobs without an error when it is full, so a job may never own memory.

`components/bean_ota` writes an update to the other firmware slot. `app_main` calls `bean_ota_boot_check()` at the first start of a new firmware: sensors, storage and settings must work, otherwise the old firmware comes back. Automatic arming stays off until the settings are saved once (B32).

The dongle (`dongle/`) is a separate project that shares `tel_logic.c`, `tel_sha256.c` and `tel_link.c`. `tools/groundstation.html` reads the dongle, records the frames, and controls the device over WiFi or over the radio.

Control over the radio (B41) is a tunnel: `tel_control.c` takes a question from the dongle and gives it to the web server of the device itself, over the loopback address. So the login, the arm code and every lock are the same code as over WiFi. `tel_link.c` has the messages: parts of 226 bytes, an HMAC on each, and a counter that is accepted once. In a confirmed flight the task drops everything unread. It has a lower priority than the web server.

The ground station has five tabs (Configuration, Arming, Flight, Post-flight, Logs) under a fixed bar. Everything in it that decides something (the decoder, the judgement of the flight, the GO list, the charges that can be live, the simulation of OpenRocket and its band) is pure code in the script block `gs-core`, so the PC tests run it with `node`. The judgement only informs: nothing of it goes to the device.

## Settings

`components/bean_context/config_rules.c` holds the type and limits of every setting, converts older files and removes passwords from what leaves the device. `config_file.c` saves: first `conf.tmp`, then `conf.json` becomes `conf.bak`, then `conf.tmp` becomes `conf.json`. Both also run in the PC tests.

Only the web server task replaces the settings tree. Other tasks read `config_store_live()`.

A new setting needs a line in `config_rules.c`, `default.json`, `conf_help.txt` and `web/index.html`. `test_config.py` fails when one is missing.

## Memory layout

### Internal flash

See `partitions.csv`:

| Name    | Type | SubType | Offset   | Size     | Description |
|---------|------|---------|----------|----------|-------------|
| nvs     | data | nvs     | 0x9000   | 20 KB    | Non-volatile storage |
| otadata | data | ota     | 0xe000   | 8 KB     | Which application slot is active |
| app0    | app  | ota_0   | 0x10000  | 1920 KB  | Application |
| app1    | app  | ota_1   | 0x1f0000 | 1920 KB  | Second slot, for updates over WiFi |
| journal | data | 0x40    | 0x3f0000 | 64 KB    | Copy of file list changes, see below |

### External flash

2 MB with a FAT file system and wear levelling. It holds flights, `events.txt`, `conf.json` and `conf_help.txt`, and is visible as a USB stick.

Flash is erased before it is rewritten, so a power loss in between empties that sector. Two measures protect the file list:

- `storage_safe.c` and `safe_sector.c` write each change to the allocation table or file list to the journal first. An unfinished change is completed at the next start.
- A flight file is reserved when arming (`flight_NNN.tmp`). In flight, records go straight to its sectors. It gets its real size and name after landing, or at the next start.

This does not cover changes made by a PC over USB: eject the stick before unplugging. Only a blank chip is formatted automatically.
