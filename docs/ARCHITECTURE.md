# Architectural Design

## Tasks

| Task | Core | Priority | Work |
|---|---|---|---|
| `flight_task` | 1 | 20 | Reads the IMU at 400 Hz and the barometer at 100 Hz on a hardware timer, runs the flight logic at 100 Hz. Never waits for flash, WiFi, LEDs or buzzer |
| `recorder` | 0 | 6 | Moves records from the 64 kB ring buffer to the external flash, writes `events.txt` |
| `flight_service` | 0 | 2 | Free space, battery check and automatic arming |
| `signals` | 0 | 1 | LEDs and buzzer follow the flight state |
| main loop | 0 | 1 | Starts the web UI, switches WiFi off in flight and on after landing |

`bean_battery` and `bean_webui` have their own low-priority tasks.

## Flight code

Files in `components/bean_flight`. The first two have no hardware dependency and also run in the PC tests (`tests/host`).

| File | Content |
|---|---|
| `flight_logic.c` | Estimate, flight states and decisions |
| `flight_log.c` | Record format, ring buffer, CSV |
| `bean_flight.c` | Sensors, arming, restart in flight |
| `flight_recorder.c` | Flight files |
| `flight_sim.c` | Calculated flight for bench tests, only with `-DBEAN_FLIGHT_SIM=1`. Never fly such a build |

After an unexpected reset in flight, the state comes back from RTC memory and the log continues in the same file.

The pyro outputs are locked low at the start of `app_main`. There is no code that can fire them.

## Battery

`components/bean_battery/battery_logic.c` is the decision core. It is pure C with no hardware, config or RTOS dependency, so it runs in the PC tests (`tests/host/test_battery.py`). It moves between `NORMAL`, `LOW` and `CRITICAL` from the configured low and critical voltage limits, using a 0.05 V hysteresis and a 5 s low hold. Its shutdown countdown uses the configured `shutdown_delay_s` (default 20 s), pauses but does not reset while armed or in flight, restarts after the voltage recovers, and is fully suppressed with USB connected.

`bean_battery.c` is a low-priority monitor task: it reads the averaged voltage, the USB-detect pin and the `ARMED` bit, steps `battery_logic.c` on a fixed interval, and raises the `BEAN_SYSTEM_BATTERY_LOW` and `BEAN_SYSTEM_BATTERY_CRITICAL` event bits. The `signals` task plays the beeps (FSD 6.2) and the main loop shuts the device down when the countdown reaches zero (BAT-03, BAT-07).

## Servo

`components/bean_servo/servo_logic.c` is the decision core for the two servos (S0, S1). It is pure C with no hardware or RTOS dependency, so it runs in the PC tests (`tests/host/test_servo.py`). A servo holds a position (unlike a pyro, which pulses high then returns low), so the logic is about *when* a servo may move and *where* it ends up. It clamps the pulse endpoints to 500–2500 µs and the motion time to 50 ms–10 s (ACT-05). Before start the servo sits at its rest position; in flight it moves at most once and, after a mid-flight restart, a servo that already moved never commands a return (ACT-06). A test movement is only allowed in `PRELAUNCH` (ACT-07).

`bean_servo.c` is the device executor. It is gated OFF by default and records a would-drive decision without driving the pins, because on this hardware S0 and S1 ran hot and the drive path stays empty until O2/O15 are resolved (FSD 13.1).

## Settings

`components/bean_context/config_rules.c` holds the type and limits of every setting, converts older files and removes passwords from what leaves the device. `config_file.c` saves: first `conf.tmp`, then `conf.json` becomes `conf.bak`, then `conf.tmp` becomes `conf.json`. Both also run in the PC tests.

Only the web server task replaces the settings tree. Other tasks read `config_store_live()`.

A new setting needs a line in `config_rules.c`, `default.json`, `conf_help.txt` and `web/index.html`. `test_config.py` fails when one is missing.

# Memory layout
## Internal flash

See `partitions.csv`:

| Name    | Type | SubType | Offset   | Size     | Description |
|---------|------|---------|----------|----------|-------------|
| nvs     | data | nvs     | 0x9000   | 20 KB    | Non-volatile storage |
| otadata | data | ota     | 0xe000   | 8 KB     | Which application slot is active |
| app0    | app  | ota_0   | 0x10000  | 1920 KB  | Application |
| app1    | app  | ota_1   | 0x1f0000 | 1920 KB  | Second slot, for later updates over WiFi |
| journal | data | 0x40    | 0x3f0000 | 64 KB    | Copy of file list changes, see below |

## External flash

2 MB with a FAT file system and wear levelling. It holds flights, `events.txt`, `conf.json` and `conf_help.txt`, and is visible as a USB stick.

Flash is erased before it is rewritten, so a power loss in between empties that sector. Two measures protect the file list:

- `storage_safe.c` and `safe_sector.c` write each change to the allocation table or file list to the journal first. An unfinished change is completed at the next start.
- A flight file is reserved when arming (`flight_NNN.tmp`). In flight, records go straight to its sectors. It gets its real size and name after landing, or at the next start.

This does not cover changes made by a PC over USB: eject the stick before unplugging. Only a blank chip is formatted automatically.
