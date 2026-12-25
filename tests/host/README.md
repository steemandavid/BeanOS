# Tests on the PC

`components/bean_flight/flight_logic.c`, `components/bean_battery/battery_logic.c`, `components/bean_pyro/pyro_logic.c`, `components/bean_servo/servo_logic.c` and `components/bean_act/act_logic.c` have no hardware dependency, so the same code runs here (FL-14). The settings code runs here too. Needs `gcc` and Python 3, and cJSON for the settings: from `managed_components` after a build, or the package `libcjson-dev`.

    cd tests/host && python3 -m unittest -v test_flights test_simulated test_log test_storage test_summary test_config test_battery test_pyro test_servo test_act test_act_run test_firmware test_ota test_telemetry test_web_auth test_groundstation test_page

- `test_flights.py` replays 34 real logs. A change may not make the result worse.
- `test_simulated.py` covers small rockets, sensor faults, false launches, restarts and each protection separately.
- `test_log.py` covers the log format, the ring buffer and the CSV of device and PC.
- `test_storage.py` cuts the power at every flash step while the file list changes.
- `test_summary.py` compares the flight result with simulated and real flights.
- `test_config.py` covers limits, import, files of older firmware and a power loss at every step of saving.
- `test_battery.py` covers the battery state machine (BAT-01 to BAT-06): the 5 s low beep, the critical tone, the 20 s shutdown countdown, pausing the countdown while armed or in flight, restarting after the voltage recovers, and no signal or shutdown with USB connected.
- `test_pyro.py` covers the pyro fire decision (SAF-02 to SAF-05): nothing fires on the connector, fire needs recovery plus armed plus confirmed plus the right phase, each gate checked on its own, an out-of-range channel or pulse never fires, one fire per channel per session, and disarm blocks at once (B20: arming lives in RAM only).
- `test_servo.py` covers the servo output decision (ACT-05 to ACT-07): the pulse width bounded to the 500..2500 us hardware window, the motion time to 50..10000 ms, a config in range only when both endpoints and the motion time are inside their windows, rest before start with a one-way moved latch (ACT-06), and a web-UI servo test only in PRELAUNCH (ACT-07).
- `test_act.py` covers the per-channel decisions (ACT-01 to ACT-04, ACT-09): every valid combination of the five channel functions works in a simulation, each of the six free-action triggers fires in its flight position with a 0..60 s delay and a minimum altitude, a free action only in a confirmed flight and at most once (a servo may move again after landing, a pyro never on the ground), recovery always wins over a free action, a back-up always fires one second after the parachute it backs up (drogue or main, ACT-10), and there is no "motor" function.
- `test_act_run.py` flies whole flights over the real decisions of V5 part 5 (`runlib.py` compiles the act layer, the glue `act_run.c` and the pyro slots together): every valid combination of the channel functions arms and fires every pyro channel with a function once, a free action alone included (ACT-01, B25), while a back-up fires only when there is a drogue to follow, each trigger fires its own channel after its delay (ACT-02), nothing before the flight is confirmed or after a false launch or after landing and each channel once (ACT-03), a free action waits while a recovery fire or a back-up is pending, a back-up fires one second after the drogue or the main it backs up, also when that one could not fire, and the free action follows it (ACT-04, ACT-10), a final refusal is asked once while a busy executor is asked again, and after a reset in flight a fired action is not repeated while a waiting one continues (FL-12).
- `test_firmware.py` flies whole flights over the real `bean_flight.c`, `bean_pyro.c` and `bean_servo.c`, with a simulated board under them (`firmware/`): sensor failures, stuck sensors, false starts, resets in flight and every pyro pulse. It compiles with warnings as errors.
- `test_telemetry.py` covers the telemetry frame, the encryption key, the MAC rule and the events in a frame.
- `test_web_auth.py` covers the login, the arm code, foreign pages and disarm, against the fake device, and checks in the source that every handler of the firmware has the same guards.
- `test_groundstation.py` covers `tools/groundstation.html`: its decoder against the C code, and the page itself, opened as a file, with the fake device. Needs `node` and `playwright`.
- `test_ota.py` covers the firmware update (V7, B31/B32): the upload split in the same C the device runs (`bean_ota_verify.c`, compiled here with `gcc`), the r||s to DER encoding, the signing tool with its keys in a temp directory, and the whole upload against the fake device (a real ECDSA check, tampered signatures refused, the B32 confirm flag).
- `test_page.py` uses the web page in a browser. Needs `playwright` and is skipped without it.
- `fake_device.py` shows the web page without a device: `python3 fake_device.py`, then open http://localhost:8000.
- `export_flights.py` rebuilds `data/flights.json.gz`.

The flight data comes from [AerospaceNU/rocket-flight-data](https://github.com/AerospaceNU/rocket-flight-data), commit `406faa7`, GPL-3.0. It is resampled and shortened. The reference apogee is a parabola through the barometer data before ejection, so it is not fully independent of the logic.
