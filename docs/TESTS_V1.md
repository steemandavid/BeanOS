# V1 test results

Bench tests of 2026-12-09 on one SkyBean Nano (PCB E2.10), USB power, no battery. The flights were calculated on the device (`-DBEAN_FLIGHT_SIM=1`); reading the sensors, logging and the flight logic were real. Power loss was imitated by a reset that ignores the RTC memory.

| Requirement | Test | Result |
|---|---|---|
| LOG-02 | Rates in a simulated flight | 400.0 / 100.0 Hz fast, 25.00 / 20.00 Hz slow |
| LOG-03 | Start of the log | 3.05 s before launch detection |
| LOG-04, LOG-08 | 10 times 60 s fast, 5 of them with about 720 kB free | 240,001 samples, 0 lost, longest gap 4.9 ms, slow after 60 s |
| LOG-05 | 11 resets as power loss during fast logging | About 0.1 s lost each time, file readable |
| LOG-06 | 23 resets while files were reserved or removed | Existing flight unchanged. Up to 4 kB can stay occupied per interruption |
| LOG-07 | 800 kB free, 120 kB free | Warning; refused. Automatic arming logs slowly |
| LOG-10, FL-03 | False launch | Back to ARMED, no flight file |
| LOG-11 | CSV from the web page and from `tools/flightlog.py` | Identical |
| FL-12 | Reset in LAUNCH, ASCENT (2x), DESCENT (2x) | Same phase and file, running 0.25 s after app start. Gap up to 1.0 s; 2.0 s when the reset came right after launch, because the buffer was not written yet |
| ARM-02 | Automatic arming | 6.6 s after a reset |
| ARM-05 | WiFi | Off in flight, back about 1 s after landing |
| CFG-02 | Values below, on and above the limits of three settings | All correct |

Not tested yet: battery power, a real power cut, LEDs and buzzer, a sensor that fails, a damaged `conf.json`, USB plugged in while armed, and a real flight. Reserving the file causes gaps up to 50 ms in the first seconds after arming.
