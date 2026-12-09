# Flight logic tests on the PC

`components/bean_flight/flight_logic.c` has no hardware dependency, so the same code runs here (FL-14). Needs only `gcc` and Python 3.

    cd tests/host && python3 -m unittest -v test_flights test_simulated test_log test_storage

- `test_flights.py` replays 34 real logs. A change may not make the result worse.
- `test_simulated.py` covers small rockets, sensor faults, false launches, restarts and each protection separately.
- `test_log.py` covers the log format, the ring buffer and the CSV of device and PC.
- `test_storage.py` cuts the power at every flash step while the file list changes.
- `export_flights.py` rebuilds `data/flights.json.gz`.

The flight data comes from [AerospaceNU/rocket-flight-data](https://github.com/AerospaceNU/rocket-flight-data), commit `406faa7`, GPL-3.0. It is resampled and shortened. The reference apogee is a parabola through the barometer data before ejection, so it is not fully independent of the logic.
