# V2 test results

2026-12-10, on the device over USB with the simulation build, unless noted. The normal build `a59e81f` was checked afterwards: page, settings and existing files.

| Test | Result |
|---|---|
| PC tests | 84 pass, 11 of them in a browser |
| 40,000 damaged settings files (PC, address sanitizer, before the limits on items and errors) | no memory errors |
| Settings file of V1 | converted, WiFi kept, old file in `conf.bak` |
| 35 values at and just outside the limits | same answer as on the PC |
| Passwords in `GET /api/config` | none |
| Changes while ARMED, ASCENT, DESCENT or LANDED | refused (409) |
| Launch threshold and log rates | used in the next flight without a restart |
| Live values per second | works at once |
| Host name, name of the own network | work after a restart |
| Result of a simulated flight | same as `tools/flightlog.py` |
| 60 resets during saving | 46 old, 14 new settings, never a damaged file |
| `conf.json` cut off, plain text or nested too deep | starts with the defaults, file kept as `conf.bad`, can be armed |
| `conf.json` with wrong values | only those get the default |
| Largest accepted and refused files | at least 45 kB of memory stays free |

Known: a reset during saving can leave space occupied on the flash, on average about 1 kB per reset in this test. No data is lost.

Not tested yet: a real power cut during saving, every setting one by one, the WiFi modes, the password of the own network, and the result of a long flight. The averaged battery voltage was checked on the LiPo on 2026-12-13: 30 mV low without USB (see `TESTS_V1.md`).
