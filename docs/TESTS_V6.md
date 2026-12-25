# V6 test results: telemetry on the device

Bench of 2026-12-25. SkyBean with the simulation build, dongle on an ESP32-S3 board, encrypted link, 5 Hz.

| Requirement | What was done | Result |
|---|---|---|
| TEL-01, B30 | Simulated flight, SkyBean joined to the home network (channel 11) before the start, dongle on channel 1 | 446 frames, none lost, from 0.5 s after the flight was confirmed until the landing. Before and after that the home network holds the radio, and the status says so |
| TEL-01, ARM-05 | Simulated flight in access point mode with a WiFi client connected | 480 frames, none lost, from arming to disarming. The access point was on the telemetry channel, went off in flight and came back after the landing |
| TEL-04 | Events in the frames | Drogue, back-up and main appear when the channel fires, not before |
| Disarm | 20 times arm and disarm | The disarmed frame was seen 20 times (13 before the fixes below) |
| TEL-08, B29 | SkyBean without `telemetry.dongle_mac`, dongle with a key | 22 open frames refused, with a message |
| Dongle commands | A line of 200 characters, a command typed slowly | Refused with a message, accepted |
| TEL-06, TEL-07 | `tools/groundstation.html` from a file, against the SkyBean | Login, arm and disarm work (disarm in 0.2 s) |

Found and fixed: a frame line is exactly one USB packet (64 bytes), so the laptop held every line back until the next
one, and the last one after a disarm until the next arming. The dongle now ends each transfer. The disarmed frame is
also sent three times.

Not tested: Web Serial in Chrome with the new dongle firmware, range (O16), the ESP32-C3 dongle (only built).
