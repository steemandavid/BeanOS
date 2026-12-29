# V4 test results

Dual deploy (drogue + main), FSD 256 to 265. What is verified now: the two-parachute decision
layer and the `flight.fl17` setting are PC tests (real C, 198 pass, 11 skipped), and the device
and the bench simulation both build clean. The bench flights themselves are not run yet, because
no SkyBean is connected; the way to run them is at the end of this file.

| Requirement | What is tested now | Result |
|---|---|---|
| FL-08 | The main below the set altitude for 300 ms. Altitude a setting, 15 to 500 m (50 until B43), default 150 m | PC: fires after 300 ms below, resets when it climbs back above. The altitude is read from the setting and clamped to the range |
| FL-09 | The main at least 2 s after the drogue, even with the top point below the set altitude | PC: refused at 1.9 s, due at 2.0 s. The drogue fire is the gate, without it the main never fires |
| FL-17 | Falling faster than 50 m/s, 3 s after the drogue, the main fires. Default off | PC: off by default; refused before 3 s and at exactly 50 m/s; fires at 80 m/s even above the set altitude (the drogue never opened) |
| FL-17 | The `flight.fl17` setting | PC: default false, true accepted, 0 / 1 / "true" / null / "false" all refused, no restart. Known in the page, the defaults and the help |
| 5.1 | Fast logging around the main, from 1 s before to 3 s after | Build only. The second before comes from the buffer, as V1 and V2 do for the drogue |
| FL-12, B20 | The pyros continue after a reset in flight | PC: an armed slot fires after a reset, a fired slot never again, not after an outage of more than 10 s, not below 15 m. RTC memory and timing: not tested |
| SAF-02, B21 | USB does not block a fire in a confirmed flight | PC: ignored when confirmed, refused otherwise |
| FL-21, B22 | The main after 3 s without a barometer under the drogue | PC: fires after 3 s at any height, not on short dropouts, never without the drogue |
| LOG-08, B23 | Fast logging around the main later than 60 s after launch | Build only |

To test on the device, without charges: a reset and a real voltage dip in every flight phase, while
measuring P0 to P3. No unexpected pulse, and never a second one on the same channel.

Not tested yet, and why: the bench flights need a SkyBean over USB, and none is connected. The
decision logic is on the PC (281 pass, 15 page tests skipped), and both builds are clean.

## The bench simulation

The simulation build gives a calculated rocket, so a whole flight runs over USB with no air. The
drag now follows the flight state the logic chose, not a fixed value:

| State | Drag model | About |
|---|---|---|
| coast after the top, and a drogue that did not open | `SIM_K_FREE` | 104 m/s falling |
| DROGUE (the drogue is up) | `SIM_K_DROGUE` | 10 m/s |
| MAIN (the main is up) | `SIM_K_MAIN` | 3.5 m/s |
| DESCENT (the V3 single chute) | `SIM_K_SINGLE` | 8.1 m/s, as before |

The flight state picks the drag; a new command does not. For a normal two-parachute flight the
craft drops at 10 m/s until the logic fires the main, then 3.5 m/s. For FL-17 the drogue is
treated as dead, the craft free-falls at 104 m/s, and the logic fires the main on speed alone.

Two console lines matter for this part (the `?` line now also shows `dead=`):

| Line | Meaning |
|---|---|
| `s thrust burn` | start a flight, e.g. `s 75 1.6`. A low, short one such as `s 60 0.3` is a false launch |
| `D` | toggle the drogue: `D` once means it did not open (the craft free-falls for FL-17), `D` again for a normal drogue. A fresh flight always starts with the drogue open |

To run them on the device, when one is connected:

1. Set `recovery` to `dual`, a `main_altitude_m` such as 150, and `flight.fl17` as wanted, through
   the page or `PUT /api/config`.
2. Arm with `a`. Start a flight with `s 75 1.6`. In the log, the drogue fires at the top and the
   main fires about 10 m around the set altitude, at least 2 s after the drogue. The rows are fast
   from 1 s before the main to 3 s after.
3. Set `flight.fl17` to true. Press `D` so the drogue does not open, then `s 75 1.6` again. The
   craft falls fast and the main fires on speed alone, well above the set altitude.

The two-parachute logic never fires more than one channel at a time (SAF-04) and never fires the
main twice (B20); those are on the PC as well.
