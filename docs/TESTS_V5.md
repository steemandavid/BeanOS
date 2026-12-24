# V5 test results

Advanced actuation (FSD 13.1), the act layer of V5. What this increment verifies: the
per-channel decisions (ACT-01 to ACT-04, ACT-09) are PC tests over the real C, and the
flight task now derives the drogue and the main from the per-channel `act` config instead
of the removed `flight.recovery` fields. The device and the bench simulation both build
clean. The free actions, the backup and the servos are decided on the PC but not yet carried
out by the flight task (the next increment). The normal build runs on the device since 2026-12-23
(start-up check below); the bench flights themselves are not run yet.

| Requirement | What is tested now | Result |
|---|---|---|
| ACT-01 | Every channel gets a function (off, drogue, main, backup, free); the recovery functions only on P0 to P3 | PC: all 5^4 x 2^2 combinations accepted; the recovery functions are refused on a servo and accepted on a pyro channel |
| ACT-01 | The drogue and the main are read from the act config, not separate recovery fields | PC: `act_deploy` maps the six channel functions to the drogue (apogee slot) and the main; a main without a drogue is not a pyro flight; a recovery function on a servo is ignored; the first channel wins; free actions are not pyros. Device + sim: `bean_flight_load_settings` derives `recovery_single`/`dual` and the channels from the act group; both build clean |
| ACT-02 | A free action starts on one of six events, delay 0 to 60 s, minimum altitude 0 to 1000 m | PC: all six triggers fire at their crossing, the delay waits the full 60 s, the altitude is a floor (the descent trigger fires at/below it). Wiring into the flight task: not yet |
| ACT-03 | A free action only in a confirmed flight, at most once; a servo may move again after landing | PC: no action unconfirmed or on a false start, fired once and not again, a servo re-fires after landing, a pyro never fires on the ground. Wiring: not yet |
| ACT-04 | Recovery always wins over a free action; the backup is the recovery and is listed first | PC: the free action waits while the recovery is due, the backup is due at once on the first failure and cancelled on a recovery ok, a fired backup stays spent. The backup channel is not fired by the flight task yet (the generic fire-channel path is the next increment) |
| ACT-09 | No "motor" function (V8); out-of-range values are rejected | PC: 5 and -1 are refused, the five real functions are accepted |
| 13.1 | The flight task no longer reads the removed `flight.recovery` / `apogee_channel` / `main_channel` fields | Device + sim: the channels come from the act group, so a v4 config arms a pyro flight again (it armed a logger before the fix). Build only |

The drogue and the main fire exactly as before, through the same two-slot executor with the
same SAF gates: the drogue at the confirmed apogee, the main on its altitude decision (FL-08,
FL-09) or on speed (FL-17). This increment only changes where the channels come from: the act
config instead of the old recovery fields. Nothing about the firing, the interlocks or the
two-slot model changed.

Not tested yet, and why: the free actions, the backup and the servos are decided on the PC
but not carried out by the flight task yet (the next increment adds the generic fire-channel
path for the backup and the free actions on P0 to P3, and the servo glue; the servo pin drive
stays gated off until O2 and O15 are measured). The bench flights have not
been run on the device yet. The decision logic is on the PC (314 pass; the 15 page tests run in CI,
they need a browser), and both builds are clean.

## Start-up check on the device (2026-12-23)

Normal build `c460793` (IDF 6.0.1, not the simulation), flashed over USB. All four parts verified.

| Checked | Result |
|---|---|
| Start | No errors; external flash, BMP390 and BMI088 found, web page up, home network joined |
| Status | PRELAUNCH, disarmed, ready; "more than 20 degrees from vertical" |
| Existing settings file | Version 4 is live, the new settings are at their defaults and are listed in `config_warnings` |
| Outputs | P0 to P3, S0 and S1 all `off`; `auto_arm_on_boot` and `auto_arm_pyros` false |

Not tested: arming, any pyro output, a simulated flight, running on the battery.

## The bench simulation

The simulation build gives a calculated rocket, so a whole flight runs over USB with no air.
Now that the drogue and the main are read from the act config, set them there (not in the old
`flight.recovery` field, which no longer exists):

1. Set the act group through the page or `PUT /api/config`. For a two-parachute flight give
   one pyro channel the `drogue` function and another the `main` function (for example
   `p0 = drogue`, `p1 = main`), and set `flight.main_altitude_m` (50 to 500 m) and
   `flight.fl17` as wanted.
2. Arm with `a`. Start a flight with `s 75 1.6`. In the log, the drogue fires at the top and
   the main fires about 10 m around the set altitude, at least 2 s after the drogue.
3. For a single parachute, give only one pyro channel the `drogue` function (the rest off).
   The drogue fires at the top and the craft descends under it.
4. For FL-17, set `flight.fl17` to true and start the flight with `s`. Only after the flight has
   started, press `D` to mark the drogue dead: start() resets drogue_dead to 0, so a `D` sent before
   the start is wiped. The craft then falls fast and the main fires on speed alone.

If no pyro channel has the `drogue` function, the flight arms as a logger and the pyros never
arm. A `main` without a `drogue` is the same, because the main follows the drogue (FL-08).
