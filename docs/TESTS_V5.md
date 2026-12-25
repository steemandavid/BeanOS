# V5 test results

Advanced actuation (FSD 13.1), the act layer of V5. What is verified where:

- PC tests over the real C: the per-channel decisions (ACT-01 to ACT-04, ACT-09, `test_act.py`), one pyro
  slot per channel (`test_pyro.py`), the servo decisions (ACT-05/06/07, `test_servo.py`) and whole flights
  over the act layer, the glue and the pyro slots together (`test_act_run.py`).
- On the device: nothing of part 5 yet. The normal build of part 4 ran since 2026-12-23, and the bench
  flights of 2026-12-24 flew the drogue and the main from the act config (see below). Part 5 is built for
  the device and for the bench simulation, not flashed.

| Requirement | What is tested | Result |
|---|---|---|
| ACT-01 | Every channel gets a function (off, drogue, main, backup, free); the recovery functions only on P0 to P3 | PC: all 5^4 x 2^2 combinations accepted; the recovery functions are refused on a servo and accepted on a pyro channel |
| ACT-01 | The drogue and the main are read from the act config, not separate recovery fields | PC: `act_deploy` maps the six channel functions to the drogue (apogee slot) and the main; a main without a drogue is no deploy; a recovery function on a servo is ignored; the first channel wins. Device, bench 2026-12-24 (part 4 build): a two-parachute flight armed and flew from the act config |
| ACT-01 | Every combination flies | PC (`test_act_run.py`): all 2500 combinations through a whole flight. Only the free actions on pyro channels fire, each once, and only when one of P0 to P3 is the drogue. A back-up that is not needed never fires |
| ACT-02 | A free action starts on one of six events, delay 0 to 60 s, minimum altitude 0 to 1000 m | PC (`test_act.py`): all six triggers fire at their crossing, the delay waits the full 60 s, the altitude is a floor (the descent trigger fires at/below it). PC (`test_act_run.py`): the delay runs in the act layer, so the executor gets none; start, burnout, apogee and a height while falling each fire their own channel; below the floor nothing fires |
| ACT-03 | A free action only in a confirmed flight, at most once; a servo may move again after landing | PC (`test_act.py`): no action unconfirmed or on a false start, fired once and not again, a servo re-fires after landing, a pyro never fires on the ground. PC (`test_act_run.py`): nothing is asked before the confirmation or after a false launch, the channel fires once, nothing is asked when the flight task forbids it (a restart without a fresh height), nothing fires after landing, also not with the `landing` trigger |
| ACT-04 | Recovery always wins over a free action; a back-up counts as recovery | PC (`test_act.py`): the free action waits while the recovery is due, a back-up is the recovery and is listed first. PC (`test_act_run.py`): a free action is not asked while a recovery fire is pending, nor while a back-up still has to fire; it follows the back-up |
| ACT-10 | A back-up always fires, 1 s after the parachute it backs up (`backup_of`: drogue or main) | PC (`test_act.py`): due 1.000 s after the drogue fired, also when it fired and opened, once; a back-up of the main follows the main and ignores the drogue, and the other way round; two back-ups of one parachute both fire; nothing before its parachute; the delay setting of the channel does not change the second; an out-of-range `backup_of` is rejected; a landing inside the back-up's second cancels it (B26: no pyro after landing). PC (`test_act_run.py`): the back-up pulse starts 1 s after the drogue pulse, also when the drogue could not fire, counted from the pulse and not from when the flight task noticed it; a free action waits for the back-up and fires after it; a restart in flight recovers a drogue back-up. PC (`test_config.py`): a back-up of the main without a main is an error, bad values are refused, a repaired file gets the default |
| ACT-08 | The page warns about conflicting settings | PC (`test_config.py`): two drogues or two mains without a back-up function, a back-up without a drogue or a main, a main without a drogue ("a main parachute without a drogue never fires"), and a back-up of the drogue without a drogue ("a back-up of the drogue without a drogue never fires") give their warning. The page shows what each channel does |
| ACT-09 | No "motor" function (V8 was cancelled, B34 2026-12-25: it never comes); out-of-range values are rejected | PC: 5 and -1 are refused, the five real functions are accepted |
| SAF-03 | Every gate of a pyro fire, also for a back-up and a free action | PC (`test_pyro.py`): a back-up and a free action have no apogee gate (the flight decided the moment) and need armed, recovery set, confirmed and not fired before. PC (`test_act_run.py`): a free action alone is a pyro flight and fires; with the recovery gate closed every ask is refused for good; a final refusal is asked once, a busy executor is asked again, a pending request is polled and never asked twice, a disarm cancels a fire that waits. Device code, not PC tested: every gate of FSD 8 (arm code, tilt, laid down, switch confirmation) applies to such a flight |
| SAF-04 | One fire per channel per session, one channel at a time | PC (`test_pyro.py`): one slot per channel, so two slots can no longer aim at one channel; every slot fires once; a spent channel refuses the arm when the flight needs it. One channel at a time is the single fire task that handles one request after another: device code, not PC tested |
| FL-12 | Pyros continue after a reset in flight, a fired channel never fires again | PC (`test_pyro.py`): every slot resumes, a fired slot stays fired, nothing after an outage of more than 10 s. PC (`test_act_run.py`): a free action that fired is not repeated, one that was still waiting continues, nothing fires after a long outage |
| 13.1 | The flight task no longer reads the removed `flight.recovery` / `apogee_channel` / `main_channel` fields | Device + sim: the channels come from the act group, so a v4 config arms a pyro flight again. Bench 2026-12-24 |
| ACT-05 | Servo rest and active positions (pulse 500 to 2500 µs), motion time (50 to 10000 ms) | PC (`test_servo.py`): the pulse is clamped to the hardware window, the motion time to 50..10000 ms, the six settings accept their defaults and refuse out-of-range values. PC (`test_page.py`): the six settings are on the page. Device: built, not flashed |
| ACT-06 | The servo rests before start; after a restart in flight a moved servo does not return | PC (`test_servo.py`): a fresh session rests at the configured rest position, a moved servo holds its active position, a restart in flight commands nothing and ignores the moved latch until the next session. PC (`test_act_run.py`): a new session rests the servos again; a restart in flight refuses every move |
| ACT-07 | A servo test from the web UI, only in PRELAUNCH | PC (`test_servo.py`): allowed in PRELAUNCH, refused in flight and after landing; the test goes to the active position and returns after the motion time. PC (`test_web_auth.py`): the endpoint needs a login. Device: built, not flashed |
| Servos | A free action on S0 and S1 is carried out | PC (`test_act_run.py`): in a confirmed flight each free servo moves once, the gate also opens after landing, and a restart in flight refuses the move. Built, not flashed; with the pin drive gated off (O2/O15) no pulse reaches the pins |

The drogue and the main fire exactly as before: the drogue at the confirmed apogee, the main on its
altitude decision (FL-08, FL-09) or on speed (FL-17). The executor changed from two fixed slots to one
slot per pyro channel, and the one-at-a-time mutex became the single fire task. That part is device code
and is not flashed: the bench flights of 2026-12-24 ran the part 4 build.

Not tested yet, and why:

- **On the device:** nothing of part 5. It needs the simulation build on the SkyBean and someone to stand
  it upright for arming. The procedure is below.
- **A back-up on the device:** built since David's decision of 2026-12-24 (ACT-10) and not run on the
  device. It is step 8 below.
- **A free action on the servos:** carried out as a decision and PC-tested (above), but the servo pin
  drive stays gated off until O2 and O15 are measured, so no pulse reaches the pins. The bench check
  waits for that; the web-UI servo test (`POST /api/servo/test?slot=0|1`) then only logs what would
  happen.
- **The code between the flight states and the act events** (`act_on_event`, `poll_actions` and the rest
  in `bean_flight.c`): device code. The PC tests feed the events as that code derives them.
  Since 2026-12-25 `test_firmware.py` also flies this code itself on the PC.

## Start-up check on the device (2026-12-23)

Normal build `c460793` (IDF 6.0.1, not the simulation), flashed over USB. All four parts verified.

| Checked | Result |
|---|---|
| Start | No errors; external flash, BMP390 and BMI088 found, web page up, home network joined |
| Status | PRELAUNCH, disarmed, ready; "more than 20 degrees from vertical" |
| Existing settings file | Version 4 is live, the new settings are at their defaults and are listed in `config_warnings` |
| Outputs | P0 to P3, S0 and S1 all `off`; `auto_arm_on_boot` and `auto_arm_pyros` false |

Not tested: arming, any pyro output, a simulated flight, running on the battery.

## Simulated flights with resets on the device (2026-12-25)

Simulation build, `p0 = drogue`, `p1 = main` at 150 m, `p2 = backup` of the drogue, `p3 = free` with `altitude_down` and
200 m. The simulation also keeps the device upright and drives no pin. Highest point 439 m.

| Flight | Result |
|---|---|
| No reset | P0 at the top, P2 1.0 s later, P3 at 199.7 m, P1 at 146.5 m, landing detected (steps 5 and 8 below, the back-up of the main not) |
| Reset while the back-up waits, under the drogue, while climbing, under the main; a crash under the drogue; two resets within 1.5 s | Every channel fired once, P3 at 199 to 200 m and P1 at 146 to 147 m. The flight went on about 1.2 s after the reset |
| Power loss under the drogue (RTC memory ignored) | All pyros safe, `PRELAUNCH`, the log was recovered |

Not shown: that the RTC memory survives a real voltage dip.

## The bench simulation

The simulation build gives a calculated rocket, so a whole flight runs over USB with no air. The
executor answers `USB` instead of driving a pin, on USB and on the battery: the simulation build cannot drive
a pyro pin at all (until the review of 2026-12-25 it could on the battery).
Set the functions in the act group (not in the old `flight.recovery` field, which no longer exists). The
device must stand within 20 degrees of vertical to arm a pyro flight.

1. Set the act group through the page or the API. For a two-parachute flight give one pyro channel the
   `drogue` function and another the `main` function (for example `p0 = drogue`, `p1 = main`), and set
   `flight.main_altitude_m` (50 to 500 m) and `flight.fl17` as wanted.
2. Arm with `a`. Start a flight with `s 75 1.6`. In the log, the drogue fires at the top and the main
   fires about 10 m around the set altitude, at least 2 s after the drogue. **Done 2026-12-24** with the
   part 4 build: 439 m, main at about 139.5 m of 150 (`flight_002.bin`).
3. For a single parachute, give only one pyro channel the `drogue` function (the rest off).
4. For FL-17, set `flight.fl17` to true and start the flight with `s`. Only after the flight has
   started, press `D` to mark the drogue dead: start() resets drogue_dead to 0, so a `D` sent before
   the start is wiped. **Done 2026-12-24**: the main fired on speed alone (`flight_003.bin`).
5. **A free action (part 5, not run yet).** `p0 = drogue`, `p2 = free` with `apogee` and 0 s, `p3 = free`
   with `altitude_down` and 200 m. Arm, `s 75 1.6`, poll `?`. Expected: P0 fires at the top, P2 right
   after the drogue pulse, P3 when the height falls through 200 m. The `?` line ends in `pyro=` with one
   letter per channel: S safe, A armed, F fired. Armed it reads `pyro=ASSS`; afterwards
   `pyro=FSFF`, because P1 has no function and is never armed.
6. **Nothing on the ground (part 5, not run yet).** Fly any pyro flight. After the landing every channel is S again (`pyro=SSSS` after a disarm) and the log has no fire after the landing. The trigger `landing` cannot be set on a pyro channel: the page and the API refuse it (B26).
7. **A free action alone is a pyro flight (B25, not run yet).** Only `p2 = free`. Arming is that of a pyro flight: it needs the arm code, it is refused more than 20 degrees from vertical, and the LED shows the pyro-armed signal. After arming `pyro=SSAS`. Fly: P2 fires at its trigger. Without the device upright, arming is refused.
8. **A back-up (ACT-10, not run yet).** `p0 = drogue`, `p1 = main`, `p2 = backup` of the drogue (the
   default), `p3 = backup` of the main. Arm, `s 75 1.6`, poll `?`. Expected: P0 at the top, P2 about 1 s
   after the P0 pulse started, P1 about 10 m around the set altitude, P3 about 1 s after the P1 pulse.
   Two pulses never overlap: with the standard pulse of 1000 ms the back-up starts as the first pulse
   ends. Afterwards `pyro=FFFF`. The page shows "P2: back-up of the drogue, 1 s later" and the same for
   P3 with the main. Setting a back-up of the main without a main channel is refused on saving.

A `main` without a `drogue` arms as a pyro flight (B25) but never fires, because the main follows the drogue
(FL-08). The page warns about it on saving and again before arming.
