# Safety

An igniter that fires at the wrong moment can blind, burn or kill. A parachute that does not open turns a rocket into a
projectile. Read this page completely before you connect anything to P0 to P3.

## What has not been proven

- **No parachute opened by the SkyBean in a real flight.** There were two real flights (2026-12-28, 23 and 31 m) with nothing
  connected to the outputs. The decision for the drogue came 0.1 to 0.2 s after the highest point. Both rockets came down
  without an open parachute, because the delay of the motor was too long for them.
- **No measured pyro pulse.** The outputs have not been measured with an instrument, a load or an igniter.
- **No measured start-up behaviour of the pins.** The firmware drives the four outputs low as its first action. What the
  pins do in the short time before that is not measured, and it is not known if the board has pull-down resistors.
- **No check of the igniter.** The board has no known way to measure if an igniter is connected or intact.
- **No test of the battery under load.** It is not known if the supplied 220 mAh cell can fire an igniter without a restart
  of the device. The firmware is made to survive such a restart, but that was tested with resets, not with a real voltage
  drop.
- **The radio range** has not been measured.

So first fly as a **logger**, with a recovery that does not depend on the SkyBean. Then make **shadow flights**: set the
parachute functions, connect no igniter, and compare the decisions in the log with what really happened. Only then
consider an igniter, and keep an independent back-up.

## Rules

1. **Use a mechanical switch** that breaks the circuit of the igniters or the battery. Arming in software or over WiFi is
   an extra lock, never a replacement.
2. Connect charges only with the device **off** and the switch **open**.
3. Close the switch only when the rocket stands upright on the pad.
4. Order on the pad: rocket upright, switch closed, arm the recovery, check the signal, and only then connect the igniter of
   the motor.
5. Only the people who are needed stand at the pad while arming.
6. No launch? Wait at least 60 seconds, remove the igniter of the motor where you can, disarm, and only then lay the rocket
   down.
7. After landing, treat every charge as live. "Pulse sent" does not prove that a charge went off. Switch the device off
   before you touch one.
8. Test pyro outputs first with an LED and a resistor, then with a lamp, and only then with an igniter, outdoors, without
   an ejection charge and with nobody near.
9. Never fly a [simulation build](SETUP.md#simulation-build). It prints `SIMULATION BUILD, DO NOT FLY` at the start.
10. Do not leave the device running on its battery unattended. Check a LiPo that went below 3.0 V for swelling and heat
    before you charge it.

## Locks in the firmware

| Lock | Rule |
|---|---|
| A flight must be confirmed | Nothing fires before the rocket has passed 15 m, or gave a long enough push when the barometer fails |
| Arm code | Arming a pyro flight from a page needs a login and a 4-digit code that expires after 60 seconds. The page does not ask about the mechanical switch: checking it is up to you |
| Factory password | A pyro flight cannot be armed from a page while the WiFi password is still `skybean123` |
| Upright | A pyro flight cannot be armed more than 20° from vertical |
| Laid down | The device disarms itself when an armed rocket lies more than 45° from vertical, still, for 5 seconds |
| Automatic arming | Off by default. Pyros need a second setting, and 30 seconds still and upright |
| One at a time | Two channels never fire together, and each channel fires once per flight |
| On the ground | No pyro fires after landing |
| Restart in flight | The pyros stay armed and the flight goes on. After a full power loss, or more than 10 seconds off, they stay disarmed |
| Control over the radio | Only with a telemetry key and the address of the dongle. The same login and code as over WiFi; a recorded command never works again |
| Commands in flight | The device accepts none, also no disarm, from the confirmation of the flight until landing |
| Damaged settings | No pyro can be armed until you have checked and saved them |

Disarming needs no login and no code. It works before launch and in the seconds after launch detection, until the flight is
confirmed.

Any function on P0 to P3 makes it a pyro flight with all these locks, also a free action without a parachute.

## Behaviour that may surprise you

- **A back-up always fires**, one second after the parachute it backs up, also when that parachute opened well. The device
  cannot see if a parachute opened.
- **A low main leaves little time.** The main can be set down to 15 m. In a simulated flight with 15 m it fired at 12 m, falling
  at 10 m/s: about a second before the ground. Below 40 m the settings warn, but nothing stops you.
- **With the lights and the buzzer off, nothing on the device shows that it is armed.** Only the battery warnings and the
  sounds after landing always stay on. The ground station warns before arming.
- **A main without a drogue never fires**, because the main waits for the drogue. The settings warn about it.
- **If the barometer fails under the drogue for 3 seconds, the main fires at any height.** Drifting far is better than
  landing at the speed of the drogue.
- **USB power does not stop you from arming.** What keeps the outputs quiet on the bench is that no flight is confirmed.
  Never work on a device with charges connected, with or without a cable.
- **After a flight in which pyros fired you must restart the device** before it can be armed again.

## Rules of clubs and authorities

The design takes the Tripoli Unified Safety Code 2.0 and the NAR high power code of 2012 into account: arming within 20° of vertical,
disarming before the rocket is laid down, recovery active before the motor igniter is connected. **That is not an
approval.** The rules about arming by radio differ and change. Ask your club and the person responsible for the range, and
follow the law of your country. A SkyBean is one system: a flight that needs two independent recovery systems needs a second
device with its own battery, switch and charges.
