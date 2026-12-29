# User guide

From a new SkyBean Nano to a logged flight. Read [Safety](SAFETY.md) first when you plan to connect anything to P0 to P3.

## 1. Two ways to start

The device has no button. What it does depends on how it gets its power:

| Power | What happens |
|---|---|
| Battery | Normal mode: a short melody, then the web page starts |
| USB to a computer | After about 8 seconds more it becomes a **USB stick** with your flights and settings. Both lights blink soft white. It does not log and has no web page |
| USB while a program reads the serial port | Normal mode, with the web page. For work on the bench |

It leaves stick mode when USB has been gone for 2 seconds. Eject the stick on the computer first.

## 2. Connect

1. Switch the device on with its battery. Check the [polarity](HARDWARE.md#battery) before the first time.
2. Join the WiFi network **Skybean-XXXX** with your phone or laptop. The password is `skybean123`.
3. Open **http://192.168.4.1** or http://skybean.local.

<img src="images/web-page.png" alt="The web page of the device on a phone" width="280">

You now see the status, live sensor values, the settings, and the flights on the device.

**Change the password first**: Settings, own network, password. Save and restart. This password is also the login for
arming, settings, deleting and updates. The device refuses to arm pyros from a page as long as it is the factory password.

At home the device can join your own network too. Fill in *Network to join*. Its own network stays on, so it always works on
the field.

You can do everything on this page from a phone. On a laptop the [ground station](GROUND_STATION.md) shows more.

## 3. Choose what it does

**As a logger** nothing needs to be set. The defaults are right for small and large rockets.

**With parachutes** you give each pyro channel a function:

| Function | Fires |
|---|---|
| Drogue | At the highest point. Also use this for a single parachute |
| Main | Below the set height, 150 m by default (15 to 500 m, with a warning below 40 m), and at least 2 s after the drogue |
| Back-up | Always, 1 s after the parachute it backs up |
| Free action | At the moment you choose: launch, burnout, highest point, or a height on the way up or down. With an optional delay |

The page shows the result in plain words, such as "P1 main at 150 m". Check that text before each flight. Every setting is
explained in [Settings](CONFIGURATION.md).

> The servo outputs S0 and S1 can be set up, but this firmware does not drive them yet.

## 4. Mount it

- The **long side of the board** lies along the rocket, with the **two LEDs towards the nose** and the **USB and battery connectors towards the tail**. The other way round, pyros cannot be armed.
- Fix it well. It may not move in the rocket.
- The barometer needs vent holes in the electronics bay, and must be away from ejection gas.
- Click the antenna on and secure its cable.

More in [Hardware](HARDWARE.md#mounting).

## 5. Before the flight

1. Charge the battery. Arming is refused below 3.5 V, and an update over WiFi below 3.7 V.
2. Delete old flights when the page says that less than 1.2 MB is free. Download them first.
3. Put the rocket on the pad and connect.
4. Check the status: `PRELAUNCH`, ready, no problems, and the plan in plain words.
5. Press **Arm**.

**A logger** is armed with one press after the login. **A flight with pyros** asks for the login and a 4-digit code that is
shown to you. Nobody asks about your mechanical switch any more: check it yourself. The rocket must stand within 20° of vertical, nose up.

Listen: one beep every 2 seconds means armed as a logger. **Three fast beeps mean that the pyros are armed.**

### Arming without a phone

With *Arm automatically* on, the device arms itself after switching on, when the ground level has been stable for 3 seconds. Parachutes
need a second setting, and are armed only after 30 seconds still and upright. Disarming by hand stops automatic arming until the next start.

## 6. In flight

There is nothing to do. The device detects the launch, keeps the 3 seconds before it, and confirms the flight at 15 m. Then WiFi goes off, and
comes back after landing. With telemetry on, the radio keeps sending to your laptop.

A knock or a false start is no problem: without 15 m of height within 4 seconds it goes back to `ARMED`.

## 7. After the flight

1. Follow the sound. The device first beeps the **height in meters**, digit by digit: 3 beeps, one long beep, 5 beeps is 305 m. It
   repeats this every 30 seconds, with a search signal of three rising tones in between.
2. **Treat every charge as live** until you have checked it. Switch the device off before you touch one.
3. Connect again and look at the result: highest point, acceleration, flight time and landing speed.
4. Download the flight as CSV.
5. Press **Ready for next flight**, or switch the device off. If pyros have fired, a restart is needed before you can arm again.

*Ready for next flight* only works after a detected landing. After a false start there was no landing, so there is nothing to press: the device is
still armed, or has disarmed itself when you laid it down.

### Getting the files

| Way | How |
|---|---|
| Web page | *Flight logs*: download as CSV or as the original file |
| Ground station | Tab *Logs*: several files at once |
| USB stick | Copy `flight_001.bin`, then `python3 tools/flightlog.py flight_001.bin` makes the CSV, and `flight_001.settings.json` with the settings of that flight |

Every flight gets a new number, also after you delete all flights. `events.txt` shows the number of the next one after each arming.

The memory holds about 14 flights of a small model rocket or 4 of a large rocket with two parachutes. Nothing is deleted by itself.

## Lights and sounds

**Light 1** shows the flight:

| Light 1 | Sound | Meaning |
|---|---|---|
| Blue | none | Waiting, not armed |
| Yellow, blinking slowly | 1 beep every 2 s | Armed as a logger |
| Red and yellow in turn | 3 fast beeps every 2 s | **Armed with pyros** |
| Orange | A short tune at the launch, the highest point and each parachute | In flight |
| White flashes | Height, then a search signal | Landed |
| | Two falling tones | Disarmed |
| Red | Low tone every 5 s | A fault, or arming was refused. The page says why |

**Light 2** shows the battery: green is good, yellow is below 3.5 V, red is below 3.3 V. Both limits are settings.

| Battery signal | Meaning |
|---|---|
| 2 short low beeps every 5 s | Low, charge it |
| Sharp tone, fast on and off | Critical. The device switches itself off after 20 s to protect the cell |

The battery makes no sound while armed or in flight, and the device never switches itself off then. With USB connected there are no battery signals.

Saving the settings gives four rising tones.

You can switch off the lights (to save the battery) and the buzzer in the [settings](CONFIGURATION.md#lights-and-sound-signals). The battery warnings and the sounds after landing always stay on, so you can still find the rocket.

Both lights blinking soft white: USB stick. Both lights red at the start: something could not start.

After switching itself off the device wakes up when you connect USB, or when you take the battery off and on again.

## Updating the firmware

1. Get or make a **signed** file, see [Signing firmware](SETUP.md#signing-updates).
2. On the web page or in the ground station (Configuration, Maintenance) choose *Choose signed image…*. It takes about 25 seconds, and
   the page hardly responds in that time.
3. The device restarts, tests itself, and goes back to the old version if that fails.
4. **Save the settings once.** Until then automatic arming stays off.

Flights and settings stay as they are. An update is only possible before arming.

## When something is wrong

| Problem | Cause and solution |
|---|---|
| No WiFi network | It is a USB stick now: unplug USB. Or it is in flight. Or the web page is off in the settings: set `bean_webui.enabled` to `true` in `conf.json` on the stick |
| "ground level not ready" | Keep the rocket still for a few seconds |
| "more than 20 degrees from vertical" | A warning for a logger, a refusal for a flight with pyros. Put the rocket upright: the LEDs up, the connectors down |
| "battery below 3.5 V" | Charge it |
| "less than 1.2 MB free" | A warning: only a very long flight may not fit. Below 150 kB arming is refused |
| "pyros cannot be armed: already fired or not working" | Restart the device |
| "settings were damaged or repaired" | Check the settings and save them |
| "change the public WiFi password" | Set your own password, save and restart |
| Too many wrong passwords | Wait 30 seconds |
| Forgot the WiFi password | Open `conf.json` on the USB stick. It is stored there as text |
| Nothing works after a change of the settings | Delete `conf.json` on the stick for the defaults, or rename `conf.bak` to `conf.json` for the previous settings |
| The battery shows 4.5 V on USB | Normal. On USB the battery cannot be measured |
| "telemetry: on channel 11, not 1, because of a WiFi network" | Your home network pulls the radio to its own channel. Set the telemetry channel and the dongle to that channel, or ignore it: in flight the device uses its own channel |

`events.txt` on the device lists every start, arming, refusal, decision and landing.
