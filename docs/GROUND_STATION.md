# Ground station

`tools/groundstation.html` is one file. Copy it to a laptop and open it from disk. No installation, no internet.

| Browser | WiFi to the craft | Dongle |
|---|---|---|
| Chrome, Edge (Windows, Linux) | yes | yes |
| Firefox | yes | no, it has no Web Serial |

It uses two links. **WiFi** works on the ground: settings, arming, downloads. The **dongle** receives the radio in flight. The craft sends only from
arming to disarming, so before arming the dongle shows nothing.

![Configuration](images/gs-config.png)

*All pictures here show simulated data.*

## Set it up once

1. Flash an ESP32-S3 or ESP32-C3 board with the [dongle firmware](../dongle/README.md).
2. Join the WiFi of the craft. Open the page, click **WiFi to the craft** in the bar, enter `192.168.4.1` and connect.
3. *Configuration*, *Radio*: switch telemetry on and choose a channel. Save and restart the craft.
4. Set the dongle to the same channel, with the button on the *Arming* tab, or with the command `channel <number>` in a serial monitor. It remembers the channel.
5. Click **Radio** in the bar, *Connect dongle*, and choose the port. Only one program at a time can use that port.

For encrypted frames, set a key and the address of the dongle on the craft, and the key and the address of the craft on the dongle. See the
[dongle guide](../dongle/README.md#encryption).

## The bar

Always visible: phase, armed or not, WiFi, age of the radio data, battery, recording, and **Disarm**. Old data turns grey and shows its age. When the
craft does not answer, it says *may be ARMED* rather than the last known state.

## The tabs

### 1. Configuration

Left: the rocket class with the normal descent speeds, what will happen in this flight in plain words, and warnings. Right: all [settings](CONFIGURATION.md)
in groups. *Maintenance* has the restart, the firmware update and the screen: dark, or black on white for a field in the sun.

The rocket class and its speeds stay on the laptop. They are estimates and only matter for the verdict in flight. Change them to fit your rocket.

### 2. Arming

![Arming](images/gs-arming.png)

A list of eight points gives **GO** or **NO-GO**: craft ready, upright, battery, memory, settings, telemetry, dongle and recording. The list only warns. The
craft itself decides about arming.

After arming, wait for *Radio frames arriving, safe to walk away*. The radio cannot be tested before that.

**Record to a file** before the flight. All frames stay in memory anyway, but a file also survives a closed browser.

### 3. Flight

![Flight](images/gs-flight.png)

The page jumps here once, at launch. The verdict is the worst rule that applies:

| Verdict | When |
|---|---|
| **NOMINAL** | Nothing below applies |
| **CHECK** | Descent speed outside the normal range, outside the band of the simulation for more than 1 s, tilt above 30° in the climb, a storage fault or settings warning, a restart in flight, more than 20 % lost packets, or the last packet is older than 3 s |
| **PROBLEM** | A sensor fault, a parachute that did not fire when it should or had not fired at the landing, falling more than 1.5 times too fast, or falling faster than 10 m/s for 2 s before the craft saw the highest point |
| **NO DATA** | No packet for 10 s |

The verdict informs you. It never sends anything to the craft.

The 3D rocket turns with the craft. There is no compass, so the direction it points to can drift. After a gap in the measurements the orientation is unknown until landing.

**Compare with** draws a height, an earlier recording, or an OpenRocket simulation in the charts.

### 4. Post-flight

![After the flight](images/gs-postflight.png)

**Charges first.** Every pyro channel of which it is not certain that it fired shows *charge may be LIVE*, also when data is missing. *Not used* appears only when the page read the settings while this craft was armed or after its landing; otherwise the settings are not proven, and the verdict says so with CHECK. *Pulse sent* only means that there was a pulse.

Then the results of the radio, next to those from the log of the craft and of the simulation. Here you also download the data and play a recording.

### 5. Logs

All files on the craft. Select several to download or delete. The list shows which files this browser has already downloaded. A file counts as downloaded only when it
arrived completely, but the page cannot see whether the browser really kept it. Look in the download folder before you delete a flight from the craft.

## OpenRocket

1. Run the simulation in OpenRocket and save the `.ork` file. Or export a CSV with *Include field descriptions* on.
2. On the tab *Flight*, choose *an OpenRocket simulation*.
3. Set the width of the band. It starts at 15 % on both sides.

The page finds the columns in every language of OpenRocket 24.12 and converts units. The simulation stays on the laptop and never goes to the craft.
It was compared with OpenRocket itself, not yet with a real flight of the SkyBean.

## Good to know

- WiFi goes off in flight. The bar calls that normal, and it comes back after landing.
- The height in the radio frame stops at 3276 m. The log on the craft does not have that limit.
- On USB power the battery cannot be measured, so the list shows NO for the battery.
- Two live connections at the same time, such as this page and a phone, is the practical limit of the craft.
- The page locks on to one sender. *Release the sender* in the connections panel lets it follow another craft.
