# Building and flashing

## What you need

- **ESP-IDF 6.0.1.** With 5.5 the project builds, but the live data on the web page stays empty.
- Python 3, and `pip install cryptography` for signing updates.
- For the PC tests: see [PC tests](../tests/host/README.md).

## Build

```bash
git clone --recursive -b develop https://github.com/steemandavid/BeanOS.git
cd BeanOS
. ~/esp/esp-idf-v6.0.1/export.sh        # the place of your own ESP-IDF
idf.py build
```

Already cloned without `--recursive`? `git submodule update --init --recursive` gets the driver of the barometer.

`sdkconfig` is part of the repository, so nothing has to be configured. Two settings matter and must stay:

| Setting | Why |
|---|---|
| `CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB` | With 16 KB, WiFi pushes the flight code out of the cache and samples are missed |
| `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` | Goes back to the old firmware when an update fails |

**VS Code:** install the extension of Espressif, run *ESP-IDF: Configure ESP-IDF extension* and *Add VS Code Configuration Folder* from the command palette, and build.

## Flash over USB

Find the port by its fixed name. The numbers of `/dev/ttyACM0` and the like change when you plug a board in again.

```bash
ls /dev/serial/by-id/
idf.py -p /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_<MAC>-if00 flash
```

With several ESP32 boards connected, compare the MAC in the name first.

**The device becomes a USB stick** about 12 s after it gets USB power, and then has no serial port. Unplug it for about 5 s, plug it in again, and start within 8 s. It leaves stick mode only after USB power has been
gone for 2 s. Switching the port off from the PC may not help, because many PCs keep the 5 V on.

To avoid that race, start this first and then plug it in. It waits for the port and leaves the chip ready to flash:

```bash
P=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_<MAC>-if00
until [ -w "$P" ] && esptool -p "$P" --chip esp32s3 --before default-reset --after no-reset flash-id; do sleep 0.1; done
```

A device in stick mode does not show its MAC (its USB serial number is `123456`); the kernel log (`journalctl -k`) shows it just before the switch.

**Keep it in normal mode on USB** by reading the serial port from the start, for example with `idf.py monitor`. The web page then works while the cable is in.

**Stays in download mode after flashing?** Unplug it and plug it in again, or use `--after watchdog-reset` with esptool.

USB flashing always works, also when an update over WiFi went wrong. It starts the first firmware slot again.

## Signing updates

An update over WiFi needs a signature. **The public key in this repository belongs to the maintainer of this fork.** To install your own builds over WiFi, make your own key once:

```bash
python3 tools/sign_ota.py keygen
```

- The private key goes to `~/.bean-ota/ota_private_key.pem`. `BEAN_OTA_KEYDIR` chooses another folder.
- The public key goes to `components/bean_ota/include/ota_public_key.h`. Commit that file in your fork.
- **Flash the first build with your key over USB.** From then on the device accepts your updates, and only yours.
- **Make a back-up of the private key and never commit it.** Without it you can only update over USB.

For each update:

```bash
idf.py build
python3 tools/sign_ota.py sign build/BeanOS.bin -o BeanOS-ota.bin
python3 tools/sign_ota.py verify BeanOS-ota.bin
```

Upload `BeanOS-ota.bin` from the web page or the ground station. With a script: log in with `POST /api/login`, then `POST /api/ota` with the file as the raw body and the header `X-Bean-Session`. Details are in the
[Web API](../components/bean_webui/api.md), §2.7.2.

## Simulation build

This build calculates a rocket on the device, so a whole flight runs on your desk. Sensors, logging, WiFi and telemetry are real. No pyro or servo pin is driven.

> **Never fly it, and never leave it on the device.** Flash the normal build when you are done.

```bash
idf.py -B build_sim -D BEAN_FLIGHT_SIM=1 -D BEAN_BATTERY_SIM=1 -D BEAN_PYRO_SIM=1 -D BEAN_SERVO_SIM=1 build
idf.py -B build_sim -p <port> flash monitor
```

Give all four `-D` options with **every** command for this folder that builds. Commands in the serial monitor, each followed by Enter:

| Command | Effect |
|---|---|
| `a`, `d` | Arm, disarm |
| `s 75 1.6` | Fly: thrust in m/s² and burn time in s. `s 60 0.3` is a false start |
| `?` | Status. The last word shows the pyros: S safe, A armed, F fired |
| `D` | After the start: the drogue does not open |
| `b 3400`, `b -1` | Set the battery voltage in mV, back to the real one |
| `u 0`, `u 1`, `u -1` | Pretend battery, pretend USB, back to the real pin |
| `q` | Battery state |
| `r`, `p` | Restart, crash |
| `n` | Treat the next restart as a power loss |
| `l`, `x <file>` | List the files, delete one |
| `f <kB>` | Fill the memory |
| `E` | **Erase the memory with all flights** and restart |

The simulated rocket always stands upright, so you can arm it while it lies on the desk.

## Bench program

`tools/bench` is a separate program that measures the speed of the flash and the noise of the sensors. It does not touch the flights or the pyro outputs.

## Before you commit

```bash
./format.sh                                      # clang-format 18
cd tests/host && python3 -m unittest             # in a shell without the ESP-IDF environment
```

Inside the ESP-IDF environment `python3` is another one, and the browser tests are skipped without an error.

`.github/workflows/ci_checks.yaml` checks the format, runs the PC tests and builds the firmware and the dongle. It also fails when a build changes `sdkconfig`.
