# BeanOS telemetry dongle

The V6 receive side of the telemetry link (FSD 13.2, B28): a small ESP-IDF
app for an ESP32-S3 or ESP32-C3 board with native USB. It listens for the
SkyBean's ESP-NOW telemetry frames on the configured channel, checks length,
magic and CRC (the same `tel_logic.c` the craft compiles), applies the sender
filter, and bridges every good frame to the laptop as one line over USB-CDC.

The dongle decides nothing about the flight (TEL-02): the craft's flight logic
runs independently; the dongle receives, checks and prints. It also carries
questions of the ground station to the craft (see *Control* below).

## Line format

One line per good frame:

```
T <sender mac 12 hex> <payload 54 hex> <crc 4 hex>     (42 hex for a version 1 frame of older firmware)
```

- sender mac: the craft's ESP-NOW source address (its Wi-Fi MAC), lowercase hex
- payload: the frame without its CRC: 27 bytes for version 2, 21 for version 1, magic+version .. gebeurtenissen
  (FSD 13.2 table, little-endian fields)
- crc: the frame's own CRC-16/CCITT-FALSE field, so a bare serial monitor is
  enough to check a frame by hand

Informational and ack lines start with `#`. Frames that fail the length or CRC
check are counted in `stats` and never printed. `stats` also counts the frames
that were lost because USB could not keep up (`dropped`) and, with a key set,
the open frames that were refused (`open`).

## Commands

One per line over the USB serial console:

| command | meaning |
| --- | --- |
| `help` | the command list |
| `channel <1..13>` | listen channel; set it to the craft's `telemetry.channel` |
| `key <text>` | the craft's `telemetry.key`; `key` alone clears it |
| `mac <aa:bb:cc:dd:ee:ff>` | accept only this sender |
| `mac auto` | lock onto the first sender seen |
| `mac none` | accept any sender (default) |
| `stats` | rx counters, current settings and if control is ready |
| `R <number> <hex>` | a question for the craft, sent by the ground station |

channel, key and the sender filter live in NVS and survive a power cycle.

### Encryption

`lmk = SHA-256(telemetry.key)[0:16]`, derived with the same `tel_sha256.c`
the craft uses, so both sides agree. ESP-NOW decrypts an incoming frame only
when the sender's MAC is a registered peer with the right lmk, so **with a key
set, `mac` must name the craft** (the SkyBean's MAC is on its label / in the
web UI). With a key and `mac auto` or `mac none` it refuses every frame and says
so. Unencrypted frames (empty key on both sides) arrive without any peer
at all, and `mac auto` can then lock onto the craft on the first frame.

With a key set, the dongle refuses open broadcast frames: anyone can send those
with the craft's MAC. A message says so. If the craft has a key but no valid
`telemetry.dongle_mac`, it sends open frames and says so on its web page.

The craft refuses keys shorter than 8 or longer than 63 characters
(`telemetry.key` rule); the dongle warns but does not enforce.

## Control

With a key and the address of the craft set here, and the same key and the address of this dongle on
the craft, the ground station can do over the radio what it does over WiFi, except whole files
(B41). `stats` then says `# control ready`.

```
R <number> <hex of "METHOD path\nsession\nbody">
A <number> <part> <1: the last> <hex>        part 0 starts with the HTTP status, 2 bytes, low byte first
A <number> error <text>
```

One question at a time: a new one ends the wait for the one before. The messages over the air are in
`components/bean_telemetry/include/tel_link.h`. The dongle never repeats a command by itself after it
arrived. In a confirmed flight the craft does not answer.

## Build

IDF 6.0.1, the same install as the craft firmware (`~/esp/esp-idf-v6.0.1`):

```sh
. $IDF_PATH/export.sh
idf.py -B build_s3 set-target esp32s3 && idf.py -B build_s3 build
idf.py -B build_c3 set-target esp32c3 && idf.py -B build_c3 build
```

Flash with the stable by-id port, never ttyACMx/ttyUSBx:

```sh
ls /dev/serial/by-id/          # pick the board's by-id
idf.py -B build_s3 -p /dev/serial/by-id/<by-id> flash monitor
```

## Files

- `main/dongle_main.c` — the app: NVS settings, Wi-Fi/ESP-NOW init, the recv
  callback with the sender filter, the serial command loop
- `main/CMakeLists.txt` — compiles `dongle_main.c` together with the three pure
  files from `../components/bean_telemetry/` (`tel_logic.c`,
  `tel_sha256.c`, `tel_link.c`) by path, instead of depending on the `bean_telemetry`
  component, which would drag in the whole configuration stack (TEL-02)
- `sdkconfig.defaults` — the console is the chip's USB-Serial-JTAG on both
  targets, so the dongle is a pure USB device