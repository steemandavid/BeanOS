# API Specification: Skybean Flight Logger
**Version:** 1.0.0
**Protocol:** HTTP/1.1 & WebSocket (RFC 6455)
**Base HTTP URL:** `http://<skybean-ip-or-hostname>` (SoftAP default: `192.168.4.1`, mDNS: `skybean.local`)
**WebSocket URL:** `ws://<skybean-ip-or-hostname>/ws`

---

## 1. Architecture Overview

Communication is split into two pathways:

* **Control channel (inbound):** REST-like HTTP requests. Responses confirm the command immediately.
* **Telemetry channel (outbound):** a single persistent WebSocket endpoint broadcasting live sensor data to all connected clients.

The web UI is a **single self-contained `index.html`** (no external assets). It runs in two modes:

* **Served from the device** at `http://<host>/` — API host is taken from `location.host`.
* **Opened locally** from `file://` during development — the user enters the device's IP/hostname in the connect bar (persisted in `localStorage`). The read endpoints carry `Access-Control-Allow-Origin: *` and `OPTIONS /api/*` answers CORS preflights, so a locally-opened page can read the device. A `file://` page has the origin `null`. It is a local tool (B27): after a login it can also send the privileged commands (§2.0).

### Sensor hardware

| Sensor | Bus | Role |
|--------|-----|------|
| **BMP390** | I²C | Barometer — pressure (Pa) and temperature (°C) |
| **BMI088** | I²C | IMU — acceleration (m/s²) and angular rate (rad/s), 3 axes |
| VBAT ADC | — | Battery voltage (mV), sampled by the battery monitor task |

The flight task reads the IMU at 400 Hz and the barometer at 100 Hz. The WebSocket shows its latest values at `bean_webui.sensor_update_hz` (default 5, 1 to 10).

---

## 2. HTTP Control API

### 2.0 Login for commands (SAF-11)

**SAF-11 (FSD 485):** commands that change the craft need a login, and a command that comes from a foreign page is refused. The login reuses the public WiFi password (already required to be non-default by SAF-07), so no one on the network can arm, change settings, delete logs or reboot without logging in.

* **`POST /api/login`** with body `{"password": "<wifi password>"}` → `200`:
  ```json
  {"session": "ab12cd34ef56ab12cd34ef56ab12cd34", "valid_ms": 300000}
  ```
  A fresh random 32-character hex token, valid for 5 minutes. One session at a time: a new login replaces the old token. The session lives in RAM only; a reboot ends it. Errors: `401 {"error":"wrong password"}`, `400` for a missing or unreadable JSON body. After 5 wrong passwords in a row every login gets `429` for 30 seconds; a session that already exists keeps working. An empty saved password (an open access point) never gives a login: then only `conf.json` on the USB stick can change the settings.
* **A logged-in request** sends the token as the header `X-Bean-Session: <token>`. A missing, wrong, or expired token is refused with `401 {"error":"login required"}`. The 5-minute window runs from the login; it is not extended on use.

**Login is required for:** `POST /api/arm`, `GET /api/armcode`, `POST /api/config`, `POST /api/config/reset`, `POST /api/config/restore`, `DELETE /api/logs`, `POST /api/reboot`, `POST /api/servo/test`, `POST /api/ota`.

**Stays open:** `POST /api/disarm` (SAF-05, the safe direction) and every other `GET` (status, logs, settings).

**Foreign pages are refused:** a request that carries an `Origin` header must point at the same host and port it arrives on (its own `Host` header), case-insensitive; otherwise the command is refused with `403 {"error":"commands from another page are refused"}`. An `Origin` that is too long (127 characters or more) is refused too. A request without an `Origin` header (curl, a ground station, a native app) is allowed and only needs the login. `Origin: null` (a `file://` page, such as `tools/groundstation.html`) is accepted as a local tool (B27), and still needs the login. The web UI served from the device matches its own host, so its `Origin` is accepted automatically.

**Over the radio (B41):** with `telemetry.key` and `telemetry.dongle_mac` set, every endpoint below also works through the dongle, with the same login and rules. Not possible there: `/api/ota`, `/api/logs/download` (`403`) and the WebSocket. In a confirmed flight the craft does not answer.

### 2.1 Get device status
* **Endpoint:** `GET /api/status`
* **Success Response (200 OK):**
  ```json
  {
    "armed": false,
    "flight_state": "PRELAUNCH",
    "ready": true,
    "mac": "D0:CF:13:09:B5:C0",
    "tilt": 2,
    "height_m": 0.3,
    "problems": "",
    "config_warnings": "",
    "config_needs_review": false,
    "restart_needed": false,
    "slow_only": false,
    "free_kb": 1936,
    "max_height_m": 0,
    "longest_gap_us": 4561,
    "missed_samples": 0,
    "dropped_records": 0,
    "battery_mv": 4120,
    "usb_powered": true,
    "charging": false,
    "ota_confirm_pending": false,
    "telemetry_problem": "",
    "uptime_ms": 123456,
    "sound": 2,
    "sound_at_ms": 123750,
    "fw_version": "6686859",
    "idf_version": "v6.0.1",
    "free_heap": 78000
  }
  ```
  * `flight_state`: `PRELAUNCH`, `ARMED`, `LAUNCH` (not confirmed yet), `ASCENT`, `DESCENT` or `LANDED`; with drogue and main functions the sequence is `ASCENT`, `DROGUE` (under the first parachute), `MAIN` (under the second) and then `LANDED` (FSD 256-265, §2.6). **Clients must tolerate unknown values.**
  * `mac`: the address of the craft, also the sender of its radio frames. `tilt`: degrees from vertical. `height_m`: above the ground.
  * `sound`, `sound_at_ms`: the next sound of the buzzer, or the one that plays now, and its start on the clock of `uptime_ms`. 0: none. The numbers are under [Radio frame](../../docs/DATA_FORMATS.md#radio-frame).
  * `ready`: arming is possible. `problems`: text with every fault and warning, empty when there are none.
  * `config_warnings`: what the device changed in `conf.json` at the start. Empty again after saving.
  * `config_needs_review`: the settings were repaired or could not be read. Arming is refused until they are checked and saved (`POST /api/config`, also with only `{"config_version":4}`). `problems` then gives the reason.
  * `restart_needed`: saved settings wait for a restart.
  * `slow_only`: armed automatically with less than 150 kB free, so only slow logging.
  * `ota_confirm_pending`: after a firmware update (V7), auto-arm is suppressed until the settings are saved successfully once (B32). A successful `POST /api/config` clears it.
  * `telemetry_problem`: why telemetry is not sent as set (wrong channel, a key without a dongle MAC), empty when all is well or telemetry is off.
  * `longest_gap_us`, `missed_samples`, `dropped_records`: since arming.
  * `battery_mv`: `-1` until the first measurement.

### 2.2 Arm / disarm the logger
* **Endpoints:** `POST /api/arm`, `POST /api/disarm`
* **Body:** none, or `{"code": N}` for a pyro arm (see SAF-12 below).
* **Success Response (200 OK):** the full status object (§2.1) reflecting the new state.
* **Errors:** `409` `{"error":"reason"}` when arming is refused or not possible in this state.
* `disarm` also works after a launch that is not confirmed yet. After a landing it makes the device ready for the next flight. In a confirmed flight, including under the parachutes (`DROGUE`, `MAIN`), it is refused.
* **Recovery flights:** one `POST /api/arm` arms all the pyro channels (the drogue, the main and any back-ups); the SAF-07 and SAF-12 gates apply once, for the arm as a whole.

**SAF-11 (FSD 485) is checked first:** every `POST /api/arm` needs a login (§2.0) and must come from the device's own page, so a `401`/`403` refusal precedes the SAF-07 and SAF-12 checks below. Disarm stays open.

**SAF-07 — public WiFi password must be changed (FSD 481):** arming the pyros over the web is refused while the public SoftAP password is still the factory default `skybean123`, so anyone on the network cannot arm them. A `POST /api/arm` in that state is refused with `409 {"error":"change the public WiFi password before arming the pyros"}` — the SAF-12 arm-code step is not even reached. Change `bean_webui.wifi.ap.password` in the settings first (it must be 8 to 63 characters) and restart: until then the access point still uses the old password, and the arm is refused with `409 {"error":"restart the device first, the WiFi still uses the old password"}`. This gate is checked before SAF-12.

**SAF-12 — 4-digit arm code for pyros (FSD 486):** arming the pyros is a two-step action. A `POST /api/arm` with no code is refused with `409 {"error":"arm code required"}`. The operator then fetches a fresh code, reads it on the craft, and posts it back:

1. `GET /api/armcode` (login required, §2.0) → `200 {"code": N, "valid_ms": 60000}` — displays a fresh 4-digit code (1000..9999). A new request supersedes the old code. A code works once and allows 5 attempts, so ask for a fresh one after a refusal.
2. `POST /api/arm` with `{"code": N}` → `200` status on success, or `409 {"error":"arm code wrong or expired"}` when the code is wrong, out of range, or past its 60 s window.

* **Logger flights** (no pyros): a `POST /api/arm` with no code already succeeds, so this stays one-click.
* **Disarm is always one-click** — no code, no second step (SAF-05).

### 2.3 List flight logs
* **Endpoint:** `GET /api/logs`
* **Success Response (200 OK):**
  ```json
  {"files":[
    {"name":"flight_001.bin","size":135936,"active":false},
    {"name":"events.txt","size":1153,"active":false}
  ]}
  ```
  * Lists flights, the event list and `log_*.csv` files of older firmware.

### 2.4 Download a log
* **Endpoint:** `GET /api/logs/download?name=<file>[&format=csv]`
* **Success Response (200 OK):** chunked stream with `Content-Disposition: attachment`. `format=csv` converts a flight, with the same result as `tools/flightlog.py`.
* **Errors:** `400` invalid name (only `[A-Za-z0-9._-]`, no leading dot, < 32 chars), `404` no such file, `409` unless the state is `PRELAUNCH` or `LANDED`: reading a log would hold up a disarm. When the device is armed during a download, the connection closes and the file is incomplete.

### 2.5 Flight result
* **Endpoint:** `GET /api/logs/summary?name=flight_NNN.bin`
* **Success Response (200 OK):**
  ```json
  {"max_height_m":312.4,"apogee_s":7.9,"max_accel_ms2":98.1,"accel_limited":false,
   "landed":true,"duration_s":68.0,"landing_speed_ms":5.2}
  ```
  * Height: the estimate up to the detected highest point, so without the pressure pulse of the ejection. Acceleration: the measured vector while the motor burns, 9.8 at rest.
  * Landing speed: barometer, over the last 4 s before touchdown. `duration_s` and `landing_speed_ms` are missing when `landed` is false.
  * `tools/flightlog.py` gives the same values.
* **Errors:** `400` invalid name, `404` no such file, `409` unless the state is `PRELAUNCH` or `LANDED`, `500` no flight in this file.

### 2.5.1 Delete a log
* **Endpoint:** `DELETE /api/logs?name=<file>`
* **Login:** required (§2.0).
* **Success Response (200 OK):** `{"deleted":true}`
* **Errors:** `401` login required, `403` foreign page, `400` invalid name, `404` no such file, `409 Conflict` `{"error":"log file is active"}` when the logger holds the file open.

### 2.6 Settings
The rules are in `components/bean_context/config_rules.c`, the defaults in `default.json`. Settings change only in `PRELAUNCH`; otherwise the answer is `409` `{"error":"reason"}`.

* **`GET /api/config[?download=1]`**: all settings, **without passwords**. With `download=1` as a file that can be imported again.
* **`GET /api/config/rules`**: list with `path`, `type` (`bool`, `number`, `option`, `text`, `hostname`, `password`), `restart` and, where they apply, `default`, `min`, `max`, `whole`, `options`. A password has `set` (present or not) and no default.
* **`POST /api/config[?check=1]`**: any part of the settings, or a whole file, up to 16 kB, 400 items and 8 levels. At most 25 errors and 25 notes are listed. Settings that are missing keep their value, so do passwords. With one error nothing changes. With `check=1` nothing is saved.
* **`POST /api/config/reset`**: all defaults, including WiFi.
* **`POST /api/config/restore[?check=1]`**: the settings from before the last save (`conf.bak`). `404` when there are none.

The three `POST` requests need a login (§2.0) and must come from the device's own page; the two `GET`s stay open. They answer `200`, or `400` when there are errors:
```json
{"ok":false,"saved":false,"restart":false,
 "errors":[{"path":"flight.launch_accel_g","text":"must be a number from 1.5 to 5"}],
 "changes":[{"path":"flight.imu_fast_hz","from":400,"to":200},{"path":"bean_webui.wifi.sta.password"}],
 "notes":["bean_battery.low_voltage has a new name"],
 "warnings":["more than one drogue: only the first channel fires, make the other a back-up"]}
```
* `restart`: a change works after a restart (WiFi, host name, web page on or off). The rest works immediately, or from the next arming.
* `changes` never contains a password, only its path.
* `warnings`: conflicting but allowed combinations (ACT-08), for example two drogues without a back-up function. They never block saving.
* Other failures give plain text: `400` no readable JSON, `500` not saved.

`config_version` is the layout of the file, now 4. Version 4 moves the parachutes to the `act` group: every channel (P0 to P3, S0, S1) gets a `function`, and the old `flight.recovery`, `flight.apogee_channel` and `flight.main_channel` are gone. A version 3 file is converted: `"single"` becomes a drogue, `"dual"` a drogue and a main, and `"logger"` leaves everything off. A file without a version counts as version 1: old names are converted, and settings that no longer exist give a note. In a file of the present version an unknown name is an error, because it is probably a typing mistake.

#### WiFi mode (`bean_webui.wifi.mode`)
| Value | Behavior |
|---|---|
| `"ap"` | Access point only (field default without infrastructure). |
| `"apsta"` | AP always on **and** join the configured `wifi.sta` network (default). |
| `"sta"` | Join the configured network; if it cannot be joined after ~5 attempts the device automatically starts its AP as a fallback so it stays reachable in the field (STA keeps retrying up to 10 attempts total). |

A mode requiring STA with an empty `sta.ssid` falls back to `"ap"` with a warning.

#### Channel functions (`act.<channel>.function`)
| Function | Behavior |
|---|---|
| `"off"` | The channel does nothing (default on all channels). |
| `"drogue"` | The drogue parachute: fires at the highest point and the flight enters `DROGUE` (P0 to P3). |
| `"main"` | The main parachute: fires when the estimated altitude is below `flight.main_altitude_m` for 300 ms and at least 2 s after the drogue, and the flight enters `MAIN` (P0 to P3). |
| `"backup"` | A back-up of the drogue or the main parachute (ACT-10). It always fires: 1 s after that parachute fired or should have fired, also when that parachute opened. `act.<channel>.backup_of` says which one: `"drogue"` (default) or `"main"`. The trigger, delay and minimum altitude of the channel are not used. |
| `"free"` | A free action: it starts at its trigger moment, after its delay, only in a confirmed flight and at most once (ACT-02, ACT-03). S0 and S1 take `"off"` or `"free"` only. |

* `flight.main_altitude_m`: the height below which the main opens, 15 to 500 m, default 150 (FL-08, B43). Below 40 m the answer has a warning.
* `signals.leds`, `signals.buzzer`: lights and buzzer on or off, default on. With the buzzer off, the battery warnings and the sounds after landing stay on (B44).
* The main follows the drogue at least 2 s later, even if the highest point is below the set altitude (FL-09, FSD 257). Parachutes fire in sequence, never at the same time (SAF-04).
* `act.<channel>.trigger`: `start`, `burnout`, `apogee`, `altitude_up`, `altitude_down`, and on S0 and S1 also `landing` (default `apogee`, `landing` on S0 and S1). `act.<channel>.delay_s`: 0 to 60 s after that moment. `act.<channel>.min_altitude_m`: 0 to 1000 m, the action does not start below it.
* On S0 and S1 (ACT-05): `act.<channel>.rest_us` and `act.<channel>.active_us` are the rest and active pulse widths, 500 to 2500 µs; `act.<channel>.motion_ms` is 50 to 10000, how long a move takes. Before start the servo rests; after a restart in flight a servo that already moved does not return (ACT-06).
* Conflicting but allowed combinations give a warning, not an error (ACT-08): two or more drogues without a back-up function, two or more mains without a back-up function, a back-up without a drogue or a main, or a main without a drogue (it never fires).
* A back-up of the main needs a channel with the `"main"` function; without one the setting is refused with an error. After landing no back-up fires either.
* A pyro flight is any flight in which a pyro channel has a function, a free action alone included (SAF-03, David 2026-12-24). Then arming needs the arm code, is refused more than 20 degrees from vertical, and the device disarms itself when it is laid down. A main still follows the drogue (FL-08): a main without a drogue is armed but never fires, and the settings warn about it.
* No pyro fires after landing: the landing disarms every pyro. The trigger `landing` is therefore only accepted on S0 and S1; on P0 to P3 it is an error.
* Recovery has the right of way over a free action (ACT-04): a free action waits while the drogue, the main or a back-up fire is pending. The drogue, the main, a back-up and the free actions fire one after another, never two at once (SAF-04).
* The device cannot see whether a charge opened a parachute. That is why a back-up always fires (David, 2026-12-24): a second charge in an open bay does no harm, a missing back-up when the parachute did not open does. FL-17 stays as it is: a drogue that did not open makes the main fire on speed.
* A free action on S0 and S1 is carried out as a decision: the servo layer allows the move in a confirmed flight (once per flight; after a restart in flight a moved servo does not return, ACT-06). With the servo pin drive gated off (O2 and O15, FSD 13.1) no pulse reaches the pins yet, but the decision is logged; the web-UI servo test (§2.7.1) works in `PRELAUNCH`.
* Logging is fast until 3 s after the highest point, slow under the drogue, and fast again from 1 s before to 3 s after the main (FSD 295-303).

### 2.7 Restart
* **Endpoint:** `POST /api/reboot`
* **Login:** required (§2.0); a reboot is a command, so it needs a login and must come from the device's own page.
* **Success Response (200 OK):** `{"rebooting":true}` — the device restarts ~1.5 s later. Used to apply saved WiFi settings in the field.

### 2.7.1 Servo test (ACT-07)
* **Endpoint:** `POST /api/servo/test?slot=0|1`
* **Login:** required (§2.0): moving a servo is a command, so it needs a login and must come from the device's own page.
* **Success Response (200 OK):** `{"tested":true}` — the servo moves to its active position (`act.s<slot>.active_us`) and returns to its rest position (`act.s<slot>.rest_us`) after `act.s<slot>.motion_ms`.
* **Errors:** `401` login required, `403` foreign page, `400` missing or invalid slot (it must be `0` or `1`), `409` `{"error":"the servo test runs before arming only"}` when the device is not in `PRELAUNCH` (ACT-07 allows the test only before arming), `500` when the test could not be started.
* While the servo pin drive is gated off (FSD 703, open questions O2 and O15) no pulse reaches the pins; the device logs what would happen. The test is safe to use while those are open.

### 2.7.2 Firmware update over the network (V7, OTA)
* **Endpoint:** `POST /api/ota`
* **Login:** required (§2.0), like every command: an update needs a login and must come from the device's own page, so `401`/`403` refusals come first.
* **Body:** the raw update file: the app image, then a fixed 64-byte ECDSA P-256 signature (raw `r||s`) behind it. The build machine makes it with `tools/sign_ota.py sign build/BeanOS.bin` (see `docs/SETUP.md`); the page has an upload button for the signed file. The craft checks the image header (ESP32-S3 magic and chip id) and the signature against the public key compiled into the firmware (B31), before anything becomes bootable.
* **Gates (OTA-03):** the update runs only in `PRELAUNCH` (the same lock as the settings) and on a battery of at least 3700 mV. A fault of a sensor, the storage or the settings does not refuse the update: the new firmware checks them at its first start and goes back to the old one when they fail (OTA-05). A refusal gives `409 {"error":"reason"}`. With USB connected the battery cannot be measured (the reading is about 4.55 V), so there the voltage limit does not work; a power cut leaves the old firmware bootable. The lock is checked again per chunk, so an arm that arrives while the body is still being received aborts the upload and nothing becomes bootable.
* **Ask first:** `POST /api/ota?check=1` without a body gives `200 {"ready":true}`, or the refusal that the upload would get. Use it before every upload: a refusal in the middle of a large body closes the connection, and many clients then never show the reason.
* **Success Response (200 OK):** `{"updated":true,"rebooting":true}` — the device restarts ~1.5 s later and boots the new firmware from the now-inactive slot. Rollback is on (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`): if the new firmware never marks itself valid, the bootloader returns to the old slot (OTA-05).
* **Errors:** `401` login required, `403` foreign page, `409` armed or battery too low, `400` empty upload or one too small to hold a signature, `400` "this image is not an ESP32-S3 app image" (bad magic or chip id), `400` "the signature does not match the firmware key", `413` the image is too large for the firmware slot (1.9 MB), `500` no free slot or verification failed.
* **What stays as it was (OTA-06, OTA-07):** the active slot is never written while uploading, so a power cut at any moment leaves the old firmware bootable; conf.json and the flight logs live on the external flash and are not touched. After an update, auto-arm is suppressed until the settings are saved successfully once (`ota_confirm_pending` in `/api/status`, B32).
* **Downgrades (B33):** any correctly signed image is accepted, older ones included. After a downgrade the config version check may refuse a newer config file; reset the settings in that case.
* The craft never fetches anything from the internet (OTA-02): the file is uploaded over the device's own network, by the page or a ground station. The dongle stays a USB-flash device; `/api/ota` is craft-only.

### 2.8 CORS preflight
* **Endpoint:** `OPTIONS /api/*`
* **Response (200 OK, no body)** with:
  ```
  Access-Control-Allow-Origin: *
  Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS
  Access-Control-Allow-Headers: Content-Type, X-Bean-Session
  ```
  Every `/api` response (including errors) also carries `Access-Control-Allow-Origin: *` once, **except** the login, the arm code and the SAF-11 refusals (`401`, `403`, `429`). Those have no such header, so a foreign page cannot read them. A `file://` page does get them: its `Origin: null` is answered with `Access-Control-Allow-Origin: null` (B27).

### 2.9 Request bodies
The server handles one request at a time. A body that arrives too slowly is refused and the connection is closed, so it cannot hold up a disarm. After a refusal the server reads at most 16 kB of an unread body, and closes the connection when there is more.

---

## 3. WebSocket Streaming Protocol (`/ws`)

Push-only telemetry; the device ignores inbound data frames (all commands go over HTTP) and closes the connection after a frame larger than 128 bytes. It also closes a connection on which sending fails; the client should connect again. The number of concurrent clients is bounded by the HTTP server's socket pool (6 sockets shared with regular HTTP requests) — treat **2 concurrent telemetry clients** as the practical design limit.

One JSON text frame per sample tick (default 5 Hz):

```json
{"t":123456,"p":101325.20,"tc":24.51,
 "ax":0.12,"ay":-0.03,"az":9.81,
 "gx":0.001,"gy":0.002,"gz":0.000,
 "h":0.2,"tilt":1.5,"vbat":4120,"armed":false,"state":"PRELAUNCH","snd":[0,0]}
```

* `t` (int): milliseconds since boot (same clock as log timestamps and `uptime_ms`).
* `p` (float): pressure in Pa. `tc` (float): temperature in °C.
* `ax..az` (float): acceleration in m/s². `gx..gz` (float): angular rate in rad/s.
* `h` (float): height above the ground in m. `tilt` (float): degrees from vertical.
* `vbat` (int): battery millivolts (`-1` until first sample).
* `armed` (bool) / `state` (string): same semantics as `/api/status`.
* `snd`: the next sound, `[number, start]`, as `sound` and `sound_at_ms` in `/api/status`.
* On sensor read errors the previous (stale) values are re-sent; the device logs the condition.

---

## 4. Flight files

`flight_NNN.bin`: a header of 80 bytes, then records with a checksum. `components/bean_flight/include/flight_log.h` describes them. During a flight the file is called `flight_NNN.tmp` and has its maximum size. It gets its real size and name after landing, or at the next start when the power went off.

The CSV has one row per IMU sample. `begrensd` is 1 when a value is at the limit of the sensor.

`events.txt`: one line per event, with the seconds since the start of the device.

---

## 5. Client Implementation Rules

* **Reconnection:** expect sudden drops (WiFi loss, device reset, flight). Reconnect the WebSocket with backoff and re-fetch `/api/status` after reconnecting.
* **Timestamps:** all device timestamps are milliseconds since boot, not wall-clock time.
* **State changes from other clients:** arm/disarm can happen from any client; the telemetry stream carries `armed`/`state`, so UIs should reconcile against it.
* **USB MSC exclusivity:** when the device boots into USB mass-storage mode the web UI (and this API) is not running.
