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
* **Opened locally** from `file://` during development — the user enters the device's IP/hostname in the connect bar (persisted in `localStorage`). All `/api` responses carry `Access-Control-Allow-Origin: *` and `OPTIONS /api/*` answers CORS preflights, so a locally-opened page can talk to the device.

### Sensor hardware

| Sensor | Bus | Role |
|--------|-----|------|
| **BMP390** | I²C | Barometer — pressure (Pa) and temperature (°C) |
| **BMI088** | I²C | IMU — acceleration (m/s²) and angular rate (rad/s), 3 axes |
| VBAT ADC | — | Battery voltage (mV), sampled by the battery monitor task |

The flight task reads the IMU at 400 Hz and the barometer at 100 Hz. The WebSocket shows its latest values at `bean_webui.sensor_update_hz` (default 5, 1 to 10).

---

## 2. HTTP Control API

### 2.1 Get device status
* **Endpoint:** `GET /api/status`
* **Success Response (200 OK):**
  ```json
  {
    "armed": false,
    "flight_state": "PRELAUNCH",
    "ready": true,
    "problems": "",
    "config_warnings": "",
    "slow_only": false,
    "free_kb": 1936,
    "max_height_m": 0,
    "longest_gap_us": 4561,
    "missed_samples": 0,
    "dropped_records": 0,
    "battery_mv": 4120,
    "usb_powered": true,
    "charging": false,
    "uptime_ms": 123456,
    "fw_version": "6686859",
    "idf_version": "v6.0.1",
    "free_heap": 78000
  }
  ```
  * `flight_state`: `PRELAUNCH`, `ARMED`, `LAUNCH` (not confirmed yet), `ASCENT`, `DESCENT` or `LANDED`. **Clients must tolerate unknown values.**
  * `ready`: arming is possible. `problems`: text with every fault and warning, empty when there are none.
  * `config_warnings`: values of `conf.json` that were replaced.
  * `slow_only`: armed automatically with less than 150 kB free, so only slow logging.
  * `longest_gap_us`, `missed_samples`, `dropped_records`: since arming.
  * `battery_mv`: `-1` until the first measurement.

### 2.2 Arm / disarm the logger
* **Endpoints:** `POST /api/arm`, `POST /api/disarm`
* **Body:** none.
* **Success Response (200 OK):** the full status object (§2.1) reflecting the new state.
* **Errors:** `409` `{"error":"reason"}` when arming is refused or not possible in this state.
* `disarm` also works after a launch that is not confirmed yet. After a landing it makes the device ready for the next flight. In a confirmed flight it is refused.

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
* **Errors:** `400` invalid name (only `[A-Za-z0-9._-]`, no leading dot, < 32 chars), `404` no such file.

### 2.5 Delete a log
* **Endpoint:** `DELETE /api/logs?name=<file>`
* **Success Response (200 OK):** `{"deleted":true}`
* **Errors:** `400` invalid name, `404` no such file, `409 Conflict` `{"error":"log file is active"}` when the logger holds the file open.

### 2.6 Read / update device configuration
* **Endpoint:** `GET /api/config`
* **Success Response (200 OK):** the full live configuration tree (contents of `conf.json` merged over firmware defaults). Note: includes the WiFi credentials in plain text.

* **Endpoint:** `POST /api/config`
* **Request body:** a JSON object with any subset of the configuration tree, e.g.:
  ```json
  {"bean_webui":{"wifi":{"sta":{"enabled":true,"ssid":"MyNet","password":"secret"}}}}
  ```
  Values are deep-merged into the live config: unknown keys are ignored, type mismatches keep the current value. On change the result is persisted to `conf.json`. Body limit 4 KB. Most settings (WiFi, sample rate) take effect **after reboot** (see §2.7).
* **Success Response (200 OK):** `{"updated":3,"ignored":0,"type_mismatches":0,"out_of_range":0}`. A number outside its limits is replaced by the default
* **Errors:** `400` missing/oversized body or invalid JSON, `409` while armed or in flight, `500` persist failure.

#### WiFi mode (`bean_webui.wifi.mode`)
| Value | Behavior |
|---|---|
| `"ap"` | Access point only (field default without infrastructure). |
| `"apsta"` | AP always on **and** join the configured `wifi.sta` network (default). |
| `"sta"` | Join the configured network; if it cannot be joined after ~5 attempts the device automatically starts its AP as a fallback so it stays reachable in the field (STA keeps retrying up to 10 attempts total). |

A mode requiring STA with an empty `sta.ssid` falls back to `"ap"` with a warning.

### 2.7 Reboot
* **Endpoint:** `POST /api/reboot`
* **Success Response (200 OK):** `{"rebooting":true}` — the device restarts ~0.5 s later. Used to apply saved WiFi settings in the field.

### 2.8 CORS preflight
* **Endpoint:** `OPTIONS /api/*`
* **Response (200 OK, no body)** with:
  ```
  Access-Control-Allow-Origin: *
  Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS
  Access-Control-Allow-Headers: Content-Type
  ```
  Every `/api` response (including errors) also carries `Access-Control-Allow-Origin: *`.

---

## 3. WebSocket Streaming Protocol (`/ws`)

Push-only telemetry; the device ignores inbound data frames (all commands go over HTTP). The number of concurrent clients is bounded by the HTTP server's socket pool (6 sockets shared with regular HTTP requests) — treat **2 concurrent telemetry clients** as the practical design limit.

One JSON text frame per sample tick (default 5 Hz):

```json
{"t":123456,"p":101325.20,"tc":24.51,
 "ax":0.12,"ay":-0.03,"az":9.81,
 "gx":0.001,"gy":0.002,"gz":0.000,
 "h":0.2,"tilt":1.5,"vbat":4120,"armed":false,"state":"PRELAUNCH"}
```

* `t` (int): milliseconds since boot (same clock as log timestamps and `uptime_ms`).
* `p` (float): pressure in Pa. `tc` (float): temperature in °C.
* `ax..az` (float): acceleration in m/s². `gx..gz` (float): angular rate in rad/s.
* `h` (float): height above the ground in m. `tilt` (float): degrees from vertical.
* `vbat` (int): battery millivolts (`-1` until first sample).
* `armed` (bool) / `state` (string): same semantics as `/api/status`.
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
