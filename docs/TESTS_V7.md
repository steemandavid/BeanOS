# V7 test results

Firmware updates over the network (FSD 13.3, OTA-01 to OTA-08, decisions B31 to B33). What is verified where:

- PC tests over the real C: the upload split, the r||s to DER encoding and the image-header checks run the
  same source the device runs (`bean_ota_verify.c`, compiled here with `gcc` and driven over `ctypes`,
  `test_ota.py`), the signing tool with its keys in a temp directory, and whole uploads against the fake
  device, which verifies the real ECDSA signature against the committed public header.
- On the device (2026-12-25 bench, David's go-ahead): the two-slot build was flashed to the SkyBean craft
  (MAC D0:CF:13:09:B5:C0) and the OTA round-trip ran on real hardware. Results per requirement below; the
  remaining bench items (rollback, power cuts) are at the bottom.

| Requirement | What is tested | Result |
|---|---|---|
| OTA-01 | Two firmware places of 1.9 MB, no layout change via USB | The partition table already had `app0`/`app1` (commit 16b0651, the V1 layout); the current firmware is 1,183,392 bytes and fits both places. PC: the build produces both slots' worth of image and the `otadata` initial blob |
| OTA-02 | The user uploads a signed file; the device never fetches anything from the internet | PC (`test_ota.py`): `POST /api/ota` against the fake device accepts a signed upload (`{"updated":true,"rebooting":true}`) and refuses a tampered one. There is no code path that pulls from a network; the upload comes over the device's own network. **Device bench 2026-12-25:** a signed upload of the clean build returned 200 `{"updated":true,"rebooting":true}` and the craft rebooted into the new slot |
| OTA-03 | Update only in `PRELAUNCH`, battery at least 3700 mV, all pyro outputs off | PC (`test_ota.py`): an upload while armed is refused with 409 (the fake device applies the same pre-launch gate as the device). **Device bench 2026-12-25:** an upload while ARMED was refused with 409 "settings can only change before arming". Still device-code-only: the battery gate and the per-chunk `config_locked` re-check that aborts an upload when an arm arrives mid-body |
| OTA-04 | Only a complete file, for this hardware, with a valid signature | PC (`test_ota.py`, the same C as the device): short uploads refused, a bad magic refused (sticky), a wrong chip id refused, a commit failure propagates and sticks; a tampered signature and a signature from a foreign key are refused with 400; the r||s to DER encoding matches the `cryptography` DER for random keys, including the high-bit pad cases; the signing tool refuses a foreign image and a mismatched key. **Device bench 2026-12-25:** a tampered signature was refused with 400 "the signature does not match the firmware key" |
| OTA-05 | A firmware that does not start cleanly rolls back to the old one | Device mechanism: `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`; the new firmware marks itself valid after its self-test, the bootloader returns to the old place otherwise. Verified in the IDF 6.0.1 bootloader source (FSD 13.3), not PC tested. Bench item below |
| OTA-06 | A power cut during an update always leaves a working device | Device mechanism: the active place is never written while uploading and `otadata` changes only after the whole file is verified, so the old firmware boots at any moment. Bench item below |
| OTA-07 | Config and flights survive; after an update the device does not auto-arm until the settings are confirmed (B32) | PC (`test_ota.py`): after an upload the status shows `ota_confirm_pending` true, and a successful `POST /api/config` clears it (the fake device mirrors `save_and_use` clearing the flag); the web page shows the warning while it is pending. **Device bench 2026-12-25:** the NVS one-shot flag round-trips across the reboot (pending true after the update, false after a config save; verified on both round-trips) |
| OTA-08 | USB flashing stays possible and stays the recovery route | `idf.py flash` writes `ota_data_initial.bin` to otadata (checked in `flasher_args.json`), so USB always boots app0 again. Procedure: `docs/SETUP.md` |
| B31 | App-level ECDSA P-256 signing | PC (`test_ota.py`): keygen refuses to overwrite an existing key and writes the private key chmod 600; sign/verify round-trip; the public header the device compiles against is the one the tests verify against; a foreign key's signature is refused. The private key lives outside the repo (`~/.bean-ota/`, `BEAN_OTA_KEYDIR` overrides) and is never committed |
| B33 | Downgrades are allowed and documented | Any correctly signed image is accepted, older ones included; the config version check then refuses a newer config, and the user can reset the settings. Documented in `components/bean_webui/api.md` §2.7.2 and FSD 13.3 |
| SAF-11 | The update is a command: login required, foreign pages refused | PC (`test_web_auth.py`): `h_ota_upload` is among the nine privilege-gated handlers; an upload without the session is refused |

The PC tests found two real bugs in `bean_ota_verify.c` while they ran, both fixed before the commit:

- `bean_ota_rs_to_der` wrote the DER INTEGER length byte without counting the 0x00 high-bit pad prefix, so
  any signature component with its high bit set produced an invalid DER that the verifier would refuse.
- `bean_ota_split_feed` consumed the first 16 bytes of the stream for the header check but never committed
  them, so the reassembled image would have been missing its first 16 bytes. That would have broken every
  OTA upload on the device.

Both were caught precisely because the tests compile and run the same C source the device runs.

The bench session then found two more real bugs, both in the device-side code the PC tests cannot reach
(commit `c9da66e`): the Mbed TLS 4.0 legacy MD API needs `mbedtls_md_init()` + `mbedtls_md_starts()` before
any update (the committed code called `mbedtls_md_setup()` only, so the digest never ran and the signature
check would have run on stack garbage), and `bean_ota_upload_finish` initialised `err` to `ESP_FAIL` and never
reset it on the success path, so every *accepted* image answered HTTP 500. A third fix in the same commit:
`h_ota_upload` asked `httpd_req_recv()` for more than its 2048-byte stack chunk could hold (a 1 MB upload
would overflow it mid-body).

Second bench session (2026-12-25, SkyBean on USB, updates over the home network):

| What | Result |
|---|---|
| OTA-05, self-test fails | An image whose self-test always fails: back on the old firmware 7 s after the upload. The slot table shows the image as ABORTED, the old one as VALID |
| OTA-05, crash at the start | An image that aborts before the self-test: the same |
| OTA-06 | Ten chip resets at 1 to 16 s into an upload (which takes about 16 s): always back on the old firmware, settings and logs unchanged. These were resets, not power cuts |
| Disarm during an upload | A client that stops sending holds up a disarm by about 2 s at most. A refused upload does not hold it up |
| Login from a `file://` page | The answers carry `Access-Control-Allow-Origin: null`; another page gets none |

The session found three more faults, all fixed: the web server closed new connections by mistake (up to 8 of 10
requests right after saving the settings), live data leaked memory until the device had no network any more, and the
answer to an upload was sometimes lost because the restart came too soon.

Third bench session (2026-12-26, commit `a4415ac` with the 32 KB instruction cache, SkyBean on USB, updates over the
home network):

| What | Result |
|---|---|
| Good signed update | 200 after 22 s, booted from `app1`, self-test passed, settings and flight logs unchanged, `ota_confirm_pending` true until the settings were saved |
| Second good update, with a websocket and status polls running | 200 after 23 s, booted from `app0`, the rest the same. Status polls time out during the upload |
| Tampered file (one bit changed), 3 times | 400 "the signature does not match the firmware key", the old firmware keeps running |
| Upload cut off after 7 s, 3 times | The old firmware keeps running |

Writing the firmware pauses the measurements: about 950 samples are missed per upload. That can only happen in
`PRELAUNCH`, and the count starts again when the device is armed.

Not tested yet, and why:

- **On the device:** the OTA round-trip is verified (2026-12-25 bench, above). Still open: real power cuts
  during an upload (OTA-06, only resets were done).
- **The ground station uploading an update:** its page asks `?check=1` and shows a refusal (PC,
  `test_groundstation.py`). A whole upload from it to the device is not done yet.
- **The battery gate (OTA-03) with a real battery:** with a simulated voltage 3650 mV is refused and 3750 mV
  accepted (2026-12-25). On USB power the reading is about 4.55 V, so the gate only works on the battery.
