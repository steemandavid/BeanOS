# V7 test results

Firmware updates over the network (FSD 13.3, OTA-01 to OTA-08, decisions B31 to B33). What is verified where:

- PC tests over the real C: the upload split, the r||s to DER encoding and the image-header checks run the
  same source the device runs (`bean_ota_verify.c`, compiled here with `gcc` and driven over `ctypes`,
  `test_ota.py`), the signing tool with its keys in a temp directory, and whole uploads against the fake
  device, which verifies the real ECDSA signature against the committed public header.
- On the device: nothing of V7 yet. The two-slot build with rollback runs since 2026-12-25 and is built
  for the device, not flashed. The bench checks are below.

| Requirement | What is tested | Result |
|---|---|---|
| OTA-01 | Two firmware places of 1.9 MB, no layout change via USB | The partition table already had `app0`/`app1` (commit 16b0651, the V1 layout); the current firmware is 1,183,392 bytes and fits both places. PC: the build produces both slots' worth of image and the `otadata` initial blob |
| OTA-02 | The user uploads a signed file; the device never fetches anything from the internet | PC (`test_ota.py`): `POST /api/ota` against the fake device accepts a signed upload (`{"updated":true,"rebooting":true}`) and refuses a tampered one. There is no code path that pulls from a network; the upload comes over the device's own network |
| OTA-03 | Update only in `PRELAUNCH`, battery at least 3700 mV, all pyro outputs off | PC (`test_ota.py`): an upload while armed is refused with 409 (the fake device applies the same pre-launch gate as the device). Device code, not PC tested: the battery gate and the per-chunk `config_locked` re-check that aborts an upload when an arm arrives mid-body |
| OTA-04 | Only a complete file, for this hardware, with a valid signature | PC (`test_ota.py`, the same C as the device): short uploads refused, a bad magic refused (sticky), a wrong chip id refused, a commit failure propagates and sticks; a tampered signature and a signature from a foreign key are refused with 400; the r||s to DER encoding matches the `cryptography` DER for random keys, including the high-bit pad cases; the signing tool refuses a foreign image and a mismatched key |
| OTA-05 | A firmware that does not start cleanly rolls back to the old one | Device mechanism: `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`; the new firmware marks itself valid after its self-test, the bootloader returns to the old place otherwise. Verified in the IDF 6.0.1 bootloader source (FSD 13.3), not PC tested. Bench item below |
| OTA-06 | A power cut during an update always leaves a working device | Device mechanism: the active place is never written while uploading and `otadata` changes only after the whole file is verified, so the old firmware boots at any moment. Bench item below |
| OTA-07 | Config and flights survive; after an update the device does not auto-arm until the settings are confirmed (B32) | PC (`test_ota.py`): after an upload the status shows `ota_confirm_pending` true, and a successful `POST /api/config` clears it (the fake device mirrors `save_and_use` clearing the flag); the web page shows the warning while it is pending. Device code, not PC tested: the NVS one-shot flag round-trip across a reboot |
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

Not tested yet, and why:

- **On the device:** nothing of V7. An OTA round-trip needs the two-slot build on the SkyBean: upload a
  signed image over the network, watch the reboot into the new slot, confirm the settings and flight logs
  survived, and confirm auto-arm stayed off until the first config save. Then the rollback check (an
  intentionally broken image) and ten power cuts during an upload (OTA-05, OTA-06). Needs David's go-ahead
  before flashing.
- **The ground station uploading an update:** the endpoint is craft-only and protocol-identical; the
  ground station has no upload UI yet.
- **The battery gate (OTA-03) on real hardware:** the 3700 mV threshold is device code; on USB power the
  battery reads as charged, so the gate is exercised on the bench with a low battery.