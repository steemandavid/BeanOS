# Project Setup

Follow these steps to set up the project for the first time:

1. Install the vscode-esp-idf extension (skip this if you already have it installed)
2. Open the command palette (Ctrl+Shift+P) and run "ESP-IDF: Configure ESP-IDF extension" (skip this if you have already done it)
3. Follow the prompts to set up the ESP-IDF environment
4. Open the command palette (Ctrl+Shift+P) and run "Add VS Code Configuration Folder" to setup the .vscode folder. It is not included in the repository.
5. Checkout the submodules (Bosh BMP3 driver) by running `git submodule update --init --recursive`
6. Build the project.

## Flashing

After about 12 s on USB power the device becomes a USB stick without a serial port. To flash, unplug it, plug it in again and start within 8 s. Holding the serial port open during the start keeps it in normal mode, with the web page.

Unplug it for about 5 s: the device leaves stick mode only after USB power has been gone for 2 s. Switching the port off from the PC may not help, because many PCs keep the 5 V on. To avoid racing the 8 s, start this first and then replug. It waits for the port and leaves the chip in download mode, ready to flash (use the by-id name of your own device):

```bash
P=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_<MAC>-if00
until [ -w "$P" ] && esptool -p "$P" --chip esp32s3 --before default-reset --after no-reset flash-id; do sleep 0.1; done
```

With several ESP32 boards connected, compare the MAC in the by-id name before flashing. A device in stick mode does not show its MAC (its USB serial number is `123456`); the kernel log (`journalctl -k`) shows it just before the switch.

## Signing firmware for OTA updates (V7)

Firmware updates over the network (`POST /api/ota`) need an ECDSA P-256 signature behind the image (B31). The tool is `tools/sign_ota.py`:

```bash
python3 tools/sign_ota.py keygen            # once, on the build machine
python3 tools/sign_ota.py sign build/BeanOS.bin -o BeanOS-ota.bin
python3 tools/sign_ota.py verify BeanOS-ota.bin
```

* `keygen` writes the private key to `~/.bean-ota/ota_private_key.pem` (chmod 600) and the public key to `components/bean_ota/include/ota_public_key.h`, which is committed. It refuses to overwrite an existing key. `BEAN_OTA_KEYDIR` points the tool at another key directory (the tests use it).
* **Back the private key up.** Without it no update can ever be signed again, and a lost key means re-flashing every craft over USB. It must never be committed or pushed.
* Upload the signed file from the craft's web page, or with the API: log in (`POST /api/login`), then `POST /api/ota` with the file as the raw body and the `X-Bean-Session` header. The craft only takes the update in `PRELAUNCH` on a battery above 3.7 V, verifies the signature, and reboots into the new slot. Details and error codes: `components/bean_webui/api.md` §2.7.2.

USB flashing (`idf.py flash`) stays possible at any time and remains the recovery route (OTA-08).
