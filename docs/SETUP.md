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
