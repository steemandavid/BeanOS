# Hardware

The firmware is made for the **SkyBean Nano** of 7c7 Engineering, board revision E2.10. Some facts below were read from the code or from photos and not measured. They are
marked. Measure before you rely on them.

## Parts

| Part | Details |
|---|---|
| Processor | ESP32-S3, 4 MB flash and 2 MB PSRAM. The PSRAM is not used |
| Log memory | Winbond W25Q16, 2 MB |
| Barometer | Bosch BMP390 |
| Accelerometer and gyroscope | Bosch BMI088, up to 24 g and 2000 °/s |
| Outputs | 4 pyro channels and 2 servo connectors |
| Signals | 2 RGB lights and a buzzer |
| Power | 1 cell LiPo, 220 mAh supplied, charged over USB-C |
| Radio | WiFi and ESP-NOW at 2.4 GHz, external antenna on a small click connector |
| Size | About 59.5 x 13.6 mm without the connectors |

There is no button, no GPS, and no long range radio. No circuit to check the igniters is known.

## Battery

The connector has two pins at 2.0 mm (JST-PH type). The board shows **no polarity**, and the LiPo of our unit had its plug the other way round.

> **Measure before you connect a battery for the first time.** The ground pin is the one that has contact with the metal shell of the USB-C connector. The other is plus. A reversed
> battery can destroy the board; on ours, parts near S0 and S1 became hot.

- USB and the battery may be connected together. A full cell stayed at 4.15 V during 2 hours on USB.
- With USB connected the device reports about 4.55 V, which is not the battery.
- The charging state is not read by the firmware.
- Running time and current have not been measured.

## Connectors

The outputs have a pitch of 1.25 mm (PicoBlade type): 2 pins for a pyro, 3 for a servo. There is no text at the connectors. With the battery connector on the left, looking at the side with
the connectors:

| | Next to the battery | Middle | End (3 pins) |
|---|---|---|---|
| Top edge | P3 | P2 | S1 |
| Bottom edge | P1 | P0 | S0 |

**This was derived from photos and not measured.** Check each output with a multimeter or an LED before you connect anything else.

According to the maker a pyro output carries 1 A continuously and 5 A for a short time. The outputs probably switch one side only, so one wire of an igniter can always be under voltage.

## Pins

From `components/bean_context/include/pins.h`:

| Function | GPIO | Function | GPIO |
|---|---|---|---|
| P0 | 38 | I2C data, clock | 47, 48 |
| P1 | 37 | Flash CS, MISO, CLK, MOSI | 10, 11, 12, 13 |
| P2 | 14 | Light 1 R, G, B | 33, 34, 35 |
| P3 | 15 | Light 2 R, G, B | 18, 16, 17 |
| Servo 1 (S0, not measured) | 21 | Buzzer | 7, 8 |
| Servo 2 (S1, not measured) | 36 | Battery voltage, half | 1 |
| USB present | 6 | Charging | 2 |

## Antenna

The radio is 2.4 GHz only, so use an antenna for 2.4 GHz (WiFi) with a U.FL (IPEX, MHF1) plug. The smaller MHF4 plug does not fit. The plugs only last about 30 connections.

The coil antenna of our unit broke off. Two replacements were compared with it on 2026-12-27, indoors, with the craft and the laptop on a desk. The values are medians; indoors they change by several dB with the position:

| Antenna | WiFi of the craft, received by a laptop | WiFi network, received by the craft |
|---|---|---|
| Coil antenna, broken off | 42 % | -70 dBm (5 values, -68 to -80) |
| Home-made dipole, 2 x 29 mm, two directions | 59 % and 57 % | -84.5 and -79 dBm |
| PCB antenna with a U.FL cable, two directions | 61 % and 63 % | -78 and -74 dBm |

Our unit now has the PCB antenna: its worst direction was better than that of the dipole, and it has no soldered joint made by hand. The range outdoors is not measured.

## Mounting

- **The LEDs point to the nose, the USB and battery connectors to the tail**, with the long side along the rocket. This is fixed: with the nose down the device reads 180° from vertical and refuses to arm pyros. A logger only warns.
- Two holes of about 2.1 mm (M2), 10 mm apart on the center line. There is bare metal around them: use nylon screws.
- The opening of the barometer is on the side with the chips, close to USB. Keep it free, and away from ejection gas.
- Give the electronics bay vent holes. Without them the measured height is wrong.
- Keep the antenna at least 2 to 3 cm away from metal, carbon, the battery and wiring. Secure its cable close to the plug.

## Wiring a pyro channel

```text
  SkyBean P0 o-----------------------+
                                     |
                              [ igniter ]
                                     |
  SkyBean P0 o-----[ switch ]--------+
```

The switch must be a mechanical one that you can operate from outside the rocket, and it must be open until the rocket stands on the pad. It is not known if the 220 mAh cell can
fire your igniter. Test it on the ground, following the rules in [Safety](SAFETY.md).
