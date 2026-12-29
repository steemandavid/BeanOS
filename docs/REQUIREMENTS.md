# Requirement numbers

The code, the tests and the test results refer to numbers such as `FL-12` or `B24`. They come from the functional specification (FSD), a document in Dutch that is not in this repository. A
reference such as "FSD 13.2" is a chapter of it. This page tells in short what the numbers mean.

## Versions

| Version | Content |
|---|---|
| V1 | Logger |
| V2 | Settings and import, export |
| V3 | One parachute |
| V4 | Drogue and main |
| V5 | Free functions for all channels |
| V6 | Telemetry and ground station |
| V7 | Updates over WiFi. The last version: V8, two stages, was cancelled |

## Flight logic: FL

| | |
|---|---|
| FL-01 | The ground level is followed until launch |
| FL-02, FL-03 | Launch detection; confirmation above 15 m |
| FL-04, FL-05, FL-06 | Highest point; burnout; backup timer |
| FL-07, FL-18, FL-19 | Less weight for the barometer near Mach 1; the Mach lock; confirmation by the barometer |
| FL-08, FL-09, FL-17, FL-21 | Main below its height; at least 2 s after the drogue; on a fast descent; when the barometer fails |
| FL-10 | Landing |
| FL-11 | A failed sensor is ignored and logged |
| FL-12 | The flight goes on after a restart |
| FL-13 | The flight logic never waits for storage, WiFi, lights or buzzer |
| FL-14 | It runs on a PC too, and a change may not make the recorded flights worse |
| FL-15, FL-16 | Fixed mounting: LEDs to the nose, USB and battery connectors to the tail; arming pyros within 20° |
| FL-20 | Every decision can be checked from the log |

## Logging: LOG

| | |
|---|---|
| LOG-01, LOG-02, LOG-03 | What is logged; the rates; 3 s before launch |
| LOG-04, LOG-05, LOG-06 | No loss in the fast phase; at most the last second at a power loss; never delete flights |
| LOG-07, LOG-08 | Limits of 1.2 MB and 150 kB; fast logging for at most 60 s |
| LOG-09, LOG-10, LOG-11, LOG-12 | Mark values at the sensor limit; no file after a false start; the same CSV everywhere; the settings in the log |

## Arming, battery, settings, web page: ARM, BAT, CFG, WEB

| | |
|---|---|
| ARM-01 to ARM-04 | Arm on the page; automatic arming; refusals with a reason; disarm after automatic arming |
| ARM-05, ARM-06 | WiFi off in flight; logging works without the web page |
| BAT-01, BAT-02, BAT-03 | Low; critical; switch off |
| BAT-04, BAT-05, BAT-06 | Never while armed or in flight; the countdown starts again; nothing on USB |
| BAT-07, BAT-08 | Close the files first; which signal goes first |
| CFG-01, CFG-02, CFG-03 | One file; limits; a damaged file blocks the pyros |
| CFG-04 to CFG-07 | The page; safe defaults; only before arming; what needs a restart |
| CFG-08 to CFG-14 | Export; no passwords; import; readable file; safe saving; conversion; defaults |
| WEB-01, WEB-02, WEB-03 | Live values; flights; result of a flight |

## Safety: SAF

| | |
|---|---|
| SAF-01, SAF-02 | Outputs low first; nothing fires at start, reset, flashing or USB |
| SAF-03 | Fire only when set, armed, confirmed and in the right phase |
| SAF-04, SAF-05 | One channel at a time, the pulse always ends; disarm works at once |
| SAF-06 | Automatic arming of pyros: own setting, 30 s still and upright |
| SAF-07, SAF-09, SAF-12 | Own password; mechanical switch (in the guide, no question on the page since 2026-12-28); 4-digit code |
| SAF-08 | Survive the voltage drop of a pulse |
| SAF-10 | Disarm when laid down |
| SAF-11 | Login, and no commands from another web page |

## Channels, telemetry, updates: ACT, TEL, OTA

| | |
|---|---|
| ACT-01, ACT-02, ACT-03 | A function per channel; triggers; only once in a confirmed flight |
| ACT-04, ACT-10 | Parachutes go first; a back-up always fires |
| ACT-05, ACT-06, ACT-07 | Servo limits; rest position; test before arming |
| ACT-08, ACT-09 | The plan in plain words, with warnings; no motor ignition |
| TEL-01, TEL-02, TEL-03 | What is sent; it never disturbs the flight; the age of data is shown |
| TEL-04, TEL-05 | Charts and playback; save everything |
| TEL-06, TEL-07, TEL-08, TEL-09 | Settings; arming; protection; no commands in flight |
| TEL-10, TEL-11 | No internet or installation; European radio rules |
| TEL-12 to TEL-18 | Tabs; no scrolling; the bar; age of the last packet; verdict; GO list; live charges |
| TEL-23 to TEL-27 | Control over the radio; one button for the next step; zoom; opening a log of the craft; sounds at events |
| TEL-19 to TEL-22 | OpenRocket; sunlight screen; list of logs; orientation in 3D |
| OTA-01 to OTA-04 | Two slots; upload by the user; only before arming; only signed and complete |
| OTA-05 to OTA-08 | Go back when it fails; survive a power loss; keep flights and settings; USB always works |

## Decisions: B

| | |
|---|---|
| B7 | Pyros need their own setting for automatic arming |
| B14 | No parachute below 15 m |
| B20 | The pyros stay armed after a restart in flight |
| B21 | USB blocks nothing in a confirmed flight |
| B22, B23 | The main fires without a barometer; fast logging around the main also after 60 s |
| B24, B25, B26 | A back-up always fires; any function on a pyro channel makes it a pyro flight; no pyro after landing |
| B27 | A page opened from disk may send commands after a login |
| B28, B29, B30 | The dongle is an ESP32-S3 or C3; encryption only to one address; one radio has one channel |
| B31, B32, B33 | Signed updates; saving the settings confirms an update; older versions are allowed |
| B34 | No two-stage version |
| B35, B36 | A launch seen only by the barometer needs a push too; no free action of a pyro below 15 m on the way down |
| B37, B38, B39 | Tabs of the ground station; descent speeds per rocket class; OpenRocket |
| B40 | Fixed mounting: LEDs to the nose, connectors to the tail |
| B41, B42 | Control over the radio, no question about the mechanical switch; automatic recording and one button for the next step |
| B43 | The main from 15 m, with a warning below 40 m |
| B44 | Lights and buzzer can be off. The battery warnings and the sounds after landing stay on |
| B45, B46 | Tones after saving and sounds in the ground station; without a folder a recording goes to Downloads |
| B47 | The craft and the ground station play the same sounds at the same moment |
| B48 | A flight number is never used again |

## Open questions: O

| | |
|---|---|
| O1, O2 | Polarity of the battery plug; is our board still sound after a reversed battery |
| O3, O4, O5 | Can the board measure an igniter; do the outputs have pull-downs; can the small battery fire one |
| O7, O9, O10, O11 | Solved or partly solved: speed of the flash, axes, noise of the barometer, drift of the gyroscope |
| O13, O14 | Rules about arming by radio and home-made electronics |
| O15 | Voltage and current of S0 and S1 |
| O16, O17 | Range of the radio; current in use and asleep |
| O18 | Decided: no battery sound while armed or in flight |
| O19 | Are the normal descent speeds right |
