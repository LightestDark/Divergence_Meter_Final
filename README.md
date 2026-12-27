# Divergence Meter | Eight-tube IN-14 Nixie clock

![Finished Divergence Meter](media/finished-clock.jpg)

A working clock inspired by the divergence meter in *Steins;Gate*. I wanted to recreate its distinctive appearance while making a clock I could use every day. I designed a two-board assembly, integrated a Raspberry Pi Pico 2 W and battery-backed real-time clock, and adapted the firmware around the way the real hardware behaved.

**Abdul Wase Khawar** · [Engineering portfolio](https://wase.is-a.dev) · [Complete source and build files](Divergence-Meter-Repository.zip) · [Bench demonstration](media/bench-test.mp4)

## Features

- Eight IN-14 cold-cathode numerical tubes for time and date.
- Divergence-number animation and periodic cathode exercises.
- EC11 rotary encoder and buzzer for local control and alarms.
- DS3231 RTC with Wi-Fi time synchronisation and automatic UK GMT/BST conversion.
- Alarm persistence, watchdog recovery, I²C retries and display blanking in the supplied firmware.

> **High voltage:** the tube assembly uses a nominal 170 V DC rail. Do not handle or modify powered boards. This project is not safety-certified; only qualified persons should review or commission the high-voltage assembly. Component ratings, insulation, clearances and discharge arrangements must be checked before a build.

## Hardware and architecture

The upper display board carries the tubes and cathode decoders. The lower control board houses the Pico, clock and interface electronics. The Pico communicates with the DS3231 on one I²C bus and the IO Zero 32 expanders on another. The expanders drive the eight digit-selection groups; separate GPIO banks handle the left and right dots. The NCH8200HV converter supplies the tube rail.

| Component | Purpose |
| --- | --- |
| 8 × IN-14 | Numerical display |
| Raspberry Pi Pico 2 W | Main controller, Wi-Fi and user interface |
| DS3231 | Battery-backed timekeeping |
| IO Zero 32, 2 × PCA9535 | I²C GPIO expansion |
| 10 × K155-series decoders | Eight digit groups and two dot groups |
| 2 × 74AHCT125 | Logic buffering |
| NCH8200HV | High-voltage converter |
| EC11 encoder and buzzer | Input and alarms |
| Passive components and connectors | Current limiting, decoupling and interconnection |

The schematic labels the decoder K155NA1; verify the exact physical IC and pinout when sourcing parts. The BOM includes 75 component references; some component values and exact manufacturer part numbers still require verification before purchasing.

![Bench assembly](media/bench-test.jpg)

*The physical assembly during development.*

![PCB top view](media/pcb-top.png)
![PCB bottom view](media/pcb-bottom.png)

*KiCad renders of the latest supplied two-board layout; these are not photographs of manufactured boards.*

## Download and build

[Download the complete organised project ZIP](Divergence-Meter-Repository.zip). Extract it to find the full README and each of these directories:

| Directory | What is included |
| --- | --- |
| hardware/kicad | Editable KiCad schematic and PCB |
| hardware/gerbers | Separate display and control manufacturing archives, plus combined viewer archive |
| hardware/bom | Component BOM with designators and footprints |
| hardware/assembly | Combined centroid and separate placement references |
| hardware/schematic.pdf | Schematic PDF |
| firmware | CircuitPython source, instructions, configuration example, GPL license and attribution |
| enclosure | Enclosure STL |
| docs | Build guide, programming and test notes, revision history |
| media | Photographs, renders and bench video |

The separate Gerbers are the manufacturing references. The combined ZIP contains two separate board outlines for viewing and is not a verified production panel. The centroid files are position references, not qualified pick-and-place jobs. The assembly must be checked for matching revisions, exact MPNs and correct component orientations.

## Firmware

The firmware targets CircuitPython 10.3.1 on the Pico 2 W. Copy the four source files in the download to the CIRCUITPY drive and configure your own settings.toml locally. No Wi-Fi credentials are included. The original boot.py uses a static LAN address and disables USB mass storage, so review these settings before installing.

| Interface | Pico assignment |
| --- | --- |
| DS3231 | GP0 SDA, GP1 SCL, 0x68 |
| IO Zero 32 | GP2 SDA, GP3 SCL, 0x20 / 0x21 |
| Encoder | GP4, GP5, GP6 |
| Buzzer | GP11, active low |
| Left dot BCD A/B/C/D | GP18 / GP16 / GP17 / GP19 |
| Right dot BCD A/B/C/D | GP13 / GP15 / GP14 / GP12 |

Boot sequence: boot.py establishes the network/storage configuration; code.py blanks the dots and attempts NTP synchronisation; clock_main.py runs the display, RTC, encoder, alarm and recovery logic. The DS3231 keeps UTC, while local time is derived by the software. The supplied source uses RP2350-specific input and GPIO handling and does not require third-party Python libraries.

## Testing and development

The trickiest part was making the display behave predictably on startup and during transitions. During development, dots could illuminate before the GPIO expanders were configured. The firmware now preloads the output latches before enabling them, blanks direct dot drivers at the start of execution and blanks changed digit groups before updating BCD data.

The physical build operated all eight tubes, retained time using its RTC and was installed in the enclosure. I recorded a 4.98 V input and approximately 170 V on the tube rail. Long-duration alarm reliability, exact power consumption and weekly RTC drift still need documented repeat tests; the later firmware changes are not independently validated here.

![Display board CAD](media/tube-board-render.jpg)
![Control board layout](media/control-board-layout.jpg)

[More build media](media/).

## Revision history and credits

The original September 2026 production files and PDF are retained under [PROD_FILES](PROD_FILES/) and [divergence_clock_v2.pdf](divergence_clock_v2.pdf). The 4 September revision switched to a multiplexed design to reduce costs and simplify tracing. The later files in the complete download are organised independently; do not mix revisions without reviewing their differences.

Firmware adapted from [alya-can-eat/divergence-meter](https://github.com/alya-can-eat/divergence-meter) under GPL-3.0-only, with attribution and license included in the firmware folder of the download. This is an unofficial *Steins;Gate* fan project; associated artwork, characters and trademarks belong to their respective owners. No third-party artwork rights are granted. The firmware license does not automatically apply to the hardware, artwork or photographs.
