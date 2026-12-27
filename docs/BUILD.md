# Build and verification guide

This guide describes the supplied completed project and the latest source package. It is not a fully qualified manufacturing instruction; the source contains some generic or unvalued components.

## Files to start with

1. Review the [schematic](../hardware/schematic.pdf) and open the [KiCad schematic and layout](../hardware/).
2. Check the [BOM](../hardware/combined-bom.csv) against the schematic and the exact parts available. The spreadsheet deliberately leaves unknown part numbers and unassigned resistor values blank; resolve them before ordering or assembly.
3. Inspect the independently exported display and control board [Gerber packages](../hardware/). The combined archive has two separate outlines and is for viewing both boards together, not a production panel. Verify revision, board outline, drill registration, stackup, inter-board fit and connector orientation before fabrication.
4. The [centroid and split placement references](../hardware/) contain the KiCad coordinates for through-hole and surface-mount footprints. They are not verified automated assembly jobs. Confirm the correct coordinate origins, rotations and bottom-side conventions with the assembler.
5. Review the [enclosure STL](../enclosure/Divergence-Meter-Enclosure.stl) and check tube clearance, mounting hole alignment, cable exits, ventilation and insulation against the actual hardware.

## Controller interfaces

The following assignments come from the supplied firmware, not from inferred GPIO mappings:

| Interface | Pico pins / address |
| --- | --- |
| DS3231 RTC | GP0 SDA, GP1 SCL; 0x68 |
| IO Zero 32 | GP2 SDA, GP3 SCL; 0x20 and 0x21 |
| EC11 | GP4 A, GP5 B, GP6 pushbutton |
| Buzzer | GP11, active low |
| Left dot BCD (A/B/C/D) | GP18 / GP16 / GP17 / GP19 |
| Right dot BCD (A/B/C/D) | GP13 / GP15 / GP14 / GP12 |

The firmware uses an RP2350-specific encoder-input workaround. Do not assume an older RP2040 board is a drop-in substitute. Consult the schematic and verify continuity and component compatibility before powering anything.

## Software

See [firmware setup](../firmware/README.md) for the CircuitPython installation and configuration. There are no external Python packages required by the supplied firmware. The direct dot GPIO blanking and expander-latch initialization are part of startup; the firmware cannot control the interval before the microcontroller begins executing.

## Commissioning and validation

High-voltage commissioning and fault-finding must only be carried out by trained people with appropriate equipment. Before power is applied, review the mechanical installation, insulation, ratings and safe discharge procedure. The completed clock used a 5 V supply and a high-voltage converter; do not infer that the rest of the project is mains-safe.

| Check | Evidence / remaining work |
| --- | --- |
| Eight tube digits | Operation shown in the finished build photo |
| Low-voltage input | Author recorded 4.98 V |
| HV rail | Author recorded approximately 170 V |
| RTC and enclosure | Author reported functioning battery-backed timekeeping and completed enclosure |
| Startup blanking | Firmware implements early blanking, verified latch preload and break-before-make transitions |
| Alarm, power draw and RTC drift | Long-run repeat measurements not documented for final code; verify before claiming performance |
| Manufacturing | Separate Gerbers, source, parts and references provided; unresolved BOM and assembly review remain |

See also the [original programming and test notes](Programming-and-Test-Notes.txt). The project is shared as a record of the actual build plus the latest supplied files, not as an assertion that every later hardware and firmware revision has been retested.
