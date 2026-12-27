# Self-balancing bot · V1 electronics

Open [the project](self_balancing_bot_v1.kicad_pro) in KiCad 10 and launch Schematic Editor. Double-click a sheet on the [overview](self_balancing_bot_v1.kicad_sch) or use the hierarchy navigator. The [five-page PDF](exports/electrical_schematics.pdf) is a snapshot of the same design.

**Historical configuration.** The final entry records 14.26 V on the motor supply. This exceeds the driver operating limit. Read the [electrical review](design_review.md) before powering hardware.

## Drawing index

Numbers in the last column are PDF pages in `Documents/Original_Design_Notes.pdf`, followed by `Sheet1` rows in `Documents/parts_list.xlsx`. The originals remain in the Dropbox project.

| Sheet | What the drawing represents | Pages · rows |
|---|---|---|
| 01 | Hierarchy and system summary | 11–18, 27–37 |
| [02 Power](power_distribution.kicad_sch) | BT1 Turnigy 3S, J1 connector boundary, SW1 rocker and U1 Pololu S18V20AHV | 32, 36–37 · 22, 40, 83 |
| [03 Control](control_electronics.kicad_sch) | U2 Uno-compatible RedBoard, U3 Kootek GY-521, U4 DSD TECH HC-05 and R1/R2 | 15, 18, 28, 32, 35–36 · 5, 11, 16 |
| [04 Drive](motor_drive.kicad_sch) | U5 Adafruit v2.3 and two Pololu #3264 gearmotors with encoders | 11, 27–28, 32 · 27, 34 |
| [05 Remote](remote_controller.kicad_sch) | BT2 Cheerwing 1S, U6 3.3 V Pro Mini, U7 HC-05, U8 Nintendo Nunchuk, R3 and D1 | 9, 12, 15–18, 30–31 · 6, 11, 72, 78–79 |

## Reading the capture

This is a module wiring schematic. [BotV1](libraries/bot_modules.kicad_sym) resolves through the project-local [symbol table](sym-lib-table). Keep the directory together. Pin names identify the connection or lead color. Hidden numbers are internal symbol identifiers, never a physical pad order. Unused stack headers, board internals, charger and programming cables are outside the capture. No PCB footprints are assigned.

Arrow labels join robot sheets. Plain labels connect within a sheet. U2 and U5 share header connections. The remote has its own cell, ground and I²C bus. Bluetooth is the only link. No-connect marks mean that no external wire is documented. They say nothing about onboard pull resistors.

## Reconstruction decisions

- **Power revisions.** Page 32 shows the switched pack feeding the shield and a pair of RedBoard input leads. Pages 36–37 add U1 downstream of SW1. The drawing assumes the original shared feed remained. The RedBoard jack versus VIN header and the shield VIN jumper position are unresolved. The workbook regulator section is empty. The model comes from page 36.
- **Connector.** The Turnigy specification and row 40 identify a JST discharge plug. Page 32 labels XT60. J1 abstracts the two mating contacts, IN+ to OUT+ and IN− to OUT−. The physical transition is unknown. Row 41 lists a distribution lead without evidence it was installed. The two identical rocker listings share an Amazon identifier and only one robot switch is drawn.
- **Control.** The later page 32 supersedes the D2/D3 robot radio test on page 18 and uses the handwritten fitted resistor values. D2 now serves the IMU. Page 35 suggests a ground strap on AD0 without recording installation. The lead colors on U3 are best readings of small handwriting. Verify by pin name.
- **Drive.** Row 27 links to #3264. The local dimension drawing covers motors without encoders. It cannot identify encoder pin order. M1 left and M2 right follow the [robot sketch](../../DCMotor_and_IMU/DCMotor_and_IMU.ino). Black/red labels preserve the drawing without assigning a permanent polarity. Check terminal orientation on the assembly.
- **Remote.** Page 31 crosses out the shared 3.3 V radio feed and appears to reroute battery positive. Page 12 supports this interpretation and supplies the 470 Ω value. The remote D2/D3 assignment agrees with the [handheld sketch](../../nunchaku/nunchaku.ino). The exact 1S plug and reset-button removal are unconfirmed. Pairing roles follow the master drawing on page 12.

## Verification

KiCad 10.0.9 loaded and saved the hierarchy. The project ERC returned zero errors and zero warnings. The XML netlist contains 18 components, 31 connected nets and seven explicitly unused pins. The pin groups were checked against the drawings. ERC does not validate module ratings, actual solder joints or firmware.

Run from this directory with KiCad CLI on PATH. On macOS the executable is also at `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli`.

```sh
kicad-cli sch erc --exit-code-violations -o /tmp/bot-v1-erc.txt self_balancing_bot_v1.kicad_sch
kicad-cli sch export netlist --format kicadxml -o /tmp/bot-v1.xml self_balancing_bot_v1.kicad_sch
kicad-cli sch export pdf -o exports/electrical_schematics.pdf self_balancing_bot_v1.kicad_sch
```
