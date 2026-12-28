# Self-balancing bot · V1 electronics

Open [the project](self_balancing_bot_v1.kicad_pro) in KiCad 10 and launch Schematic Editor. Double-click a sheet on the [overview](self_balancing_bot_v1.kicad_sch) or use the hierarchy navigator. The [five-page PDF](exports/electrical_schematics.pdf) is a snapshot of the same design.

**As built.** The switched 3S pack feeds the shield and RedBoard directly. See the [numbered implementation checklist](design_review.md#v1-implementation-checklist) for evidence and open questions.

## Drawing index

Numbers in the last column are PDF pages in `Documents/Original_Design_Notes.pdf`, followed by `Sheet1` rows in `Documents/parts_list.xlsx`. The originals remain in the Dropbox project.

| Sheet | What the drawing represents | Pages · rows |
|---|---|---|
| 01 | Hierarchy and system summary | 11–18, 27–37 |
| [02 Power](power_distribution.kicad_sch) | BT1 Turnigy 3S, J1 XT60 and SW1 rocker | 32, 36–37 · 22, 40, 83 |
| [03 Control](control_electronics.kicad_sch) | U2 Uno-compatible RedBoard, U3 Kootek GY-521, U4 DSD TECH HC-05 and R1/R2 | 15, 18, 28, 32, 35–36 · 5, 11, 16 |
| [04 Drive](motor_drive.kicad_sch) | U5 Adafruit v2.3 and two Pololu #3264 gearmotors with encoders | 11, 27–28, 32 · 27, 34 |
| [05 Remote](remote_controller.kicad_sch) | BT2 Cheerwing 1S, U6 3.3 V Pro Mini, U7 HC-05, U8 Nintendo Nunchuk, R3 and D1 | 9, 12, 15–18, 30–31 · 6, 11, 72, 78–79 |

## Reading the capture

This is a module wiring schematic. [BotV1](libraries/bot_modules.kicad_sym) resolves through the project-local [symbol table](sym-lib-table). Keep the directory together. Pin names identify the connection or lead color. Hidden numbers are internal symbol identifiers, never a physical pad order. Unused stack headers, board internals, charger and programming cables are outside the capture. No PCB footprints are assigned.

Arrow labels join robot sheets. Plain labels connect within a sheet. U2 and U5 share header connections. The remote has its own cell, ground and I²C bus. Bluetooth is the only link. No-connect marks mean that no external wire is documented. They say nothing about onboard pull resistors.

## Reconstruction decisions

- **Power revisions.** Owner inspection confirms page 32. SW1 feeds the shield motor input. Wires from that input go to the pads of the removed RedBoard barrel jack. The VIN jumper appears open in IMG_3197. The converter discussed on pages 36–37 is absent. U1 remains unassigned to preserve the other references.
- **Connector.** The owner and `battery_connector.jpeg` confirm XT60 despite the stock JST specification. J1 represents the mated contacts, IN+ to OUT+ and IN− to OUT−. Row 41 gives no evidence the distribution lead was fitted.
- **IMU supply.** The owner traced U3 VCC to the 3.3 V socket on shield U5. This header passes through the RedBoard 3.3 V rail shown in `Datasheets/Redboardv1.pdf` (DEV-12757, page 1). Sheet 03 shows this shared rail as `IMU_3V3` between U2 and U3.
- **Control.** The later page 32 supersedes the D2/D3 robot radio test on page 18 and uses the handwritten fitted resistor values. D2 now serves the IMU. Page 35 suggests a ground strap on AD0 and IMG_3196 shows no external AD0 wire. The owner measured approximately 4.7 kΩ from AD0 to GND, consistent with an onboard pull-down. The lead colors on U3 are best readings of small handwriting. Verify by pin name.
- **Drive.** Row 27 links to #3264. The local dimension drawing covers motors without encoders. It cannot identify encoder pin order. M1 left and M2 right follow the [March 11 sketch](https://github.com/icisneros/self_balancing_bot/blob/fc81b882c3679e66e768e045501e43e15bc1335f/DCMotor_and_IMU/DCMotor_and_IMU.ino). Black/red labels preserve the drawing without assigning a permanent polarity. The owner confirmed matching wheel travel for a shared FORWARD command.
- **Remote.** Page 31 crosses out the shared 3.3 V radio feed and appears to reroute battery positive. Page 12 supports this interpretation and supplies the 470 Ω value. The remote D2/D3 assignment agrees with the [handheld sketch](../../nunchaku/nunchaku.ino). The exact 1S plug and reset-button removal are unconfirmed. Pairing roles follow the master drawing on page 12.

See the [firmware history and command replay](design_review.md#debugging-history-and-last-run-firmware) for the last-run software, including the encoder counter naming discrepancy.

## Encoder and radio harness

Owner-traced V1 wiring. The jumper color describes the intermediate wire at the shield header. Motor colors describe the factory leads. A and B follow the encoder labels on page 32.

| RedBoard pin | Jumper | M1 lead | M2 lead | Robot HC-05 (U4) | Net |
|---|---|---|---|---|---|
| D8 | Purple | Yellow (A) | — | — | `ENC1_A` |
| D9 | Grey | White (B) | — | — | `ENC1_B` |
| D5 | Yellow | — | Yellow (A) | — | `ENC2_A` |
| D4 | White | — | White (B) | — | `ENC2_B` |
| 5 V | Red | Blue | Blue | VCC | `BOT_5V` |
| GND | Black | Green | Green | GND | `BOT_GND` |

Both blue leads join U4 VCC. Both green leads join U4 GND. These are encoder supply connections. The motor windings use the separate red and black leads on the M1 and M2 screw terminals.

## Verification

KiCad 10.0.9 loaded and saved the hierarchy. The project ERC returned zero errors and zero warnings. The XML netlist contains 17 components, 30 connected nets and seven explicitly unused pins. The pin groups were checked against the drawings. ERC does not validate module ratings, actual solder joints or firmware.

Run from this directory with KiCad CLI on PATH. On macOS the executable is also at `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli`.

```sh
kicad-cli sch erc --exit-code-violations -o /tmp/bot-v1-erc.txt self_balancing_bot_v1.kicad_sch
kicad-cli sch export netlist --format kicadxml -o /tmp/bot-v1.xml self_balancing_bot_v1.kicad_sch
kicad-cli sch export pdf -o exports/electrical_schematics.pdf self_balancing_bot_v1.kicad_sch
```
