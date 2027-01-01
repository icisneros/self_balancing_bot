# Self-balancing robot · V2 handover · 31 December 2026

Start with [Rev E decisions, BOM and validation](rev_e.md), [Rev E in KiCad 10](self_balancing_bot_v2.kicad_pro), the [six-sheet PDF](exports/electrical_schematics.pdf), [power decisions](power_architecture.md), [inventory](inventory.md) and [B2 Rev 13 mechanical baseline](../../mechanical/v2/README.md). The electrical and mechanical revision numbers are independent. The released CAD still contains V1 electronics. The [service bay](../../mechanical/v2/components/ServiceBay/README.md) uses two U5 posts and a printed retainer, a fixed radio keeper and two proposed harness breaks. Check latch access and wire flexibility before fabrication.

**Goal for the next session** — use Rev E and model the selected components in FreeCAD, then revise the chassis around measured hardware. Preserve the V1 design and the present B2 reference. The owner wants compact, inexpensive, off-the-shelf modules, no custom PCBs, jumper leads for signals and suitably rated soldered or terminated power wiring. Keep working parts. No purchased or installed parts should be inferred from this document.

## Current status and scope

- The [last V1 FIFO trials](../../Development/V1FreezeProbe/README.md) left the individual RedBoard and GY-521 fault attribution unresolved. Preserve both as spares. Routine V1 reproduction ended. Prefer the existing FRDM-K64F and orange FRDM-STBC-AGM01. Do not restart the old investigation as a prerequisite.
- [K64Probe evidence and run commands](../../Development/K64Probe/README.md) are the source for USB experiments. The IMU and shield passed both shared and split 10-minute tests. Split buses isolate the active IMU from shield transactions. No reliability advantage was demonstrated. The two HC-05 modules and Nunchuk delivered 1,001 parsed frames in a separate test. The [sequenced direct encoder trial](../../Development/K64Probe/README.md#december-31-2026--direct-inputs-with-delayed-encoder-power) passed on December 31. Simultaneous startup and motor-powered work remain outstanding.
- **Encoder decision, 31 December 2026.** Keep the four direct encoder signals in Rev E. Omit voltage dividers and level shifters from the V2 wiring and parts list. The [Rev A divider circuit](exports/rev_a_usb_baseline.pdf) is historical reference only.
- The V2 motors have never been powered in these tests. Assume adequate performance for layout planning only. The [voltage sweep](voltage_sweep.csv) is deterministic simulation with estimated mechanics and idealized motor voltage. It does not validate current, thermal margin, steering, battery sag or physical recovery. There is no bench supply on hand. The owner has a Turnigy Accucell S60 away from the bench. Recheck availability. Keep the circa-2018 Turnigy 3S and dead handheld cell disconnected.
- No purchases, firmware safeguard implementation, powered motor tests or new CAD models were made in the Rev C update. Confirm the live bench state before working. Check git status and preserve uncommitted project work, including untracked source files.

## 1 · Rev E electrical baseline

Use [Rev E](rev_e.md) for the current design. The interface table and probe instructions below describe the earlier USB bench harness only. No purchases or new bench equipment. Firmware and handheld power remain deferred.

**Direct encoder test completed.** With motor power disconnected, the operator applied 4.85 V to the encoders after verifying all four GPIO inputs. The 180-second hand test recorded 19,946 valid edges, zero invalid transitions, no idle-wheel activity and no reported bus errors. M1 counted +4,888 then −4,880 and M2 counted −4,826 then +4,850. Each leg was within 1.5% of the expected 4,899 counts for three turns.

**Integration checks still open.** Verify simultaneous power-up and shutdown with the intended shared supply. Check for false counts, invalid transitions and bus errors with the motors running. The hand test used delayed encoder power and did not cover either condition.

**USB bench precautions.** Confirm no batteries, no VM, no VIN jumper, four motor winding leads separately insulated, no RedBoard. Eject MBED and unplug SDAUSB before rewiring. Never power encoders into an unpowered controller.

| Rev C USB trial only | Orange board headers and endpoints |
|---|---|
| Active IMU | I²C1 J10-5 SDA1 and J10-6 SCL1. FXOS8700 at 0x1E and FXAS21002 at 0x20. Leave J5–J7 as tested. |
| Isolated Adafruit v2.3 | I²C0 J2-9 SDA0 and J2-10 SCL0 to PCA9685 at 0x60. Onboard FXOS8700 also at 0x1D. J9-4 **3.3 V** to shield header marked 5V with factory selection. Common GND. Do not stack on a 5 V rail. |
| Robot HC-05 | J9-5 USB-derived 5 V and J9-6 ground. TXD to J1-1 PTC16 RX, RXD to J1-2 PTC17 TX. UART3 at 9600. STATE and EN open. |
| Encoders | Blue supply J9-5, green ground J9-6. M1 yellow A / white B to J1-7 PTC2 / J1-8 PTC3. M2 yellow A / white B to J10-1 PTB2 / J10-2 PTB3. |
| Handheld | Nunchuk on 3.3 V Pro Mini. Empty battery connector supplies RAW and radio. During the linked test only, supply was shared from USB 5 V with cell absent. Portable supply remains unresolved. |

**If repeating the USB test**, follow the archived instructions in `Bench/V2/Encoders-direct-20261231-1356`. The removable jumper in the blue supply leads was a bench aid only. Open it before reset, firmware loading or USB disconnection. Use the archived RAM probe over OpenSDA. Run `prepare.py` with the jumper open, verify the GPIO inputs, then close the jumper and use `capture.py` without resetting. The standard `run.py` resets the board. The probe disables the watchdog and writes FULL OFF only. Never use it with motor power connected.

**Power and procurement.** Use the [Rev E schedule](rev_e.md#procurement-and-harness-schedule). Solder U1 leads to verified J22 VBUS and ground nets. Block J22. Keep J26 for programming. J21 open, J9-5 unused, radio receive path into K64 only. Verify E3 isolation before connecting a host. SW1 has no established DC rating. Keep the two straps and reserve PCM space. The pack, monitor and switch still need qualification.

- **Owner decision for 2.6** — omit Pololu #2801 and #2810. No external drive watchdog, heartbeat or gate. Keep F1 and accessible SW1. Plan firmware-controlled K64 watchdog, bounded I²C waits, fresh IMU checks, tilt limits, neutral on expired steering, explicit FULL OFF initialization and fault requests, latched disarm and intentional re-arm. The [PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) can retain PWM across MCU resets. A stuck bus can prevent shutdown writes. SW1 removes VM manually. With Mac attached logic can remain live. Check retained output and safe restart with motor leads disconnected before later restrained, current-limited qualification. Do not assume a reset cuts motor power.

## 2 · Maintain KiCad capture

Edit the hierarchical project in this directory. Keep sym-lib-table and libraries/bot_modules.kicad_sym with it. All six pages are module wiring. Visible header names are physical, internal pin numbers are symbolic. Rev E passed KiCad 10 ERC and a netlist check. Update part numbers, connector mating details, polarity, wire gauges, protection, measured power routing and test labels once confirmed. Preserve the direct encoder wiring and record any changes to C1. Re-export the PDF and inspect all sheets. Run from electronics/v2 on the current Mac.

```sh
K=/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli
f=self_balancing_bot_v2.kicad_sch
"$K" sch erc -o /tmp/bot-v2.erc "$f"
"$K" sch export netlist --format kicadxml -o /tmp/bot-v2.xml "$f"
"$K" sch export pdf -o exports/electrical_schematics.pdf "$f"
```

Verify SW1 output, U1 VIN, U5 VM+ and C1+ share VM. Check J9-4 and J9-5 remain separate. Keep the local symbol library, schematic, PDF, parts list and measured hardware consistent. ERC cannot qualify electrical behavior.

## 3 · Model hardware before altering the chassis

Read the [mechanical build notes](../../mechanical/common/README.md) and [V2 rebuild source](../../mechanical/v2/scripts/rebuild.py). The shared hardware.zip and hardware.json restore V1 shapes and datums. Keep V1 intact. Add V2-specific inputs and scripted geometry with reproducible local origins rather than editing the generated assembly alone. Work in mm and record provenance, tolerances, measured mass and center of mass. Prefer manufacturer mechanical files and verify against the physical unit.

1. Model the K64F plus AGM01 stack, both header rows, board spacing, Ethernet, J26 plug, U1 lead anchors and cable bends, reset access, solder tails, mounting features and IMU axes. Measure the real stack before freezing mounting points.
2. Check the standalone Adafruit shield, raised terminals, screwdriver access, C1 Ø8 × 11.5 and power lead exits. Reuse motor, encoder, wheel, rocker and HC-05 shapes after verification. Preserve the radio antenna keepout.
3. Add U1 approximately 11 × 17 × 3, its lead bends, fuse body Ø2.8 × 7.11 plus insulation, mating XT60 halves, balance plug, strain relief and **actual** battery including wrap and wire exits. The handheld is a separate assembly. Do not model the two removed Pololu boards.
4. Reopen the component files, check units, bounds and datum alignment. Include plug insertion and removal volumes and masses in the packaging study.

## 4 · Revise the mechanical design last

Start from [B2_Service.FCStd](../../mechanical/v2/assembly/B2_Service.FCStd), [Rev 13 bounds](../../mechanical/v2/analysis/Rev13_bounds.json) and [acceptance criteria](../../mechanical/v2/requirements.md). Envelope 70 deep × 173.7 wide × 235 high. Tray base 105 × 82, overall projection 105 × 84.5. Use the separate [holder study](../../mechanical/v2/analysis/BatteryStudy.FCStd) with two straps at ±10 mm, 77 × 38 × 20 mm body and 40 × 24 × 10 mm PCM reserve. Verify roof, spacers, strap routing and harness before merging.

Preserve the motor tub, wheel alignment, serviceable rocker, independent hatch and direct chassis mounts. Replace the old RedBoard/IMU mounts. Check cover withdrawal along +X, ventilation, slack, clearance with cover installed, tool paths, switch reach and mass distribution about the axle. Update simulation inputs after measuring the new assembly. From mechanical/ use python3 common/build.py v2 rebuild and then verify as described in the build notes. Compare baseline changes intentionally. Check fresh outputs under dist/ and build.log, reopen the FCStd and rerun interference, service, retention and port checks before reissuing drawings, guide or STLs. Mechanical fit, stability and powered tests remain separate acceptance steps.

## Evidence locations

The Dropbox project root on this Mac is ~/Library/CloudStorage/Dropbox/Projects/PostGrad Projects/Self Balancing Bot Project/. Original notes are in Documents/Original_Design_Notes.pdf (page 36 describes the incompatible 9–30 V S18V20AHV). See Datasheets/FRDM-STBC-AGM01-QRC.pdf and Images/FRDM_boards_top.HEIC and FRDM_boards_bottom.HEIC. Archives were consolidated into Bench/V1 and Bench/V2. The divider repeat is Bench/V2/Encoders-10k-2-20261230-1807. Preserve prior captures and do not assume temporary build folders survive a new session.
