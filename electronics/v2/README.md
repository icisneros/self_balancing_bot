# Self-balancing robot · V2 electrical design · Rev C

[Open the KiCad 10 project](self_balancing_bot_v2.kicad_pro) or [read the six-sheet PDF](exports/electrical_schematics.pdf). Keep the local symbol library and sym-lib-table with the project. Edit the KiCad files directly. This is a module wiring design. Symbol pin numbers are internal identifiers. Follow the printed pin names and orange AGM01 header numbers. No footprints are assigned.

**Design assumption** — retain both Pololu #3264 motors and the Adafruit v2.3 shield through the next design iteration. Only the logic and hand-turned encoders have been qualified. No powered motor test has occurred. [Bench records](../../Development/K64Probe/README.md) document the separate runs.

| Sheet | Scope and evidence |
|---|---|
| [01 Overview](self_balancing_bot_v2.kicad_sch) | Open a child sheet to trace its wiring. Arrow labels cross sheet boundaries. |
| [02 Power](power_distribution.kicad_sch) | 2S pack, XT60, axial fuse and rocker feeding VM and a 5 V regulator. Confirm pack protection. Swap the power plug and Mac cable at SDAUSB. |
| [03 Control](control_electronics.kicad_sch) | FRDM-K64F and AGM01 replace the RedBoard and MPU6050. The external IMU and shield use separate controllers. UART3 receives joystick data. |
| [04 Drive](motor_drive.kicad_sch) | Shield logic verified at 0x60. M1 left and M2 right follow V1 conventions. Confirm mounting and lead polarity. |
| [05 Encoders](encoder_inputs.kicad_sch) | Four direct GPIO jumpers proposed. Only the [Rev A dividers](exports/rev_a_usb_baseline.pdf) have passed a USB hand test. Leave the 2.2 kΩ / 10 kΩ sets available as a fallback. |
| [06 Remote](remote_controller.kicad_sch) | J2 represents the empty battery inlet. Bench 5 V and ground were shared for the wireless test only. Handheld wiring follows the [V1 capture](../v1/README.md) with the RAW and radio supply path confirmed by continuity. Portable power remains open. |

See the [session handover](HANDOVER.md) and [battery comparison](battery_options.md).

## Build boundaries

- For USB work leave sheet 02, the motor supply and all four winding leads disconnected. Keep VIN open and power the standalone shield's header marked 5V from J9-4 at 3.3 V. J9-5 supplies the separate BOT_5V rail. Never join the two.
- USB_IN represents the proposed regulated plug on the same SDAUSB socket. Never join the two VBUS sources. Automatic motor safeguards are firmware-only by owner decision. The RAM probe disables the watchdog. A K64F reset may leave the shield driving. SW1 removes VM manually.
- Select protection, wiring and power components after reviewing [power assumptions](power_architecture.md) and [inventory](inventory.md). Verify motor currents, voltage excursions, regulator headroom, shutdown and encoder integrity under PWM before releasing a harness. A clean ERC checks connectivity only.
- The [Adafruit supply guidance](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors) and [Pololu lead assignments](https://www.pololu.com/product/3264) inform the drive sheet. Keep the original 3S pack disconnected.
