# A1-E motor shield fit study

[Assembly](A1-E-Motor.FCStd) · [Orientation comparison](Orientation.png) · [Parent A1-E](../a1_ports/README.md)

Viewed from the front, the two-position VM terminal is at the top and the common five-position M1/M2 block is on the right. The v2_electronics_bench_motorboard.jpeg photo shows both installed right-angle connector banks pointing toward the VM edge, including the inward-facing SDA/SCL bank. Rotating the board 180° from A1-E makes both pairs point upward. The selected arrangement corresponds to turning the supplied photo 90° clockwise. The Ethernet jack stays in place.

Measurements in mm use the Rev 13 axle datum. The shield moves down 16.5 and left 1.5 relative to its previous center. The board limits are Y −50.50 to +18.08 and Z 40.50 to 93.84. Both PCB undersides remain at X −14. The 5 mm post centers are (Y,Z) = (−47.96,58.28) and (4.11,91.30). The lip moves to the lower edge with 2.5 mm below the board. Its bottom meets the Z 38 seam. C1 follows VM. No motor bucket or crown geometry changed.

The J26 opening grows from 12 × 13.28 to 14 × 15 at X −17.35 to −3.35 and Z 151.4 to 166.4. The bottom stays above the RJ45. The widened window is offset slightly forward to conserve the rear wall. Recess remains 14. Check actual USB overmold and the thin edge above Ethernet.

## Routing and service

The photo is orientation evidence. Header depths, individual pin positions, plug lengths and bends are estimates. Follow printed pin labels and [Rev E](../../../../electronics/v2/README.md) for electrical connections. Wire colors here are illustration choices.

| CAD group | AGM01 | Shield |
|---|---|---|
| Wire3 | J2-9 | SDA |
| Wire4 | J2-10 | SCL |
| Wire5 | J9-4, 3.3 V | Header marked 5V |
| Wire6 | J9-6, common return | GND |

Keep VIN unbridged. J9-5 stays unused. MotorExits reserves the first part of four winding leads at the M1/M2 block. The center ground is unused. Preserve M1 left and M2 right regardless of the board rotation. Neither the full winding routes nor VM wiring, encoder wiring or HC-05 jumper plugs are included.

With power and USB disconnected, prefit the logic pair on the shield before seating it. Only 6.16 mm remains from the modeled connector tails to the K64F edge. Release the shield before pulling those plugs if needed. Keep the jumper loops close to the controller, clear of the lid. The minimum nominal gap over the new routes is about 1 mm. Confirm the bend and the motor wire passage in front of the radio with the real cables before printing. Check the lower clip, socket tails, post hardware and the motor tub seam on the bench.

Hide Door and Clamps in FreeCAD for front access. Hide Base and Crown for the middle alone. The groups carry Palette values used in the illustration. Run motor.py, render.py, plate.py and check.py here with FreeCAD Python and ../../scripts:../middle on PYTHONPATH. The geometry check compares changed component groups, excluding the junction of each wire with its own AGM01 bend. Cable segments approximate occupied space. This is a placement study, not a validated harness or print release.
