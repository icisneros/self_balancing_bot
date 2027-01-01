# B2 upright packaging studies

[Exterior comparison](Exterior.png) · [Front access](Layouts.png) · [Measured envelopes](dimensions.json)

Open [A1](A1.FCStd), [A2](A2.FCStd) or [A3](A3.FCStd) in FreeCAD. Hide Door and Clamps to access the electronics. Hide Crown and Base to isolate the middle. The CAD uses grouped solids with default display colors. [A1 service](A1.png) · [A2 service](A2.png) · [A3 service](A3.png)

## Interfaces and packaging

Millimeters, axle origin, +X forward, +Z upward. The [Rev 13 assembly](../../assembly/B2_Service.FCStd) supplies both end modules, running gear, switch, bezel, joint bolts and cover hardware. The lower seam stays at 38 with bolt centers at 45. The crown and associated hardware translate together. Existing seam bands, key geometry and side clamp seats stay at their local datums. The older tray, middle wiring and legacy electronics are omitted. A2 moves the rocker and keeper up 68 with the upper band.

| Parameter | A1 | A2 | A3 |
|---|---:|---:|---:|
| Upper seam Z | 188 | 210 | 212 |
| Middle height between seams | 150 | 172 | 174 |
| Middle depth from X −22 to front | 61 | 57 | 57 |
| Upper joint bolt Z | 196 | 218 | 220 |
| J26 center Z | 161.04 | 116.04 | 167.04 |
| K64F lower edge Z | 119 | 74 | 125 |
| Shield lower edge Z | 57 | 139.66 | 46 |
| Shield angle in front view | 0° | 180° | 90° |
| Vertical gap between PCB outlines | 8.66 | 12.32 | 10.42 |
| Front interior field X | 36 | 32 | 32 |

Board undersides lie at X −14 on the same rear plane. Kit 5 mm M2.5 spacers replace the earlier 11 mm units to save 6 mm in depth. This leaves roughly 3 mm behind modeled 2 mm solder tails. Route the soldered supply pair flat with strain relief and check the actual joints and SD slot. Mount the controller before seating the AGM01. The projected RJ45 end is at Y −54.5, only 0.5 from the inner wall. Check this early and provide a local relief or shift the stack if required. J26 is 23.5 behind the shell surface. A 16 × 12 opening takes the modeled straight 11 × 6 plug. J22 stays blocked. Follow [Rev E](../../../../electronics/v2/README.md).

A1 uses 12 mm straight housings and nominal 6 mm radius inward bends above the AGM01. A2 and A3 retain the previous outward right-angle passages and the same bend radius. These are examples of occupied volume. Some pass in front of the shield, so park them before releasing the board. In A3 the shield frees about 10 mm more space at its right PCB edge than A1, partly occupied by C1. A2 has the longest winding lead route. A1 minimizes the increase in battery height and keeps the motor terminals near the bucket.

## Scope of the checks

build.py checks interference by functional group, excluding mutual checks between unchanged hardware groups. The checks cover installed frame and door, both end modules, board placement, sample jumper envelopes and the plug corridor. They do not certify contacts inside individual groups, fastener/tool paths or complete cable routes. The exploded view illustrates access and does not represent an insertion simulation. The resting gap at the crown and drive seams and the original cover alignment scheme are retained. The crowned front field is a new shape.

Before printing a chassis, test a real stack, plug, board mounts, switch leads, radio keeper and jumper bundle on a rear-wall and door sample. Drill locations, short spacer attachment, solder clearance, regulator and capacitor retention, fuse replacement, full harness, panel stiffness and impact resistance require development. Check IMU axes, mass distribution and controller tuning on the taller robot. No manufacturing files or released assemblies are changed.

Run with FreeCAD Python from this directory with ../../scripts and ../middle on PYTHONPATH. Run build.py for checks, build.py render for CAD and images, extra.py for the original and service views, verify.py for readback, and plates.py for the final sheets. Rendering uses temporary PNGs under /tmp and the macOS Arial font.
