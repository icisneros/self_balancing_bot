# A1 electronics bay • two USB positions

[Compare the front and USB sections](Comparison.png) · [A1-E service](A1-E.png) · [A1-N service](A1-N.png)

Open [A1-E](A1-E.FCStd) to retain the RJ45 or [A1-N](A1-N.FCStd) to evaluate its removal. Hide Door and Clamps in FreeCAD to see the installed components. Hide Base and Crown to isolate the bay. Materials are indicated by the illustrations. CAD groups use default display colors.

## Dimensions and revisions

Dimensions in mm follow the [upright A1](../upright/README.md) axle datum, +X forward, +Y right when viewed from the front and +Z up. Crown and bucket remain at their A1 placements. The rear mounting surface is X −19, the PCB underside is X −14 and the 5 mm posts remain. The FRDM moves down 3 to put the left edge below the upper cover fastener pockets.

| Feature | A1 | A1-E | A1-N |
|---|---:|---:|---:|
| Seam Z, lower / upper | 38 / 188 | 38 / 188 | 38 / 188 |
| Front surface X | 39 | 31 | 31 |
| Middle depth including rear wall | 61 | 53 | 53 |
| Controller right edge Y | 40 | 30.5 | 20.5 |
| J26 mouth Y | −44.5 | −54 | −64 |
| J26 recess from Y −68 | 23.5 | 14 | 4 |
| J26 aperture, depth × height | 12 × 16 | 12 × 13.28 | 12 × 16 |
| Rocker center Z | 99 | 145 | 145 |
| Fuse center Y, Z | 11, 180 | 27, 178 | 27, 178 |

The left edge of each revision is limited by a blind pocket with nominal 3 mm outer stock at the deepest connector and 1 mm clearance to the bare connector end. These are design allowances. A1-E pockets the jack locally. The J26 aperture stops above it, leaving only about 0.5 mm vertical offset between the aperture bottom and jack top. A1-N relieves the PCB edge and both USB bodies. J22 has a thin insulating blank backed by the unperforated wall. The frame has less material along the left rail in A1-N. Do not infer drop strength from the geometry.

The U1 board occupies Y 35–46, Z 116–133 below the rocker. The retaining band and lands reserve space. The red polyline represents a 2.3 mm OD fuse lead to the nearer switch blade. It leaves space for termination and follows a proposed route, not a harness cut length. The straight distance from the fuse’s right end to this blade falls from approximately 85 to 35 mm. The separate capacitor stays at the motor shield. Follow [Rev E](../../../../electronics/v2/rev_e.md) for J22 net wiring, isolation and flash checks.

The header model uses 27.85 measured socket height, 90° male pin elbows, nine representative inward jumper housings (12 × 2.4 × 2.4), 1.5 OD wire and a 6 radius first bend. The two rows face each other over the sensor board. Keep the shunts accessible by unplugging the jumpers first. Confirm actual elbow dimensions, engagement, shunt access and the remaining bundle route before printing. The diagrams omit all other wiring.

## Validation

The nominal 11 × 6 straight plug corridor extends 42 from J26 at X −10.85, Z 158.04. A1-E needs an overmold that fits 14 inside the wall. With an 18 long body, 4 remains outside A1-E and 14 outside A1-N. Use the actual cable to test both finger access and insertion. Model section graphics show plug clearance volumes, not metal contact detail.

Installed solid checks cover changes between groups, including the relocated switch, wire allowance, regulator and door. Unchanged A1 components are reused. Controller removal is screened by moving component bounding boxes forward with the cable, jumpers, mounts, cover and its hardware released. Test the actual parts with power removed. Mount holes and fasteners, lead terminations, strain relief, full wiring, wall flex and fall testing remain open. No PCB was physically modified.

Use FreeCAD Python here with ../../scripts and ../middle on PYTHONPATH. Run revise.py for placement checks, export.py for models and temporary renders, plates.py for illustrated sheets and verify.py for [saved geometry measurements](verification.json). Plate labels use the macOS Arial fonts.
