# Rev E middle bay alternatives

[A — one plane](A.png) · [A solids](MiddleA.FCStd) · [B — shelves](B.png) · [B solids](MiddleB.FCStd)

Concepts only. No changes to the [B2 release](../../README.md). Both use horizontal PCBs with +X right, +Y rear, +Z up, measured from the front left bottom of the case. In FreeCAD hide Lid to remove the cover or grille. In B hide Frame to expose the decks. The saved compounds are grouped by function and have default CAD colors. The illustrations use component colors.

| Dimension in mm | A | B |
|---|---:|---:|
| Outside W × D × H | 212 × 138 × 66 | 152 × 140 × 114 |
| Wall, roof and floor | 4 | 4 |
| K64F underside origin XYZ | 105, 50, 15 | 39, 54, 64 |
| Shield underside origin XYZ | 26, 50, 15 | 26, 50, 21 |
| AGM01 PCB top Z | 34.25 | 83.25 |
| Header top Z | 42.85 | 91.85 |
| Roof inner Z | 62 | 110 |
| J26 opening center Y, Z | 61.3, 18.15 | 65.3, 67.15 |
| J26 recess from right face | 22.5 | 28.5 |
| Deck W × D × thickness | Integral base | 134 × 128 × 4 |
| Air above shield terminal screws | 36 | 17 |

## Fit basis

- The [prior bay](../../components/ServiceBay/README.md) required opening the populated cover 32 mm to reach the harness. Its modeled shield-to-adapter gap was 1.0852 mm. Both studies remove that opposing-board constraint.
- Retain Ethernet. Use 19.25 and 27.85 from the K64F underside and 2.6 between the jack and AGM01 underside. With 1.575 AGM01 stock this puts the jack top at 15.075. Removing the jack alone leaves the header-controlled spacing unchanged.
- Use the kit's 11 mm female–female M2.5 spacers with feet removed. Four provisional controller seats and two shield seats plus a removable edge restraint are proposed. The gold lip represents its occupied volume. Confirm the shield edge, screw heads, traces and actual K64F mounting features before drilling. Mount the K64F before seating the AGM01. Use recessed or longer base screws as required. A 5 mm screw through an unrecessed 4 mm floor leaves only 1 mm of thread. B has only 2 mm under its lower shelf. Keep hardware flush. Provide positive AGM01 restraint on verified clear board margins.
- Teal housings represent 15 × 2.4 × 3.5 right-angle connections. Amber paths extend to 22 from each socket center before a 6 radius return with 1.5 OD wire. Peak Z above K64F is 27.85 + 1.75 + 12 + 0.75 = 42.35. Rear wall margin for these bends is about 7.1 in A and 5.1 in B. These are sample lanes, not a pin map. Measure the actual connectors and mock up a fully populated bundle, including the remaining route and tie points. Keep wires clear of the sensor and lid.
- The 16 × 12 aperture passes a straight 11 × 6 plug envelope extended 40 from J26. Its side clears the estimated RJ45 by 1.65. Trial the overmold and strain relief. The red cap represents blocked J22. Secure the soldered feed under the controller with a detachable break away from the pads. Follow [Rev E](../../../../electronics/v2/rev_e.md) for pad verification, J21 isolation and flash checks.
- Keep the battery connector upstream outside this study. Bring the positive lead directly to the sleeved axial fuse, then the recessed rocker and switched split. Green is U1, brown is C1 by the shield VM terminal. Reserve insulated supports for both and strain relief at all exits. F1 needs removable clips and service length for replacement of the soldered fuse. The rocker is a geometry reference only. Preserve separate motor and logic routing.

## Service and verification

Disconnect battery and USB first. A requires clear overhead access. Remove the lid, park the wiring and service the selected part. B requires front access. Remove the grille, disconnect the accessible inter-shelf plugs, free external leads and slide the selected shelf forward at least 133 mm, plus hand space. The upper front notch is for the wiring. Teal and gold blocks reserve plug space for signal and power. Include shield I²C, 3.3 V and return, control supply and encoder connections in the final allocation. Lower front openings are for external cables. Confirm plug release and that terminals cannot catch during withdrawal. Add compliant preload at the stops to prevent shelf motion at the IMU.

The script checks positive volume overlap between different functional groups, the plug corridor and an axis-aligned forward sweep of individual shelf component bounds against the fixed frame. It excludes within-group fits, dynamic cables, fasteners, tool paths, heat, RF and impact performance. Before committing to either layout, test an actual stack and cable against the side wall, then fit the harness and perform unpowered retention and fall tests with dummy masses. A has continuous panels with service openings. B's grille leaves more exposure to pointed objects. Neither is sealed or drop-qualified.

To regenerate, use FreeCAD Python with NumPy, Pillow and ../../scripts on PYTHONPATH. Run run.py then plates.py here. The former stages CAD and individual views under /tmp. Copy MiddleA.FCStd and MiddleB.FCStd from there after review. The plate script uses the macOS supplemental Arial fonts.
