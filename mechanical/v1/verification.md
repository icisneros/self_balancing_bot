# V1 assembly verification and V2 design checks

[Assembly](assembly/V1_Full.FCStd) · [Portable archive](V1_Full.zip) · [Audit data and file hashes](measurements/V1_Audit.json) · [Teardown evidence](teardown.md)

**Disposition — use V1 as the dimensional reference for V2.** Reprinting the
original geometry will reproduce a known fit problem. The owner confirms
that mounting the motor plate nuts was difficult because they fouled the
bottom enclosure. They recall likely removing material by hand. No record
establishes the shape or extent of the trimming. The saved CAD retains
the original STL geometry. All lengths here are in mm and masses in kg.

## First V2 priority — motor plate access

![Switch-side cross sections showing a socket intersecting both the enclosure and the motor](measurements/V1_NutAccess.png)

The nut needs space to enter and seat. The tool also needs a path while
the motor occupies the adjacent bore. The two requirements differ.

* A regular 5.5 across-flats nut spans about 6.35 across corners. V1 has
  nominal 5.8 relief, reduced further at the rear on the switch side.
  Use the actual nut, including corners and insertion orientation, for the
  printed test. Overlap volumes below do not specify how deep to cut.
* An illustrative 8 outside-diameter socket extending 10 inward from the
  bearing face hits **both the base and motor at all four positions**.
  The center distance from axle to screw is √(10.6² + 12.2²) ≈ 16.16.
  With a diameter 25 motor, a centered round tool has at most 7.32 diameter
  before working clearance, even if the wall is removed. At the existing
  centers an 8 tool intrudes about 0.34 radially into the motor.
* For V2, first try an externally accessible wrench path or relocate the
  through-bolt centers. For a straight 8 socket, the center distance must
  exceed 16.5 plus the selected working allowance. Check the revised wall,
  plate edge, hub and tire together. Keep nuts removable and threads out
  of the printed plastic.
* **Acceptance test.** Print both end-wall interfaces in the intended build
  orientation. Fit actual motors and plates. Start, tighten and remove each
  nut with the intended tool, with no carving or forced seating. Confirm the
  motor remains located after repeated removal and that the wheel turns
  without rubbing. Repeat on the switch-side rear joint specifically.

## Whole assembly audit

The saved design uses all four plate nuts. The separate
[missing-nut model](assembly/V1_FastenersAsFound.FCStd) omits one as a
hypothesis. The physical motor 1 side and reason for the missing nut remain
unconfirmed. Neither that variant nor hidden construction geometry enters
the full assembly pair count.

| Check | Result |
|---|---|
| Printed chassis vs original assembled STL reference | Largest sampled deviation 0.00827 at the torso. All five installed printed parts below 0.01. This measures reconstruction fidelity, not print accuracy. |
| Installed solids | 174 physical-model solids plus 21 wire reservations. Solids include subfeatures of individual components. |
| Static pairs | 18,915 total. Bounding boxes excluded 18,455. FreeCAD intersected the remaining 460. |
| Positive-volume intersections | Exactly four, all between plate nuts and the base. Zero additional intersections, including the wire reservations. |
| Reference assembly and ZIP | All 23 archive members matched the workspace files byte for byte. Reopening an extracted copy with local links produced identical pair counts and volumes. |
| Component tests | Mount, bottom, upper modules, chassis, drivetrain, carrier, electronics, rocker, battery and installation scripts completed. The installation check expects the four conflicts. |

| Plate nut | Base overlap (mm³) |
|---|---:|
| Switch side, rear (−X, +Y) | 6.097508 |
| Switch side, front (+X, +Y) | 0.522065 |
| USB side, rear (−X, −Y) | 0.521539 |
| USB side, front (+X, −Y) | 0.521539 |

## Motion and service access

| Operation | CAD finding and implication |
|---|---|
| Wheel revolution | A full turn preserves position along Y. Both hub inner faces remain at least 3.49 outside the stationary assembly and the wheels at least 6.84. The exposed motor extension fits within the rotating shaft cylinder, which clears the stationary parts. The axle, hub and wheel rotate together. Check real runout, tire flex and unmodeled wheel hardware separately. |
| Motor removal | A straight probe around a 2 across-flats hex driver hits both hub and wheel on each gearbox screw. Remove the wheel and hub first. The four outer plate screws have a clear driver line at the saved spoke angle. Nut access remains constrained. |
| Chassis joints | The same 8 socket probe hits the base from below at both lower seams. The upper pair clears the printed shell. Smaller tools or side-entry access need a separate check. |
| Cap removal | With the top bolts removed and power leads free, the constant torso lip profile and protruding electronics clear the moving cap and its contents. The battery starts 2 above the foam. This tests straight separation only. |
| Carrier withdrawal | After removing the cap and moving loose cables aside, an 80 upward slide clears the torso, switch and remaining fasteners. The model uses compressed lower corners. Actual connector housings and wire slack need a physical service test. |
| Battery servicing | A bare pack passes through the cap opening. Peeling the two pads, finger access and unplugging the XT60 still require a physical check. |

## Remaining checks before freezing V2 dimensions

| Priority | Evidence and next check |
|---|---|
| Mounting hardware | Measure the actual nut and tool, inspect the trimmed end wall if accessible, and try the printed coupon above. Verify bolt lengths and available tightening access at both chassis seams. |
| Electrical stack | Estimated RedBoard nut-to-header gap is 0.013. Measure the nut flats and header setback. Verify the 1.9 shield gap with the tallest pins and mated jumpers. Check the USB plug overmold. |
| Battery and wiring | Proposed XT60 placement leaves 0.4 to the wall. Confirm the closed-cap path, connector grip, slack and lead bends. Test the 3.5 motor terminal corridor, switch leads and lower bundle during withdrawal. |
| Switch and carrier | Test the opening and snap clips on a printed wall. The drawing implies 0.054 total body width allowance. Use a rigid tray coupon to validate sliding fit, corner relief and the USB stop independently of foam compression. |
| Balancing and suspension | Verify IMU signs and tilt after mounting. Weigh each assembly and locate its mass center before changing simulator inertia or assessing V2 stability. Check the tether path and attachment separately. The geometry tests do not validate strength. |

## Repeating the checks

Use the FreeCAD Python environment in the [mechanical guide](../README.md#verification-and-rebuild)
with assertions enabled. From v1/scripts run verify_full.py and
verify_service.py. Each accepts an optional path to V1_Full.FCStd in an
extracted archive. The first checks the baseline counts and four known
clashes. A change to those findings triggers review. The second reports
tool conflicts and checks rotation bounds, cap separation and tray travel.
Run service_view.py to regenerate the section image. Run the ten component
verifiers listed in the [audit data](measurements/V1_Audit.json) as
verify_NAME.py in separate processes. Keep Separation, HubOutset and
TopOffset at zero. The audit covers the saved V1 parameter set.
