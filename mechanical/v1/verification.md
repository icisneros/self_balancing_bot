# V1 verification and teardown

[Full assembly](assembly/V1_Full.FCStd) · [Baseline audit and hashes](measurements/V1_Audit.json) · [Build instructions](../common/README.md)

## Motor nut access

The owner confirmed interference at the plate nuts. A 5.5 AF nut spans about 6.35 across corners. The nominal relief is 5.8 and narrows at the switch-side rear joint. With axes at X = ±10.6 and Z = 12.2, a straight Ø8 tool hits the base and motor at all four locations. V2 must demonstrate actual insertion, tightening and removal on both ends with motors fitted.

![Nut access sections](measurements/V1_NutAccess.png)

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

## Evidence and assumptions

| Observations | Reconstruction decision |
|---|---|
| 1–3, pack | The Turnigy pack has an XT60 pair and separate balance plug. Two hook-and-loop pads sit against the rail wall (−X). Reported gaps of 4 and 10 plus 20 pack depth exceed the 33 opening by 1. Use X = −2.5 and Z = 148 with a 5 recess. [Battery section](assembly/V1_Battery.png) |
| 4–6, carrier | The 105 × 78 foam is about 4 thick, thinning to 3.5 at the edges. The rigid flush trial overlapped the two stops by 9.8 mm³. Resting on the stops raised the top by 3 and could interfere with the pack. The owner confirmed compressed lower corners and a flush top. The installed model leaves 2 below the battery. [Carrier](assembly/V1_Carrier.png) |
| 7–11, electronics | The RedBoard sits about 5 above the foam on glued standoffs with an Adafruit Motor Shield v2.3. The MPU6050 and Bluetooth board were glued to the carrier. Model the sensor flat, header down, chip out. The arrows suggest sensor +X toward body +Z and sensor +Y toward body −Y. Check gravity and forward tilt before changing firmware. The actual glue angle is unknown. [Electronics](assembly/V1_Electronics.png) |
| 12–13, routing | Inline connectors and taped slack cross the lower seam. The 3 encoder gap and 0.5 motor-to-shell clearance exclude flexible leads. Routing solids reserve space only. [Installation](assembly/V1_Installation.png) |
| 14–15, drive | One exposed thread suggested a missing nut. Preserve the four-nut assembly for comparison. Use the alternate assembly only to study that observation. |
| Switch | The [rocker model](assembly/V1_Rocker.png) estimates clip and blade profiles from [supplied evidence](../common/source/rocker/). Verify the real bezel and soldered terminals. |

The measured torso height was about 94 versus 96 in CAD. Preserve the source geometry. The original photo index, rigid fit trials and measurement notes are in Git at `490327e:mechanical/v1/teardown.md`.

## Repeat the audit

Run `python common/build.py v1 verify` from mechanical. The ten component tests run in fresh processes, followed by the whole assembly and service checks. The recorded hashes refer to the original file bytes. New FreeCAD saves can differ even when the solids match.
