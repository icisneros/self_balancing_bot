# V1 interior and V2 design constraints

[Phase 4.10 verification and V2 design checks](verification.md)

The owner confirmed physical interference at the motor plate nuts and recalls
likely hand trimming of the printed base. The location and amount removed
are unknown. Keep the untrimmed V1 geometry as the reference. For V2,
check nut insertion and tool access with the motor installed.

[Phase 4.8](../README.md#phase-48--installed-battery-and-redboard-hardware)
includes the owner-confirmed Geekworm M2.5 × 5+5 standoffs, battery pads and
a proposed routing for both battery leads. Verify the nut-to-header clearance
and XT60 space before designing V2.

Reviewed the original 25 JPEGs in the project archive under `Images/Final Product/disassembled/`.
Photo names below omit `.jpeg`. Dimensions are in mm and masses in kg.
Photos establish layout and visible gaps. Perspective, flexible foam and hidden
surfaces limit dimensional inference. The owner's hands-on checks establish
retention, adhesive type, extraction direction and approximate clearances.

See the [three additional ruler photos and Phase 4.3 inputs](#phase-43-measurement-update) below.

## Evidence by observation number

| Observations | Findings and limits | Photos |
|---|---|---|
| 1–3 | Yellow XT60 discharge pair confirmed. A separate white balance plug and lead lie alongside the pack. Two hook-and-loop pads spaced along the long face couple it to a broad cap wall. The pack sits toward the opening, with space deeper in the cap. The owner reports strong adhesive-backed retention without wobble. Easier removal is a plausible reason for the offset. | battery_connector, battery_mounted_top_chassis, battery_top_chassis_clearance |
| 4–6 | The foam backing sits behind the electronics in the side guides, approximately flush with the upper lip. The package is shown partly withdrawn upward. Looking at the components with TOP up, the controller stack is left of center, IMU upper right, Bluetooth lower right. Shield pins approach the opposite wall. The reported few mm and the exact limiting feature need a physical check with wires dressed. | foam_board_middle_chassis_rails, top_view_middle_chassis, front_view_electronics_package |
| 7, 9, 10 | The lower PCB reads **RedBoard**. Use the SparkFun Uno-compatible board with its small USB socket, reset button and brass standoffs. The Adafruit Motor Shield v2.3 plugs into the board headers. Right-angle jumper sockets keep wiring low. Glue is visible at a standoff foot. The owner identifies hot glue and confirms the fastening method. | closeup_arduino_standoff, closeup_motor_board_and_arduino_mount, side_profile_motor_board_and_arduino, closeup_motor_board_wiring_1, closeup_motor_board_wiring_2, closeup_motor_board_wiring_3, closeup_motor_board_wiring_full |
| 7–8, 10–11 | The MPU6050 header faces down toward the Bluetooth antenna. A protruding pin and uneven support are visible. A slight tilt is consistent with the profile, but its angle cannot be recovered reliably. Both modules use low-profile connections and are glued directly to the carrier per the owner. Bluetooth wiring exits below the board. | IMU_orientation, closeup_top_imu, closeup_side_profile_IMU, closeup_bluetooth_module, closeup_side_profile_bluetooth, side_profile_imu_and_bluetooth |
| 12–13 | Taped bundles, inline jumper connectors and slack span the lower seam. The facing encoder ends have a visible gap. The CAD gap is 3 between encoder ends, distinct from the minimum 0.5 motor-to-enclosure gap. Neither accounts for loose cables or plugs. | bottom_chassis_wiring_bundle, motor_encoder_clearance |
| 14–15 | Motor 1 shows an exposed threaded end where motor 2 shows a nut, consistent with the reported missing nut. Motor 2 has little tool space beside the can. The external view shows daylight between the heads and hub at one wheel position. Actual running clearance and fastener lengths remain unknown. | motor_1_mounting_hardware_interior, motor_2_mounting_hardware_interior, motor_2_mounting_hardware_interior_clearance, motor_mount_wheel_hub_external_clearance |

**Fastener distinction.** The plate has two hole patterns. The upper, widely spaced
pair (21.2 apart, 12.2 above the axle) joins the plate to the enclosure. The
pair on the vertical centerline (17 apart) locates the motor. The visible
outboard nuts beside the can appear to belong to the upper plate fasteners.
Trace the missing nut's screw through the plate before assigning hardware to
the gearbox. Restore the missing hardware and check wheel rotation before powered tests.
The nominal 5 plate-to-hub distance includes the space occupied by screw heads.

## Locating the electronics in FreeCAD

Use the [V1 coordinate frame](../README.md#nominal-geometry). With TOP up in
the component view, image left is USB (−Y), right is switch (+Y), up is +Z.
The foam is against the −X wall and the stack projects toward +X. Use the
physical labels to register views of the loose assembly.

| Datum | Nominal value or constraint |
|---|---|
| Inside width | 112.5 − 2 × 2.5 = 107.5 across flats. A centered 105 board leaves 1.25 per side. The guide tips are 101.5 apart, giving 1.75 engagement per edge before lateral play. |
| Slot | Inner wall X = −16.5 to guide X = −12 gives 4.5 across flats. Internal corner radii reduce usable space. The opposite wall at +16.5 leaves 28.5 from the guide plane for standoffs, boards, pins and wiring. |
| Vertical seat | Stop top Z = 56.5 − 2 = 54.5. Upper lip Z = 129.5, giving **75** to the stops. A flush 78 board ends at 51.5, 3 below the stop tops. |
| Lower cable space | The lower seam is at Z = 37.5. A stop-seated board leaves 17 to the seam, or 14 for the flush 78 case. Connectors hanging below the carrier consume part of this distance. |
| USB opening | −Y wall, center X = −3.3, Z = 107.5. Opening is 11 along X by 12 along Z. Its center is 22 below the flush carrier top. Use this to constrain the RedBoard, then check the actual plug body and insertion path. |
| Switch opening | +Y wall, center X = 0, Z = 93. Opening is 12.5 along X by 19 along Z. Include the interior switch body, adhesive, terminals and lead bends during sliding. |

[FreeCAD fit probe](scripts/check_carrier.py) uses the saved torso and a centered,
rigid, square-edged board flush with the upper lip and touching the guide plane.
Run with the [FreeCAD Python environment](../README.md#verification-and-rebuild).

| Width × height × thickness | Torso intersection (mm³) |
|---|---:|
| 105 × 75 × 4 | 0.000 |
| 105 × 78 × 4 | 11.200 |
| 105 × 75 × 4.5 | 20.338 |
| 105 × 78 × 4.5 | 32.352 |

The 75 high block is a rigid reference for the stop spacing. Use the measured
78 height for reconstruction. Zero overlap permits contact and says nothing
about sliding friction.

## Phase 4.3 measurement update

The owner supplied rough ruler and caliper readings plus three photos from
the same disassembly folder. Use these as adjustable inputs. Retain the
STL-derived chassis geometry for comparison. All distances below are in mm.

| Source | Observation | Modeling decision |
|---|---|---|
| electronics_carrier_width.jpeg | Approximately 105 across the foam. The ruler zero is on the switch side. | Center initially in the 107.5 cavity. |
| electronics_carrier_height.jpeg | Approximately 78, zero near the lower edge. | Use 78 for free height. Keep top offset and corner relief independent. |
| middle_chassis_lip_to_lip_height.jpeg | Approximately 94 overall by owner reading. The ruler zero and lip are slightly offset. | CAD is 96 end to end (4 + 89 + 3). Preserve both values. This reading alone cannot locate the stops or establish uniform shrinkage. |
| Owner calipers and ruler | Foam averages 4, about 3.5 at edges. | Model edge thickness separately. Width and symmetry of thinning are unknown. |
| Owner | RedBoard underside about 5 above foam, including glue and standoffs. | Set the underside 5 from the local component face. At X = −12 this gives X ≈ −7. Include glue only once. |
| Owner | Battery recessed 5 from cap lip, 4 gap at compressed pads and 10 opposite. | Assuming the opening rim at Z = 126.5 and 33 vertical, pack spans Z ≈ 131.5–164.5, center **148**. This is about 17 lower than the saved placement. |

The depth measurements sum to 4 + 20 + 10 = 34 versus 33 available between
CAD flats. Retain the nominal pack. A 3 shift toward the pad wall splits the
discrepancy (3.5 and 9.5 gaps). Prioritizing the 4 pad gap gives a 2.5 shift
and 9 opposite. The owner confirms the pads sit on the rail side (−X).
The assembly uses X = −2.5 and Z = 148. The simulator records this height.

### Approximate component positions

View the component face with TOP up. Measure u from the USB edge toward the
switch and v down from TOP. For the centered carrier, Y = u − 52.5 and
Z = seated top Z − v. The two ruler photos are sideways. Subtract the width
ruler reading from 105 and the height reading from 78. Check visible edges
against front_view_electronics_package.jpeg. Use these as initial PCB center
estimates only, excluding loose wiring and mating plugs.

| PCB | u | v | Registration check |
|---|---:|---:|---|
| Motor Shield v2.3 | ~37 | ~40 | Projected shield center. Locate RedBoard separately by USB and shared headers. |
| MPU6050 | ~89 | ~11 | Top edge about 5 down, switch-side edge about 6 in. Header faces down. |
| Bluetooth | ~90 | ~44 | Below IMU, antenna toward TOP. Lower confidence due to XT60 and wires. |

Allow several mm of adjustment, especially for the elevated shield. The
ruler and PCB surfaces are in different planes. No hole pattern, exact
RedBoard center or standoff coordinates can be read reliably through the shield.

### Seated fit and open questions

The [fit probe](scripts/check_carrier.py) also tests 105 × 78 × 4 with 3.5
edges. It assumes a 3 wide strip per side, thinned equally on both faces.
The strip width and profile are test assumptions. No corner cuts are assumed.

* **Flush with upper lip** — stops still intersect the edges by 9.8 mm³
  combined. The pack starts 2 above the carrier. Local crushing or cutouts
  could explain the fit. Inspect before modeling exact corner relief.
* **Resting on stops** — top projects 3 above the lip, clearing the torso
  and cap. The foam and pack overlap in height by 1. At pack X = −3 the
  rectangular pack intersects the carrier by 77 mm³. At X = +3 they clear.
  This is a conditional check of bare envelopes, excluding pads and cables.

### Phase 4.3 installed condition

The owner confirms the carrier sits flush with the upper lip, both lower
corners are compressed and the battery pads are on the same side as the
rails (−X). Use USB alignment to fine-tune insertion. The cases above
are rigid fit studies. The [installed model](../README.md#phase-43--electronics-carrier)
uses a simplified compressed shape at both stops. At the 5 recess, the
same-wall pack clears the flush foam by 2 vertically. The height to the
tallest shield pin remains unknown. Check it with the stacked board model
and mated headers before drawing conclusions about wall clearance.

### IMU orientation

In IMU_orientation the printed X arrow points toward TOP (+Z body) and the
horizontal arrow points toward USB (−Y body). Interpreting the latter as +Y
sensor gives +Z sensor toward the component face (+X body) by the right-hand
rule. Thus the candidate sensor pitch-rate axis is −Y sensor for +Y body.
Keep the header at the bottom, holes at the top and chip facing outward.
Verify signs with stationary gravity readings and a known forward tilt before
changing firmware or simulation. The simulator's 88.5° convention does not
measure the glue-induced tilt.

## Installed electronics update

Phases 4.3–4.6 are modeled in [V1_Electronics](assembly/V1_Electronics.FCStd).
Keep the photo estimates above as independent observations. The USB-constrained
stack uses (38.29, 34.192) instead of (37, 40). The estimated 1.9 wall gap
in the installed model depends on unmeasured stack and header heights.
The nominal IMU is flat with the documented axis orientation. [Phase 4.7](../README.md#phase-47--zupayipa-rocker-switch) adds the
confirmed Zupayipa rocker to the +Y wall with O toward the wheels. The
closest modeled component is the Bluetooth assembly at about 3 mm. The
switch needs separate space for solder, insulating material and the power
lead bend. Check the full carrier slide with wiring installed.

## Reconstruction sequence

1. Parameterize carrier width, height, thickness, edge relief and top offset.
   Test both seats above. Add a local origin at the upper USB-side corner
   and use distances toward the switch and down from TOP for board locations.
2. Compare the two supplied meshes in `3D Files/Part Models`. FreeCAD reports
   overall bounds of 69.12 × 53.34 × 11.26 for `redboard.stl` and
   71.75 × 55 × 12.6 for `Sparkfun RedBoard (Arduino Uno).stl`. Check socket
   and mounting-hole locations against the photos before selecting one.
   Use standoff height to align USB depth. Stack a simplified v2.3 shield
   with terminal blocks, pins and mated jumpers. No dedicated shield model
   was evident in that folder.
3. Register the MPU6050 STEP by holes and header. Check its header against
   the bent pins. Use an adjustable Bluetooth envelope if the HC-05 SLDPRT
   cannot be imported. Use the front photo for approximate relative placements,
   checking parallax against side views. Keep the switch on the shell.
4. Add two pad envelopes, wall offset, cap-rim setback, XT60 and balance lead.
   Phase 4.8 supersedes the 164.967 upper placement study.
   Use the reported 5 recess from the opening rim as a first estimate. For a face recessed by d from the Z = 126.5 rim and 33
   vertical, center Z = 126.5 + d + 16.5. Check the lip and sloped roof.
5. Add wiring and both screw patterns. Check closed fit, cap removal and
   unplugging, full upward carrier travel, USB cable access, tool access and
   a complete wheel revolution. Preserve separate nominal and as-found hardware states.

## V2 constraints and acceptance checks

| V1 limitation or feature to keep | V2 design and check |
|---|---|
| Foam edges show wear. Hot glue makes board exchange difficult and IMU seating variable. | Use a removable keyed tray with a repeatable stop and flat IMU supports clear of solder tails. Retain boards reversibly. Repeat removal and verify sensor orientation and USB alignment. |
| Strong two-pad battery attachment works, but height and extraction space compete. | Retain high placement and positive restraint. Leave finger or pull-tab access, room for both leads and slack to disconnect the cap without pulling wires. Verify removal with the tray installed. |
| Right-angle headers save depth but transfer space demand toward adjacent boards and seams. | Size for mated plugs and wire bends. Keep the Bluetooth antenna area clear of the IMU header where practical. Check reset, terminal screwdriver and USB access. |
| Loose connectors can snag on the fixed switch or become trapped between shells and encoders. | Provide a defined cable route and service loop with strain relief. Close the seam and withdraw the tray without pinching wires or loading pins. |
| Missing nut, restricted tool access and small hub margin. | Keep accessible external through-fasteners with removable nuts, no embedded hardware or printed threads. Check nut retention, wrench access, screw projection and rotating clearance on both sides. |
| Printed slot size, corner radii and carrier compliance affect fit. | Preserve separately printable modules, simple support-light shapes and suspension loops. Print a short guide coupon with corner relief and several clearances before fixing the rigid tray dimensions. Check tether access with the cap closed. |

## Phase 4.9 follow-up

[Fastener comparison and section views](../README.md#phase-49--motor-hardware-and-wiring-clearance)
distinguish the M3×8 gearbox pair from the inferred M3×12 through hardware.
Verify the width and corner shape of the actual nuts, inspect the reduced
rear recess on the switch side, and identify motor 1 before assigning the
missing nut to a side. All four printed recesses need attention for V2.
The colored cable spaces are provisional. Check the USB-side motor wire
bend and the service loop with the cap disconnected.
