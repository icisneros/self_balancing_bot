# Mechanical design

## V2 chassis design

**Phase 6 complete.** The owner selected [B2 Revision 12](v2/concepts/review12/B2_Service.FCStd) as the baseline for detailed engineering. Its independent front covers allow wired inspection and battery exchange without releasing the structural seams. Physical qualification remains open.

[Phase 6 report (PDF)](v2/documentation/Phase_6.pdf) · [Report source (Markdown)](v2/documentation/Phase_6.md) · [Engineering index](v2/README.md) · [Prototype log](v2/prototypes/README.md)

[Phase 5 specification (PDF)](v2/V2_Mechanical_Specification.pdf) · [Editable specification (Markdown)](v2/V2_Mechanical_Specification.md)

Revision A defines the retained hardware, module interfaces, print and service requirements, and verification plan for the first V2 prototype. Start with the motor plate tool-access test in section 04.

## V1 reconstruction

[Phase 4.10 verification and V2 design checks](v1/verification.md)

The owner confirmed physical interference at the motor plate nuts and recalls
likely hand trimming of the printed base. The location and amount removed
are unknown. Keep the untrimmed V1 geometry as the reference. For V2,
check nut insertion and tool access with the motor installed.

Use **millimeters (mm)** for all mechanical lengths and **kilograms (kg)** for
mass in CAD, drawings, measurements and parts lists. Label derived units explicitly.
Convert mm to m when exporting to simulator fields ending in `_m`.

[Full V1 assembly](v1/assembly/V1_Full.FCStd) · [Populated electronics](v1/assembly/V1_Electronics.FCStd) · [Portable ZIP](v1/V1_Full.zip)

[V1 teardown, electronics fit checks and V2 constraints](v1/teardown.md)

## Linked V1 chassis

[Open the FreeCAD assembly](v1/assembly/V1_Chassis.FCStd) · [Portable ZIP](v1/V1_Chassis.zip)

![Two installed views and an exploded view of the reconstructed solids](v1/assembly/V1_Chassis.png)

Open `assembly/V1_Chassis.FCStd` with the sibling `parts` folder intact.
For a portable copy, extract the whole ZIP first. The assembly uses five
native App::Link instances within an App::Part. Both plates reference the
same MotorMount body. Edit the source documents to change the geometry.
The bottom shell retains its fixed V1 contours as described below.

**Layout → Separation** defaults to 0 mm. Set it to 35 mm for the exploded
view and reset to 0 before measuring or checking fit. Preview colors identify
the four designs. Placements use expressions anchored to the axle frame,
without a joint solver. The upper shells center on their width and depth
and the cap rises with torso SeamHeight. The base seam and plate seats are
fixed V1 datums. Coordinate matching features across files when redesigning.

### Assembly verification

FreeCAD 26.3 reopened the assembly and the original reference. The verifier
compares each pair of installed parts without shifting them to improve the
match. It samples vertices, triangle centroids and edge midpoints in both
directions using the same tessellation settings as the upper modules.

| Installed part | Maximum sampled deviation (mm) |
|---|---:|
| Bottom | 0.007417 |
| Torso | 0.008265 |
| Top | 0.003209 |
| Left motor plate | 0.002127 |
| Right motor plate | 0.002127 |

Across 385,262 samples, all deviations were below 0.01 mm. These are sampled
values. The nominal envelope is 135 mm across plates × 201.5 mm high × 38 mm
deep. Both plate bores and all eight fastener positions aligned. Four
mating pairs had zero solid overlap and six pairs had separate bounds.
In-memory edits raised the torso by 5 mm in height and increased both plate
thicknesses by 0.5 mm from one source edit. The cap followed the torso.
The verifier also exercised and reset the exploded spacing.

With the FreeCAD Python setup below, run `mechanical/v1/scripts/chassis.py`
to regenerate the assembly, `mechanical/v1/scripts/verify_chassis.py` to
check the saved defaults, and `mechanical/v1/scripts/views.py --assembly`
to render the preview. Regeneration replaces manual assembly edits.
Refresh the portable archive from v1 with
`zip V1_Chassis.zip assembly/V1_Chassis.FCStd assembly/V1_Chassis.png parts/*.FCStd`.

## V1 chassis reference

[Open the FreeCAD assembly](v1/reference/V1_Reference.FCStd) • [Full-size views](v1/reference/V1_Views.png)

![Assembled orthographic views and exploded chassis](v1/reference/V1_Views.png)

The five independently selectable meshes have fixed placements. Use Fit All
and an axonometric view in FreeCAD. The preview uses separate colors and moves
parts apart only in the exploded view. There are no hardware models, assembly
constraints, parametric features or production drawings in this phase.

### Sources and revision choice

The [source archive](v1/source) preserves all seven STLs and the motor mount
Fusion archive from Dropbox under `3D Files/Created Parts`. One STL unit is
interpreted as 1 mm. The original print jobs and photos remain in Dropbox.

| Source STL | Count | Evidence |
|---|---:|---|
| Motor Mount v2 | 2 | Two-unit print job, side plate photos and matching base holes |
| bottom_v3 v50 | 1 | Rounded base and matching axle openings |
| torso_v1_extended_19mm | 1 | 89 mm seam spacing, opposite USB and switch ports, matching print job |
| top_v3 v3 | 1 | 60 mm cap, sloping shoulders and two suspension loops |

The original torso and 35 mm extension would put the seams 70 and 105 mm
apart respectively. The older top is 45 mm tall. The 19 mm extension and
60 mm cap best match the assembled robot. Print files support that inference
but cannot establish which individual prints were installed.

### Nominal geometry

Coordinates follow the simulator convention with the origin midway between
the two motor plate bore centers, +X forward, +Y left, +Z up. Forward is a
chosen convention for this reference. The switch is on +Y and USB on −Y.
Source (x, y, z) maps to (z, x, y) after the translations in
[build.py](v1/scripts/build.py). The second plate rotates 180° about global Z.
The top uses the torso's source orientation. Symmetric features alone cannot
establish the historical front of the cap.

| Measurement | mm |
|---|---:|
| Plate to plate along Y | 135 |
| Base width without plates | 130 |
| Torso shell width excluding ears | 112.5 |
| Front to back along X | 38 |
| Bottom to top, excluding wheels | 201.5 |
| Axle to top | 186.5 |
| Lower and upper seam Z | 37.5 and 126.5 |
| Seam spacing | 89 |

The base starts at Z = −15. The torso spans Z = 33.5 to 129.5.
Its 4 mm lower and 3 mm upper lips fit inside adjacent parts, so the
96 mm torso contributes only 89 mm to overall height. The cap ends at
Z = 186.5. These are nominal mesh values, with no correction for print
shrinkage or physical seam gaps.

The three ruler photos in `Images/Final Product` (front_to_back_chassis_thickness,
overall_chassis_height_measurement and seam_to_seam_measurement) agree at the
scale needed to select revisions. Rounded edges, perspective, lens distortion
and partly obscured ruler origins limit accuracy. No photo was used to scale
a mesh. The side profiles and close-ups also agree with the port positions,
external ears, hanging loops and plate arrangement.

### Verification and rebuild

FreeCAD 26.3 reopened the saved file and produced a valid temporary faceted
solid for each mesh. Of ten part pairs, six had disjoint bounds and four
had no solid intersection in OpenCASCADE. This checks nominal interference,
not print clearance or strength. The script checks both rims at each of
eight fastening positions to 0.001 mm numerical tolerance.

- Each seam has two Ø3.7 holes at X = 0, Y = ±60.75.
- Each plate meets the base at Y = ±65 with holes at X = ±10.6, Z = 12.2.
  The base holes are Ø3.4 and plate holes Ø3.5. Fastener sizes remain unverified.

Run from the repository root with FreeCAD's bundled Python on macOS.
The first command after setup regenerates the FCStd and checks it. The second
renders the PNG using NumPy, Pillow and Matplotlib. Close the document before
rebuilding and keep manual edits in a separate file.

```sh
F=/Applications/FreeCAD.app/Contents/Resources
export PYTHONPATH="$F/lib"
"$F/bin/python" mechanical/v1/scripts/build.py
"$F/bin/python" mechanical/v1/scripts/views.py
```

## Phase 2 — Motor Mount v2

[Open MotorMount.FCStd](v1/parts/MotorMount.FCStd) and select **Parameters**
in the model tree. Edit its **Plate dimensions** properties in the Data tab.
The Part Design body pads the outline and cuts a through-all pocket from a
second sketch. Both sketches are fully constrained. No external links or
scripts are needed to edit the saved part. The reference assembly remains
unchanged.

| Parameter | Default (mm) | Meaning |
|---|---:|---|
| Thickness | 2.5 | Pad length |
| BoreDiameter | 12 | Central opening |
| MotorDiameter | 3.5 | Diameter of each motor screw opening |
| MotorPitch | 17 | Vertical center spacing about the bore |
| ChassisDiameter | 3.5 | Diameter of each chassis screw opening |
| ChassisPitch | 21.2 | Horizontal center spacing about the vertical axis |
| ChassisHeight | 12.2 | Row height above the bore center |

The origin is the bore center on the inboard face. Local (X, Y, Z) equals
(−STL Z, STL Y, STL X − 130). The top edge is horizontal in local XY.
The 30 × 30 outline is fixed to preserve the V1 interface. The lower edge
is an R15 semicircle. Each shoulder is a separate interpolating B-spline
through the corresponding STL rim samples with normalized endpoints.
These curves approximate the lost Fusion profile. To reshape the perimeter,
edit the Outline sketch's block constraints or modify the generator.

### Verification against Motor Mount v2.stl

FreeCAD 26.3 reopened one valid solid. Both STL end faces have matching
vertex positions to nine decimal places in the plate plane. Both parts
are straight extrusions of equal thickness. The verifier samples each of
the six contours in both directions at approximately 0.0005 mm intervals
and checks nearest distances. The values are sampled maxima, not certified
bounds or printer tolerances.

| Check | Result |
|---|---:|
| Outside profile | 0.002109 mm |
| Central bore | 0.002141 mm |
| Four screw holes, each | 0.002120 mm |
| STL volume from polygon area × thickness | 1612.260944 mm³ |
| FreeCAD solid volume | 1612.229962 mm³ |
| Relative volume change | −0.001922% |

The smooth circles differ slightly from STL chords. Hole centers and vertex
radii match within 0.00001 mm. The verifier also raises each parameter by
0.2 mm separately, checks the resulting solid and hole dimensions on both
faces, then restores the default in memory. Large edits can break through
the plate edges and should be checked separately.

Using the FreeCAD Python setup above, run the second command alone to verify
the saved defaults. The first regenerates the model and replaces manual edits.
The verifier uses NumPy and SciPy.

```sh
"$F/bin/python" mechanical/v1/scripts/motor_mount.py
"$F/bin/python" mechanical/v1/scripts/verify_mount.py
```

## Phase 2 — Bottom motor enclosure

[Open Bottom.FCStd](v1/parts/Bottom.FCStd). Select **Parameters** in the
tree and use the Data tab to edit the 11 dimensions below. **BottomEnclosure**
is the finished solid. The saved document is self-contained.

| Property | Default (mm) | Meaning |
|---|---:|---|
| MotorDiameter | 26 | Axial passage through both ends and the four ribs |
| PlateHoleDiameter | 3.4 | Four holes in the end walls, mating with Ø3.5 plate holes |
| PlatePitch | 21.2 | Center spacing across each end wall |
| PlateHeight | 12.2 | Hole center height above the motor axis |
| EarDiameter | 3.7 | Two vertical torso fastener holes |
| EarPitch | 121.5 | Center spacing between ears |
| RibWidth | 2 | Shared thickness along the axle |
| Rib1Center, Rib2Center | 22.66, 44.333 | First two rib centers from the X = 0 end |
| Rib3Center, Rib4Center | 85.68, 107.34 | Remaining rib centers from the same end |

The part retains the STL frame. X runs along the axle from 0 to 130, Y runs
up from −15 to 37.5, and Z spans −19 to 19. For assembly coordinates use
(Z, X − 65, Y). Plate holes are at Z = ±10.6. Ear centers are at X = 4.25
and 125.75, Z = 0. The separate motor plate and reference assembly are
unchanged. Changes to mating dimensions must be coordinated across parts.

### Construction and limitations

This is a hybrid parametric solid. The generator strips the original ribs
and drill surfaces from bottom_v3 v50.stl, closes the blank, and preserves
the original faceted compound curves, end reliefs and torso socket. The
shell envelope, wall thickness and socket shape are fixed. Four extruded
sketches overlap the inner walls and fuse into the blank. Their cross-sections
are locked. Keep ribs within the straight portion and clear of the ends.

Native cylindrical tools cut the seven passages. Two sectors share the same
bore diameter to keep the motor surface divided near the rib roots. In tests,
a single continuous cylindrical face produced erroneous triangles across
the passage when tessellated. Preserve this division when exporting.

### Verification against bottom_v3 v50.stl

FreeCAD 26.3 reopened one valid solid measuring 130 × 52.5 × 38 mm.
The verifier checks the envelope, rib extrusions and cylindrical features,
then meshes the saved solid with 0.0005 mm linear and 0.03 rad angular
deflection. It compares vertices, edge midpoints and triangle centroids
to the nearest triangle on the other surface using VTK.

| Check | Result |
|---|---:|
| STL volume from oriented triangles | 40,276.220 mm³ |
| FreeCAD solid volume | 40,242.110 mm³ |
| Relative volume change | −0.08469% |
| STL to CAD mesh, 35,546 samples | 0.007417 mm maximum |
| CAD mesh to STL, 73,712 samples | 0.007417 mm maximum |

Both peaks are on the motor passage. A 93-sided polygon inscribed in a
13 mm radius circle has a midpoint radial gap of about 0.00742 mm.
These are sampled deviations, not certified bounds or print tolerances.
The test also changes all 11 dimensions together by +0.1 mm in memory,
checks the result and restores the defaults. Arbitrary edits have not been
tested.

With the FreeCAD Python setup above, the first command regenerates the file
and replaces manual edits. Run only the second command to verify the saved
defaults. The scripts use NumPy and the verifier also uses VTK.

```sh
"$F/bin/python" mechanical/v1/scripts/bottom.py
"$F/bin/python" mechanical/v1/scripts/verify_bottom.py
```

## Phase 2 — Extended torso and V3 top

[Open Torso.FCStd](v1/parts/Torso.FCStd) · [Open Top.FCStd](v1/parts/Top.FCStd)

Select **Params** in each document and edit **Dimensions** in the Data tab.
The finished solids are **TorsoFinished** and **TopFinished**. Both files
use native FreeCAD solids, fillets, extruded sketches and Boolean operations.
Neither depends on an STL, a macro or the other file to recompute. The fixed
sketch profiles preserve the tab curves, suspension arches and roof slope.
Keep shared dimensions coordinated manually when changing either part.

All lengths are in mm. Both models keep the STL coordinates with X across
the width, Y upward and Z along the depth. Place the top at (0, 70, 0)
and the bottom at (−8.75, −56.5, 19) relative to the default torso.
For a different SeamHeight, set the top Y translation to SeamHeight − 19.

| Shared parameter | Default | Meaning |
|---|---:|---|
| ShellWidth, ShellDepth | 112.5, 38 | Outside shell, excluding tabs |
| Wall, TabThickness | 2.5, 2.5 | Shell wall and fastening tab thickness |
| HoleDiameter, HoleOffset | 3.7, 4.5 | Through-hole diameter and center distance outward from side wall |

### Torso — torso_v1_extended_19mm.stl

The lower seam stays at Y = −19. The USB port is on the X = 0 wall and
the switch is on the opposite wall. Bottom and Front coordinates locate
each opening's minimum Y and Z relative to the source origin.

| Parameter | Default |
|---|---:|
| SeamHeight | 89 |
| LowerLip, UpperLip, LipInset | 4, 3, 1.5 |
| UsbHeight, UsbWidth, UsbBottom, UsbFront | 12, 11, 45, 10.2 |
| SwitchHeight, SwitchWidth, SwitchBottom, SwitchFront | 19, 12.5, 27, 12.75 |
| GuideReach, GuideThickness, GuideFront, StopHeight | 3, 1, 7, 1.6 |

The lips extend beyond the seams to give 96 total height. The lower tabs
use R3 roots and the upper tabs use R2.5 roots. Each internal guide runs
to the upper seam with a stop ending at Y = −2.

### Top — top_v3 v3.stl

| Parameter | Default | Meaning |
|---|---:|---|
| CapHeight | 60 | Seam to flat roof |
| SocketDepth, SocketInset | 3.5, 0.9 | Lip recess depth and distance from outer faces |
| RoofDrop | 13.5 | Vertical drop from flat roof to side at a fixed 0.72 slope |
| LoopOffset | 0 | Vertical adjustment of both suspension loops relative to the shoulder |

The roof cavity uses the wall thickness measured normal to the slope.
At nominal dimensions the upper lip has 0.5 axial clearance and 0.6
clearance per side along the socket flats. These are design clearances.
Print variation and suspension strength require physical testing.

### Verification

FreeCAD 26.3 reopened both files as single valid solids. The verifier meshes
each at 0.0005 mm linear and 0.03 rad angular deflection and samples vertices,
edge midpoints and face centroids against the nearest opposite triangle.

| Check | Torso | Top |
|---|---:|---:|
| STL volume (mm³) | 66,908.825 | 48,716.433 |
| Solid volume (mm³) | 66,908.925 | 48,716.441 |
| Volume change | +0.000149% | +0.000016% |
| STL to CAD mesh maximum (mm) | 0.008251 | 0.003211 |
| CAD mesh to STL maximum (mm) | 0.008265 | 0.003211 |
| Total samples | 73,872 | 66,588 |

The largest sampled deviations occur at the torso's lower tab blend and
the top's rounded shell corner. These sampled distances are estimates,
not guaranteed bounds. The verifier increases each parameter individually
by 0.1 mm, checks for a changed valid solid, restores the default and checks
the volume. Larger or combined edits may require adjusting adjacent features.

With the FreeCAD Python setup above, the first command replaces both models.
The second checks the saved defaults and requires Bottom.FCStd, NumPy and VTK.

```sh
"$F/bin/python" mechanical/v1/scripts/upper.py
"$F/bin/python" mechanical/v1/scripts/verify_upper.py
```

All 22 torso and 11 top edits passed. At the restored defaults the upper
and lower seams showed no solid overlap. Each mating face had both Ø3.7
hole rims centered at X = −4.5 and 117, Z = 19 in the torso frame.

## Phase 3 — Engineering drawings, revision A

[Combined A3 PDF](v1/drawings/V1_Engineering.pdf) · [TechDraw book](v1/drawings/V1_Drawings.FCStd) · [Complete package](v1/V1_Engineering.zip)

| Sheet | Content |
|---|---|
| [01](v1/drawings/V1-01.pdf) | Overall dimensions and installed views |
| [02](v1/drawings/V1-02.pdf) | Exploded chassis, printed BOM and hardware positions |
| [03](v1/drawings/V1-03.pdf) | Motor mount and bore pattern |
| [04](v1/drawings/V1-04.pdf) | Bottom enclosure, motor passage and rib section |
| [05](v1/drawings/V1-05.pdf) | Torso, openings and internal guides |
| [06](v1/drawings/V1-06.pdf) | Top, socket, roof and suspension loops |
| [07](v1/drawings/V1-07.pdf) | Mating sections and clearances |
| [08](v1/drawings/V1-08.pdf) | Fastener coordinate schedule |
| [09](v1/drawings/V1-09.pdf) | Suggested assembly and inspection sequence |

Print at actual size on A3 landscape. Dimensions refer to the nominal V1
models in mm. Mass is in kg when measured. Use the solids for complex
profiles. The drawings do not establish production tolerances, fastener
threads, screw lengths, print settings, tightening torque or suspension
capacity. Check hardware and print fit on the physical assembly.

The TechDraw book embeds the sheet artwork in nine SVG templates. Double-click
a sheet to view it. This is a static issue, without associative dimension
objects. The generators use TechDraw projections, OpenCASCADE sections and
projected mesh silhouettes for the faceted base. Annotation values and view
positions are specific to the verified V1 defaults. For a revision, update
and recheck the annotations and layout when regenerating geometry.

Run from the repository root. Use the FreeCAD environment described above
for the first and last scripts, and a Python with ReportLab and pypdf for
the middle script. The layout script uses macOS Arial fonts. FreeCAD needs
a writable temporary directory for TechDraw templates.

```sh
tmpdir=$(mktemp -d)
F=/Applications/FreeCAD.app/Contents/Resources
PYTHONPATH="$F/lib" "$F/bin/python" mechanical/v1/scripts/drawing_geometry.py "$tmpdir/geometry.json"
python3 mechanical/v1/scripts/drawings.py "$tmpdir/geometry.json"
FREECAD_USER_HOME="$tmpdir" FREECAD_USER_DATA="$tmpdir" FREECAD_USER_TEMP="$tmpdir" PYTHONPATH="$F/lib" "$F/bin/python" mechanical/v1/scripts/drawing_book.py
```

## Phase 4 — V1 drivetrain

[Open V1_Drivetrain.FCStd](v1/assembly/V1_Drivetrain.FCStd) · [Portable assembly](v1/V1_Drivetrain.zip)

![Installed chassis, wheel and motor geometry](v1/assembly/V1_Drivetrain.png)

Open the top-level drivetrain document with the complete assembly and parts
directories together. The ZIP includes all nine required FCStd files. Frame
links to the parametric V1_Chassis group. Keep its Layout.Separation at zero.
LeftDrive (+Y) is on the switch side, RightDrive (−Y) on the USB side.
Each side reuses the same three rigid STEP imports. The original chassis
assembly and drawing issue remain available independently.

### Model selection and assembly assumptions

The source folder contains copies of the three supplied Part Models STEP files.
The 34–47 encoder geometry represents the 34:1 motor identified in robot.yaml.
Set the motor face on the plate's inner face at |Y| = 65, align its holes
vertically and point the encoder leads up into the center cavity. Lead
orientation is inferred from the available space. Flexible cable runs are
not modeled. The shaft flat faces +Z in this static pose. Hub set-screw
axes point toward the flat, and a diagonal pair of the hub's four holes
matches the wheel's two through holes on a 12.7 pitch circle.

DriveLayout.HubOutset defaults to 0 mm. This seats the outboard hub face
flush with the tip of the 12.5 mm shaft. A positive value moves each hub
and wheel outward together and reduces shaft engagement. No measurement
confirms that insertion depth. The wheel's split boss points outward.
The supplied wheel has raised markings 0.10 mm above the inner web.
Seating the web flush caused 1.124 mm³ overlap per side. The model seats
the raised surfaces against the hub instead. Neither STEP was trimmed.
Actual markings and compression under screw load may differ.

### Fit checks at the default position

| Quantity | Nominal mm |
|---|---:|
| Motor-to-enclosure minimum on either side | 0.50 |
| Rear encoder to opposite encoder | 3.00 |
| Plate outside to hub inside | 5.00 |
| Shaft diameter / hub bore diameter | 4 / 4 |
| Shaft tip to wheel | 0.10 |
| Wheel center from axle midpoint | 79.85 |
| Tire center spacing | 159.70 |
| Width across tire edges / outer split bosses | 167.70 / 173.70 |
| Floor to printed base / roof | 20 / 221.50 |

The Ø25 gearbox sits in the Ø26 passage. The nominal shaft and hub
diameters give no modeled diametral allowance. Check actual shaft fit
and cable routing before relying on these dimensions. The 11 placed
solids yielded zero positive-volume overlap across all 45 pairs involving
a new part. The checker excludes 35 by disjoint bounds, then intersects
the other ten. It also checks mating axes, contact and spacing. This is
a static geometric check. Fasteners, insertion paths, loaded tire deflection
and motor operation are outside the check.

### Photo comparison

The full assembly photograph shows tire edges near the ends of the roughly
170 mm ruler span. The horizontal lower close-up shows exposed shaft between
plate and hub, consistent with a gap around one quarter of the 19 mm hub
diameter. The wheel and side-plate close-ups show five spokes, an outward
split boss and two opposing screw heads with the metal hub behind the wheel.
These support the configuration and approximate spacing. Wheel rotation
is arbitrary. Perspective and the unobservable shaft insertion prevent
extracting a precise track from these photographs.

Using the FreeCAD Python setup above, run scripts in v1/scripts in this order
for a rebuild. drivetrain.py regenerates the three normalized imports and
the top-level assembly. verify_drive.py checks the saved nominal model,
then exercises HubOutset in memory. views.py --drive renders the preview.

## Fusion 360 progress screenshots — dimensional cross-check

Compared all eight images in the original project's `Images/Progress`
folder with the saved FreeCAD solids. Dimensions below are in mm.
Screenshots show work in progress across several revisions. Values come
from displayed measurements, not from scaling the images.

| Screenshot (.PNG) | Fusion | Saved model |
|---|---|---|
| 130mm_is_good_length | 130.00 | Bottom enclosure end faces 130.00 apart, excluding plates. Encoder leads point upward in the center as modeled. |
| body_length | 112.50 | Base upper shoulder spans 8.75 to 121.25 along its local X. Torso and top shell widths are also 112.50 without tabs. |
| body_width | 38.00 | Base depth −19 to +19. Torso and top depth 38.00. |
| inside_width | 107.50 | Torso side walls at local X = 2.50 and 110.00. The guide rails locally reduce clear width to 101.50. |
| offset_2_5mm | 2.50 | The base has vertices at (11.27492, 35, −19) and (11.27492, 37.5, −19). The first matches the displayed coordinates to three decimals. The screenshot crops the second coordinate readout. |
| motor_mount_screw_holes | ±10.60 horizontal, 12.20 up, Ø3.40 and Ø5.80 | All four base holes are Ø3.40 on the indicated centers. The outer circle describes the relief below. The separate plates use Ø3.50 on the same axes. |
| motor_mount_screw_holes_int_cut | −2.50 start, −6.50 cut, 0° taper | Inward from each end, the first 2.50 is the end wall. Three reliefs have the expected Ø5.80 profile to 9.00 from the end. See exception below. |
| redboard_dc_solderpoints | No mechanical dimension | Electrical layout with highlighted power and ground pads. |

### Base relief exception

Fusion shows four selected profiles. The original bottom_v3 v50 STL and
Bottom.FCStd both retain extra material behind the **rear (−X) screw on
the switch side (+Y)**. The through hole is present. Do not assume a full
Ø5.80 cylindrical clearance behind it. Nothing was changed in the CAD.

To reproduce the check, intersect the base with a line parallel to local Z
at local Y = 12.20. At local X = 5 and 8 the two inside surfaces lie at
Z = ±13.495. At X = 122 and 125 they lie at −12.581 and +13.495. Both
the mesh and solid give the same readings to 0.001. The nominal relief
reaches 10.60 + 2.90 = 13.50. The reduced side has about 0.91 less space
at these sections. This is a local radial difference, not a change to
the 6.50 axial cut length. The screenshot alone cannot establish design
intent or the fit of unmodeled hardware. Check the physical fastener
before reusing this detail in V2.

## Phase 4 — Turnigy battery in the upper cover

[Full V1 assembly](v1/assembly/V1_Full.FCStd) · [Battery part](v1/parts/Turnigy1000.FCStd) · [Portable ZIP](v1/V1_Full.zip)

![Nominal pack position in two central sections](v1/assembly/V1_Battery.png)

Open V1_Full.FCStd with the sibling parts directory intact. It links the V1
chassis, both drive groups, the battery, the populated electronics package and the rocker switch. The earlier assemblies remain
available separately. Keep the chassis Separation at zero when checking fit.

The project workbook (Documents/parts_list.xlsx, Sheet1 B40:G40) lists one
Turnigy 1000 mAh 3S 20C pack with JST connector. Datasheets/turnigy_spec.png
gives 3S1P, 11.1 V, 0.087 kg and 77 × 33 × 20 mm. Both dimension sources
agree on size. The installed pack has **XT60 discharge** per the owner and
battery_connector.jpeg. This supersedes the workbook and catalog photo for
the actual robot. The spec identifies JST-XH for the separate balance lead.

[Phase 4.8](#phase-48--installed-battery-and-redboard-hardware) replaces
the earlier roof study with the measured rim recess and rail-side pads.
Keep the pack's specified 0.087 kg inclusive of leads when estimating mass.
Its geometric center is an approximation for its mass center.

## Phase 4.3 — Electronics carrier

[Full assembly](v1/assembly/V1_Full.FCStd) · [Electronics package](v1/assembly/V1_Electronics.FCStd) · [Foam carrier](v1/parts/ElectronicsCarrier.FCStd) · [Portable ZIP](v1/V1_Full.zip)

![Foam carrier and sections through the rail stop and center](v1/assembly/V1_Carrier.png)

Extract the ZIP with its folder structure intact. Open V1_Full and hide
Chassis and Battery to inspect Electronics, or open V1_Electronics independently.
Keep chassis Separation at zero for fit checks.

* **ElectronicsCarrier → Foam** controls the 105 × 78 × 4 backing and 3.5 thick
  edges. The owner confirmed lower corner compression. The installed shape
  approximates this by shortening two 3 wide edge strips by 3.25 at the
  bottom. These two dimensions are adjustable modeling assumptions. The
  resulting 0.25 above each stop is a modeling clearance, not a measured gap
  or a cutting instruction. Set CornerRise to zero to inspect the uncompressed ends.
* **V1_Full → CarrierLayout → TopOffset** is zero for the observed flush
  position. Positive values raise the board for USB alignment. The carrier
  follows the torso lip and guide plane. Nominal limits are X −16 to −12,
  Y −52.5 to 52.5 and Z 51.5 to 129.5. Recheck fit after adjustments.
* **V1_Electronics → BoardLayout** stores the 5 RedBoard underside gap
  including adhesive and the [estimated PCB centers](v1/teardown.md#approximate-component-positions).
  Origin is the upper USB corner on the component plane. Across follows +Y
  and Down follows −Z. The populated package below uses these parameters. The shield center has
  been adjusted to align the RedBoard USB connector.

The saved carrier clears the 12 existing solids. With the cap and battery
removed, the three swept rectangular regions clear the remaining assembly
through 80 upward travel. This tests removal of the bare carrier only.
The installed battery clears the foam by 2 vertically.

For a clean rebuild use the FreeCAD Python environment above. Run battery.py
first if rebuilding the battery stage, then carrier.py to create the two
carrier documents and extend V1_Full. The generators overwrite generated
files. Run verify_carrier.py to check saved links, interference, withdrawal
and parameter changes. It also accepts a relocated V1_Full.FCStd path.
Run carrier_view.py for the figure, then call carrier.archive() in the scripts
directory to refresh the ZIP after regenerating the figure.

## Phases 4.4–4.6 — Populated V1 electronics

[Full FreeCAD assembly](v1/assembly/V1_Full.FCStd) · [Electronics subassembly](v1/assembly/V1_Electronics.FCStd) · [Portable ZIP](v1/V1_Full.zip)

![Electronics package with and without the motor shield and a side view](v1/assembly/V1_Electronics.png)

**Saved view convention.** Keep all installed parts visible in V1_Full,
including Cap in the linked chassis. Use the chassis link's material override
(72% transparency) to see inside. Preserve the separate chassis appearance.
The comparison illustration temporarily omits the shield in its first panel.
The installed assembly keeps it visible.

Edit **BoardLayout** in V1_Electronics. Across is measured from the USB edge
toward the switch and Down from TOP. Both boards in the stack move together.
The mounting heights, center locations, pin projection and effective adhesive
thicknesses are native FreeCAD parameters. Component details imported or built
as fixed solids can be regenerated with [electronics.py](v1/scripts/electronics.py).
Dimensions below are mm. They describe a mechanical fit model.

| Component | Basis and limitations |
|---|---|
| RedBoard and posts | Selected the detailed redboard.stl over the single-shell Sparkfun alternative. The detailed mesh resolves the socket and four separate headers. Reconstructed the 1.6 board with 53.34 height and an assumed 68.58 overall width to complete the clipped mounting end at 66.04. Four hex supports represent the 5 combined glue and standoff gap. Hole locations and support count are provisional, unsuitable as a drilling pattern. |
| USB registration | Socket face center in body coordinates (−3.45, −49.35, 107.50). The wall opening center is X −3.3, Z 107.5. A straight path spanning the socket clears the wall. The face is recessed about 4.4 from the inside wall. Actual cable overmold fit remains open. |
| Adafruit Motor Shield v2.3 | Photo-based PCB and component envelopes with mated headers, right-angle sockets, capacitors, drivers, screw terminals and servo pins. No dedicated model was found. Center (38.29, 34.192) on the foam follows USB alignment, about 6 higher than the photo estimate. StackPitch 11.5 between board undersides and PinProjection 8.5 above the shield face are estimates. |
| MPU6050 | Center (89, 11). The supplied STEP provides the board, holes and selected face components. The straight connector is replaced by a downward elbow and pins. Holes face TOP. Assumed 0.7 adhesive and zero tilt. The observed small tilt has no measured angle. |
| HC-05 | Center (90, 44). A 16 × 38 estimate with radio, antenna toward the IMU, downward header and 0.5 adhesive. The supplied SolidWorks part was not imported. Check physical dimensions before V2. |

The populated package projects 26.6 from the foam face, leaving **1.9 estimated**
to the inner wall. At fixed carrier depth each extra mm of post height,
stack spacing or servo pin projection consumes one mm of this margin.
The calculated gap between the IMU pin ends and the Bluetooth board is
only 0.36 vertically. Check jumper housings around the antenna when adding
wiring. A positive clearance between the bare solids does not validate
a wired assembly. The shell-mounted switch is added in Phase 4.7. Cabling and actual adhesive
shapes remain outside the model. See Phase 4.8 for the installed battery placement.

### Verification and regeneration

Use the FreeCAD Python environment above. Run scripts from v1/scripts in a
working copy. The saved files need no macros. The portable ZIP includes the
linked documents and diagrams. Keep the assembly and parts directories together.

1. For a clean rebuild, generate the battery and phase 4.3 carrier first.
   These generators replace downstream assemblies. Run electronics.py once
   on the phase 4.3 package with the [local source models](v1/source/electronics).
2. Run finish_electronics.py with FreeCAD GUI Python to set colors, show all
   installed components, refresh links and save. Run electronics_camera.py
   for the opening views. Run finish_electronics.py --verify in a fresh process
   to read back visibility, colors and the chassis material.
3. Run verify_carrier.py, verify_battery.py and verify_electronics.py. Each
   accepts an optional full assembly path for testing a relocated archive.
   The electronics check compares individual solids, tests the installed
   assembly against existing parts and checks 80 of upward travel after cap
   and battery removal using the bounding prisms of the populated parts.
   It also checks USB access, mounting contact and edits to BoardLayout.
4. Run carrier_view.py and electronics_view.py, then call carrier.archive()
   from the scripts directory to refresh V1_Full.zip.

## Phase 4.7 — Zupayipa rocker switch

[Full assembly](v1/assembly/V1_Full.FCStd) · [Switch part](v1/parts/ZupayipaRocker.FCStd) · [Portable ZIP](v1/V1_Full.zip) · [Drawing](v1/source/rocker/zupayipa_rocker_switch_dimensions.png) · [Photo](v1/source/rocker/zupayipa_rocker_switch.png)

![Rocker orientation, section through both terminal slots and Bluetooth clearance](v1/assembly/V1_Rocker.png)

The owner confirmed **O toward the wheels**. The switch is a separate link
in V1_Full. It follows the torso's +Y opening, independently of the sliding
carrier. Its mounting face is centered at (0, 56.25, 93) in the axle frame.
The assembly opens looking toward the switch side with all installed links
visible. The illustration shows the O end raised for identification. It does
not establish the electrical state or terminal assignments.

| Dimension | Drawing (inches) | Nominal mm |
|---|---:|---:|
| Bezel height × width | 0.82 × 0.59 | 20.828 × 14.986 |
| Straight bezel band | 0.078 | 1.9812 |
| Body height × width | 0.63 × 0.49 | 16.002 × 12.446 |
| Body depth below bezel | 0.43 | 10.922 |
| Span over retention clips | 0.75 | 19.050 |

**Fit in the existing 19 × 12.5 opening.** The rigid body has just 0.054
total width allowance. The clip span exceeds the opening height by 0.05.
These differences are smaller than the precision implied by drawing values
rounded to hundredths of an inch. They do not establish a reliable snap fit.
The bezel overlaps the opening by 0.914 at each end and 1.243 on each side.
The model places expanded shoulders 2.6 behind the outer face, just beyond
the 2.5 wall, with narrower necks inside the opening. The owner’s installed
switch and the visible adhesive are the fit references. For V2, test the
opening, edge retention and removal on a coupon printed at the actual wall
thickness. Keep the switch on the shell and allow access to the tabs.

**Model assumptions.** Edit Dims in the part for the principal dimensions,
clip shoulder depth and terminal pitch. The fixed bevel, curved paddle,
markings, simplified spring profiles, 4.8-wide slotted tabs and bosses
approximate the drawing and photo. Tab projection beyond the body is
estimated at 8, pitch at 6, with one central and one lower tab. They reach
16.422 inside the inner wall. Recheck the fixed details after resizing.
No solder, leads, adhesive fillet, flexible insertion or actuation simulation
is included.

**Checks.** Saved solids clear the other installed parts. The closest gap is
2.99 to the modeled Bluetooth module. Bare tabs clear the package by at
least 5.1. These are CAD distances based on estimated board locations. The
80 upward removal sweep of the electronics clears the stationary switch
with the cap off. Verify cable bends and unplugging separately. No battery
placement changes were made.

**Regeneration.** After Phase 4.6, run rocker.py using FreeCAD Python, then
finish_rocker.py using FreeCAD GUI Python for appearance. Run rocker_view.py
to frame the views and update the figure and archive. Run verify_rocker.py
with an optional path to V1_Full.FCStd for relocation, orientation, fit,
extraction and parameter checks. Use finish_rocker.py --verify for the
saved color and visibility check.

## Phase 4.8 — Installed battery and RedBoard hardware

[Full assembly](v1/assembly/V1_Full.FCStd) · [Electronics](v1/assembly/V1_Electronics.FCStd) · [Lead and plug model](v1/parts/TurnigyHarness.FCStd) · [ZIP](v1/V1_Full.zip)

**RedBoard mounting.** The [Geekworm kit](v1/source/electronics/standoffs.png)
and owner identify M2.5 × 5+5 male/female posts. The brass body supports
the PCB at 5. The stud runs 5 through the PCB and nut, as indicated by
closeup_arduino_standoff.jpeg. The 1.6 board leaves 3.4 above it before
the nut. BoardLayout.SpacerBody + GlueLift drives BoardStandoffHeight.
Default GlueLift is zero because the measured combined gap was about 5.
The effective support plane stays at X = −7. USB registration and the
estimated 1.9 shield margin are unchanged.

Four positions remain provisional. The studs are smooth diameter envelopes.
The female bores, threads and adhesive fillets are omitted. Estimated nuts
are 4 across flats and 2 thick. The nearest nut has only 0.013 nominal
clearance to the simplified header. Verify actual nut width, orientation
and header setback before deriving a V2 mounting pattern from this geometry.

**BatteryLayout in V1_Full.** RimRecess = 5 from the cap opening and
PadGap = 4 on the rail side (−X). Centered laterally, the installed pack
center is (−2.5, 0, 148). Its bounds are X −12.5 to 7.5, Y ±38.5 and
Z 131.5 to 164.5. The nominal cavity is 33 deep. A 20 pack and 4 pad gap
leave 9 opposite, consistent within 1 with the ruler estimate. The two
compressed hook-and-loop pairs are modeled as effective 4 × 18 × 20 pads
with estimated 35 center spacing along Y. Edit PadSpacing, PadWidth and
PadHeight to refine their footprint. Both pads touch the wall and pack.

**Proposed cable placement.** The photos establish the XT60, separate
balance lead and two pads. The closed-cap wire path is unknown. The model
assumes +Y lead exit, two 3.2 diameter power wires, four 1.3 balance wires,
a mated 8.2 × 32 × 16 XT60 envelope and a 6 × 9 × 12 four-position JST-XH
envelope. Connector shapes and bends are space estimates. Short robot-side
pigtails end before the torso wiring. The two connector levels share the
9 gap. At the XT60 the modeled wall clearance is **0.4**. Confirm wire
slack, physical connector dimensions and access for unplugging before
using this routing for V2. The harness translates with the pack. Recheck
wire exits after resizing the pack or adjusting the pad gap.

**Verification.** The installed pack has 2 above the carrier. The bare pack
can pass straight through the open cap. Tests include pad contact, housing
and connector overlap, stud and nut geometry, and changes to the torso,
recess and pad thickness. They do not simulate peeling the pads, connector
separation, wire flex or a wired removal sequence.

**Rebuild on a working copy.** After the Phase 4.7 scripts, use FreeCAD
Python to run power_install.py. Run finish_power.py with FreeCAD GUI Python
to apply appearance and --verify in a new process to read it back. Run
electronics_view.py then battery_view.py to update the illustrations and ZIP.
Run verify_battery.py, verify_rocker.py, verify_carrier.py and
verify_electronics.py on the saved assembly or pass a relocated V1_Full.FCStd.
The original battery.py is an early-stage generator that resets V1_Full.

## Phase 4.9 — Motor hardware and wiring clearance

[Full assembly](v1/assembly/V1_Full.FCStd) · [Complete hardware](v1/assembly/V1_Fasteners.FCStd) · [Missing-nut hypothesis](v1/assembly/V1_FastenersAsFound.FCStd) · [Wiring space](v1/assembly/V1_Wiring.FCStd) · [Portable ZIP](v1/V1_Full.zip)

![Wiring reservations and nut interference in two sections](v1/assembly/V1_Installation.png)

The [2017 sketch](v1/source/fasteners/IMG_3116.jpeg) labels the gearbox
pair M3-8 and measures the M3 hex nut at 5.5 across flats. The
[kit](v1/source/fasteners/mounting_fastener_dimensions.png) includes M3
lengths 8, 12, 16 and 20. M4 and M5 shanks exceed the measured openings.
These are reconstruction choices for the original V1 assembly. Preserve
the source geometry and check the physical screws before reassembly.

| Joint | Selected hardware for both sides | Evidence |
|---|---|---|
| Motor face to plate | 4 × M3×8, threaded gearbox | 17 pitch, 2.5 plate, 5.5 insertion. The sketch and fitting limit agree. |
| Plate to end wall | 4 × M3×12 plus 4 nuts in the complete model | Two upper holes per side at X ±10.6 and Z 12.2. The grip is 2.5 + 2.5. The exposed ends in the motor 2 photos support the longer screw. |
| Lower and upper module tabs | 4 × M3×12 plus 4 nuts | Two per seam at Y ±60.75. Both closeup_screw_mating photos show heads above and several mm extending below the nuts. |

[Pololu #3264](https://www.pololu.com/product/3264) specifies a maximum
6 insertion through the gearbox face. The nominal 8 screw leaves 0.5
margin. The supplied 25D drawing shows the M3 pair at ±8.5. The motor STEP
uses a plain diameter 2.5 bore for the first 2.85 of the threaded region.
For collision checking each gearbox screw uses a diameter 3 grip, a
diameter 2.5 mating core within that bore and a diameter 3 tip, retaining
full axial length. This avoids treating intended thread engagement as a
housing collision. No helical threads or internal gear motion are modeled.
The estimated button head is diameter 5.7 by 1.65 with a 2 hex socket.
The closest modeled head-to-hub gap is 3.49 on each side in the static pose.

### Screw length comparison

Edit Lengths in V1_Fasteners. Lengths are measured from under the head.
The through joints use 5 grip and assumed 2.4 nut thickness. A longer
screw cannot resolve interference at the seating face of a nut.

| Kit length | Gearbox insertion | Beyond nut | Lower seam screw overlap with base per side (mm³) |
|---:|---:|---:|---:|
| 8 | 5.5 | 0.6 | 0 |
| 12 | 9.5 | 4.6 | 0 |
| 16 | 13.5 | 8.6 | 0.035 |
| 20 | 17.5 | 12.6 | 11.173 |

Only 8 satisfies the motor limit. All four end-wall shank lengths clear the
bottom enclosure. For the lower seam, 16 and 20 reach the sloped base.
The 12 selection for the upper seam also matches the photographed projection.
Neither through-screw length was measured directly.

### Interference left in the reconstruction

**Four plate nuts overlap the original printed geometry.** The model keeps
the intended complete set visible. Orange marks three locations with about
0.52 mm³ overlap each. Red marks the rear switch-side location (−X,+Y) with
6.10 mm³. These are sharp hex envelopes at one orientation. The 5.5 nut
measures about 6.35 across corners, larger than the nominal 5.8 relief.
Actual chamfers, nut orientation, hole play and print deformation can
affect seating. The [asymmetric relief](#base-relief-exception) is present
in the source STL. The model leaves the wall intact. No other positive
volume collisions were found involving the new hardware or wire blocks.

The motor 1 photo shows one missing nut. The separate V1_FastenersAsFound
file omits the red nut as a **hypothesis**. The motor 1 side and cause are
unconfirmed. Open that file separately. V1_Full links only the complete set.
For V2, provide nut corner and tool clearance in all four locations, check
the wall remaining around the relief and the motor can, and test a printed
end-wall sample with the actual hardware. Keep external through fastening.

### Wiring space

V1_Wiring contains 21 native adjustable boxes in five colored groups.
Inspect dimensions in Length, Width and Height and move individual boxes
with Placement. These represent occupied or reserved space. Exclude them
from mass calculations and manufacturing exports.

* Encoder covers two lead exits and the region above the facing encoders.
* Bundle reserves 62 across for inline connections and 88 for slack below
  the foam. The upper face is Z = 51, 0.5 below the foam center section.
* Shield covers the two motor terminal approaches, lower headers, power
  input and jumper corridor.
* Signal reserves the Bluetooth tail and IMU jumper turn.
* Power reserves space from the XT60 pigtails across the upper seam to
  the rocker, including an approach beside the terminals.

The blocks use photo-based estimates and are fixed in the assembled axle
frame. Keep chassis Separation and CarrierLayout.TopOffset at zero.
The narrow USB-side motor-terminal approach is only 3.5 across Y. Check
wire bends there, at the switch and at both seams with real connectors.
The blocks do not assign nets, guarantee a continuous route or demonstrate
that the wired carrier can slide out. Disconnect and move wiring before
interpreting the earlier bare extraction test.

### Rebuild and verify

In a working copy after Phase 4.8, run installation.py with FreeCAD Python,
then finish_installation.py with GUI Python for appearance. Run the latter
with --verify to check the saved visibility. Run installation_view.py to
frame the new files, generate the section figure and rebuild V1_Full.zip.
Run verify_installation.py with an optional relocated V1_Full.FCStd path.
It reports and asserts the four known overlaps explicitly, checks all other
new pairs for clashes and cycles the screw lengths without saving edits.
A successful test means the recorded conflicts were reproduced.
