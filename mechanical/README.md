# Mechanical design

Use **millimeters (mm)** for all mechanical lengths and **kilograms (kg)** for
mass in CAD, drawings, measurements and parts lists. Label derived units explicitly.
Convert mm to m when exporting to simulator fields ending in `_m`.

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
chassis, both drive groups and the battery. The earlier assemblies remain
available separately. Keep the chassis Separation at zero when checking fit.

The project workbook (Documents/parts_list.xlsx, Sheet1 B40:G40) lists one
Turnigy 1000 mAh 3S 20C pack with JST connector. Datasheets/turnigy_spec.png
gives 3S1P, 11.1 V, 0.087 kg and 77 × 33 × 20 mm. Both dimension sources
agree on size. The spec and turnigy_photo.png support a JST two-pin discharge
lead despite the XT60 entry in turnigy_dimensions.png. The spec identifies
JST-XH for balance. No lead lengths or installed routing were supplied.

The user confirms the top compartment and high placement intent. The exact
orientation and mounting height are inferred. The pack is centered on X and
Y, with 77 along Y, 33 vertical and 20 along X. Putting 33 along X would
consume the entire nominal internal depth. The 2 mm vertical corner radius
approximates the wrapping. Verification uses the full sharp-corner box.

BatteryLayout.RoofGap sets the normal clearance to the roof (1 mm assumed).
LowerBy moves the pack down an additional distance. Height follows the upper
seam, the tighter of the flat and inclined roof limits, and the pack dimensions.
At the defaults Z spans 148.467 to 181.467 mm. The geometric center is
164.967 mm above the axle with 6.5 mm to each depth wall. Pack.PackMass
stores the specified mass for future mass-property work. A uniform pack
center is an approximation. Do not double count the cables or infer whole
robot stability from this placement alone.

This is a packaging model. No support, padding, leads or connectors are
included. The pack is positioned virtually. Verify physical retention and
routing before treating this as an installed mass location. The 1 mm gap
is a CAD assumption, not a battery installation specification.

Using the FreeCAD Python setup above, run battery.py in v1/scripts to rebuild
the two files, verify_battery.py to check the saved assembly and battery_view.py
to render the nominal sections. Tests cover all 11 other solids, straight
insertion into the removed cover, roof clearance, parameter edits and reset.
