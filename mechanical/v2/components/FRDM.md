# FRDM control stack · packaging study

[Controller model](FRDM_Stack.FCStd) · [STEP solids](FRDM_Stack.step) · [Tray and cover trial](FRDM_Fit.FCStd) · [Checks](FRDM_checks.json)

![Stack and cable envelopes](FRDM_Stack.png)

Keep the RJ45 and both original header sets for the first fit check. Measure the real stack before designing a mount. These are packaging solids with estimated heights. Do not drill from this model.

## Geometry sources and datums

The blue board lies in XY. Its underside is Z = 0 and the lower left of its bounding rectangle is the origin. +X points toward the USB edge, +Z toward the orange board. Facing the ports, J26 OpenSDA is on the left near reset and J22 K64 USB is on the right. In FreeCAD toggle Clearances and StraightJumpers to see plug and wire allowances. STEP omits those groups.

- [NXP AGM01 design files](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-STBC-AGM01) and [Rev C archive](https://www.nxp.com/downloads/en/printed-circuit-boards/FRDM-STBC-AGM01-BOM.zip). FAB-28566_C gives 2.3 × 2.1 in, R0.2 in and 0.062 in ±10% thickness. ODB-28566_C profile, drill and top components give the four 0.125 in holes, row positions, shunts and sensor centers. Transform inches (u,v) to mm (11 + 25.4 × (2.139 − v), 25.4 × (u + 0.273)). The 11 mm registration is provisional. BOM and placement show Samtec SSQ family stack sockets at about 8.64 mm. The archive contains Allegro layout and manufacturing data. No complete STEP assembly was identified. Physical PCB marking Rev B / schematic C requires verification.
- [NXP K64F board](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-K64F) and [user guide](https://www.mouser.com/catalog/specsheets/NXP_01112019_FRDM-K64F.pdf). NXP's FRDM-K64F_BOM_SCH download returned sign-in. No manufacturer 3D assembly was obtained. The blue board is a reconstruction using the E3 pinout and the owner's FRDM_boards_top.HEIC and FRDM_boards_bottom.HEIC under Images/components closeups. Assumed 82.55 × 53.34 × 1.6 mm, 2.54 mm pitch, outer mating rows aligned to the shield. Hole datums, feet, card slot, reset, socket projections, RJ45 and solder tails are estimates. Small components and exact connector internals are omitted. Body bounds including jack are 94.5 × 53.34 × 31.895 mm with feet. The JSON body_mm first dimension is the PCB length.
- Header spacing here means blue PCB **top to orange PCB underside**. A trial 15.5 mm gap over a 13.6 mm jack leaves 1.9 mm under the orange board. The jack overlaps the shield footprint by about 4.9 mm. Check nearby J6 solder tails and loaded board flex. Shortening the gap with the jack present is especially sensitive to these estimates. Every extra mm of measured separation consumes one mm of cover margin.

## Rev 13 comparison

The old RedBoard and shield solids span X −7 to +14.6, or 21.6 mm. The new board pair from PCB underside to shunts is about 27.4 mm. Compare these before standoffs and cable allowance. A straight jumper housing plus bend allowance adds about 18 mm above the AGM01 sockets. A right-angle adapter budgeted at 3.5 mm above the sockets saves 14.5 mm relative to this cable assumption.

The trial maps local XYZ to robot −Y, −Z, +X. The first origin (−7, 44, 128) mm gives an interference even without cables. In the [fit file](FRDM_Fit.FCStd), hide CoverTrial to see the installed parts. No V1 or released B2 geometry was overwritten.

1. Move the origin to (−9, 44, 128). Four Ø9 reliefs from X −14 leave a nominal 1 mm tray web and 0.5 mm to the modeled feet. Use rigid insulated support at validated mount locations. Do not load the microSD slot or transfer cable strain through the IMU.
2. Model ten 2.5 × 15 × 3.5 mm side-exit envelopes above existing sockets, including one spare ground position. These are maximum target shapes for plug-in bent contacts with insulated side leads. They are not verified purchased connectors. The user's closeup_motor_board_wiring_full.jpeg shows the desired sideways wire routing. A standard right-angle socket alone would lose the long downward mating tails. Preserve those contacts and the jumper selections. Check adjacent contacts, movement, strain relief and true bends with an actual sample.
3. Remove material locally from the inner ribs only where needed for 1 mm connector clearance. The outside cover still ends at X 26. Minimum modeled stack-to-cover gap is 1.61 mm. Check the resulting rib strength and remaining wall before fabrication.
4. Reserve a compact 10 mm projection for a sideways internal J22 power plug and 12 mm of straight lead. The nominal J26 mouth sits at robot Y −40.5 near Z 116.7. The original straight USB envelopes intersect the frame. Provide an accessible recessed passage or a retained short external-access data extension. Verify plug travel, wheel clearance, strain relief and external reset access. Preserve the +Y rocker.

The five saved fit objects reopened with valid solids and zero pairwise common volume. Trial arrays in the checks file are intersections in mm³ against tray, cover and frame, in that order. This test excludes other electronics and full wire routing. Comparing against the released assembly also found conflicts with the old Bluetooth module and bridge, motor shield, RedBoard mounting hardware, legacy IMU and harness. Relocate the radio and qualify a separate motor driver location before adopting this tray. No claim of complete chassis fit, structural adequacy or balance.

## Measurements before committing

Measure both boards seated normally with power disconnected. Record PCB length and width, mounting-hole centers, underside protrusions, board gap, jack height and overlap, minimum jack-to-tail clearance, overall stack height, J22 and J26 mouth positions and actual wired height. Check the side-exit sample across adjacent pins. Confirm the seated height with leads attached without pushing the boards together. Record mass and verify IMU axes before updating the simulation.

## Reproduce

From mechanical/v2 on the project Mac, using FreeCAD Python with offscreen GUI support for the first command, run the following in order. The first regenerates the colored model, the second reopens it and checks the STEP round trip, and the last draws the preview.

~~~sh
F=/Applications/FreeCAD.app/Contents/Resources
export PYTHONPATH="$F/lib" QT_QPA_PLATFORM=offscreen
"$F/bin/python" scripts/frdm_stack.py
"$F/bin/python" scripts/frdm_stack.py --verify
"$F/bin/python" scripts/frdm_preview.py
~~~
