# A1-E · V2 mechanical baseline

[Robot](assembly.FCStd) · [Printable CAD](printed_parts.FCStd) · [Middle STEP](middle_module.step) · [11 print files](../stl_files/) · [Fit samples](samples/)

[Front view of the electronics bay](open_bay.png)

![Closed body, service bay and power components](assembly_overview.png)

**Configuration** · The motor bucket stays at the axle. The middle module seats at Z 38 and Z 177, measures 136 wide and 53 deep across the shell, and includes 14 mm upper keys beyond the 139 mm seam span. The crown accepts a 77 × 38 × 20 mm bare envelope in Y, Z, X order. The complete robot measures 173.7 × 70 × 270 mm across wheels, in depth and in height. Positive X faces the open cover. Positive Y points toward the switch.

This is the design reference for prototyping. Physical fit, shock retention, balance, electrical operation and manufacturing tolerances remain open. The B2 Rev 13 guide, print files and drawing sheets use different parts and datums.

## FreeCAD model tree

Select a folder or part in the Model tree and press **Space** to hide or show it. Left is +Y (the switch side). Right is −Y.

- **Drive → Wheels** toggles both wheel assemblies. Expand either side to show or hide the wheel, hub and fasteners separately.
- **Drive → Motor plates** contains the left and right plates. The motors and mounting hardware stay visible when the plates are hidden.
- **Drive → Motor housing** contains the tub and retainer.
- **Middle chassis → Middle cover** opens the electronics bay. Hide **Cover hardware** to remove its fasteners from view.
- **Clearance envelopes** groups the reserved spaces for plugs, cable bends, motor exits and the optional PCM.

Both assembly.FCStd and printed_parts.FCStd link to the 11 [individual FreeCAD parts](../parts/). Keep this directory next to parts/ when copying. Edit the original Body in each part file and save. See [editing and exporting](../README.md#editing-a-part). The assembly has no motion constraints.

## Battery crown · drawing issue 05

[09 Battery crown](../stl_files/09_battery_crown.stl) has a flat floor at Z 180. The two end stops and five 2.5 mm floor ribs have been removed. Keep the existing hatch and rear strap bridge. The assembly shows the Rev E pack envelope and illustrative straps. Foam is fitted at assembly.

With the hatch closed, the walls span 106 mm along Y. The floor to roof height is 41 mm, increasing to 43 mm in the central relief. The rear strap bridge to hatch depth is 37.5 mm above the 2 mm front lip. A 106 × 41 × 32.5 mm box clears the shell behind that lip. The cable opening starts 19.5 mm forward of the bridge. Keep it clear when fitting foam.

The [provisional NHX 2S](../../../electronics/v2/battery_options.md) body is 65 × 33 × 13 mm in Y, Z, X. Centered at Y 0 and Z 201.5 against the bridge, it leaves 20.5 mm at each end, 5 mm above and below and 24.5 mm to the hatch. The optional PCM reserve reduces the negative-Y gap to 9.5 mm. These are geometric gaps before straps, leads, padding and print tolerances. Use the two inner straps and fit foam around the actual wrapped body, leaving the lead exit clear.

## Motor bucket · drawing issue 04

Use [01 motor tub](../stl_files/01_motor_tub.stl) and [04 middle frame](../stl_files/04_middle_frame.stl) from issue 04 together. The lower frame sockets now match the centered tongues. Reuse the issue 03 plates, [11 retainer](../stl_files/11_motor_retainer.stl) and hardware. [Compare the side profiles](../documentation/motor_bucket_fit.png).

The bucket is symmetric about X = 0 through the axle, encoder openings, braces and tongues. The 3 mm walls stay at X = ±24 from the lower curves to the top rim. The width increases from 130 to 136 mm along Y above the plates. Both R10 floor curves meet the bottom at Z = −16. Each plate follows the bottom and sides with a 1.5 mm inset and R8.5 lower corners.

The middle shell and crown sit 2 mm farther back relative to the axle than in issue 03. Check balance again with the assembled hardware. The lower joint uses the same fasteners. Each tongue is 5.5 mm thick with a 5.8 mm slot in the frame. Check the fit after printing.

With nominal Ø70 wheels on level ground, clearance under the tub and plates is 19 mm upright, 12.80 mm at ±30°, 10.86 mm at ±45° and 9.88 mm at ±60°. Inspect the curved undersides and the encoder openings in the slicer. Check plate seating, tool access, bracket travel and wheel clearance on the print.

### Drive installation

1. Slide four M3 nuts outward from the center into the internal saddle slots. Attach each motor to its plate with two M3 × 8 screws. The two outer holes and encoder connector face up.
2. Slide each drive in through its own end, with 02 on +Y and 03 on −Y. Secure each plate with two M3 × 12 screws and two internal nuts. Lower the socket inside the gusset and slide it toward the plate. Check the encoder connectors before fitting 11.
3. Lower 11 straight down through the open top, centered over the axle. Seat both arches and start all four M3 × 12 screws from above. Check that no wires are trapped before tightening evenly.

## Compact revision

The compact frame and cover shorten the middle module by 11 mm. Use 04 and 05 together. The rocker and upper lid hardware sit 11 mm lower. The upper seam now sits at Z 177. The 106 × 13 cable passage includes a 7 mm approach below that seam. A 12 mm reduction would cross the AGM01 PCB by 0.34 mm. The chosen cut leaves 0.66 mm to the reserved approach.

| Feature | Location looking into the open bay |
|---|---|
| F1 | Vertical at Y 41.5 and Z 160, spanning Z 149–171. Both saddles, ties and wall slots rotated with the sleeve. |
| U1 | Center Y 43 and Z 116.5, down 8 and right 2.5. The lower stop is on the right to clear the radio plugs. |
| J13 | Lateral recess reduced from 9.01 to 1.51 mm beyond the modeled jack. J26 stays at its original position. |
| Door screws | Y ±61.5 at Z 61 and 166. The upper USB-side nut loads sideways in a blind channel. |

## Middle chassis review

- **Motor power.** C1 moved 11 mm toward the switch. The lead end faces the motor supply terminal. The strain-relief slots moved clear of the saddle. Two Ø2.4 × 15 straight wire probes clear the mount by 4.05. Keep the logic jumpers to the left of the two VM screwdriver axes. Wire3 through Wire6 illustrate routes. MotorExits, PlugAllowance, BendAllowance and U1PlugSpace reserve room. A complete harness and actual connector bends still require a bench fit.
- **Regulator.** The transverse bridge stays centered between the relocated fences with 0.5 at each end. Edge play in depth is 0.16. Check the printed lips on the real PCB before tensioning. The feet seat against the spine. Install its straight pins at the top, pointing out through the open cover. Confirm SHDN, VIN, GND, VOUT from left to right against the board markings.
- **Battery interface.** The optional PCM allowance moved 3 rearward to clear the 106 × 13 passage. This is a space reservation only. It reaches the rear wall. Finalize the real pack, insulation and lead exits separately. Allow for the straps crossing the rear edge of the passage locally.
- **Access.** The J26 plug probe has 1.29 nominal wall clearance. J22 remains blocked. The closest Ethernet pocket edge clears the jack by 1.03 vertically, with 1.51 at the side. The radio bridge clears the motor exits by 0.80 and the side wall by 0.65. The nearest illustrated jumper has 1.04 cover clearance. The plain cover carries no boards or wiring and removes independently. No cover-mounted stops are fitted.

## Print and fit

Use mm at 100%, one of each numbered STL. Orientations are starting points. Inspect bridges, rear recesses, thin radio fingers, tie slots and unsupported rails in the slicer. There is no shrinkage or printer compensation. [Mesh dimensions and volume checks](manifest.json) include all 11 parts and five optional samples.

| Print | Installation |
|---|---|
| 01, 02, 03, 11 | Motor tub, +Y and −Y plates and motor retainer |
| 04, 05 | Electronics spine and detachable door |
| 06 | Regulator bridge. The former tray is obsolete |
| 07, 08 | Rocker keeper and HC-05 bridge |
| 09, 10 | Rev E crown and hatch |

Start with [ControlBay](samples/control_bay.stl), [RadioSeat](samples/radio_seat.stl) plus 08, [RegulatorSeat](samples/regulator_seat.stl) plus 06, [FuseSeat](samples/fuse_seat.stl) for the vertical fuse, and [PowerSeat](samples/power_seat.stl) for the capacitor and tie. PowerSeat is a local cradle sample. Check the terminals and motorboard together on 04. The samples do not replace complete assembly tests.

## Assembly and service

1. Fit the motors, side plates, retainer and hubs with the robot supported. Check for free rotation and encoder clearance. Align the spine keys before tightening either seam. Install the rocker and 07 before fitting the regulator. Confirm both switch positions and nut access.
2. Remove the development board feet and both unused Adafruit servo headers. Keep the shield power jumper removed. Pre-thread the upper supply tie before fitting the K64F. Install the seven posts with their studs facing the rear. Fit the bare K64F with four screws before plugging in the AGM01. Check the real board revision against PCB 28163 E and the 2.6 Ethernet gap. The AGM01 is header-retained. Check retention with the door closed before impact trials.
3. Fit the shield rotated 180°, VM up and motor exits toward the radio. Align the nearest hex flat to the former servo pads. The modeled washer is only 0.21 from copper, less than the radial screw play. Inspect both faces for residual solder and use insulated hardware where necessary. Reject side loading or conductive contact. Secure C1 in its cradle. Keep both VM entry lanes open.
4. Seat the HC-05 pins up, fit 08 with two M3 × 12 screws, and catch both rear nuts. The 7 mm unplug test leaves 0.245 mm below U1 in projection. Check your housing length. Remove the regulator first if needed. Release the bridge forward. Fit U1, 06 and its tie. Strap the insulated fuse ends separately. The upper sleeve end has 6 mm to the crown. A trial Ø2.3 lead with two 4 mm centerline bends clears the passage in CAD. Verify actual supply lead radius, splice lengths and passage entry before trimming wires. Keep tie locks at the rear and solder joints free of wire strain. Verify plug removal and the side USB cable with power disconnected.
5. Fasten the crown and use an inert pack for the fit trial. Thread two 12 mm straps at Y ±10. Fit foam to prevent sliding and leave space under the pack for the straps. Keep the lead exit on the switch side. Confirm the hatch can open with the electronics door installed. Check the door seats without compressing the jumpers. Remove four cover screws for electronics service. Support loose nuts and washers.
6. Check three complete removal cycles, printed gaps, strap security and load retention before powered use. Verify the physical switch, fuse, battery and power interfaces against the electronics Rev E requirements. CAD clearances do not establish electrical or fall safety.

## Hardware per robot

| Hardware | Quantity | Allocation |
|---|---:|---|
| M2.5 × 5 screws, 5 mm male/female posts with 5 mm studs, rear nuts and Ø4.5 × 0.25 insulating washers | 7 each | K64F 4, Adafruit 3 |
| M3 × 8 | 4 | Gearboxes, verify thread and depth |
| M3 × 12 | 16 | Door 4, hatch 2, HC-05 2, motor cap 4, end plates 4 |
| M3 × 16 | 6 | Module joints 4, rocker 2 |
| M3 nuts | 22 | All 12 and 16 mm M3 screws |
| Ø7 × 0.5 washers | 16 | Door 8, lower seam 4, rocker 4 |
| Ties and straps | 4 ties, 2 straps | Two 2.5 mm fuse ties, two 3 mm ties for C1 and U1, two 12 mm battery straps |

Allow additional strain relief ties, replacement ties and drive-specific hub hardware. Confirm head diameters, nut flats, standoff depth and washer inventory. The M2.5 heads are modeled at Ø4.5. The free thread beyond the nuts is nominally 0.65 at the posts and 0.6 at the radio.

## Evidence

[Mounts and clearances](audit.json) · [Service and cross-group checks](service.json) · [Mesh manifest](manifest.json)

The two geometric suites overlap. They test nominal solid intersections above 0.001 mm³, selected driver and connector sweeps, sampled withdrawals, seam motion and lid access. The port probe excludes the strap envelopes. Hardware threads, tolerances, continuous flexible motion and dynamic impacts are outside these checks.

In the repository, run `python3 common/build.py v2 verify` from mechanical/ with FreeCAD installed. Use rebuild or release for an isolated output tree or portable package. The repository keeps source code in mechanical/v2/source and records the design rationale in mechanical/v2/documentation.
