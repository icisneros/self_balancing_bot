# V2 service bay · carrier-free fit study

[Closed assembly](Closed.FCStd) · [32 mm service opening](Open32.FCStd) · [Printed geometry](TrialParts.FCStd) · [Clearances](clearance.json)

![Layout](Layout.png)

These FreeCAD studies use Rev 13 interfaces and the Rev E electrical design. The released chassis and manufacturing files remain unchanged. The two assemblies have selectable fixed, cover, wiring and flexible groups. Hide Face to see inside. Hook is highlighted separately in the assembly and is fused to the cover in TrialParts. All dimensions are mm.

## Install and remove

1. With the battery and USB disconnected, put the motor shield on two 5 mm M2.5 posts at (Y,Z) = (29.75,69.11) and (−22.32,102.13). With screws out, start 2.5 above its seated position and slide down into the orange lip before aligning and fastening. The third screw and its hole in the cover are gone. The lip has a 1.95 throat for a 1.6 nominal PCB and overlaps the edge by 2.0. Verify the edge is free of solder. Never pull the PCB into place with a screw.
2. Seat the HC-05 on the molded rear lands, pins downward. Corner stops limit vertical motion. The removable bridge overlaps the PCB margins and clears the antenna end. Use the two rear Ø2.8 access holes at Y 31.825 and 52.175, Z 84.5. Trial Ø2.1 pilots require a thread-fit sample. The 3 mm back wall leaves only 2 mm engagement from a 5 mm screw. Check longer screws against the 4.8 mm pilot depth. Hardware is not modeled.
3. For radio service remove the front and unplug and park the surrounding harness. Release the bridge fasteners from behind. Move the bridge 5 forward (+X), 10 down (−Z), then forward out of the bay. Sideways motion hits the K64F. A straight pull from the seated position runs into the lower rocker fastener. The stepped path cleared sampled rigid geometry with wires parked.
4. Open the front only with the battery and USB disconnected. Remove the four cover screws and outer washers. Support the cover and pull straight forward 32 mm. Unplug both keyed breaks by their housings, then lift the cover away. Do not hang it from the wires. On closing, return each loop to its own side above the motor tub. Check that both settle inside the seam before installing screws.

![Three fit checks](Clearances.png)

## Fixed power and service wiring

- The Pololu S7V8F5 envelope sits below the K64F at X −16.5 to −13.5, Y −41.5 to −24.5, Z 53 to 64. Two insulating lands and a 3 mm band through rear slots hold it. Check actual parts under the band, insulate solder tails and verify temperature. Run the soldered 5 V pair behind the K64F. Confirm the E3 VBUS pad before soldering. Keep J22 blocked and J26 accessible.
- Route the battery inlet through the crown. J1 XT60 is assumed upstream in the hatch. The first positive segment goes directly to F1, then the external rocker, then the switched split. Keep the return separate from positive at the split. The CAD block indicates splice space only. F1 is an inline soldered fuse in a 4.8 diameter insulated sleeve supported at both ends above the controller. The support bore is 5.3 with a 4.1 entry. Trial-fit the soft sleeve and printed jaws before use. Do not bend the fuse body to snap it in. Check actual XT60 placement, minimum unfused length and strain relief with the selected pack.
- Keep C1 with the shield near the VM terminal. Its model reserves body volume. Support the capacitor independently and insulate the leads. Twist motor pairs separately and separate them from I²C and encoder leads. The controller, radio and encoders stay on the fixed side.

![Regulator and fuse checks](Power.png)

### Cover disconnect allocation

| Break | Proposed contacts in order | Destination |
|---|---|---|
| Drive, orange | 1 VM+, 2 VM return, 3 M1 black, 4 M1 red, 5 M2 black, 6 M2 red | Shield VM and the M1/M2 block. Both motors use Adafruit board J1. Leave its center ground out of the winding pairs. |
| Control, teal | 1 3.3 V, 2 logic ground, 3 SDA0, 4 SCL0 | Isolated U5 header marked 5V, GND, SDA and SCL. Keep the VIN jumper off. |

Contact numbers are proposed harness assignments. Choose distinct polarized housings, verify pin numbering and match current and wire ratings before crimping. The 9 × 23 × 11 mated volume per break, bottom anchors, inline splices and plug tails are routing allowances. Latches, connector withdrawal, strain relief clips, slack outside the loops and exact solder-pad approaches need a physical mock-up. Confirm power connector clearance with the actual 18 AWG trunk and motor conductors. No connector purchase is assumed.

![Service loops](CoverTravel.png)

Each 6 mm bundle allowance has a fixed 86.85 mm flexible span. At pull distance d the model uses radius 9.5 + d/2 and two straight legs of length 28.5 − πd/4. This preserves length. Bend stiffness, hand access and harness behavior are unverified. Do not use the [centerline table](lengths.csv) as a cut list. [Route coordinates](routes.json) are in installed X,Y,Z. Allow for crimps, bends and terminations. The logic split and encoder power branch share intentional junctions.

## Verification and limits

The model passed sampled interference checks at 0 through 32 in increments of 4, with the cover screws and outer washers removed for travel. The check includes the tub, crown, controller, shield, regulator and modeled wire envelopes. It excludes the original tray and legacy routes. Both 55-object assemblies and all three trial printed solids were reopened. The numbers in clearance.json are model distances, not measured tolerances. Zero at the shield support is intentional contact. Check print strength and flex, wire bend radii, antenna performance, header heights and all actual fasteners before releasing parts. No powered test was performed.

Rebuild from mechanical/v2 using FreeCAD Python and the existing NoCarrier.FCStd and B2_Service.FCStd. Run scripts/bay_mount_check.py, scripts/bay_route_check.py, scripts/service_export.py and scripts/service_images.py. Use --color on the export command with offscreen GUI support. Geometry is defined in scripts/service_bay.py.
