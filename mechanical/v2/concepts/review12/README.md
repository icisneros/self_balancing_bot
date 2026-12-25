# B2 Revision 12 • Selected Phase 6 design

The owner selected this assembly for detailed engineering. [Decision report](../../documentation/Phase_6.pdf) · [Markdown](../../documentation/Phase_6.md) · [Prototype plan](../../prototypes/README.md)

## Battery cable passage

![Assembled and separated floor section](CablePort.png)

The opening now runs the full 106 mm internal width of the 136 mm crown. Its depth remains 13 mm. One cut at X 5…18 and Y −53…+53 with R2.5 corners crosses the 3 mm crown floor and the overlapping hatch lip. The opening spans both sides of the split at X 12. Use the new crown and hatch together. The middle frame and cover were already clear under the entire opening.

The [assembled clearance check](Port.json) sweeps the rounded footprint from Z 135 to 148 with the hatch seated. It excludes only the intended FromPack cable route. The installed strap and battery limit access above that zone. The floor pads, strap bridge, seam keys and fasteners retain their positions.

Rebuild with scripts/rebuild.py, then run scripts/port_check.py to verify the passage and regenerate this view. Check the longer front rail for flex, inspect printed edges and verify wire bends and pull relief with a dummy pack before closing the hatch. Prevent the moving hatch lip from catching the harness.

## Rocker and HC-05 retention

[FreeCAD assembly](B2_Service.FCStd) · [CAD views](Mounts.png) · [Fit samples](samples/) · [Service measurements](Service.json) · [Assembly checks](Checks.json)

The switch now sits 11 mm lower. A removable outer frame captures its bezel. A second removable part secures the radio to the tray. The Rev 11 drive, battery module, exterior cover, IMU mounting, Arduino nut and reset arrangements are unchanged. The two Arduino observations remain open by choice. This is a concept assembly for fit testing.

![Cropped views of switch keeper and radio bridge](Mounts.png)

## Switch

The center moves from X +1.5, Z 110 to X −0.5, Z 99. The 2 mm rearward shift leaves 2.5 mm of material between the body passage and the panel key recess where they overlap. An initial Z 97 trial caught the lower terminal on tray withdrawal. The final tray notch starts at Z 90.5 with a shallower edge relief down to Z 74, retaining the original locator slot.

The estimates for the switch neck and free clips differ by only 0.15 per side. Relying on the spring shoulder would require confirming the actual profile. The new 13.2 × 19.8 passage accepts the clips at full modeled width. The 16 × 22 seat supports the bezel. A 2 thick keeper captures its outer face with a chamfered 10.8 × 16.2 paddle opening. The keeper has 0.4 nominal edge clearance in its recess. The fit assumes a 2.9812 deep modeled bezel including its bevel. Check the real part for play or preload. The screw heads project about 1.3 beyond the side wall.

1. With the tray out and power disconnected, insert the switch from +Y with O toward the wheels. Seat the keeper over the paddle, chamfer facing out.
2. Use two M3 × 16 button heads at Z 82 and 116. Put one 7 OD × 0.5 washer on each side and a removable 5.5 AF × 2.4 nut inside. Nominal projection is 0.6 beyond each nut. Hold the nuts through the front opening. Remove the tray for full hardware access.
3. Connect and insulate the tabs. FromPack and ToStack are rerouted space reservations. Validate actual terminal boots, lead bends, hand access and pull relief. Keep the power loom parked out of the tray path.

| Check | Rev 11 | Rev 12 |
|---|---:|---:|
| IMU socket to nearest rocker surface, installed | 2.36 | 4.81 |
| IMU socket to terminal group, installed | — | 9.11 |
| Socket moving 50 forward | Hit at 3–9 | Clear |
| Socket swept with an extra 8 straight down | — | 1.585 minimum to fixed structure |

The last two checks use conservative swept boxes. The 8 extension is a trial wiring allowance. It does not prove a particular harness bend or service loop. The complete carrier was also sampled with radio, shield and IMU sockets past the switch. The IMU socket can stay fitted for that geometric move. Disconnect or support leads before pulling the tray. Power cables must be clear. The original radio-to-IMU socket gap remains 3.12.

## HC-05

Keep the radio in its previous location, antenna up. Two 0.5 raised lands support the PCB and a toe behind the connector resists downward pull. The bridge bears on the PCB margins. Its lips sit just above the header to limit upward travel. Its crosspiece ends at Z 89, 14 below the modeled antenna traces. Minimum nominal gap over the radio daughterboard is 0.4. The model assumes a 16 × 38 carrier PCB. Inspect real traces, header position, edge components and solder tails.

1. Work on the removed tray. Place the radio on the lands with its PCB lower edge on the toe and pins down. Lower the bridge from +X. Its flat face points out.
2. Use two rear-entry M3 × 12 screws at (Y,Z) = (20.5,68.5) and (44.5,68.5). Use two 0.5 washers and one loose 2.4 nut per screw as above. Nominal thread projection is 0.4. Verify nut engagement against actual stack thickness. Avoid flexing the PCB.
3. Plug in from below. For replacement unplug, remove the nuts and bridge and lift the radio straight off. The bench paths cleared the board stack. Moving the radio 0.6 in each signed axis individually reached a positive stop. This does not predict rotational play or strength. Test the radio with the shell closed.

## Print the two local interfaces first

Print the four [STLs](samples/) in mm at 100 percent. Files are oriented with a flat face at Z = 0. [Dimensions](samples/Sizes_mm.json) are provided for slicer checks. The two files marked coupon are local cuts only. The keeper and bridge are complete trial parts. All four were reopened as closed meshes. Check slicer previews, especially the key recess and thin radio lips. Match material and line width to the intended print.

- Pair Frame_coupon with BezelKeeper. Check seating, both switch positions, fingertip access, repeated operation, removal and retention under push and pull. Do not force the keeper against a proud switch. Measure the flange first.
- Pair RigidTray_coupon with RadioBridge. Verify that the toe and bridge clear the connector and chips, the radio is held without bowing, and the leads can be released without moving the board.
- The coupons isolate local fit. Verify the complete tray, actual crimp boots and wires during full assembly. The 26 previous washer bearing probes, installed clash checks and sampled cover, battery and chassis motions passed. New keeper and bridge probes cover approach and tool access. No load, vibration, switch life or RF tests were performed.

## Regeneration

Use the [FreeCAD Python environment](../../README.md) from mechanical/v2. For a full rebuild run scripts/rebuild.py, scripts/retention_check.py --service, scripts/service_check.py, scripts/service_views.py and scripts/service_samples.py in order. The generator is the editable source for the saved solids. Dimensions are mm. In Service.json entries labeled stop or blocked by are intentional contact tests.
