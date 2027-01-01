# A1-E · Retention and service trial

[Full assembly](A1-E-Retention.FCStd) · [Five printed parts](MountingParts.FCStd) · [Shield STEP](Shield23-NoServo.step) · [Trial STLs](trial/) · [Check results](audit.json)

![Open bay, mounting surfaces, cover and HC-05 hardware](Retention.png)

This variant builds on [the three-post trial](../a1_three_posts/README.md) and the [Rev E packaging requirements](../../../../electronics/v2/rev_e.md). It keeps the A1-E outer dimensions, seams and motor bucket. The Rev 13 production files are unchanged. Hide Door, U1PlugSpace and Clamps for front service. Colors in the illustration use the Palette property. Coordinates below are in mm, looking through the open door with +Y right, +Z up and +X toward you.

## Check these before printing a full spine

1. Print the [shield sample](../a1_three_posts/PostTest.stl), [K64F seat](trial/ControlSeat.stl), [radio seat](trial/RadioSeat.stl) and [bridge](trial/RadioBridge.stl) at 100%. These are local fit samples. Remove supports and check hole sizes and seating faces. The samples do not test the cover or the cable paths.
2. With power disconnected, remove both servo headers and inspect both faces for solder protrusions. The [Adafruit EAGLE-derived model](../a1_three_posts/README.md) retains the six holes, power jumper pins and right-angle connections. Use the three mechanical holes at (Y,Z) = (2.84,43.04), (−47.96,58.28), (4.11,91.30). No edge lip. Aim a hex flat at the vacant servo pads. The closest insulating washer clears nominal copper by 0.213 and the upper screw clears a terminal by 0.43. A 2.5 shank in a 3.2 hole allows 0.35 radial movement, enough to consume the first gap. Check underside copper, head centering and screw depth with real hardware. Use an insulating post if conductive hardware can touch a pad. Reject any rocking, bowing or conductive contact.
3. Remove the K64F feet and try the bare board before fitting the AGM01. **Confirm these provisional hole centers on the real board** at (17.8,165.79), (17.8,119.55), (−36.8,119.55). The upper USB-side corner gets an integral shoulder at (−36.8,165.79) because header access looks tight. Check that it bears on clear laminate. Fit the stack and verify the full J26 plug shell with Ethernet installed. The J22 blocker is now integral. Allow slack and strain relief at the soldered power pads.
4. Check the HC-05 bridge over the actual populated board. Catch the two loose rear nuts. The new version adapts the [earlier edge bridge](../../scripts/rebuild.py) with guide rails, end stops and a relieved leg. The 16 × 38 board moves 4 left from A1-E-3, leaving 12.92 to the shield. Pins point up. Verify the lips bear only on the margins, with 0.15 nominal front play. Lift the plugs 7, remove both screws and pull the bridge forward. The closest motor lead envelope is 0.80 away laterally, with 1.27 above it and 0.65 between the outer foot and side wall. Check the real winding leads and the thin finger for flex.

## Remaining mounts

| Part | Restraint and service check |
|---|---|
| AGM01 | Mating headers only. The door has no travel stops or pads. Check stack retention under vibration and impact before relying on it. |
| S7V8F5 | Rear lands, corner fences, wall-supported bridge and 3 mm tie. See U1 below. |
| F1 | Two saddles and two 2.5 mm ties on the insulated ends of the modeled Ø4.8 × 22 sleeve. Check sleeve grip, actual splice lengths and lead clearance. Keep the body free of clamping pressure. |
| External VM capacitor C1 | Ø8 × 11.5 envelope in a separate cradle with end stops and a 3 mm tie. Moved 2 forward. Check lead exit toward +Y, terminal access and vent clearance. |
| Rocker | Existing side keeper, two M3 × 16 screws and rear hardware. Confirm the keeper bears on the switch flange with no load on tabs. Mechanical placeholder pending Rev E switch selection. |
| Harness | Five spare slot pairs for supply, regulator/VM and motor or encoder breakouts. Existing short routing examples are clearance guides. Check tie threading and rear lock position, service loops and terminal tool access with actual leads. No full cable model. |
| Crown | [Battery study](../../analysis/BatteryStudy.FCStd) shifted up 46, with end fences and two 12 mm straps at Y ±10. Fits the 77 × 38 × 20 bare limit in CAD. Use captured spacers for shorter packs per Rev E. Check connectors, straps and roof before release. PCMReserve is space only. A selected external PCM or optional regulator capacitor would still need its own mounting review. |
| Drive | Existing saddles, cap, end plates, hub hardware and wheels retained. Inspect cap preload, end-plate seating, gearbox screw depth and wheel clearance on the physical build. |

## U1 orientation and retention

![Regulator orientation](U1.png)

[Regulator STEP](S7V8F5-Header.step) · [Seat sample](trial/RegulatorSeat.stl) · [Bridge](trial/BuckBridge.stl)

The [Pololu drawing](https://www.pololu.com/file/0J1442/s7v8x-step-up-step-down-voltage-regulator-dimensions.pdf) and [drill guide](https://www.pololu.com/file/0J933/reg09b-drill.dxf) specify a 450 × 650 mil board, nominally 11.43 × 16.51 × 1.02 mm with Ø1.016 holes on a 2.54 pitch. The row sits 1.27 from the top with 1.905 end offsets. The [underside markings](https://www.pololu.com/product/2123/pictures) read SHDN, VIN, GND, VOUT when the holes are at the bottom. Flip about the horizontal axis to view the populated side with the pins at the top. This preserves left-to-right order. The square pad is GND. Check the markings before mating. All four holes are electrical. No screw passes through this board.

With the rear of the board on the lands, put the bridge across the middle and thread a 3 mm tie through both slots, lock behind the spine. The feet bottom against the spine and the narrow lips overlap each PCB edge by 0.485 with 0.16 nominal front play. The arch clears the 1.8 mm component height by 0.88. Inspect the edge components and solder tails, centering and printed play on the sample. Edge tolerance and board shift can consume that overlap. For service unplug toward the open door, release or replace the tie, remove the bridge and lift the board forward.

The component envelopes follow the fixed version photo. Pin length, 0.64 square stock, 2.54 plastic height and 10.5 × 3 × 14 mating housing are trial dimensions. U1PlugSpace is a removable keep-out. A 25 mm straight passage allows 11 mm withdrawal. Confirm the actual connector, conductor exit and current rating separately. No complete harness is modeled.

## K64F evidence

The [NXP design page](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-K64F) lists FRDM-K64F_BOM_SCH. Access required login. Confirm PCB revision against E3 before using any fabrication data. The model still uses estimated 54.60 × 46.24 spacing, Ø3.2 and the three coordinates above. The underside photo shows about 16 pixels per 2.54 mm in the 850 px preview, with the visible hole about 31 pixels from the first header pin. Three rubber feet obscure the remaining centers. The front view also has perspective and a header partly obscures one corner. Treat the sample as a gauge only. Obtain drill centers, outline, USB and Ethernet locations and header keep-outs in one datum system before fixing the spine pattern. Check both screw heads and post flats against the actual board.

## Hardware allocation

| Hardware | Quantity | Allocation |
|---|---:|---|
| M2.5 × 5 screws, 5 mm male/female posts with 5 mm studs, M2.5 nuts | 6 each | Three per main PCB |
| M3 × 8 | 4 | Existing gearbox mounts, verify thread and insertion depth |
| M3 × 12 | 16 | Door 4, hatch 2, radio 2, motor cap 4, end plates 4 |
| M3 × 16 | 6 | Module joints 4, rocker keeper 2 |
| M3 nuts | 22 | One per 12 and 16 mm screw |
| Additional washers | 6 + 16 | Six insulating Ø4.5 × 0.25 for PCB heads and sixteen Ø7 × 0.5 for door, lower seam and switch |
| Other additions | 4 ties, 2 straps | Plus restraint ties as needed for wiring |

Stock lengths match the fastener picture. Washers, ties and straps need separate confirmation. Wheel and hub hardware stays with the drive. Assumed M2.5 head Ø4.5 × 1.75, post 4.5 across flats, nut 5 across flats × 2. The screw enters 3.15 into an assumed 4 usable depth. The stud projects 0.65 after the recessed wall and nut. M3 button envelope Ø5.7 × 1.8, nut 5.5 across flats × 2.4. At the radio, 12 − 6 − 3 − 2.4 leaves 0.6 beyond each nut without washers. Measure these before committing to the print.

## Verification limits

[audit.py](audit.py) checks changed groups, added wall features, front screw approach, rear nut socket envelopes (Ø7.8 and Ø8), cover clearance, U1 plug travel, radio unplugging, selected front withdrawal positions and bare battery withdrawal. It reports common volumes above 0.001 mm³ after bounding-box filtering. The board paths are sampled, with the cover and relevant fasteners or plugs removed. The shield withdrawal test uses the PCB outline. These tests exclude a full harness, tool handles, manufacturing variation, material strength and fall loads. Test retention first with unpowered dummy masses, then inspect the printed stops, fasteners, bracket and strain relief before installing electronics. Keep the Rev E electrical checks separate.

From this directory run FreeCAD Python with its lib directory, ../../scripts and ../middle on PYTHONPATH. Run audit.py, deliver.py, coupons.py and plate.py in order. The last script uses Pillow and macOS Arial. The export script reopens both FreeCAD files and the STEP and checks each trial mesh is closed. Review print orientation and supports in the slicer.
