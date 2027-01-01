# Direct chassis mounting · Rev E packaging study

[Open FreeCAD](NoCarrier.FCStd) · [Placement results](NoCarrier.json) · [Electrical baseline](../../../electronics/v2/rev_e.md)

![Interior faces](NoCarrier.png)

Keep the K64F on the rear wall and use the inside of the removable front cover for the Adafruit shield. The radio rests on two integral lands. There is no electronics tray or separate radio plate. The released B2 assembly and print files are unchanged. Use this model to check hardware before redesigning fasteners or printing a chassis.

In FreeCAD, hide Face to expose the back of ShieldPCB. Hide Face, Posts, ScrewHeads and the shield parts to see the controller. FlashSweep is the programming cable insertion envelope. LeadSpace reserves wire space behind the K64F and does not locate a solder pad.

## Location comparison

| Candidate | Result with the stack in its current position |
|---|---|
| Rear wall beside or above the K64F | No rear-facing mounting surface placement passed the grid test, including the 20 mm standoff case over the controller. |
| Inside front cover, populated face toward controller | Four positions passed the component screen, all at 5 mm spacing and in the same orientation. Revised inner ribs required. The shield moves with the cover. |
| Side walls, horizontal shelf or underside of crown | A 53.34 mm PCB edge exceeds the entire 48 mm middle section depth before wall thickness or terminals. These upright or flat, axis-aligned options would require changes to the shell. |
| Battery bay | The 53.34 mm edge exceeds the roughly 40 mm hatch height and 48 mm depth. Preserve pack extraction, straps and protection reserve. |
| Motor tub | The released tub is about 48 mm deep, with motors, shafts and retainer occupying the volume. A transverse installation would compete with the drive and wheel service paths. |

The numerical screen used four quarter turns, 1 mm center increments and a window of Y ±51 and Z 40–140 mm. Each front and rear plane has 6,140 samples per height, or 49,120 in total. Each moving component box must separate from each fixed box by at least 1 mm along one axis. The screen covers the stack, adapters and rocker. It can reject useful placements around curved geometry. It does not search tilted layouts. Negative scores represent box overlap. The other locations above are dimensional screens.

## Selected trial

- The [Adafruit v2.3 board file](https://github.com/adafruit/Adafruit-Motor-Shield-V2-PCB/blob/master/Adafruit%20Motor%20Shield%20v2.3.brd) gives an irregular 68.58 × 53.34 mm outline and three Ø3.2 holes at (15.24, 50.8), (66.04, 35.56) and (13.97, 2.54). The V1 envelope assumed four. Use the new pattern for this study. Verify the physical board revision. Heights, right-angle header shapes, terminal sizes and simplified packages remain estimates.
- Component face points toward −X. Board coordinates (u,v) map to Y = u − 36.29 and Z = 104.67 − v. The back of the PCB sits at X 19.5. Bolt axes (Y,Z) are (−21.05,53.87), (29.75,69.11), (−22.32,102.13). These are study coordinates only.
- The cover uses the original exterior and integrated face field. The model cuts back reinforcement ribs and spot faces the three seats to X 24.5. The remaining skin is 1.5 mm at those seats. Recheck strength, solder tails and insulation. External stud tips reach X 29.5 and rear tips reach X −24. The body surfaces stay in place but the fasteners project. Keep the wheel envelope in mind.
- The owner's Datasheets/standoffs_dimensions.png shows M2.5 hardware. Use four 5 mm bodies with 5 mm studs on the rear and three on the cover as trial geometry. The 11, 12 and 20 mm bodies do not fit the shield in this arrangement. The 11 mm female-female version gives the same spacing. Thread forms, actual blind depth, 4.5 mm assumed hex flats, head diameters, nuts, washers and thread engagement need verification. The rear wall leaves only 2 mm of exposed stud for a nut. The cover leaves 3.5 mm. The pictured 5 mm screw would enter the post by about 3.4 mm through the 1.6 mm shield. Check for bottoming. Screw shafts are modeled only through the board, and rear screw heads are omitted.
- **Fastener hold point.** At the hole near the servo pins, a Ø4.0 head has only 0.032 mm nominal clearance to the servo base and 0.26 mm to the long socket. The photo gives thread diameter only. A Ø4.5 head centered there would overlap the servo envelope. Check the actual head and tool before using this pattern. If they clash, keep the other two posts and replace this corner fastener with an insulated captive edge support, subject to a separate retention test. Do not force hardware against a connector.
- The nominal minimum shield-to-fixed-component gap is 1.085 mm at the AGM01 adapters. Check fully seated jumpers, wire bends, board flex and actual stack height. A 1 mm increase nearly consumes this margin. C1 and short lead exits have reserved volumes. Route power, motor pairs and signal leads with supported slack or removable terminations. Wire the shield with the cover open and provide a way to support it during service. Do not hang it by the harness.
- The J22 plug pocket is filled except for socket clearance. Keep the Ethernet recess and J26 access. The soldered feed must remain insulated from the chassis hardware. The radio needs a direct clip, antenna clearance and strain relief. Regulator and fuse installation remain open.

## Verification and regeneration

The saved study reopens with valid shapes. Pairwise intersection checks include the posts and simplified shield screw heads. The moving module and modified cover were checked separately against the rear assembly, rocker, crown frame and tub at 21 withdrawal positions from 0 to 40 mm. This is a sampled straight pull with fasteners released. Cable motion, screw tool paths, the unmapped solder joints and retention under impact remain untested.

From mechanical/v2, using the prior FRDM_Rear.FCStd as a source, run the following. [Geometry and grid](../scripts/shield_layout.py) · [Assembly](../scripts/no_carrier.py) · [Preview](../scripts/no_carrier_view.py)

~~~sh
F=/Applications/FreeCAD.app/Contents/Resources
export PYTHONPATH="$F/lib"
"$F/bin/python" scripts/no_carrier.py
"$F/bin/python" scripts/no_carrier_view.py
~~~
