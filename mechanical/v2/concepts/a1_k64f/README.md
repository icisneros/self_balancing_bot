# A1-E · FRDM-K64F Rev E fit study

[Assembly](A1-E-K64F.FCStd) · [K64F FreeCAD](FRDM-K64F-E.FCStd) · [K64F STEP](FRDM-K64F-E.step) · [Spine STL](trial/Spine.stl) · [Control bay test](trial/ControlBay.stl) · [Fit checks](audit.json)

![Board and chassis datums](K64F.png)

This revision supersedes the K64F assumptions in the [retention study](../a1_retention/README.md). The assembly has separate Controller and AGM01 groups. Hide Door, Clamps and U1PlugSpace to inspect the bay. Hide AGM01, Elbows, Housings and Bends to inspect the board screws. The assembly retains the existing motor bucket, crown, plain lid and overall dimensions.

## What changed

The supplied FRDM-K64F.zip contains NXP/Freescale PCB 28163 **E** and schematic **E1**. The physical board was previously identified as E3. Check the actual PCB marking and fit sample before relying on identical geometry across revisions. The four mounting drills agree independently in the ODB++ drill layer and the Gerber package's NC file. The previous rectangular pattern cannot reproduce the USB-side offset.

| Front view, J26 upper left | PCB horizontal | PCB vertical | Chassis Y | Chassis Z |
|---|---:|---:|---:|---:|
| Upper left | 13.7287 | 49.7586 | −37.4792 | 165.7586 |
| Upper right | 68.6562 | 49.7586 | 17.4483 | 165.7586 |
| Lower left | 14.9479 | 2.8194 | −36.2600 | 118.8194 |
| Lower right | 68.6562 | 2.8194 | 17.4483 | 118.8194 |

All dimensions in mm. Local STEP origin is the lower left of the board bounding rectangle on its underside. Assembly X points outward through the cover, Y right, Z up. For ODB coordinates in inches, Y = −36.26 + 25.4u and Z = 118.8194 + 25.4v. The chassis origin choice keeps the original lower PCB edge at 116 and registers the expansion rows to the existing AGM01, within 0.064 per axis. Preserve the small header pitch offsets in the manufacturing files.

- ODB profile gives 81.28 × 53.34 with R6.35, replacing 82.55 × 53.34 with R5.08. FAB-28163_E specifies 0.062 in ±10% thickness, nominally 1.5748. The 0.125 in non-plated holes are Ø3.175 ±0.0762. FAB hole location tolerance is ±0.0508 relative to the primary datum.
- Top row spans 54.9275, bottom row 53.7083, vertical separation 46.9392. All four stations now use Ø2.90 wall holes and Ø8 × 0.65 rear recesses. The previous integral shoulder is gone. The recess leaves 2.35 wall grip and nominal 0.65 stud projection beyond the 2 mm nut.
- Fit four 5 mm M2.5 male/female posts with 5 mm studs, four nuts, four M2.5 × 5 screws and four Ø4.5 × 0.25 insulating washers. Including the motor shield, allow seven of each. Nominal K64F screw engagement is 3.1752. Confirm actual thread depth, head size and insulation. The remaining fastener allocations in the retention study are unchanged.
- The K64F reconstruction includes 157 round drill locations ≥28 mil, all 64 J1–J4 contacts, the major ICs, switches, J9, J15, J13, J21 pads and both USB ports. Component locations follow ODB++ top placement and pin data. Selected package bodies and heights use ODB package records. The microSD body omits the card insertion envelope. Small passives, traces, routed slots, fine jack details and solder fillets are simplified or omitted.
- The installed stack preserves measured PCB and header heights of 19.25 and 27.85 from the blue board underside. The measured 2.6 gap to the AGM01 sets the jack height to 13.5004 above the K64F top. ODB lists a 14.6 package height. Check the actual jack and nearby underside pins before substitution. The closest modeled AGM01 feature is 1.18 away from the jack.
- A shallow local relief extends the pocket vertically to Z 132.7–152.9 at the inner wall. Nominal jack clearance is 1.03. The original J26 opening remains. An 11 high × 6 deep straight plug envelope centered on the revised J26 clears the wall by 1.29. J22 remains blocked.

## Trial assembly

Print the [control bay](trial/ControlBay.stl) at 100% for the mounts and side wall, or use the [flat seat](trial/ControlSeat.stl) for the hole pattern alone. Both are sections cut from the finished spine. Remove the rubber feet, disconnect power and separate the AGM01. Install the posts loosely, rest the K64F on all four and start the screws by hand. Stop if the board bows, contacts underside components or needs lateral force. Check the upper left head and the lower two post flats near the PCB edge. Try the J26 cable and the Ethernet pocket, then reinstall the AGM01 and check its underside. The cover has no stack travel stops.

The [audit](audit.py) checks solid intersections above 0.001 mm³ on selected groups, board internals, screw approach, matching hole axes, socket access, plug clearance and sampled removal positions. Actual hardware tolerances, board variant, cable bends and fall loads remain unverified.

## Rebuild

Run python3 extract.py /path/to/FRDM-K64F.zip to refresh [datums.json](datums.json) with the supplied archive. The script reads the archives in memory and uses gzip for ODB Unix compression. The original manufacturer archive stays in Datasheets. From this directory run audit.py, deliver.py, coupons.py and plate.py with FreeCAD Python, its lib directory and ../../scripts on PYTHONPATH. The plate uses Pillow and macOS Arial. The generator takes its unchanged chassis inputs from ../a1_three_posts/A1-E-3.FCStd and ../../analysis/BatteryStudy.FCStd. Export checks reopen both component and assembly documents, reimport the STEP and check STL closure.
