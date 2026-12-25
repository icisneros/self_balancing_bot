# V2 balancer chassis

**Phase 6   /   Concept development and architecture selection**

![Selected B2 Rev 12 assembly, closed and open](B2_Rev12.png)

## Decision   /   B2 Revision 12 selected

The owner selected the rounded B2 frame with two independently removable front covers. Phase 6 is complete. This assembly is the reference for detailed engineering and physical fit tests. Production release remains open.

**The deciding task was tracing a fault with the electronics still wired.** Four screws release the middle cover. The controller, IMU, radio and harness stay on their mounting references. Two separate screws release the battery hatch without disturbing the electronics tray or structural seams.

**What changed since V1.** The frame carries a rigid tray in place of foam. The motor tub supports each motor from below. The high battery sits on replaceable supports behind a removable strap. External screws and loose nuts secure the modules.

**Read this report.** Pages 2–3 establish constraints and compare the options. Pages 4–7 show the original architectures. Pages 8–14 define the selected design and service sequence. Pages 15–17 cover dynamics, prototype tests and the engineering handoff.

**Units and axes.** Lengths in mm, masses in kg. Origin at the axle midpoint, +X forward, +Y robot left, +Z up. Images are projections of FreeCAD geometry unless marked schematic.

---

# 6.1   Requirements and V1 evidence

## The inherited constraints

The 2017 robot balances by driving two coaxial wheels. Retain the Arduino-compatible RedBoard, stacked Adafruit Motor Shield v2.3, MPU6050, HC-05, rocker, drivetrain and original LiPo. Preserve USB and switch access, a clear antenna region and a way to suspend the unpowered robot for tuning preparation.

| Evidence | Observation | Design consequence |
|---|---|---|
| Teardown | Foam carrier about 105 × 78 × 4, adhesive-mounted components and uneven IMU seat | Separate the tray datum from the cover and support the sensor on two posts. |
| Physical assembly | Motor nuts were difficult to fit and likely required hand trimming. One nut was missing. | Test insertion, holding, driver travel and recovery of loose hardware. |
| V1 FreeCAD audit | Four overlaps in 18,915 pairs, all at motor plate nuts. An Ø8 socket also hits the motor at all four sites. | Move the fastener axes and test the approach to each side. |
| Wiring photos | Right-angle pins, dense bundles and minimal bending space | Preserve room for mated housings, fingers and temporary movement during service. |
| Battery observations | Two adhesive hook-and-loop pads held the pack securely | Preserve resistance to sliding and rocking while enabling other pack sizes. |

## Geometry and manufacturing rules

Locate modules on positive seats. Use screws for clamping, with removable nuts accessible to tools. Avoid printed threads, captive hardware, heat-set inserts and permanent adhesive as structural fasteners. Keep the middle replaceable independently of the drive and crown.

**The original tool collision is geometric.** V1 placed the motor plate screws at X ±10.6, Z 12.2. Their radial distance of 16.16 is less than the 12.5 motor radius plus the 4 socket radius, even before working clearance. More room around the nut alone could not solve it.

**Confidence.** The V1 audit describes reconstructed geometry. Photos and owner observations establish service difficulties. CAD dimensions do not include printer shrinkage, wire flexibility or part-to-part variation. Revision A of the V2 Mechanical Design Specification remains the requirements baseline.

---

# 6.2   Four ways to reach the electronics

![Initial FreeCAD concepts shown at common scale](figures/Compare.png)

| Original study | Torso W × D | Routine access | Main compromise |
|---|---|---|---|
| A   Sleeve | 116 × 44 | Lift out the tray | Disturb the crown and lower plugs. |
| B   Frame | 124 × 48 | Remove the front face | Store a loose panel and reach inside returns. |
| C   Drawer | 120 × 46 | Slide toward −Y | Provide a disconnect bank and 145 of side travel. |
| D   Wrap | 128 × 54 | Swing the shell open | Allow a wide swing and control hinge play. |

**Why B won.** The owner preferred B, with D second. Most interventions involve inspecting a wire or board. B keeps the installed assembly intact and frees both sides of the bench. D offers broad access but adds a hinge, a latch and a moving edge close to wiring. A and C remain useful references for size and repeatable location.

**Initial screen.** No modeled pair exceeded the 0.001 mm³ overlap threshold. Simplified tray and battery paths cleared after their respective closures were removed. The hinge study sampled 5° steps. These tests excluded real wire forces and hand access.

**Interpretation.** The next four pages record the initial studies. Their dimensions, mounting schemes and pack heights describe those alternatives. The selected Rev 12 dimensions start on page 8. Exploded views separate parts for identification.

---

# A   Top-loading sleeve

**116 wide × 44 deep**   /   Cap seam 144   /   Pack center 168   /   Standing height 235

![Sleeve CAD study](figures/A.png)

## Original proposal

The teal tube carries bending and tether loads around a closed perimeter. A dark structural cup seats on its top rim. A separate thin roof allows pack changes without undoing that joint. Continuous rounded corners and two horizontal seams retain the compact V1 silhouette.

Seat the sleeve on the motor tub with the rocker wired independently. Lower the keyed carrier in unequal guides onto hard stops. Lock the upper tabs with external cross screws and loose nuts. Connect the lower harness through a proposed removable low inspection strip. Seat the cup, connect power, attach the pack to the back pads and close the roof between the two eyes. The eye straps load the cup walls, sleeve and tub.

## Service differences

Remove the roof, isolate both pack leads and peel forward using a pull ribbon before lifting 65. The nominal harness reaches X = 16.1 against an inner wall at 19. Only 2.9 remains for forward peeling if the harness stays rigid. Test moving the plugs aside first. Support the cup and release its floor feed before lifting it off.

For electronics, remove USB, unplug the lower bank through the strip and release the top tabs. Lift the tray 100 and support it for reset, probing and board exchange. Reverse on the stops and inspect slack before seating the cup. The strip is essential if connectors cannot be reached from above. Its opening could weaken the sleeve.

## Print and trade

Print the tube upright on its seam, cup on its floor and roof flat. Test guide straightness and first-layer flare. This is the smallest study with the lowest pack. It minimizes upper hardware but couples board service to the crown. Reject it if the operator must pull wires to reach a plug.

---

# B   Frame with front access

**124 wide × 48 deep**   /   Cap seam 146   /   Pack center 170   /   Standing height 237

![Front access CAD study](figures/B.png)

## Original proposal

A blue U-frame uses a broad rear web and deep edge returns as columns. The pale face and upper blue battery door come off independently. The dark bridge carries the two eye straps into the columns and base. Neither cover is required to locate the IMU.

Bolt the frame to the tub and bridge. Clip the fixed rocker branch along +Y and bring the motor and encoder disconnects to the lower front edge. Place the tray from +X onto three rear pads with a bottom ledge, round locator and second slotted locator. Use removable side clamps with open nut flats. Connect the labeled leads, check USB, then close the panel with edge screws through external ears.

## Service differences

Open the battery door, unplug the discharge pair, free the balance plug and peel the pack toward +X. The 85 travel study leaves the crown installed. The upper disconnect must stay accessible with the pack still on its pads. Keep the door fasteners outside the pull path.

Remove USB and the face. Inspect reset, jumpers, IMU seating and both terminal banks on the seated tray. Disconnect the lower plugs and upper feed before releasing the clamps. Pull forward 84 onto a support. Replace a board from either side and refit to the locators. The fixed rear web can hide trapped loops. Bring every service connector to the visible face before closure.

## Print and trade

Print the web rear down, both skins flat and cradle floor down with a separate bridge roof. Slim blue borders protect the panel edges. The rear web adds mass behind the axle plane in X and may warp. Measure frame twist with the face removed, USB overmold reach and terminal driver angle. A frame that needs its face to square the sensor loses the principal advantage.

---

# C   Side-draw cassette

**120 wide × 46 deep**   /   Cap seam 148   /   Pack center 172   /   Standing height 239

![Side drawer CAD study](figures/C.png)

## Original proposal

A fixed tunnel ties front and rear walls together at +Y. The orange USB end travels with the electronics. Two orange bands indicate the upper and lower cross rails. Carry the cap and eye loads down the tunnel walls and across both rails into the tub, independently of the drawer.

Seat the bridge on the tub, fit the crown and fasten the tray to its end plate using accessible through screws. Feed from −Y along unequal runners to a hard far stop. Bring both harness breaks to a proposed split service hatch at the USB end. Mate the keyed plugs last, close the hatch and secure the end with external bolts through the rail ends.

## Service differences

Open the independent front battery door. Disconnect, release the balance lead and peel the pack forward 85. Park the fixed +Y switch branch well outside the runners. Remove USB, open the end hatch and release the power, motor and encoder plugs before any slide. A detachable end alone cannot solve a hidden far-side connector.

Draw the cassette 145 toward −Y onto a bench support. Probe on a labeled extension harness and remove individual board fasteners from the back. Check for connector snagging at the far end on reinsertion. Reserve space beside the robot for the entire pull and hand. This is the only study where the USB aperture follows the board.

## Print and trade

Print the tunnel open end up on its closed side, runners separately flat if necessary, and the contrasting end plate flat. Long parallel fits amplify skew and wear. The loaded USB end may bias Y. This concept favors swapping a prepared spare. It requires additional connectors, tested cable reach and a repeatable lock to prevent IMU motion.

---

# D   Hinged wraparound shell

**128 wide × 54 deep**   /   Cap seam 150   /   Pack center 174   /   Standing height 241

![Hinged shell CAD study](figures/D.png)

## Original proposal

A shallow rear pan carries the tray. A violet U-shaped door wraps around both edges to form a closed torsion box when latched. Three exposed barrels mark a removable vertical pin at X = −17, Y = 68. Reinforce the rear pan edges to carry the crown straps directly to the tub. The hinge and latch must remain unloaded by the string.

Bolt the pan between base and crown, register the tray against asymmetric rear stops and clamp through edge lugs. Route service plugs down the stationary back with a lower front breakout. Install the door on a removable pin with loose end nut. Close onto perimeter stops and bolt through the USB-side flange. No cable should cross the hinge.

## Service differences

Disconnect through the upper front door and peel the pack forward 85 without opening the wrap. Remove USB before unlatching. Swing the wrap toward +X around the +Y edge. The broad opening exposes the board face and sides for probes. Keep the cover supported. Unplug and release the tray for a forward pull of 84, removing the hinge pin if needed. Recheck port alignment after latching.

The exploded view separates the wrap linearly for clarity. A sampled rotation to 105° cleared the fixed contents. A separate tray sweep assumed the wrap removed. Door sag, hinge hardware and tray travel with the door still attached need a combined check.

## Print and trade

Print the pan and wrap on their broad outer faces. Use replaceable flat hinge leaves with accessible pin holes to avoid trapped supports. The uninterrupted curved face hides the seam at the rear. This is the deepest option, with the highest pack and extra mass forward and on +Y. Reject if closing the door shifts the IMU plane or pinches the lower bundle.

---

# 6.3   The selected assembly

![Rev 12 exploded and left side views](B2_Layout.png)

The exploded view separates the drive, carrier, battery and covers. Some fasteners and wire reservations are hidden. The switch remains on the fixed +Y wall and USB exits through −Y. The two front covers move toward +X.

| Nominal dimension | V1 | B2 Rev 12 | Change |
|---|---:|---:|---:|
| Standing height | 221.5 | 235 | +13.5 |
| Main torso width | 112.5 | 136 | +23.5 |
| Main torso depth | 38 | 48 | +10 |
| Ground clearance | 20 | 19 | −1 |
| Wheel boss span | 173.7 | 173.7 | 0 |
| Battery center Z | 148 | 166 | +18 |

**Whole robot.** The Rev 12 solid bounds are 70 deep × 173.7 wide × 235 high without routing envelopes. The wheels set the maximum depth and width. Torso dimensions describe the shell, excluding local fastener projections.

**Interface datums.** Ground Z −35, tub floor outside −16, lower seam 38, upper seam 142, roof 200. Tongues cross these planes. Nominal torso faces are X −22 and +26. The upper and lower joints remain accessible independently of the doors.

---

# How the design evolved

## Reviews 02–06   Access and form

**02–03.** The owner preferred B2’s rounded shoulders over the faceted B1, hinged D1 and futuristic F1. A fully detachable panel removes the swing constraint. Positive screws address accidental opening during a fall. Retention during impact still needs testing.

**04–05.** The battery gained its own hatch. The switch moved from the drive tub to the fixed middle wall to shorten the power route. Recessed side fasteners and roof anchors replaced projecting ears and eyes.

**06.** Reducing the middle depth from 51.5 to 48 preserved 2 for the shield wire turn and 2 behind the rear post screws. Moving the face inward another 2 would consume the entire wire-turn allowance. The lower seam dropped 4. Both the controller and IMU now use the same post family.

## Reviews 07–12   Internal interfaces

| Review | Decision incorporated in the selected design |
|---|---|
| 07 | Three carrier seats, pin and slot location, 5.5 thick tabs and kit-length hardware. |
| 08 | Broader battery cavity, replaceable packing, single strap and two recessed Ø7.5 bars. |
| 09 | Keep the ribbed middle cover. Retain the solid middle uprights and plain tub walls. |
| 10–11 | Adopt lower motor supports and encoder reliefs. Add detailed motor hardware and test installation order. |
| 12 | Lower the switch, capture its bezel, secure the radio and check the tray with sockets fitted. |

## Manufacturing and material

The selected cover removes 3,584 mm³, 5.35% of its original solid volume. The 2.1 pocket floors, transverse ribs and 4 of key backing reduced predicted deflection by 22–29% in three idealized load cases. The candidate ribbed tub saved only 1.83% and added printing complexity. Rev 12 uses plain walls plus local motor saddles.

The static comparison used isotropic solids, ideal clamps and nominal 1 N loads. Printed layer strength, impact resistance, actual filament consumption and print time remain to be measured. No mass saving is credited to the balance model.

---

# Drive installation and removal

![Motor saddle and port comparison, with the right-hand opening adopted](figures/Support.png)

The lower left image shows the superseded circular opening. Rev 12 uses the lower right relief. The original aperture struck bare encoder pins at sampled withdrawal positions of 53–56.5. Both revised drives cleared the sampled path with the opposite drive in place.

**01   Prepare the tub.** Fit a compliant liner to each 4 wide saddle at Y ±24. R12.7 leaves 0.5 to the R12.2 motor can. Check liner thickness against the installed motor without shifting its axis. The end plate locates the motor. Support load sharing remains unknown.

**02   Fit each drive.** Fasten the gearbox to its 2.5 plate at Z ±8.5. Slide the motor and plate through the end with plugs off. With the tub open, lower a short Ø8 × 12 socket 10 inboard of the nut, then slide it outward to |Y| 62.5. The rear flange blocks a direct drop. Plate bolt axes are X ±16, Z 16.

**03   Fit the wheels.** Retain the Pololu #3264 motors, 4 shafts, 19 diameter hubs and 70 tires. Tighten the hub set screw on the flat before fitting the wheel. Remove wheel and hub before gearbox service. Verify the real tool handle, both wheel screws, tip clearance of only 0.1 and loaded rotation.

---

# Electronics and switch retention

![Selected rocker and radio mount details](../concepts/review12/Mounts.png)

**Rocker.** Center X −0.5, Z 99, down 11 and rearward 2 from Rev 11. The spring shoulder was an estimate. A recessed keeper now captures the bezel between a seat and two loose-nut screws. Install with O toward the wheels and the tray out. Verify real flange thickness, release access, paddle travel and insulated terminals.

**HC-05.** Rear lands and a lower stop support the radio. The removable bridge bears on PCB edges below the antenna. Trial displacement of 0.6 in each signed axis encountered a stop. Clearance over the daughterboard is 0.4. Check solder tails, board flex, socket retention and closed-shell radio operation.

**IMU.** The socket gap to the rocker increased from 2.36 to 4.81. A 50 forward swept box including 8 of straight lead space cleared by 1.585. This improves removal with the plug fitted. Disconnect or support actual cables before pulling. A bent harness may need more space.

---

# Carrier and wiring sequence

## Work on the bench

**01   Register the boards.** The 105 wide rigid tray sits against three seats, a round pin and a slotted locator. The 3 thick backing carries four RedBoard posts and two MPU6050 posts. Use the same M2.5, 5 high, 5 stud geometry at all six locations. Fit both insulating rings on the IMU. Keep solder tails clear.

**02   Check sensor orientation.** Seat the IMU with holes up, header down and chip toward +X. The proposed mapping is sensor X, Y, Z to robot +Z, −Y, +X. Check gravity, a known forward tilt and repeatability after each tray replacement before relying on this mapping.

**03   Fit the radio and shield.** Place the HC-05 against its toe, pins down. Tighten the bridge from the bench. Keep the antenna end clear. Complete board fasteners before stacking the shield. Inspect insulating gaps and verify actual headers seat fully.

## With the frame open

**04   Seat the tray.** Install the rocker before the tray. Secure and insulate its connections. Park both power branches. Seat the tray without dragging a wire behind it and secure the three rear-entry screws. Confirm that the USB plug seats without becoming a mechanical stop. A 12 × 12 grip envelope extended to the socket cleared the model.

**05   Make connections visible.** Label the encoder leads by side, motor feeds, radio, IMU, power, balance and USB. Tighten the shield terminals before dressing the upper header cable. In the Rev 11 audit its bend blocked a Ø3 driver near Y −45.5, Z 117.98. Move it aside for later service. Leave 2 nominal at the tightest modeled cover turn. Provide strain relief and test the actual bend radii.

**06   Close and reopen.** Secure the face with four screws. Routine inspection leaves the wired tray in place. For removal isolate power, unplug USB, park the harness and support the tray as its fasteners come out. Move toward +X. The radio connector and shield socket can stay on the tray in the geometric study.

## Accepted carryovers for concept selection

The owner deferred changes to the Arduino fixing and reset. One modeled nut clears a header by only 0.013 when aligned, strikes it during rotation and blocks a Ø5 driver. The shield obstructs frontal access to reset. Verify a practical fastening method and the actual reset provision on the bench. Neither issue has been physically resolved.

---

# Battery access and suspension

![Rev 12 cable passage with closed and separated hatch](../concepts/review12/CablePort.png)

**Updated floor opening.** The 36 × 13 passage now spans 106 × 13, with R2.5 corners. Both the fixed crown and the removable hatch lip share the cut. Print parts 09 and 10 as a pair. The middle frame and cover already clear the full opening. A probe from Z 135 to 148 cleared the installed assembly with the intended power route excluded. Check rail stiffness and wire abrasion on the print.

**Pack.** The retained Turnigy 1000 mAh 3S 20C body is 20 × 77 × 33, approximately 0.087 including leads. The stock placement uses a 12 wide hook-and-loop strap behind a fixed bridge at Y −26, replaceable back, floor and end supports, and a hatch pad. There are no adhesive patches on the pack. The other threading positions are Y 0 and +26.

**Exchange.** Support the robot, isolate power and remove the two hatch screws. Bring the XT60 pair forward before separating it. The modeled half met the strap at 12 lateral travel. Moving the pair 20 forward first allowed 17 separation. Free the balance lead, release the strap and withdraw the pack toward +X. Check actual cable slack and the 1.4 pad-to-lead gap.

**Other packs.** Bare 26 × 90 × 33, 30 × 80 × 36 and 22 × 96 × 35 prisms entered and closed in CAD. These are packaging trials without connectors, packing or strap. Qualify retention and electrical compatibility separately.

**Tether.** Recessed bars are Ø7.5 at Y ±32. Two Ø2 cord probes had 0.5 nominal clearance. Load capacity is unknown. Complete the proof plan on page 16 before powered use.

---

# Fasteners and printing

## Nominal installation schedule

Quantities count screw positions across the robot. Unless stated otherwise, the M3 chassis groups use two 0.5 washers and one removable 2.4 nut per screw. Verify actual kit contents, driver size, head profile, locking and engagement before ordering.

| Joint | Qty | Proposed screw | Nominal result |
|---|---:|---|---|
| Gearbox to plates | 4 | M3 × 8 | 5.5 penetration, 6 maximum. No loose nut. |
| Plates to tub | 4 | M3 × 12 | 4.6 beyond plain nut without washers. |
| Lower and upper seams | 4 | M3 × 16 | 5.5 per tab, 1.6 projection. |
| Main cover and hatch | 4 + 2 | M3 × 12 | 8 grip, 0.6 projection. |
| Tray to rear seats | 3 | M3 × 16 | 10 grip, 2.6 projection. |
| Rocker keeper | 2 | M3 × 16 | 12 grip, 0.6 projection. |
| Radio bridge | 2 | M3 × 12 | 8.2 grip, 0.4 projection. |
| Board posts to tray | 6 | M2.5 × 6 | 3 female engagement. Verify depth. |

**Hardware still to specify.** Confirm the six post studs and nuts, insulating rings, hub set screws and wheel hardware separately. The latter fasteners are absent from the complete CAD model. Check the short thread margins on the radio and keeper with the measured washer stack.

## Starting orientations

Print the tub floor down, plates flat, carrier rear down and middle frame on its rear web. Start the cover outside down. Fuse the color field to the cover before slicing. Its separately colored geometry contributes to the skin thickness. Check pocket roofs, seams, first-layer flare and locating features.

Compare rear-down and floor-down crown slices and hatch on its broad face. Inspect cord access, bridges and layer direction at both anchor roots. Try the four supplied interface samples first. Record printer, material, nozzle, line width, layer height, settings, support removal, time and finished mass. Adjust fits by feature. Do not pull warped parts into alignment with the bolts.

---

# Mass distribution and balancing

## What the battery move changes

Rev 12 retains high placement for testing. The pack moves from X −2.5, Z 148 to X −2.5, Z 166. Its mass and orientation are held constant in this sensitivity estimate. The V1 center is approximate. The new value is a CAD datum.

| Quantity | Calculation | Result |
|---|---|---|
| Vertical displacement | 166 − 148 | +18 mm |
| Vertical first moment | 0.087 × 18 | +1.566 kg·mm |
| Axle pitch inertia increment | 0.087 × (166² − 148²) | +491.7 kg·mm² |
| Gravitational torque coefficient increment | 0.087 × 9.81 × 18 | +15.36 N·mm per unit sine of lean |
| Illustrative body center shift | 1.566 / 0.7 | +2.24 mm |

The last row assumes a fixed 0.7 kg pitching body with only the battery moved. The housing, supports, controller positions and wiring also changed. The estimate cannot predict the assembled center or settling time. The simulator mass remains provisional.

**Control trade.** More axle inertia reduces angular acceleration for a given net torque. A higher center also increases the gravitational moment for a given forward lean. Wheel translation, motor torque limits, backlash, controller delay and grip affect recovery. The selection does not establish a stability improvement.

## Measure before tuning

Weigh installed modules with the leads assigned once. Exclude wire reservation volumes. Separate the pitching housing from rotating shafts, hubs and wheels. State how rotor inertia is treated. Determine the mass-weighted X, Y and Z center and cross-check by balancing.

For pitch about the body center, sum each component’s local pitch inertia and mass times the squared X and Z offsets from that center. Do not add the axle increment above directly to a center-of-mass inertia. Convert kg·mm² to kg·m² by multiplying by 0.000001 only at the simulator boundary.

Compare high and lower battery positions on the same frame when practical. Check lateral balance, lead slack, restraint and ground clearance before comparing controller results. No simulator or firmware changes form part of this selection.

---

# 6.4   Prototype and verification plan

## First physical work

**1   Measure the hardware.** Record actual switch flange, panel seat, radio PCB, solder tails, cable boots, grip thicknesses, threads, sockets and build volume. Capture comparable V1 task times and wheel seating if the robot is available.

**2   Print local samples.** Start with Frame_coupon and BezelKeeper, then RigidTray_coupon and RadioBridge. Test repeated rocker operation, finger access and retention. Check the radio cannot lift or bow while plugging and unplugging. Keep the antenna area clear. These local samples cannot demonstrate full harness access.

**3   Prove both drive ends.** Print the end walls, saddle span and plate with actual hardware. Try the offset holder, shaft alignment, gear screw depth, loaded wheel rotation and one-sided removal. Reject carving, forced assembly, loose pads or header contact. Test one full corner of each seam, the carrier seats and the USB opening.

**4   Dry-fit the assembly.** Use an inert pack of matching mass and lead geometry. Mark it to detect slipping under reversals and supported inversions. Check the main and battery covers after controlled bumps and tip tests. Verify no cracks, screw loosening, connector loading, trapped wires or sensor displacement. Fit an alternate middle interface sample to the same ends.

**5   Repeat service.** At least three runs each with the same operator and tools. Time battery isolation, tray service, one-board replacement, independent drive service and closure. Count loose parts and record all failures. Seek lower median pack and tray times without destructive steps. Retest IMU axes and USB retention after reassembly.

## Suspension and controlled comparison

Before powered suspension, define load mode, maximum mass, string and anchor capacity, proof load, inspection criteria and the full load path. Use supported unpowered ballast first. Reject cracking, permanent set or joint slip. A static hang does not qualify fall arrest.

Use matched wheels, surface, charge, load, calibration, gains and timing. Prespecify a common lean, upright band, dwell, timeout, failure definition and V1 repeatability. Start with five releases each way per build. Record all catches, voltage and saturation. Require slack tether for valid unaided recovery. Compare recovery counts, median settling and peak overshoot by direction. Retune separately. Claim improvement only beyond V1 variation without regressions in recovery or overshoot. Without V1, report absolute V2 performance only.

---

# Decision record and handoff

**Phase 6 is closed.** B2 Rev 12 is the selected mechanical concept. Start detailed work from B2_Service.FCStd. The report figures preserve the alternatives. No production parts, certified load ratings or improved balance performance have been approved by this decision.

## Evidence against specification Revision A

| Requirement group | Phase 6 evidence | Remaining acceptance work |
|---|---|---|
| SYS-01–04, INT-01–02 | Three seated modules, removable covers and a common axle datum | Verify alternate middle, printed alignment and service times. |
| FAB-01–05, FORM-01–02 | Material studies, rounded shell, local test exports | Compare slices and prints of the smallest viable alternatives, including time and mass. |
| DRV-01–05 | Plate hardware, liner and header paths, short tool probes | Fit real tool bodies and wheel hardware. Check runout, engagement and load. |
| ELE-01–04 | Tray, sensor posts, radio bridge and connector trials | Verify Arduino fixing, reset, actual cables, RF and calibration. |
| PWR-01–04, SVC-01–05 | Adjustable bay, independent access and rocker keeper | Validate unpowered hardware fit, harness slack and repeatable swaps. |
| TET-01–03, BAL-01–04 | Cord geometry and battery sensitivity | Qualify suspension, measure mass properties and compare recoveries. |
| REL-01–02 | Reproducible concept solids and audit files | Complete parametric parts, drawings, tools, print exports and reopened portable archive. |

## How to use the record

The current model contains 176 colored objects including reservations and split hardware. The static audit reported zero unintended overlaps above 0.001 mm³, zero listed tool conflicts and zero sampled motion hits in its defined cases. Separate stop tests deliberately check contact. These screens omit flexible harness behavior, human reach and printing variation.

**Repository sources.** Under mechanical/v2, use V2_Mechanical_Specification.md, concepts/review12/B2_Service.FCStd, Checks.json and Service.json in that same review folder, analysis/Rev12_bounds.json and prototypes/README.md. The material and installation studies are summarized on pages 9–14. V1 teardown, verification and measurements/V1_Audit.json remain under mechanical/v1.

**Reproducibility.** The saved model is a generated FreeCAD assembly. Use scripts/rebuild.py to regenerate the selected assembly from V1. Intermediate models are temporary. The V2 index lists the checks and rendering commands.
