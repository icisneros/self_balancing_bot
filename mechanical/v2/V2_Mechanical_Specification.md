# V2 chassis mechanical design specification

Self-balancing robot  /  Phase 5  /  Revision A  /  Design input for the first prototype

## 01  Design brief

Build a compact, enclosed, two-wheel balancing robot that the owner can print on a low-cost printer, open on the bench and modify one module at a time. Preserve the high removable battery, accessible switch and USB port, and overhead suspension for controller tuning.

**Design decision.** Start with a motor base, a replaceable electronics enclosure with a removable rigid tray, and a battery cap. Use interlocking seats to locate modules and external through-fasteners to retain them. Give service access and reliable fit priority over a smaller exterior.

### What success looks like

| ID | Requirement | Acceptance evidence |
|---|---|---|
| SYS-01 | Reuse the V1 drivetrain, battery and electronics listed here for the baseline build. Enclose boards, battery, terminals and slack wiring during operation. | Account for every item in a closed, wired prototype. Only intentional controls, ports, fasteners, suspension points and running gear remain exposed. |
| SYS-02 | Allow independent replacement of a damaged module or a larger compute enclosure. | Fit a second middle section or interface test piece to the same cap and base without reprinting either. |
| SYS-03 | Make common service faster and reversible. | Remove the battery and electronics without cutting glue, desoldering, disturbing motor alignment or opening the motor base. Compare service steps and times under section 09. |
| SYS-04 | Improve balancing performance through mass placement, rigidity and repeatable sensor mounting. | Demonstrate a repeatable improvement over V1 by the comparison in section 08. Record any unverified claims. |

### How to use this specification

**Requirements** are identified by codes. The architecture and trial values are proposals. Alternatives may qualify by passing the same checks. V1 dimensions describe the reference robot. Only the retained hardware and agreed mating interfaces constrain V2.

**Units.** Lengths and clearances are in millimeters (mm), masses in kilograms (kg), angles in degrees and time in seconds unless stated otherwise. Use mm and kg in FreeCAD and on drawings. Convert mm to meters only at the simulator boundary.

### Reading order

02 geometry and interfaces / 03 print and enclosure / 04 motor hardware / 05 electronics / 06 power and wiring / 07 service and suspension / 08 balance validation / 09 release checks.

## 02  Geometry and module interfaces

Place the origin halfway between the motor mounting bores on the common wheel axle. +X is forward, +Y is the robot's left, and +Z points up when upright. Pitch is rotation about Y. Looking at the component face, USB is on the left of the view (−Y) and the switch on the right (+Y).

### V1 reference dimensions

| Feature | Nominal V1 value | Design consequence |
|---|---|---|
| Base | Width 130, 135 across motor plates. Bottom Z = −15. Lower seam Z = 37.5. | Retain a common axle and enough room above the encoders for the harness. |
| Middle shell | 112.5 wide × 38 deep, 2.5 walls. Inside flats 107.5 × 33. | Start packaging here. Widen locally if the actual connectors or tools require it. |
| Middle joints | Seams 89 apart. Lower lip 4 and upper lip 3. Overall 96 in CAD, about 94 by ruler. | Use the seam planes for stack height. Overlapping lips contribute no extra height. |
| Cap | Rim Z = 126.5, roof Z = 186.5. Height 60. | Check both sloped shoulders and the space needed to release the pack. |
| Complete robot | Body height 201.5. Floor to base 20 and floor to roof 221.5 with radius 35 tires. | Compare height and floor clearance under the same wheel and load conditions. |
| Wheel stance | Track 159.7, tire width across pair 167.7, maximum across wheel bosses 173.7. | These values assume nominal hub seating. Measure shaft insertion and wheel runout. |

### Interface control

**INT-01.** Define each joint by its seam plane, centerlines, lip profile, corner radii, lead-in, stop, fastener axes and cable passage. Drive matching parts from shared FreeCAD dimensions. Keep the base and cap interfaces independent of the middle section height. Verify an alternate torso height with unchanged mating faces and check that the harness still reaches.

**INT-02.** Locate with broad faces and positive stops. Bolts must clamp seated joints without pulling a warped shell into alignment. Prevent reversed assembly where it could damage wiring. Check full seating, free screw insertion, absence of rocking and consistent wheel alignment after reassembly.

**Evidence limit.** The largest sampled difference between the V1 reconstructed printed parts and the original meshes was 0.0083. This describes file agreement. The physical print, hand finishing and component placement introduce separate errors. V2 exterior dimensions remain open until fit tests pass.

## 03  Printing, enclosure and appearance

Use simple flat-sided shells with local reinforcement. Keep all printed components individually replaceable. Minimize material only after reserving the component, plug, tool and service space required below.

| ID | Requirement | How to verify |
|---|---|---|
| FAB-01 | Each part must fit the owner's measured build volume in a documented orientation. Provide a stable bed face and avoid trapped support material. | Slice each part with the intended material, nozzle, layer height and profile. Inspect overhangs, bridges, first-layer edges and support removal access. |
| FAB-02 | Use accessible removable screws and loose nuts. No printed threads, heat-set inserts, bonded nuts, buried hardware or hardware installed mid-print. Existing metal component threads are permitted. | Remove every chassis fastener using the listed tools. Demonstrate that both ends are accessible and no hardware remains embedded in a print. |
| FAB-03 | Make sliding and locating fits tolerant of the actual printer. Separate clearances for holes, rails, lips, switch and corner relief. | Assemble prints without carving, filing, forced flexing, glue or screw-driven alignment. Verify with the actual parts and both ends of each joint. |
| FAB-04 | Carry motor, fastener and tether loads through supported walls or ribs. Avoid thin unsupported tabs and layer separation at the loop roots. | Inspect the planned load paths and the printed parts after assembly, suspension and repeated service. Reject cracking, permanent distortion or loose joints. |
| FORM-01 | Use aligned seams, consistent edge radii or chamfers, restrained shoulder transitions and protected cable exits. Eliminate unnecessary projections and exterior wire loops. | Review front, side and assembled views. Check that the silhouette remains continuous and no styling detail obstructs a tool, plug, tire or string. |

### Determine tolerances before fixing dimensions

**FAB-05.** Print a small sample of each critical interface in its intended orientation. Include both motor end walls, one full corner of each lip, the rail and stop, cable plug and switch openings, and representative holes. Use real hardware. Record nominal and measured dimensions, insertion behavior and free play.

For a centered sliding fit, total nominal gap equals opening minus mating width. Deduct observed opening undersize, mating-part oversize and registration error in the same direction. Allow separately for corner radii and first-layer bulge. Select the smallest tested gap that permits repeated free movement without rattle. Repeat after printer, material or orientation changes.

**FORM-02.** Compare the smallest two viable layouts by overall dimensions, printed mass, print time and number of parts disturbed during service. Prefer the smaller, lighter design when it passes the same fit, strength and service checks. Document any extra volume reserved for a specific use.

## 04  Drivetrain and fastener access

Retain two Pololu #3264 34:1 LP 12 V gearmotors with exposed encoders (48 counts per motor revolution), 4 mm aluminum hubs and 70 × 8 wheels. Each motor is approximately 0.101 kg and each wheel 0.0142 kg. Motor diameter is 25, length 63.5 excluding the 4 diameter × 12.5 output shaft. Each hub has a 4 bore, 19 outside diameter and 5 thickness.

### Correct the confirmed V1 nut interference

V1 used 2.5 plates, a 26 motor passage, and two enclosure screws per plate at X = ±10.6, Z = 12.2. A 5.5 across-flats M3 nut spans 6.35 across corners. V1 provided about 5.8 relief and less at the rear on the switch side. All four nominal nuts overlap the enclosure. The owner confirms installation difficulty and likely hand trimming. The location of one missing nut remains uncertain.

**DRV-01.** Give every nut an insertion path, seating face, turning or holding space and removal path with the motor in place. A trial socket of 8 outside diameter also hits the motor at all four V1 locations. The screw axis is only 16.16 from the axle. A straight socket needs more than 12.5 + 4 = 16.5 plus working allowance. Move the bolts or provide open side access for a wrench. Validate the actual tool on both printed ends.

**DRV-02.** Keep the two threaded M3 gearbox holes 17 apart, centered at Z = ±8.5 in the V1 orientation. Limit penetration to 6 per Pololu #3264. Verify under-head length minus actual clamped thickness at worst case. V1 M3 × 8 through 2.5 gives 5.5. Recheck engagement and available depth whenever the plate or washers change.

**DRV-03.** V1 likely used M3 × 12 through two 2.5 layers with a 2.4 nut at the plate and shell joints. Longer 16 and 20 screws strike the lower enclosure at the bottom seam. Select screws per joint and check both tip and driver travel. A socket with outside diameter 8 also fouled both lower module joints.

**DRV-04.** Keep shafts coaxial, locate motors positively and check rotating parts through a full turn under load. V1 reference gaps were 0.5 at the housing, 3 between encoder ends, 3.49 from head to hub and 0.1 from shaft tip to wheel. Confirm actual engagement, runout and cable clearance. Wheel and hub removal before gearbox screw access is acceptable if documented.

**DRV-05.** Reserve access to the hub set screw and the two wheel fixing screws on the 12.7 pitch circle. Model the actual screw heads and thread type before release. Confirm the set screw seats on the shaft flat. Assemble, turn and remove each wheel without forcing a shaft or contacting an encoder lead.

## 05  Electronics tray and sensor mounting

V1 carried a SparkFun RedBoard under an Adafruit Motor Shield v2.3 on the left, an MPU6050 inertial measurement unit (IMU) at upper right and an HC-05 Bluetooth board below it. Right-angle connections kept the package shallow. Keep this arrangement as the initial packaging study.

### V1 dimensions and open measurements

| Item | Reference geometry | What to establish on hardware |
|---|---|---|
| Carrier | Foam 105 × 78 × 4, about 3.5 at edges. Slot thickness 4.5. Guide tips 101.5 apart give 1.75 engagement per side when centered. | Stop to upper lip is 75. The flush board depended on compressed lower corners. A rigid 78 board needs different stops or relief. |
| RedBoard | Approximate 68.6 × 53.34 × 1.6. Geekworm M2.5 × 5+5 posts give 5 support height and a separate 5 stud. | Measure the hole pattern, pad clearance and actual nuts. One assumed nut clears a header by only 0.013. Check underside insulation and fastener protrusion. |
| Shield | Estimated 11.5 between PCB undersides and 8.5 pin projection. Total 26.6 from tray face in 28.5 available. | Measure the highest pin and dressed jumpers. The estimated 1.9 wall gap can disappear with thicker mounts. |
| Sensors | Approximate centers measured across and down from the upper USB corner are shield (38, 34), IMU (89, 11), radio (90, 44). | The radio model assumes 16 × 38. IMU pins approach the radio board within 0.36 vertically. Check actual sockets, cable turns and antenna space. |

### Tray requirements

**ELE-01.** Use a rigid keyed tray with a repeatable seated stop and reversible retention. Secure each board mechanically without hot glue. Retain compatible right-angle headers, support the stacked boards without bending them and clear the solder tails. Remove each board individually with the tray on the bench. Check reset, terminal screws and header access.

**ELE-02.** Seat the IMU flat on a rigid support with pin relief. Mark the axes and prevent rotation during service. V1 had holes up, header down and chip facing +X. The candidate sensor axes X, Y, Z map to body +Z, −Y, +X. Confirm signs with stationary gravity and a known forward tilt. Repeat after tray removal. Record the actual orientation and update firmware and simulation together if it changes.

**ELE-03.** Register the tray to the real USB connector and repeat the insertion check with the shield and wiring fitted. The USB cable must never serve as the tray stop.

**ELE-04.** Permit bench diagnostics with the tray supported outside the shell and accessible test connectors. Give the radio antenna its own unobstructed region away from the IMU header. Verify Bluetooth communication with the shell closed. Keep the shell-mounted switch independent of the tray.

## 06  Battery, external ports and wiring

Keep the battery high, close to the lateral center and removable with the chassis base assembled. Preserve a clear path for each plug, its cable bend and the hand or tool operating it.

### Retained components and V1 evidence

| Item | Interface to preserve |
|---|---|
| Battery | Turnigy 1000 mAh 3S 20C LiPo, 11.1 V nominal, 0.087 kg including leads. Body 20 along X, 77 along Y, 33 along Z. XT60 discharge and separate four-position JST-XH balance plug. |
| V1 mounting | Two adhesive hook-and-loop pairs on the rail-side wall (−X). Measured approximately 4 compressed and 5 recess from cap rim. Modeled center (−2.5, 0, 148). Nominal space opposite 9, about 10 by ruler. Only 2 above foam. |
| Power switch | Zupayipa rocker, O toward wheels. Body 12.45 wide × 16.00 high × 10.92 deep, clip span 19.05, bezel 14.99 × 20.83. V1 opening 12.5 × 19 on +Y, center X = 0, Z = 93. |
| USB | V1 opening 11 along X × 12 along Z on −Y, center X = −3.3, Z = 107.5. Socket face about 4.4 inside the inner wall. Actual cable overmold determines access. |

**PWR-01.** Retain the pack firmly at two separated locations or with an equivalent removable restraint. Provide a pull tab or finger space. Keep sharp edges and screw tips away from the wrapper. Test retention and release with a mass-matched dummy first. Confirm the actual pack can be disconnected and removed without pulling leads or moving the tray.

**PWR-02.** Make USB and the switch usable with the shell closed. Keep O down. Provide mechanical switch retention and an accessible release. V1 nominal switch width allowance was only 0.054 total. Test the actual clip and bezel in a wall sample, including the soldered tabs, insulation and wiring beside the radio. Exercise the rocker and connect the intended USB cable fully.

**PWR-03.** Separate the cap disconnect, switch leads, signal jumpers, motor feeds and encoder slack. Support bundles at seams without pinching. Allow the 3D path of each mated plug and the service loop. V1 estimated just 0.4 from the XT60 to the wall, 3.5 for one motor feed, and 14 from the tray bottom to the lower seam. Verify closure, release and extraction with a dressed harness. Keep wiring out of the rotating and encoder spaces.

### Space to reserve in the first layout

**PWR-04.** Start with estimated envelopes of 8.2 × 32 × 16 for the mated XT60 and 6 × 9 × 12 for the balance plug, in X, Y, Z order. The rocker terminals extend about 16.4 inside the wall and approach the radio assembly within about 3. Allow additional room for insulation, bends and unplugging. Replace these estimates with measurements before committing to shell depth.

Use the V1 lower cable space as a trial layout. Across the 37.5 seam, the model reserved 62 of width for inline plugs and 88 for slack. Reserve space through the whole closing motion. Verify by opening the cap, disconnecting the leads and releasing the tray without tugging any soldered termination.

## 07  Disassembly and tuning support

Design around the service sequence. Each operation needs room for hands, plugs, the tool body, fastener withdrawal and the moving module. Record the sequence with fastener sizes and connector labels on the assembly drawing.

### Required service demonstrations

| ID | Task | Pass condition on a fully wired build |
|---|---|---|
| SVC-01 | Isolate power and open the battery cap. | The switch is accessible. The cap can be supported while the battery is unplugged. No connector or board carries the cap weight. Release the pack without prying on the cells. |
| SVC-02 | Inspect and remove the electronics. | With the battery disconnected, unplug labeled leads, release the tray and withdraw it without removing the drive or pulling the fixed switch. V1 needed 80 upward travel. Check the entire chosen path. |
| SVC-03 | Replace a controller or sensor. | On a supported tray, reach the jumpers, reset control and both sides of the fixings. Replace a board without destroying the mount. Reseat the tray and recheck USB and IMU alignment. |
| SVC-04 | Service one drive. | Remove the wheel and hub if needed. Hold each nut and withdraw the plate and motor without disturbing the opposite motor. Restore all fasteners and repeat the rotation test. |
| SVC-05 | Reassemble without trapping wiring. | Inspect both seams before closing. Confirm cable slack, connector seating, switch access, free wheel movement and secure panels after each cycle. |

### Suspension for controller tuning

**TET-01.** Provide an overhead string attachment for proportional-integral-derivative (PID) tuning. Start with two symmetric protected loops or an equivalent balanced attachment. Route the load through structural joints to the base. Do not transfer suspension loads through the battery, tray, cables or a friction-only lid.

**TET-02.** Define the intended support mode, maximum assembled mass, anticipated loading, proof load and inspection criteria before powered use. Review the complete printed load path and anchor, including layer direction. Do not assume a static hang qualifies a fall arrest.

**TET-03.** Demonstrate attachment and release with the enclosure closed. With a supported, unpowered dummy load, verify that the string clears the switch, USB, leads and wheels and that the joints remain seated. Reject cracking or permanent deformation. For balance comparisons, keep the tether slack during valid trials and flag every catch.

## 08  Stability and mass distribution

A high battery was a deliberate V1 choice. Raising the pack changes both the gravitational moment and pitch inertia. The effect on recovery also depends on available motor torque, control delay and tuning. Preserve high placement as the starting point and verify the assembled robot's response.

### Establish a comparable baseline

**BAL-01.** Weigh the modules with their installed electronics, fasteners and assigned wiring. Use a consistent axle datum. Compute each center coordinate as the sum of mass times coordinate divided by total mass. Check the result by physical balance or suspension measurements. Report fore-aft and lateral offsets as well as height.

**BAL-02.** Record the pitching body separately from wheels and other rotating parts. Estimate its pitch inertia about its own center using component inertias plus each mass times its squared perpendicular distance to the pitch axis. Report in kg·mm² and multiply by 0.000001 for kg·m². Exclude cable reservation boxes, avoid counting battery leads twice and document how drivetrain mass is partitioned.

**BAL-03.** Locate the battery, boards and cables so they cannot shift during reversals. Keep the center near the axle plane in X and centered between wheels in Y. Compare measured offsets with V1 and explain any increase. Do not add ballast solely to raise the center without a measured recovery benefit.

### Proposed comparison protocol

| Step | Method and evidence |
|---|---|
| Control conditions | Use the same wheels, load, surface, battery charge range, sensor calibration and sample timing. Record firmware, gains and actual supply. Check free motion and eliminate tether assistance. |
| Trial definition | Before testing, define the starting lean, acceptable upright band, settling duration, time limit and failure rule. Use an angle both builds can recover from in preliminary supported tests. |
| A/B test | Compare V1 and V2 at matched settings first. Start with five releases per direction per build. Report every trial, including catches and saturation. Repeat with independent tuning and identify those results separately. |
| Decision | Compare recovery count, median settling time and peak overshoot by direction. Prespecify repeatability limits from V1. Seek more successful recoveries or shorter settling beyond that variation without worse recovery count or overshoot. Repeat inconclusive trials. |

**BAL-04.** Claim improved stability only with comparable evidence meeting the decision rule. If V1 cannot be run, report absolute V2 results and mark the comparison open. The V1 battery height of 148 describes one component. Whole-robot mass, center, inertia and validated controller performance remain unmeasured.

## 09  Prototype and release checklist

Use the V1 reconstruction as a starting envelope. Close each open dimension by measuring the actual hardware or testing a representative print. Record the result, part revision and remaining uncertainty with each decision.

### Recommended build order

| Stage | Evidence required before proceeding |
|---|---|
| A / Measure | Identify the intended tools, printer, build volume, material and hardware. Measure nuts, head heights, gearbox engagement, board hole patterns, shield projection, cable plugs and wire bends. Record available V1 service times and balance results. |
| B / Print critical interfaces | Prove both motor ends with the motors present. Test the lower joint, rigid tray corner, switch wall and USB cable. Record the fit allowances from section 03. Reject manual trimming as a production step. |
| C / Assemble in FreeCAD | Model fasteners, connector bodies, wiring reservations, tool access and withdrawal paths. Check both nominal and limiting dimensions. Require zero unintended solid intersections and positive running clearance throughout wheel rotation. Document intentional contacts and flexible fits separately. |
| D / Fit and service | Print the complete set. Repeat the section 07 tasks on the wired build. Start with three removal and refit cycles as a trial. Record elapsed time, tools, loose parts and alignment shifts. Each task must pass without damage. |
| E / Compare and release | Compare the same battery and tray tasks with V1 using the same operator and tools. Seek lower median service time without extra destructive steps. Verify suspension separately, then run section 08. Record unresolved items before declaring improvement. |

### Design records

**REL-01.** Deliver independently editable FreeCAD modules, an assembled model with installed components visible, a portable linked archive and print-ready files. Include a dimensioned assembly, joint and port drawings, exploded service views and a parts list with quantities, hardware lengths, masses and tools. Distinguish wire reservations from manufactured parts.

**REL-02.** Verify the extracted archive and reproduce the fit results. Retain the V1 reference unchanged. The V1 audit covered 174 physical-model solids and 21 wiring reservations. Its only four positive-volume clashes were motor plate nuts. V2 must clear these four locations and any new interfaces.

**Decision record.** For each requirement record pass, fail or open, the evidence, and any change needed. A modeled fit alone cannot close a physical test. If the baseline is unavailable, report serviceability or balance improvement as unverified.

**Evidence basis.** Owner design goals, teardown observations and measurements, reconstructed V1 geometry, component drawings and the 2017 hardware sketch. The gearbox insertion limit comes from the Pololu #3264 product description. Assumed tools, trial counts and proposed architecture may be revised with recorded evidence.
