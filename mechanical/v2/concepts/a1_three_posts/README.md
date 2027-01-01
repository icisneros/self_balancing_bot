# A1-E-3 • three-post shield trial

[FreeCAD robot](A1-E-3.FCStd) · [Installed](Installed.png) · [Assembly detail](Mounts.png) · [Component STEP](Shield23.step) · [FreeCAD shield](Shield23.FCStd) · [Fit sample](PostTest.stl)

The [previous assembly](../a1_radio/A1-E-Radio.FCStd) remains intact. Hide Door and Clamps to see the shield. PCB, Standoffs, Screws and RearNuts are separate groups. Palette properties supply the render colors. The standalone part omits the mounting hardware and the robot's external VM capacitor. That capacitor stays in VMcapacitor in the assembly. The former lip and both simplified supports were removed.

## Source and assumptions

The custom shield uses Adafruit's [v2.3 EAGLE board](https://github.com/adafruit/Adafruit-Motor-Shield-V2-PCB/blob/master/Adafruit%20Motor%20Shield%20v2.3.brd) and [schematic](https://github.com/adafruit/Adafruit-Motor-Shield-V2-PCB/blob/master/Adafruit%20Motor%20Shield%20v2.3.sch). The outline, three 3.2 mm drills, footprints, pad and prototype positions come from EAGLE. The schematic cross-check is limited to matching selected net names. board.json records extracted geometry and the two source SHA-256 values in BRD, SCH order.

The owner's v2_electronics_bench_motorboard.jpeg and adafruit_motorboard_0 through _3.HEIC inform population, orientation, socket construction, terminal detail and the servo corner. The outer row of digital solder joints sits behind the inward-facing socket bank. Header plastic thickness is estimated at 2.8 mm centered 4 mm from the PCB underside to clear the R7 area. Component heights, solder and connector shapes are approximate. The model omits fine traces, artwork, small routing vias, most underside details and threads.

## Mounting trial

The 180° shield placement and raised right-hand radio pins are unchanged. For shield coordinates (u,v,w), installed XYZ is (w − 14, 18.08 − u, 93.84 − v), in mm. The rear spine has three 2.9 through holes with 8 × 0.65 rear recesses. The 3 mm wall leaves a 2.35 grip. With a 5 mm stud and a 2 mm nut, 0.65 projects. Verify those nut dimensions, rear tool access and wall strength. The kit's assumed 4.5 across-flats body and 5 mm male/female post are not caliper measurements.

The trial uses three [NBK SNSS-M2.5-5-SD small head screws](https://www.nbk1560.com/en/products/specialscrew/nedzicom/miniaturescrew/SNSS-SD/SNSS-M2.5-SD/SNSS-M2.5-5-SD/), 3.8 diameter × 2.5 head, 2 mm hex drive, no washer. Confirm 3.4 thread penetration does not bottom out. A centered head bears on only 0.30 radially around a 3.2 hole. An assumed 4.5 diameter head interferes with the servo base by 0.218. Check the supplied screws before buying hardware. The larger size clears the other two locations in this nominal model.

| Position viewed from front | Y | Z | 3.8 head clearance |
|---|---:|---:|---:|
| Servo, lower right | 2.84 | 43.04 | 0.132 |
| Left edge | −47.96 | 58.28 | 2.215 |
| VM, upper right | 4.11 | 91.30 | 0.780 |

Print the 78 × 61 × 3 sample at 100%, recesses up. Turn it over left to right for installation. Loosely place the three posts and align the lower right hex flat parallel to the adjacent servo header edge. Hold that flat when tightening the rear nut. Check clearance to real solder and copper on the underside. Rest the unpowered board on all posts and start all screws by hand. Check that all heads seat flat, the 2 mm key enters straight, and no screw pushes the PCB sideways or contacts a pin. Stop on any contact, rocking or bowing. The sample tests fit only. The 0.152 nominal gap between that flat and solder is sensitive to post rotation. A printed test and physical clearance check are required before relying on this as a fall restraint.

## Verification and rebuild

[Fit checks](checks.json) cover inter-group collisions of new hardware and PCB components with existing parts, head approach and straight driver access with the cover and clamps removed. Distances exclude intentional PCB seating surfaces. The post statistic is clearance to estimated solder tails. There is no electrical isolation, torque, tolerance-stack or impact certification. [Readback](readback.json) checks valid solids in both FreeCAD files and the reimported STEP.

Use FreeCAD Python with ../../scripts on PYTHONPATH from this folder. To refresh geometry run extract.py with the downloaded BRD and SCH as arguments. Run build.py for checks, build.py save for CAD, verify.py for readback, draw.py then plate.py for illustrations and coupon.py for the test STL.
