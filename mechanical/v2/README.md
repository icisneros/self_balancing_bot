# V2 chassis · B2 Rev 13

[FreeCAD assembly](assembly/B2_Service.FCStd) · [Picture assembly guide](documentation/V2_Assembly.pdf) · [13-sheet PDF](drawings/V2_Engineering.pdf) · [TechDraw book](drawings/V2_Drawings.FCStd) · [Print files](stl_files/) · [Prototype log](prototypes/README.md)

The selected prototype has independent front covers for electronics and battery access. Overall size is 70 deep × 173.7 wide × 235 high, excluding routing. Physical fit, strength and balance remain unverified. Arduino fixing and reset access are deferred.

![Closed and open chassis](documentation/B2_Rev13.png)

## Removable cover and carrier-free wiring

[Latest service study](components/ServiceBay/README.md) · [Closed](components/ServiceBay/Closed.FCStd) · [Open](components/ServiceBay/Open32.FCStd). Use two shield posts and the printed lip. The separate radio keeper, fixed power hardware and removable harness replace the earlier placement-only trial.

## Earlier direct chassis mounts · Rev E

[Motor shield placement and standoff checks](components/NoCarrier.md) · [FreeCAD study](components/NoCarrier.FCStd). This version removes both carriers and the internal power plug. It retains external J26 access. Fastener fit remains open.

## Earlier controller stack study

[Direct rear mounting and USB clearances](components/FRDM_Rear.md) · [Open the prior fit study](components/FRDM_Rear.FCStd). This trial removes the rubber feet and full tray, with right-angle adapters and a small radio carrier.

[FRDM-K64F and AGM01](components/FRDM.md) · [FreeCAD stack](components/FRDM_Stack.FCStd) · [Tray and cover trial](components/FRDM_Fit.FCStd). This preliminary fit study preserves Rev 13 and uses estimated stack dimensions.

## Separate Rev D electronics packaging study

[Open the holder study](analysis/BatteryStudy.FCStd) · [Rebuild script](scripts/battery_study.py) · [Sizing and test limits](../../electronics/v2/rev_e.md#battery-holder). The study uses two inner straps, end stops, a taller pack and a separate protection reserve. Retain external rocker and OpenSDA access in the next tray design. Released B2 files and assembly instructions below remain Rev 13.

## Changes in Rev 13

![Motor retainer and battery straps](documentation/Retention.png)

- **Motors:** the saddles now reach the axle line and join both tub walls. One cap (part 11) holds both motors with four recessed M3 × 12 screws. The foam liners are gone.
- **Lower seam:** gussets inside each side wall brace the tub tongues fore and aft.
- **Battery:** two straps hold the pack near its ends. The crown has four strap stations. No foam is modeled, so end-to-end sliding is resisted by strap friction only.
- **Crown:** the front rail is 5 high instead of 2. The hatch and upper seam nuts load into side slots without washers.
- **Covers:** 0.3 clearance above and below the middle cover and hatch.
- **Wheels:** the wheel screws and hub set screws are now modeled. Their 4-40 lengths are estimates.

## Build and inspect

1. Start with the [fit samples](prototypes/samples/README.md) and [21-step assembly guide](documentation/V2_Assembly.pdf). Follow the [slicer guide](stl_files/README.md). Use the matching crown and hatch.
2. Open the assembly and fit all. Hide Skin and Clamps to inspect the tray. Hide Hatch and HatchClamps for the battery. Routing shows estimated occupied space.
3. Record the [requirements](requirements.md) and physical results in the bench log. [Exploded layout](documentation/B2_Layout.png) · [Bounds](analysis/Rev13_bounds.json) · [Assembly checks](analysis/Checks.json) · [Service checks](analysis/Service.json) · [Port sweep](analysis/Port.json).

## Fit and service notes

Use the [assembly PDF](documentation/V2_Assembly.pdf) for the build sequence. It omits wiring. Dimensions below are in mm, using the installed coordinates on [engineering sheet 01](drawings/V2_Engineering.pdf). Start with the fit samples and a dummy pack. Disconnect power before service.

### Drive and frame

- **Steps 2–5.** Fit plate 02 on +Y and 03 on −Y. Align the encoder exits and plate holes before seating the motors. To clear the flange, lower an Ø8 × 12 socket 12 mm inboard of each plate nut, then slide it outward to |Y| = 62.5. Check access at both ends before fitting the hubs.
- **Step 5.** The face screws set the shaft position. The retainer leaves 0.3 clearance around each motor can. Check that the screw heads sit below the retainer feet. Never use the retainer to pull a motor into alignment.
- **Steps 7 and 15.** Check that the keys seat at Z = 38 and 142 before tightening the seams. See sheet 11 for fasteners.
- **Steps 16–17.** Fitting the wheels after the crown keeps the tub flat and leaves the hub set screws accessible from above. The modeled 3/8-inch wheel screws end nearly flush with the backs of the hubs. Check clearance to the motor screw heads through a full turn.

### Switch and electronics

- **Step 6.** Insert the rocker from +Y with the keeper chamfer outward. The screws sit at Z = 82 and 116. Measure the flange against the modeled 2.9812 bezel depth. Check both switch positions, finger clearance and retention. Avoid forcing a protruding switch into its recess.
- **Step 11.** The model uses two 1 mm insulating rings. If you skip the printed rings, use suitable insulating washers and check nut engagement.
- **Step 12.** Seat the radio on the tray lands and toe. Fit the bridge from +X with its flat face out. The rear screws sit at Y = 20.5 and 44.5, Z = 68.5. Connect from below. Check the 0.4 module gap, solder tails, antenna clearance and board flex.
- **Steps 6 and 12.** Each screw takes two Ø7 × 0.5 washers and a 5.5 across-flats × 2.4 nut. Verify thread projection against the nominal 0.6 at the keeper and 0.4 at the bridge.
- **Tray service.** Check USB access and header clearance with real connectors. Remove the middle cover, unplug and park the leads, then withdraw the tray along +X. The [service checks](analysis/Service.json) include intentional stops and omit wire bends.

### Battery and harness

- **Steps 15 and 20.** The four crown side slots capture the nuts without washers. For a battery exchange, remove only the two hatch screws and release both straps. Catch the nuts as they slide out sideways. Leave the structural seams fastened.
- **Steps 18–19.** Route the 12 mm straps at Y = ±30, with the +Y strap under the leads. The stations at Y = ±10 accept extra straps. Seat the pack on the floor ribs and add foam if needed to limit sliding.
- **Cable passage.** The 106 × 13 opening has R2.5 corners and spans X = 5 to 18 and Y = −53 to +53. The [clearance check](analysis/Port.json) spans Z = 135 to 147.5 and excludes the FromPack route and straps. Each strap overlaps the rear edge by 1.5 across its width. Check the 5 mm front rail for flex, inspect printed edges for abrasion and test harness bends and strain relief with a dummy pack. Make sure the hatch slides without snagging the leads.

## Engineering record

Sheets 01–02 show the assembly and BOM, 03–10 detail the printed parts, 11 lists fasteners, 12 covers assembly and inspection and 13 details the motor retainer. Rev B is a nominal prototype issue. The editable geometry lives in [rebuild.py](scripts/rebuild.py). The standalone CAD contains generated solids.

Run `python common/build.py v2 rebuild` from mechanical with the [documented environment](../common/README.md). Use `v2 guide` to redraw the picture guide. Its steps live in [guide_steps.py](scripts/guide_steps.py). Copy the new PDF to `documentation/`. Use `v2 release` for engineering, full-size mesh and sample ZIPs. No V1 files are required.
