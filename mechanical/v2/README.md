# V2 chassis · B2 Rev 13

[FreeCAD assembly](assembly/B2_Service.FCStd) · [Picture assembly guide](documentation/V2_Assembly.pdf) · [13-sheet PDF](drawings/V2_Engineering.pdf) · [TechDraw book](drawings/V2_Drawings.FCStd) · [Print files](stl_files/) · [Prototype log](prototypes/README.md)

The selected prototype has independent front covers for electronics and battery access. Overall size is 70 deep × 173.7 wide × 235 high, excluding routing. Physical fit, strength and balance remain unverified. Arduino fixing and reset access are deferred.

![Closed and open chassis](documentation/B2_Rev13.png)

## Changes in Rev 13

![Motor retainer and battery straps](documentation/Retention.png)

- **Motors:** the saddles now reach the axle line and join both tub walls. One cap (part 11) holds both motors with four recessed M3 × 12 screws. The foam liners are gone.
- **Lower seam:** gussets inside each side wall brace the tub tongues fore and aft.
- **Battery:** two straps hold the pack near its ends. The crown has four strap stations. No foam is modeled, so end-to-end sliding is resisted by strap friction only.
- **Crown:** the front rail is 5 high instead of 2. The hatch and upper seam nuts load into side slots without washers.
- **Covers:** 0.3 clearance above and below the middle cover and hatch.
- **Wheels:** the wheel screws and hub set screws are now modeled. Their 4-40 lengths are estimates.

## Build and inspect

1. Start with the [fit samples](prototypes/samples/README.md) and [assembly guide](assembly.md). Follow the [slicer guide](stl_files/README.md). Use the matching crown and hatch.
2. Open the assembly and fit all. Hide Skin and Clamps to inspect the tray. Hide Hatch and HatchClamps for the battery. Routing shows estimated occupied space.
3. Record the [requirements](requirements.md) and physical results in the bench log. [Exploded layout](documentation/B2_Layout.png) · [Bounds](analysis/Rev13_bounds.json) · [Assembly checks](analysis/Checks.json) · [Service checks](analysis/Service.json) · [Port sweep](analysis/Port.json).

## Engineering record

Sheets 01–02 show the assembly and BOM, 03–10 detail the printed parts, 11 lists fasteners, 12 covers assembly and inspection and 13 details the motor retainer. Rev B is a nominal prototype issue. The editable geometry lives in [rebuild.py](scripts/rebuild.py). The standalone CAD contains generated solids.

Run `python common/build.py v2 rebuild` from mechanical with the [documented environment](../common/README.md). Use `v2 guide` to redraw the picture guide. Its steps live in [guide_steps.py](scripts/guide_steps.py). Copy the new PDF to `documentation/`. Use `v2 release` for engineering, full-size mesh and sample ZIPs. No V1 files are required.
