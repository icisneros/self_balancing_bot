# V2 mechanical baseline · A1-E

[Engineering drawings · 13 A3 sheets](drawings/V2_Engineering.pdf) · [FreeCAD drawing book](drawings/V2_Drawings.FCStd) · [11 STLs](stl_files/)

[Individual FreeCAD parts](parts/) · [Assembly](baseline/assembly.FCStd) · [Middle STEP](baseline/middle_module.step) · [Printed CAD](baseline/printed_parts.FCStd) · [Print set and assembly notes](baseline/README.md) · [Acceptance](requirements.md) · [Bench log](prototypes/README.md)

**Use A1-E for new work.** This is the CAD baseline for the single-plane electronics chassis with the FRDM-K64F and AGM01, rotated Adafruit shield, HC-05, Pololu regulator, rocker, fuse and VM capacitor. The [revised motor bucket](documentation/motor_bucket_fit.png) is symmetric from the axle to the mounting tabs. Use issue 04 parts 01 and 04 together. The crown uses the [Rev E pack envelope](../../electronics/v2/rev_e.md). The assembled envelope is 173.7 wide × 70 deep × 270 high in mm. Physical qualification is open.

[Open electronics bay](baseline/open_bay.png) · The 139 mm middle module uses a vertical fuse and lower regulator. Install the matching frame and door together.

![Closed chassis and service view](baseline/assembly_overview.png)

## Editing a part

Open the numbered file in [parts](parts/) and activate its Part Design Body. Add features to that Body and save. Each Body starts with the installed solid from the original design. Keep its placement, file name and original Body so the links stay valid. Both assembly files use relative links. Keep the `parts/` and `baseline/` directories together when moving the design.

FreeCAD uses the current Body tip. Recompute the assembly after editing in the same session, or reopen it if you edited elsewhere. STL, STEP, previews and drawings are exported snapshots.

## Regeneration and verification

For just the 11 STLs and five frame samples, run `python3 common/build.py v2 stl` from `mechanical/`. The command reads the saved parts and prints a new output directory under `dist/`. Use its `stl_files/` for slicing. The repository copies stay unchanged until you replace them along with the new `baseline/manifest.json` and `baseline/samples/`. Use a full rebuild for fit checks and updated STEP and previews.

From `mechanical/`, run `python3 common/build.py v2 rebuild` to generate a fresh set, `python3 common/build.py v2 verify` to check the saved set or `python3 common/build.py v2 release` for a checked ZIP. Each writes to a new directory under `dist/`.

Run `python3 common/build.py v2 drawings` from `mechanical/` to project the saved CAD and regenerate the A3 set. Print at actual size. Use the CAD for detailed profiles.

- [Build environment](../common/README.md) · [Generator and input provenance](source/README.md) · [Design decisions](documentation/design_decisions.md)
- [Mount checks](baseline/audit.json) · [Service checks](baseline/service.json) · [Mesh manifest](baseline/manifest.json)

## Historical material

[B2 Rev 13](legacy/rev13/README.md) contains the predecessor chassis, guide, drawings, slicer project and test records. Its tray, frame, crown and electronics instructions do not apply to A1-E. The active build regenerates its chassis from shared hardware.
