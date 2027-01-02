## Current v2 workflow

From mechanical/ run `python3 common/build.py v2 verify` to check the saved A1-E assets, `python3 common/build.py v2 rebuild` for a clean output tree, or `python3 common/build.py v2 release` for a verified ZIP. Each writes to a fresh dist folder. These paths use FreeCAD Python. The overview uses Pillow and macOS Arial. Set FREECAD_ROOT to override the application Resources directory.

See the [source guide](../v2/source/README.md) for inputs, regeneration stages and naming. All three commands recreate the starting chassis and intermediate assemblies from source. Release writes `baseline.zip`. The current build does not read the [historical archive](../v2/legacy/rev13/README.md).

Run `python3 common/build.py v2 stl` for a quick mesh export from the 11 saved [FreeCAD parts](../v2/parts/). It writes the print set, samples and manifest to a fresh dist folder.

Append `--rev13` to select the historical v2 workflow. The guide action still produces historical B2 material. Run `python3 common/build.py v2 drawings` for the [A1-E sheets](../v2/drawings/V2_Engineering.pdf) using the drawing dependencies below. The drawing command reads the saved CAD independently of rebuild. The A1-E ZIP contains sibling `baseline/`, `parts/` and `stl_files/` folders. Keep the first two together for the relative FreeCAD links. The descriptions below apply to V1 and archived B2.

# Mechanical builds

From `mechanical/`, run the commands below with Python 3 and FreeCAD installed. The tested Mac uses FreeCAD 26.3 at `/Applications/FreeCAD.app/Contents/Resources`. Override `FREECAD_ROOT` for another installation with `bin/python` and `lib`. Use FreeCAD's bundled scientific packages. The drawing renderer runs in the calling Python environment and uses macOS Arial and Arial Bold.

~~~sh
python3 -m venv /tmp/bot-drawings
source /tmp/bot-drawings/bin/activate
python -m pip install reportlab==4.4.9 pypdf==6.21.4
python common/build.py v1 rebuild
python common/build.py v2 rebuild --rev13
~~~

Replace `rebuild` with any action below. Each run prints its own output directory under `dist/`. Inspect `build.log` if a step fails. Only a final PASS means all requested steps completed. Direct stage scripts can overwrite their inputs.

| Action | Input and checks |
|---|---|
| rebuild | Creates CAD from source in an empty tree, verifies it, renders views and builds drawings. V2 compares the result with the saved assembly when present. |
| verify | Checks the saved assembly in a temporary copy. V2 also regenerates meshes and compares their nominal data and analysis with the saved results. No drawing dependencies needed. |
| drawings | Projects the saved CAD, writes individual PDFs and SVGs, a combined PDF and an embedded TechDraw book. Reopens the book separately. |
| release | Verifies saved CAD, creates drawings, packages and extracts ZIPs, then checks the portable assemblies. |
| guide | V2 only. Checks that each step in the picture guide has a clear path, then draws `V2_Assembly.pdf` from the saved CAD. Needs a C++ compiler, no drawing dependencies. Takes three to four minutes. |

The two drawing books contain static SVG artwork. Edit dimensions and annotations in the corresponding scripts before issuing a changed design. Print at actual size on A3. Review every page after geometry changes.

## Shared hardware

[Source files](source/) include drivetrain STEP models, board geometry and rocker evidence. V1 uses these inputs to rebuild links. [hardware.zip](components/hardware.zip) is a **source library** of 42 named BREP shapes, including individual fastener features. Each local origin is the center of its bounding box, in mm, with the reference orientation preserved. [hardware.json](components/hardware.json) restores drive and battery datums in axle coordinates and electronics in carrier coordinates. V2 applies its own offsets and builds its own printed parts and restraints.

The library came from the verified V1 baseline at `490327e`. For a deliberate hardware change, run `v1/scripts/export_components.py /tmp/hardware.zip` with FreeCAD Python after verifying V1. Review the paired ZIP and JSON together and test both designs before replacing the library. Routine builds never update it.

## Historical records

Git commit `490327e` preserves the original V1 archives, alternative meshes, observation log and V2 Phase 6 report with its figures. For example, from the repository root run `git show 490327e:mechanical/v2/documentation/Phase_6.pdf > /tmp/Phase_6.pdf`. The earlier requirements are in `8c3a13c:mechanical/v2/V2_Mechanical_Specification.md`.
