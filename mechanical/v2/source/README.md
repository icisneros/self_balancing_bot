# A1-E source

Run the [build commands](../../common/README.md) from `mechanical/`. The [driver](build.py) creates a temporary working directory for each run. Individual stages assume that working directory and write intermediate CAD there.

## Inputs

The 11 [FreeCAD parts](../parts/) are the design masters. [Part mapping](generator/part_library.py) identifies each Body, assembly occurrence, construction slot and print rotation. The assembly uses relative `App::Link` references to those Bodies. [STL export](generator/export_stl.py) meshes their saved tips and cuts fit samples from the saved middle frame. Use `python3 common/build.py v2 stl` from mechanical/ for a mesh-only build.

- [Shared hardware](../../common/components/) supplies the BREP shapes and reference coordinates. The [chassis generator](geometry/chassis.py) also serves the archived B2 workflow.
- [Controller datums](inputs/controller.json) include the NXP ODB++ digest, profile, drill data and selected component placements. To refresh from the original FRDM-K64F.zip, run [extract_controller.py](inputs/extract_controller.py) with the ZIP path as its only argument. The script uses gzip for Unix-compressed entries.
- [Shield datums](inputs/shield.json) include the Adafruit [v2.3 EAGLE](https://github.com/adafruit/Adafruit-Motor-Shield-V2-PCB) outline, holes, footprints, selected nets and source digests. Run [extract_shield.py](inputs/extract_shield.py) with the BRD and SCH paths in that order to refresh.

Both extractors write JSON in the current directory. Run them in a scratch directory and review the differences before replacing the inputs. Routine builds use the checked-in JSON directly and need no manufacturer archives, network access or legacy CAD.

## Build sequence

1. Reconstruct the chassis from shared hardware. Generate the battery holder, upright shell, ports, motor orientation, radio and shield mounts in [geometry](geometry/). Several stages depend on solid ordering and the Palette property. Preserve both when changing an intermediate group.
2. [Assemble](generator/assembly.py) the controller, fasteners, retention features and compact shell. [Compact dimensions](generator/compact.py) control the seam drop, regulator offsets, fuse position and jack recess. [Fixtures](generator/fixtures.py) define the revised supports. These scripts provide construction references and hardware placement. The saved Bodies replace the corresponding construction shapes before publishing, rendering and checking. Change the part files directly for design edits. The electronics construction frame places the wheel axis at X = 2. The publisher subtracts that offset from all installed geometry so the saved assembly, individual parts, STEP and drawings share the axle origin. The verification stage compares the motor tub with its reflection across X = 0.
3. On rebuild, [publish](generator/publish.py) the linked assembly, middle STEP, 11 numbered prints in [stl_files](../stl_files/), five samples in [baseline/samples](../baseline/samples/) and a [manifest](../baseline/manifest.json) with paths relative to its own directory. [Render](generator/overview.py) the overview and open bay. The only input from the baseline directory is its README.
4. Run the [mount audit](generator/audit.py), [service checks](generator/service.py) and [independent readback](generator/verify_baseline.py). Verify and release check the saved assets against the generated geometry and compare both saved reports with fresh results. Release packages baseline, parts and stl_files together.

The separate [drawing scripts](drawing/) load each numbered Body directly from [parts](../parts/) and use the assembly for hardware and installed references. Run `python3 common/build.py v2 drawings` from `mechanical/` to generate a combined PDF, individual PDFs and SVGs, and an embedded FreeCAD book. Review each sheet before replacing the two [drawing files](../drawings/). The book contains static artwork. Update nominal dimensions and notes in [drawings.py](drawing/drawings.py) when the design changes.

Inspect the new output and build log under `mechanical/dist/`. Rebuild checks its own products. Verify checks the repository copy. After an intentional design change, review the complete regenerated set before replacing the saved assets and running verify again.

## Naming

Use lowercase snake_case for active filenames, preserve the native `.FCStd` extension and use `README.md` for directory entry points. Print files begin with a two-digit installation identifier. Keep revision identity in the design documentation and Git history. The archived files retain their original names to preserve drawing references and historical tooling.

## A1-E illustrated assembly guide

The [guide](../documentation/V2_Assembly.pdf) uses the installed shapes and palettes in the saved assembly. The existing common build command for `guide` targets historical Rev 13. For A1-E, run these commands in `mechanical/v2` using a Python environment with numpy, Pillow, reportlab and pypdf, plus macOS Arial, FreeCAD and a C++17 compiler.

```sh
D=$(mktemp -d)
F=${FREECAD_ROOT:-/Applications/FreeCAD.app/Contents/Resources}
c++ -O3 -std=c++17 ../common/drawing/studio.cpp -o "$D/studio"
PYTHONPATH="$F/lib" FREECAD_USER_HOME="$D" QT_QPA_PLATFORM=offscreen \
  "$F/bin/python" source/guide/meshes.py "$D/model.npz"
python3 source/guide/views.py "$D"
python3 -B source/guide/book.py "$D" "$D/V2_Assembly.pdf"
echo "$D/V2_Assembly.pdf"
```

Edit guide/steps.py for wording and quantities. After changing a view, append the step numbers to the views.py command to redraw just those panels. Regenerate all views after CAD changes. The book checks inventory totals and page text. Check the images before replacing the published PDF. Exploded views show assembly order and direction. Offsets are illustrative and have not been tested as continuous insertion paths.
