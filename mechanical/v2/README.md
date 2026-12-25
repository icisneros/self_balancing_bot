# V2 mechanical design • B2 Revision 12

**Phase 6 closed by owner selection.** Use [B2_Service.FCStd](concepts/review12/B2_Service.FCStd) as the concept baseline for detailed design. Keep this revision intact when starting the next iteration. The model contains generated solids with script-controlled geometry. Physical qualification and production drawings remain open.

[Phase 6 report · PDF](documentation/Phase_6.pdf) · [Markdown](documentation/Phase_6.md) · [Portable report with images](documentation/Phase_6.zip) · [Specification Revision A](V2_Mechanical_Specification.md) · [Prototype log](prototypes/README.md)

![Selected assembly in closed and service configurations](documentation/B2_Rev12.png)

## Start here

- [Battery cable opening](concepts/review12/CablePort.png) · [Clearance check](concepts/review12/Port.json). Use the updated crown and hatch together for the 106 × 13 mm passage.

- [Full-size STL files](stl_files/) · [Slicer guide](stl_files/README.md) · [Download ZIP](stl_files/B2_Rev12_STLs.zip). Run scripts/export_stl.py with FreeCAD Python to regenerate from the selected assembly.

- [Current implementation and hardware](concepts/review12/README.md) · [Exploded and side views](documentation/B2_Layout.png) · [Measured CAD bounds](analysis/Rev12_bounds.json)
- [Assembly checks](concepts/review12/Checks.json) · [Service probes](concepts/review12/Service.json) · [Local test samples](concepts/review12/Fit_samples.zip)
- Open the standalone assembly and use Fit all. Hide Skin and Clamps to inspect the wired carrier. Hide Hatch and HatchClamps to expose the pack. Routing contains estimated volumes. The IMU plug now clears the switch during the modeled tray pull. Park actual leads before moving the tray.
- Use the Rev 12 checks for the switch and radio. Review 11 documents earlier interferences. The Arduino fixing and reset remain deferred. The tub has plain side walls with saddle ribs, while the removable electronics cover keeps the Rev 09 grid.

## Regenerate the selected record

From mechanical/v2 on the project Mac, run the checks on the existing assembly before considering a rebuild. Builders overwrite generated files. Use a working copy. To regenerate the assembly itself, run scripts/rebuild.py with the bundled interpreter. It reads the V1 source assemblies, builds intermediate geometry in a temporary directory and writes only the selected assembly to concepts/review12. The stage scripts retain their original working filenames internally. For local test meshes run scripts/service_samples.py.

```sh
(
  set -e
  F=/Applications/FreeCAD.app/Contents/Resources
  temp=$(mktemp -d)
  export PYTHONPATH="$F/lib" QT_QPA_PLATFORM=offscreen
  export FREECAD_USER_HOME="$temp" FREECAD_USER_DATA="$temp" FREECAD_USER_TEMP="$temp"
  "$F/bin/python" scripts/retention_check.py --service
  "$F/bin/python" scripts/service_check.py
  "$F/bin/python" scripts/port_check.py
  "$F/bin/python" scripts/service_views.py
  "$F/bin/python" scripts/phase6_views.py
)
python3 scripts/report.py
```

The PDF builder uses Pillow, ReportLab and macOS Verdana. It reads the Markdown page breaks and the saved concept images. The Phase 6 report preserves the decision history. Its comparison figures are in documentation/figures.
