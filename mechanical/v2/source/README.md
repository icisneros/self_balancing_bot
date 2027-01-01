# A1-E source

Run the [build commands](../../common/README.md) from `mechanical/`. The [driver](build.py) creates a temporary working directory for each run. Individual stages assume that working directory and write intermediate CAD there.

## Inputs

- [Shared hardware](../../common/components/) supplies the BREP shapes and reference coordinates. The [chassis generator](geometry/chassis.py) also serves the archived B2 workflow.
- [Controller datums](inputs/controller.json) include the NXP ODB++ digest, profile, drill data and selected component placements. To refresh from the original FRDM-K64F.zip, run [extract_controller.py](inputs/extract_controller.py) with the ZIP path as its only argument. The script uses gzip for Unix-compressed entries.
- [Shield datums](inputs/shield.json) include the Adafruit [v2.3 EAGLE](https://github.com/adafruit/Adafruit-Motor-Shield-V2-PCB) outline, holes, footprints, selected nets and source digests. Run [extract_shield.py](inputs/extract_shield.py) with the BRD and SCH paths in that order to refresh.

Both extractors write JSON in the current directory. Run them in a scratch directory and review the differences before replacing the inputs. Routine builds use the checked-in JSON directly and need no manufacturer archives, network access or legacy CAD.

## Build sequence

1. Reconstruct the chassis from shared hardware. Generate the battery holder, upright shell, ports, motor orientation, radio and shield mounts in [geometry](geometry/). Several stages depend on solid ordering and the Palette property. Preserve both when changing an intermediate group.
2. [Assemble](generator/assembly.py) the controller, fasteners, retention features and compact shell. [Compact dimensions](generator/compact.py) control the seam drop, regulator offsets, fuse position and jack recess. [Fixtures](generator/fixtures.py) define the revised supports.
3. On rebuild, [publish](generator/publish.py) the assembly, printable CAD, middle STEP, 11 numbered prints, five samples and manifest. [Render](generator/overview.py) the overview and open bay. The only input from the baseline directory is its README.
4. Run the [mount audit](generator/audit.py), [service checks](generator/service.py) and [independent readback](generator/verify_baseline.py). Verify and release check the saved assets against the generated geometry and compare both saved reports with fresh results. Release packages the verified baseline directory.

Inspect the new output and build log under `mechanical/dist/`. Rebuild checks its own products. Verify checks the repository copy. After an intentional design change, review the complete regenerated set before replacing the saved assets and running verify again.

## Naming

Use lowercase snake_case for active filenames, preserve the native `.FCStd` extension and use `README.md` for directory entry points. Print files begin with a two-digit installation identifier. Keep revision identity in the design documentation and Git history. The archived files retain their original names to preserve drawing references and historical tooling.
