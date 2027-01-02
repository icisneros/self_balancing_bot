# A1-E design decisions

Use the [assembly notes](../baseline/README.md) for dimensions, fasteners and installation. The [bench log](../prototypes/README.md) tracks physical checks. The CAD models establish nominal fit only.

## Packaging and service

| Decision | Reason and consequence |
|---|---|
| Center the entire bucket on the axle | Issue 04 moves the upper assembly 2 mm rearward. The 48 mm deep shell now meets straight bucket walls at X = ±24. Matching centered tongues and frame sockets replace the offset joint. The internal retainer drops straight down. Recheck the balance point on the physical robot. |
| Mount the boards on one upright spine | The horizontal layouts required a 212 × 138 mm footprint or stacked shelves. The upright layout preserves the motor mounting pattern and gives front access to each board. The complete robot is 173.7 × 70 × 270 mm. |
| Keep the cover free of wiring | The old tray and wired cover needed room to move the harness during removal. The current door comes off independently. The proposed pair of cover connectors and the old 32 mm service position no longer set harness lengths. |
| Keep Ethernet and use J26 | A side pocket accommodates the installed jack without board modification. J22 stays blocked. Check the real J26 overmold against the side wall. |
| Rotate the motor shield 180° | VM faces up and the motor leads exit toward the radio. Three posts replace the two-post lip. Remove the unused servo headers and inspect the nearby pads before seating the hardware. |
| Mount the radio pins up | The bridge moves the plugs clear of the motor exits. The unplug sweep leaves only 0.245 mm in projection below the regulator. Verify removal on the physical sample. |
| Shorten the middle by 11 mm | The upper seam moves from Z 188 to Z 177. Another millimeter would intrude 0.34 mm into the reserved cable approach at the AGM01. Use the matched frame and cover. |
| Move the fuse and regulator | The vertical fuse, lower regulator and shifted capacitor preserve the cable passage and terminal access. The regulator has four electrical holes, so a bridge and tie capture the edges. The connector envelope is a space reservation. Follow the [electrical plan](../../../electronics/v2/rev_e.md) for termination. |
| Retain two inner battery straps | The Y ±10 mm stations fit short bodies better than the outer stations. Issue 05 removes the end fences and floor ribs. Fit foam to the wrapped pack and leave room for the straps underneath. Check the wrapped pack, lead exits, hatch and optional protection space together. |

## Manufacturing references

The board model uses NXP PCB 28163 E. Its outline measures 81.28 × 53.34 mm with 6.35 mm corner radii. The upper and lower mounting rows span 54.9275 and 53.7083 mm, respectively. Using a rectangular pattern would misplace the USB-side hole. The four drill centers agree across the ODB++ and NC data. The [installed coordinates](../baseline/audit.json) use Y = −36.26 + 25.4u and Z = 118.8194 + 25.4v for source coordinates in inches.

Check the board markings against the [inventory](../../../electronics/v2/inventory.md). The stack uses measured heights of 19.25 and 27.85 mm from the controller underside and a 2.6 mm jack gap. Package heights, solder, connector bends and fine board details remain approximate. Try the [control bay](../baseline/samples/control_bay.stl) before printing the full frame.

The shield uses the Adafruit v2.3 outline, drill and pad locations. Connector population and orientation reflect the bench photographs. The regulator model uses the [Pololu drawing](https://www.pololu.com/file/0J1442/s7v8x-step-up-step-down-voltage-regulator-dimensions.pdf) and [drill guide](https://www.pololu.com/file/0J933/reg09b-drill.dxf). Its PCB measures 11.43 × 16.51 × 1.02 mm. Verify the bridge lips, insulation and solder clearance on the printed sample.

## Earlier studies

Commit `33c9e01` retains the original studies, intermediate assemblies, figures, checks and trial meshes. From the repository root, inspect the historical paths with `git ls-tree -r --name-only 33c9e01 -- mechanical/v2/concepts mechanical/v2/components`. Use `git show 33c9e01:mechanical/v2/concepts/a1_k64f/README.md` to read a study without changing the working tree. The [B2 archive](../legacy/rev13/README.md) keeps the historical drawings, slicer project and original prototype records together.
