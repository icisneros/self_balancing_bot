# A1-E baseline acceptance

[Current build](baseline/README.md) · [Bench log](prototypes/README.md)

| Scope | Current evidence | Required physical checks |
|---|---|---|
| SYS, INT, FORM | Seams at Z 38 and 177, independent covers, 270 mm overall height | Check printed seating, alignment and key engagement without forcing |
| FAB, REL | 11 printable meshes and 5 samples, saved CAD and STEP readback | Review slicer supports and fit on the selected printer. Rev 13 drawings are historical |
| ELE, SVC | Direct mounting, J26 and tool envelopes, sampled service travel | Check the actual board revision, unplugging, strain relief, radio and three removal cycles |
| PWR | Rev E bare body and cable passage, straps at ±10, VM entry probes | Check wrapped pack, connectors, switch, solder clearance and retention with an inert pack |
| DRV, TET, BAL | Existing bucket and crown suspension geometry | Drive access, inert retention and impact tests, suspension load and balance remain open |

The following matrix is archived for B2 only.

# B2 Rev 13 acceptance criteria

Revision A IDs refer to the [historical requirements](../common/README.md#historical-records). B2 was selected for independent front access to the battery and tray. The rigid carrier, removable retention and wider motor bolt pattern address V1 service problems. The matched 106 × 13 port supersedes the 36 × 13 trial. The original Phase 6 comparison remains in Git.

| IDs | Acceptance evidence | Status |
|---|---|---|
| SYS-01–04 | Reuse drive, pack and boards. Demonstrate module swaps, reversible service and a matched balance comparison. | Modeled. Bench open. |
| INT-01–02 | Mate an alternate middle sample to both neighbors at Z 38 and 142. Keys must locate before screws clamp. | CAD interfaces defined. Swap open. |
| FAB-01–05 | Check build volume and orientation, loose fasteners, printed fits, load paths and coupons in the intended material. | [Mesh checks](stl_files/manifest.json) complete. Print and load tests open. |
| FORM-01–02 | Inspect seams and edges. Compare envelope, print time, measured mass and service part count. | Concept selected. Measurements open. |
| DRV-01 | Insert, seat, hold and remove all four nuts with motors present. Check Ø8 × 12 tool and 12 offset. | CAD tool paths clear. Test actual wrench. |
| DRV-02–05 | Check 17 motor spacing, 5.5 engagement, screw lengths, coaxiality, full wheel rotation, encoder clearance and hub access. | Nominal only. |
| ELE-01–04 | Cycle keyed tray. Check board retention, IMU axes and pin relief, USB, radio link and supported bench access. | CAD sweeps clear. Arduino fixing and reset deferred. |
| PWR-01–04 | Restrain inert pack. Operate closed switch and USB. Check disconnects, slack, routing, strain relief and plug clearance. | Port sweep clear. Actual wiring open. |
| SVC-01–05 | Repeat battery exchange, tray removal, board replacement, drive service and closure three times each. Record tools, time and trapped wires. | Sampled CAD motion only. |
| TET-01–03 | Define load and proof conditions, inspect both suspension paths and demonstrate attachment and clearance with a supported dummy load. | No rating or proof test. |
| BAL-01–04 | Measure masses and centers from axle, separate rotating inertia and secure movable loads. Compare five releases per direction at matched settings with predefined recovery criteria. | No stability claim. Log V2 alone if V1 cannot run. |
| REL-01–02 | Rebuild, verify and reopen portable files. Deliver prints, assembly, drawings and bill of materials. | Prototype issue. Script-controlled solids. Native editable modules, measured masses and physical qualification remain open. |

Record results in the [bench log](prototypes/README.md). For balance tests hold surface, wheels, charge, calibration and timing constant. Record initial lean, acceptance band, settling time, catch, saturation and overshoot. Keep unsuccessful trials.
