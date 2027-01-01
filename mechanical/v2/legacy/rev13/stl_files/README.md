> **Archived B2 Rev 13.** Use the [A1-E print set](../../../baseline/README.md) for the current robot.

# B2 Rev 13 slicer guide

Import each mesh separately in **mm at 100%**. Arrange one of each numbered part. Origins are independent. Orientations are untested. Check bed size, supports and layer preview before printing.

| File | Bed footprint × height (mm) | Starting orientation |
|---|---|---|
| 01_MotorTub.stl | 48 × 136 × 67 | Floor down, saddles up |
| 02_LeftMotorPlate.stl | 44 × 37 × 2.5 | Flat, robot +Y side |
| 03_RightMotorPlate.stl | 44 × 37 × 2.5 | Flat, robot −Y side |
| 04_MiddleFrame.stl | 118 × 136 × 34 | Rear wall down |
| 05_MiddleCover.stl | 103.4 × 136 × 17 | Exterior down, ribs up |
| 06_ElectronicsTray.stl | 84.5 × 105 × 4.35 | Rear face down |
| 07_RockerKeeper.stl | 17.6 × 42.8 × 2 | Chamfer up |
| 08_BluetoothBridge.stl | 24.6 × 32.2 × 5.2 | Flat front down |
| 09_BatteryCrown.stl | 58 × 136 × 48 | Rear wall down, hatch opening up |
| 10_BatteryHatch.stl | 39.4 × 136 × 14 | Exterior down |
| 11_MotorRetainer.stl | 41.2 × 58 × 15.7 | Feet down |

The optional ring file contains one Ø4 × Ø2.7 × 1 ring. Print two or use insulating washers. Verify the 0.65 wall, seating and insulation.

**Print 09 and 10 as a pair.** Crown 09 now surrounds the whole 106 × 13 cable passage. Hatch 10 closes above its rail. Compare crown rear-down and floor-down for bridging across the long rail.

Print the switch and radio samples first. Check encoder openings, panel pockets, suspension bars and strap slots. Verify that supports can be removed. Check the retainer arches and the side nut slots for sag. The tub includes the saddles and gussets and the cover includes the flush field. Provide two straps, fasteners and electronics separately.

See manifest.json for quantities, dimensions and volume checks. The meshes have no printer compensation. Physical fits and suspension strength remain open.
