# B2 Rev 12 • Slicer guide

Import the numbered STLs as separate objects in **millimeters at 100% scale**. Print one of each for one chassis. Each part has its own bed origin, so use auto-arrange when importing several. Leave space for skirts, brims and supports. The files represent the selected prototype geometry.

| File | Bed footprint × height (mm) | Starting orientation |
|---|---|---|
| 01_MotorTub.stl | 48 × 136 × 67 | Floor down, saddles up |
| 02_LeftMotorPlate.stl | 44 × 37 × 2.5 | Flat, robot +Y side |
| 03_RightMotorPlate.stl | 44 × 37 × 2.5 | Flat, robot −Y side |
| 04_MiddleFrame.stl | 118 × 136 × 34 | Rear wall down |
| 05_MiddleCover.stl | 104 × 136 × 17 | Exterior down, ribs up |
| 06_ElectronicsTray.stl | 84.5 × 105 × 4.35 | Rear face down |
| 07_RockerKeeper.stl | 17.6 × 42.8 × 2 | Chamfer up |
| 08_BluetoothBridge.stl | 24.6 × 32.2 × 5.2 | Flat front down |
| 09_BatteryCrown.stl | 58 × 136 × 48 | Rear wall down, hatch opening up |
| 10_BatteryHatch.stl | 43 × 136 × 14 | Exterior down |

**Optional** — optional/IMU_InsulatingRing_x2.stl contains one 4 OD × 2.7 ID × 1 ring. Use two if printing these instead of fitting purchased insulating washers. Verify bore size, flat seating and insulation before installing. The radial wall is only 0.65 mm.

## Matching crown and hatch

Use the updated **09_BatteryCrown** and **10_BatteryHatch** together. Both contribute to the 106 × 13 mm cable opening with R2.5 corners, previously 36 × 13 mm. The middle frame and cover already provide clearance. No other part needs reprinting for this change. Inspect the long opening in layer preview for unsupported spans, especially with the rear of the crown on the bed. Compare a floor-down slice before choosing supports.

## Before printing

- Preview each slice. Check the motor header openings, frame recesses, panel pockets, suspension bars and battery strap passages. Keep supports removable. The crown is rear down to reduce bridging across the full cavity. Inspect its projecting hatch edges and compare floor-down if needed.
- The motor saddles are integral to the tub. The middle cover includes the flush decorative field as one solid. Color assignments do not carry into STL.
- Supply compliant liners, foam supports, strap, screws, nuts, washers and electronics separately. Allow for printer tolerances. No fit compensation or slicer settings are baked into these files.
- Test the rocker and radio against their local coupons before committing to the entire frame and tray. Confirm the actual motor fit and encoder plug path. Suspension strength has not been qualified.

## Export checks

The source is B2_Service.FCStd. Each exported STL was reopened in FreeCAD and checked for one connected closed solid, positive volume, non-manifold geometry, self-intersections, bed height and dimensional agreement. See manifest.json for source objects, quantities, bounding sizes and volume differences. The starting orientations have not been test-printed.
