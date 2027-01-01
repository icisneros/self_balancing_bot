# Direct rear mounting · Rev 13 packaging trial

[FreeCAD study](FRDM_Rear.FCStd) · [Measured CAD gaps](FRDM_rear_checks.json) · [Source](../scripts/frdm_rear.py) · [Board dimensions and assumptions](FRDM.md)

![Rear-mounted stack](FRDM_Rear.png)

**Historical plug trial.** See the [direct chassis study](NoCarrier.md) for the soldered Rev E configuration.

This candidate supersedes the removable-tray trial for layout planning. The released chassis, physical boards and original stack model remain unchanged. In the study hide Cover and toggle FlashSweep for the service opening. The removable electronics tray is replaced by a direct mount and a provisional 22 × 39 mm radio plate. Install the radio after the controller. Remove the radio plate first to service the controller.

## How close to the wall?

Measured along the USB insertion direction in the study, all distances in mm. The −Y wall runs from −55 inside to −68 outside. The board underside datum is (−14, 29.05, 128), with the same orientation as the [previous fit](FRDM.md).

| Feature | Installed Y | Consequence |
|---|---:|---|
| PCB edge | −53.50 | 1.50 inside the wall |
| J26 and J22 mouths | −55.45 | 12.55 behind the exterior |
| RJ45 and assumed 10 mm J22 plug end | −65.45 | 1.05 to blind pocket end at −66.50 |
| Outside of wall | −68.00 | Nominal 1.50 skin over the pockets |

With 1 mm assembly clearance and an unrelieved wall, the jack alone needs 94.5 − 82.55 + 1 = 12.95 mm from PCB edge to inner wall. With the blind pockets, the theoretical minimum becomes 1.45 mm using the same clearance. Using 1.50 leaves little tolerance. For margin, shifting the board 1 mm inward gives a 2.50 edge gap and 13.55 recess, subject to checking the radio and mounting holes again. This is a nominal CAD comparison, not a manufacturing tolerance.

J22 stays on the internal regulated power branch. Its overmold allowance is 10 projection × 11 width × 6 thickness with the lead exiting downward. The model includes the first 12 mm of cable and a return channel. Verify the turn radius, insulated wire routing, strain relief and plug retention. A plug extending more than about 10 mm needs more room. A soldered lead does not move the RJ45 limit. Avoid changes to the K64F pending real fit and isolation checks. J26 stays dedicated to OpenSDA. The [Rev E power modes](../../../electronics/v2/rev_e.md#programming-access-and-power) supersede this plug arrangement.

The J26 opening is 11 along X × 15 along Z, centered at X −10.85, Z 116.70. The 8 × 12 straight overmold sweep leaves 1.5 clearance per side and passes above the wheel. The overmold must enter the opening to seat the cable. Check the actual Mac cable for flares, grip and extraction. The sweep excludes the mating tongue. Verify the wall between the port, RJ45 recess and rear corner before printing.

## Support and service

Four 5 mm spacers, Ø5.5 with Ø2.9 bores, provide about 3 mm under 2 mm solder projections. Their centers come from the estimated K64F mounting pattern. After removing the feet, measure the actual exposed mounting holes and check electrical keepouts and screw access under the orange board. The model assumes a detachable rear screw arrangement with spacers traveling with the stack. Fastener heads, threads and tool access remain open.

The trial uses ten 3.5 mm high side-exit allowances, including a spare ground position. The minimum gap to the original closed cover is 2.185 mm. Test actual male adapters with their mating jumper housings. The adapter envelopes exclude the flexible wire runs.

The script checks all trial parts pairwise, checks the new components against retained structures, and samples 46 installation positions. With cover and radio removed, approach from +X shifted 12 toward +Y. Slide toward −Y with 0.5 of rear clearance to insert the jack and J22 into the recesses, then seat the spacers. This is a sampled motion check against the frame, rocker and crown. The power lead must be managed during assembly. The standalone motor shield, regulator, remaining cables, radio fasteners, antenna clearance, switch terminal insulation and structural validation still need work. No fabrication files were released.

Rebuild after the earlier FRDM stack and fit files exist. From mechanical/v2 run the following with FreeCAD Python.

~~~sh
F=/Applications/FreeCAD.app/Contents/Resources
export PYTHONPATH="$F/lib"
"$F/bin/python" scripts/frdm_rear.py
"$F/bin/python" scripts/frdm_rear_view.py
~~~
