# Rev E · Robot electronics for mechanical design

[KiCad wiring](exports/electrical_schematics.pdf) · [Holder study](../../mechanical/v2/analysis/BatteryStudy.FCStd) · [Power calculation](power_budget.py)

Use this baseline for packaging. Nothing was ordered, soldered, flashed or powered. The controller, sensor stack, drive modules and radio are existing hardware. Rev C USB tests establish signal routing only. Portable remote power and firmware work are deferred.

## Battery holder

Design to **77 along Y × 38 along Z × 20 along X mm**, excluding connectors and cables. This combines the [Gens ace](https://genstattu.com/gens-ace-2s-1000mah-45c-lipo-battery-pack-with-deans-plug/) tolerance maxima (77 × 38 × 15), [BatterySpace](https://www.batteryspace.com/polymerli-ionbattery74v1500mah111wh2aratewithpcb.aspx) nominal thickness (65 × 37 × 20) and [NHX](https://nitrohobbies.com/2s1000-25xt60/?setCurrencyId=1) nominal body (65 × 33 × 13). Obtain actual wrapped dimensions before release.

The [FreeCAD study script](../../mechanical/v2/scripts/battery_study.py) reads the released B2 Rev 13 assembly and writes only a separate study. It retains the hatch, front rail and four threading stations. The old 33 mm tall pack cannot represent the new limit. The study relieves the roof locally to Z 188, places the pack between Z 147.5 and 185.5 and adds end stops 78 mm apart. Use two 12 mm reusable straps through the existing **Y ±10** slots. On a centered 65 mm pack the outside strap edges are 16.5 mm inboard. The old ±30 positions overhang by 3.5 mm. Fit captured smooth end spacers for shorter bodies (nominally 6 mm per end for 65 mm, 2.5 mm for 72 mm). Keep leads clear of stops and straps. Check that straps snug down on thin packs without compressing the cells. Allow at least 118 mm around the largest rectangular body plus the actual strap routing and fastening overlap.

Reserve the negative Y end of the crown for an insulated optional [BatterySpace PCM-S2A5B](https://www.batteryspace.com/protection-circuit-module-pcm-for-7-4v-li-ion-18650-18500-battery-packs-5a-limit-with-balance-function.aspx). Rotate the 32.5 × 16.5 × 1.85 mm board into **40 Z × 24 X × 10 Y mm** at Y −52 to −42. This volume represents the board, insulation and mounting allowance. Route the main connector and balance harness separately toward +Y. Keep the 106 × 13 passage clear of both strap edges. Verify real plug sweeps, including the 45 mm Gens ace balance lead, strain relief, hatch motion, retained spacer design, printed clearances, roof strength and full assembly before fabrication. The six solids pass pairwise volume checks and the bare pack clears a straight +X withdrawal with straps and hatch removed. The study excludes fasteners, loose leads and strap motion. It does not replace the production rebuild.

Prefer factory protection. The placeholder is a 2S, 5 A continuous pack component with 14 ± 2 A overcurrent detection and a 2.40 ± 0.05 V cell trip. Its limits require cell supplier approval. An external board requires a pack integrator to provide individual cell access and protected current paths. Never assume a two-wire accessory or an additional board on an already protected pack. Keep any exposed unprotected run short and protected against damage. Require a documented per-cell monitor or pack telemetry for early warning and stop before hard cutoff. The two-wire BatterySpace model does not establish that capability. No pack is released for purchase until current limits, cell access, thresholds and charging method are confirmed.

## Programming access and power

The [FRDM guide, tables 1–2 and USB host section](https://www.mouser.com/catalog/specsheets/NXP_01112019_FRDM-K64F.pdf) identifies two USB inputs. Connect U1 by a soldered pair to the **J22 VBUS net** and board ground. Keep J22 empty and physically blocked. This port will be live whenever U1 is on. Leave J21 host jumper open, ID floating and data pins unconnected. Keep **J26 SDAUSB** accessible with the cover installed. Provide strain relief on the board side, an insulated service loop and clearance for the external programming cable. Preserve external +Y access to SW1 and the existing keeper service path.

**U2 board termination**  With all power removed, identify the K64 USB side of the unshunted J21 footprint by continuity to J22 VBUS. Use that pad only if confirmed on the actual E3 board. The other side is not a permitted tie point. The [E4 schematic, sheet 3](https://web.eece.maine.edu/~zhu/book/FRDM-K64F/FRDM-K64F-SCH-E4.pdf#page=3) is a cross-check only. The E3 pad number is unverified. Use a confirmed ground pad such as the board-side ground header joint. Avoid relying on shield metal. Never bridge J21 or connect U1 to J26, J9-5, D+, D− or ID. Verify no shorts and inspect insulation before applying current-limited power. Retain the input diode path. The KiCad symbol names the electrical endpoints and does not assign physical pad numbers.

J3-16 VIN accepts 5–9 V. The 5 V regulator can fall below this range and raw VM leaves only 0.6 V above full pack voltage before the VIN ceiling. Raw VM would also increase linear regulator heating. J3-10 / orange J9-5 is a USB rail. Leave it unconnected. Do not inject power into J9-4, J9-5 or bypass the on-board regulator. Confirm connector labels, jumper state and diode isolation on the actual E3 assembly before wiring.

- **Run** with J26 unplugged. U1 feeds the K64 USB input net, both encoders and the robot HC-05. J9-4 continues to feed the standalone shield logic at 3.3 V. Keep the shield VIN jumper removed. Return motor and logic currents separately to the distribution point.
- **Flash** only after the isolation checks below. Turn SW1 off, confirm VM and U1 output have discharged, then connect the Mac at J26. The soldered leads stay attached. Disconnect the Mac before switching on. The radio and encoders should be off. Leave PTC17 and radio RXD unwired to avoid driving the unpowered radio. Retain TXD to PTC16 for commands. Check pull-ups and unintended signal current in both directions.
- **Historical USB probe** used J9-5 for peripherals with delayed encoder power. Keep that bench harness separate from U1. Never bridge the supplies. Do not use the RAM probe for propulsion.

## Simultaneous worst-case design load

These are explicit allocations at the 5 V input, with all consumers active together. Whole-board maximum currents are unverified. Include linear-regulator loads at their full current. Exclude external USB host loads, added shields, servos and the handheld.

| Load | mA | Basis |
|---|---:|---|
| K64F development board | 300 | Board allowance including MCU, Ethernet circuitry, LEDs and regulator overhead |
| AGM01 | 20 | Both sensors and board overhead |
| Adafruit logic | 30 | Controller, indicators and pull-ups. Motor power counted separately |
| Robot HC-05 | 75 | Carrier and pairing allowance |
| Two encoders | 50 | 25 each, above the [10 mA Hall maximum](https://www.pololu.com/product/3264) |
| Allocated | 475 | Add 125 mA reserve |
| **Design limit** | **600** | 26% above allocations |

Use the [BatterySpace pack](https://www.batteryspace.com/polymerli-ionbattery74v1500mah111wh2aratewithpcb.aspx) as a calculation case only. Its published endpoints are 5.5 and 8.4 V. The lower endpoint is a cutoff stress case, never an operating target. Listings conflict on 2 versus 3 A and 1500 versus 1700 mAh. Even the higher current figure falls short of the reversal screen.

[Pololu #2123](https://www.pololu.com/product/2123) accepts 2.7–11.8 V and typically delivers up to 1 A above 5 V input. Screen at 5.25 V high output and 80% efficiency. At 600 mA that gives 3.15 W out, 3.94 W in and 0.79 W module loss. At nominal 5 V output the load is 3 W. The stack's 350 mA linear path could dissipate another roughly 0.68 W across the input path and regulator at 5.25 V. Verify both temperatures inside the cover. Check low output, cable loss and motor sag under load. The typical 400 mA spare capacity is not guaranteed.

Run `python3 power_budget.py` for 0.1 V steps. Assume pack voltage at VM, both motors at full duty and [1.1 A at 12 V](https://www.pololu.com/product/3264/specs) scaled linearly. For an abrupt reversal from speed, use opposing back EMF equal to VM as a stress screen. This doubles each modeled motor current. It is neither a measured peak nor a safe continuous load.

| VM | U1 input | One motor at zero speed | Both + U1 | Both reversing + U1 |
|---:|---:|---:|---:|---:|
| 5.5 V | 0.716 A | 0.504 A | 1.724 A | 2.733 A |
| 7.4 V | 0.532 A | 0.678 A | 1.889 A | 3.245 A |
| 8.4 V | 0.469 A | 0.770 A | 2.009 A | 3.549 A |

At full charge the reversal screen reaches 1.54 A per channel, above the [shield's 1.2 A continuous rating](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors). Qualify pulse duration, repetition and heating. Do not deliberately stall the motors. Use a 5 A capable pack and protection path as a sourcing target pending pulse data.

## F1 and SW1

The original Rev C record lists a trial fuse without a derivation. The following is a fresh sizing check. Using [Littelfuse's 75% loading guideline](https://www.littelfuse.com/assetdocs/fuseology-selection-guide?assetguid=e0a12d55-c89a-4e06-94e0-9fe3281f889f) at 25 °C, 2.009 / 0.75 = 2.68 A. A 3 A fuse allows 2.25 A on that basis. Even combining the low-voltage U1 maximum and high-voltage motor maximum gives 2.256 A, essentially the entire allowance. Check temperature derating and wiring losses before release.

The [251 series data](https://www.littelfuse.com/assetdocs/fuse-251-datasheet?assetguid=f47a0bb7-8ede-4679-9646-7114c3787688) give 300 A interruption at 125 VDC, nominal melting I²t 1.19 A²s and opening within one second at 6 A for this part. A 3.55 A pulse has no such one-second guarantee. Compare measured inrush and repeated reversals to the curve and pulse endurance, and prospective fault current to interruption capacity. A current-limited PCM may trip first. F1 protects the harness and cannot enforce motor, cell or switch limits.

Keep the [existing rocker](https://www.amazon.com/dp/B01N2U8PK0) for geometry only. Its 6 A / 250 VAC and 10 A / 125 VAC markings cannot establish the [comparison switch's](https://www.amazon.com/dp/B07S2QJKTX) claimed 20 A / 12 VDC rating. The Amazon specifications were not independently retrievable. At twice the current identical contact resistance produces four times the heating. DC interruption and capacitive inrush also affect contact life and welding risk. See [Omron, pages 5–6](https://omronfs.omron.com/en_US/ecb/products/pdf/precautions_basic_switch.pdf). A load test alone cannot establish an undocumented interrupt rating. Obtain a traceable rating or substitute a DC-rated rocker before energizing VM.

## Procurement and harness schedule

Quantities are per robot. All new parts are unpurchased. Final lengths and mounting hardware depend on the [removable cover trial](../../mechanical/v2/components/ServiceBay/README.md#cover-disconnect-allocation). The trial splits existing nets across proposed detachable harnesses. Connector part numbers and contact assignments are pending verification.

| Ref | Qty | Selection | Release condition |
|---|---:|---|---|
| U2–U5, M1–M2 | 1 each | Retain K64F, AGM01, HC-05, Adafruit v2.3 and two Pololu #3264 | Measure mounts and verify powered behavior |
| BT1 | 1 | Standard 2S within holder limit, prefer integrated protection | Confirm current, monitor and charger before order |
| PCM | 0 or 1 | PCM-S2A5B, packaging reference only | Only with approved pack integration |
| Retention | 2 | 12 mm reusable low-profile straps, trial length 180 mm | Verify overlap, insulation, spacers and lead exits |
| J1 | 1 pair | XT60, recessed contacts on battery side | Match pack or revise mating hardware, confirm polarity |
| F1 | 1 + spare | Littelfuse 0251003.MXL, 3 A axial | Close to robot inlet on positive, insulated and supported |
| SW1 | 1 | Existing rocker envelope, seek documented ≥12 VDC, ≥5 A load switching plus inrush capability | Verify load class, cutout, keeper, terminal clearance and rating |
| U1 | 1 | Pololu S7V8F5 #2123 | Short VM branch, check voltage excursions and thermal margin |
| K64F solder leads | 1 pair | Flexible insulated red and black wire from U1, no plug | Verify VBUS, ground, current capacity, retention and J26 clearance |
| C1 | 1 | Panasonic EEU-FR1C471, 470 µF 16 V | Positive at U5 VM, negative at local ground |
| U1 input capacitor | 0 or 1 | Trial 33 µF 16 V local reservoir | Decide after routing and spike checks, fit locally if required |
| Cover breaks | 2 mated pairs | Distinct keyed 6-way drive and 4-way logic | Confirm current, contact map, 32 mm service access and bend radius |
| Harness | 1 set | Trial 18 AWG stranded copper trunk and U5 feed, 22 AWG U1 branch and 5 V distribution, existing motor leads, 26 AWG signal jumpers | Verify weakest lead, insulation, contacts, bend radius and fault clearing, including soldered taps |

Use insulated splices and strain relief, with separate twisted motor pairs. Avoid loose jumpers on power paths. Verify shield terminal capacity before fitting C1. Keep unfused wire short and physically protected. Finalize mating details after the pack and switch are known.

## Physical validation remaining

1. Inspect E3 board jumpers and connector identities with power removed. Verify isolation in both directions with current-limited sources before attaching a computer. Check J26 VBUS with U1 active, then J22 and U1 output with J26 alone, including off-state leakage and signal backfeed. If either source energizes the other, stop and revise isolation.
2. With motor leads insulated and disconnected, check flash boot, rail voltages, 5 V and 3.3 V current, temperatures, startup and shutdown sequencing, GPIO levels, repeated resets, retained PWM and safe restart. Verify external flashing with the cover on and VM off. Confirm that no encoder drives an unpowered controller.
3. On a restrained current-limited fixture qualify the external cutoff, one motor then both, braking energy handling, reversal peaks, C1 and U1 transients, switch and harness temperatures, bus errors and false encoder transitions. Revisit F1, U1 and driver limits with traces.
4. Confirm actual battery documentation, cell monitoring, early stop, independent protection, charging compatibility, fit and restraint before battery operation. Check sag and recovery later. Keep the old 3S and failed remote cell disconnected.
