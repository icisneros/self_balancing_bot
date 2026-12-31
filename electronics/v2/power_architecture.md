# V2 propulsion and logic power

Evaluate a standard 2S LiPo with the existing Adafruit V2.3 shield and both Pololu motors first. Use the [battery shortlist](battery_options.md) for sourcing. Low-voltage recovery torque and speed are still unverified. Keep the old Turnigy disconnected. See the [inventory](inventory.md).

[Adafruit](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors) specifies 5–12 V and 1.2 A per motor. At [4.2 V per cell](https://learn.adafruit.com/adabox001/lithium-polymer-battery), 2S reaches 8.4 V and 3S reaches 12.6 V. Exclude direct 3S on this shield. [Pololu 3264](https://www.pololu.com/product/3264/specs) lists 1.1 A extrapolated stall current at 12 V. Linear scaling estimates 0.77 A at 8.4 V. Reversal current and driver heating still need measurement. Avoid deliberate stalls.

## Rev C layout

- Place a fuse close to pack positive and use a DC-rated master disconnect and per-cell low-voltage protection. Size protection after measuring currents and checking wire and connector ratings.
- Use the path BT1 → J1 → F1 → SW1 → VM. Branch to shield U5 and regulator U1 in parallel. F1 is on the robot side immediately after the XT60 so the bought pack remains intact. Protect the unfused length. Keep VIN jumper off. Check braking transients and local decoupling before reversal tests.
- Feed logic through a separate regulated 5 V branch with sufficient input headroom at low pack voltage. Verify K64F input routing and prevent USB backfeed before connecting external logic power. Keep I²C at 3.3 V. Share ground with separate motor and logic return paths to the distribution point.
- If recovery is inadequate at 2S or the shield cannot be reliably disabled, revisit driver selection. Require full-charge and transient margin for any 3S design.

## Compact implementation candidates

No custom board. Reserve jumpers for low-current signals and restrained logic leads. Use insulated, strain-relieved wire and appropriately rated connectors for the pack, switch, distribution and motor paths. Size these for fault protection and load. Do not route traction current through a breadboard or signal jumpers.

| Ref | Candidate and body size in mm | Decision |
|---|---|---|
| BT1 | Factory-protected 2S assembly. [BatterySpace PCM-S2A5B](https://www.batteryspace.com/protection-circuit-module-pcm-for-7-4v-li-ion-18650-18500-battery-packs-5a-limit-with-balance-function.aspx) is one pack-integrator option, 32.5 × 16.5 × 1.85 | Includes balancing, per-cell limits, short and overcurrent protection. 5 A continuous, 14 ± 2 A overcurrent detection, 2.40 ± 0.05 V per-cell low trip. Require pack-maker approval for those limits. Choose integrated protection to avoid a loose board. |
| F1 | [Littelfuse 0251003.MXL](https://www.digikey.com/en/products/detail/littelfuse-inc/0251003-MXL/700737), Ø2.8 × 7.11 | Axial 3 A fast fuse for a soldered harness, 125 V DC, 300 A DC interrupt at rated voltage. Trial size only. Check prospective short current, wire ampacity, inrush and reversal pulses. Insulate joints and support the body. No custom PCB or holder needed. |
| U1 | [Pololu S7V8F5 #2123](https://www.pololu.com/product/2123), 11 × 17 × 3, $9.95 | Fixed 5 V from 2.7–11.8 V, typically up to 1 A above 5 V input. Validate total logic draw, cable drop, startup and temperature. Keep input leads short. Pololu recommends at least 33 µF, 16 V locally for long or inductive leads. C1 is on a different branch. |
| C1 | [Panasonic EEU-FR1C471](https://media.digikey.com/pdf/Data%20Sheets/Panasonic%20Electronic%20Components/Electrolytic_Cap_Cat_Rev2013.pdf#page=112), Ø8 × 11.5 | Trial 470 µF 16 V across U5 VM and GND, positive to VM. Keep leads short. Twist each winding pair separately. Check inrush, ripple and regenerative peaks including cutoff under load. |

### Power sources

Page 36 of the original notes places the [S18V20AHV](https://www.pololu.com/product/2573) before the motor shield. Its 9–30 V output cannot supply 5 V. Leave it out of both branches. The 2S motor path uses no boost.

The [FRDM-K64F user guide, section on power](https://www.mouser.com/catalog/specsheets/NXP_01112019_FRDM-K64F.pdf#page=5) describes diode-isolated VIN (J3-16, 5–9 V) and USB sources for the onboard 3.3 V regulator. J3-10 (orange J9-5) is P5V_USB. VIN alone does not guarantee regulated 5 V there. The owner's photo indicates E3. The [available D1 drawing, sheet 4](https://dl.btc.pl/kamami_wa/frdm_k64f_sch.pdf#page=4) is supporting context only. Verify E3 assembly and unloaded voltages before deployment.

Use the Mac cable at SDAUSB for bench debug. For standalone use replace it with a short U1-powered micro-B plug, only VBUS and GND. Leave the second USB socket empty. Do not combine supplies, feed J9-5 externally or use raw 2S on USB. Verify power-only boot, header current budget and 5 V rail at J9-5. Standalone firmware must boot from flash. Never assume the temporary RAM probe persists. Confirm no motor current through USB ground.

### Shutdown and battery monitoring

Prefer a factory-protected pack. Confirm actual cutoff specifications. Its low trip can be below the allowable minimum of an individual pack. Do not use it as the normal stop threshold. Require an earlier warning and stop based on the selected cell data, with per-cell visibility where available. Monitoring and firmware thresholds are open. The PCM requires individual cell access and professional pack integration. Never add it across just the XT60 or duplicate an existing PCM.

The owner removed the external pulse receiver and MOSFET in Rev C. No independent automatic disconnect exists. Use the internal K64F watchdog, refreshed only after a complete healthy loop. Bound I²C waits and command lifetimes. Start disarmed, set and verify FULL OFF before enabling drive, expire stale remote commands to neutral and request motor off on stale IMU data, excessive tilt or control faults. Require deliberate re-arm. The diagnostic probe disables the watchdog and is unsuitable for propulsion.

The [PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) generates PWM independently. A wedged bus may prevent OFF writes. Resetting the K64F alone may leave PWM active. SW1 must stay accessible and rated to interrupt motor current. During Mac debug the logic can stay alive when VM is off. Clear old commands before restoring VM. Test recovery and residual energy on a secured fixture before free running.

### Rev 13 packaging

The [mechanical model](../../mechanical/v2/README.md) has a 105 × 82 tray base, a 105 × 84.5 overall tray projection and a 77 × 33 × 20 pack reference. The 106 × 13 crown passage has strap interference at the edges. These are model dimensions, not available clearances. Keep the rocker, separate hatch, tray withdrawal path and radio antenna clearance. Reserve roughly 187 mm² for U1 alone before mounting and wire clearance. Put F1 inline near J1, U1 near the switched split and C1 near the shield. Measure the FRDM stack, shield screw access, USB plug projection and restrained harness before changing the tray. No fit claim or CAD changes.

## Offline screening

Run `python3 simulator/voltage_sweep.py > electronics/v2/voltage_sweep.csv` from the repository root with simulator dependencies installed. [Raw results](voltage_sweep.csv) use the existing Arduino sketch and simulator geometry. Each entry counts trials without a fall and with absolute final tilt below 1° at 20 s. Initial tilt was 3° or 7° with a +15 or +30°/s angular velocity change at 2 s if still upright.

| Modeled voltage | Reference PID | Fixed 2S PID | Voltage-scaled PID |
|---|---|---|---|
| 6.0 V | 0/4 | 2/4 | 4/4 |
| 6.6 V | 0/4 | 4/4 | 4/4 |
| 7.4 V | 0/4 | 4/4 | 4/4 |
| 8.4 V | 0/4 | 4/4 | 4/4 |
| 10, 11.1 and 12 V, each | 4/4 | 4/4 | 4/4 |

Reference gains are 25, 80, 0.3 with a primed PID, 10 ms sampling and zero minimum PWM. Fixed 2S multiplies all gains by 12/7.4. Scaled uses 12/V separately for each run. These deterministic trials assume constant effective voltage and linear scaling of motor characteristics. They omit pack sag, driver losses, heating and traction limits. V2 mass distribution, timing, steering and position control remain unverified. The voltage points are simulation inputs only. They do not define battery discharge limits.

## Bench sequence

1. USB only, motor power and windings disconnected. Rev A passed with dividers. Before direct wiring, check digital input limits, reset and boot pin modes, and actual unloaded highs. Hand-turn marked wheels independently and check counts, direction, invalid transitions and idle edges. Test command timeout and fault handling with outputs disabled.
2. Borrow a current-limited bench supply. Secure the chassis with wheels clear, verify physical cutoff and default-off behavior, then measure one motor at a time before testing both. Record current, speed, rail voltage, temperature and bus errors. Check supply handling of returned energy before braking.
3. Measure retained PWM on controller reset, firmware stall and bus faults with windings disconnected. Verify SW1 removes VM. Test restrained recovery across the expected loaded voltage range before selecting a pack.
