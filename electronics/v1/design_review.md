# V1 electrical review

**As built.** The [KiCad project](self_balancing_bot_v1.kicad_pro) reflects the surviving hardware. The owner and the March 11 commit confirm direct battery operation. The higher-voltage experiment belongs to February. See the [source map](README.md) for log and workbook references.

## V1 implementation checklist

Keep these IDs when updating items out of order. Ten items are settled. Item 6 remains open for historical attribution. The evidence supports starting V2 electrical design now. Item 11 is deferred outside the robot redesign. The owner and `battery_connector.jpeg` also confirm the XT60 discharge connector.

- [x] **1. External regulator.** No boost-buck converter on the last run (`fc81b88`). Page 37 records 14.26 V and `4a53189` confirms that the supply was raised during earlier tests.
- [x] **2. RedBoard power.** The post-switch battery feeds the motor shield power input. Wires from those terminals go to the former barrel jack pads. The jack was desoldered.
- [x] **3. Motor direction.** The owner confirmed that commanding `FORWARD` on M1 and M2 drives both wheels in the same chassis-relative direction. IMG_3197 shows black/red on both channels with center GND unused.
- [x] **4. Encoder wiring.** Owner traced both encoders and the shared HC-05 supply. See the [as-built harness](README.md#encoder-and-radio-harness). The last balance sketch did not use encoder feedback. No new pulse-count test was performed.
- [x] **5. IMU supply.** Owner traced GY-521 VCC to the 3.3 V header on the Adafruit shield (U5), shared with the RedBoard (U2). This matches page 32 and the 3.3 V pin between RESET and 5 V in `Datasheets/Redboardv1.pdf`.
- [ ] **6. Freeze.** **Historical trigger open, bench series complete.** The [checked FIFO trial](../../Development/V1FreezeProbe/README.md#checked-fifo-trial--december-29-2026-pst) reproduced a zero-byte USER_CTRL read. Guarded firmware continued delivering packets. The retry logged timeouts at both IMU and shield addresses. Retain the hardware for isolated qualification. No single component has been shown defective. The [resident reset replay](../../Development/V1FreezeProbe/README.md#resident-fifo-reset-replay) confirms an unchecked read can lead to a write disabling the IMU's motion processor and FIFO. The initiating event in 0D remains unknown. The March outcome is unknown. The resident sketch stopped printing after `Joining I2C bus...` on run 0 and run 0C attempt 3. The other two starts reached telemetry despite empty and partial FIFO events. Run 0D reproduced a distinct mid-run loss of angle updates at +387.697 s while serial telemetry continued for another 512 s. The board was untouched at the transition. The 5 V rail read 4.40 V in both states. SDA and SCL fluctuated early and both read 3.54 V afterward. D2 at 0.0 V afterward cannot rule out short pulses. Run A sustained 90,104 D2 edges and 90,104 complete packets over 15 minutes with zero fallback packets, runtime FIFO resets or bus errors. The probe omits shield traffic and angle processing. E1 initialized the shield, restored 400 kHz and delivered 90,106 packets in 15 minutes with no freeze. E2 added alternating zero-output writes at 400 kHz. Persistent nonmultiple FIFO counts began near +167 s. At +475 s an IMU address NACK during FIFO access triggered one FIFO reset attempt. Reads continued for the 60 s follow-up with no shield write errors. FAULT lit while HEART, IRQ and DATA stayed active. The unchanged 900 s E2-R1 repeat reproduced sustained FIFO remainders from +509 s with no reported bus error, reset or freeze. Enhanced E2 recorded 2,260 near-unit quaternions and zero FIFO remainders before telemetry stopped at +22.56 s. The Mac logged an FT231X USB transaction error 11 ms later. HEART blinked with IRQ, DATA and FAULT on at inspection. The latch reason is unknown. E2.1 at 400 kHz found implausible quaternion norms in 6,086 of 6,108 reads from nonmultiple FIFO counts and zero of 7,711 from exact multiples. The first failure was at 58 bytes. Interrupts and reads continued without reported bus errors. E2.2 buffered the periodic reports at the same 400 kHz. All 90,117 norm checks passed in 15 minutes, with no irregular FIFO counts. The longest read gap fell from 31 to 15 ms. Reversal reproduced invalid norms after 26 s with blocking output and another clean 15 minutes buffered. Two identity reads timed out during 400 kHz startup. After power cycling, buffered 100 kHz runtime passed 83,202 norm checks over 13 min 51 s before owner stop. Startup failure and the original freeze remain unresolved. The exact cause and equivalence to the 2018 symptom are unresolved. [Bench protocol and results](../../Development/V1FreezeProbe/README.md) track present-day reproduction separately.
- [x] **7. Last-run sketch.** Owner identified `fc81b882c3679e66e768e045501e43e15bc1335f` (March 11, 2018). The exact installed library versions and custom pitch header remain unavailable for reproducing the build.
- [x] **8. Noise suppression.** The owner added no suppression capacitors to either M1 or M2. Factory filtering was not verified.
- [x] **9. Battery protection.** The owner confirmed that the V1 robot had no battery protection mechanisms installed. There was no fuse, low-voltage cutoff, voltage alarm or pack monitoring.
- [x] **10. Robot Bluetooth.** No remote commands were received or processed by the last balance sketch. The separate handheld transmitter and receiver demo do not establish radio control during balancing.
- [ ] **11. Remote supply.** **Deferred.** The handheld HC-05 supply is outside the robot redesign.
- [x] **12. AD0 pull-down.** The owner measured approximately 4.7 kΩ between AD0 and GND. This agrees with the 472 marking on R6 beside AD0 in IMG_3196 and supports an onboard pull-down. No external strap is fitted. The expected I²C address is `0x68`.

## Recommendation for V2

Proceed with both firmware and electrical changes. Keep the V1 reconstruction intact. No individual component has been diagnosed as defective. A lost sensor event can leave drive applied indefinitely in either controller revision. This alone rules out using either unchanged. USB-only failures show that motor current is unnecessary for some symptoms. The motor supply and protection issues below independently justify redesign.

- Give both bridges a default-off enable path that expires without fresh, valid control updates, independent of sensor I²C and main-loop progress. Prefer direct PWM and direction outputs. Require deliberate rearming after a fault.
- Check every transaction and length, including register updates. Bound startup, poll independently of D2, validate samples and their age, and buffer telemetry. Avoid routine FIFO resets. Verify recovery before permitting drive.
- Use protected battery distribution, a regulated logic supply, verified sensor voltage levels and pull-ups, and a driver sized for full charge, reversal, thermal load and transients. Keep motor current out of sensor returns.
- Before powered trials, verify at the driver pins that missing interrupts, invalid samples, stalled bus, MCU reset and a hung control loop disable both outputs within a documented limit derived from the robot's dynamics. Check warm and cold starts separately. Validate supply behavior and motor noise in a secured, current-limited setup before free balancing.

## Debugging history and last-run firmware

The [March 11 sketch](https://github.com/icisneros/self_balancing_bot/blob/fc81b882c3679e66e768e045501e43e15bc1335f/DCMotor_and_IMU/DCMotor_and_IMU.ino) is the reference for V1. Inspect it locally with `git show fc81b88:DCMotor_and_IMU/DCMotor_and_IMU.ino`. The [working sketch](../../DCMotor_and_IMU/DCMotor_and_IMU.ino) includes the later changes from `d0a8ff2`, untested on the robot.

| Date | Commit evidence | What it establishes |
|---|---|---|
| Nov 18–19, 2017 | `b8fbbc1`, `af809b9` | Standalone encoder work reported successful. |
| Nov 26 | `e4c9c31`, `4f2d9ec`, `c4a1bac`, `b5072eb` | After motor/IMU integration, startup stalled at initialization or waiting for the first interrupt. Probing 0x68 before initialization reportedly helped. |
| Dec 10–31 | `a170a42`, `f72651c` | Handheld transmission tested separately. A custom MotionApps yaw/pitch/roll remap was reported. The two example headers were removed in that commit. The modified implementation is missing. |
| Jan 4–6, 2018 | Log pp. 33–35, `f043fea`, `95e6636` | Freeze reproduced without motor power. The January rewrite removed two unbounded waits, changed D2 from rising to falling, alternated motor updates and changed FIFO handling. The author credited I²C write timing. Multiple changes prevent isolating the fix. |
| Feb 17 | `a07bbe0`, `4a53189`, `cf2b86e`, log pp. 36–37 | Higher voltage coincided with renewed hangs. Resetting the FIFO after successful decoding reduced reported corruption but freezes persisted. Neither supply sag nor bus interference was measured. |
| Mar 11 | `fc81b88` | Direct battery. Setpoint 88° → 88.5°, Kp 36 → 40, Kd 0 → 0.7, Ki 0, minimum PWM 40 → 25. The commit records tuning without claiming a permanent fix. |

### Encoder wiring versus software

The [standalone encoder test](https://github.com/icisneros/self_balancing_bot/blob/fc81b882c3679e66e768e045501e43e15bc1335f/Development/DCMotor_and_Encodertest/DCMotor_and_Encodertest.ino#L253-L337) counts changes on D5 with D4 as `wheel_1`, and D8 with D9 as `wheel_2`. The physical trace confirms page 32. The test variable `wheel_1` counts M2 and `wheel_2` counts M1. This naming mismatch is confined to the test sketch. If reusing it, verify count direction and channel identity one wheel at a time. The March balance sketch uses only pitch for feedback.

### Command replay

A temporary desktop test compiled each sketch against the [simulator adapters](../../simulator/compat/) and [PID_v1 1.2.1](../../simulator/vendor/PID_v1.cpp). It called setup, then injected one pitch every 20 ms and called loop once per event. Values below are signed PWM requests (M1, M2). Positive means FORWARD. The test bypasses real sensing, bus timing, motor dynamics and the missing remap.

| Injected pitch in order | March 11 | Working version |
|---|---|---|
| 88.5° first sample | +255, 0 | +255, +255 |
| 88.5° again | +255, +25 | 0, 0 |
| 88.5° again | +25, +25 | 0, 0 |
| 92° | +25, +255 | +255, +255 |
| 85° | −255, +255 | −255, −255 |
| 85° again | −255, −140 | −140, −140 |
| 90° with invalid FIFO count | −140, −140 | −140, −140 |
| 0° outside bounds | −140, 0 | 0, 0 |
| No interrupt for 500 ms | −140, 0 | 0, 0 |

- **Alternating writes** (March lines 146–168). Each wheel gets every other processed event. During reversal one wheel can retain the previous direction. Even the out-of-bounds stop reaches only one wheel per event. Physical polarity was verified separately in item 3.
- **Minimum PWM** (lines 378–403). Inside the accepted pitch range, zero output selects FORWARD and clamps to 25. The later sketch updates both wheels together and releases on zero. Its timing on the shared physical bus remains untested.
- **First sample** (lines 302–305, 378–383). In this PID library, automatic mode initializes the previous input to zero before the first pitch arrives. The derivative sees an 88.5° jump and saturates. Verify startup with motors disabled. Initialize from a valid sample before enabling drive in V2.
- **Sample failure** (lines 311–373, 425–433). A rejected FIFO count leaves the last pitch in place and the caller still runs control. If interrupts cease, neither sketch has a motor-command timeout. The working version ends at zero here only because the last event already requested a stop. V2 should reject stale samples and provide a stop path independent of a stalled sensor bus.

## 1. Motor power and protection

### Notebook voltage outside operating limits · absent from installed design

[Adafruit specifies 5–12 V](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors) for the shield. The [TB6612FNG datasheet, p. 3](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG) lists 13.5 V as the operating ceiling and 15 V as the absolute maximum for VM. The 14.26 V setting exceeds the former by 0.76 V and leaves only 0.74 V below the latter. The 6 V logic figure on page 37 is also an absolute maximum. The drawn 5 V logic feed is within range.

The installed 11.1 V nominal pack was only 7.5% below the motor rating. A conventional 3S pack at 4.2 V per cell reaches 12.6 V, so even direct battery operation can exceed the shield's published 12 V guidance. The current USB-only investigation keeps motor power disconnected. No transient measurements establish how high it actually went.

### Limited current margin · plausible under load

Row 27 links to the [original Pololu #3264](https://www.pololu.com/product/3264), rated 150 RPM unloaded and 1.1 A extrapolated stall at 12 V. The local `Datasheets/25d-metal-gearmotor-dimension-diagram.pdf` is a mechanical drawing without encoders. The archived product data identifies the motor electrically.

| Assumed terminal voltage | One stationary motor | Both stationary motors |
|---|---:|---:|
| 11.1 V | 1.02 A | 2.04 A |
| 12.0 V | 1.10 A | 2.20 A |
| 14.26 V (log only) | 1.31 A | 2.61 A |

These estimates scale 1.1 A by voltage divided by 12 at full duty, ignoring driver drop, heating and supply sag. They are neither continuous loads nor guaranteed reversal peaks. Do not stall the motors to reproduce them.

Adafruit quotes 1.2 A per channel with brief peaks. Both channels also face thermal limits. The absent external converter cannot limit current in this configuration. The USB-only bench plan leaves pack sag and loaded harness loss untested.

### Battery, switch and controller supply · verify on hardware

- **BT1 and SW1.** `Datasheets/turnigy_spec.png` lists 1 Ah, 20C constant and 30C for ten seconds. The label implies 20 A continuous capability under rated conditions. This says little about an aged pack, plug or harness. `Datasheets/zupayipa_rocker_switch.png` shows 6 A at 250 VAC and 10 A at 125 VAC. Row 22's DC note conflicts with the marking. [Omron's switching guidance](https://omronfs.omron.com/en_US/ecb/products/pdf/precautions_basic_switch.pdf) explains why a DC load rating must be checked separately. The owner confirmed that the robot lacked both overcurrent and low-voltage protection (item 9). Verify DC interrupt capacity, polarity, overcurrent protection and cell protection before battery operation.
- **U2 supply.** [SparkFun lists 7–15 V](https://learn.sparkfun.com/tutorials/stk-node/what-is-the-sparkfun-redboard) for the RedBoard regulator. A linear stage dropping 11.1 V to 5 V at an illustrative 100 mA dissipates about 0.61 W before input-path losses. Check the 5 V rail under load. A shared return can couple motor disturbances into logic. [Run 0B](../../Development/V1FreezeProbe/README.md#lab-record) found 4.40 V at the RedBoard 5 V pin, shield 5 V, HC-05 VCC and RESET, plus 4.03 V on externally disconnected VIN. The archived layout shows a separate INSERT pad, so the removed jack may affect USB power selection. This remains a hypothesis.

## 2. Sensor bus and apparent freezing

**Motor noise.** No suppression capacitors were added to either motor. Interference during powered operation remains possible. The January freeze also occurred with motor power off (log p. 34), so motor noise alone cannot explain every occurrence.

**First electrical check.** Follow the [USB bench protocol](../../Development/V1FreezeProbe/README.md#meter-checks) to compare the shield rails and U3 input during normal operation and a sustained fault. Item 5 confirms the module input connection. [Run 0](../../Development/V1FreezeProbe/README.md#lab-record) measured 3.31 V at the GY-521 input, 0.0 V at its ground, 3.54 V on each bus line and 4.40 V on the nominal 5 V rail after serial output stopped. These are spot readings, not a trace of the first transaction. The MPU6050 supply voltage after the module regulator and the bus pull-up voltages remain unmeasured. An onboard regulator may reduce chip voltage. Pull-ups on the 5 V side may raise bus levels. [InvenSense §§6.1 and 6.9](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet.pdf) specify 2.375–3.46 V operating VDD and an absolute SDA/SCL ceiling of VDD + 0.5 V. The available meter cannot establish rise time or transient peaks.

**Addressing.** The [shield defaults to 0x60 with all-call 0x70](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/faq). U3 at 0x68 or 0x69 has no default collision. The measurement in item 12 supports the address expected by the sketch. It does not verify live bus communication.

**Distinguish reset from waiting.** Compare the USB log, D2 counter and LED heartbeat. Use the meter to check for sustained supply or RESET changes. A new startup banner suggests restart. A continuing D2 signal with stalled bus traffic points toward communication or servicing. Compare the standalone example and integrated sketch under the same wiring. Log packet age, FIFO resets and elapsed time between motor commands.

The March Wire setup requests 400 kHz and retries 0x68 indefinitely during startup. The preserved firmware likely runs at **100 kHz after shield setup**. In the run 0 flash image, the initial 400 kHz setting (TWBR = 12 at byte offset `0x21A6`) is followed by the motor-board banner (flash string `0x09C0`) and two calls at `0x2C08` and `0x2C0C` to `0x1FCE`. That routine clears the prescaler bits and writes TWBR = 72 at `0x200A`. No subsequent direct TWBR write was found. At 16 MHz this gives 100 kHz using the [AVR TWI clock calculation](https://onlinedocs.microchip.com/oxy/GUID-EF6FA2F3-5345-4829-9F5D-75388E2EF0C9-en-US-4/GUID-3BBC8619-26AF-4885-BB0C-D234E30426BD.html). This is a static inference about the resident binary. E1 independently observed the modern library change the configured rate to 100 kHz before the probe restored 400 kHz. Neither observation establishes a freeze mechanism. Motor commands depend on D2 interrupts. Telemetry runs separately every 20 ms when the main loop is responsive. Continuing telemetry with stale angles would help distinguish a lost sensor event from a blocked loop. Neither the commits nor the replay establishes the electrical cause.

## 3. Weak or delayed correction

Page 33 shows the original pitch ambiguity. Commit `f72651c` reports addressing it in the library, so a folded angle in March is unproven. The sketch sets 88.5° and uses the library pitch directly in `MPUMath()`. The exact library revision and mounting matter. With drive disabled, record a slow sweep through upright. Equal opposite tilts must give opposite signed errors. A folded signal loses direction information. If the sweep passes, compare fresh sample time, commanded direction, voltage at the bridge and first encoder motion. The 15 ms PID sample setting is not a measurement of end-to-end latency.

Item 3 resolves relative motor direction. A separate check is whether the controller commands travel toward the lean. With drive disabled, compare the requested direction against a small known tilt in each direction.

## 4. Radio and handheld power

The robot's fitted R1/R2 values yield 5 × 4.7 / (2.2 + 4.7) ≈ 3.41 V at U4 RX before loading. Verify the actual DSD TECH input tolerance and divider orientation. Page 18's 1 kΩ / 2 kΩ was the earlier example.

On the handheld, BT2 powers Pro Mini RAW and apparently U7 VCC. As the 1S cell discharges, both regulators may lose headroom. Confirm the crossed-out wire on page 31, then check U6 VCC and U7 supply during pairing. The local AT command image is not a power specification. A handheld dropout alone does not explain the USB-powered robot freeze.
