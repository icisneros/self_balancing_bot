# V1 electrical review

**Do not repeat the 14.26 V test.** It exceeded the Adafruit shield specification and the Toshiba driver's operating range. It was also a response to the February balancing failure, so it cannot explain the original failure or the January freeze.

The [KiCad capture](self_balancing_bot_v1.kicad_pro) preserves the final recorded configuration. Page numbers refer to the scanned log. [Source map and unresolved wiring](README.md) identifies workbook rows and drawing assumptions. No bench measurements were made for this review.

## What the chronology establishes

| Log entry | Evidence | Implication |
|---|---|---|
| Dec 23–31, pp. 32–33 | Integrated wiring and a pitch signal that peaks near upright | Check the angle on both sides of upright before interpreting weak corrections. |
| Jan 4, pp. 33–35 | Freeze reproduced on laptop power with motor supply off. Removing PID calculations or shield calls did not clear it. The standalone DMP example ran about ten minutes. | Motor load was unnecessary for at least one failure. The physical I²C bus remained connected. A ten-minute run cannot exclude intermittent wiring faults. |
| Feb 17, pp. 36–37 | Slow or weak response preceded the converter. Wheels ran faster after the voltage increase. | There is no recorded loaded acceleration, motor current, rail trace or successful balance test after the change. |

## 1. Motor power and protection

### Confirmed operating limit violation · U1, U5, M1 and M2

[Adafruit specifies 5–12 V](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors) for the shield. The [TB6612FNG datasheet, p. 3](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG) lists 13.5 V as the operating ceiling and 15 V as the absolute maximum for VM. The 14.26 V setting exceeds the former by 0.76 V and leaves only 0.74 V below the latter. The 6 V logic figure on page 37 is also an absolute maximum. The drawn 5 V logic feed is within range.

The earlier 11.1 V nominal pack was only 7.5% below the motor rating. A conventional 3S pack at 4.2 V per cell reaches 12.6 V, so even direct battery operation can exceed the shield's published 12 V guidance. For diagnosis use a current-limited supply within the shield rating. Check VM directly at U5 during changes of direction. No transient measurements establish how high it actually went.

### Limited current margin · plausible under load

Row 27 links to the [original Pololu #3264](https://www.pololu.com/product/3264), rated 150 RPM unloaded and 1.1 A extrapolated stall at 12 V. The local `Datasheets/25d-metal-gearmotor-dimension-diagram.pdf` is a mechanical drawing without encoders. The archived product data identifies the motor electrically.

| Assumed terminal voltage | One stationary motor | Both stationary motors |
|---|---:|---:|
| 11.1 V | 1.02 A | 2.04 A |
| 12.0 V | 1.10 A | 2.20 A |
| 14.26 V | 1.31 A | 2.61 A |

These estimates scale 1.1 A by voltage divided by 12 at full duty, ignoring driver drop, heating and supply sag. They are neither continuous loads nor guaranteed reversal peaks. Do not stall the motors to reproduce them.

Adafruit quotes 1.2 A per channel with brief peaks. Both channels also face thermal limits. The [Pololu #2573 S18V20AHV](https://www.pololu.com/product/2573/specs) quotes roughly 2 A typical maximum near equal input and output voltages. Boosting a discharging pack to 14.26 V changes that capability. Both channels and the presumed RedBoard feed share U1. A converter voltage dip is plausible after the modification. It could not have limited the original December circuit.

### Battery, switch and controller supply · verify on hardware

- **BT1 and SW1.** `Datasheets/turnigy_spec.png` lists 1 Ah, 20C constant and 30C for ten seconds. The label implies 20 A continuous capability under rated conditions. This says little about an aged pack, plug or harness. `Datasheets/zupayipa_rocker_switch.png` shows 6 A at 250 VAC and 10 A at 125 VAC. Row 22's DC note conflicts with the marking. [Omron's switching guidance](https://omronfs.omron.com/en_US/ecb/products/pdf/precautions_basic_switch.pdf) explains why a DC load rating must be checked separately. No fuse or cell cutoff is drawn. Verify DC interrupt capacity, polarity, overcurrent protection and cell protection before battery operation.
- **U2 supply.** [SparkFun lists 7–15 V](https://learn.sparkfun.com/tutorials/stk-node/what-is-the-sparkfun-redboard) for the RedBoard regulator. A linear stage dropping 14.26 V to 5 V at an illustrative 100 mA dissipates about 0.93 W before input-path losses. Confirm the actual board, jack wiring, shield power jumper and 5 V rail under load. A shared return can couple motor disturbances into logic.

## 2. Sensor bus and apparent freezing

**First electrical check.** With motors disconnected, measure U3 chip VDD and idle SDA/SCL on the assembled stack. Page 32 feeds the Kootek GY-521 board 3.3 V. Its actual regulator and pull-up network are unknown. An onboard regulator may reduce chip voltage. Pull-ups on the 5 V side may raise bus levels. [InvenSense §§6.1 and 6.9](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet.pdf) specify 2.375–3.46 V operating VDD and an absolute SDA/SCL ceiling of VDD + 0.5 V. Check rise time and idle voltage at the chip, then compare with U5 physically removed.

**Addressing.** The [shield defaults to 0x60 with all-call 0x70](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/faq). U3 at 0x68 or 0x69 has no default collision. Check AD0 bias and confirm which address acknowledges. An undrawn external strap does not establish that the pin floats.

**Distinguish reset from waiting.** Capture RESET, 5 V, D2, SDA and SCL alongside a loop heartbeat. A new startup banner suggests restart. A continuing D2 signal with stalled bus traffic points toward communication or servicing. Compare the standalone example and integrated sketch under the same wiring. Log packet age, FIFO resets and elapsed time between motor commands.

The [repository sketch](../../DCMotor_and_IMU/DCMotor_and_IMU.ino) requests 400 kHz, retries 0x68 in `i2cSetup()`, and gates motor updates on `mpuInterrupt`. A missing interrupt can leave the previous command applied. The startup retry alone cannot explain an established run stopping. The sketch also drains queued packets and resets the FIFO. A specific historical FIFO deadlock is unproven. The available revision may differ from the January build. Robot Bluetooth and encoder processing are absent from its main loop, so attributing that freeze to SoftwareSerial would be speculative.

## 3. Weak or delayed correction

Page 33 shows the same reported pitch on either side of upright. The sketch sets 88.5° and uses the library pitch directly in `MPUMath()`. The exact library revision and mounting matter. With drive disabled, record a slow sweep through upright. Equal opposite tilts must give opposite signed errors. A folded signal loses direction information. If the sweep passes, compare fresh sample time, commanded direction, voltage at the bridge and first encoder motion. The 15 ms PID sample setting is not a measurement of end-to-end latency.

Both motors receive the same direction command in the sketch. Mirrored motors may require opposite electrical polarity. Support the robot with wheels clear and verify that both tire contact points would propel the chassis the same way, then check that wheel motion would move the base under the lean. Page 32 labels lead colors but does not establish physical terminal orientation. This is a testable possibility, not a diagnosed reversal.

## 4. Radio and handheld power

The robot's fitted R1/R2 values yield 5 × 4.7 / (2.2 + 4.7) ≈ 3.41 V at U4 RX before loading. Verify the actual DSD TECH input tolerance and divider orientation. Page 18's 1 kΩ / 2 kΩ was the earlier example.

On the handheld, BT2 powers Pro Mini RAW and apparently U7 VCC. As the 1S cell discharges, both regulators may lose headroom. Confirm the crossed-out wire on page 31, then check U6 VCC and U7 supply during pairing. The local AT command image is not a power specification. A handheld dropout alone does not explain the USB-powered robot freeze.
