# V1 freeze investigation · checklist item 6

**Question for the first run:** When the robot appears to stop, are D2 interrupts still arriving, is the IMU still generating packets, and can the processor still talk to it?

The owner cannot recall whether the fault returned on battery power in March 2018. This experiment characterizes the surviving hardware. It cannot establish the historical outcome. Keep the handheld out of this investigation.

## Why start on USB

The January log reports a freeze with motor power off. The [January 5 sketch](https://github.com/icisneros/self_balancing_bot/blob/f043fea/DCMotor_and_IMU/DCMotor_and_IMU.ino#L206-L255) could wait forever at lines 218–221 for an interrupt with a cached packet count, or at 247–250 for enough bytes. Neither loop had a timeout. The January 6 rewrite removed both waits, switched D2 from rising to falling, changed FIFO handling and alternated wheel writes. The apparent improvement cannot identify which change helped. February brought renewed freezes. The [March firmware](../../electronics/v1/design_review.md#debugging-history-and-last-run-firmware) could keep printing stale pitch if D2 stopped, or stop printing entirely if a bus call blocked.

The [probe](V1FreezeProbe.ino) uses a modern DMP implementation. It counts packets without computing angles. The lost pitch remap is unnecessary for this test. It uses a 25 ms [Wire timeout](https://github.com/arduino/ArduinoCore-avr/blob/1.8.6/libraries/Wire/src/Wire.h#L52-L54) and a fallback poll after 50 ms without servicing an edge. These changes can keep the probe responsive through a fault that would have stopped older code. A clean run does not clear the original firmware.

## Bench setup · Mac, USB, multimeter and temporary indicator panel

**First decision:** Can we reproduce a loss of progress with no motor supply? Keep the assembly flat. Mark the IMU position and leave it fixed. We are measuring data delivery, not balance, angle accuracy or motor torque.

- **Owner** handles power, wiring, meter readings and watching the panel LEDs. **Codex** can check the serial port, preserve the sketch, prepare each build, timestamp incoming serial lines and compare counters during a connected session. Use one serial reader at a time.
- Lay the boards on a dry insulating surface and secure loose ends. Physically unplug the XT60, leave the shield VIN jumper open, and keep the RedBoard jack-pad wires insulated. Leave the shield stacked and both encoders and the robot HC-05 connected. Keep the motor leads as found for the baseline and record their state. No need to reconnect loose leads.
- Disconnect USB and battery before changing any wiring. The four M1/M2 **winding** leads are separate from encoder power and signals. Removing a motor winding does not remove the encoder or radio load.
- USB powers the logic. Do not bridge 5 V to motor power. V1 has a direct connection from the shield input to the RedBoard jack pads even with the VIN jumper open. The battery stays disconnected throughout this plan. See [Adafruit power wiring](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors).
- Keep the same USB cable, port, board placement and wiring between comparisons. Keep the Mac awake. Photograph the starting arrangement and label loose motor wires before any removal.

## 0 · Preserve and observe before uploading

1. Connect USB only. Identify the new serial port. Before any upload, attempt two read-only flash dumps via the bootloader and compare them. Save the matching image with its checksum outside the repository. If readback fails, pause before overwriting. Bootloader access can reset the board.
2. Log the resident program at 115200 baud for 15 minutes or until a fault. Opening the port may reset the RedBoard. Note startup messages and whether they repeat without a reconnect. The image may be different from the March source. A silent port alone does not prove a freeze.
3. For March-style output, watch whether serial lines keep arriving. A stationary pitch alone proves little. If lines continue but angles appear stuck, gently tilt the entire secured IMU support once, then return it to its mark. Record the time. Keep all probes off during motion. Skip if moving it would tug the harness. Flat mounting can put the sketch outside its drive limits.
4. Record the reference voltages below, one at a time. Record a hands-off interval separately to distinguish a spontaneous failure from a probe disturbance.

## Build the breadboard panel after run 0

Keep this fixture separate from the historical robot wiring. Build it off the robot at any time. Connect it only after preserving and observing the resident firmware, with **USB and XT60 disconnected**. Keep exactly the same panel attached for the subsequent comparisons. If only one signal pin is accessible, start with D6 and ground. All other panel parts are optional.

Use the pictured 30-row board upright, row 1 at the top, a–e left and f–j right. Check the hole markings and continuity with power removed. Each numbered row connects a–e and, separately, f–j. Use the right blue minus rail as common GND and verify continuity down its length. Bridge a split only if needed. Connect that rail to shield GND. The LED panel needs no 5 V jumper. Use D3 for FAULT because A0–A3 lack headers. Leave RST free. Skip the optional button and pot on this assembly.

```text
Shield pin ── 1 kΩ ── LED anode (+) ──|>|── cathode (−) ── GND
                          long leg           flat edge
```

Each red LED gets its **own** 1 kΩ series resistor. Confirm resistor values with the meter before inserting. The LEDs straddle the center gap. Do not connect LEDs directly to D2, A4 or A5. The [shield uses I²C](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/faq) and the selected pins are free in the V1 wiring. Use the labeled Arduino header positions, never the servo power pins or motor terminals.

| Top to bottom | Shield jumper | 1 kΩ resistor | LED anode → cathode | Return jumper |
|---|---|---|---|---|
| HEART | D6 → a2 | b2 → b6 | e6 → f6 | j6 → blue GND rail |
| IRQ | D7 → a8 | b8 → b12 | e12 → f12 | j12 → blue GND rail |
| DATA | D12 → a14 | b14 → b18 | e18 → f18 | j18 → blue GND rail |
| FAULT | D3 → a20 | b20 → b24 | e24 → f24 | j24 → blue GND rail |

Label the four red LEDs in order. D6 mirrors the onboard LED and toggles every 500 ms once the main loop runs. IRQ and DATA are steady while a D2 edge or a complete packet respectively has been serviced in the past 250 ms. The FAULT LED latches after failed setup returning to loop, a Wire error, a runtime FIFO reset or a gap of at least 250 ms. Capture the log before a reset clears the latch. A hard lock can freeze all four outputs in their previous states, including FAULT off. Interpret the other lights only while HEART blinks. A boot that never reaches loop may leave all LEDs dark.

| HEART | IRQ | DATA | Interpretation |
|---|---|---|---|
| Blinking | On | On | Recent interrupts and reads. Check FAULT and serial counters for earlier gaps. |
| Blinking | Off | On | Check for rising polled count. The fallback may be reading without D2 events. |
| Blinking | On | Off | Edges continue but packet reads have stopped or been deliberately paused. |
| Blinking | Off | Off | Check READY, errors and packet age. The loop still runs. |
| Stuck on or off | Any | Any | Compare serial timestamps, onboard LED and supply voltages. A steady LED alone cannot identify the cause. |

### SW_MARK · C&K L-Series event marker

Use one row of three terminals on the tested six-terminal C&K plunger switch. On that row use the center contact (COM) and the outer contact that reads open at rest and near zero ohms only while pressed (NO). Leave the other four terminals unconnected. SW_MARK belongs to the bench panel only.

| From | To |
|---|---|
| Shield A0 | a26 |
| b26 | b30 through a 1 kΩ resistor |
| e30 | C&K COM |
| C&K NO | Blue GND rail |

Use two insulated leads if the switch does not fit the breadboard. Secure the switch so pressing it does not move the IMU. With the panel disconnected from the robot, measure between the loose A0 lead and the ground rail. Expect OL released and approximately 1 kΩ pressed. Use resistance mode because the series resistor may prevent a continuity beep.

A0 uses the internal pull-up. No 5 V lead is needed. After run 0 and probe installation, check for `pauseTest=0` and `READY`. Press and hold for one second, then release. Expect exactly one `MARK ms=… pauseMs=0` line and one increment of `marks`. Repeat once to check release. The firmware debounces both transitions for 30 ms. Press before a meter reading or deliberate tilt to timestamp it. A stalled loop cannot record a press, so also note the host time. The baseline button never requests a pause or clears the fault latch.

**Optional controlled pause, separate run P only.** After the clean baseline, fit one B10K pot. Confirm the fixed outer pair measures about 10 kΩ and the wiper varies with rotation. Secure it off-board if the lugs do not fit. Wire the two ends to shield 5 V and GND, wiper through 1 kΩ to A1. Use insulated leads. Do not adjust the robot supply with the pot. Set ENABLE_PAUSE_TEST to 1 for this build only. Check pauseTest=1 at boot. The knob is sampled only on a new A0 press. With the knob fitted, compare a hands-off interval against individual presses at roughly 50, 150 and 300 ms. Log the actual pauseMs and wait for recovery between presses.

The test deliberately postpones FIFO service while the main loop and D2 handler continue. At 300 ms expect DATA to go dark briefly, HEART to keep blinking and FAULT to latch. Overflow is possible, so compare gapMax, fifoMax and resets. A one-second report may miss a transient. An injected gap demonstrates the indicators and recovery path, not the cause of the 2018 fault. Restore ENABLE_PAUSE_TEST to 0 and restart before collecting spontaneous-fault data.

**Capacitors stay out of the baseline.** If the fault is repeatable and the evidence points to the IMU supply, plan a separate before/after/removal comparison at the module input. Verify capacitance, polarity, voltage rating and regulator loading before selecting a part. Keep the large electrolytics off the USB rails and all capacitors off SDA, SCL, D2 and the reversing motor outputs during these tests.

## Meter checks

Use DC volts, black lead in COM and red in V/Ω. With power off, secure the black probe at a known board GND. Use accessible header contacts or insulated test leads. Avoid adjacent pins. Never use resistance or continuity on a live assembly. See [SparkFun meter guidance](https://learn.sparkfun.com/tutorials/how-to-use-a-multimeter/all).

| Red probe | When | What the reading tells us |
|---|---|---|
| Shield 5 V, then 3.3 V | Healthy USB baseline and during a persistent fault | Record actual values, including persistent supply loss. |
| GY-521 VCC, then its GND | Same conditions, relative to the same board GND | Compare VCC with shield 3.3 V and check for a return offset. VCC minus local GND gives the module input, not chip VDD. |
| A4/SDA and A5/SCL | Only if safely accessible during a sustained halt | A persistently low line is a clue. Active traffic produces averages. A high reading cannot clear the bus. |
| RESET header | Only if both logging and heartbeat have stopped | A sustained low suggests reset is held. A normal reading cannot exclude an earlier pulse. |

No probing tiny IC pins. Defer post-regulator VDD unless a verified, accessible test pad is identified. The meter cannot resolve interrupt edges, I²C rise times, brief supply dips or fast reset pulses. Use the interrupt counter for D2. If a fault clears quickly, prioritize the serial log over chasing transient readings.

## A · Instrumented USB baseline

After preservation, use Arduino Uno, Arduino AVR Boards 1.8.6 and Electronic Cats MPU6050 1.4.4. Keep the same harness. The default A build omits PID, Bluetooth commands and shield writes. Start one timestamped serial capture at 115200 baud. Expect BOOT, WHO_AM_I=0x68, DMP status=0, READY, then one report per second. Expect HEART blinking, IRQ and DATA on, FAULT off. If the onboard LED blinks but D6 stays dark, inspect the external LED polarity, resistor, common ground and breadboard rows with power removed.

Run each screening condition for 15 minutes or to first fault. Flag a missing report for 3 seconds, no frame progress across two reports, sustained polling without IRQ progress, new bus errors, or an unexpected BOOT. These are investigation triggers. A timeout with continued progress is distinct from a freeze. Log at least 30 seconds after a fault if safe. Check LED activity, port presence and meter readings before any reset or replug. Never reopen the port just to inspect a stall.

From the repository root with Arduino CLI and the dependencies above:

```sh
arduino-cli compile --fqbn arduino:avr:uno Development/V1FreezeProbe
```

## Read the cumulative counters

| Observation after READY | Interpretation and next check |
|---|---|
| irq and frames rise, age stays low | Both paths are active. Compare consecutive reports, not absolute counts. |
| irq flat, frames and polled rise | The DMP is still supplying data. Check D2 wiring and interrupt configuration. Compare RISING versus FALLING. An isolated polled sample alone is inconclusive. |
| frames flat, age rises, errors flat | Count reads returned, but no complete packets were read. Inspect fifoMax, partial and resets. Check IMU state and chip supply. |
| errors or timeouts rise | Check the most recent fault. Compare 100 kHz with the baseline and inspect SDA/SCL and ground. A single idle line sample cannot rule out transients. |
| BOOT repeats without serial reconnect | Suspect restart. Check USB, RESET and 5 V. A reboot alone does not identify brownout. |
| Serial stops but LED blinks | Loop is still running. Inspect host logging and serial connection. |
| Both stop | Record the last line and LED state. A blocked call, lost power or stalled clock needs further measurement. Check USB port presence, then measure steady rails and RESET as above. |
| No READY | Record the last startup message. Investigate initialization separately. |

latched mirrors FAULT. marks counts debounced presses. Times are milliseconds. age is time since last complete read (or READY), gapMax is the longest completed read gap. fifoMax counts bytes. partial counts observations of nonintegral packet counts, which can happen during a write. resets counts runtime FIFO reset attempts. fault is the last register/code, retained across successes. 0x72 is count, 0x74 data, 0x75 identity, 0 a library operation. Code 100 is a Wire timeout, 101 a short read, others are Wire transmission results. Packet counts do not validate payload contents.

## Choose the next experiment from the evidence

Repeat the failing configuration, change **one** factor, then restore the original condition. Use equal observation windows. If failures take longer than 15 minutes, extend all comparison windows. Log elapsed time to first fault and counter changes per minute. Repeat any apparent improvement before attributing cause.

| Run | Single change | Question |
|---|---|---|
| B | Set PROBE_HZ to 100000UL | Do transport errors decrease at the slower bus rate? |
| C | Set PROBE_EDGE to RISING | Does the January edge selection change missed events? Use when polling finds packets without interrupts. |
| D | Set RESET_AFTER_READ to 1 | Does the February-style FIFO reset change delivery gaps? It may discard new data. |
| E | Add shield traffic with the battery still disconnected | If A is stable, compare shield initialization only, then repeated zero-output writes to alternating channels, then both channels per event. Hold sample rate and logging fixed. Verify the bus clock after initialization. |
| F | Remove one harness branch per run | If needed, isolate the radio, then the encoder load in separate runs. Preserve shared 5 V/GND junctions. If these cannot be separated cleanly, skip that comparison. |
| G | Compare M1/M2 winding leads attached and detached at zero motor supply | Only if a wiring effect is suspected. Keep the encoder leads fixed. This tests passive wiring, not motor current, brush noise or braking. |

B–D are compile-time options in the probe. E1 and E2 use separate build flags below. E3 still requires firmware changes. F and G use whichever firmware reproduced the fault. If only the resident sketch hangs, compare the older FIFO wait conditions with bounded, logged equivalents before attributing the failure to hardware. Adding timeouts and fallback reads changes behavior.

### E1 · Shield initialization only

Add Adafruit Motor Shield V2 Library 1.1.4 and Adafruit BusIO 1.17.4 to the A environment. Leave the battery, motor winding leads and jack pads disconnected, VIN jumper absent. Use the same D3 panel. Compile with the flag below. Omitting it reproduces the A hex byte for byte in the test environment.

```sh
arduino-cli compile --fqbn arduino:avr:uno --build-property compiler.cpp.extra_flags=-DSHIELD_INIT_ONLY=1 Development/V1FreezeProbe
```

E1 calls `shield.begin()` at 0x60 after DMP initialization and before enabling packet flow. This keeps the startup delay outside the FIFO measurement window. The library initializes all PWM channels once. There are no runtime shield writes. Require `shield=1`, `runHz=400000` and READY. The reported clock is calculated from AVR registers, so it does not measure rise times or clock stretching.

### E2 · Alternating zero-output writes

Keep E1 wiring, libraries and clock restoration. Keep the battery and all motor winding leads disconnected. Use only the E2 flag.

```sh
arduino-cli compile --fqbn arduino:avr:uno --build-property compiler.cpp.extra_flags=-DSHIELD_ALTERNATE=1 Development/V1FreezeProbe
```

After each interrupt-driven FIFO service, alternate M1 and M2 starting with M1. Skip commands on fallback polls. Each group reproduces the three writes for Adafruit Motor Shield V2 Library 1.1.4 `setSpeed(0)` and `run(RELEASE)`. At address 0x60 the probe writes four zero bytes to each channel starting at register 0x06 + 4 × channel. The order is PWM, IN1, IN2 (8, 10, 9 for M1 and 13, 11, 12 for M2). Direct Wire calls expose each transmission result. The March sketch used a direction variable, so this tests shared bus traffic without commanding a direction.

Check `E2`, `shield=1`, `runHz=400000` and READY. The m1 and m2 counters count groups where all three writes succeeded. shieldErrors counts individual failed runtime writes, also included in errors. An acknowledgment does not verify output voltage. An IRQ can arrive while printing, so compare progress over multiple reports.

**Decision before V2.** Record a reproducible failure signature and a repeatable mitigation, or explicitly document “not reproduced under USB conditions” with durations, conditions and remaining suspects. A clean USB test cannot settle the February motor-load question. A powered test would require a separate plan for protected motor power, isolating the jack-pad feed, securing both motors, emergency disconnect and bounded commands. Do not use the unprotected V1 pack or USB as a motor supply for this protocol.

## Lab record

| Run | Firmware / settings | Motor leads / harness | Duration, first symptom, LED, log | 5 V / 3.3 V / IMU VCC / IMU GND |
|---|---|---|---|---|
| 0 | Resident firmware at 115200 baud | USB only, XT60, DC leads and jack-pad wires disconnected, VIN jumper absent | 64.645 s. Last line at +1.588 s. Power LEDs on at start. See below. | 4.40 / 3.31 / 3.31 / 0.0 V |
| 0D | Resident, 115200 baud | Same as 0 | 900 s. Angle updates stopped at about +388 s while serial continued. | 4.40 V early and frozen. See run 0D below |
| A | USB, 400 kHz, falling edge, no reset after successful reads | As in 0 plus four LEDs, FAULT on D3 | 900 s clean, 90,104 packets | — |
| E1 | A plus shield.begin(), restored 400 kHz | Unchanged from A | 900 s clean, 90,106 packets | — |
| E2 | E1 plus alternating zero-output writes | Unchanged from A | IMU address NACK at +475 s, recovered. 535 s logged | — |
| P | Optional, deliberate FIFO pauses only | Panel, switch and B10K | Pending | — |

Build check only. Both panel modes compiled for Uno with AVR 1.8.6 and MPU6050 1.4.4. Desktop checks covered heartbeat, fault latching, debounce and controlled pauses. Desktop mocks exercised normal, missing interrupt, partial packet, overflow, timeout, short read and recovery paths. No physical result is implied.

### Run 0 · 2026-12-28 at 15:58 PST

Read the ATmega328P (signature `0x1e950f`) through its bootloader twice with writes disabled. Both 32,768-byte images matched byte for byte. Verified the copied files in `~/Documents/Self Balancing Bot/V1/Experiment-0-20261228-1558/` against SHA-256 `617aa61200600a3caa0bfce259ad9d912b67b52c102c89130efadffdf0a2d959`. The archive includes the two raw flash images, checksum file, raw serial bytes, timestamped lines and capture timeline. No EEPROM or fuses were read. No firmware was uploaded.

Opening the port may have reset the board. At +1.588 s the host received two leading bytes (F8 B1), then these lines in the same read:

```text
Initializing the IO pins...
Joining I2C bus...
```

No further bytes arrived for 63.056 s. The logger closed on the fault rule after 51 bytes total. No repeated boot banner, retry, success, IMU setup or telemetry was observed. The resident image contains both I²C outcome strings and other balance sketch messages. This supports the comparison with `fc81b88` but does not identify the exact binary build.

In [March setup](https://github.com/icisneros/self_balancing_bot/blob/fc81b882c3679e66e768e045501e43e15bc1335f/DCMotor_and_IMU/DCMotor_and_IMU.ino#L120-L141), the last line immediately precedes [i2cSetup](https://github.com/icisneros/self_balancing_bot/blob/fc81b882c3679e66e768e045501e43e15bc1335f/DCMotor_and_IMU/DCMotor_and_IMU.ino#L262-L285). A returned address error should print a retry. A successful probe should print a confirmation. Silence is consistent with the first Wire transaction failing to return, but cannot identify the exact instruction or exclude a serial failure. Treat this as a startup symptom distinct from stopping mid-run. The owner took the following DC readings with USB still connected after logging, all relative to RedBoard GND.

| Test point | V |
|---|---:|
| A4 / SDA | 3.54 |
| A5 / SCL | 3.54 |
| Shield 3.3 V | 3.31 |
| Shield 5 V | 4.40 |
| GY-521 VCC | 3.31 |
| GY-521 GND | 0.0 |

Neither line read persistently low during the spot checks. These readings do not establish bus state at the failed transaction. Module input matches the 3.3 V rail at meter resolution. Chip VDD remains unknown. Both lines read 0.23 V above the module input. Check which rails supply the pull-ups before changing any wiring.

The nominal 5 V rail read 0.60 V below nominal. The USB source voltage was not measured, so this is not a measured drop across a specific part. The [SparkFun DEV-13975 schematic](https://github.com/sparkfun/RedBoard/blob/master/Hardware/RedBoard.sch) has a jack contact controlling the USB pass transistor via INSERT. The [older v06 design](https://cdn.sparkfun.com/datasheets/Dev/Arduino/Boards/RedBoard-v06.pdf) uses a comparator. The DEV-12757 pinout in the project is a wiring reference. Confirm the physical revision before applying either schematic to this board. No causal link to the stall is established.

### Run 0B · Same USB session, no reset requested

The owner measured the following points relative to RedBoard GND. The assembly stayed intact. No serial port was opened for these checks.

| Point | V | Interpretation |
|---|---:|---|
| RedBoard 5 V directly | 4.40 | Same as the shield at the reported precision. |
| HC-05 VCC | 4.40 | No measurable steady drop between these points and the board rail. |
| RESET | 4.40 | High relative to the measured logic supply. No sustained external reset indicated at measurement time. |
| VIN | 4.03 | USB only, external input leads disconnected. An unloaded input reading cannot establish the direction or available current of a supply path. |

**Evidence for the power-path hypothesis.** The Mac reports an FT231X USB UART, serial DA011FGK, matching the port in the July 2017 project screenshot `Dev Setup Reference/RedBoard_IDE_setup.png`. The November 2017 layout screenshot `Images/Progress/redboard_dc_solderpoints.PNG` circles PWRIN and GND and shows a separate INSERT pad. It documents the intended solder points, not the actual condition of the pads. These details support the [SparkFun FT231X design](https://github.com/sparkfun/RedBoard/blob/master/Hardware/RedBoard.sch). R4 pulls Q1's gate toward the 5 V rail if INSERT is left open. Without the jack switch grounding INSERT, USB power could then pass through Q1's body diode. Neither the input voltage nor Q1's gate voltage has been measured. The rail reading alone does not prove this path or tie it to the startup silence.

**IMU header comparison before reopening USB serial.** With black probe on RedBoard GND, the owner measured 3.55 V SDA and 3.54 V SCL on the IMU header. Differences from earlier A4/A5 readings were +0.01 V and 0.00 V respectively. Both ends appeared high during separate spot checks. This cannot establish continuity, transaction timing or whether either line was briefly held low.

### Run 0C · Three serial-open restarts, 2026-12-28 PST

Unchanged USB-only configuration and resident firmware. Three 20-second windows at 115200 baud separated by about two seconds with the port closed. These were warm restarts, not power cycles. The Mac retained raw bytes, timestamped lines and timelines in the backup folder under `Repeat-0C/{1,2,3}`. There were leading non-text bytes before the startup banner on attempts 2 and 3.

| Attempt | Port opened | Last observed state | Pitch reports | Logged FIFO resets (empty / partial) |
|---|---|---|---:|---:|
| 1 | 16:25:25.822 | Setup complete +2.938 s, telemetry through +19.996 s | 848 | 16 (11 / 5) |
| 2 | 16:25:48.513 | Setup complete +2.947 s, telemetry through +20.000 s | 847 | 20 (18 / 2) |
| 3 | 16:26:11.108 | Joining I2C bus at +1.580 s, then 18.503 s silence | 0 | — |

**Startup.** Both successful starts printed the I²C success message without a retry. Attempt 3 reproduced run 0's last line without a success or retry. Two of four observed starts stopped printing at the same point. This small sample does not estimate a failure rate. Serial-open resets do not cycle peripheral power and may interrupt a transaction. Compare a full USB power cycle separately. Do not bridge jack pads or assume a supply fault.

**After setup.** Flat pitch was 0.13–0.46° in the two successful captures. Every reported set_speed was zero. Out-of-bounds messages match the March sketch's pitch guard. The 36 explicit reset messages are distinct from any silent resets after successful decoding. Of these, 29 had zero bytes and 7 had 2–30 bytes against a 42-byte packet. No overflow flag was logged. The March code calls a nonmultiple “Packet corruption” without validating the payload. Sampling mid-packet is one possible explanation. Both runs kept reporting. No mid-run freeze observed within these short windows.

**Second silent-state measurements.** After attempt 3, before any further reset, the owner measured RedBoard 5 V at 4.40 V, A4/SDA at 3.54 V and A5/SCL at 3.54 V, all relative to RedBoard GND. These exactly matched the original silent-state readings at the reported precision. Neither bus line was observed held low. A meter cannot resolve the initial transaction or earlier transients.

### Run 0D · Telemetry continued after angle updates stopped

One USB serial open on 2026-12-28 from 16:30:32.934 to 16:45:32.935 PST. The original firmware remained installed. See `Running-0D/1/` under the run 0 archive. Raw serial SHA-256 is `f18eda8e0924c606bef81489345c77592f6607104ff600e6947f2aeb0e623565`. Times are host receipt times, not exact interrupt times.

| Elapsed | Observation |
|---|---|
| 1.594 s | I²C success, no retry. |
| 2.937 s | Setup complete. Flat pitch stayed below 0.5° and every reported speed was zero. |
| 3–360 s | 35,749 out-of-bounds messages in 357 s, about 100/s. This path ran on processed interrupt events in the [March loop](https://github.com/icisneros/self_balancing_bot/blob/fc81b882c3679e66e768e045501e43e15bc1335f/DCMotor_and_IMU/DCMotor_and_IMU.ino#L146-L193). |
| 387.598–387.697 s | Four logged FIFO resets with counts 0, 2, 0, 0 against 42-byte packets, interleaved with 11 out-of-bounds messages. |
| 387.697 s (16:37:00.630) | Last out-of-bounds message. No further FIFO or startup messages. |
| After 387.697 s through 900.002 s | All 25,625 subsequent lines were identical telemetry payloads at about 50/s. Yaw 28.36°, pitch 0.24°, roll 359.90°, error −88.26°, output and speed zero. No recovery for 512.3 s. |

The whole capture contained 44,751 angle reports and 1,416 explicit FIFO reset messages (1,147 empty and 269 partial, no reported overflow). Empty and partial counts occurred earlier without lasting loss. They do not prove data corruption or identify the cause.

**Meter readings relative to RedBoard GND.** The owner was neither touching nor probing the hardware at 16:37:00. These readings describe two operating states. Neither set captures the transition itself.

| State | RedBoard 5 V | A4/SDA | A5/SCL | D2/INT |
|---|---|---|---|---|
| Early in the run, angles updating | 4.40 V | 2.17 V, fluctuating | 2.34 V, fluctuating | Unmeasured |
| After notification of frozen angles | 4.40 V | 3.54 V | 3.54 V | 0.0 V |

The early bus values are spot readings consistent with switching. They cannot establish logic levels. Both lines later matched the startup stalls and appeared idle high. The March loop gates IMU reads on the interrupt flag, so reduced bus activity could follow loss of event servicing. No sustained rail change was observed. Short transients remain possible.

The March sketch listens for falling edges on D2. The [MPU6050 register map, §4.14](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf#page=26) allows 50 µs pulses or a latched interrupt. The resident configuration is unverified. A DC reading of 0.0 V cannot exclude brief positive pulses.

**Interpretation.** The independent timed print loop was alive. Even unchanged pitch at 0.24° should have continued producing out-of-bounds messages if the event branch kept running. Their disappearance points to loss of serviced IMU events, distinct from the startup silence. The sketch provided neither a D2 edge count nor independent FIFO polling. Neither a permanent blocking Wire call nor a whole-CPU halt explains continued timed output in that loop.

**Plan after 0D.** Keep the same USB-only wiring. In probe A compare IRQ counts against complete packets and fallback reads. A flat IRQ count with rising polled reads favors loss of interrupt delivery. Both flat with successful count reads suggests checking DMP state. Rising errors or timeouts implicate the bus path. Compare the January falling-edge configuration and February reset behavior separately if the baseline stays healthy. Flag frozen telemetry even when serial bytes keep arriving.

### Run A · USB baseline with four LEDs

2026-12-28 PST. The first serial configuration failed before writing flash. After a USB replug, avrdude verified all 12,674 bytes. One 115200 baud capture opened at 17:29:11.240. READY at 17:29:13.127, capture ended at 17:44:13.714. WHO_AM_I 0x68, DMP status 0, 400 kHz, D2 falling, resetAfter=0, pauseTest=0. The owner confirmed HEART blinking, IRQ and DATA on, FAULT off during the run. No button or knob.

| Measure | Result |
|---|---|
| One-second reports | 900, all ready, none latched. Maximum host spacing 1.36 s. |
| D2 edges and complete 42-byte packets | 90,104 each. Each counter advanced by 100 or 101 per interval after the first report. |
| Largest completed read gap / peak FIFO count | 18 ms / 42 bytes |
| Packets from fallback polling, partial counts, runtime FIFO resets, bus errors, timeouts | All zero |

Verified archive in `~/Documents/Self Balancing Bot/V1/Experiment-A-20261228-1729/`. Raw serial SHA-256 `ec97b21aa8637369be6c63ee8578ede2c2987bdd442626c8fc93837a7e94680a`.

Packet delivery continued past the 0D failure time. This probe does not validate angle values, count empty FIFO observations directly, or reproduce the original library, timing, FIFO handling or shield writes. One clean run cannot isolate the cause or exclude an intermittent fault.

**Plan after A.** Run E with the same USB-only configuration. Start with shield initialization alone, verify the bus clock, then add alternating zero-output writes in a separate run. Compare each with A over equal windows. Keep motor power and winding leads disconnected.

### Run E1 · Shield initialization with 400 kHz restored

2026-12-28 PST. Upload verified (13,728 bytes). READY at 17:48:09.038, capture closed at 18:03:09.619. WHO_AM_I 0x68, DMP status 0, falling edge, resetAfter=0, pauseTest=0. Owner observed HEART blinking, IRQ and DATA on, FAULT off.

```text
E1 beforeHz=400000
shield=1 afterHz=100000 runHz=400000
```

All 900 reports were ready with the fault latch clear. Longest host interval 1.014 s. Final counts were 90,107 edges and 90,106 packets. The difference was one in 847 reports and two in 53. It was already one at the first report. Each counter advanced by 100 or 101 per subsequent interval. Since the ISR can run during reporting and empty events are not counted separately, the offset alone cannot establish packet loss. As in A, the longest completed read gap was 18 ms, peak FIFO count 42 bytes, and fallback packets, partial counts, runtime FIFO resets, bus errors and timeouts were all zero.

Verified archive in `~/Documents/Self Balancing Bot/V1/Experiment-E1-20261228-1748/`. Raw serial SHA-256 `6e95af9e328d158e8fbce0de5d3acfe285d79e28b8c072fec2910f0364292cfd`.

Initialization alone with 400 kHz restored did not reproduce the freeze. The [resident binary analysis](../../electronics/v1/design_review.md#debugging-history-and-last-run-firmware) suggests 100 kHz after shield setup. For E2 retain 400 kHz and add only alternating zero-output writes. Separately compare E1 with the post-init clock left at 100 kHz, keeping IMU initialization at 400 kHz. Run B changes the clock earlier and answers a different question.

### Run E2 · IMU transaction failure with continued reads

2026-12-28 PST. The interrupted E1 repeat was stopped before E2 and excluded. E2 upload verified (14,098 bytes). READY 18:06:48.257. The shield initialized successfully and the clock settings were 400 → 100 → 400 kHz as in E1. HEART blinked with IRQ and DATA on. Owner confirmed FAULT initially off and later on while the other three retained their normal pattern.

| Host receipt | Evidence |
|---|---|
| 18:07:00.278 | FIFO peak reached 84 bytes (two packets). |
| 18:09:35.252 | First report with nonmultiple counts, 99 in one interval. Peak reached 110 bytes two reports later. |
| 18:14:42.190 | 30,787 nonmultiple observations. No reported errors or resets yet. |
| 18:14:43.190 | First latched report, about 475 s after READY. One error at 0x74/2, one FIFO reset attempt, maximum read gap increased from 21 to 30 ms. |
| 18:14:44–18:15:40 | Reads continued. Nonmultiple count mostly stayed flat, with one more observation at 18:15:20. |
| 18:15:41–18:15:43 | Another 298 nonmultiple observations across the last three reports. Capture closed at 18:15:43.389 per the first-fault protocol. |

**What failed.** In `readBytesAt`, the register pointer transaction for IMU FIFO data (register 0x74, device 0x68) returned code 2 from `endTransmission(false)`. [AVR Wire 1.8.6](https://github.com/arduino/ArduinoCore-avr/blob/1.8.6/libraries/Wire/src/utility/twi.c#L324-L325) maps this to an address NACK. The log cannot distinguish the 28-byte and 14-byte parts of the read. The probe attempted a FIFO reset and the next 60 reports added 6,008 completed reads. No reboot or sustained loss of progress was observed.

**Totals.** 535 reports, 53,569 edges, 53,565 completed 42-byte reads, zero fallback packets and zero timeouts. M1 and M2 each completed 26,748 groups, with 160,488 acknowledged runtime writes and zero reported shield errors. The probe combines multiple pending edges into one service pass. The 31,087 nonmultiple observations count FIFO snapshots, not lost packets. Payload alignment and angle validity remain unknown.

**Interpretation and next test.** A and E1 had zero nonmultiple counts and zero bus errors. E2 adds shield traffic and small reporting overhead. The March sketch resets on nonmultiple counts. E2 tolerates remainders and resets on a failed data read. The persistent remainders predate the logged NACK, so that NACK cannot explain their onset. Repeat E2 unchanged before increasing traffic. If reproducible, log the FIFO remainder distribution, data-read stage and payload validity, then compare the same workload with only the post-init clock changed to 100 kHz. Keep the run 0D freeze and this recovered fault distinct.

Verified archive in `~/Documents/Self Balancing Bot/V1/Experiment-E2-20261228-1806/`. Raw serial SHA-256 `5172f827b7a9771dd97e872406011cd5bf8cb8c309f5730f1e818ba1b30bdcac`.
