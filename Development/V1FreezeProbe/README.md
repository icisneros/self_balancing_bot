# V1 freeze investigation · checklist item 6

**Question for the first run:** When the robot appears to stop, are D2 interrupts still arriving, is the IMU still generating packets, and can the processor still talk to it?

The owner cannot recall whether the fault returned on battery power in March 2018. This experiment characterizes the surviving hardware. It cannot establish the historical outcome. Keep the handheld out of this investigation.

## Why start on USB

The January log reports a freeze with motor power off. The [January 5 sketch](https://github.com/icisneros/self_balancing_bot/blob/f043fea/DCMotor_and_IMU/DCMotor_and_IMU.ino#L206-L255) could wait forever at lines 218–221 for an interrupt with a cached packet count, or at 247–250 for enough bytes. Neither loop had a timeout. The January 6 rewrite removed both waits, switched D2 from rising to falling, changed FIFO handling and alternated wheel writes. The apparent improvement cannot identify which change helped. February brought renewed freezes. The [March firmware](../../electronics/v1/design_review.md#debugging-history-and-last-run-firmware) could keep printing stale pitch if D2 stopped, or stop printing entirely if a bus call blocked.

The [probe](V1FreezeProbe.ino) uses a modern DMP implementation. It counts packets without computing angles. The lost pitch remap is unnecessary for this test. It uses a 25 ms [Wire timeout](https://github.com/arduino/ArduinoCore-avr/blob/1.8.6/libraries/Wire/src/Wire.h#L52-L54) and a fallback poll after 50 ms without servicing an edge. These changes can keep the probe responsive through a fault that would have stopped older code. A clean run does not clear the original firmware.

## A · First bench run

1. Disconnect the XT60 **before connecting USB**. Leave the shield stacked, VIN jumper open, and the original IMU, encoder and HC-05 wiring intact. Keep the robot stationary. No battery, motor commands or PID. See [shield power connections](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors).
2. Upload only after deciding whether to save the current flash contents. Uploading replaces the existing sketch. Capture any original image first if needed, especially because the historical library is lost.
3. Use board Arduino Uno, Arduino AVR Boards 1.8.6, Electronic Cats MPU6050 1.4.4. Open the serial monitor at 115200 baud once and save the output. Opening the port can reset the board. Expect BOOT, WHO_AM_I=0x68, DMP status=0, READY, then one line per second. The onboard LED toggles every half second in loop.
4. Capture 15 minutes or until a fault, then another 30 seconds if possible. This is a first observation window, not a reliability threshold. Before resetting, record whether the LED is still blinking. Keep the last normal lines and first abnormal lines. Record the time of any cable changes or monitor reopenings.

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
| Both stop | Record the last line and LED state. A blocked call, lost power or stalled clock needs further measurement. Capture D2, SCL, SDA and RESET if available. |
| No READY | Record the last startup message. Investigate initialization separately. |

Times are milliseconds. age is time since last complete read (or READY), gapMax is the longest completed read gap. fifoMax counts bytes. partial counts observations of nonintegral packet counts, which can happen during a write. resets counts runtime FIFO reset attempts. fault is the last register/code, retained across successes. 0x72 is count, 0x74 data, 0x75 identity, 0 a library operation. Code 100 is a Wire timeout, 101 a short read, others are Wire transmission results. Packet counts do not validate payload contents.

## Follow-up comparisons

Keep power, wiring, duration and logging fixed. Revert to A before each single change. Repeat A after a difference to check reproducibility.

- B — Set PROBE_HZ to 100000UL if transport errors occur.
- C — Set PROBE_EDGE to RISING to compare the January 5 trigger.
- D — Set RESET_AFTER_READ to 1 to approximate the February post-read reset. This can discard pending data.
- If clean, next compare shield bus traffic with motor power still disconnected. The baseline makes no motor shield calls. Only after isolating the logic behavior should a separate, protected motor-power test be planned. The original sketch can retain motor commands indefinitely.

## Lab record

| Run | Configuration | Result |
|---|---|---|
| Build | Uno, AVR 1.8.6, MPU6050 1.4.4 | Compiled. Desktop mocks exercised normal, missing interrupt, partial packet, overflow, timeout, short read and recovery paths. |
| A | USB only, 400 kHz, falling edge, no reset after good reads | Pending hardware connection |
