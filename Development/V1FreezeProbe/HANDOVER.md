# Self-balancing bot V1 handover

**December 29 update supersedes the bench state and proposed next steps below.** [Checked FIFO trial results](README.md#checked-fifo-trial--december-29-2026-pst). Control caught a short USER_CTRL read. Reset runs caught a readback mismatch and a separate timeout episode involving both devices. No permanent stall. Stop routine reproduction and inventory parts for V2. FIFO_TRIAL=1 remains installed, zero output. Recorder closed and USB disconnection requested. Reconfirm physical isolation before any further work. See the Dropbox project under `Bench/V1/FIFO-20261229-1620/` for all four captures.

**Checkpoint after the December 28, 2026 bench session, Pacific time.** This file is intended to be pasted or uploaded into a fresh ChatGPT or Codex session. Paths refer to Ivan’s Mac. A chat without local file access can use the findings below and request the relevant files as attachments.

## Start here

Ivan is investigating why his 2017–18 self-balancing robot froze before redesigning V2 electronics. He prefers open-source tools, wants the historical design preserved with its flaws, and wants conclusions supported by the actual parts and experiments. He handles physical wiring, power, LEDs and multimeter measurements. A session with local access can prepare firmware, capture telemetry and analyze results. The handheld remote is deferred.

**The robot is disassembled, flat on the bench and powered off.** Ivan disconnected USB after the final capture. No test is running. The installed firmware is E2.2 with buffered telemetry and a 100 kHz runtime clock. It is a zero-output diagnostic sketch with no balancing controller. The next session can start offline. No further test has been requested yet.

**Strongest finding.** In two 400 kHz runs using blocking serial output, decoded IMU quaternions became implausible while interrupts and reads kept advancing. Both 15-minute runs with buffered output had zero failed quaternion checks. This strongly implicates service timing in the probe’s data-quality failure. The resident firmware’s mid-run loss of angle updates, intermittent IMU startup timeouts and a USB receive failure remain distinct observations. We have not proved one common cause or resolved motor-loaded operation. Keep checklist item 6 open.

## Where to find the evidence

### Repository

Root on this Mac is `/Users/ivancisneros/repositories/self_balancing_bot`. Paths in this section are relative to that root. At handover, branch `master` was at `d1e738f`. **The working tree contains later uncommitted work.** Run `git status --short` and inspect the files on disk before relying on HEAD. Preserve local edits and untracked files. A fresh clone alone will miss this checkpoint.

| Read in order | What it contains |
|---|---|
| [Development/V1FreezeProbe/README.md](README.md) | Bench protocol, wiring, build flags and chronological lab record. Read the final controlled reversal and 100 kHz sections first. Earlier “next” recommendations are historical. |
| [electronics/v1/design_review.md](../../electronics/v1/design_review.md) | Numbered implementation checklist, commit timeline, electrical risks, evidence links, firmware comparison and clock analysis. Ten items settled, 6 active, 11 deferred. Preserve the IDs. |
| [electronics/v1/README.md](../../electronics/v1/README.md) | Handwritten page and workbook row cross-reference, reconstruction decisions, confirmed harness. |
| [electronics/v1/self_balancing_bot_v1.kicad_pro](../../electronics/v1/self_balancing_bot_v1.kicad_pro) and [PDF export](../../electronics/v1/exports/electrical_schematics.pdf) | KiCad 10 module-level capture. Keep the entire directory, including the root schematic, power, control, motor and remote sheets, symbol table and local library. Temporary diagnostic LEDs are separate. |
| [Development/V1FreezeProbe/V1FreezeProbe.ino](V1FreezeProbe.ino), [E21.h](E21.h), [ReportBuffer.h](ReportBuffer.h) | Compile-time experiment variants, interrupt counters, FIFO reads, checked shield writes, norm screening, EEPROM and buffered serial output. |
| [analyze_e21.py](analyze_e21.py) and [analyze_trace.py](analyze_trace.py) in the probe directory | Host analysis of E2.1/E2.2 summary captures and the earlier per-read trace respectively. Neither captures live serial. |
| [DCMotor_and_IMU/DCMotor_and_IMU.ino](../../DCMotor_and_IMU/DCMotor_and_IMU.ino) and [simulator/](../../simulator/) | Later, untested balance changes and desktop simulation. Simulation can check logic but cannot establish electrical or bus timing behavior. |

The owner identified **`fc81b882c3679e66e768e045501e43e15bc1335f` (March 11, 2018)** as the last-run source. Inspect without changing the working tree.

```sh
cd /Users/ivancisneros/repositories/self_balancing_bot
git status --short
git show fc81b882c3679e66e768e045501e43e15bc1335f:DCMotor_and_IMU/DCMotor_and_IMU.ino
git log --format=fuller fc81b88 -- DCMotor_and_IMU
```

The working sketch includes later changes from `d0a8ff2`. The original modified `MPU6050_6Axis_MotionApps20.h`, including its pitch remap, and exact library versions were lost. The surviving flash agrees with the historical sketch’s behavior. An exact source rebuild has not been established. The modern probe checks packet delivery and quaternion magnitude independently of that remap.

### Original materials outside Git

Verified Dropbox root is `/Users/ivancisneros/Library/CloudStorage/Dropbox/Projects/PostGrad Projects/Self Balancing Bot Project`. Use this path even if another workspace listing puts the project under “Academic And Internship Projects.”

- `Documents/Original_Design_Notes.pdf` contains chronological handwritten scans. Electronics are indexed in the schematic README. Pages 32–37 are especially useful for final wiring and debugging.
- `Documents/parts_list.xlsx` identifies actual purchased parts. `Datasheets/` includes `Redboardv1.pdf`, `adafruit-motor-shield-v2.3-pinout.jpg`, battery and switch information. The local gearmotor dimension drawing does not establish encoder pinout.
- `Images/Final Product/disassembled/` contains `battery_connector.jpeg`, `IMU_orientation.jpeg` and wiring photos. Prefer owner-confirmed continuity and harness traces over ambiguous sketches.

### Bench archives outside Git

Root is `/Users/ivancisneros/Library/CloudStorage/Dropbox/Projects/PostGrad Projects/Self Balancing Bot Project/Bench/V1/`. All 18 SHA256SUMS manifests passed verification after consolidation in Dropbox. Run `shasum -a 256 -c SHA256SUMS` inside the relevant directory. A manifest covers only the files it lists.

| Directory | Contents |
|---|---|
| `Experiment-0-20261228-1558/` | Two matching 32,768-byte resident flash dumps, original logs, `Repeat-0C/` and `Running-0D/1/serial.tsv`. Preserve these originals. The full dumps include the boot region and are unsuitable as ordinary sketch uploads. |
| `Experiment-A-20261228-1729/`, `Experiment-E1-20261228-1748/` | IMU baseline and shield initialization only. |
| `Experiment-E2-20261228-1806/`, `Experiment-E2-R1-20261228-1821/` | Alternating zero-output writes, first failure and repeat. R1’s short `preflight/` capture was excluded due to stale pre-boot text. |
| `Experiment-E2-Trace-20261228-1839/` | Higher-volume per-read trace cut short by USB trouble. |
| `Experiment-E21-20261228-1913/`, `Experiment-E22-20261228-1919/` | Original blocking and buffered builds, analyses and captures. E21 also contains `before.bin`, the verified pre-experiment EEPROM backup, and the read-only sketch. Use the archived E21 hex for an exact reversal. |
| `Reversal-20261228-1938/` | `blocking/` and `buffered/` repeat runs, `slow/` and `slow-retry/` failed startups, `slow-cold/` successful runtime after USB power cycle. `sequence.sh` performs hardware uploads and depends on temporary paths. Read before use. `startup.py` summarizes failed starts. |
| `FIFO-20261229-1620/` | Checked FIFO control, failed startup, warm restart and retry. |

Look for `serial.raw`, timestamped `serial.tsv`, `timeline.txt`, `analysis.txt`, `summary.txt`, `build.txt`, `capture.py`, source and hex files as applicable. Timestamps are host receipt times. Device milliseconds are relative to boot. The Mac can deliver stale text before BOOT. Count only the new session after READY, and inspect FAIL lines separately. Never reuse a capture directory for a new run.

## Hardware and limits

The as-built robot used a switched Turnigy 3S pack through XT60 to the Adafruit Motor Shield v2.3 power input and onward to wires soldered to the removed SparkFun RedBoard barrel-jack pads. The proposed boost-buck was absent on the last run. The earlier 14.26 V trial belongs to February. No installed battery protection, fuse, low-voltage cutoff or added motor suppression capacitors. The two Pololu #3264 motors had matching chassis-relative forward direction. The design review covers driver current margin, switching, pull-ups and shared supply concerns. None of the USB tests evaluates motor current, braking, brush noise or pack sag.

**For further USB-only work**, confirm the XT60, all four motor winding leads and RedBoard jack-pad leads are disconnected and insulated, shield VIN jumper absent, assembly flat and stationary. Keep the shield, IMU, encoders and HC-05 connected as before. Disconnect power before changing wiring. Do not power motors from USB or introduce the unprotected pack. Powered testing needs its own protected and mechanically secured plan.

| Connection | As traced |
|---|---|
| Kootek GY-521 MPU6050 | Shield 3.3 V header, GND, A4 SDA, A5 SCL, D2 INT. AD0 has no external wire and measured about 4.7 kΩ to GND. Address 0x68. Shield address 0x60. |
| Encoder leads | M1 white D9, yellow D8. M2 white D4, yellow D5. Both green leads share GND and both blue leads share 5 V with the HC-05 supply. The March controller used neither encoder feedback nor remote commands. |
| Temporary four-LED panel | D6 HEART, D7 IRQ, D12 DATA, **D3 FAULT**. Each drives a red LED through its own 1 kΩ resistor to common GND. No panel 5 V jumper. A0–A3 lack headers. No button or pot installed. Leave RST and D2 free of panel loads. |

HEART toggles every 500 ms. With HEART blinking, IRQ and DATA show an edge or completed read in the last 250 ms. DATA can stay on with unusable orientation data. E2.1 onward flashes the first fault in groups every four seconds. Codes 1–7 mean IMU/library transaction, shield write, FIFO reset, missing edge, stale data, quaternion check and incomplete setup. One flash is easy to miss.

**All four reserved EEPROM slots are occupied.** The final boot reported `slot=-1` and recovered two code-6 events and two code-1 events. Future first faults remain in RAM and telemetry unless storage is deliberately managed. Do not erase existing records casually. The four decoded records are in the final boot log.

Ivan has a multimeter, breadboard, jumper wires, resistors, LEDs, potentiometers and capacitors. No scope, bench PSU or alternate USB cable was available. On USB the RedBoard 5 V and RESET measured 4.40 V, VIN 4.03 V, HC-05 VCC 4.40 V and IMU VCC 3.31 V. SDA/SCL fluctuated in operation and read about 3.54 V when idle or stalled. D2 at 0 V on a meter cannot exclude brief pulses. The low supply and pull-up arrangement remain open concerns. Steady readings cannot rule out transients.

## What the experiments established

Earlier commits report startup hangs after integration, a January freeze without motor power, several simultaneous firmware changes and renewed trouble during higher-voltage testing. March used a falling-edge D2 flag, FIFO resets including after successful decoding, alternating motor updates and independent 20 ms telemetry. Static examination of the preserved flash suggests shield setup returned I²C to 100 kHz after the initial 400 kHz request. Modern shield initialization demonstrably changed the configured clock that way. These are register settings, not scope measurements.

| Run | Main observation |
|---|---|
| Resident 0 and 0C | Two starts went silent after `Joining I2C bus...`. Other starts reached telemetry. |
| Resident 0D | At +387.697 s the interrupt-driven out-of-bounds messages stopped. The loop printed 25,625 identical telemetry lines over another 512 s. Numerous FIFO resets occurred earlier. The owner was hands-off. This was a loss of angle updates while the CPU continued running. No independent edge or FIFO counters existed. |
| A and E1 | Separate 15-minute runs at 400 kHz. IMU-only and shield-init-only probes sustained about 100 reads/s without irregular counts or reported bus errors. No quaternion screening yet. |
| E2 and repeat | Added alternating M1/M2 zero-speed and RELEASE writes. Sustained FIFO counts not divisible by 42 began around +167 s and +509 s. Only the first run had an IMU address NACK during FIFO access at +475 s. Reads recovered. |
| E2 trace | Telemetry stopped after 22.56 s. macOS logged an FT231X USB transaction error 11 ms later. HEART blinked, IRQ and DATA were on and FAULT was latched. The fault reason was lost. This prompted onboard statistics and persistent first-fault logging. |
| E2.1 blocking, 400 kHz | First failed norm at +77 s, FIFO 58 bytes. 6,086 of 13,819 reads failed. Repeat failed at +26 s, FIFO 84 bytes, 6,072 of 8,710 failed. Neither run reported a bus error. Both continued for 60 seconds after detection. |
| E2.2 buffered, 400 kHz | Two full 15-minute runs, each with 90,117 passing reads and zero nonmultiple counts. Peak FIFO 42 bytes. Longest read gap fell from 31 to 15 ms. |
| E2.2 buffered, 100 kHz runtime | Two startup WHO_AM_I timeouts occurred at **400 kHz before the clock change**. A full USB power cycle followed by serial open succeeded. 83,202 passing reads, zero irregular counts or reported bus errors, 21 ms peak gap. Owner stopped at 13 min 51 s. |

Each DMP packet is 42 bytes, read in 28- and 14-byte transactions. The current probe uses a 25 ms Wire timeout and fallback polling after 50 ms. E2 onward issues checked shield writes after each interrupt-driven service. The probe omits PID, motor power and the original angle remap. It does not reproduce every March reset condition.

E2.1 screens quaternion magnitude against 0.98–1.02 using Q14 words at offsets 0, 4, 8 and 12. Most reads from persistent nonzero remainders failed. Crucially, the blocking repeat first failed on the **second packet from an 84-byte snapshot**. Divisibility alone is insufficient. A passing magnitude cannot establish correct axes, freshness or packet alignment. The first failures came 25 and 22 ms after report timestamps. Buffering substantially reduced service delays. This supports a timing contribution but does not explain precisely how bytes or alignment changed.

## Practical restart and recommended next work

1. Review the last three sections of the lab record and the separate startup logs. Keep the original stale-angle event, invalid data, startup failure and host USB failure separate. Examine the old and modern FIFO read/reset paths offline before making more hardware changes.
2. A useful next experiment is a **matched buffered E2.2 delay test**. At fixed 400 kHz, introduce a bounded, logged service delay at known times while preserving interrupt counting. Record FIFO counts immediately before and after, packet index, validity and recovery. Compare to a no-delay control. This is a proposal, not a completed experiment. The optional button/pot stress mode in the README requires hardware changes and is not installed.
3. Investigate startup separately with repeated warm resets versus full power cycles, initialization timing and bounded identity-read retries. The successful power cycle is one observation. For the historical freeze, compare event servicing and FIFO recovery against the March behavior under bounded instrumentation. Defer E3 and powered testing until they answer a specific remaining question.
4. Preserve nonblocking telemetry, bounded I²C access, data age and plausibility checks as V2 candidates. A future controller should reject implausible or stale orientation and enter a safe motor state. The probe has not validated a moving robot. Update the running lab record and checklist item 6 with new evidence.

### Build and capture details

Arduino Uno FQBN `arduino:avr:uno`, Arduino AVR Boards 1.8.6, Electronic Cats MPU6050 1.4.4, Adafruit Motor Shield V2 Library 1.1.4 and Adafruit BusIO 1.17.4. Temporary tooling existed at `/tmp/botdiag/arduino-cli` with `data/`, `downloads/` and `user/` as ARDUINO_DIRECTORIES_DATA, ARDUINO_DIRECTORIES_DOWNLOADS and ARDUINO_DIRECTORIES_USER. Temporary files may disappear. Recreate from the pinned versions and archives if necessary.

The last build can be compiled from the repo root with the configured CLI. This command does not upload.

```sh
arduino-cli compile --fqbn arduino:avr:uno \
  --build-property 'compiler.cpp.extra_flags=-DSHIELD_ALTERNATE=1 -DE21=1 -DE22=1 -DPOST_SHIELD_HZ=100000UL' \
  Development/V1FreezeProbe
```

Omit only `-DPOST_SHIELD_HZ=100000UL` for buffered 400 kHz. Compiling without experiment flags selects A. Use archived binaries for exact historical probe repeats. The original blocking build changed slightly when shared printing code was refactored.

The last Mac port was `/dev/cu.usbserial-DA011FGK` (FT231X, 115200 baud). Recheck identity and availability. Opening the port can reset the AVR while leaving the IMU powered. Keep one reader open during a test. Do not reopen just to inspect a stall. Verify the LED pattern and preserve logs first. Use a fresh directory, adapt the archived recorder’s hardcoded port if needed, and check BOOT, PREVIOUS, slot, WHO_AM_I, DMP status, runHz and READY. Record 15 minutes or 60 seconds beyond first fault when appropriate. Startup failures without READY need separate analysis. Preserve exact source, hex, build flags, raw bytes, timestamped logs and checksums. Avoid overwriting or silently discarding failed attempts.
