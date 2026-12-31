# K64F USB communication experiment

This probe runs from RAM on the owner's FRDM-K64F via OpenSDA (SDAUSB, beside SW1). It halts after recording. Reset or removal of power discards the test. No MBED volume writes, flash programming, PID, motor supply, windings or battery. Disconnect USB before changing connections. The code disables the watchdog for observation only. Do not use as a controller.

## Method

Use the photographed K64F with the [AGM01](https://www.nxp.com/docs/en/supporting-information/FRDM-STBC-AGM01-QRC.pdf) directly on the outer header rows. Keep J6 and J7 as photographed. A blue-board-only scan identified the onboard FXOS8700 at 0x1D on I²C0 (PTE24/25). With the AGM01 installed, I²C1 (PTC10/11, A5/A4) gained 0x1E (FXOS8700, ID 0xC7) and 0x20 (FXAS21002, ID 0xD7). Verify these addresses before using imu mode. Scan checks only candidate addresses. 0x300 means no ACK, not an ID. The first blue-only scan used divider 144. Later tests use 104.

Use an isolated Python environment with pyocd 0.47.0, ziglang 0.13.0 and Clang with ARM support. From repository root, with the virtual environment active, use a fresh path for each capture. The probe ID in run.py selects this board. The default ELF is /tmp/botdiag/k.elf.

```sh
sh Development/K64Probe/build.sh
python -u Development/K64Probe/run.py scan
python -u Development/K64Probe/run.py imu --seconds 600
```

Use shield mode only after confirming isolation, 3.3 V logic, GND and signal routing, and observing the PCA9685 at 0x60 on the selected bus. The Adafruit board must be separate from the V1 harness and RedBoard. Avoid stacking a 5 V configured motor shield on a 3.3 V board. The command for shared I²C1 is `python -u Development/K64Probe/run.py shield --bus 1 --motor 1 --seconds 600`. A subsequent separate-bus trial can use --motor 0 after rewiring and rescanning.

The reset clock divider read 0x00110000. Assuming nominal 20.97 MHz FEI, the [Kinetis divider](https://community.nxp.com/t5/Kinetis-Software-Development-Kit/Help-with-I2C-K64F-KSDK-2-0/td-p/492122) 104 gives about 202 kHz. This is a matched comparison on the Freescale hardware. The bus speed, sensors, packet format, MCU and firmware differ from V1. No waveform measurements were made.

Every nominal 10 ms the controller reads status plus all three axes and checks the identity of each device. The [accelerometer](https://cache.nxp.com/docs/en/data-sheet/FXOS8700CQ.pdf) and [gyro](https://www.nxp.com/docs/en/data-sheet/FXAS21002.pdf) run asynchronously at nominal 100 Hz. freshA/G count status bit 3. Fewer ready flags than polls can result from different clock rates and sample phase. ID checks cover identity registers only. The last sample each second is a spot check, not a complete data integrity test.

Shield mode sets [PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) MODE1 to 0x21 for auto-increment. It alternates groups of three FULL OFF writes to channels 8/10/9 and 13/11/12 and checks MODE1 per loop. No motor voltage or current is evaluated. writes counts successful channel transactions, not power-stage function.

A host sample reads live counters through SWD about once per second. Torn snapshots can differ by one iteration. Check sustained loop and fresh-sample progress, errors, wrongA/G, wrongMode, maximum work cycles and shield writes. firstCode packs bus/address/register/error from high to low byte. Codes 1–4 mean byte timeout, arbitration loss, NACK or busy timeout. Failed transfers have bounded waits. A host stall or power loss can still end recording. Keep raw logs.

## December 29, 2026 · Shared bus comparison

The isolated Adafruit v2.3 had the factory 5 V logic selection. The only power source was SDAUSB on the K64F. The owner connected AGM01 J9-4 (3.3 V) to the **isolated** shield's 5V header and ground to ground. The owner measured 3.3 V at that header, SDA and SCL before connecting the signals. J10-5 went to SDA and J10-6 to SCL. No VIN jumper, battery, motor leads, RedBoard or V1 peripherals. This describes the standalone logic test only. Do not tie the two voltage rails together on a powered stack.

The shield added address 0x60 on I²C1 with MODE1 initially 0x11. The combined run set MODE1 to 0x21. Both captures used the same RAM image and recorded 601 host snapshots across 600 seconds. Final counters include the short interval before the first host snapshot.

| Measurement | AGM01 alone | AGM01 + Adafruit |
|---|---:|---:|
| Data reads per sensor | 60,138 | 60,138 |
| Accelerometer ready flags | 59,959 | 59,952 |
| Gyro ready flags | 59,461 | 59,466 |
| Acknowledged FULL OFF channel writes | 0 | 180,414 |
| Reported transaction errors | 0 | 0 |
| Incorrect sensor identities | 0 | 0 |
| Incorrect MODE1 | — | 0 |
| Maximum work cycles | 31,173 | 55,700 |
| Approximate maximum work time at nominal clock | 1.49 ms | 2.66 ms |

Both runs had 98–103 loop advances between consecutive host snapshots and fresh data from both sensors in every interval. The counts support using the Freescale pair for V2 prototyping and retaining the shield for further qualification. This does not identify the V1 failure source, guarantee error-free operation or test the motor outputs under load. The shield check reads MODE1, not the channel registers.

Dropbox project archive: `Bench/V2/K64F-20261229-1752/` (baseline, source and ELF) and `shared/` (combined scan, capture, summary and checksums).

## December 29, 2026 · Separate buses

With USB disconnected, move only the two orange-board signal connections. Refer to the [AGM01 quick reference card](https://www.nxp.com/docs/en/supporting-information/FRDM-STBC-AGM01-QRC.pdf) with the board name at the bottom. Keep J5–J7, J9 power leads and Adafruit ends unchanged. Maintain the same USB-only isolation as the shared test.

| Adafruit | Shared | Separate |
|---|---|---|
| SDA | J10 pin 5 | J2 pin 9, second from bottom left |
| SCL | J10 pin 6 | J2 pin 10, bottom left |

After reconnecting SDAUSB, run the scan first. Verify the expected addresses before starting shield mode.

```sh
python -u Development/K64Probe/run.py scan --bus 1 --motor 0
python -u Development/K64Probe/run.py shield --bus 1 --motor 0 --seconds 600
```

The scan found the shield at 0x60 (MODE1 0x11) and the blue board's FXOS at 0x1D on I²C0. I²C1 retained the AGM01 FXOS at 0x1E and FXAS at 0x20, with no response from 0x60. The rebuilt RAM image matched the shared run byte for byte. Only the motor bus parameter changed for the workload.

The 601 snapshots covered 600 seconds, with 60,125 data reads per sensor, 59,958 accelerometer and 59,466 gyro ready flags, 180,375 acknowledged FULL OFF writes and zero transaction errors, wrong IDs or MODE1 mismatches. Both sensors produced fresh data in every reporting interval. Maximum observed work was 55,699 cycles (about 2.66 ms), within one cycle of the shared run. The probe performs transactions sequentially on either configuration.

Prefer separate buses for V2 prototyping to keep the motor lines separate from the active IMU. Neither run demonstrates a reliability advantage. Shared power, blocking firmware and driver shutdown still need attention. No stuck-bus injection or motor-loaded testing was performed. The scan, log, summary and manifest are in the same Dropbox archive under `split/`.

## December 29, 2026 · HC-05 powered without a link

Retained separate buses and full-off writes. DSD TECH HC-05 supply from AGM01 J9-5 (owner measured 5 V against J9-6), common ground J9-6. HC-05 TXD to J1-1 (PTC16 UART3_RX), RXD to J1-2 (PTC17, undriven by this probe). STATE and EN open. The owner saw rapid LED flashing. No pairing or AT commands. Rebuild this revision before using --hc05-idle.

```sh
sh Development/K64Probe/build.sh /tmp/botdiag/hc05idle
python -u Development/K64Probe/run.py shield --bus 1 --motor 0 --seconds 299 --hc05-idle --elf /tmp/botdiag/hc05idle/k.elf
```

The 299.013 s host capture contained 300 snapshots. The device stopped at the programmed 29,900 loop cap, so the final interval added only 14 loops. Both sensors completed 29,900 reads each, with 29,797 accelerometer and 29,570 gyro ready flags. All 89,700 channel writes were acknowledged. No reported I²C errors, incorrect IDs or MODE1 mismatches. Maximum work time was 55,705 cycles, about 2.66 ms. UART3 polled at nominal 9600 baud, RX only. No received bytes or flagged UART errors. This idle monitor cannot validate wiring, pairing or sustained traffic. Use buffered reception for the linked test. No motor power.

Verified archive in the Dropbox project under Bench/V2/HC05-idle-20261229-1943.

## December 30, 2026 · Wireless command reception

The handheld's empty battery connector received the same breadboard 5 V supply as the robot HC-05. The link LEDs blinked together and the handheld status LED was on. The Nunchuck radio link was the only command path. Keep the dead cell, drive supply and motor windings disconnected. This test receives and logs data only. No command controls an output.

Build the current source to a new directory. For example, with a fresh output path and the Python environment active:

```sh
out=$(mktemp -d /tmp/botdiag/commands.XXXXXX)
sh Development/K64Probe/build.sh "$out"
python -u Development/K64Probe/run.py shield --bus 1 --motor 0 --seconds 299 --elf "$out/k.elf" --capture-rx "$out/rx.tsv" > "$out/rx.log"
python Development/K64Probe/commands.py "$out/rx.tsv"
python Development/K64Probe/summarize.py "$out/rx.log"
```

The --capture-rx flag enables UART3 and a 4,096-entry SRAM ring. UART polling continues in I²C waits. Each TSV row contains the approximate 10 ms loop index and one byte in hex. The host drains the ring about once a second and checks for overrun. Create rx.stop beside rx.tsv to end early. Frame decoding runs on the host. The transmitter [sketch](../../nunchaku/nunchaku.ino) uses Sx,y,c,zN. No sequence number or checksum means a clean parse cannot rule out whole-frame loss or plausible substitutions.

The owner exercised all directions and C, Z and both. The second sequence confirmed Z → both → Z, then left (negative X) and up (positive Y). The first four main excursions were +Y, −Y, −X, +X, which differs from the requested left/right/up/down order. Check mapping again in the assembled grip.

Stopped after 173.018 s with 17,371 reads per sensor, 52,113 acknowledged FULL OFF writes and no reported transaction, identity, shield mode or UART errors. Maximum measured loop work was 55,927 cycles. All 12,412 bytes parsed into 1,001 frames. Button counts were 935 neither, 23 C only, 32 Z only and 11 both. X ranged from −247 to +252, Y from −275 to +246. 112 frames exceeded the intended ±255 magnitude. The final frame was S-3,24,0,0N followed by about 7.6 seconds of silence through capture end.

Before steering, calibrate and bound input, transmit periodic neutral and release state, and expire stale steering and velocity requests locally while maintaining balance on valid IMU data. Keep the independent drive shutdown path for control or sensor failure. Archive in Dropbox under Bench/V2/HC05-commands-20261230-1139.

## Dual encoder test

With SDAUSB disconnected and MBED ejected, keep both batteries, motor supply,
VIN jumper, RedBoard and all four winding leads isolated. Keep the separate
I²C buses and UART wiring above. Use the orange AGM01 card numbering.
Both blue encoder wires share J9-5 USB 5 V with the radio, both green wires
share J9-6 ground. Check the existing common splices before adding wires.
Never use the isolated Adafruit 5V header for encoder power (it carries 3.3 V).

| Motor | Factory lead | V1 jumper | AGM01 | K64F GPIO |
|---|---|---|---|---|
| M1 | Yellow A | Purple | J1-7 | PTC2 |
| M1 | White B | Grey | J1-8 | PTC3 |
| M2 | Yellow A | Yellow | J10-1 | PTB2 |
| M2 | White B | White | J10-2 | PTB3 |

For the repeat, each encoder output feeds a separate junction through 2.2 kΩ.
Each junction has its own 10 kΩ to GND. The owner measured up to 3 V before
GPIO connection. Check each junction for low near 0 V and high between 2.5
and 3.1 V while nudging the corresponding wheel. Eject and unplug before
connecting the GPIOs. Repeat the voltage checks under load. These values
depend on the encoder source resistance and apply only to this bench setup.

From the repo root in the active environment, use a fresh directory.

```sh
out=$(mktemp -d /tmp/botdiag/enc.XXXXXX)
clang -Wall -Werror Development/K64Probe/test_quadrature.c -o "$out/test" && "$out/test"
sh Development/K64Probe/build.sh "$out"
python -u Development/K64Probe/run.py shield --bus 1 --motor 0 --seconds 180 --encoders --elf "$out/k.elf" --capture-rx "$out/rx.tsv" | tee "$out/enc.log"
python Development/K64Probe/summarize.py "$out/enc.log"
```

Hold still during startup. Mark each wheel. Slowly turn M1 one forward revolution,
pause, reverse one revolution, pause, then repeat with M2. Use several seconds
per turn and at least three seconds per pause. Expect about 1,633 signed counts
in magnitude per turn, opposite signs on reversal, the idle wheel unchanged,
and zero invalid transitions or communication errors. Record forward sign
independently. The ab fields use A in bit 0 and B in bit 1. Counts are signed,
edges accumulate in either direction, invalid counts two-bit jumps. maxGapCycles
tracks the largest interval between polls. Polling can miss whole cycles even
with zero invalid transitions. This qualifies hand motion only.

### First USB capture, December 30, 2026

The owner reported turning both wheels out and back. M1 was reported during
the capture. M2 timing relative to the end of the recording is uncertain.
The handheld was off. In 180.016 seconds, 181 snapshots showed zero edges
and zero invalid transitions on both wheels. Both AB pairs read 00 throughout.
18,074 reads per sensor, 54,222 acknowledged FULL OFF writes and no reported
I²C, identity or mode errors. No received UART bytes. Maximum encoder polling
gap was 432 cycles. This run did not validate either encoder.

A subsequent 120-second SWD inspection read PCR2 and PCR3 as 0x100 and
PDDR as zero on ports B and C. Raw inputs changed on M1 B and both M2
channels, sometimes together. M1 A remained low at the sampled times.
The slow raw inspection cannot count edges. Check supply and signal
continuity before drawing conclusions. Archive in Dropbox under
Bench/V2/Encoders-20261230-1739.

With GPIO attached, the owner measured 0 V on M1 yellow, 1.52 V on M1 white
and 1.52 V on both M2 junctions. With the meter referenced to J9-6, the rail
and M1 blue measured 4.85 V, green 0 V, M1 white 2.55 V upstream and 1.52 V
downstream. The ratio agrees with 3.3/(2.2+3.3). The high level suggests
effective source resistance near (4.85−2.55) × 5.5/2.55 = 4.96 kΩ, assuming
a resistive pull-up. This is an estimate, not a measured component value.
The [K64 datasheet](https://www.nxp.com/docs/en/data-sheet/K64P144M120SF5.pdf)
specifies VIH minimum 0.7 × VDD (2.31 V at 3.3 V). Avoid the 2.2/3.3 kΩ
divider for this test. A [related Pololu model](https://forum.pololu.com/t/encoder-pull-up-resistors/23784)
uses output pull-ups but its specified value cannot be assumed for these units.

### USB repeat with 10 kΩ to ground

The owner confirmed all four channels switched near 0 V and 2.5–3.1 V with
GPIOs attached. Same RAM image as the zero-count test, 2.2 kΩ series and
10 kΩ to ground. The measured change supports divider loading as the cause
of the first failure. No motor power or wireless command test.

| Wheel | First movement | Return | Total valid edges | Invalid | Other wheel edges during motion |
|---|---:|---:|---:|---:|---:|
| M1 | +1488 | −1648 | 3462 | 0 | 0 |
| M2 | −1488 | +1600 | 3528 | 0 | 0 |

180.016 s, 181 samples, 18,069 accel and 18,068 gyro reads, 54,204 acknowledged
FULL OFF writes, zero reported I²C, identity or mode errors. Max poll gap 459
cycles. Signed travel and total edges differ because both directions were
recorded within individual movements. This can reflect hand motion, backlash
or signal chatter. The first excursions were about 9% below nominal. Do not
calibrate from this run. Archive in Bench/V2/Encoders-10k-2-20261230-1807.

### December 31, 2026 — direct inputs with delayed encoder power

USB only, same orange header mapping and split buses, no dividers. Both blue
wires shared a dedicated removable bridge to J9-5, greens to J9-6. Bridge
open during reset and RAM load. Verified PCR2/3 = 0x100 and PDDR = 0 on
B and C, then applied encoder power (4.85 V measured). The archived firmware
waited in RAM and resampled AB on release without another reset. Remove the
bridge before any reset or USB disconnection. The normal run.py resets the
target and must not be used with these encoders powered directly.

| Wheel | First direction | Return | Valid edges | Invalid | Final count |
|---|---:|---:|---:|---:|---:|
| M1 | +4888 | −4880 | 10110 | 0 | +8 |
| M2 | −4826 | +4850 | 9836 | 0 | +24 |

Split at maximum sampled displacement. Assuming three revolutions per leg,
each was within 1.5% of 4899 counts. Opposing steps within legs remain
unexplained. No simultaneous wheel activity in any one-second interval,
no edges over the last 55 s. 181 snapshots, 180.016 s, 18087 reads per
sensor, 54261 acknowledged FULL OFF writes, zero reported bus, ID, mode or
UART errors. Max polling gap 463 cycles. This supports direct hand counting
with sequenced power only. Retain the divider fallback pending startup,
shutdown and motor-noise qualification. See Bench/V2/Encoders-direct-20261231-1356
for the gated source, ELF, host scripts, wiring, logs and analysis.
