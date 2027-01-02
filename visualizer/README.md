# Balance Bench

Use the V2 FreeCAD assembly to compare what the FRDM-K64F reports with what the
chassis and wheels do on the bench. The controller sends a body-to-world
quaternion and two cumulative quadrature counts. The browser applies the
quaternion at the CAD axle midpoint and rotates each wheel assembly on its
own axle. The visible wheel marks make slow rotation easy to follow.

## Run the console

From the repository root, with Node.js, Python 3.9+ and FreeCAD installed:

```sh
npm ci --prefix visualizer
python3 -m venv visualizer/.venv
visualizer/.venv/bin/python -m pip install -r visualizer/requirements.txt
sh visualizer/export_cad.sh
visualizer/.venv/bin/python visualizer/run.py
```

Open [the local console](http://127.0.0.1:8766/). Demo mode runs with no
controller connected. The server binds to loopback. Use `--port` to change
the HTTP port. Regenerate the GLB after changes to the CAD or its linked
parts. The exporter reads the saved [assembly](../mechanical/v2/baseline/assembly.FCStd)
and its linked FreeCAD files and leaves the design files intact. On other
FreeCAD installations, set `FREECAD_PYTHON` and `FREECAD_LIB` to the
FreeCAD-compatible Python executable and module directory.

## Connect the FRDM stack

The bench image uses the FRDM-K64F and FRDM-STBC-AGM01. It samples the
external FXOS8700 and FXAS21002 over I²C1, reads the two encoders on
PTC2/PTC3 and PTB2/PTB3, and sends nominal 50 Hz telemetry over
J26 OpenSDA virtual serial at 115200 8N1. The SDAUSB port carries both
SWD for loading and UART0 for telemetry.
[NXP FRDM-K64F USB setup](https://www.nxp.com/document/guide/getting-started-with-the-frdm-k64f%3ANGS-FRDM-K64F) · [Bench wiring and encoder qualification](../electronics/v2/HANDOVER.md)

1. Start in the project’s USB-only configuration with VM and motor leads
   disconnected. With the direct encoder bench harness, open the encoder
   supply bridge before connecting USB or resetting. `load_firmware.py`
   resets the target. Follow the documented GPIO and encoder power sequence
   when subsequently applying encoder power.
2. Build and load the RAM-only image with the wheel power off. Clang with ARM
   support and the Python dependencies below are required.

   ```sh
   visualizer/.venv/bin/python -m pip install -r visualizer/requirements-firmware.txt
   BENCH_PYTHON=visualizer/.venv/bin/python sh visualizer/firmware/build.sh
   visualizer/.venv/bin/python visualizer/load_firmware.py
   ```

3. Select the OpenSDA port in the console and click **Connect USB**. On
   macOS the port is usually `/dev/cu.usbmodem…`. You can also launch the
   bridge with `--serial /dev/cu.usbmodem…`. Keep the stack still until
   orientation appears. The image estimates gyro bias from 100 stationary
   samples. A reset discards the SRAM image. Load it again with the motor
   and encoder power sequence above.

If the interface shows **Awaiting frames**, check that the selected port is
the J26 virtual COM port and verify the RAM loader completed. IMU identity
or transfer errors appear in **Raw telemetry**. A stream gap freezes the
model and clears live readouts. The model updates wheel positions independently
of IMU calibration as long as USB telemetry is current.

## Verify motion and adjust frames

The body frame is right-handed, with +X forward, +Y left along the axle and
+Z up. Positive roll tips the top to the right, positive pitch tips it
forward, and positive yaw turns the nose left. The filter estimates roll and
pitch from gyro and gravity. Yaw is relative and drifts. **Zero heading**
changes the display yaw origin while preserving tilt. **Zero wheels** sets
the display count and wheel angle origin. Both leave captured values and
firmware calibration intact.

Use **Verify** to run the upright, forward tilt, right tilt, left yaw, M1
and M2 checks in order or individually. Keep drive power off and the robot
still for each baseline. Start capture before moving, then hold the final
pose or wheel position before selecting **Evaluate motion**. The checks
report the observed axes and signs and flag mixed motion, dropped telemetry,
unexpected wheel activity and invalid encoder transitions. **Firmware
preview** shows candidate entries for `frames.h` when the observations
support a consistent signed axis permutation or encoder polarity. Review the
entries before making any firmware changes. **Simulate step** runs the same
checks against synthetic input in demo mode.

1. With the wheels lifted and VM off, tip the real chassis forward and right
   separately. Check the 3D pose, pitch and roll signs, and raw gyro axes.
   Rotate the chassis left to check yaw. Look at raw acceleration on known
   faces to check the static gravity signs.
2. Mark and hand turn M1 (left) one forward revolution, then reverse. Repeat
   independently for M2 (right). The indicated wheel should move in the
   same direction. Expect approximately 1,633 counts per output revolution
   with x4 decoding. Check that the other wheel remains still and that
   invalid transitions stay at zero. The RPM shown is signed and estimated
   over about 200 ms. The acquisition polls quadrature and can miss complete
   cycles. Check the maximum polling gap and qualify counts under motor
   power before relying on the RPM.
3. If the firmware interpretation differs, edit the signed accelerometer and
   gyro permutations or encoder signs in [frames.h](firmware/frames.h),
   rebuild and reload. Each sensor permutation should be right-handed.
   The default permutations follow the CAD board mounting and assume its
   axes match each chip. Encoder forward signs and motor polarities are
   provisional. Compare these with the real stack before using them in
   control firmware.
4. Use **Export CSV** to retain the last approximately 60 seconds of received
   frames. CSV includes controller uptime, raw chip-axis counts, the
   firmware quaternion, raw signed encoder counts, measured RPM, fault
   counters and reported motor duty. The raw acceleration scale is 4096
   counts/g and the gyro scale is 16 counts/(°/s).
   [FXOS8700 datasheet](https://cache.nxp.com/docs/en/data-sheet/FXOS8700CQ.pdf) · [FXAS21002 datasheet](https://www.nxp.com/docs/en/data-sheet/FXAS21002.pdf)

## Powered motor jogs

Use a restrained, current-limited fixture with the wheels clear and an
independent physical VM cutoff. The normal Rev E harness reserves J26
for use with SW1 off. Follow its isolation and powered validation procedure
before using a fixture that keeps USB connected with motor power available.
The PCA9685 can retain outputs across an MCU reset, and I²C loss can
prevent a firmware shutdown write. Use the VM cutoff if an output persists.
[Rev E physical validation](../electronics/v2/rev_e.md#physical-validation-remaining) · [Adafruit shield power guide](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors)

With VM off, use `load_firmware.py --enable-jog` and restart the host with
`run.py --allow-jog`. Check logic and stop behavior with the motor leads
disconnected before applying fixture motor power. Select M1, M2, or both,
enter 1–30% PWM duty, and click **Arm jog**. **Forward** and **Reverse** each
request a single 350 ms pulse. Duty sets open-loop motor effort and RPM shows
measured speed. Test one motor at a time to verify lead polarity against its
encoder. Set motor command polarity in [frames.h](firmware/frames.h) if needed.

The firmware starts with full-off commands in jog mode, requires fresh upright
IMU data, and enforces a 250 ms cooldown and a local time limit for each pulse.
**Stop** and **Disarm** request full-off immediately. The browser disarms when
telemetry goes stale or the tab is hidden. The motor time limit runs on the
target if USB drops out. This is a RAM bench image with the K64 watchdog
disabled, as in the existing probe.

**Timeline** aligns the requested PWM pulse, firmware-reported duty, signed
RPM, and encoder travel with jog, acknowledgement, rejection, and stop
markers. The time axis uses the bridge's monotonic receive clock and
preserves device sample spacing within each serial read. Encoder travel is
relative to the first displayed sample. Duty is a controller report rather
than a measurement of motor voltage. Use a 5 s window to inspect a single
jog or 12 s to compare several. Older firmware still streams telemetry and
accepts the original commands. Rebuild and load the bench image to get
explicit firmware command results.

## Wire format

Little-endian telemetry starts with `BCH1` and uses
`<4s7I4f6hH2b2H` from [protocol.py](protocol.py). The unsigned fields after
the marker are uptime in ms, M1/M2 signed count bit patterns, M1/M2 invalid
counts, maximum poll gap in cycles and IMU errors. The remaining fields are
(x, y, z, w) quaternion, raw accelerometer and gyro triples, flags, applied
M1/M2 duty, a reserved field and Fletcher-16. The 12-byte host command
starts with `JOG1`, then the latest device timestamp, a motor bitmask,
signed duty and Fletcher-16. Mask and duty both zero request stop.

Telemetry flag bit 8 advertises command acknowledgements. A capable bridge
sends a 14-byte `JOG2` command with a 16-bit request ID between the timestamp
and motor mask. The firmware replies with a 14-byte `ACK2` packet containing
device uptime, the echoed request ID, an 8-bit result, an 8-bit reserved field
and Fletcher-16. Result codes are listed in [protocol.py](protocol.py).
