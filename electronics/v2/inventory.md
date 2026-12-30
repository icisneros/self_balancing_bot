# V2 hardware inventory

Source is the owner's Dropbox project photo `microcontroller_inventory.HEIC`. Counts refer to packages. Contents, actual board revisions, installed firmware, headers and function await inspection. No spare standalone sensors, motor drivers or motors reported. See the [V1 electrical review](../v1/design_review.md) for the installed set.

| Photo, left to right | Qty | Label or identification | Proposed use |
|---|---:|---|---|
| Top | 1 | [Arduino Mega 2560 Rev3](https://docs.arduino.cc/resources/datasheets/A000067-datasheet.pdf), A000067, Mega Kit 9 sticker | Alternate controller for 5 V peripherals |
| Top | 2 | [Arduino Uno R3](https://docs.arduino.cc/resources/datasheets/A000066-datasheet.pdf), A000066 | Compare one with RedBoard on the same isolated GY-521 workload |
| Top | 1 | ODROID-C1+, 1 GB | Optional logging host. Leave off the robot initially |
| Top | 2 | [Teensy LC](https://www.pjrc.com/teensy/teensyLC.html), MKL26Z64 | Compact controller alternatives. Inputs lack 5 V tolerance |
| Middle | 1 | [Freescale FRDM-K64F](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-K64F), package Rev D0 | First controller candidate. Onboard accelerometer and magnetometer, no onboard gyro |
| Middle | 1 | [Freescale FRDM-STBC-AGM01](https://www.nxp.com/docs/en/supporting-information/FRDM-STBC-AGM01-QRC.pdf) | First sensor candidate. FXAS21002C gyro and FXOS8700C accelerometer/magnetometer |
| Bottom | 1 | mbed NXP LPC1768 | Alternate MCU if needed |
| Bottom | 1 | Particle Photon + SparkFun Weather Shield kit | Reserve for other projects or telemetry |

## First evaluation

1. Inspect the two Freescale boards separately, including the underside labels, headers and jumper positions. Check for previous modifications. Preserve any existing firmware of value before flashing.
2. Verify the K64F debug connection and sensor identities on USB with motor hardware disconnected. [Zephyr documents the board and timer PWM](https://docs.zephyrproject.org/latest/boards/nxp/frdm_k64f/doc/index.html). Compare actual routing with the [AGM01 schematic](https://www.nxp.com/downloads/en/schematics/FRDM-STBC-AGM01-SCH-B.pdf). Distinguish the two FXOS devices by bus and address.
3. Test stationary gyro bias, known pitch changes, sample age and bounded fault handling using raw gyro and accelerometer data. A complementary filter avoids dependence on the V1 DMP reset path. Repeat with the GY-521 separately if comparing sensors. Swapping both controller and sensor together cannot isolate a V1 fault.
4. Map two motor channels, independent disable, four encoder inputs and debug pins before committing. The [Pololu #3264](https://www.pololu.com/product/3264) encoder requires 3.5–20 V and signals up to its supply. With the existing 5 V feed, verify tolerance for each selected input or use level conversion. Keep both motors and encoders for qualification.
5. Keep the RedBoard, GY-521, HC-05 and Adafruit shield. The shield is the only available driver. Assess independent shutdown, bus separation, supply limits and current margin before deciding whether to replace it. Defer battery and switch reuse pending separate checks. No new controller or IMU purchase recommended yet.
