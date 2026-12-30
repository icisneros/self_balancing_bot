# V2 hardware inventory

## Running purchase list

| Item | Quantity | Status | Checks before ordering |
|---|---|---|---|
| Handheld Nunchuck replacement LiPo, 1S, 3.7 V nominal, 650 mAh. Previous purchase was Cheerwing 3.7 V 650 mAh LiPo Battery (4PCS). | One cell per remote. Four-pack optional. | Needed, not ordered | Confirm case clearance, matching connector and polarity, cell protection, compatible 1S charger and remote regulation across discharge. |

The 3.3 V rating belongs to the Pro Mini logic rail. A standard [1S LiPo](https://learn.adafruit.com/adabox001/lithium-polymer-battery) reaches 4.2 V fully charged. The [DSD TECH HC-05 carrier](https://www.deshide.com/product-details_HC-05.html) specifies 3.6–6 V supply. A direct cell feed can fall below that range before the cell is empty. Keep the failed cell disconnected.

## Available boards

Source is the owner's Dropbox project photo `microcontroller_inventory.HEIC`. Counts refer to packages. The two Freescale boards have since been photographed individually. Other package contents and functionality remain unverified. No spare standalone sensors, motor drivers or motors reported. See the [V1 electrical review](../v1/design_review.md) for the installed set.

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

## Freescale bench candidates

The owner selected replacement of the V1 controller and IMU as the V2 planning baseline. Retain the old pair for comparison. The photographs in the Dropbox project under Images/components closeups/FRDM_boards_top.HEIC and Images/components closeups/FRDM_boards_bottom.HEIC show the following.

- Blue FRDM-K64F, 700-28163 Rev D, SCH-28163 Rev E3, MK64FN1M0VLL12. OpenSDA enumerated as MBED CMSIS-DAP. Its onboard FXOS answered on I²C0 at 0x1D with identity 0xC7.
- Orange FRDM-STBC-AGM01, 700-28566 Rev B, SCH-28566 Rev C. USB scan confirmed FXOS at 0x1E and FXAS at 0x20 on I²C1 with the photographed jumpers.

See the [bench probe](../../Development/K64Probe/) for the controller and sensor tests.

## First evaluation

1. Inspect the two Freescale boards separately, including the underside labels, headers and jumper positions. Check for previous modifications. Preserve any existing firmware of value before flashing.
2. Verify the K64F debug connection and sensor identities on USB with motor hardware disconnected. [Zephyr documents the board and timer PWM](https://docs.zephyrproject.org/latest/boards/nxp/frdm_k64f/doc/index.html). Compare actual routing with the [AGM01 schematic](https://www.nxp.com/downloads/en/schematics/FRDM-STBC-AGM01-SCH-B.pdf). Distinguish the two FXOS devices by bus and address.
3. Test stationary gyro bias, known pitch changes, sample age and bounded fault handling using raw gyro and accelerometer data. A complementary filter avoids dependence on the V1 DMP reset path. Repeat with the GY-521 separately if comparing sensors. Swapping both controller and sensor together cannot isolate a V1 fault.
4. Map two motor channels, independent disable, four encoder inputs and debug pins before committing. The [Pololu #3264](https://www.pololu.com/product/3264) encoder requires 3.5–20 V and signals up to its supply. With the existing 5 V feed, verify tolerance for each selected input or use level conversion. Keep both motors and encoders for qualification.
5. Keep the RedBoard, GY-521, HC-05 and Adafruit shield. The shield is the only available driver. Assess independent shutdown, bus separation, supply limits and current margin before deciding whether to replace it. Defer battery and switch reuse pending separate checks. No new controller or IMU purchase recommended yet.

## Bench decision · December 29, 2026

Use the K64F and AGM01 as the V2 prototype controller and IMU. Retain the Adafruit v2.3 as a candidate, pending power and independent shutdown review. [Two 10-minute tests](../../Development/K64Probe/README.md#december-29-2026--shared-bus-comparison) reported no communication errors, including 180,414 acknowledged channel writes with the shield on the sensor bus. No motors were powered. The RedBoard and GY-521 remain comparison parts with no individual defect established.

The [separate-bus comparison](../../Development/K64Probe/README.md#december-29-2026--separate-buses) also passed for 10 minutes. Prefer I²C1 for the AGM01 and I²C0 for the shield if retained. The onboard FXOS shares I²C0. This choice separates the active sensor wiring from the motor interface. Independent motor shutdown remains an open design requirement.

## Handheld power check · December 30, 2026

The owner confirmed continuity from the empty battery connector's red lead to Pro Mini RAW and handheld HC-05 VCC, with no sustained continuity to Pro Mini VCC. The black lead reaches both grounds. This resolves the radio feed question in the V1 drawing for this unit. With the cell disconnected, the FRDM J9-5 and J9-6 breadboard supply measured about 5 V at the rail, RAW and handheld radio, and 3.3 V at Pro Mini VCC. The Nunchuck remains on the regulated side. The Adafruit shield has a separate 3.3 V logic feed. Do not connect the battery while the breadboard supply is attached. This test does not qualify handheld runtime on a discharging cell.
