# V2 hardware inventory

[Rev E procurement schedule and conditions](rev_e.md#procurement-and-harness-schedule) supersede earlier planning notes below. No new components, battery or bench equipment acquired.

## Running purchase list

| Item | Quantity | Status | Checks before ordering |
|---|---|---|---|
| Robot propulsion battery | 1 | Replacement recommended, selection pending | Confirm driver voltage range, full-charge voltage, current, protection, connector polarity, size and mass. [2S choices](battery_options.md). Use the combined 77 × 38 × 20 mm envelope. Confirm cell protection. |
| Pololu S7V8F5 #2123 and solder leads | 1 regulator + wire pair | J22 VBUS net and PCB ground | Check pad identity, strain relief, load, spikes and standalone boot. |
| Littelfuse 0251003.MXL axial | 1 plus spare | 3 A provisional | Check inrush, wire limits, DC interrupt rating and fuse curve. |
| Panasonic EEU-FR1C471 | 1 | 470 µF 16 V trial | Verify space at shield terminals, polarity and braking transients. |
| LiPo balance charger with cell display, adjustable current and storage mode | 0 to buy | Owned, availability unconfirmed | Original parts list row 60 mentions an [Accucell S60](https://www.hobbyking.com/en_us/accuell-s60-ac-charger-us-plug.html). Verify pack chemistry, cell count, main and balance leads. |
| Handheld Nunchuck replacement LiPo, 1S, 3.7 V nominal, 650 mAh. Previous purchase was Cheerwing 3.7 V 650 mAh LiPo Battery (4PCS). | One cell per remote. Four-pack optional. | Needed, not ordered | Confirm case clearance, matching connector and polarity, cell protection, compatible 1S charger and remote regulation across discharge. |

The 3.3 V rating belongs to the Pro Mini logic rail. A standard [1S LiPo](https://learn.adafruit.com/adabox001/lithium-polymer-battery) reaches 4.2 V fully charged. The [DSD TECH HC-05 carrier](https://www.deshide.com/product-details_HC-05.html) specifies 3.6–6 V supply. A direct cell feed can fall below that range before the cell is empty. Keep the failed cell disconnected.

## Propulsion power decision

The owner measured 11.66 V at the output of the circa-2018 Turnigy 3S 1000 mAh 20C pack. The owner reports no visible swelling, leaks or damage. Individual cell voltages, usable capacity and load response are unknown. Recommend retiring it from propulsion duty and keeping it disconnected. No charging or load test performed.

For V2, retain the motors. The [Adafruit shield](https://learn.adafruit.com/adafruit-motor-shield-v2-for-arduino/powering-motors) has a 12 V published upper limit. A full standard 3S LiPo reaches 12.6 V. Rev E feeds both U5 and U1 from the fused rocker output. Verify recovery at the lowest intended pack voltage. Plan fused, DC-switched distribution, cell-level undervoltage protection and a separate regulated logic branch. Use a secured, current-limited bench setup before battery trials.

No adjustable DC supply, buck converter or other regulator is on hand. See the [V2 power plan](power_architecture.md) for the 2S selection and bench sequence.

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
4. Map two motor channels, four encoder inputs and debug pins before committing. The [Pololu #3264](https://www.pololu.com/product/3264) encoder requires 3.5–20 V and signals up to its supply. With the existing 5 V feed, verify tolerance for each selected input or use level conversion. Keep both motors and encoders for qualification.
5. Keep the RedBoard, GY-521, HC-05 and Adafruit shield. The shield is the only available driver. Assess firmware fault response, bus separation, supply limits and current margin before deciding whether to replace it. Defer battery and switch reuse pending separate checks. No new controller or IMU purchase recommended yet.

## Bench decision · December 29, 2026

Use the K64F and AGM01 as the V2 prototype controller and IMU. Retain the Adafruit v2.3 as a candidate, pending powered qualification. [Two 10-minute tests](../../Development/K64Probe/README.md#december-29-2026--shared-bus-comparison) reported no communication errors, including 180,414 acknowledged channel writes with the shield on the sensor bus. No motors were powered. The RedBoard and GY-521 remain comparison parts with no individual defect established.

The [separate-bus comparison](../../Development/K64Probe/README.md#december-29-2026--separate-buses) also passed for 10 minutes. Prefer I²C1 for the AGM01 and I²C0 for the shield if retained. The onboard FXOS shares I²C0. This choice separates the active sensor wiring from the motor interface. Rev C decision supersedes the earlier interlock proposal. Automatic drive safeguards are firmware-only. Retain SW1 and F1.

## Handheld power check · December 30, 2026

The owner confirmed continuity from the empty battery connector's red lead to Pro Mini RAW and handheld HC-05 VCC, with no sustained continuity to Pro Mini VCC. The black lead reaches both grounds. This resolves the radio feed question in the V1 drawing for this unit. With the cell disconnected, the FRDM J9-5 and J9-6 breadboard supply measured about 5 V at the rail, RAW and handheld radio, and 3.3 V at Pro Mini VCC. The Nunchuck remains on the regulated side. The Adafruit shield has a separate 3.3 V logic feed. Do not connect the battery while the breadboard supply is attached. This test does not qualify handheld runtime on a discharging cell.
