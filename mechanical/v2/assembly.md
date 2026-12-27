# B2 Rev 13 assembly and service

[Picture guide, 21 steps](documentation/V2_Assembly.pdf) · [Engineering sheets](drawings/V2_Engineering.pdf) · [Fit samples](prototypes/samples/) · [Bench log](prototypes/README.md)

Use mm and the installed coordinates on sheet 01. Disconnect power before service. Start with the coupons and a dummy pack. Record measured fits, including failures.

The picture guide leaves out wiring. It fits the wheels after the crown, so the robot stands flat while you work. The set screws stay reachable from above.

## Drive and frame

Slide an M3 nut into each of the four saddle slots, from the center of the tub. Align the header exits and motor plate holes before seating the motors. Fit plate 02 on +Y and 03 on −Y. With the tub open, lower an Ø8 × 12 socket 12 inboard from the nut and slide it outward to |Y| = 62.5. A direct drop can hit the flange. Use four M3 × 8 screws into the gearboxes and four M3 × 12 through the tub with loose nuts. Check the actual nut and wrench at both ends before mounting the hubs.

![Motor retainer and battery straps](documentation/Retention.png)

Connect the encoder leads, then lower the retainer 11 over both motors. Fit four M3 × 12 screws from above. The heads sit below the cap feet. The bore leaves 0.3 around each motor can, so the face screws set the shaft position. Do not use the cap to pull a motor into line.

Tighten each hub set screw on the shaft flat. Fix each wheel with two 4-40 pan heads. The modeled 3/8 length ends flush with the back of the hub. Check your screws clear the motor screw heads, then confirm free rotation.

Seat the keyed lower and upper seams at Z = 38 and 142. Use the fastening schedule on sheet 11. Check the keys independently of screw tension. The two covers and tray can be released separately.

## Switch and radio

![Rocker and radio retention](documentation/Mounts.png)

- With the tray out, insert the rocker from +Y, O toward the wheels. Center the keeper over the paddle with the chamfer outward. Install M3 × 16 screws at Z = 82 and 116. Hold both nuts through the front. The modeled bezel depth is 2.9812. Measure the actual flange and check both positions, finger clearance and retention. Do not force a proud switch.
- On the bench, seat the radio with pins down on the tray lands and toe. Fit the bridge from +X with the flat face out. Insert M3 × 12 screws from the rear at Y = 20.5 and 44.5, Z = 68.5. Plug in from below. Check the nominal 0.4 module gap, solder tails, antenna clearance and PCB bow.
- Each keeper and bridge screw uses two Ø7 × 0.5 washers and a loose 5.5 AF × 2.4 nut. Nominal thread projection is 0.6 at the keeper and 0.4 at the bridge. Verify actual engagement.

Seat the board stack and IMU on the tray. Align the locators before fitting the three rear screws. Check USB access and pin clearance with real headers. For service remove the middle cover, unplug and park leads, then withdraw the tray along +X. In the service report, stops and blocked motion describe intentional retention. The simulation omits wire bends.

## Battery and harness

![Cable opening section](documentation/CablePort.png)

Load a nut into each of the four crown side slots before fitting its screw. The slot stops the nut turning. No washers are used here. Thread one strap behind the bridge at Y = −30 and one at Y = +30, then seat the pack on the floor ribs. Run the +Y strap under the leads. Stations at Y = ±10 take extra straps. Add foam as needed. Use crown 09 and hatch 10 together. The 106 × 13 passage with R2.5 corners extends from X = 5 to 18 and Y = −53 to +53. The CAD probe spans Z = 135 to 147.5 with only FromPack and the straps excluded. Each strap covers the rear 1.5 of the opening over its 12 width.

Inspect the 5 high front rail for flex and the printed edges for abrasion. Check the harness bend and pull relief with a dummy pack. Slide the hatch without catching wires. For exchange remove the two hatch screws and release both straps. The nuts can slide out sideways once their screws are removed. Keep the structural seams fastened.
