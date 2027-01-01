# A1-E · Bench log

[Build notes](../baseline/README.md) · [Samples](../baseline/samples/) · [Acceptance criteria](../requirements.md)

| Test | Record | Status |
|---|---|---|
| ControlBay | Board marking, four-post fit, J26 shell, J13 and AGM01 clearance | Open |
| RadioSeat and bridge | Board play, driver access, motor leads during extraction | Open |
| RegulatorSeat and bridge | Edge capture, rear solder clearance, tie and plug | Open |
| FuseSeat | Vertical sleeve, two bands, lead bend to the crown | Open |
| PowerSeat | Capacitor, actual terminals and wire exits, tie threading | Open |
| Full body | Seams, cover travel, straps, dummy retention, balance | Open |

The earlier log follows.

# B2 Rev 13 • Prototype plan and bench log

No physical passes are recorded. Start with the [four samples](samples/), [assembly guide](../documentation/V2_Assembly.pdf) and [acceptance criteria](../requirements.md). Record each trial, including failures, in mm, kg and seconds.

| Revision and requirement | Part, side and tool | Profile and orientation | Nominal / measured | Travel or time | Play, interference, alignment | Pass, fail or open | Next change |
|---|---|---|---|---|---|---|---|
| 12 / PWR-02 | Frame_coupon + BezelKeeper | TBD | M3 × 16 pair | Pending | Check flange and both paddle positions | Open | Test retention and release |
| 12 / ELE-01 | RigidTray_coupon + RadioBridge | TBD | M3 × 12 pair | Pending | Inspect edge contact, solder and bow | Open | Test unplugging and antenna clearance |
| 13 / DRV-01 | Both ends, front and rear, actual nut and wrench | TBD | Ø8 × 12 tool, 12 offset | Pending | 1 nominal tool-to-wall | Open | Prove insertion with motor installed |
| 13 / DRV-02–05 | Plate, retainer, hub, both drives | TBD | 5.5 nominal gearbox engagement | Pending | Shaft seating and runout | Open | Swap one side |
| 12 / INT-01–02 | Alternate middle interface sample | TBD | Seams Z 38 and 142 | Pending | Fit without forcing | Open | Test both neighboring modules |
| 13 / PWR-01 | Inert pack, two straps | TBD | Y ±30 stations | Pending | Check end-to-end sliding and strap access under the leads | Open | Decide on foam |
| 13 / FAB-03 | Cover, hatch, four crown nut slots | TBD | 0.3 edge gap, 5.8 slot | Pending | Fit without filing. Nut must not turn | Open | Adjust clearance |
| 13 / ELE, PWR, SVC | Wired mock-up, inert pack | TBD | 0.087 kg target | Pending | Harness, tray, IMU, USB and hatches | Open | Three service cycles per task |

Before a powered comparison, record the unpowered tether proof conditions, inspected load path and test outcome separately. For each release log build, gains, voltage, lean, direction, catch, saturation, recovery, settling, overshoot and any exclusions.
