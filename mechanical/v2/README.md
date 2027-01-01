# V2 mechanical baseline · A1-E

[Assembly](baseline/A1-E.FCStd) · [Middle STEP](baseline/Middle.step) · [Printed CAD](baseline/PrintedParts.FCStd) · [Print set and assembly notes](baseline/README.md) · [Acceptance](requirements.md) · [Bench log](prototypes/README.md)

**Use A1-E for new work.** This is the CAD baseline for the single-plane electronics chassis with the FRDM-K64F and AGM01, rotated Adafruit shield, HC-05, Pololu regulator, rocker, fuse and VM capacitor. The motor bucket is unchanged. The crown uses the [Rev E pack envelope](../../electronics/v2/rev_e.md). The assembled envelope is 173.7 wide × 70 deep × 270 high in mm. Physical qualification is open.

[Open electronics bay](baseline/OpenBay.png) · The 139 mm middle module uses a vertical fuse and lower regulator. Install the matching frame and door together.

![Closed chassis and service view](baseline/Overview.png)

## Sources and verification

- [K64F datums and NXP archive extraction](concepts/a1_k64f/README.md) · [Shield geometry](concepts/a1_three_posts/README.md) · [Regulator and bracket history](concepts/a1_retention/README.md)
- [Current generator](concepts/a1_k64f/retain.py) · [A1-E refinements](concepts/a1_k64f/revision.py) · [Compact shell and power layout](concepts/a1_k64f/compact.py) · [Build instructions](../common/README.md)
- [Mounting checks](baseline/audit.json) · [Assembly and service checks](baseline/service.json) · [Mesh manifest](baseline/manifest.json)

## Historical material

[B2 Rev 13](Rev13.md) retains the previous assembly, drawings, guide, print records and rebuild path. Its tray, shorter frame, battery stations and electronics instructions are obsolete for A1-E. The PDF drawing set and picture guide describe B2 only. The concept folders record design history. Use the files in baseline together.
