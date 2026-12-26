# V1 reconstruction

[Full assembly](assembly/V1_Full.FCStd) · [Chassis](assembly/V1_Chassis.FCStd) · [Drivetrain](assembly/V1_Drivetrain.FCStd) · [Electronics](assembly/V1_Electronics.FCStd) · [Verification](verification.md)

**Keep the original nut interference.** The saved geometry represents the untrimmed prints. The owner recalls hand fitting the base, but the amount removed is unknown.

Open the full model with `assembly/` beside `parts/`. FreeCAD resolves relative links across both directories. Set Separation, HubOutset and TopOffset to zero for the audited configuration. The [mesh reference](reference/V1_Reference.FCStd) supplies the independent surface comparison.

![Installed chassis and drivetrain](assembly/V1_Drivetrain.png)

## Source selection

The [source meshes](source/stl/) are Motor Mount v2, bottom_v3 v50, torso_v1_extended_19mm and top_v3 v3. “v2” in the motor mount filename belongs to V1. [Original Fusion model](source/fusion/Motor%20Mount.f3d) · [Fastener evidence](source/fasteners/) · [Shared hardware](../common/source/).

Use the 34–47 encoder model for the 34:1 motor. The gearbox faces seat at Y = ±65. The inferred lead direction is up. Hub faces sit flush with the shaft ends and contact raised markings on the wheel webs. Increasing HubOutset reduces shaft engagement. Wheel fixing screws and set screws require physical checks.

## Engineering drawings · Rev A

[Combined PDF](drawings/V1_Engineering.pdf) · [FreeCAD TechDraw](drawings/V1_Drawings.FCStd)

Sheets 01–02 show the installed and exploded chassis. Sheets 03–06 detail the motor plate, bottom, torso and cap. Sheets 07–09 cover interfaces, fastener coordinates and assembly. The drawings predate the populated electronics and full hardware audit.

## Rebuild

Use [the isolated runner](../common/README.md) with `v1 rebuild`. It builds the reference, printed solids and chassis links, then installs the drive, battery, foam, electronics, rocker, power hardware and wiring. Earlier stages replace downstream work. Use `v1 verify` to check a saved set, or `v1 release` for portable full and engineering ZIPs.

The archived Rev A package contains different serialized versions of MotorMount, Top and V1_Chassis. The five assembled solids match the saved model in placement, bounds, area and volume. The original issue remains in Git at `490327e`.
