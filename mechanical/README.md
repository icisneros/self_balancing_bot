# Mechanical design

| Design | Start here | CAD | A3 drawings |
|---|---|---|---|
| V1 | [Reconstruction](v1/README.md) · [Known collisions](v1/verification.md) | [Full assembly](v1/assembly/V1_Full.FCStd) | [9 sheets](v1/drawings/V1_Engineering.pdf) |
| V2 | [B2 Rev 13](v2/README.md) · [Picture guide](v2/documentation/V2_Assembly.pdf) · [Print set](v2/stl_files/README.md) · [Bench log](v2/prototypes/README.md) | [Standalone assembly](v2/assembly/B2_Service.FCStd) | [13 sheets](v2/drawings/V2_Engineering.pdf) |

V1 preserves the original motor nut interference. V2 is a prototype pending physical tests.

[Build, verify or package either design](common/README.md). Each version needs only its own directory and `common/`.

Dimensions use mm and mass uses kg. Convert lengths to meters for simulator fields ending in `_m`. The axle midpoint is the origin. +X points forward, +Y left toward the switch and +Z up.
