# Switchback hardware

Start with [Switchback.sc](Switchback.sc) in SolidCraft. This is the J1 joint revision of design iteration S8. It reopened with 183 bodies in SolidCraft CLI 0.75.0. The [live motion](https://bherbruck.github.io/switchback/) runs separately in MuJoCo.

## From CAD to simulation

1. A coding agent generated the assembly with SolidCraft commands. [J1.json](Evidence/J1.json) records the parameters, sheet operations, bolts, materials, joint axes and initial pose. Work in an empty directory if replaying commands because the save step replaces J1.sc.
2. The agent exported a reference-pose assembly, calculated mass properties and checked selected poses, driver paths and insertion directions. See [Evidence](Evidence) for commands and results. The checks sample motion and exclude wiring.
3. MuJoCo uses joint axes, mass properties and simplified collision proxies. The browser renders the detailed geometry from the SolidCraft assembly. The [current flat model](../live/robot.xml) includes all four revised motor mounts.

## Fabrication references

- [BOM](BOM.csv) and [body register](register.csv) cover purchased part envelopes, materials and sourcing. Stock and prices can change.
- [Enclosure](Enclosure) contains the motor tray and access lid blanks, bend schedules and the lid drilling schedule.
- [Yokes](Yokes) contains four bracket blanks, formed and drilled STEP geometry, bend tables and cutting DXFs. Read the [joint review](https://bherbruck.github.io/switchback/joints.html) and [drilling schedule](After-bending.csv) before quoting. Use the cut DXFs for outlines. Form DXFs include bend annotations.
- [Parts](Parts) contains the other custom STEP parts in assembly coordinates.
- [Baseline notes](S8-baseline.md) describe earlier electronics, assembly and supply decisions. J1 supersedes the original yokes and the fasteners for those mounts.

## What remains

Verify actual servo threads, screw lengths, wire paths, bend squareness, toe compliance and strength under repeated impacts. The current screw geometry is an envelope. The camera and controller are represented mechanically. Power is tethered, with no onboard battery included. Nothing in this repository commands physical hardware.
