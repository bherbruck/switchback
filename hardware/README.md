# Switchback hardware

[Revised feet and fit guide](Rim/) · [SolidCraft model](Switchback.sc) · [STEP](Switchback.step) · [Bill of materials](BOM.csv) · [Drive it](https://bherbruck.github.io/switchback/)

Use the [rounded TPU foot](Rim/Foot-30-Rim.3mf) with the handed shins in **current**. The [forming schedule](current/FORMING.md) and [bend table](current/OSH-Cut-Bends.csv) supersede all older blanks, bend rules and foot designs. Preview.3mf shows the complete robot in a simulated stance.

The 1.589 kg terrain model replaces the foot in the 1.1 engineering archive. Use [Rim](Rim/) for the revised foot and [current](current/) for the unchanged sheet metal.

## Historical design notes

The following sections document earlier builds. Use the files above for fabrication review.

* [Legs](Legs/) contains the hourglass femur and D2 shin. Form 0.090 inch 5052-H32 using the [bend schedules](Legs/shin-bends.csv). The reference is front left. Rotate the part 180° about Z for the other side and translate to its assembly position. Finish holes after forming per [Drilling.csv](Legs/Drilling.csv). Use the outline cut DXF with the drilling schedule. The drilled DXF is a separate reference and the form DXF contains annotations. Ask the fabricator to review the square termination of the shorter 85 mm flange before cutting.
* [Enclosure](Enclosure/) covers the folded motor tray and vented lid. [Yokes](Yokes/) and the [drilling schedule](After-bending.csv) cover the single-bend motor brackets. [Parts](Parts/) holds the other custom parts. Files under Legacy-J1, J1 evidence, the J1 review and S8 baseline refer to earlier versions.
* [SolidCraft CLI 0.75.0 sequence](Evidence/J4D2.json) reproduces the full assembly in a scratch directory. It writes local outputs. [Checks](Legs/verification.json) include the flat outline loops, 208 closed bodies after STEP import and ten collision-free sampled poses. See [foot checks](Foot-D/checks.json) separately for the threaded clamp.
* [MuJoCo](../live/robot.xml) uses 12 actuator axes, fixed feet and ground-contact spheres. The simulation estimate is 1595.95 g, including 55 g per motor and one 137 g battery. It retains the pre-setback inertia estimate. The 1595.44 g final CAD uses shorter flanges and cosmetic threads. The difference in total mass is about 0.51 g. Printed density, wiring, mounts and electronics remain estimates.

## Before fabrication

The motor model assumes the [12 V C018](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/). Check the actual servo revision, splines, mounting pattern and safe pilot depths on delivery. The camera and processor are mechanical placeholders. Only one driver is modeled. The battery is a keepout with mass. Its restraint, second adapter placement, harness, IMU, power conversion and protection still need design work. Use the adapters for data and design separate fused power distribution. [Waveshare](https://docs.waveshare.com/Bus_Servo_Adapter_A/FAQ) specifies a 5 A adapter maximum.

Print one trial foot and measure the clamp stack. A small side protrusion is intentional. Real traction, thread retention, TPU creep, shock loads and motor temperatures are unverified. The rear shin has effectively zero clearance during one simulated maneuver. The code is a simulator and has no hardware control path.
