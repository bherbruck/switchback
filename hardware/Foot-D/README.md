# Fixed foot D and shin D2

[Print one foot](Foot-D.3mf) at 100% scale in [Form Now Fused TPU 90A](https://now.formlabs.com/resources/tpu-90a-sls), unpolished. Confirm a roughly 26 mm ball. The file contains a single closed volume, in millimeters. Print four identical parts for a full set after checking fit. The complete assembly and the sectioned hardware are for reference only.

![Section of the actual CAD hardware and TPU](Foot-D-section.png)

## How it attaches

Use [the D2 shin](../Legs/shin-drilled.step) in 0.090 inch 5052-H32. Two transverse 3.4 mm holes are 10 mm apart, at X ±5 mm and Z −95 mm relative to the knee in the drilling schedule. The earlier bearing hole conflicts with these holes. Do not rework an already bored bearing seat. There is no bearing, pin, switch or additional pivot.

For each foot use two [M3 × 22 ISO 7380-1 button screws](https://accu-components.com/us/socket-button-screws/8285-SSB-M3-22-A4), four [ISO 7089 M3 washers](https://accu-components.com/us/metric-flat-washers/415470-HPW-M3-V1-A2) and two [ISO 4032 M3 hex nuts](https://www.aspenfasteners.com/m3-0-5-din-934-iso-4032-metric-hex-finished-nuts-a2-stainless-steel/). The second screw resists rotation. Use a washer under every head and nut to distribute clamp load.

1. Deburr the aluminum and check both holes and the bend termination. Clear all powder from the TPU slot and side holes. Check the measured stock thickness against the printed 2.60 mm slot. Confirm the part slides on without splitting or permanent distortion.
2. With both bolts removed slide the shoe onto the bottom of the shin. Align the two hole pairs. The two screws go in from opposite sides. Each head uses the smaller Ø8 pocket. Fit a washer under each head before insertion.
3. Add the second washer and nut on each Ø9.6 pocket side. Use a 2 mm hex key and 5.5 mm socket with outside diameter no greater than 8.8 mm. Tighten in alternating steps until both sides contact the web and the foot resists twisting. Avoid crushing the TPU. No installation torque has been qualified.
4. Inspect full nut engagement. The unloaded grip is 18.50 mm of foot plus two 0.50 mm washers and a 2.40 mm nut. That leaves only 0.10 mm nominal tip projection before clamping. Closing the slot onto nominal stock takes up 0.314 mm. Print variation, actual fastener length, tip chamfer and compression affect the result. Verify at least one full thread projects and that both nuts stay secure after resting and repeated low-load flexing. Stop if this requires crushing the shoe. Plain nuts have no prevailing torque. Qualify a locking method and check fastener length on the actual sample before powered use.
5. Check clearance to the floor at maximum lean. The dry nut corners extend about 1.5 mm beyond the spherical tread. Check for side strikes, slot tearing, nut pull-through and creep. Replace any damaged shoe before driving.

## Scope of checks

The [editable clamp](Clamp.sc) uses SolidCraft library screws and nuts with modeled threads. The section is a planar slice of individual exported CAD meshes. The section depicts dry geometry. The two catalog thread pairs have overlapping modeled flanks in the assembly and are classified as intended engagement by SolidCraft. This is no proof of exact helical alignment, tolerances or preload. The full robot uses cosmetic threads for performance.

[Checks](checks.json) include a 28 mm insertion sweep sampled every 0.5 mm (minimum sampled clearance 0.157 mm) and separate screw, washer and socket access cylinders in both directions. The 3MF is watertight. Four faces have corner triangles of about 22° against the exporter’s 25° quality target. The 4.7 mm central sole, through-bores and open slot allow powder removal. Form Now does not publish a TPU dimensional tolerance. Physical fit and the supplier's own print check are outstanding.

Run the SolidCraft CLI 0.75.0 command files in a scratch directory. Use print.json for the shoe, clamp.json for the shin and hardware, then access.json with --in dry2.sc for access checks. These commands write files in that directory.
