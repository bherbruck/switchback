# Switchback 1.1 · hardware review

The [terrain revision](../Rim/) updates the foot, fastener recesses and base assembly. The sheet metal in this archive is unchanged.


[Open the working robot](Switchback-bare.sc) · [STEP](Switchback-bare.step) · [One TPU foot](Ball30.3mf) · [Parts](BOM.csv) · [Mounting diagram](Mounts.pdf)

![Side profile with mirrored legs](Profile.png)

The base build weighs approximately 1.591 kg in CAD. The 1.735 kg [scanner variant](Switchback-nose.sc) illustrates an optional SLAMTEC C1 envelope on a removable adapter. Only the base robot is used for the browser recovery tests. The camera, computer, harness and battery are installation envelopes. Battery restraint, strain relief, protected power distribution, actual cable lengths and thermal limits still need a physical prototype. See the parent hardware directory for supplier references and earlier revisions.

## 30 mm ball foot

![Section through the curved shin pocket](Pocket.png)

Print **one** [Ball30.3mf](Ball30.3mf) in unpolished [Formlabs SLS TPU 90A](https://now.formlabs.com/resources/tpu-90a-sls) at 100%. It contains a single watertight body, approximately 30 × 30 × 29.94 mm. The shin has R11 lower corners joined by a 2 mm flat. The mating pocket uses R11.5 corners and a 2 mm flat to leave 0.50 mm around the lower profile. The slot width remains 2.60 mm with 0.157 mm nominal clearance per side around 2.286 mm stock. The ball sits 2 mm lower than the original tread. The standalone file is translated up by 2 mm for printing. Confirm physical fit and pocket cleaning on a sample.

![Two opposed M3 screws clamp the foot](Ball.png)

1. Break exposed cut edges and remove burrs on both faces, particularly the lower arc. Do not round the clinch-hole seats. Verify the two 3.4 mm shin holes at 10 mm centers. Clean the curved pocket and bores thoroughly.
2. Slide the shoe up without screws. Check that both holes align without stretching the sole. The [insertion check](foot-checks.json) sampled 28 mm of travel in 0.5 mm increments. The CAD clearance warning threshold is 0.5 mm. The minimum measured gap remained positive throughout.
3. Fit two opposed M3 × 22 button screws with a washer at each head and nut. Use the smaller pocket for the head. See the [threaded clamp](Ball30-clamp.sc) and [hardware sources](BOM.csv). The six tool and fastener paths cleared in CAD. Only the two modeled thread pairs show interference. Check actual socket diameter against the 9.6 mm pockets.
4. Tighten evenly. The nominal unloaded stack is 18.5 mm plus two 0.5 mm washers and a 2.4 mm nut. This leaves only 0.10 mm of tip projection before compression. Closing the 0.314 mm gap still leaves less than one full 0.5 mm pitch nominally. Confirm real engagement, locking and retention before driving. Revisit screw length if needed and repeat the ground clearance check. Do not crush the TPU to force engagement.

The [rigid ground check](foot-checks.json) tips the assembly by 1° at a time with 2° azimuth steps. At 45° the worst modeled gap is 4.13 mm at the fasteners and 6.06 mm at the shin. The flange can touch near 79°. At 90° the fasteners still have only 0.36 mm of margin relative to the rubber. Compression, edge contact, slip and loose fasteners can reduce these angles. The mesh passed the independent single-volume check. This is a fit sample, pending physical testing.

## Formed aluminum

![Floor and lid patterns](Mounts.png)

Start with the [OSH Cut fabrication order](FORMING.md) and [all 22 bends](OSH-Cut-Bends.csv). Use the folded STEP models for quoting. The DXFs and bend tables use the CAD bend rules. Have the supplier recalculate developments for its tools before cutting. Dimensions are in mm.

- The [pan](Pan-form.step) uses 2.286 mm 5052-H32. The 27 rounded 8 mm slots leave 4 mm minimum ribs. The finished pan weighs 187.20 g versus 220.25 g before the vent, corner and tooling revisions, excluding the nuts themselves. Preserve continuous edges and solid lands. Verify twist, fatigue, debris and battery puncture protection. Use [Pan-cut.dxf](Pan-cut.dxf), then [drill the sixteen motor holes](Motor-drilling.csv) and [drill and tap eight M2 holes](Board-taps.csv) after forming. Pan.step shows the tapped holes as Ø2 cylinders for reference.
- The [lid](Lid.step) uses 1.6002 mm 5052-H32. Two 75 × 75 M4 squares centered at X ±52.5 fit the same bridge. The pattern follows [VESA spacing](https://www.ergotron.com/en-us/support/vesa-standard). No monitor load rating is implied. Protect the central 12 × 24 cable opening with edge trim. Check the actual plug and service loop before assembly.
- For the yokes, use the [post-form drilling table](Yoke-drilling.csv). Use two left and two right of each femur and shin, 2.286 mm 5052-H32. Each pair shares a flat shape with opposite forming hands. The side cutaways face down in stance. Follow the named L and R bend schedules viewed from their own drawing faces. Mill each 16 × 8 femur cable opening after bending. The cut DXFs precede [drilling](Leg-drilling.csv). Verify handedness against the individual formed STEP parts. Ask the shop to review square bend stops, flange end finishing and relief before cutting. Break all exposed edges, including the lid tabs. R3 arcs reshape 68 external corners across the leg returns, offset yokes, pan and lid. Bend reliefs and internal seating edges stay unchanged. Deburr thickness edges on both faces separately.
- [OSH Cut offers hardware insertion](https://www.oshcut.com/services/hardware-insertion). Request eight [S-M3-2ZI](https://catalog.pemnet.com/item/nuts-types-s-ss-cls-clss-cla-sp/self-clinching-nuts-types-s-ss-cls-clss-sp-metric/s-m3-2zi) in the floor, heads below, and eight [S-M4-2ZI](https://catalog.pemnet.com/item/nuts-types-s-ss-cls-clss-cla-sp/self-clinching-nuts-types-s-ss-cls-clss-sp-metric/s-m4-2zi) on the underside of the lid. Screws enter from the opposite face. Retain the original four side nuts. The new M3 and M4 pilot windows are 4.22–4.30 and 5.41–5.49. Nominal cuts are centered. Check with gauges and finish to size as required. Minimum center to other cut is 8.00 and 8.56 versus the catalog minima 4.8 and 6.9. Confirm actual hardness, thickness ≥1.40, stock, insertion order and press access with the vendor. The internal hole pairs accept 120 × 60 or 120 × 100 mounting rails. Limit screw protrusion under the belly.

## Optional lidar

![Scanner envelope on the front mounting square](Scanner.png)

The [C1 datasheet, page 18](https://wiki.slamtec.com/download/attachments/83066883/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf?api=v2&modificationDate=1700531479533&version=1#page=18) gives the 43 mm square mounting pattern and 4 mm insertion limit. Fit four [M2.5 × 5 socket screws](https://accu-components.com/us/metric-cap-head-screws/3961-SSCF-M2-5-5-A4) from beneath the [2.286 mm bridge](C1-bridge.step) before installing the bridge. Nominal insertion is 2.714 mm. Fit four [5 mm spacers](https://accu-components.com/us/cylindrical-spacers/1035656-HPS-8-4-3-5-AL) and four [M4 × 12 buttons](https://accu-components.com/us/socket-button-screws/8130-SSB-M4-12-A2) from above. The M2.5 heads clear the lid by 2.5 mm and the M4 tips clear the motor top by about 3.49 mm nominally. Verify the actual stack and connector routing. The CAD includes a simplified 110 g scanner envelope. The bridge can swap ends. Confirm rear cable fit separately. Remove the scanner for rollover tests. Mapping software and sensor calibration remain separate work.

## Verification

SolidCraft CLI 0.75.0 generated the editable files, flat patterns and GPU snapshots. [Geometry checks](checks.json) cover reopening the assemblies, straight and standing poses, eight additional sampled poses, and flat loops. Motion between samples and physical strength remain unverified. Use bare.json or nose.json with solidcraft-cli run in a scratch directory to regenerate the models. The corresponding -new.json runs the extra checks with --in on the generated assembly.

[Base MuJoCo model](bare.xml) · [Front payload model](nose.xml) · [Flat walk test](walk.json). The test applies 1.2 seconds of rest, four seconds of 60% forward input and 1.2 seconds of rest with the existing learned walking policy. Forces and tilt are sampled every 10 ms. Inertias come from CAD. Foot collisions use a sphere of 15 mm radius, with simplified separate shank and return boxes. The simulator omits detailed rubber deformation and hardware contacts. Use the detailed CAD plane check above for tilt clearances. The browser uses a separate trained recovery sequence, tested without the optional scanner. The bare trial XML uses the straight CAD pose as a reference. Raise the base by 2 mm at initialization relative to D2 to accommodate the new ball. The assembled CAD and STEP coordinates retain the original joint datums. Controller performance on real hardware remains unknown.
