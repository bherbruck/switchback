# OSH Cut forming and finishing schedule

Use the [bend table](OSH-Cut-Bends.csv) and individual formed STEP files. Coordinates in each bend schedule refer to its own millimeter DXF. Keep the formed outside dimensions and shaft datums fixed if the supplier adjusts tooling.

## Stock and tooling

The [live OSH Cut sheet catalog](https://app.oshcut.com/catalog/sheet) was checked under 5052 H32 Aluminum, Formable for both thicknesses. These are the smallest available inside radii for 90° bends on each sheet. Use K = 0.400. The [material guide](https://www.oshcut.com/materialdetails/aluminum-5052-h32) explains the flange support region.

| Stock | ID | Thickness | Inside radius | Neutral arc length | Computed deduction | OSH catalog deduction | Minimum support |
|---|---|---|---|---|---|---|---|
| Pan, yokes and links | 120 | 0.090 in / 2.286 mm | 0.058 in / 1.4732 mm | 3.75043 mm | 3.76797 mm | 0.148 in | 0.313 in / 7.9502 mm |
| Lid | 14 | 0.063 in / 1.6002 mm | 0.039 in / 0.9906 mm | 2.56147 mm | 2.62013 mm | 0.103 in | 0.225 in / 5.715 mm |

The CAD uses the neutral arc formula π(R + Kt)/2. Deduction equals twice the outside radius minus the arc length. Both calculations match the OSH Cut table when rounded to 0.001 inch. The 18 rows cover 22 bends after accounting for two of each handed leg link. All angles are 90°. The 10.5 mm leg returns have 8.616 mm available from bend center on the straight run, 0.666 mm beyond minimum. The 3 mm rounds reduce local support near each end. Ask OSH Cut to check the ends and bend sequence with its tooling. No continuous full-length support claim is made. The quarter-circle corners on the leg returns, yokes, lid and pan are cut into the outlines. No bends were added for edge finishing.

## Fabrication order

1. Use Pan-form.step, Lid.step, the four yoke -formed.step files and two each of the four handed link -formed.step files for forming. The corresponding DXFs are cut-only references. Nominal bend lines and directions are separate. Never cut the bend lines. Keep the protective liner and cosmetic side consistent with the indicated hand. Dress external cut edges on both faces and around cables. Avoid rounding PEM hole seats. Get a first article to check burrs, return shape, motor access, side tab fit and the battery clearance.
2. Use the OSH Cut [hardware insertion service](https://www.oshcut.com/services/hardware-insertion). The read-only OSH Cut catalog listed S-M3-2ZI on sheet 120, S-M4-2ZI on sheet 14 and S-M3-0ZI for the four original side locations. For the new M3/M4 parts the overlapping OSH and PEM hole limits are about 4.220–4.277 and 5.410–5.476 mm. Gauge actual sizes. Press floor and lid nuts from below and side nuts from inside. Ask OSH Cut to select press order and verify die access, sheet hardness, thread protection and clearance around vents before committing.
3. After forming, finish the pan per [motor drilling](Motor-drilling.csv) and [board taps](Board-taps.csv). The lower motor holes would clip the preferred die support zone. All 16 are deferred to keep the array in one drilling fixture. The two motor walls face opposite directions. Measure Z upward from the outside bottom. Use the outside wall edges and shaft-center gauge to verify mounting alignment before committing a batch.
4. Use [yoke drilling](Yoke-drilling.csv) and [link drilling](Leg-drilling.csv) after forming. Also mill the 16 × 8 mm cable window through each femur, centered 70 mm below its hip shaft on the link centerline. Its edge would reach 0.075 mm into the support region if cut before bending. Use an end mill with small inside radii acceptable to the actual cable housing. The idealized final STEP uses square inside corners. Verify connector fit and protect the cable edges. Test screw, cable and motor clearances before tightening.
5. Use [the foot fit instructions](README.md) on a single printed sample. OSH Cut quotes +0.013 / −0.005 inch for nominal 0.090 stock. The extreme upper thickness of 2.616 mm exceeds the nominal 2.60 mm slot. Measure the lot and print a matching width if required. The 0.50 mm contour clearance is in the plane of the leg. It does not add space across the sheet. The four adjustment slots in the lid sides allow adjustment, but thickness, nut protrusion, bend position and springback all need first-article checks.

## Limits of verification

All pre-form interior cuts were checked against the selected minimum support distances in the developed DXFs. The nearest cut on a long pan side is 8.866 mm from the line after raising the vents by 2.5 mm. The calculation excludes the outside outline and bend ends. The lid sites are a 75 mm square pattern only. The four edge tabs and 5052 enclosure are untested for accessory shock or inversion loads. No OSH Cut quote engine acceptance, physical bend trial, structural qualification or order is implied.
