# Rounded 30 mm foot

[Single print](Foot-30-Rim.3mf) · [Editable part](Foot-30-Rim.sc) · [Threaded clamp](Foot-30-Rim-Clamp.sc) · [Assembly](../Switchback.sc) · [MuJoCo](rim.xml)

![One assembled foot](fastened.png)

This version replaces the thin divider between the two recesses with one common opening per side. The two M3 × 22 button screws still oppose each other. Use an M3 washer under each head and each nut. The flat seats are 18.50 mm apart. The pocket follows the same 0.50 mm offset around the shin, with R0.90 mm rounds at the mouth and R0.75 mm around the washer openings.

The 2.60 mm slot has 0.157 mm clearance per side on nominal 2.286 mm sheet. Measure actual stock and deburr both faces before fitting. The slot may be narrower than the thickest permitted sheet. A single-piece mesh check and 114,426 sampled inward rays found 1.73 mm minimum between opposing faces with normal dot product below −0.5. This sample does not guarantee printability or strength.

Use the [unchanged sheet metal schedule](../current/FORMING.md) and the [fit instructions](../current/README.md) with the shared recesses shown here. Verify tool access, retention and screw engagement on a sample. The screw has only 0.10 mm nominal projection beyond the nut before compression. Closing the nominal gap still leaves less than a full thread pitch. Avoid overtightening to compensate.

The [rigid geometry check](foot-checks.json) measured 4.13 mm fastener clearance and 6.07 mm shin clearance at 45° tilt. The shin can touch near 79°. At 90° the fastener margin is only 0.04 mm. Actual compression can bring metal into contact much earlier. The simulation uses a sphere for each foot and simplified contact boxes around the shins. The full assembly reopened with 224 closed solids. CAD estimates use 1.17 g/cm³ for the foot material. Weigh finished parts to refine the model.
