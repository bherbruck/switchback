# Switchback

[Drive Switchback in your browser](https://bherbruck.github.io/switchback/) · [Get the CAD, DXFs, bill of materials and training code](https://github.com/bherbruck/switchback)

Open **Switchback.sc** first. The 183-body assembly includes a vented aluminum tray, a tabbed service lid, 12 serial bus servos and four passive feet. The estimated CAD mass is 1.59 kg. I designed it with a coding agent in SolidCraft as a small inspection robot.

## Inspect the joints

Open **Blanks.sc** to see the four motor brackets before drilling. The first version needed a machined T-section. Each revised mount folds from 2.286 mm 5052-H32 with a single 90° bend. The mounting holes are drilled after forming to keep them clear of die distortion. See the [illustrated joint review](https://bherbruck.github.io/switchback/joints.html) for assembly order, tool access and the checks still open.

**Switchback.step** is the complete assembly for other CAD systems. **Preview.3mf** is a simplified viewing mesh in a simulated standing pose. Use the individual part files and drawings in the repository for engineering review.

## Try the hop

Motion runs in the linked MuJoCo simulator. On Flat, hold W, press U and add Q or E to steer on two legs. Press U again to return to all fours. Touch controls and a standard gamepad also work.

This is a simulation-tested prototype. No physical build has been tested. Verify motor and screw fit, power, cable routing, foot compliance and impact loads before fabrication. The motion controller uses simulation state and cannot command physical motors.
