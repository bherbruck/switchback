# Switchback 1.1

[Drive Switchback](https://bherbruck.github.io/switchback/) · [Inspect the fabrication files](https://github.com/bherbruck/switchback/tree/main/hardware/current)

Open **Switchback.sc** first. I designed this 12-servo inspection quadruped in SolidCraft with a coding agent. The complete assembly has 224 solids and an estimated base mass of 1.591 kg.

## Try the recovery

[Start on its back](https://bherbruck.github.io/switchback/#belly), let the robot settle for two seconds and press **X**. Press **X** again to take control. **WASD** drives, **Q/E** steers and **U** switches between four legs and two. The browser runs MuJoCo. You can reproduce the training and read the [test results](https://github.com/bherbruck/switchback/tree/main/training-I).

## Inspect the hardware

**Ball30.sc** contains the flexible foot. **Ball30-clamp.sc** shows the shin pocket and opposed fasteners. The 30 mm ball follows the metal profile with 0.50 mm clearance in the plane of the leg. Print one fit sample and check sheet thickness and thread engagement first.

The 5052-H32 chassis and leg parts have 68 rounded outside corners. The [bend schedule](https://bherbruck.github.io/switchback/OSH-Cut-Bends.csv) covers 22 bends. The lid has two 75 mm square M4 mounting patterns. The optional scanner adapter is in the repository and excluded from the driving tests.

**Switchback.step** is the complete assembly for other CAD systems. **Preview.3mf** shows a simulated stance.

This prototype has only been tested in simulation. Recovery succeeded at a 1.6 N·m peak limit and failed at a 0.98 N·m cap. Confirm the short flange ends with the shop before cutting. Original project files are MIT licensed.
