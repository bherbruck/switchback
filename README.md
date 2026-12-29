# Switchback

[**Drive it in your browser →**](https://bherbruck.github.io/switchback/) · [Open the SolidCraft model](https://bherbruck.github.io/switchback/Switchback.sc) · [Parts and suppliers](hardware/BOM.csv) · [Watch the earlier J1 run](https://bherbruck.github.io/switchback/drive.mp4)

Switchback is a 12-servo inspection robot that can walk on four legs, hop onto its rear feet, steer upright and land again. The chassis folds from a single aluminum blank. The CAD is parametric, and the simulation runs locally in your browser.

[![Earlier J1 model hopping up, steering and returning to all fours in MuJoCo](docs/drive.gif)](https://bherbruck.github.io/switchback/)

## Try this first

Select **Flat**, hold **W**, then tap **U**. Keep walking and add **Q** to turn. Release the keys to balance, then tap **U** to land. The clock and robot keep moving through the transition.

| Control | Action |
| --- | --- |
| W / S | Walk forward or backward |
| A / D | Strafe |
| Q / E | Turn, including while moving |
| U | Hop up or return to all fours on any course |
| J | Kick sideways with 45 N for 50 ms |
| X | Start or cancel self-righting |
| Esc / Space | Stop recovery and return to manual control |
| K | Start a new inverted roll test with experimental hoops |
| Shift | Precision drive |
| T / Enter | Change terrain or run the four-leg demo |
| P / R | Pause or reset |

[Try the roll test](https://bherbruck.github.io/switchback/#roll) and press **X**. Or [drive with the experimental hoops](https://bherbruck.github.io/switchback/#hoops), press **U** on Flat, wait for balance, then kick with **J**. After a fall, **X** tries to stand up in place. **R** resets to the stock robot. The stock chassis can get stuck upside down. The hoops are a simulation experiment and are absent from the CAD and parts list. Two-leg control was trained on flat ground.

Touch controls and standard gamepads work too. Use the bottom face button to change stance or self-right and the right face button to kick. Drag to orbit and scroll or pinch to zoom.

## Foot D

[Print file](hardware/Foot-D/Foot-D.3mf) · [Clamp assembly and fit checks](hardware/Foot-D/) · [Matching shin](hardware/Legs/shin-drilled.step)

![SolidCraft cut through the foot with real threads and two opposing screws](hardware/Foot-D/Foot-D-section.png)

The flexible shoe is held by two M3 fasteners on 10 mm centers. The feet move with the shins. The revised lower flanges end 8 mm farther from the floor. This version uses a 137 g 3S battery envelope and 12 V ST3215-C018 motor assumptions. The old ankle axle and bearing are gone.

## Inside the robot

The four roll motors bolt into the end folds of the tray. A thinner vented lid carries the camera. Each shoulder or hip uses a single-bend 5052-H32 bracket with a rounded cable opening. The mounting holes are drilled after the bend to avoid distortion.

[![The motor tray and lid flat patterns](docs/patterns.png)](hardware/Enclosure)

| Start here | What you’ll find |
| --- | --- |
| [Hardware](hardware) | Editable SolidCraft assembly, custom STEP parts, sheet metal DXFs, bend tables and sourcing |
| [Joint review](https://bherbruck.github.io/switchback/joints.html) | The change from a machined T-section to a folded bracket, plus insertion and driver checks |
| [Browser app](app) | MuJoCo physics, live controls, terrain generation and rendering |
| [Four-leg training](quadruped) | PPO runs and foot contact estimation |
| [Historical S8 rise and gait](training) · [Steering and landing](live) | CMA-ES training, simulation models and weights |
| [Developer guide](DEVELOPMENT.md) | Rebuild, reproduce the route and run the stress tests |

## How the hop works

The four-legged gait pairs a footstep planner with learned balance corrections. When you press U, a second MuJoCo state tests launch timing against the current pose. The live controller sends torque commands through the rise, uses feedback to alternate rear-foot placement, then times the descent to the support phase.

We [fine-tuned three balance networks](training-D/) and [trained new launch trajectories](action-training-D2/) for the fixed feet. Mean RMS tilt across eight extra flat-floor routes fell from 0.480° to 0.322°. Rough-ground results changed little.

The [320 randomized flat-ground trials](app/trial.json) included 15 falls. Of the 305 completed transitions, 176 avoided non-foot contacts. The fixed demonstration route passes the contact check, but the detailed right rear shin nearly touches the ground. See the [test limits](DEVELOPMENT.md).

## Build status

**Simulation-tested prototype.** The CAD estimate is 1.595 kg and the simulation budget is 1.596 kg. No physical robot has been tested. The simulated four-leg walk passed a 0.98 N·m torque cap. The hind-leg launch failed under the same cap. Confirm screw engagement, cable routing, bend accuracy, foot compression and dynamic loads before fabricating. The controller uses simulator state and does not drive real servos.

## Tools and license

Designed with an AI coding agent using [SolidCraft](https://solidcraft.io/). See the [design workflow](hardware/README.md) and [native command sequence](hardware/Evidence/J4D2.json). Simulation uses [MuJoCo](https://mujoco.org/).

[MIT](LICENSE) covers all original project files, including the code, designs and documentation. Third-party dependencies, fonts and icons retain their [respective licenses](app/licenses). The SolidCraft name and logo belong to their owner.
