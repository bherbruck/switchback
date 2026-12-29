# Switchback

[**Drive it in your browser →**](https://bherbruck.github.io/switchback/) · [Open the SolidCraft model](https://bherbruck.github.io/switchback/Switchback.sc) · [Parts and suppliers](hardware/BOM.csv) · [Watch the earlier J1 run](https://bherbruck.github.io/switchback/drive.mp4)

Switchback is a 12-servo inspection robot that can walk on four legs, hop onto its rear feet, steer upright and land again. The chassis folds from a single aluminum blank. The CAD is parametric, and the simulation runs locally in your browser.

[![Switchback with 30 mm ball feet](docs/cover.png)](https://bherbruck.github.io/switchback/)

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
| I | Drop the bare robot upside down |
| K | Start a new inverted roll test with experimental hoops |
| Shift | Precision drive |
| T / Enter | Change terrain or run the four-leg demo |
| P / R | Pause or reset |

[Start upside down](https://bherbruck.github.io/switchback/#belly), wait two seconds, then press **X**. The stock robot uses its legs to rock onto its side and stand. Tap **X** again to cancel. The optional [roll hoops](https://bherbruck.github.io/switchback/#hoops) are a simulation experiment. They are absent from the CAD and parts list. Two-leg control was trained on flat ground.

Touch controls and standard gamepads work too. Use the bottom face button to change stance or self-right and the right face button to kick. Drag to orbit and scroll or pinch to zoom.

## 30 mm ball feet

[Print one foot](hardware/current/Ball30.3mf) · [Threaded clamp](hardware/current/Ball30-clamp.sc) · [Fit and assembly guide](hardware/current/)

![Section through the TPU foot and shin](docs/pocket.png)

The TPU pocket follows the shin with 0.50 mm of contour clearance. Two opposing M3 × 22 screws clamp the foot. Measure the stock against the 2.60 mm slot and check thread engagement before printing a set.

## Inside the robot

The four roll motors bolt into the end folds of the tray. A thinner vented lid carries the camera. Each shoulder or hip uses a single-bend 5052-H32 bracket with a rounded cable opening. The mounting holes are drilled after the bend to avoid distortion.

[![The motor tray and lid flat patterns](docs/patterns.png)](hardware/current/FORMING.md)

| Start here | What you’ll find |
| --- | --- |
| [Hardware](hardware) | Editable SolidCraft assembly, custom STEP parts, sheet metal DXFs, bend tables and sourcing |
| [Earlier joint review](https://bherbruck.github.io/switchback/joints.html) | The change from a machined T-section to a folded bracket, plus insertion and driver checks |
| [Self-righting](training-I/) · [Launch and landing](launch-training-I/) | Training, trajectories and validation with the 1.591 kg model |
| [Browser app](app) | MuJoCo physics, live controls, terrain generation and rendering |
| [Original four-leg training](quadruped) | PPO runs and foot contact estimation |
| [Historical S8 rise and gait](training) · [Steering and landing](live) | CMA-ES training, simulation models and weights |
| [Developer guide](DEVELOPMENT.md) | Rebuild, reproduce the route and run the stress tests |

## How the hop works

The four-legged gait pairs a footstep planner with learned balance corrections. When you press U, a second MuJoCo state tests launch timing against the current pose. The live controller sends torque commands through the rise, uses feedback to alternate rear-foot placement, then times the descent to the support phase.

The [24 randomized flat-ground trials](app/trial.json) completed the rise and landing without non-foot contacts. Rough terrain still causes falls. The [recovery search](training-I/) optimized 48 leg targets on the final chassis. The bare robot returned to manual control in six of six trials at a 1.6 N·m peak limit. The run with a 0.98 N·m cap failed.

## Build status

**Simulation-tested prototype.** Both CAD and MuJoCo use a base mass of 1.591 kg. See the [22 bends](hardware/current/OSH-Cut-Bends.csv), [forming sequence](hardware/current/FORMING.md) and [optional scanner bridge](hardware/current/). The scanner is excluded from the browser tests. Confirm die support near rounded flange ends, screw engagement, power distribution, cable routing and thermal limits before building. Compliant contacts allow several millimeters of overlap in the recovery test. This controller uses simulator state and has never driven physical servos.

## Tools and license

Designed with an AI coding agent using [SolidCraft](https://solidcraft.io/). See the [design workflow](hardware/README.md) and [native command sequence](hardware/current/bare.json). Simulation uses [MuJoCo](https://mujoco.org/).

[MIT](LICENSE) covers all original project files, including the code, designs and documentation. Third-party dependencies, fonts and icons retain their [respective licenses](app/licenses). The SolidCraft name and logo belong to their owner.
