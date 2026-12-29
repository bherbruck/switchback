# Switchback

[**Drive it in your browser →**](https://bherbruck.github.io/switchback/) · [Open the SolidCraft model](https://bherbruck.github.io/switchback/Switchback.sc) · [Parts and suppliers](hardware/BOM.csv) · [Watch the full run](https://bherbruck.github.io/switchback/drive.mp4)

Switchback is a 12-servo inspection robot that can walk on four legs, hop onto its rear feet, steer upright and land again. The chassis folds from a single aluminum blank. The CAD is parametric, and the simulation runs locally in your browser.

[![Switchback hopping up, steering and returning to all fours in MuJoCo](docs/drive.gif)](https://bherbruck.github.io/switchback/)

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

## Inside the robot

The four roll motors bolt into the end folds of the tray. A thinner vented lid carries the camera. Each shoulder or hip uses a single-bend 5052-H32 bracket with a rounded cable opening. The mounting holes are drilled after the bend to avoid distortion.

[![The motor tray and lid flat patterns](docs/patterns.png)](hardware/Enclosure)

| Start here | What you’ll find |
| --- | --- |
| [Hardware](hardware) | Editable SolidCraft assembly, custom STEP parts, sheet metal DXFs, bend tables and sourcing |
| [Joint review](https://bherbruck.github.io/switchback/joints.html) | The change from a machined T-section to a folded bracket, plus insertion and driver checks |
| [Browser app](app) | MuJoCo physics, live controls, terrain generation and rendering |
| [Four-leg training](quadruped) | PPO runs and foot contact estimation |
| [Rise and gait](training) · [Steering and landing](live) | CMA-ES training, simulation models and weights |
| [Developer guide](DEVELOPMENT.md) | Rebuild, reproduce the route and run the stress tests |

## How the hop works

The four-legged gait pairs a footstep planner with learned balance corrections. When you press U, a second MuJoCo state tests launch timing against the current pose. The live controller sends torque commands through the rise, uses feedback to alternate rear-foot placement, then times the descent to the support phase.

In [320 seeded simulation trials](app/trial.json), the robot completed all 320 transitions back to four legs with no detected fall or non-foot collision. Simulated rear-leg speed reached 114 mm/s forward and about 31°/s turning in place. Test conditions and limits are in the [developer guide](DEVELOPMENT.md).

## Build status

**Simulation-tested prototype.** The estimated CAD mass is 1.59 kg. The design assumes tethered power. No physical robot has been tested. Motor demand can saturate during the hop. Confirm screw engagement, cable routing, bend accuracy, foot compression and dynamic loads before fabricating. The controller uses simulator state and does not drive real servos.

## Tools and license

Designed with an AI coding agent using [SolidCraft](https://solidcraft.io/). See the [design workflow](hardware/README.md) and [native command sequence](hardware/Evidence/J1.json). Simulation uses [MuJoCo](https://mujoco.org/).

[MIT](LICENSE) covers all original project files, including the code, designs and documentation. Third-party dependencies, fonts and icons retain their [respective licenses](app/licenses). The SolidCraft name and logo belong to their owner.
