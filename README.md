# Switchback

[**Drive it in your browser →**](https://bherbruck.github.io/switchback/) · [Open the SolidCraft model](https://bherbruck.github.io/switchback/Switchback.sc) · [Parts and suppliers](hardware/BOM.csv) · [Watch the 10-second demo](https://bherbruck.github.io/switchback/stand.mp4)

Switchback is a 12-servo inspection robot that can walk on four legs, hop onto its rear feet, steer upright and land again. The chassis folds from a single aluminum blank. The CAD is parametric, and the simulation runs locally in your browser.

[![Switchback with 30 mm ball feet](docs/cover.png)](https://bherbruck.github.io/switchback/)

## Watch it stand up

[Run the two-leg demo](https://bherbruck.github.io/switchback/#stand) · [Launch, balance and validation](training-stand/)

On Flat, try **Biped run** with servo variation enabled. Switchback plants its feet, previews several takeoffs using the current motor state, hops up, walks, pauses to balance and lands. Take over with the drive keys or press **U** to change stance.

On 12 unseen simulated motor sets we tested a stationary start and a walking start. **19 of 24** runs finished without a fall or non-foot ground contact, up from **1 of 24**. Three runs lost balance. Two more ended on all fours after an upper leg touched the floor. The controller uses simulator state, and torque can exceed the rated load. This remains a simulation experiment.

## Drive with servo variation

[Try a simulated set of 12 motors](https://bherbruck.github.io/switchback/#motors) · [Training code, assumptions and paired tests](training-servo/)

Servo variation is on by default. Use the gear in the header to inspect live readings or change motor sets. Press **M** to switch between standard and varied servos. Each motor has its own play, friction and speed. The model also varies bus timing and supply voltage. The torque display shows load, and heating still needs bench measurements.

Both four-leg controllers stayed upright in all 72 varied-motor tests. The new planner and retrained policy together improved walking turn rate by 10% and strafe speed by 17%. RMS body roll and pitch rate fell 3%, while average peak tilt rose from 3.48° to 3.60°. Slalom demo steering uses simulated localization.

The terrain and recovery results below use standard servos from earlier releases. With varied drives the new two-leg controller applies only to the stock robot on Flat. The bare inverted recovery still fails on all six development sets.

## Try the two-leg courses

[Random hills](https://bherbruck.github.io/switchback/?servos=standard#hills) · [Step rails](https://bherbruck.github.io/switchback/?servos=standard#rails) · [Training and test logs](training-terrain/)

Both links start a two-leg run. Tap **Take over** or steer with the drive keys. Press **N** for a new layout and **Biped run** to replay it. Select the terrain again for the original course. The 1.589 kg model completed 30 of 32 hill trials and 31 of 32 random rail trials. Contact outside the rear feet occurred in 19 successful rail runs. Physical tests are still pending.

## Try self-righting

[Start upside down on hills](https://bherbruck.github.io/switchback/?servos=standard#hill-roll) · [Start on rails](https://bherbruck.github.io/switchback/?servos=standard#rail-roll) · [Training and drop tests](training-recovery/)

Press **X** after the drop. On uneven ground, Switchback previews swings in a second MuJoCo state and can shuffle away from an obstacle before rolling. **X** also cancels. In a set of 60 drops it recovered and stayed upright through a short drive 51 times, up from 2 on the earlier controller. Slalom gates still trap it. These are simulation results with full terrain information and compliant contacts.

## Manual driving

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
| I | Drop the bare robot upside down on this course |
| K | Start a new inverted roll test with experimental hoops |
| M | Toggle simulated servo variation and restart the course |
| Shift | Precision drive |
| T / Enter | Change terrain or run the four-leg demo |
| P / R | Pause or reset |

[Start upside down](https://bherbruck.github.io/switchback/?servos=standard#belly), wait two seconds, then press **X**. The stock robot uses its legs to rock onto its side and stand. Tap **X** again to cancel. The optional [roll hoops](https://bherbruck.github.io/switchback/?servos=standard#hoops) are a simulation experiment. They are absent from the CAD and parts list. The experimental hoop rig uses its original launch and gait.

Touch controls and standard gamepads work too. Use the bottom face button to change stance or self-right and the right face button to kick. Drag to orbit and scroll or pinch to zoom.

## 30 mm ball feet

[Print one foot](hardware/Rim/Foot-30-Rim.3mf) · [Threaded clamp](hardware/Rim/Foot-30-Rim-Clamp.sc) · [Fit and assembly guide](hardware/Rim/)

![Rounded foot and assembled clamp](hardware/Rim/fastened.png)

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

The [24 randomized flat-ground trials](app/trial.json) completed the rise and landing without non-foot contacts. Rough terrain still causes falls. The [recovery search](training-terrain/) optimized 48 leg targets on the final chassis. The bare robot returned to manual control in six of six trials at a 1.6 N·m peak limit. The previous 1.591 kg revision failed with a 0.98 N·m cap.

## Build status

**Simulation-tested prototype.** Both CAD and MuJoCo use a base mass of 1.589 kg. See the [22 bends](hardware/current/OSH-Cut-Bends.csv), [forming sequence](hardware/current/FORMING.md) and [optional scanner bridge](hardware/current/). The scanner is excluded from the browser tests. Confirm die support near rounded flange ends, screw engagement, power distribution, cable routing and thermal limits before building. The uneven-ground tests recorded up to 16.04 mm of overlap between collision shapes. This controller uses simulator state and has never driven physical servos.

## Tools and license

Designed with an AI coding agent using [SolidCraft](https://solidcraft.io/). See the [design workflow](hardware/README.md) and [native command sequence](hardware/Rim/whole.json). Simulation uses [MuJoCo](https://mujoco.org/).

[MIT](LICENSE) covers all original project files, including the code, designs and documentation. Third-party dependencies, fonts and icons retain their [respective licenses](app/licenses). The SolidCraft name and logo belong to their owner.
