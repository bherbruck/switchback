# Flat biped launch and balance

Run `node fork-test.mjs` in app/ to check the private motor snapshot and live pitch against its forecast. The [standing guide](training-stand/) includes the training scripts and raw results. The independent command tests use the real drive API. In a browser use **#stand** to start in Flat with motor variation enabled.

# Four-leg training with servo variation

See [training-servo](training-servo/) to repeat the search, compare both controllers on matched routes and inspect the hardware assumptions. From the app directory, run `node motors-test.mjs` to check torque accounting, profile switches, resets and cancellation. The browser starts with motor set 427. Use **M** or the gear menu to switch models. The **?servos=standard** query selects the standard model for reference demos. Headless tests still use standard motors unless a motor seed is supplied.

# Uneven-ground recovery

See the [recovery guide](training-recovery/) for trajectory optimization, online previews and paired drop tests. From the app directory run `node terrain-recovery-test.mjs` to check every stock inversion fixture and interrupt the search, shift and retry. The original flat recovery and optional hoop experiment still use their separate controllers.

# Terrain controller

Use [the terrain training guide](training-terrain/) for the 1.589 kg robot, revised rim, terrain gait and inversion recovery. From app/, run node trail-test.mjs for the new demos. All earlier notes refer to prior revisions.

# Switchback 1.1 simulator

See [inversion training](training-I/) and [launch validation](launch-training-I/) for the final 1.591 kg body and 30 mm feet. The browser retains the existing walking feedback policy. The bare launch transferred from a previous chassis and was tested again. The inversion trajectory was optimized on this chassis.

From app/ with Node 22 and dependencies installed, run

```sh
node foot-test.mjs
node belly-test.mjs
node recovery-test.mjs
node recovery-audit.mjs
node build.mjs ../docs/index.html
```

Use **I** to drop the stock chassis upside down. Allow two seconds to settle, then press **X** to recover. Press **X** again to abort. **K** runs the separate hoop experiment. The [24 flat runs](app/trial.json) and [six courses](hardware/Legs/course-results.json) are limited simulation samples. Inspect the [contact audit](app/recovery-audit.json) before interpreting the upside-down results.

## Earlier controller notes

The following development history includes superseded controls, masses, trial counts and model versions.

Open docs/index.html in Chrome or Edge. The file contains the simulator, render meshes, policies, and fonts. No backend or network is needed to drive.

## Controls

All six courses allow a hop. U or the Hop up button requests the other stance. Hold W or S to move, A or D to strafe and Q or E to turn. Combine inputs while moving, including through a stance change. Shift requests precision movement. Release to balance on the rear legs or stop on four. P pauses and R resets. Touch controls and a standard gamepad are supported. Use the bottom face button to toggle, the left stick to move and the right stick to turn. Height adjustment is available on four legs. J or the right face button applies a 45 N world-Y force at the chassis center of mass for 50 ms in either stance. The impulse is 2.25 NÂ·s.

The robot plants for 525 ms before the 1.2 s rise. During that rise a private MuJoCo state evaluates candidate timing corrections, up to 7 ms either way with separate stock and hoop launch parameters. The live body retains its pose and momentum. The first 240 ms of rear-leg stepping capture balance before steering blends in. A landing request squares the stride for 410 to 718 ms, including a short forward step, then uses the learned 900 ms descent. These times are in simulation seconds. Retoggling changes the requested stance. A committed rise or descent finishes before reversing. The four-leg planner restarts from the landed stance. The simulation world, data and clock persist. Explicit reset, scene selection and the separate demo are fresh starts.

## Recovery

After a fall, the simulator holds the measured joint angles within command limits. The body can still slide, bounce and roll. Press X or tap Self-right to attempt recovery where it fell. The simulation uses body orientation, angular rates and foot contacts to choose and finish the motion. It gathers the legs, tucks outstretched knees and, when needed, pushes off the nose or tail before rolling. It mirrors six joint targets for left and right falls. Pose spacing is 165 ms, reduced to 156 ms on the negative-tilt side with hoops. A successful recovery hands control back to the four-leg planner. A failed attempt leaves the robot where it stopped. Escape, Space, the Stop button, the bottom gamepad button or X can interrupt recovery. Manual control resumes immediately with fall detection suspended until the body is near level. No recovery step writes the body pose or supplies external forces.

The stock body can get stranded upside down. Hoops restarts the selected course with two experimental 8 mm diameter roll hoops represented by twelve capsules, with 39.2 g of added mass at a modeled density of 1150 kg/mÂ³. They stay attached as you switch terrain. K starts a separate inverted drop on Flat with hoops, alternating sides. R restores the stock model. The rolls, kicks and rough-ground hops are experimental. The hoops have no CAD, validated attachment, impact rating or hardware test.

Run `python right.py` in a scratch copy of live with the built pool, dependencies below and sibling app directory. This refines a successful roll using CMA-ES on both sides in MuJoCo. It writes roll.json in the working directory. Copy the weights to app and run recovery-test.mjs before rebuilding. The hoop coordinates in app/hoops.json drive both rendering and collision geometry.

## Results and limits

The current 12-hinge model includes the 3S battery and uses 12 V motor parameters. The same torque and speed model is used throughout the new training runs. It models zero-load speed near 4.71 rad/s, stall near 2.94 NÂ·m and a transient controller ceiling of 1.6 NÂ·m. The nominal rating is about 0.98 NÂ·m. Simulation does not validate real transient output, bus latency, heat, battery sag, impact loads or friction.

* [Balanced walking](training-D/README.md) documents the selected 13,027,200-step fine-tuning runs and paired validation. D2 uses the same final weights. The [action snapshot](action-training-D2/README.md) includes separate launch training, recovery and [torque tests](action-training-D2/evidence/). The 0.98 NÂ·m capped flat walk covered 1.044 m in 6 s. The hop failed at that cap.
* [320 randomized flat transitions](app/trial.json) used 8 workers with 40 runs each. There were 15 falls and 143 trials with a non-foot contact. These sets overlap. 176 runs passed both criteria. The [scripted drive](app/liveRoute.mjs) passed its 17 s collision test. In the [mesh check](hardware/Legs/CADGround.json) a rear shin vertex crossed the floor by about 0.0013 mm in a single sample. That is below mesh resolution and indicates effectively zero clearance. Collision proxies omit the protruding metal at the feet. Test commanded poses conservatively.
* Hops can fail on uneven terrain. The recovery controller can stop and return control without standing up. A stock robot can stay inverted.

## Build and verify

In app, using Node 22.18 or later with npm, run the following. Installation needs network access.

    npm ci
    node build.mjs ../docs/index.html
    node foot-test.mjs
    node cadground.mjs
    node rapid.mjs
    node recovery-test.mjs
    node cycles.mjs 40
    node liveRoute.mjs
    node validate.mjs

The clip on the page shows earlier J1 hardware. The site and downloadable simulator use the current model. The command-line tests overwrite their result files. Use a disposable checkout.

## Training

Current training instructions are in [training-D](training-D/) and [action-training-D2](action-training-D2/). The app contains the deployed checkpoints. The four-leg contact estimator is inherited. The earlier training directory preserves the original S8 experiment. The live and quadruped source pools have been adapted to the 12-actuator fixed-foot state layout. They are separate training entry points.

Training used Windows, Visual Studio 2022 Build Tools, Python 3.12, MuJoCo 4.2.0, NumPy 2.6.0, SciPy 1.18.1 and cma 4.6.0. In a copy of live with these dependencies installed, run the following in PowerShell.

    python -c "import mujoco,pathlib; pathlib.Path('mjpath.txt').write_text(str(pathlib.Path(mujoco.__file__).parent))"
    .\build.cmd (Get-Content mjpath.txt)
    .\dyn.cmd (Get-Content mjpath.txt)
    python down.py
    python train.py
    python exportlive.py live

Reruns overwrite weights and may differ slightly. Recheck the motion before rebuilding the HTML. All learned weights used by the shipped simulator are already in app.
