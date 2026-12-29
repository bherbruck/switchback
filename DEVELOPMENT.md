# Switchback — live stance control

Open docs/index.html in Chrome or Edge. The file contains the simulator, render meshes, policies, and fonts. No backend or network is needed to drive.

## Controls

Choose Flat. U or the Hop up button requests the other stance. Hold W or S to move, A or D to strafe and Q or E to turn. Combine inputs while moving, including through a stance change. Shift requests precision movement. Release to balance on the rear legs or stop on four. P pauses and R resets. Touch controls and a standard gamepad are supported. Use the bottom face button to toggle, the left stick to move and the right stick to turn. Height adjustment, deliberate pushes and uneven surfaces are for the four-leg controller.

The robot plants for 525 ms before the 1.2 s rise. During that rise a private MuJoCo state evaluates candidate timing corrections, up to 12 ms either way. The live body retains its pose and momentum. The first 240 ms of rear-leg stepping capture balance before steering blends in. A landing request squares the stride for 410 to 718 ms, including a short forward step, then uses the learned 900 ms descent. These times are in simulation seconds. Retoggling changes the requested stance. A committed rise or descent finishes before reversing. The four-leg planner restarts from the landed stance. The simulation world, data and clock persist. Explicit reset, scene selection and the separate demo are fresh starts.

## Results and limits

The included trial.json contains 320 seeded runs in eight workers with 40 runs each. The harness starts a fresh flat scene every four cycles. Every cycle begins with manual motion, then a hop, changing commands, a landing and resumed driving. It checks the simulation clock, object identity, attitude, flight and collision geometry IDs every millisecond. All 320 cycles completed without a detected fall or non-foot contact. Minimum continuous flight was 93 ms. These tests do not cover every possible input. Balancing uses small continuous steps, so some position and heading drift is possible.

Sustained commands over about 30 simulated seconds gave 114 mm/s forward, 49 mm/s backward, 34–35 mm/s lateral and 31–32 degrees/s for turns in place. Combined forward turns averaged 79–80 mm/s. This is simulation software. It uses exact body momentum and foot positions, simplified collision solids and compliant toes. Real sensors, latency, gearbox loads, current draw, toe clearance and motor heating require separate validation. The simulated 1.6 N·m and speed-dependent limits remain active and commands can saturate during launch, reverse and turns. No hardware output is provided.

## Build and verify

In app, using Node 22.18 or later with npm, run the following. Installation needs network access.

    npm ci
    node build.mjs ../docs/index.html
    node rapid.mjs
    node cycles.mjs 40
    node liveRoute.mjs
    node validate.mjs

The route script generates the 17 seconds of 30 fps simulation samples used for the accompanying clip. It injects timed key inputs into the same simulator. The separate random tests exercise different routes. The HTML always computes physics live.

## Training

The live folder contains the J1 MuJoCo model, CPU training pool, command-conditioned gait optimizer, descent optimizer, weights and logs. The original S8 rise and forward gait sources are in training. J1 uses the four updated SolidCraft roll assemblies in the browser and live models. The learned corrections use the same phase and feedback terms in dynamic.cpp and app/hind.mjs. The additional preview uses the browser's MuJoCo runtime. The descent spline and 32 steering coefficients were optimized with CMA-ES using simulated torque-driven rollouts. Earlier PPO weights remain part of four-legged driving.

Training used Windows, Visual Studio 2022 Build Tools, Python 3.12, MuJoCo 4.2.0, NumPy 2.6.0, SciPy 1.18.1 and cma 4.6.0. In a copy of live with these dependencies installed, run the following in PowerShell.

    python -c "import mujoco,pathlib; pathlib.Path('mjpath.txt').write_text(str(pathlib.Path(mujoco.__file__).parent))"
    .\build.cmd (Get-Content mjpath.txt)
    .\dyn.cmd (Get-Content mjpath.txt)
    python down.py
    python train.py
    python exportlive.py live

Reruns overwrite weights and may differ slightly. Recheck the motion before rebuilding the HTML. All learned weights used by the shipped simulator are already in app.

