# Switchback D2 Â· 12-axis launch and recovery

This snapshot records the optimized actions and headless tests for the fixed-foot, 1.59595 kg D model. The roll-hoop test fixture adds mass. It is a simulation accessory.

## Reproduce the drive tests

Use Node.js 22.18 with npm from this folder. The source uses the same MuJoCo 4.2 simulation modules as the interactive app. No renderer is required.

```powershell
npm ci
node launch.mjs
node check.mjs
node rapid.mjs
node recovery-test.mjs
node loads.mjs
node lift.mjs
```

The launch log columns report hoops installed, start time in milliseconds, forward/side/turn command, selected launch timing adjustment, starting tilt after launch, mode, tilt 4 s later, peak deviation from 63 degrees, horizontal displacement in metres, and mode and tilt after landing. Each rapid test toggles the hind-leg command while preserving the physical state. The course sweep checks continuity and numerical stability. Falls remain possible, including on the slope and rough surfaces. Recovery testing includes an interrupted recovery, both hoop-assisted directions, failed launches and a 45 N disturbance sustained for 50 ms. The stock chassis can remain inverted without hoops.

The evidence folder contains the captured results. The two motor checks use different crouches. In lift.mjs, the robot rises ~53 mm from a deep crouch under a hard 0.98 NÂ·m cap. In loads.mjs, the ordinary driver height command changes across its allowed range. Speed-dependent torque clipping can still occur at torques below 0.98 NÂ·m. The default simulator permits transient torque up to 1.6 NÂ·m, and the launch fails under a hard 0.98 NÂ·m cap at 45 rpm. There is no thermal model. Treat these as simulation tests only.

## Train the actions

Run from a fresh copy. The training commands overwrite model outputs. The native rollout engine uses Windows x64, Visual Studio 2022 Build Tools with C++ and OpenMP, and Python 3.12. The default build command assumes the standard Build Tools install path. Use the same model generation and controller code before changing any geometry.

```powershell
python -m pip install mujoco==4.2.0 numpy==2.6.0 scipy==1.18.1 cma==4.6.0
$mj = python -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
Set-Content -Encoding ASCII mjpath.txt $mj
.\build.cmd $mj
python tune2.py after
python tune.py rig
node launch.mjs
node recovery-test.mjs
```

The optimized stock launch used 105 generations of 28 simulations. The hoop launch used 126 generations of 28 simulations. Both runs optimize 42 spline corrections against the 8 mm shorter shin return in the D2 model. The cost includes a penalty for non-foot contact and trajectory tracking against an earlier successful hop. The four passive ankle coordinates are removed before scoring. The controller keeps its earlier closed-loop walking gains. Terrain courses 0, 1 and 3 retain the previous D launch through terrain.json. These launches can fail on uneven terrain.

The stored training states after.json and rig.json are inputs. Keep these for reproduction. Run ready.mjs only to create new starting states, since the hoop training started from the previous quadruped controller. For the 17 s route, check.mjs prints a map of non-foot contact pairs, with an empty map denoting none. The test does not guarantee collision-free behavior on other routes. The simulator uses convex proxies and allows contact compliance. It cannot prove clearance for the as-built hardware.

The supplied roll.json retains the six poses from D. The interval is 156 ms for the negative-tilt mirrored recovery with hoops and 165 ms otherwise. The recovery controller allows more settling after large changes in joint position. To retune for D2, run node inverted.mjs, python rolltrain.py rig, copy roll.json to roll1.json, then run python roll2.py rig. The optimization uses 26 generations of 14 candidates followed by 45 generations of 14 candidates, evaluating both directions. Re-run recovery-test.mjs afterward. Joint controls alone execute the physical recovery. Numerical differences between environments can change parameters and results. Keep the supplied weights for comparison.
