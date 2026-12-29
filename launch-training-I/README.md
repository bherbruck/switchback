# Switchback I · rear-leg launches

Tests use the corrected side vent locations in model I. The reference route, rapid switches, flat maneuvers and terrain attempts are recorded in the evidence folder under I-check.log, I-rapid.log and I-launch.log. See the previous H instructions below and use the final I app for testing.

The bare launch transferred from H unchanged. I-after.xml contains the validation model.

The hoop launch transferred from H unchanged. I-rig.xml contains the validation model.

All 12 level tests returned to manual mode after landing. The rapid commands passed all five checks. The 17 s reference route finished without non-foot contacts. These individual cases do not establish general reliability or hardware performance.

## Previous H training

These tests cover the H chassis with updated bend radii. The launch spends 525 ms gathering the feet and 1.2 seconds following a spline. The simulation checks several timing corrections in private prediction states. Only joint targets are applied to the live simulation. The controller then switches to balance and steering.

The bare chassis uses the G launch trajectory unchanged. Its training inputs remain in after.xml and after.json. H-after.xml contains the validation model.

The optional hoop launch was trained on H using the stored rig.xml and rig.json.

The 12 level tests returned to manual mode after landing. The rapid commands passed all five checks. The 17 s reference route finished without non-foot contacts. Each terrain attempt and any falls are recorded in evidence/H-rapid.log. These individual cases do not establish general reliability or hardware performance. Use the H app to reproduce the tests and the stored XML and JSON inputs to reproduce the searches with the same optimizer.

## Training method

The stock chassis and the optional hoop fixture each have their own launch trajectory. Both were optimized in MuJoCo 4.2.0 using 105 generations of 28 CMA-ES candidates, a total of 5,880 simulated launches. Each candidate changes 42 parameters that define mirrored cubic-spline corrections to an earlier launch. The score uses the prior successful pitch, angular speed, linear speed and joint states as references and penalizes non-foot contact. The 1.2 s launch is followed by the existing balance and steering controller. Terrain courses 0, 1 and 3 still use the separate terrain policy.

## Earlier reference tests on the 30 mm feet

The supplied logs cover 12 level-ground launches and landings, five rapid toggles, seven terrain attempts including repeated rough surfaces, and a 17 s route. The 12 level runs returned to manual control. The 17 s route completed with zero non-foot contacts. The terrain attempts record falls on the cross slope and rough surfaces. These are deterministic examples in simulation. The launch permits transient torque to 1.6 N·m, above the manufacturer's rated load. Hardware performance remains unverified.

The columns in launch.log report the hoop flag, start time in milliseconds, the forward, lateral and turn input, launch timing correction, starting tilt after launch, mode after four seconds, tilt, peak deviation from 63 degrees, distance in metres, landing mode and final tilt.

## Validate

Copy launch.mjs and check.mjs to a working copy of the H app folder. Use its simulation and dependencies, with Node.js 22.18.

```powershell
npm ci
node launch.mjs
node rapid.mjs
node check.mjs
```

## Train

Use a fresh copy of this folder with Python 3.12 and Visual Studio 2022 Build Tools for Windows x64 with C++ and OpenMP. Use the stored initial states to reproduce this search. The optional ready.mjs creates new starting states if run from the H app directory. It overwrites the training XML and state files.

```powershell
python -m pip install mujoco==4.2.0 numpy==2.6.0 scipy==1.18.1 cma==4.6.0
$mj = python -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
Set-Content -Encoding ASCII mjpath.txt $mj
.\build.cmd $mj
python tune2.py after
python tune2.py rig
```

The two new parameter files are after-hind.json and rig-hind.json. Compare and retest the generated files in a scratch app build. Differences in numerical libraries or solver versions can affect the outcome.
