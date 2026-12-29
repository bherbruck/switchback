# Switchback I · recovery from upside down

This final check uses the revised side vent locations in model I. The main test lets the bare robot settle upside down under gravity. Its body moves freely throughout recovery. One additional trial commands recovery immediately after release. A separate kick trial disturbs the robot before the operator starts recovery.

The 1.591298 kg robot reached 179.97° of tilt after 1.8 seconds of settling. It returned to manual control in 4.666 s, had 0.22° tilt at the end of the observation and drove 0.186 m in the following 1.8 seconds. All six trials at 1.6 N·m peak torque returned to manual control. The additional 0.98 N·m hard-cap trial ended in Try again.

In that 1.8 s settling case, at least one actuator reached the 1.6 N·m cap for a total of 0.743 s. Maximum simulated overlap with the ground was 5.91 mm. The fastest backdriven joint reached 9.87 rad/s. This is a deterministic simulation with compliant contact. Its behavior on hardware is unverified. See evidence/I-inversion-results.json. For the final checks, use the I app with the inversion.mjs and belly-test.mjs scripts following the H instructions below.

A final search adjusted 48 joint targets over 30 generations of 28 candidates. It retained the H timing. After compiling depth.dll as described for G, run python tuneG.py I IB .14 853 HA and compare IB.json against belly.json.

## Previous H chassis

This is the recovery trajectory for the H model with updated bend radii. It detects the inverted resting pose, gathers the legs and builds momentum with a trained rocking movement. The motor controller tracks joint targets. The body moves under gravity, motor torque and ground reactions. There are no roll hoops or applied assisting forces in these tests. The operator can cancel the sequence.

## Results

The 1.591298 kg robot reached 179.97° of tilt after 1.8 seconds of settling. It returned to manual control after 4.395 s and reached 0.22° tilt by the end of the observation. The four feet registered ground contact. The robot then drove 0.166 m in 1.8 seconds. All six trials at the simulated 1.6 N·m peak cap recovered, including both initial roll signs, an exact inversion and a kick.

In the 1.8 s settling test, at least one motor reached the peak cap for 0.715 s in aggregate. The extra 0.98 N·m hard-cap trial ended in Try again. Ground overlap from the compliant contact model reached 5.89 mm, and the peak backdriven joint speed was 9.47 rad/s. These are deterministic simulation results under the supplied model. Small changes in contact behavior, mass or inertia can prevent recovery. Hardware operation has not been validated.

## Reproduce H

Run the tests with the H app and its dependencies in a scratch directory. Copy inversion.mjs and belly-test.mjs alongside simulation.mjs, install dependencies with npm ci and run node inversion.mjs followed by node belly-test.mjs. See evidence/H-inversion-results.json for the complete results and 100 ms tilt samples.

The H search used another 30 generations of 28 candidates. Use the same Windows environment as described for G below. After compiling depth.dll, run python tuneG.py H HA .18 744 GA and compare the generated HA.json to the supplied HA.json.

## Earlier G model with 30 mm feet

GA.json stores the previous trajectory for G. FA.json and RA.json are the preceding versions. Tests use powered joints and gravity only after the initial drop. The robot gathers its legs, rocks, rolls off its back and stands. The control loop detects when it is upright and resumes manual steering. Stop remains available throughout.

## Results for G

The 1.592657 kg chassis reached 179.97° of tilt after settling for 1.8 seconds. Manual control resumed after 4.663 seconds. All four feet were in contact at the end of the observation. The robot then drove 0.187 m in 1.8 seconds. All six trials at the simulator's 1.6 N·m limit succeeded, including both initial roll signs, exact inversion, and a kick. The additional trial with a hard 0.98 N·m limit failed.

Peak torque reached 1.6 N·m in the 1.8-second settling case. At least one motor reached that limit for 0.586 seconds in total. Ground overlap reached 6.58 mm and backdrive reached 9.26 rad/s. The test is specific to the contact model, mass and inertia. Hardware performance is unverified. See evidence/G-results.json for the individual trials.

## Reproduce the refinement

Use the Python environment and Windows compiler described below. The G stage starts from RA.json and optimizes eight swing timings using CMA-ES over 30 generations of 28 candidate trajectories. A penalty on peak ground overlap in the optimized segment encourages gentler contact. The full motion is tested in the browser physics engine. The native optimizer and integrated tests use different starting states.

```powershell
$mj = python -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
Set-Content -Encoding ASCII mjpath.txt $mj
.\depth.cmd $mj
python tuneG.py G GA .32 536 RA
```

Compare the generated GA.json with the prior GA.json. Run the tests below in the G application. The prior F and R training records are retained for provenance.

## Preceding R3 chassis

The packaged RA.json drives the preceding rounded-corner model R. The previous F parameters are in FA.json. The training and test details for F remain below to document the starting point.

## Validation on R

On the flat surface, the 1.576884 kg robot settled for 1.8 seconds with its feet up and began at 179.97° tilt. The recovery sequence returned to manual control after 4.289 s. Its tilt was 0.22° at the end of the observation. It drove another 0.191 m in 1.8 s. The simulated 1.6 N·m limit was active for at least one motor for 1.209 s in total. With a hard limit of 0.98 N·m the controller ended in Try again. Soft contact overlap peaked at 10.28 mm, and the maximum backdriven rate reached 9.11 rad/s. These simulation results do not establish physical feasibility. See evidence/R-results.json for all trials.

The R stage used 30 generations of 28 candidates in an additional search starting from FA.json. After the F commands below, run the following command and compare the generated parameters with the supplied RA.json.

```powershell
python adapt.py R RA .23 314 FA
```

## Prior model F

This folder reproduces the trained movement for model F, a 1.576277 kg chassis without hoops. The exact simulator version used was MuJoCo 4.2.0, with a 1 ms physics timestep. The controller switches to this trajectory when the body rests nearly upside down, the roll rate has settled, and the hoop fixture is absent. It uses the same roll direction for either initial orientation after settling. It gathers the legs, rocks the chassis by opposing the left and right leg motions, rolls onto the side and then moves the feet under the body. It requires an explicit recovery request. The existing Stop action can interrupt the movement.

## What was trained

CMA-ES optimizes timed joint target sequences by simulating candidate motions. The flat-back motion is an open-loop trajectory within a state machine. The lower-level torque controller uses joint position and velocity at every step. State checks gate entry and completion. Gravity, collisions, motor speed limits and the free base remain active throughout recovery.

The selected sequence used 28 candidates per generation over 91, 90, 84, 66 and 48 generations on the previous chassis, then 30 generations on F. That sums to 11,452 candidate rollouts along the selected training path. Alternative runs were also explored. Intermediate searches reuse a state reached by the preceding trajectory. Browser validation executes the entire motion continuously, including settling.

The first five stages search for rocking amplitude, then progressively larger roll angles, then a settled upright finish. The final stage tunes eight timing boundaries for the changed foot mass. In belly.json, each row starts with an exclusive endpoint in milliseconds, then three target angles for the left leg and three for the right, all in radians. Front and rear legs repeat these six values. The controller holds the normal stance after the last row.

## Evidence and limits

For the exact inverted drop in evidence/FA-results.json after 1.8 seconds of settling, the robot started at 179.97° tilt, returned to manual control 4.296 seconds after the recovery command and ended the observation at 0.22° tilt with four feet in contact. It subsequently drove 0.189 m in 1.8 seconds. Both initial roll signs, an exact inversion and a kick were tested. These are deterministic trials of a single model on a flat surface.

The motor envelope allowed short peaks of 1.6 N·m and reduced torque with speed. At least one motor reached 1.6 N·m for 1.165 seconds in aggregate. Recovery failed in the additional test with a 0.98 N·m hard cap. Some backdriven speeds exceeded the free-running speed. MuJoCo's compliant contacts allowed up to 6.77 mm of ground overlap on the exact inverted trial. The robot uses its chassis and leg structures against the floor. Treat this as a simulated maneuver. Real torque, shock tolerance, heat, actuator limits, wiring, clearances and contact compliance remain unverified. Small changes to mass or contacts may require retraining.

## Run tests

Copy inversion.mjs and belly-test.mjs to a working copy of the G browser app alongside simulation.mjs, belly.json and recovery.mjs. Use Node.js 22.18 with the app dependencies installed. The test fixture places the robot upside down only at the beginning of each trial. The checks verify that recovery leaves position and velocity unchanged at initiation and that there is no reset or external assist during the maneuver.

```powershell
npm ci
node belly-test.mjs
node inversion.mjs
```

## Reproduce the search

Use a fresh copy of this directory because the scripts write parameters and checkpoints. These commands use Windows x64, Visual Studio 2022 Build Tools with C++ and OpenMP, and Python 3.12. The training engine only supports the supplied models with the same joint and actuator ordering. Different numerical libraries or platforms can change the winning candidate.

```powershell
python -m pip install mujoco==4.2.0 numpy==2.6.0 scipy==1.18.1 cma==4.6.0
$mj = python -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
Set-Content -Encoding ASCII mjpath.txt $mj
.\build.cmd $mj
python tip.py bare tipB 171 -1 317
python continue.py bare tipD 165 614 1080 1
Copy-Item tipD.npy fixedD.npy
python stage3.py bare tipE 165 554 1080 1
Copy-Item tipE.npy fixedE.npy
python stage4.py bare tipG 145 354 1820 1
Copy-Item tipG.npy fixedG.npy
python stage5.py bare tipJ 145 411 2010 1
python assemble.py bare
python adapt.py F FA .33 246 tipJ
```

For just the final F adaptation, run the dependency and build commands followed by the last line, using the included tipJ.json. Compare FA.json against the supplied FA.json, then re-run the app tests in a scratch copy with FA.json as belly.json.
