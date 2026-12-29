# Two-leg terrain training

[Run the hills](https://bherbruck.github.io/switchback/#hills) · [Run the rails](https://bherbruck.github.io/switchback/#rails) · [Live controller](../app/hind.mjs) · [Coefficients](../app/rough.json)

Select **Random hills** or **Step rails**. **Biped run** restarts the current layout, waits 950 ms, hops onto the rear feet, commands forward for 13.5 seconds after the rise, then requests a landing. **Take over** or any steering input hands control back. **U** changes stance. **N** generates another layout, **R** repeats it, and selecting a course restores its original layout.

## Paired tests

Both controllers used the same revised foot CAD, 1.588943 kg inertial model, 15 mm contact radius, 1 ms physics step and torque-speed curve. The baseline used hind.mjs from Git tag v1.1.0 with the new terrain generator. The randomized tests use 32 identical seeds per course for both controllers. A separate test covers the original hills and original 5 and 6 mm rails.

| Course | Previous | Trained |
| --- | ---: | ---: |
| Original hills | 0/1 | 1/1 |
| Original Step rails | 0/1 | 1/1 |
| Shuffled hills | 0/32 | 30/32 |
| Shuffled rails | 2/32 | 31/32 |

A pass requires 13.5 seconds of upright walking, over 1 m forward on hills or both rear foot centers beyond the last rail in X, and a return to manual with tilt below 16° within 2.4 seconds. This criterion allows stepping on rails and lateral drift. It does not require continuous four-foot contact after landing. Random rails have six independently spaced boxes in each lane, heights from 4 to 8 mm, widths from 6 to 14 mm and center spacings from 105 to 190 mm. Rendering and collisions use the same dimensions.

The [test data](evidence/) include failures. Each test and fresh file holds 20 and 12 layouts respectively. The first batch informed the decision to retain rail-specific training. The final 12 were a separate check, with 11 hill and 12 rail successes. Neither group supplied optimization rollouts. The three unsuccessful seeds were 38349 and 64164 on hills and 29210 on rails. The bad field counts contact observations involving neither rear foot during the walking interval. This occurred in 19 of 31 successful random rail runs. The simplified lower-leg boxes can scrape rails. Forward distance alone cannot establish toe clearance. The mixed tests instead request a pause, forward motion, left and right turns, another pause and a landing. They returned to manual in 19/20 hill and 20/20 rail trials. They have no distance requirement.

## How it learned

The search used native MuJoCo 4.2 on CPU, OpenMP and CMA-ES. The browser runs the winning coefficients directly. The gait adjusts the existing phase-based leg targets from body motion, angular momentum, relative rear foot height and steering error every 5 ms. These corrections fade at low forward speed. The hill launch adds a spline to the joint targets. A second simulation evaluates possible launch timings against the current world. The controller has access to exact simulator state and that predictive model. It cannot run on the physical robot without state estimation, actuation and timing work.

- [Walking](evidence/train.log) optimized 30 coefficients for 80 generations of 16 candidates. Each started from an upright state on randomized terrain. The export uses the best periodic validation mean.
- [Hill launch](evidence/hop.log) optimized 36 symmetric joint offsets for 71 generations of 16. The saved walking checkpoint chosen.json was held fixed in that search. The live controller uses the final gait.json.
- [Rail refinement](evidence/railtrain.log) optimized from the walking policy for 57 generations of 16, with randomized starting offsets and a penalty for contacts outside the two supporting feet.
- The updated rim also changed self-righting. The [rocking search](evidence/righting.log) used the previous training-I/tuneG.py workflow with rim.xml, initial-belly.json, sigma 0.14 and seed 967. Other seeds were tested. The [browser audit](../app/recovery-audit.json) returned to manual in all six trials at the simulated 1.6 N·m peak cap. Compliant contacts included up to 6.30 mm overlap. Real actuation, traction, sustained torque and material compliance remain unverified.

## Reproduce

Install the app dependencies with npm ci in app/ using Node 22. From a separate scratch directory run the following with paths adjusted to the checkout.

~~~sh
node ../app/trail-test.mjs
node ../app/rough-test.mjs original 3 1
node ../app/rough-test.mjs original 4 1
node ../app/rough-test.mjs test 3 20
node ../app/rough-test.mjs test 4 20
node ../app/rough-test.mjs fresh 3 12
node ../app/rough-test.mjs fresh 4 12
node ../app/rough-test.mjs mixed 3 20
node ../app/rough-test.mjs mixed 4 20
~~~

For the baseline, substitute the v1.1.0 copy of hind.mjs in a disposable checkout, keeping this revision of the other modules. To reproduce the CPU searches on Windows, work in a disposable copy of training-terrain with app/ as a sibling. Install Python packages numpy, scipy, cma and mujoco==4.2.0. Use Visual Studio 2022 Build Tools and PowerShell.

~~~powershell
New-Item -ItemType Directory -Force env
node ../app/rough-data.mjs
$mj = python -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
.\build.cmd $mj
.\launch.cmd $mj
.\rails.cmd $mj
python train.py
python hop.py
python railtrain.py
python export.py
~~~

The exporter writes rough.json in the working directory. Test any new coefficients in the browser app before promoting them. The search is sensitive to floating-point behavior and contact timing.
