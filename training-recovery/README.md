# Getting back onto four feet

[Try hills](https://bherbruck.github.io/switchback/#hill-roll) · [Try rails](https://bherbruck.github.io/switchback/#rail-roll) · [Preview code](../app/forecast.mjs) · [Recovery logic](../app/recovery.mjs) · [All 180 paired trials](evidence/drops.json)

Press **I** for a new inverted drop on the current course. Press **X** to attempt recovery where the robot fell. Press **X**, **Esc**, **Space** or **Stop** to interrupt. A failed attempt leaves the chassis where it stopped. The **K** hoop trial is a separate experiment on Flat.

## What was trained

The controller combines hand-written decisions with joint trajectories optimized by CMA-ES. The search runs on CPU in native MuJoCo. It varies the duration and six joint targets of each pose, repeating the left and right commands at the front and rear. The browser receives the selected timings and angles. There is no neural network deciding each recovery command.

* [Branches](branches.py) test 45 timing variants in each direction on 90 training falls. [Collect](collect.py) extracts intermediate states from promising swings.
* [Hook](hook.py) and [finish](finish.py) train two ways of completing the roll from different points in the swing. Fitness rewards upright orientation, sustained balance at the end and shallow contact penetration.
* [Scoot](scoot.py) optimizes three short displacement motions. [Away](away.py) optimizes clearance from the first slalom gate. The runtime also checks mirrored motions.
* The [browser](../app/forecast.mjs) previews candidate motions while gathering the legs, using an independent data buffer and the same collision model and servo limits. It scores predicted tilt and angular speed and tests different finishes. The preview budget is 24 steps per live millisecond during the 1.8 second gather. Playback can slow down on busy devices.
* A selected trajectory runs as timed motor targets with servo feedback. If still overturned after landing, the controller may plan one more time. This second phase can follow either a shuffle or an unsuccessful roll. It returns control after sustained low body speed, upright orientation and at least two feet in contact. The simulator never resets the live free joint to rescue a fall.

## Results

The first two sets informed development. The third used fresh drop poses and terrain seeds after the final controller changes. Each set includes 12 releases per course. Tests alternate initial left, right and upside-down poses with randomized yaw, pitch, position and roll offsets. The robot settles for 1.5 seconds before one recovery request. Most falls finish on the lid. The two versions use the same 1.589 kg chassis, 30 mm feet, 1 ms step and 1.6 N·m servo cap. The [baseline](https://github.com/bherbruck/switchback/tree/00befcc) had one attempt per request. The new version can use two phases.

| Course | Earlier | New | New on fresh set |
| --- | ---: | ---: | ---: |
| Ripples | 1/36 | 33/36 | 12/12 |
| Cross slope | 0/36 | 31/36 | 10/12 |
| Random hills | 0/36 | 32/36 | 10/12 |
| Random rails | 5/36 | 33/36 | 12/12 |
| Slalom | 1/36 | 17/36 | 7/12 |
| **Total** | **7/180** | **146/180** | **51/60** |

The earlier controller passed 2/60 on the fresh set. Of the 51 new successes, 34 finished in one phase and 17 needed the second phase. Median successful recovery took 5.34 simulated seconds in that set. The [test](../app/drop-test.mjs) requires a return to manual within 12 seconds, a body vertical component above 0.89, and an upright robot with no fall handler after 950 ms of commanded forward driving. Distance traveled is recorded separately. The test also checks elapsed physics time, actuator forces, absence of external assistance and continuity of the live model.

**Simulation limits.** The preview can see the full simulator state and terrain geometry. An IMU alone cannot supply that information. The peak overlap of collision shapes was 16.039 mm overall and 14.623 mm among successful trials. That is substantial at this scale. Real impacts, current, temperature, grip, wiring and clearances need physical validation. Do not run these targets directly on hardware.

## Reproduce

Install the app dependencies with `npm ci` in `app` using Node 22.18 or later. From this directory, run `python drops.py check 3 12` for the fresh set. Use 1 or 2 for the development sets. Each scene gets its own process and seeded random stream. For the baseline, copy the same test file and driver into a separate checkout of 00befcc at their respective paths.

For training, install the versions in requirements.txt and use a Windows x64 Visual Studio developer prompt with OpenMP. Pass the directory containing mujoco.dll and the include directory to build.cmd. The native evaluator runs in its own process and loads the 39 generated scene files. These commands regenerate candidate files locally, leaving the browser assets unchanged.

```text
python -m pip install -r requirements.txt
python -c "import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent)"
build.cmd "<printed directory>"
python drops.py train 0 18
python branches.py
python collect.py
python hook.py
python finish.py
python scoot.py
python away.py
python export.py
```

Compare hook.json, finish.json and shift.json with the files in app before replacing them. The training snapshot includes the baseline's first millisecond of motion when the original trigger fired exactly at 1050 ms. Search logs in evidence record the training runs. Small numerical changes in contact integration can change which candidate wins. Re-run the drop suite after changing trajectories.
