# Switchback S8 D · four-legged policy updates

The original PPO checkpoint supplies the first two hidden layers of each neural network. This run fine-tunes the final dense weights and biases of the two flat-floor networks (fluid and swing) and the terrain network (policy) using evolutionary search. The foot-contact network, sensor calibration, inverse dynamics, gait planner and hind-leg controller remain unchanged.

## Reproduce

Use Node 22.18 or later. Work in a disposable copy of the released app folder, with its package-lock.json, six updated worlds and all simulation files. Copy trainD.mjs, summarizeD.mjs and original.json from this directory into that copy. Keep the existing nets.json in place because the browser simulation imports it at startup. The training script replaces that file with the best learned checkpoint. Run these commands in the copy.

    npm ci
    node trainD.mjs 8
    node summarizeD.mjs

The argument specifies the CPU worker count. To evaluate the existing checkpoint without retraining, use node trainD.mjs 8 --evaluate followed by node summarizeD.mjs. A lower worker count works on smaller hosts. To use the result, copy nets.json into the main app folder and rebuild the standalone HTML as described in DEVELOPMENT.md. The worker process imports the same MuJoCo 4.2.0 WASM binary and browser controller that drive the live robot. The runs use the updated 1.596 kg model with four fixed feet, twelve actuators and twelve hinges. No Python runtime, remote service or GPU is involved.

## Training design

The two searches use deterministic seeds of 599137 for terrain and −1769754645 for flat ground. A generation evaluates the incumbent, the current population center and seven pairs of opposite perturbations. Each pair perturbs individual final-layer parameters and also rescales whole output rows. The best four members update the center, with the best score retained across generations. The final runs use 12 terrain generations with nine routes apiece and 16 flat generations with six routes apiece. Each generation has sixteen members. The two selected searches total 3,264 episodes and 13,027,200 simulation steps of 1 ms each. These include incumbent reevaluations. Each episode starts from reset.

The loss uses relative RMS tilt, peak tilt, roll and pitch angular speed, changes in filtered linear and angular acceleration, servo effort and saturation duration. A penalty discourages loss of travel or steering speed. The worst individual loss also contributes to the objective. There is no target body height. The ST3215 model uses a 4.712389 rad/s no-load limit, a 2.94 N·m torque intercept and a 1.6 N·m simulation cap. They approximate the drive in simulation. Sustained hardware ratings require separate testing.

Training workers reuse deterministic planner trajectories for identical command histories. They recalculate policy observations, actions, torque limits and MuJoCo dynamics from scratch. Uncached evaluation follows training on the same fifteen routes, twenty separate test routes and the six scripted demonstrations. The independent routes include precise turn taps, continuous arcs, reversal, longer cruising and eight hill seeds unused in training. We discarded an earlier terrain candidate after observing saturation during a sideways transition and added two lateral routes plus another bank route to the final training set. The test routes are validation cases rather than a blind estimate of performance. Long demo routes may overlap training segments. Changing the model or gait can alter reproducibility.

## Model revision

The optimizer ran on the initial D rigid-foot worlds. The final D2 worlds shorten four knee-return collision boxes while keeping every inertia, joint and actuator unchanged. The centers move from −45.5 to −41.5 mm along local X and the corresponding half lengths change from 46.5 to 42.5 mm. All stored evaluation results are from the D2 rerun. All fifteen training routes reproduced their D measurements exactly with both sets of weights. One lateral test changed slightly and the six demo results were identical.

The commands above train on the supplied D2 worlds by default. To reproduce the exact D training geometry, edit only those four KReturn proxies in each scene of the scratch worlds.json to use the earlier dimensions before running the optimizer. Restore the supplied D2 worlds before using --evaluate.

## Simulation results

The comparison holds the fixed-foot model constant and changes only the balance networks. All twenty validation cases and six demos completed without a fall.

| Measurement | Original weights | Fine-tuned weights |
|---|---:|---:|
| Average RMS tilt across eight flat courses | 0.480° | 0.322° |
| Average flat linear jerk, m/s³ | 50.37 | 41.19 |
| Average flat angular jerk, rad/s³ | 281.44 | 224.56 |
| Actuator clipping across eight flat courses, ms | 158 | 0 |
| Actuator clipping across twelve other courses, ms | 141 | 139 |
| Actuator clipping across the six demos, ms | 307 | 135 |
| Average cruising speed, mm/s | 196.34 | 194.96 |
| Average pivot speed, degrees/s | 49.24 | 48.96 |
| Moving turn rate, degrees/s | 31.98 | 31.83 |
| Forward speed during a moving turn, mm/s | 90.81 | 90.37 |

The changes primarily helped flat walking. Rough-ground validation averages were essentially unchanged. The rail demo hit actuator limits for 32 ms, up from 25 ms. The bank demo still hit those limits for 77 ms. The fixed-foot design has not been tested on physical hardware.

## Reading the files

- original.json preserves the original four-network checkpoint including sensor settings.
- learning.json reports the training objective. Zero is the starting policy and lower is better. The values measure differences from the starting loss.
- baseline-train.json and tuned-train.json compare the training episodes before and after fine-tuning.
- before.json and after.json contain separate test and demo episodes.
- metrics.json summarizes the paired runs. Flat and terrain rows exclude demo runs. Each route has equal weight in the averages. The clipping counts are totals.
- The route metrics record RMS and peak tilt in degrees, roll/pitch RMS rate in rad/s and servo RMS torque in N·m. Linear and angular jerk use the change in acceleration sampled at 100 Hz after exponential filtering with a coefficient of 0.24. This differs from earlier offline Gaussian-filtered metrics. Each phase reports mean body-frame forward and lateral speed in mm/s, and yaw rate in degrees/s over its final 1.4 seconds, or the whole phase if shorter.

The learned coefficients apply only to the four-legged walking controller. Simulated limit hits can still occur. The contact estimator uses the previous sensor model. Neither servo heating, supply droop nor physical foot load has been validated by these runs.
