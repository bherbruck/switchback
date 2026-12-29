# Four-legged gait audit

Run with the app dependencies installed and gait-audit.mjs beside simulation.mjs. The reference was produced with Node 22.18 and MuJoCo 4.2.0 using the app's WASM physics and controller.

    node gait-audit.mjs baseline.json

To compare another app build, place the same script beside its simulation.mjs and pass the saved reference as a second argument.

    node gait-audit.mjs candidate.json baseline.json

Results include the route definitions, input hashes, a compact overview, individual joints, phase summaries, and optional candidate-minus-reference deltas. A missing delta means a route failed or ran for a different duration. Command tuples contain milliseconds, forward, lateral, and turn on a normalized scale. The test runs nine separate simulations with policy and support trim enabled, no hoops, no pushes and zero height offset. Each starts with 900 ms of unscored settling. Starts, reversals and turns count towards all load and slip statistics. Only the per-command steady summaries exclude the first 750 ms of that command.

## Baseline

All nine routes completed 62.4 seconds of scored motion without recovery, terrain bounds termination or non-foot ground contact over 1 N. Straight running averaged 166.8 mm/s over the full six seconds and 186.7 mm/s after the first 750 ms. Full moving turns gave +31.8 and −32.0 degrees/s at 88.5 and 91.5 mm/s forward. Pure lateral commands achieved +70.3 and −57.6 mm/s.

| Route | Slip mm/stance | Peak torque Nm | Highest joint RMS Nm | Worst joint ms above 0.98 Nm | Worst knee ms above 0.98 Nm | Clipped ms | Support F1 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Straight | 1.61 | 0.678 | 0.314 | 0 | 0 | 0 | 0.950 |
| Moving turns | 1.77 | 0.878 | 0.319 | 0 | 0 | 0 | 0.958 |
| Lateral and reverse | 1.21 | 0.802 | 0.323 | 0 | 0 | 0 | 0.970 |
| Combined inputs | 1.63 | 0.977 | 0.316 | 0 | 0 | 0 | 0.963 |
| Ripples | 3.45 | 1.600 | 0.302 | 105 | 43 | 36 | 0.929 |
| 12° bank | 4.99 | 1.600 | 0.436 | 335 | 0 | 63 | 0.933 |
| Hills | 2.26 | 1.600 | 0.294 | 31 | 0 | 3 | 0.967 |
| Hills seed 51193 | 2.81 | 1.018 | 0.296 | 9 | 0 | 0 | 0.968 |
| Rails | 4.14 | 1.600 | 0.295 | 195 | 0 | 147 | 0.973 |

The front-left hip on the bank exceeded 0.98 Nm for 335 ms total, at most 49 ms continuously. The rear-right knee on ripples reached 1.215 Nm. Across the full test, one or more motors exceeded the threshold for 1,088 ms. One or more commands clipped for 249 ms. Clipping follows the controller's instantaneous limits, so a high-speed command can clip below the torque threshold.

## Measurement conventions

- Every sample covers one millisecond. For each toe we sum static-ground contact normal force and classify load at 1 N. Slip is the tangential speed of the contacting foot material from the MuJoCo point Jacobian and pre-integration velocities. Simultaneous contacts on one foot are weighted by their normal forces. The slip speed statistics in mm/s count each loaded foot once per sample.
- Path is integrated slip distance in mm for loaded episodes at least 25 ms long ending during the route. An episode already in progress at launch starts counting at launch. Drift measures net horizontal toe-center travel in mm and includes rolling. The support score compares each live estimated foot load against the same force classification, including estimation latency and the app's modeled sensor noise.
- Forward and lateral velocities project horizontal center-of-mass motion into the current heading frame in mm/s. Vertical velocity is world Z in mm/s. Yaw rate is unwrapped heading change in degrees/s. Tilt in degrees uses world vertical, so it includes the bank angle. Body angular rates are in rad/s.
- Joint torque comes from the modeled actuator output at the joint in Nm. Peak uses absolute values. Over-threshold times are wall-clock ms per joint. The largest individual RMS, peak and duration may occur on different joints. Powered velocity uses positive mechanical power samples. Joint rates are in rad/s and angle error in degrees. RMS one-sample changes of body angular velocity and joint torque indicate high-frequency motion and impact. Acoustic noise is outside the model.
- These results characterize a simulation. Contact compliance, load classification, motor dynamics, battery sag and thermal behavior require hardware validation. The 0.98 Nm threshold is a reporting convention and cannot establish a safe continuous duty cycle.
