# Four-leg training with simulated STS3215 variation

[Drive with servo variation](https://bherbruck.github.io/switchback/#motors) · [Motor model](../app/motors.mjs) · [Training loop](reproduce.mjs) · [Paired results](evidence/)

Switchback uses a footstep planner, learned balance corrections and a foot support estimator. This release changes the planner and trains the final layers of three balance networks and three joint filter settings for each of two terrain groups. The support estimator, two-leg weights and self-righting trajectories are unchanged.

## What changed on four legs

We compared the [previous controller](https://github.com/bherbruck/switchback/tree/9cf342b/app) and this release in the same simulator. Each controller ran 24 held-out command sequences with standard motors and three more passes with a different motor seed for every run. Both completed all 96 runs without triggering recovery, a course boundary or a nonfinite height. This check allows heading error, sliding and contacts. It does not score whether every foot landed as intended.

| Varied motors | Previous | Current |
| --- | ---: | ---: |
| Flat forward speed, mm/s | 185.56 | 189.01 |
| Flat walking turn left / right, °/s | 31.22 / 31.93 | 34.48 / 35.23 |
| Flat strafe left / right, mm/s | 70.18 / 70.53 | 82.68 / 82.54 |
| Mean RMS roll and pitch rate, rad/s | 0.2982 | 0.2894 |
| Mean RMS tilt, ° | 1.64 | 1.66 |
| Mean peak tilt, ° | 3.48 | 3.60 |
| Time with any drive at its torque-speed limit | 37.54% | 37.26% |

The planner changes account for much of the improvement in steering. These comparisons include both planning and training. The average peak tilt on flat ground decreased from 1.68° to 1.58°. On other courses it increased from 4.38° to 4.60°. The robot moves more smoothly by the body rate measure and sometimes leans further. With standard motors, mean RMS body rate fell from 0.2216 to 0.2056 rad/s.

Each pass covers eight flat commands, four ripple, bank or gate sequences, six hill layouts and six rail layouts. Speed and yaw are body-frame averages over the final 1.4 s of each specified segment on flat ground. Each direction has just three varied profiles. Body measures average equally over all 72 varied runs, sampling every 10 ms after 180 ms. Tilt includes bank angle. The lin and ang fields summarize changes in filtered acceleration. The effort feature is a training cost with startup samples included in the numerator. Use the per-shaft rolling RMS for load comparisons. Pass 0 is standard, passes 1 and 2 use eight substeps per ms, and pass 3 uses the browser setting of four. Different seeds on each pass preclude attributing differences solely to resolution.

## Motor assumptions

The [FEETECH ST-3215-C018 specifications](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/) give up to 0.5° backlash and, at 12 V, 0.222 seconds per unloaded 60°, about 0.98 N·m rated and 2.94 N·m stalled. [Waveshare](https://docs.waveshare.com/ST3215_Servo) lists 4,096 encoder positions per revolution. Verify the model suffix and firmware on the actual servos.

- A separate output-referred shaft for each motor drives its joint through two compliant MuJoCo stops. The assumed total gap ranges from 0.03° to 0.50°. Soft stops allowed up to 0.125° additional travel in the varied release tests. We split the original armature 80/20 between shaft and joint.
- Commands and local angle feedback use 4,096 counts. Sets share a 5–13 ms update period and a 1–6 ms delay. Knee velocities used for learned balance are sampled, quantized and delayed. The estimator and previews still have access to simulator state. Launch and recovery forecasts use standard actuators. The slalom demo steers with simulated position and heading.
- We vary motor speed, torque, gains, zero error, damping, friction and torque slew. The supply starts at 10.5–12.5 V and sags by up to 0.52 V as a function of simulated load. These ranges and the linear torque-speed approximation are engineering assumptions. Bus traffic, firmware acceleration, wiring losses and battery chemistry need measurements.
- A 1.6 N·m peak command cap applies in both modes. The limited-time metric counts each millisecond once if any shaft request exceeds its speed-dependent cap during any substep. The highest sampled trailing one-second RMS was 0.663 N·m, with peaks of 1.6 N·m. Neither metric establishes thermal safety. Current, winding temperature, sustained duty and impact loads remain unvalidated.

## Other maneuvers in the original servo release

See [the newer standing results](../training-stand/) for the updated flat-ground controller.

The [separate stress runs](evidence/stress.json) use one standard set and six varied sets. All seven slalom demos crossed 2.27 m without gate contact at the 1 ms checks. The standard flat hop, drive and landing, bare inverted recovery and hoop recovery passed. With varied drives the respective results were 0/6, 0/6 and 4/6. For the hop test, the robot must launch near the specified pitch, advance over 90 mm and return upright to four legs. For recovery the final posture must be upright and out of the recovery state. These are short, fixed scenarios.

## Reproduce the results

Run `node summarize.mjs` here to read the checked-in evidence. For a fresh run with Node 22.18 and MuJoCo 4.2.0, use a disposable copy from the repo root. Commands below use a POSIX shell. Adjust 11 to your worker count.

```sh
run=$(mktemp -d)
cp -R app/. "$run/"
cp training-servo/*.mjs training-servo/previous.json "$run/"
cp training-servo/evidence/baseline.json "$run/"
cd "$run"
npm ci
node motors-test.mjs
node reproduce.mjs 11 validate nets
node summarize.mjs . nets
node gait-audit.mjs new-audit.json baseline.json
node profiles.mjs
```

To retrain from the previous weights, continue in the same folder.

```sh
node reproduce.mjs 11 train
node reproduce.mjs 11 tune flat
node reproduce.mjs 11 tune terrain
node select.mjs
node reproduce.mjs 11 validate final
node summarize.mjs . final
```

The evolutionary search evaluates 11 candidates on six commands per generation. Half the commands per generation use varied drives with three substeps. The search uses 14 terrain generations and 16 flat generations, or 1,980 rollouts. Mirrored perturbations change output weights, biases and joint filter times. The best four candidates update the center. Scores combine tilt, body motion, effort, limiting, tracking and a worst-route penalty. Only deterministic planning work is reused during search and tuning. The validation runs recompute everything.

The prior, flat search and selection versions of the planner are preserved here. Final validation uses the shipping planner including its revised moving turn entry. [Generation logs](evidence/learning.json) record winners and reference runs. [Selection scores](evidence/ranking.json) use six fresh motor sets and six flat or nine terrain standard runs. Lower scores win. The chosen terrain checkpoint improved the combined score but its varied-only score was worse than baseline. The selector pins flat generation 9 and terrain generation 8, indexed from zero. A clean replay reproduced the shipped network values exactly.

See [gait measurement conventions](gait-audit.md) for the separate standard-motor contact and slip audit. The raw paired files use the previous and final prefixes. The results file records standard steering tests and course demos.
