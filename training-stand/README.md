# Standing and walking with varied servos

[Watch the live run](https://bherbruck.github.io/switchback/#stand) · [Motor model](../training-servo/) · [Launch preview](../app/launch.mjs) · [Feedback](../app/catch.mjs) · [Balance](../app/hind.mjs)

With servo variation enabled, the stock robot on Flat now previews takeoffs using the actual simulated gear gaps, shaft positions, pending bus packets and drive limits. It compares up to eight controllers while the four feet gather. Each candidate sees its own copy of the physics state. Only the chosen feedback coefficients go to the live controller. Preview scoring penalizes body pitch and roll error, tipping over, and the lowest corners of both upper legs approaching the floor.

After takeoff the controller adjusts its steps using pitch, body rate, roll, speed and the position of the center of mass relative to the feet. Neutral input still involves small alternating steps. **U** initiates the hop or landing. Selecting **Biped run** on Flat starts the automatic sequence, which includes a pause before landing. You can take over with the drive keys. Standard motors, the hoop fixture and the other courses retain the earlier controllers.

## Complete runs

The same 12 unseen motor configurations each ran twice on [the previous release](https://github.com/bherbruck/switchback/tree/5816056/app) and this release. The two approaches were neutral and full forward for 1.25 s before the hop. Each run had a 1.725 s rise, 0.7 s to catch, 3 s to balance or walk, 1.6 s neutral, a landing request and a final second on four legs. A clean run requires staying within the posture limits, no floor contacts outside the feet at 1 ms checks, and a settled landing within 10° of level.

| Clean runs | Previous | Current |
| --- | ---: | ---: |
| Stand from rest | 0/12 | 10/12 |
| Rise while walking | 1/12 | 9/12 |
| Total | 1/24 | 19/24 |

[Before](evidence/base-audit.json) · [After](evidence/final-audit.json) · [Test script](stand-check.mjs)

Three varied runs lost balance. Two others completed the motion with an upper leg touching the floor during launch. Both standard-motor tests passed. In a [separate ten-second hold](evidence/ten-seconds.json), 11 of the 12 new configurations stayed upright and landed, plus demo set 427. That test permits non-foot contact and measures drift from the end of the hop. The six older development profiles all completed the shorter [hop, walk and land sequence](evidence/profiles.json). That test uses a different start and accepts contacts.

## Training

1. On an RTX 4090, PyTorch trained ensembles of eight neural networks to predict rollout cost. Each guided round ranked 8,192 possible parameter sets on CUDA. CPU workers evaluated the shortlisted controllers and other perturbations in the same MuJoCo engine used in the browser. The deployed feedback law uses the selected weights directly.
2. The first [38 generations](evidence/stage1.jsonl) tuned a symmetric rear-leg correction at four points in the rise. The target is the [reference trace](../app/reference.json) of a successful standard hop. A [29-generation pass](evidence/clear.jsonl) added six front and rear leg terms and a clearance penalty. We selected a first pool from the first 21 generations while this ran. A [19-generation pass](evidence/focus.jsonl) emphasized difficult motors. Each generation compared 18 candidates on five profiles. These 7,740 simulated rollouts are training data. Earlier development seeds, including some from the first clearance audit, were reused in this search.
3. In parallel, CMA-ES optimized 22 feedback coefficients after a successful standard launch using 38 generations of 10 candidates on six perturbed starts each. The [balance training log](evidence/train.jsonl) and [selection results](evidence/selection.json) record the search. A separate [96-case comparison](evidence/heldout.json) switched on varied drives at the balance handoff. Successful balance and landing increased from 91 to 94 cases. Two reverse-command cases on seed 9919 regressed. The median maximum rolling torque RMS proxy increased from 1.16 to 1.28 N·m. This metric also counts partial windows at startup.

All results are simulated. Predictions use exact internal state, including body momentum and drive queues. Contact compliance and the torque-speed curve are approximations. The controller can exceed the [12 V rated servo torque](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/). Neither the torque cap nor a successful launch establishes safe current, temperature, shock loads or duty cycle. Physical testing is pending.

## Replay

Use Node 22.18 with the locked app dependencies. From the repository root, work in a disposable copy. These shell commands also run on WSL.

```sh
run=$(mktemp -d)
cp -R app/. "$run/"
cp training-stand/*.mjs training-stand/*.py "$run/"
cd "$run"
npm ci
node motors-test.mjs
node fork-test.mjs
seeds="817371 901447 214852 327679 654283 779810 551820 271648 409718 140827 854106 401803"
node stand-check.mjs 0 $seeds > audit.jsonl
node endurance.mjs 427 $seeds
node route.mjs 427
```

To rerun training, install NumPy, cma and CUDA-enabled PyTorch in an isolated environment. The original surrogate run used PyTorch 2.9.1 with CUDA 12.6. Run each sequence once in a fresh scratch copy because logs append and the scripts write local weights. Exact search paths can change with the platform.

```sh
python learn.py 6
python clear.py 10
python rank.py
python focus.py 10
python rankfocus.py
python combine.py
python optimize.py
python assess.py score test
```

[First selection](evidence/choices.json) and [second selection](evidence/options.json) list scenario seeds, coefficients by checkpoint key and measured results. The suffix w means the generation winner and c the updated center. The second selection preserves the first two controllers from the initial pool, then adds five. The final set also retains the third original controller. The two training workers evaluate launch through the earlier balance law. Final audits use the complete integrated controller, including the new balance corrections.
