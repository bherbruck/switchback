# Four-leg controller

The flat controller blends the flow and free PPO policies. The other five scenes use the terrain policy. The browser also runs a small foot contact estimator from simulated servo and IMU feedback.

- The flow, free and training folders contain the recorded input banks, C++ environment pools, training curves, PyTorch code and Windows retraining scripts. Use a separate copy with CUDA PyTorch, NumPy, uv and Visual Studio 2022 Build Tools. Each Retrain.cmd writes its own rerun folder. The original flat runs used 2,048 environments with 24 decisions per rollout. Earlier checkpoints were selected for motion and motor demand.
- fluid.npz, swing.npz, policy.npz and footnet.npz are the deployed source checkpoints. To export the four networks to the browser, run python ../app/export_nets.py with Python 3.12 and NumPy. Then rebuild the page.
- To regenerate estimator examples, run collect.py followed by learn_feet.py in a working copy with MuJoCo 4.2, NumPy, SciPy and CUDA PyTorch. The simulations label the observations for training.
- These runs used the earlier S8 model. The deployed browser includes the J1 roll assembly update. See the [developer guide](../DEVELOPMENT.md) for the separate rise and rear-leg driving controllers.
