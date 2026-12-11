# TVC hover-recovery reinforcement learning

The experiment compares a simulated `fast_plus` reference, the existing command-driven disturbance observer (ESO), and PPO policies that request bounded two-axis body-moment residuals upstream of the archived allocator. The PPO variants see the same current observations. One also receives recent issued gimbal commands. Newton runs the 6-DoF rigid body on CUDA with the same TVC actuator chain and flight controller. Isaac Lab uses its bundled Newton MJWarp backend for the separate installation smoke test.

[Benchmark findings](RESULTS.md) · [Summary CSV](../../../out/attitude_learning/rl_recovery_20261114/summary.csv) · [Isaac Lab 3.0 release](https://github.com/isaac-sim/IsaacLab/releases/tag/v3.0.0)

## Experiment

- The frozen archive owns mass, inertia, gimbal travel, motor surface, asymmetric ring dynamics, the historical motor command cap (0.90), and the collective request cap (1.25 vehicle weights). The 100 Hz controller applies the PPO correction at 25 Hz, bounded to ±0.035 N·m per axis and slewed at 0.50 N·m/s. The allocator enforces the original angle and thrust constraints.
- The current observation contains tilt error, gyro rates, horizontal position and velocity error, height error, and normalized thrust request. The second policy also receives issued commands for both rings at 40, 80, 120 and 160 ms before the policy action. Both receive simulated state with the same declared noise. Training randomizes voltage, effective lateral moment arm, servo delay and bandwidth, force/moment model, and starting state and push parameters. Each episode holds its voltage fixed. The frozen plant hypotheses and noise amplitudes remain estimates.
- Synthetic initialization retains PID and actuator history from two U135 origins while constructing the translational start and scaling attitude/rates. The U139 runs retain their measured-origin state and command history and simulate all subsequent vehicle response. The 0.55 s U139 strong case is a censored response segment. Four quiet synthetic controls have zero added push and initial tilt, with inherited filter and actuator memory and modeled constant bias.
- Python trains both PPO variants at each of three seeds for 98,304 policy steps. Evaluation uses every final checkpoint on 36 frozen synthetic cases and 15 U139 branches (five initial states under three previously frozen models). The Newton training follow-up uses one history policy, seed 70, and a shorter 65,536-step budget. Cross-backend replay uses all six Python-trained policies. The U139 results are retrospective counterfactuals. Their branches share a single flight and related model assumptions.
- A simulated trajectory ends at 45° tilt or zero geometric clearance. Run completion and settling are distinct measures. Settling requires holding XY error ≤0.25 m, height error ≤0.10 m, tilt ≤5°, horizontal speed ≤0.15 m/s and vertical speed ≤0.10 m/s through the final 0.5 s. Continuous error summaries include only scenarios that every comparator and seed completed, so early exits cannot improve error by shortening the window. The ESO comparator also uses command-driven allocation effectiveness and reference feedforward from the existing implementation.

## Reproduction

Run these commands from the repository root. The flight-log inputs and verified archive in `out/attitude_learning/research_selection/isolated_full_loop` are required. All checkpoints, logs, tables and figures are written beneath `out/`.

```powershell
uv venv --python 3.13 out/rl-python
uv pip install --python out/rl-python/Scripts/python.exe 'torch==2.10.0' --index-url https://download.pytorch.org/whl/cpu
uv pip install --python out/rl-python/Scripts/python.exe stable-baselines3==2.9.2 numpy scipy pyyaml matplotlib pandas osqp pyulog casadi cvxpy scikit-learn pytest
$env:OMP_NUM_THREADS='1'
$env:OPENBLAS_NUM_THREADS='1'
out/rl-python/Scripts/python.exe -m pytest studies/attitude_learning/rl_recovery/test_recovery.py -q
out/rl-python/Scripts/python.exe -m studies.attitude_learning.rl_recovery.campaign all --workers 6
out/rl-python/Scripts/python.exe -m studies.attitude_learning.rl_recovery.summarize
```

Install the pinned Isaac Lab release in `out/`. Isaac Lab 3.0 defaults to headless for the command below. The GPU replay uses Newton 1.6.1 and Warp 1.17 from that install.

```powershell
git clone --branch v3.0.0 --depth 1 https://github.com/isaac-sim/IsaacLab.git out/isaaclab-v3
Push-Location out/isaaclab-v3
uv run --locked isaaclab train --rl_library rsl_rl --task Isaac-Cartpole-Direct physics=newton_mjwarp --num_envs 32 --max_iterations 4
Pop-Location
uv pip install --python out/isaaclab-v3/.venv/Scripts/python.exe casadi stable-baselines3==2.9.2 pyulog osqp pytest
out/isaaclab-v3/.venv/Scripts/python.exe -m studies.attitude_learning.rl_recovery.newton_backend compare
out/isaaclab-v3/.venv/Scripts/python.exe -m studies.attitude_learning.rl_recovery.newton_backend train
```

The Newton TVC adapter uses the semi-implicit rigid-body solver with the calibrated body inertia, pivot and ring reaction. The established actuator queues and TVC controller still run in Python. The cross-backend evaluation measures integrator sensitivity for a shared model. Loaded gimbal response and real-world policy performance require separate physical evidence.
