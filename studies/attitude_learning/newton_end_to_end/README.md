# End-to-end TVC control in Newton

[Frozen comparison results](RESULTS.md)

## Simulator and training stack

The TVC workload calls the standalone Newton `SolverSemiImplicit` rigid-body solver, Warp kernels for the gimbal and motor response, and the RSL-RL PPO runner. These packages run from the Isaac Lab 3.0 environment. The earlier cart-pole check runs an Isaac Lab task with Newton MJWarp. The TVC task uses its own Newton model and actuator code. Full Isaac Sim provides an optional RTX renderer, Kit tooling and a ROS bridge. The hover benchmark uses state observations and a geometric ground cutoff, so its transfer evidence comes from the archived actuator model and matching the reference trajectories. [Isaac Lab installation and optional Isaac Sim](https://docs.nvidia.com/isaaclab/3.0/isaac-lab/installation) · [Newton project](https://github.com/newton-physics/newton)

The actor commands motor A, motor B, inner gimbal angle and outer gimbal angle. It receives estimated position error, velocity, attitude, body rates, battery voltage and four recent issued actuator commands. The controller has no PID, observer, gain scheduler or learned residual in its command path. The training curriculum carries the calibrated actuator state and command queues into each episode and randomizes the condition of the vehicle and the disturbance. The actor never sees the hidden servo positions, applied disturbance, physical model selection or plant randomization values.

## Training and scoring

- RSL-RL PPO runs on CUDA with 32 rollout decisions per environment per update and 128 updates per seed. Seeds 70, 173 and 274 each produce 4,194,304 policy decisions with 1,024 bodies and 33,554,432 with 8,192 bodies. Every last checkpoint is evaluated. Zero policy output maps to fixed hover PWM and centered rings at initialization. There is no demonstration or imitation pretraining.
- One policy decision is held for 40 ms. The 2 ms Newton rigid-body solver and calibrated actuator dynamics run on the GPU during training. The motor map supplies total thrust and axial torque, with the same offline voltage correction as the previous study. The two-axis gimbal model retains asymmetric limits, delay, damping, slew and ring reaction. Contacts use the existing geometric clearance cutoff.
- The mapper clips motor commands to 0–0.90 and the asymmetric ring angles to the archived ranges. A motor pair outside the nominal 1.25-weight collective or ±0.04 N·m axial torque envelope is projected toward the fixed hover pair. The map does not add any state-dependent stabilization. The collective cap constrains the uncorrected motor-map force, consistent with the historical comparison convention.
- The held-out comparison runs PID, ESO and all three learned policies through the same GPU Newton reference adapter, using the previous campaign’s exact scenario manifest. This adapter uses Python for the calibrated actuator queues and Newton for the rigid body. The training batch implementation is tested against the matched adapter with a nonzero push and extra delay. The comparison keeps the original scenario starts and simulated disturbance forces, but the direct policy issues its own commands beginning with the first decision.
- The 36 synthetic cases are four seconds long. There are also 12 three-second U139 continuations and three censored 0.55 s branches from U139’s strong push, all simulated. The continuous-error summary uses only those cases that every compared policy and baseline completed. Reported settling uses the existing final-half-second thresholds. The simulator checks the 45° tilt and zero-clearance termination conditions. Neither simulator continuation is a physical replay of the flight after its start.

## Reproduction

Run from the repository root. The [previous RL study](../rl_recovery/README.md) documents the Isaac Lab runtime, the frozen archived vehicle sources and the baseline scenario manifest required here.

```powershell
$env:OMP_NUM_THREADS='1'
$env:OPENBLAS_NUM_THREADS='1'
out/isaaclab-v3/.venv/Scripts/python.exe -m pytest studies/attitude_learning/newton_end_to_end/test_direct.py studies/attitude_learning/rl_recovery/test_recovery.py -q
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.run all
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.run all --envs 8192 --out out/attitude_learning/newton_end_to_end_8192_20261114
```

The [output directory](../../../out/attitude_learning/newton_end_to_end_20261114/) holds the configuration and hashes, training checkpoints, exported actors, TensorBoard events, traces, metrics and figures. `--out` selects a separate experiment directory. `evaluate` reruns the frozen comparison using the saved actors under that directory. This is an offline research entry point.

## Checkpoint continuation

Seed 70 from the 1,024-vehicle run finished the most disturbance tests of the prior direct policies. `continuation.py` loads that actor and its observation normalization, verifies its pretraining outputs, and initializes a fresh critic and Adam state for the revised reward. The controller, observations, command bounds and 25 Hz period are the same. This run increases the training emphasis on angular braking, and draws quiet, moderate and demanding starts only from the U135 actuator prefixes and synthetic randomization. The starting policy was selected on the already-inspected recovery benchmark, so the resulting comparison is retrospective.

```powershell
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.continuation all --envs 65536
```

The default run uses 224 updates at 32 steps and 65,536 vehicles per update. [Continuation outputs](../../../out/attitude_learning/newton_end_to_end_continuation_20261114/) include the final actor, its four-output traces, the matched PID and ESO comparison, and the paired comparison against the original seed 70. [GPU scaling logs](../../../out/attitude_learning/newton_end_to_end_continuation_scaling/) retain the short measurements used to choose the batch size.

## 100 Hz training and validation

The 100 Hz run starts from the continued actor. It samples four issued command pairs at approximately the same physical ages as the 25 Hz actor, retains the 32 observation inputs, and updates all four outputs every 10 ms. Newton still integrates at 2 ms with the same measured actuator maps and delays. The new sampling mixture is 14% quiet, 50% moderate pushes at 0.55–3.35 N, and 36% stronger pushes at 2.65–5.55 N. The push duration is 0.12–0.245 s. Voltage, servo response, moment arm, initial state and measured-state noise remain variable. Push forces are synthetic.

The dimensionless training cost is

```text
C = 1.45 ||e_xy / 0.65 m||² + 1.15 ||v_xy / 0.85 m/s||²
  + 1.25 (e_z / 0.27 m)² + 0.30 (v_z / 0.55 m/s)²
  + 1.05 (tilt / 0.27 rad)² + 0.16 ||omega_xy / 1.4 rad/s||²
  + 0.035 (omega_z / 1 rad/s)² + 0.025 ||delta_u / s_u||²

r = 0.01 [1.25 exp(-0.30 C) + 0.30 - 0.075 min(C, 14)] - 4 I_exit
```

`e` is the position error, `v` is velocity and `omega` is body angular rate. The command-change scales `s_u` are 0.16 for each normalized motor and 0.12 rad for each gimbal. The PPO loss minimizes the negative clipped surrogate plus its clipped value loss and subtracts `0.0006` times policy entropy. The actor ratio clip is 0.2, value-loss weight is 1.0, adaptive target KL is 0.008, initial learning rate is 0.00018, `gamma` is 0.998 and GAE `lambda` is 0.985. The warm start loads the actor and its normalizer and initializes the critic and optimizer anew.

```text
ratio = π_new(a | s) / π_rollout(a | s)
V_clip = V_rollout(s) + clip(V_new(s) - V_rollout(s), -0.2, 0.2)

L = -mean[min(ratio A, clip(ratio, 0.8, 1.2) A)]
    + mean[max((V_new - R)², (V_clip - R)²)]
    - 0.0006 mean[entropy(π_new)]
```

`R` is the estimated return and `A` is the normalized GAE advantage. Each update uses four passes over 16 minibatches and clips the gradient norm at 1.0. Motor A/B are independently requested within 0–0.90 normalized PWM, with a shared projection to the 1.25-weight nominal thrust cap and the ±0.04 N·m axial torque cap. The inner and outer ring limits are −6.98° to +6.46° and −6.86° to +6.77°. The actor has no conventional regulator in its feedback path. The retained PID and ESO comparison controllers have their own archived settings.

For reference, `fast_plus` uses lateral angle gain 2.25, rate proportional gain 9.0, rate integral gain 4.8, an integral contribution cap of 3 rad/s² and a 5 Hz command filter. Its GPS outer loop uses position gain 0.05, velocity proportional gain 0.10, and velocity integral gain 0.01 with an 8° target limit and 3°/s slew. The ESO comparator uses the same base controller and a 0.5 Hz disturbance observer with command-driven actuator effectiveness and reference feedforward. These are the archived benchmark settings.

The protocol freezes 20 validation scenarios and 40 fresh synthetic test scenarios with separate RNG seeds before optimization. Checkpoint selection first maximizes completed validation push cases, then total completions, then minimizes mean validation peak drift with a declared 20 m score for an incomplete case. The selected checkpoint is scored on the fresh split and the original 51 scenarios. Track each completion count alongside drift on jointly completed cases to avoid crediting an early exit with small drift. The fresh test uses the same plant family and measurement assumptions, so it measures generalization across simulated conditions.

```powershell
out/isaaclab-v3/.venv/Scripts/python.exe -m pytest studies/attitude_learning/newton_end_to_end/test_rate100.py -q
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.rate100 all
out/isaaclab-v3/.venv/Scripts/python.exe -m studies.attitude_learning.newton_end_to_end.rate100_report
```

## Soft Actor-Critic at 100 Hz

This run starts from the selected PPO 100 Hz actor. A short imitation warm-up adapts its mean outputs to SAC's tanh action mapping using observations collected in the training simulator. The actor keeps the PPO observation normalizer. Twin critics and target networks train from a CUDA replay buffer holding 8,388,608 transitions. The four-output action interface, 10 ms decision period, 2 ms Newton substep, physical actuator maps and limits, and the 100 Hz drift reward above are shared with PPO. SAC raises the strong-push fraction from 36% to 44% and trains with strong-tail amplitudes of 2.55–5.85 N. The overlap in amplitude with moderate cases is intentional. Push direction and duration vary independently.

Each cycle collects four steps from 32,768 Newton vehicles and makes 16 gradient updates with 8,192 replay samples per update. The actor and critic learning rates are 0.00012 and 0.00025. Soft target mixing is 0.005 and discount is 0.998. The Gaussian uses a tanh likelihood correction and learns a shared entropy temperature from a target entropy of −5.5; the temperature is bounded to 0.0007–0.025. Both tilt or clearance exits and the five-second limit end the replay return. [SAC paper](https://proceedings.mlr.press/v80/haarnoja18b.html) · [SAC algorithms and applications](https://arxiv.org/abs/1812.05905)

Validation compares six trained checkpoints and the warm-up checkpoint on 20 independently generated trajectories. The selection order is strong-push completions, all push completions, total completions, and lower average peak drift with a 20 m penalty for exits. The selected actor is compared with PPO, PID and ESO on the same 51 original branches and the 40 prior PPO test cases. It also runs an independently seeded set of 40 fresh scenarios with all four controllers. The independent split measures generalization to different simulated conditions within the same model family. The trained-only command below selects among checkpoints that received SAC updates and repeats the matched comparison.

```powershell
out/isaaclab-v3/.venv/Scripts/python.exe -m pytest studies/attitude_learning/newton_end_to_end/test_sac100.py -q
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.sac100 all
out/isaaclab-v3/.venv/Scripts/python.exe -m studies.attitude_learning.newton_end_to_end.sac100_report
out/isaaclab-v3/.venv/Scripts/python.exe -m studies.attitude_learning.newton_end_to_end.sac100_trained
out/isaaclab-v3/.venv/Scripts/python.exe -m studies.attitude_learning.newton_end_to_end.sac100_report --out out/attitude_learning/newton_end_to_end_sac100_20261114/trained
```

## Braking and return at 100 Hz

Both policies train with the same return objective, 10 ms control period and 2 ms Newton integration. The direct policy starts from the selected 100 Hz actor and issues both motor commands and both gimbal angles. The braking policy starts from a proportional-derivative horizontal acceleration target and learns a two-axis correction, bounded to ±2.4 m/s² per axis. Its nominal target is `a = −0.54 e_xy − 1.55 v_xy`. Total commanded lean is limited to 18° and slewed at 55°/s. The archived `fast_plus` attitude and altitude loops turn the target into actuator commands during evaluation. Training uses a batched airborne approximation of these loops and a tabulated motor inverse. A zero-correction braking PD comparator tests the contribution of the learned action.

Horizontal distance, speed and outward radial speed enter the per-step loss with weights 1.50, 1.20 and 0.80 and scales 0.65 m, 0.75 m/s and 0.65 m/s. Each term uses `ψ(x) = 2(sqrt(1 + x²) − 1)`, which grows linearly at large error. Progress adds `0.12 (Φ_before − Φ_after)`, where `Φ = 0.48 ψ(distance / 0.75 m) + 0.62 ψ(speed / 0.90 m/s)`. The per-step reward also accounts for altitude error, vertical speed, attitude, rates and changes in actuator commands. The final reward subtracts `0.85 Φ` for a full-length episode plus 1 if the state is outside the training hover box. A tilt or clearance exit subtracts `25 + seconds_remaining × (42 + 0.55 × instantaneous_loss) + 1.5 Φ`. An initial direct run with a fixed exit fee learned to end episodes prematurely. The time-dependent fee charges for the remaining recovery window. The [training code](return_training.py) specifies all weights and PPO settings.

Each interface trains one seed for 192 updates with 98,304 parallel vehicles and 48 decisions per vehicle per update. Episodes last six seconds with a 13% quiet, 47% moderate and 40% strong push mixture. Four checkpoints per interface are ranked on 18 independently seeded validation pushes. The final comparison includes 51 original scenarios, 40 scenarios from the prior PPO test and 30 fresh pushes. The original sets give a matched retrospective comparison and the fresh set uses separate scenario draws. All controllers within a case use the same initial condition, actuator envelope, force, measurement noise and end time. The original short U139 cases are censored 0.55 s branches and are reported separately from four-second and 4.5-second strong pushes.

Bounded return requires the final 0.5 s within 1 m horizontally, 0.5 m/s horizontal speed, ±0.25 m altitude error, ±0.35 m/s vertical speed and 12° tilt. Strict settling retains the existing 0.25 m, 0.15 m/s, ±0.10 m, ±0.10 m/s and 5° thresholds. The recovery cost retains incomplete cases and adds `25 + 2 × seconds remaining` to `peak drift + 2 × final drift + 1.5 × final speed + 0.12 × RMS tilt in degrees + 2 × height loss` when a case ends early. The reported drift medians in the summary use jointly completed cases.

```powershell
out/isaaclab-v3/.venv/Scripts/python.exe -m pytest studies/attitude_learning/newton_end_to_end/test_return.py -q
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.return_training all
out/isaaclab-v3/.venv/Scripts/python.exe -u -m studies.attitude_learning.newton_end_to_end.return_evaluate
```

[Campaign outputs](../../../out/attitude_learning/newton_brake_return_v2_20261114/) include the frozen protocol, validation rankings, selected actors, traces and comparison figures. The [initial fixed-exit-penalty run](../../../out/attitude_learning/newton_brake_return_20261114/) is archived separately.
