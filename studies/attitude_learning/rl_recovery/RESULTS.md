# Hover-recovery benchmark results

2026-11-14 KST. Six PPO policies trained in the calibrated Python simulator for 589,824 policy decisions in total. An additional history policy trained with Newton on the RTX 5060 Laptop GPU for 65,536 decisions. The frozen comparison produced 408 Python runs, 408 matched Newton runs, and 102 evaluations of the Newton-trained policy on both backends. Isaac Lab 3.0 separately completed its built-in 32-environment cart-pole smoke test with Newton MJWarp, RSL-RL, and CUDA (2,048 steps).

## Recovery under matched authority

| Controller | Finished synthetic cases or runs | Median peak XY on 16 common completions | Median tilt RMS on the same cases | Median gimbal saturation on the same cases |
|---|---:|---:|---:|---:|
| `fast_plus` PID | 16/36 | 7.52 m | 4.31° | 0.51 s |
| PID + ESO | 17/36 | 5.71 m | 3.83° | 0.77 s |
| Residual PPO, current inputs | 48/108 | 7.79 m | 4.32° | 0.50 s |
| Residual PPO, command history | 48/108 | 7.59 m | 4.32° | 0.57 s |

Each PPO variant ran each case with three training seeds. Every PPO seed finished the same 16 synthetic cases as PID. No candidate settled within the four-second synthetic windows. Every method reached the 45° cutoff in all eight strong synthetic cases. Under long delay and low voltage, ESO completed three of 12 cases compared with two for PID and two per PPO seed. ESO used more of the available gimbal authority on the common completions. The reported drift benefit is conditional on those common completions.

The 12 three-second U139 continuations all completed under every candidate. Median peak XY was 1.57 m for PID, 1.55 m for ESO, 1.59 m for current-input PPO, and 1.54 m for history PPO. The short strong-event continuations each lost about 0.31 m relative to the altitude target. The policies did not materially change that modeled height loss. The simulations use an estimated reference height and model legs for clearance. They establish neither centimeter height accuracy nor recovery after the recorded 0.55 s strong-event window.

## Newton checks

The calibrated Python and CUDA Newton runs agreed on the exit reason in all 408 matched branches. Across common trace timestamps, median position RMSE between backends was 1.1 mm (95th percentile 12.0 mm, maximum 50.4 mm). Median tilt RMSE was 0.008° (95th percentile 0.044°). Both backends used the same actuator chain, control code, model hypotheses and force assumptions. Agreement measures integrator sensitivity under these shared assumptions.

The Newton-trained history policy also completed 16/36 synthetic cases in both backends. Its median peak XY on the 16 common completions was 7.63 m in Newton and 7.60 m in Python. This follow-up used a single seed and a shorter budget. A warm, serial five-trajectory check took 1.23 s in Newton and 1.36 s in Python. The TVC adapter runs the rigid body on CUDA and runs the actuator dynamics and flight control on the CPU. This timing does not measure a vectorized GPU-native TVC trainer.

## Interpretation and verification

Under this action bound and training budget, residual PPO showed no reliable recovery benefit over PID. Command history did not improve the completion rate. The run evaluates one two-axis residual interface, one reward, and one range of training conditions. Correcting inner-loop moment also leaves horizontal reference limits and collective authority to the shared controller. The tested strong disturbances and delay/voltage cases illustrate these limits under the model assumptions. Controller tuning or changing those interfaces would need a newly declared comparison and different held-out cases.

Four targeted checks verified zero-action equivalence, the observation boundary, adherence to command limits, and exit scoring. The repository suite passed 867 tests with nine skipped and 127 subtests passed. The campaign verified the production-source hashes before and after the run. Work was offline.

[Reproduction and procedure](README.md) · [Summary CSV](../../../out/attitude_learning/rl_recovery_20261114/summary.csv) · [Synthetic results figure](../../../out/attitude_learning/rl_recovery_20261114/recovery.png) · [Newton comparison CSV](../../../out/attitude_learning/rl_recovery_20261114/newton/metrics.csv) · [Newton-trained policy scores](../../../out/attitude_learning/rl_recovery_20261114/newton_training/ppo_history_70/metrics.csv) · [Frozen protocol](../../../out/attitude_learning/rl_recovery_20261114/protocol.json)
