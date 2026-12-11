# End-to-end Newton recovery results

2026-11-14 KST. Three four-actuator PPO policies trained for 4,194,304 decisions each on an RTX 5060 Laptop GPU. The frozen Newton evaluation ran 255 branches across the same 51 scenarios as the residual study. All 102 rerun PID and ESO baselines reproduced their prior Newton exit reasons and peak horizontal errors exactly.

## Frozen comparison

| Controller | Four-second synthetic tests | Three-second U139 continuations | Censored 0.55 s U139 branches |
|---|---:|---:|---:|
| `fast_plus` PID | 16/36 | 12/12 | 3/3 |
| PID + ESO | 17/36 | 12/12 | 3/3 |
| Direct PPO, seed 70 | 5/36 | 6/12 | 0/3 |
| Direct PPO, seed 173 | 5/36 | 0/12 | 0/3 |
| Direct PPO, seed 274 | 3/36 | 0/12 | 0/3 |

Each count is the number of runs that finished the window without a tilt or ground-clearance exit. The learned policies finished 11/12 quiet runs, 2/36 in-range push runs, 0/36 low-voltage/long-delay runs, and 0/24 strong synthetic runs across all three seeds. All baselines also exited the eight strong synthetic cases. The direct policies reached the 45° tilt cutoff in all nine censored strong U139 trials. The baselines completed the recorded 0.55 s modeling window, which is too short to judge their recovery.

Only three quiet synthetic cases were completed by both baselines and all three learned policies. On those cases the direct policies’ median peak drift ranged from 0.35 to 0.83 m across seeds, compared with 2.80 m for PID and 0.91 m for ESO. One direct policy met the final-half-second settling criteria in one quiet case. No U139 continuation was completed by every seed. The favorable quiet-case drift result covers a small set and accompanies a substantially lower overall completion rate.

The direct policy ran at 25 Hz with a different observation set and reward from the residual study. The PID and ESO loops ran at 100 Hz. The actuator model, physical constraints, initial states and scenarios were shared. The study does not isolate action frequency, observation design or action interface as the cause of the disturbance-recovery gap. The results are simulated and use the archived loaded-actuator and voltage hypotheses. Four residual-study checks and three direct-control checks passed, including batched-versus-reference Newton parity for a pushed trajectory with extra servo delay. The repository suite reported 867 passing tests, nine skips and 127 passing subtests. The run verified production hashes before and after.

## GPU throughput

The batched Newton actuation, rigid-body integration, policy inference and PPO optimization run on the GPU. The model is small enough that host-side logging, kernel dispatch and synchronization remain visible even with thousands of vehicles. Increasing the batch raised decisions per second by 8.1× while the median time to collect and optimize one update stayed near 0.8 s. Each throughput check ran eight PPO updates with 32 decisions per vehicle. The table uses the median of updates 2–8 to exclude initialization. It measures throughput under these settings on this laptop. Larger rollouts also change the optimizer batch and how often the policy updates per sampled transition.

| Vehicles per batch | Policy decisions per update | Policy decisions per second |
|---:|---:|---:|
| 1,024 | 32,768 | 43,328 |
| 2,048 | 65,536 | 84,971 |
| 4,096 | 131,072 | 175,642 |
| 8,192 | 262,144 | 351,479 |

[Throughput CSV](../../../out/attitude_learning/newton_end_to_end_gpu_scaling/throughput.csv)

During the 8,192-vehicle full run, 35 GPU samples taken about two seconds apart averaged 34% reported GPU utilization and 36.4 W, with peaks of 60% and 50.9 W and 516 MiB reported VRAM used. These samples are coarse device-wide readings. The timed throughput sweep measures the rate of the complete PPO workload directly. [GPU samples](../../../out/attitude_learning/newton_end_to_end_gpu_scaling/8192_full_gpu_samples.csv)

## Full 8,192-vehicle follow-up

The larger run retained all 128 PPO updates per seed, giving 33,554,432 decisions per seed and 100,663,296 total. Its median throughput over the last 16 updates ranged from 317,002 to 338,565 decisions per second across seeds. All three final policies completed 3/36 synthetic cases, all quiet. Three of the completed quiet runs met the settling criteria. The median peak drift per seed on the three shared quiet completions was 0.21, 0.40 and 0.38 m. Only seed 274 completed a three-second U139 continuation, finishing one of 12. All seeds reached the tilt cutoff in the three short U139 stress branches. The 102 rerun baseline results again matched exactly. Increased batch size and experience improved quiet-case tracking in this run while the disturbance-case completion rate declined.

[Larger-run plot](../../../out/attitude_learning/newton_end_to_end_8192_20261114/comparison.png) · [Larger-run scores](../../../out/attitude_learning/newton_end_to_end_8192_20261114/metrics.csv) · [Larger-run protocol](../../../out/attitude_learning/newton_end_to_end_8192_20261114/protocol.json)

## Continuation from the best direct policy

Seed 70 from the 1,024-vehicle experiment was selected by the original recovery comparison. The continuation loads its actor and observation normalization, and initializes a fresh critic and optimizer for the revised reward. It uses extra tilt and angular-rate penalties and a mixture of quiet, moderate and demanding episodes derived from U135 actuator prefixes. The final checkpoint is evaluated once on the same frozen scenario manifest. The starting-policy selection used these scenarios in the prior study, so this is a paired retrospective comparison.

The larger GPU sweep measured 527,744 decisions/s at 16,384 vehicles, 696,228 at 32,768, and 804,763 at 65,536 with the original PPO configuration. These are medians of four warmed updates per batch. The continuation runs 65,536 vehicles for 224 updates and changes the minibatch configuration for this workload. Startup attempts stopped before training because of curriculum initialization errors, then the initial actor equality check was rerun at full float32 precision. The accepted run verified the loaded actor against its original CPU export before enabling faster CUDA matrix multiplication for training. [Scaling CSV](../../../out/attitude_learning/newton_end_to_end_continuation_scaling/throughput.csv)

The accepted continuation completed **469,762,048 additional policy decisions** in 8 min 18 s of measured PPO update time. Across the 223 warmed updates, median throughput was 949,903 decisions/s. Across 164 active training samples, device utilization had a median of 75% and a peak of 86%. Peak sampled VRAM usage was 2,075 MiB. These readings sample device-wide utilization roughly every two seconds.

| Controller | Four-second synthetic tests | Three-second U139 continuations | Censored 0.55 s U139 branches |
|---|---:|---:|---:|
| `fast_plus` PID | 16/36 | 12/12 | 3/3 |
| PID + ESO | 17/36 | 12/12 | 3/3 |
| Seed 70 starting actor | 5/36 | 6/12 | 0/3 |
| Seed 70 continued | 14/36 | 12/12 | 0/3 |

The continued actor preserved every completion of the starting actor and added 15 completions. It finished nine of the 12 in-range synthetic cases, one of the 12 low-voltage/long-delay cases, all four quiet cases and zero strong synthetic cases. No comparator met the settling thresholds in this run. Across the 14 synthetic cases finished by the three continued-run comparators, the new policy had a median peak XY error of 2.97 m versus 7.06 m for PID and 4.05 m for ESO. Its median tilt RMS was 9.43° versus 3.97° for PID and 3.75° for ESO. In the 12 shared U139 continuations, the new policy’s median peak XY was 2.41 m versus 1.57 m for PID and 1.55 m for ESO. It still exited all three short strong U139 branches before the 0.55 s cutoff. This was one resumed seed, and the curriculum and reward changes prevent attributing the improvement to added experience alone.

All 102 rerun baselines reproduced their previous exit reason and peak XY error exactly. The run recorded 153 traces and verified the initial and final actor hashes and the production-source hashes. Eight focused tests passed. [Continuation plot](../../../out/attitude_learning/newton_end_to_end_continuation_20261114/comparison.png) · [Paired scores](../../../out/attitude_learning/newton_end_to_end_continuation_20261114/initial_vs_continued.csv) · [Full scores](../../../out/attitude_learning/newton_end_to_end_continuation_20261114/metrics.csv) · [Active GPU samples](../../../out/attitude_learning/newton_end_to_end_continuation_scaling/active_gpu_samples.csv)

## 100 Hz policy under stronger pushes

The resumed actor trained for 1,073,741,824 decisions at 100 Hz across 131,072 Newton vehicles. The four checkpoints finished 8, 8, 8 and 9 of the 20 validation cases, including 3, 3, 3 and 4 push cases. Validation selected the last checkpoint. The 40 fresh scenarios were seeded separately from training and validation and frozen before the run. They share the archived simulator and actuator assumptions.

| Controller | Original synthetic (36) | Original U139 at 3 s (12) | Fresh total (40) | Fresh pushes (30) | Fresh strong pushes (10) |
|---|---:|---:|---:|---:|---:|
| `fast_plus` PID | 16 | 12 | 23 | 13 | 1 |
| PID + ESO | 17 | 12 | 22 | 12 | 1 |
| Continued PPO at 25 Hz | 14 | 12 | 13 | 3 | 0 |
| Selected PPO at 100 Hz | 14 | 12 | 16 | 6 | 0 |

The 100 Hz policy completed four moderate and two long-delay fresh push cases, compared with two and one for the 25 Hz checkpoint. All four controllers completed all ten quiet fresh cases. On the three fresh push cases completed by every controller, median peak drift was 0.98 m at 100 Hz and 1.95 m at 25 Hz. On all 13 fresh cases completed by every controller, including quiet hover, median peak drift was 2.18 m at 100 Hz, 2.02 m at 25 Hz, 5.01 m for PID and 1.39 m for ESO. On the 12 original U139 continuations the new actor increased median peak drift from 2.41 m to 2.99 m and reduced median tilt RMS from 5.43° to 4.90°. Both PPO policies exited the three 0.55 s strong U139 branches; PID and ESO completed those short windows. No evaluated controller met the strict settling criteria. Extra training, the revised reward and curriculum, and 100 Hz sampling changed together, so the comparison does not isolate the effect of rate. One seed was fine-tuned. No physical run was performed.

The short same-configuration sweep reached 967,224, 1,110,214 and 1,220,849 warmed decisions/s at 65,536, 98,304 and 131,072 vehicles. The selected batch sustained a warmed median 1,253,829 decisions/s over the full run. Among 401 device samples with at least 3,400 MiB allocated, reported utilization had an 89% median and a 94% peak. Maximum sampled VRAM was 3,546 MiB. The evaluation verified 153 rerun baseline or prior-policy rows and wrote 364 scored traces. Two new tests checked split separation and 100 Hz CUDA-to-reference timing, including a delayed push response. The repository suite passed 867 tests with nine skips and 127 passing subtests. Production hashes matched. [Reward, loss and settings](README.md#100-hz-training-and-validation) · [Fresh plot](../../../out/attitude_learning/newton_end_to_end_100hz_20261114/fresh_comparison.png) · [All metrics](../../../out/attitude_learning/newton_end_to_end_100hz_20261114/summary.csv) · [Selection](../../../out/attitude_learning/newton_end_to_end_100hz_20261114/selection.json) · [Batch measurements](../../../out/attitude_learning/newton_100hz_scaling/throughput.csv)

## SAC at 100 Hz

The SAC study used 32,768 Newton vehicles, a GPU replay buffer, and captured CUDA updates. It collected 204,472,320 decisions, including 3,145,728 while adapting the PPO warm start, and ran 24,579 SAC updates. Median throughput across 96 logged training intervals was 1.16 million decisions/s. GPU utilization had a 62% median and 84% sampled peak, with 3,077 MiB maximum sampled VRAM.

The PPO warm-start control finished 10 of 20 SAC validation trials, including five push cases, and had 11.82 m average penalized drift. The original PPO checkpoint on that same validation set finished the same counts and scored 11.76 m. The best SAC-updated checkpoint, at cycle 1,536, finished nine including five pushes, with 20.06 m average penalized drift. Every candidate exited all five strong validation cases. The overall SAC experiment therefore selected the warm-start control. The table reports the separately evaluated best checkpoint that received SAC optimization.

| Controller | Original scenarios (51) | Prior PPO test pushes (30) | Prior PPO strong (10) | New pushes (30) | New strong (10) |
|---|---:|---:|---:|---:|---:|
| `fast_plus` PID | 31 | 13 | 1 | 18 | 3 |
| PID + ESO | 32 | 12 | 1 | 19 | 3 |
| PPO at 100 Hz | 26 | 6 | 0 | 13 | 0 |
| SAC at 100 Hz, cycle 1,536 | 28 | 7 | 1 | 16 | 3 |

The four strong-push windows that SAC finished ended 14.86–44.35 m from the target. SAC's median peak drift was 20.40 m versus PPO's 2.64 m on the four prior PPO push cases completed by all controllers. On the 11 jointly completed push cases in the new split, the corresponding figures were 17.28 m for SAC, 5.83 m for PPO, 8.05 m for ESO and 10.33 m for PID. No run met the settling criteria. SAC improved completion at the cost of much larger horizontal excursions, so PPO remains the better tested direct RL checkpoint when drift matters. PID and ESO finished more pushes in both test splits.

The original 51 and prior PPO 40 comparisons reuse frozen baseline scores from identical scenario IDs and limits. On the newly seeded 40 cases all four controllers were rerun. This single-seed simulation changes both the optimizer and the strong-push distribution. It cannot attribute the tradeoff solely to SAC. Five focused checks passed, covering replay alignment, tanh likelihood, CUDA graph learning, 100 Hz timing and split separation. Production hashes matched. [Settings and reproduction](README.md#soft-actor-critic-at-100-hz) · [Trained SAC comparison plot](../../../out/attitude_learning/newton_end_to_end_sac100_20261114/trained/comparison.png) · [Original PPO test scores](../../../out/attitude_learning/newton_end_to_end_sac100_20261114/trained/ppo_test_metrics.csv) · [New test scores](../../../out/attitude_learning/newton_end_to_end_sac100_20261114/trained/test_metrics.csv)

## Braking and return at 100 Hz

The fixed-exit-penalty trial gave the final direct checkpoint an incentive to end a difficult episode early. Its median evaluation window was 1.02 s on 18 validation pushes and it finished none. Charging for the remaining episode increased that median to 4.24 s and raised the final direct checkpoint to nine finishes. Both final checkpoints had zero bounded returns. The final comparison uses the time-weighted reward for both interfaces. Validation selected direct update 144 for its lower recovery cost and braking update 96 for six bounded returns and a lower recovery cost than the tied checkpoint at update 144. Fixed braking PD had five bounded returns on validation. [Reward and protocol](README.md#braking-and-return-at-100-hz) · [Checkpoint validation](../../../out/attitude_learning/newton_brake_return_v2_20261114/validation.csv)

| Controller | Prior strong finished / 18 | Fresh strong finished / 10 | All fresh finished / 30 | All fresh bounded returns / 30 |
|---|---:|---:|---:|---:|
| `fast_plus` PID | 1 | 1 | 12 | 0 |
| PID + ESO | 1 | 1 | 15 | 0 |
| Fixed braking PD + attitude loop | 1 | 0 | 9 | 1 |
| Prior direct PPO | 0 | 0 | 12 | 0 |
| Revised direct PPO | 1 | 2 | 15 | 0 |
| Learned braking + attitude loop | 1 | 0 | 9 | 1 |

All six controllers had zero bounded returns on the 28 strong pushes. Of 159 incomplete strong-push replays across controllers, 157 exceeded 45° tilt and two reached the clearance cutoff. Every controller exceeded 45° on all eight original strong synthetic cases. The two fresh strong cases completed by direct PPO ended 8.75 m and 13.74 m away at 1.56 m/s and 0.86 m/s. On the strong case completed by PID, ESO and direct PPO, PID finished 3.67 m away and ESO finished 3.41 m away. In the three censored U139 branches, PID, ESO, fixed braking PD and learned braking completed all three 0.55 s windows. Revised direct PPO completed two and the prior direct PPO completed zero.

The learned and fixed braking controllers completed the same nine fresh cases and returned on the same moderate case. On those nine cases, the learned correction reduced paired median final drift by 0.28 m and increased paired median final speed by 0.03 m/s. The learned controller returned on 23 of the 91 previously used cases versus 17 for fixed braking PD, six for ESO and three for PID. The fresh result provides no added return or survival count for the learned correction. On the 12 fresh cases completed by both the prior and revised direct PPO, the revised actor reduced paired median peak drift by 0.60 m and final speed by 0.61 m/s. Paired median final drift changed by 0.005 m. No controller achieved strict settling in 726 replays. [Strong-push trajectories](../../../out/attitude_learning/newton_brake_return_v2_20261114/strong_trajectories.png) · [Matched results](../../../out/attitude_learning/newton_brake_return_v2_20261114/summary.csv) · [Paired differences](../../../out/attitude_learning/newton_brake_return_v2_20261114/paired_summary.csv)

Both accepted training runs logged 905,969,664 decisions over 192 PPO updates. Warmed median throughput was 1.39 million decisions/s for direct and 1.36 million decisions/s for braking. Device samples at 3,000 MiB or higher had median utilization of 89% and 88%, peaks of 93% and 94%, and maximum VRAM of 4,029 and 3,935 MiB, respectively. The comparison scored 453 new replays and 273 verified frozen traces. Ten focused tests passed, and the repository suite passed 867 tests with nine skips and 127 passing subtests. The simulation tests one seed per interface. Learned braking used a batched airborne approximation during training and the archived scalar attitude and altitude loops during evaluation. The exact remaining-time penalty and case-selection cost are distinct. No hardware trial was run. [Completion receipt](../../../out/attitude_learning/newton_brake_return_v2_20261114/complete.json) · [Device samples](../../../out/attitude_learning/newton_brake_return_v2_20261114/gpu.csv)

[Comparison plot](../../../out/attitude_learning/newton_end_to_end_20261114/comparison.png) · [Full scores](../../../out/attitude_learning/newton_end_to_end_20261114/metrics.csv) · [Frozen protocol](../../../out/attitude_learning/newton_end_to_end_20261114/protocol.json) · [Reproduction](README.md)
