# Learned disturbance compensation for TVC hover

The same delay-aware LQR and controller handover determine the gimbal commands throughout this study. The comparison changes the lateral trim estimate. The baseline estimates unmodeled angular acceleration with the flight code's 0.5 Hz extended state observer (ESO).

## Candidate designs

- **Frozen residual.** Fit the difference between measured and nominal body-rate increments from archived flights. The inputs are 12 available quantities derived from the gyro, estimated gimbal state, command history, thrust, loaded battery voltage and nominal angular acceleration. Compare linear ridge regression with 20 Gaussian basis functions. The 6 November validation run selects the linear model.
- **Adaptive residual.** Keep the feature calculation fixed and update the 13-by-2 coefficients every 100 ms with exponentially weighted regression. Anchor the estimate to the archived-flight fit and bound the innovation. The comparison includes a one-feature adaptive-bias model.
- **Residual with ESO.** Feed the previous learned acceleration to the ESO's prediction. Add the ESO's remaining innovation to the current learned correction. Test the frozen model with direct injection and with a first-order low-pass at the existing ESO's 0.5 Hz bandwidth. Repeat the filtered case with adaptive coefficients to isolate the value of online learning. All methods use the same ±3 rad/s² compensation limit per axis.

[Neural-Fly](https://arxiv.org/abs/2205.06908) and [ALPaCA](https://arxiv.org/abs/1807.08912) motivate fixed features with online coefficient updates. [Torrente et al.](https://arxiv.org/abs/2102.05773) fit a GP residual on top of a nominal flight model. This study uses finite Gaussian basis functions as one candidate and compares them with linear ridge regression. [Ren et al.](https://arxiv.org/abs/2602.10111) train on the mismatch between predicted and measured state transitions. Here that mismatch is the difference in the two lateral gyro-rate increments.

## Evaluation

- **Archived data.** The complete recording IDs are in [settings.yaml](settings.yaml). Use six armed intervals from 6 November for fitting and one from that day, U139, for selection. Keep four armed intervals from two 15 November recordings for evaluation. Eligibility uses the recorded arm and Offboard states, height, tilt, motor command and sample continuity. The rolling forecast is formed before each next gyro sample and averaged over complete windows of approximately 100 ms. Each arm has equal weight in the aggregate RMSE. Reported residuals are defined relative to the delayed actuator model. The archived feedback was PI, so this is a test of prediction using real data.
- **Closed loop.** Run each variant on the same 16 modeled disturbances, with the existing attitude controller and GPS HOLD law. The simulated GPS and height inputs use delayed model state. The four disturbance families are two side-force amplitudes, a slower/weaker actuator plant, and a CG shift. Each force is applied in four directions, for 0.4 s at 0.15 m above the CG. The force magnitudes, extra losses and CG shifts are scenarios. The baseline model uses the vehicle configuration, including its historical mass-property references. Evaluate the team's [joint recovery band](../../../docs/CONTROLLER_EXPERIMENT.md) starting after a fixed 24 s settling period, and include every attempted trial in the peak-error and saturation comparisons. Earlier screens used a 2.5 s start with a simpler XY loop and then a 12 s start with GPS HOLD. The direct learned paths drove the gimbal to its limits in both screens, which prompted the filtered comparisons and the longer settling interval.

The implementation calls the same nominal `ActuatorObserver` and uses the flight code's ESO for the baseline. The replay and simulation use the same `Compensation.advance()` update for the learned candidates. Model settings, log hashes and exact replay intervals are saved in `provenance.json`.

## 18 November 2026 results

| Compensation on the same LQR | 15 Nov residual RMSE (rad/s²) | Simulated peak XY error, median (m) | Gimbal limit after onset, median (s) | Joint passes |
|---|---:|---:|---:|---:|
| None | 1.711 | 0.744 | 0.030 | 6/16 |
| ESO | 0.296 | 0.486 | 0.055 | 12/16 |
| Adaptive bias | 0.302 | 0.529 | 0.030 | 12/16 |
| Frozen residual | 0.417 | 2.602 | 4.460 | 0/16 |
| Adaptive residual | 0.292 | 2.732 | 4.640 | 0/16 |
| Frozen residual + ESO | 0.271 | 0.978 | 4.170 | 0/16 |
| Filtered adaptive residual + ESO | 0.269 | 0.446 | 0.080 | 13/16 |
| Filtered frozen residual + ESO | 0.268 | 0.440 | 0.080 | 13/16 |

The two filtered models reduced replay RMSE in all four test arms. Compared with ESO, peak XY was lower in 14/16 simulated trials with filtered adaptation and 11/16 with a filtered frozen head. The median of the paired peak differences was −0.037 m and −0.018 m, respectively. Both retained all 12 ESO passes and passed one additional strong-pulse case. The worst pulse still drove peak XY above 2.6 m for all three. Each unfiltered learned path failed the pre-load hover band in all 16 cases. Its good forecast on recorded commands did not transfer to closed-loop behavior.

The filtered candidates had similar results. The frozen head uses 26 constant weights and matched the adaptive head's recovery count. The adaptive head updates those weights every 100 ms with a 13-by-13 solve. Across simulations the per-case 99th percentile for the controller call was at most 0.96 ms for filtered frozen and 1.09 ms for filtered adaptive on the laptop. Measuring the full Pi loop against its 10 ms period and comparing repeated flights are separate checks.

The run artifacts are under `out/attitude_learning/adaptive_residual_20261118_settled/`. The 12 study tests cover causal forecasting, exact ESO replay, adaptation and the actuator-interface mapping. Halving the integration step to 0.5 ms for the strong 180° pulse preserved all three pass/fail outcomes and changed each peak XY error by at most 5 mm.

## Reproduce

Run from the repository root with the archived recorder CSVs under `logs/pi/`, Python, NumPy, SciPy, pandas, Matplotlib and PyYAML. The following commands use a fresh output directory.

```powershell
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
python -m studies.attitude_learning.adaptive_residual.experiment --workers 4 --out out/attitude_learning/adaptive_residual_repeat
python -m studies.attitude_learning.adaptive_residual.plots out/attitude_learning/adaptive_residual_repeat
python -m pytest tests/test_adaptive_residual_study.py -q
```

Use `--replay-only` to fit and evaluate on the archived data only, or `--quick` to run one simulated disturbance. The full run emits per-arm/block prediction scores, matched trial metrics and traces, the fitted model and the source receipts. The plots command emits `comparison.png` and its summary CSV.
