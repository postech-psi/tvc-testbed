# TVC attitude learning study

최신 후속: [적응·반복 학습·MPC 셋업 연구](adaptive_setups/REPORT.md)와 [새 전체 플롯](../../out/attitude_learning/adaptive_setups/index.html)을 추가했다. MPC+ESO의 조건부 개선, 지연 민감도, 모델 선행 보상과 학습 효과의 구분을 기록한다.

이전 후속: 실제 운용 범위·필터 정렬·원문 구현을 보완한 [flight-domain 연구](flight_domain/REPORT.md)와 [전체 플롯](../../out/attitude_learning/flight_domain/index.html). 아래 내용은 해당 단계의 결과로 보존한다.

Offline feasibility study requested on 2026-11-07: establish a reasonable PID
baseline, then compare actuator-sensor-free INDI and learning/adaptation using
the existing TVC plant and measured post-disturbance states. No reinforcement
learning. No vehicle deployment or changed production gains, voltage correction,
actuator limits, firmware, stop conditions or hardware commands.

This folder owns study code, its frozen sweep configuration, literature audit
and interpretation. Generated data, learned weights, manifests and plots are in
`out/attitude_learning/` and remain outside Git. Original logs and the earlier
studies are read-only. [Results and limitations](REPORT.md),
[primary-source audit](literature.md).

The [compensation follow-up](COMPENSATION_REVIEW.md) preserves those original
results and fixes bias ownership and engagement continuity in research wrappers.
The [method and information-use audit](METHOD_AUDIT.md) distinguishes the actual
implemented variants from full paper reproductions and documents real-data
coverage gaps. The production PID remains the unchanged comparator.

## Contents

| File | Purpose |
|---|---|
| `gain_sweep.py`, `sweep_config.json` | Train-only 100-combination PID search and frozen shortlist evaluation on separate measured episodes |
| `controllers.py` | Causal research wrappers using the existing allocator, bounded adaptation, internal actuator prediction and matched filtering |
| `learning.py` | Task-level representation learning from causal residual proxy labels; no true actuator measurements or simulator torque labels |
| `benchmark.py` | Whole-task synthetic train/test split, existing 13-state TVC dynamics, explicit actuator/bias/noise uncertainty |
| `measured.py` | Fixed U135/U139 initial-state assay with past-only observer warming and the three previously frozen model hypotheses |
| `plots.py` | Aggregate failures, error/saturation/runtime and real-response comparison figures |
| `representation_check.py` | Frozen learned versus matched linear/random representations on whole heldout tasks; no encoder refit |
| `innovation_ablation.py` | Explicitly post-hoc linear-feature/innovation comparison; original seven-method results preserved |
| `publish.py` | Verify named artifacts and publish the static local gallery into the existing experiment atlas |
| `compensation.py`, `compensation_review.py`, `compensation_plots.py` | Preserve captured I as a fixed trim, apply differential residual through the existing filters, and compare the original nine measured origins across three models; this frozen-I variant is retained as an ablation |
| `shared_bias.py`, `shared_bias_review.py` | Keep continuous PID error integration and residual increments in one bounded bias state; explicitly post-hoc follow-up with a constant-residual PID equivalence invariant |
| `data_use_review.py`, `METHOD_AUDIT.md` | Real-prefix/frozen-query prediction, synthetic feature coverage, paper fidelity and vehicle-information audit |
| `compensation_actual_plot.py` | Read-only actual-log overlay for the three fixed primary origins, with native-time state/rate/command checks |

## Reproduction

Run from the repository root with the existing Python analysis dependencies.
The previous data and frozen model manifests under `out/` are required; this
study does not reacquire hardware data. Do not overwrite a frozen protocol or
choose new parameters after examining its test results.

The sequence below is for the first run. When the training artifacts already
exist, retain them and start with evaluation; `train.py` deliberately refuses
to overwrite learned weights. The supplementary ablation remains separately
labelled rather than being added to the original protocol after the fact.

```text
python studies/attitude_learning/gain_sweep.py
python studies/attitude_learning/benchmark.py --stage protocol
python studies/attitude_learning/benchmark.py --stage training
python studies/attitude_learning/train.py
python studies/attitude_learning/benchmark.py --stage evaluate
python studies/attitude_learning/measured.py
python studies/attitude_learning/representation_check.py
python studies/attitude_learning/plots.py
python studies/attitude_learning/innovation_ablation.py
python studies/attitude_learning/plots.py --innovation-ablation
python -m pytest tests/test_attitude_learning.py tests/test_attitude_learning_pipeline.py -q
python studies/attitude_learning/publish.py
```

The follow-up uses separate outputs under `out/attitude_learning/compensation_review/`:

```text
python studies/attitude_learning/compensation_review.py
python studies/attitude_learning/shared_bias_review.py
python studies/attitude_learning/data_use_review.py
python studies/attitude_learning/compensation_actual_plot.py
python -m pytest tests/test_compensation.py tests/test_compensation_pipeline.py tests/test_shared_bias.py tests/test_shared_bias_pipeline.py tests/test_data_use_review.py -q
python studies/attitude_learning/publish.py
```

Do not merge the post-hoc shared-bias assay into the earlier frozen protocol or
erase the frozen-I deterioration. All three versions use the same fixed baseline,
measured origins, prescribed inputs, model hypotheses and learned representation.

The benchmark intentionally passes only estimated quaternion, angular rate,
reference, thrust request, voltage and the controller's own command history.
Plant truth is used solely to integrate and score the simulated experiment.
Training labels are filtered gyro derivatives minus a filtered prediction from
the nominal command-driven actuator model. They include observer/model errors;
they are not ground-truth hand torque or measured servo state.

The measured-state assay prescribes the recorded reference/thrust/voltage, and
initializes from measured state and past commands. Future observed attitude and
rate are not fed back. It therefore does not predict a complete new flight,
position recovery, ground clearance or crash avoidance. The existing physical
model has failed whole-transient validation; gains and learning results retain
that limitation. Timing measurements are on the Windows laptop, not the Pi.
