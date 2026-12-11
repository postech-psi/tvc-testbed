# Adaptation, repeated-task learning and MPC setups

Research only. The deployed PID, settings, voltage compensation and output limits remain unchanged. This study follows the [flight-domain comparison](../flight_domain/REPORT.md), which did not establish a benefit from its learned representation.

The question here is narrower: does the vehicle model provide useful structure that parameter adaptation or learning can exploit in a declared experiment, beyond a PID and a simple disturbance observer? [REPORT.md](REPORT.md) owns the results; [DATA_AND_SETUP.md](DATA_AND_SETUP.md) owns the measured-data evidence and proposed configurations; [LITERATURE.md](LITERATURE.md) and [AUDIT.md](AUDIT.md) explain fidelity and limitations.

| File | Responsibility |
|---|---|
| `setups.py` | Shared nonlinear rigid-body/actuator simulation, consistent payload mass/CG/inertia and measured-signal controller boundary |
| `controllers.py` | Matched-filter, projected three-parameter RLS for effective torque gain and two trim offsets; frozen and explicit oracle controls |
| `mpc.py` | Local linear attitude MPC with command-estimated actuator state, exact fractional delay, ring reaction, constrained handoff and explicit QP failure accounting |
| `parameter_mpc_study.py` | Frozen development/final protocols and within-condition comparisons |
| `parameter_mpc_guarded_final.py` | Additional transitive-source guard around the unchanged final runner |
| `parameter_mpc_plots.py` | Read-only summaries and figures, requiring completed final evidence |
| `ilc.py` | Regularized norm-optimal update of bounded, zero-mean reference-correction coefficients between completed trials |
| `ilc_study.py` | Nominal-model feedforward, development-only gain/learning selection, support/query separation and negative controls |
| `ilc_guarded_final.py` | Additional imported-source and nominal-cache verification before/after final evaluation |
| `data_evidence.py` | Read-only extraction of actual training-range/excitation evidence |
| `ilc_transfer_control.py`, `ilc_repeatable_pulse.py`, `ilc_pulse_plot.py` | Separately declared posthoc stale-feedforward control and repeated-disturbance hypothesis; preserve primary evidence |
| `ilc_pulse_pid.py` | Last, separately declared fixed tuned-PID/model-FF comparator for the same repeated-pulse query data; no new gain selection |
| `posthoc_delay.py` | Eight fixed-controller, delay-only counterfactual branches; model-internal sensitivity, not a measured hardware diagnosis |
| `audit_results.py` | Independent recomputation of scores, source/output hashes and support/query information boundaries |
| `publish.py` | Static study gallery and verified publication metadata for the existing atlas |

Run from the repository root. Existing frozen selections/final receipts deliberately refuse overwrite. Archive results explicitly before a genuinely new protocol; do not delete or silently regenerate the evidence to rerun selection.

```powershell
python -m studies.attitude_learning.adaptive_setups.data_evidence
python -m studies.attitude_learning.adaptive_setups.parameter_mpc_study --stage protocol
python -m studies.attitude_learning.adaptive_setups.parameter_mpc_study --stage development --workers 2
python -m studies.attitude_learning.adaptive_setups.parameter_mpc_guarded_final --workers 2
python -m studies.attitude_learning.adaptive_setups.parameter_mpc_plots

python -m studies.attitude_learning.adaptive_setups.ilc_study --stage prepare --workers 2
python -m studies.attitude_learning.adaptive_setups.ilc_study --stage development --workers 2
python -m studies.attitude_learning.adaptive_setups.ilc_guarded_final --workers 2
python -m studies.attitude_learning.adaptive_setups.ilc_study --stage plots

python -m studies.attitude_learning.adaptive_setups.publish
python -m studies.attitude_learning.publish
```

Use at most four total simulation workers across both studies. The tests are `tests/test_adaptive_setup_*.py` and `tests/test_adaptive_setups_*.py`. These are numerical/model/information-boundary tests, not vehicle performance qualification. The shared context uses U139 only to avoid the prior concurrent U135 historical-cache regeneration issue.

All generated trajectories, protocols, source locks, selections and plots reside in `out/attitude_learning/adaptive_setups/`. No downloaded implementation is executed. There is no ROS entry point and no vehicle deployment command in this study.

The final ILC configurations each receive four same-task support repetitions before three fresh-noise queries. This is an adaptation data cost, not zero-shot generalization to a new maneuver. The level/excited parameter study changes thrust modulation during both calibration and assessment, so it compares complete setups rather than isolating calibration excitation alone. Both assays propagate translation but have no altitude/contact control; their attitude results are not demonstrated stationary hover trajectories.
