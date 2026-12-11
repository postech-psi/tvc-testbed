# Sequential A–E campaign, 2026-11-14

The [historical-limit rerun](LIMITS_RERUN.md) gives the corrected C/D/E comparisons and standalone hover LQR results. The original outcomes below record the earlier implementation and its hypothetical expanded limits.

This is a new, sequential offline experiment. Real vehicle control, output configuration, deployment and hardware state are unchanged. Existing historical data have been inspected repeatedly; these results are retrospective counterfactuals and conditional model sensitivity, not blind prospective flight validation. Models and origins are correlated, not independent physical repetitions.

All measured-origin forecasts use the same calibrated voltage plant correction, known inertia/geometry, old quiet-flight residual force/moment, past-command actuator queues, motor lag, ring dynamics/reaction and three already-frozen effective-moment hypotheses. No hypothesis is relabelled as an independently validated new plant. U135 development includes a fixed transferred residual in its constructed world frame. Full future state feedback is ideal and origin voltage is frozen; noise robustness and greater-current battery sag remain unverified. Exact stage source locks and snapshots distinguish predictor assumptions from plant truth.

Scores use the common original XYZ goal, vertical tilt, saturation, computation and domain exits. A ground-clearance proxy or45° crossing ends a branch and its missing tail receives declared penalties. This is a research domain boundary, not an added flight stop. Clearance is estimated-ground/rigid-leg geometry, not a measured range. Numerical millimeter height errors are not real sensor accuracy.

The most useful immediate result is the planned-reference feedforward baseline: the known velocity/acceleration reduces repeated2m XY RMS from0.56344 to0.19019m (66.2%). Against that stronger baseline, ILC adds4.33%, to0.18195m, rather than receiving credit for all of the improvement. Small local PID changes and ESO/INDI/actuator-aware linear MPC produce modest additional gains in their measured-origin assays. Wider authority helps the strong hypothetical continuation survive in more models, but does not recover position within6s.

Spannagl improves modeled XY return while spending more attitude/height margin; neither direct Linsen NMPC nor the new nonlinear actuator-aware SQP is a robust replacement across the retained model hypotheses. At the retained descent speed limit, an analytically feasible18s smooth descent performs essentially as well as the optimized guidance paths. The results favor strong baseline tracking, measured actuator identification and focused observer/predictive experiments before a claim that a more complex optimizer or learner is necessary.

These are **research candidates**, not deployed gain/controller selections. A uses late/release U139 origins and a particular local grid; it does not establish a global optimum or supersede the old broad sweep's earlier-origin warnings. C costs use weighted priorities, not a mathematical lexicographic attitude guarantee. Linsen/Spannagl originals already demonstrate onboard optimization, so solver choice alone is not a paper contribution. A credible paper route is measured hidden-actuator uncertainty and recovery/constraint margin, tested against the stronger known-reference baseline with prospective data.


## A — Authority and local PID

Measured U135 attitude/rate initializes two standardized3s full-loop recovery tasks. The development grid is angleP2/2.25/2.5 × rateP8/9/10 × rateI3.6/4.8/6 (27combinations,54branches). The copied Experimental PID, signed antiwindup and filter states are retained. A minimum mean development vertical-tilt RMS plus100per exit selects **{'angle_p': 2.5, 'rate_p': 10.0, 'rate_i': 6.0}** before the126U139 branches. Constructed development XY/height outer loops start fresh; no claim of reproducing U135 position hold.

Six authority assumptions isolate historical limits, PWM1.0, thrust1.50weight, both, innernegative15°, and all three. All downstream allocation, scalar cap, calibrated inverse, individual-motor clipping and physical gimbal stops use the same selected limits. Wider travel assumes the old calibrated slope and dynamics remain valid there; this was not measured or deployed.

| limits | method | xy_rms_m | height_rms_m | tilt_rms_deg | domain_exit |
|---|---|---|---|---|---|
| expanded | pid_current | 0.9595 | 0.0028 | 3.3796 | 0.0000 |
| expanded | pid_local_selected | 0.9133 | 0.0028 | 3.1571 | 0.0000 |
| historical | pid_current | 0.9595 | 0.0028 | 3.3796 | 0.0000 |
| inner_15 | pid_current | 0.9595 | 0.0028 | 3.3796 | 0.0000 |
| pwm_full | pid_current | 0.9595 | 0.0028 | 3.3796 | 0.0000 |
| thrust_150 | pid_current | 0.9595 | 0.0028 | 3.3796 | 0.0000 |
| thrust_pwm | pid_current | 0.9595 | 0.0028 | 3.3796 | 0.0000 |

Mean late-origin XY RMS 0.9595→0.9133m; vertical tilt RMS 3.3796→3.1571°. No late-origin branch reaches the old limits, so enlarging authority alone changes none of these late responses. Release-origin sensitivity and the strong event are separate. This local gain choice is a research comparator, not a production gain update.

The strong event has only0.5494s comparable evidence; its6s extension is **unobserved**. Larger authority reduces model-domain exits but does not demonstrate return to the original position. Compare exits and actual trace endpoints together; early stopped traces must not look better merely because XY did not have time to grow.

| limits | method | exits | branches | mean_min_clearance_m | mean_final_xy_m |
|---|---|---|---|---|---|
| expanded | pid_current | 0 | 3 | 0.1119 | 38.5956 |
| expanded | pid_local_selected | 0 | 3 | 0.1740 | 36.0811 |
| historical | pid_current | 2 | 3 | 0.0017 | 15.9792 |
| inner_15 | pid_current | 1 | 3 | 0.1115 | 24.6559 |
| pwm_full | pid_current | 2 | 3 | 0.0017 | 15.9792 |
| thrust_150 | pid_current | 1 | 3 | 0.1390 | 29.9328 |
| thrust_pwm | pid_current | 0 | 3 | 0.1427 | 51.4323 |

## B — Reactive observers and adaptation

| method | XY_RMS_m | height_RMS_m | tilt_RMS_deg | domain_exits | p99_update_ms | solver_failures |
|---|---|---|---|---|---|---|
| adaptive_constant | 0.8901 | 0.0028 | 2.9784 | 0 | 2.4950 | 0 |
| adaptive_physical | 0.9149 | 0.0028 | 2.9903 | 0 | 2.5138 | 0 |
| eso_05 | 0.8899 | 0.0028 | 2.9537 | 0 | 2.1143 | 0 |
| indi_075 | 0.8792 | 0.0028 | 2.9747 | 0 | 3.0491 | 0 |
| pid_selected | 0.9133 | 0.0028 | 3.1571 | 0 | 0.4832 | 0 |

All five methods share selected A gains and expanded authority. Fixed existing ESO0.5Hz, INDI0.75 and constant/physical composite settings are reused without selecting on these U139 outcomes. The observer sees past quaternion/rates/issued commands and a nominal actuator chain; the real hidden state and plant model identity are unavailable. For prefix reconstruction it holds origin voltage fixed, an approximation despite the recorded prefix voltage variation. No learned neural representation is newly trained in this stage.

## C — Predictive controllers

| method | XY_RMS_m | height_RMS_m | tilt_RMS_deg | domain_exits | p99_update_ms | solver_failures |
|---|---|---|---|---|---|---|
| actuator_rti_obs1 | 1.4263 | 0.3746 | 19.5753 | 3 | 60.4291 | 62 |
| linsen_direct | 1.1620 | 0.4942 | 16.7925 | 2 | 35.9740 | 5 |
| mpc_eso | 0.9011 | 0.0028 | 2.8749 | 0 | 12.5198 | 0 |
| pid_selected | 0.9133 | 0.0028 | 3.1571 | 0 | 0.6001 | 0 |
| spannagl_L0.5 | 0.7374 | 0.0375 | 6.1102 | 0 | 127.7783 | 0 |

Original Linsen direct NMPC and Spannagl outer NMPC remain explicitly adapted equation-level ports. New actuator-aware RTI uses a19state model, exact archived nonlinear ring step, ring reaction, motor lag, separate13/43ms delays, voltage-grid correction and past-command hidden-state estimate. A60variable Gauss–Newton QP with four nonlinear backtracking checks runs every40ms over0.6s. This is one SQP step, not a converged nonlinear optimum or a robust continuous-time certificate. Development chooses only the declared quaternion lookahead or wrench-observer option before U139. Original Spannagl uses a symmetric conservative force pyramid and therefore does not fully exploit the new asymmetric negative-angle authority.

## D — Full-loop repeated2m movement and ILC

The task holds for2s, moves2m out in8s, returns in8s, and holds2s. PID, the same nominal acceleration feedforward, and FF+eight-coefficient norm-optimal ILC share original reference, gains and limits. Seventeen nominal central-difference simulations build sensitivity; four past support trials per model precede frozen same/lower-voltage/longer-delay queries. No query updates weights. These are deterministic synthetic repeated trials with measured quiet-prefix initialization, not repeated physical flights or independent noise realizations. The acceleration bound is checked on the learning design grid; no actuator-state guarantee follows.

| method | XY_RMS_m | height_RMS_m | tilt_RMS_deg | domain_exits |
|---|---|---|---|---|
| pid | 0.5634 | 0.0028 | 2.8438 | 0 |
| pid_ff_ilc | 0.5296 | 0.0028 | 2.7988 | 0 |
| pid_nominal_ff | 0.5609 | 0.0028 | 2.7896 | 0 |

## E — Guidance followed by the coupled physical vehicle

Smooth minimum-jerk, Linsen free-time NLP and Spannagl free-time NLP references share an8s-or-longer movement budget plus2s dwells, and the same PID+nominal-acceleration feedforward. Guidance is quintic-Hermite interpolated and time-stretched; fine-grid point-mass speed/force/tilt diagnostics are retained separately from6DOF tracking. Targets are2m horizontal transfer and2.0→0.2m descent with0.5m lateral displacement. Descent ends above the ground; touchdown/contact is not modeled. This stage does not implement SCvx or certify a landing.

| scenario | planner | XY_RMS_m | height_RMS_m | terminal_goal_error_m | domain_exits |
|---|---|---|---|---|---|
| descent | linsen | 0.2538 | 0.1918 | 0.0939 | 0 |
| descent | smooth | 0.2567 | 0.3925 | 0.1270 | 0 |
| descent | spannagl | 0.2503 | 0.1916 | 0.1286 | 0 |
| transfer2m | linsen | 0.5195 | 0.0295 | 0.3797 | 0 |
| transfer2m | smooth | 0.5629 | 0.0009 | 0.1236 | 0 |
| transfer2m | spannagl | 0.5318 | 0.0049 | 0.3946 | 0 |

## Stronger matched baselines and numerical corrections — post-hoc

The original D learner encountered5 OSQP iteration caps out of12updates. Re-solving the same convex QPs with Clarabel as a failure fallback changes no objective, constraint, regularization, relaxation or split. All12updates then complete. This is a numerical correction with preserved original outcomes, not a newly blind evaluation.

The primary E connection added vertical acceleration FF after the runtime thrust slew clip. This was an implementation error, not planner failure: the next step reused the modified command as its bound and ratcheted force. Those18old branches are invalidated. The accepted E uses vertical acceleration at the same sum as feedback acceleration before clipping; zeroFF matches the archived controller exactly.

The stronger D/E reference follower additionally consumes the already-known reference velocity before horizontal/vertical speed limits. Original XYZ goals remain the performance reference. These structural follow-ups were defined after primary outcomes and must not be counted as independent heldout tests.

| comparison | method | XY_RMS_m | height_RMS_m | tilt_RMS_deg |
|---|---|---|---|---|
| D | pid | 0.5634 | 0.0028 | 2.8438 |
| D | pid_ff_ilc | 0.5296 | 0.0028 | 2.7988 |
| D | pid_nominal_ff | 0.5609 | 0.0028 | 2.7896 |
| D_solver_check | pid | 0.5634 | 0.0028 | 2.8438 |
| D_solver_check | pid_ff_ilc | 0.5126 | 0.0028 | 2.8035 |
| D_solver_check | pid_nominal_ff | 0.5609 | 0.0028 | 2.7896 |
| D_trajectory_ff | pid | 0.5634 | 0.0028 | 2.8438 |
| D_trajectory_ff | pid_ff_ilc | 0.1820 | 0.0028 | 2.8906 |
| D_trajectory_ff | pid_nominal_ff | 0.1902 | 0.0028 | 2.8991 |

Using known velocity/acceleration FF reduces mean XY RMS 0.56344→0.19019m (66.24%). ILC then reduces it to0.18195m: **4.33% additional**, about8.24mm. The larger portion is usable planned-reference information, not learned dynamics. Independent measurement resolution and run-to-run scatter would be essential to verify the remaining small learning gain physically.

| comparison | scenario | planner | XY_RMS_m | height_RMS_m | terminal_error_m | exit_fraction |
|---|---|---|---|---|---|---|
| E | descent | linsen | 0.2538 | 0.1918 | 0.0939 | 0.0000 |
| E | descent | smooth | 0.2567 | 0.3925 | 0.1270 | 0.0000 |
| E | descent | spannagl | 0.2503 | 0.1916 | 0.1286 | 0.0000 |
| E | transfer2m | linsen | 0.5195 | 0.0295 | 0.3797 | 0.0000 |
| E | transfer2m | smooth | 0.5629 | 0.0009 | 0.1236 | 0.0000 |
| E | transfer2m | spannagl | 0.5318 | 0.0049 | 0.3946 | 0.0000 |
| E_trajectory_ff | descent | linsen | 0.1842 | 0.1389 | 0.0759 | 0.0000 |
| E_trajectory_ff | descent | smooth | 0.1848 | 0.3433 | 0.0837 | 0.0000 |
| E_trajectory_ff | descent | spannagl | 0.1878 | 0.1185 | 0.0822 | 0.0000 |
| E_trajectory_ff | transfer2m | linsen | 0.2192 | 0.0206 | 0.2640 | 0.0000 |
| E_trajectory_ff | transfer2m | smooth | 0.2096 | 0.0009 | 0.1036 | 0.0000 |
| E_trajectory_ff | transfer2m | spannagl | 0.2379 | 0.0011 | 0.1043 | 0.0000 |
| E_feasible_descent | descent | linsen | 0.1383 | 0.0007 | 0.0254 | 0.0000 |
| E_feasible_descent | descent | smooth | 0.1382 | 0.0006 | 0.0256 | 0.0000 |
| E_feasible_descent | descent | spannagl | 0.1383 | 0.0014 | 0.0370 | 0.0000 |

An8s minimum-jerk descent over1.8m has peak vertical speed1.875×1.8/8=0.421875m/s, exceeding the retained0.20m/s descent setpoint limit. The separate18s budget follows the analytical minimum16.875s and is declared without tuning gains/weights against its new response. It keeps the same planned-reference FF and adds no claim of touchdown or original free-time optimality after time stretching.

## Sequence, mistakes and scope

A finished before B, B before C, C before D, D before E. Preparation/audit code was written concurrently; numerical stage receipts show execution order. The first A development used prescribed thrust, and every constructed case reached its ground proxy; those54branches and interrupted partial authority evaluation are invalidated under `invalid_constant_thrust_development/`. Fresh constructed XY/height outer loops replaced that unsuitable development setup; the same27gain grid was rerun. No gain coefficient was chosen from the interrupted evaluation. Historical data were already exposed, so no new blindness claim is made.

The earlier paper study's developmental plain PID was replaced here by the actual Experimental PI class with its signed antiwindup. Private controller memories advance on the common first sample; observer origin samples are consumed once. Mathematical tests do not validate real hardware performance.

These are representative implementations for each research track, not completion of every method in the literature map. New neural/meta representation training, full DeePC/SPC comparison, robust SLS/tube guarantees, SCvx, HIL/Pi timing and physical flights remain separate work. Negative simulation outcomes remain candidates for informative measured comparison after implementation/timing checks; no alternative is deployed by this campaign.

After numerical completion, the obsolete uncorrected E dispatcher was removed and the raw inner adapter now rejects vertical FF after thrust clipping, routing future callers through the correct altitude adapter. This does not change any accepted numerical branch's arithmetic. Exact pre-cleanup stage source bytes were verified and preserved; final research source hashes can differ from those historical numeric snapshots. See pre_cleanup_source_verification.json and final_receipt.json. Thirty-four final tests pass, including the same-QP fallback and the specific vertical/reference-velocity integration regressions.
