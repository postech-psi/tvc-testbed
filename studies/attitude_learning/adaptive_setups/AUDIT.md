# Independent audit of adaptive setup studies

2026-11-07. Reviewer: separate method-audit agent. Scope: read-only review of controller, physical setup, learning runner and provenance guards. Production and hardware were not touched. Final numerical outcomes have not yet been read at this stage; the results section will be completed after both final receipts exist.

## Pre-result conclusions

The new study asks a narrower, useful question: whether repeated reference motions or identifiable physical mismatch create an opportunity that the earlier unpredictable hand-push assay did not. It does not presume an adaptive method must win. The parameter experiment and the ILC experiment test different claims and should not be pooled into one ranking.

| Component | What the code implements | Claim boundary |
|---|---|---|
| Structured adaptation | Three-parameter projected RLS for effective lever gain and two thrust-proportional trim coefficients, with matched filtered torque regressors, robust innovation and forgetting. | Effective response parameters, not independent measurements of physical CG, servo gain, thrust and inertia. Correctness of these physical interpretations depends on the command-driven actuator model. |
| Nominal / offset MPC | Finite-horizon constrained **linear attitude** QP; two ring commands, second-order ring state, fractional input delay and ring-reaction coupling. Offset branch adds a causal rate ESO and equilibrium trim target. | Not full nonlinear position/attitude MPC, robust MPC, GP-MPC or Neural MPC. Those remain literature comparisons. It has no demonstrated recursive-feasibility or nonlinear offset-free theorem and is not validated at flight rate on Pi. |
| ILC | Eight-coefficient smooth reference correction, finite-difference nominal closed-loop sensitivity, regularized norm-optimal update after complete prior trials, relaxation and radial amplitude projection. | An independent adaptation of lifted quadratic ILC. It is not the original author's Kalman/constraint solver, Q-filter gradient implementation, neural learner, or a new-motion generalization demonstration. |
| Known-parameter comparator | True simulated trim/effectiveness supplied through an explicit oracle-only configuration; the same command-driven actuator observer remains. | A parameter-information upper comparator, not perfect actuator sensing, future-force knowledge or an optimal controller. |

Primary equations, public-code scope and source pins are in [LITERATURE.md](LITERATURE.md) and [sources.json](sources.json).

## Resolved implementation finding

The first MPC draft added a decaying handoff offset **after** solving the constrained QP. The applied command therefore differed from the command whose predicted ring/rate constraints had been checked. This was reported before the final source freeze.

The corrected version places continuity inside the QP: the first optimized move equals the preceding applied command, then a declared temporary first-move allowance expands over the handoff interval. The output is the QP's first decision, without a post-solve additive offset. Added tests check the equality and applied-command correspondence. This allowance is a software handoff choice, not a measured servo limit.

## MPC physics, feedback and constraint review

* `continuous_model` uses the full inertia tensor in its geometric effectiveness. Its angular acceleration includes the correct ring-reaction mapping from inner/outer acceleration. Expanding the second-order ring equation into the angular A/B blocks is algebraically consistent with the explicit reaction term.
* `delay_model` implements the fractional ZOH split correctly. For 43 ms delay on a 10 ms prediction grid, the first 3 ms uses the older delayed input and the remaining 7 ms uses the next queued input. Queue order is oldest to newest. Two-step move blocking produces the intended 20 ms command interval.
* The controller receives measured attitude/rates and an actuator observer propagated from past applied commands. It does not accept actual simulated ring states, actual thrust, pulse force or future measured attitude. Only the declared reference function is previewed.
* The prediction linearizes at small tilt/ring motion with scheduled current estimated thrust; thrust/gyroscopic approximation and finite horizon remain modeling assumptions. The terminal cost is a heuristic tenfold final-state weight, **not** a Riccati terminal cost or terminal invariant set.
* Ring-angle and predicted actual-ring-rate bounds use the historical asymmetric hardware/model values. A slew penalty and the startup first-move allowance are separate software design choices.
* The effort penalty is centered on an estimated equilibrium trim. Feasibility and residual acceleration of that trim are diagnosed. A linear detectability test was added for the augmented constant rate-disturbance model. These are useful local checks; they do not establish general nonlinear offset-free performance of the implemented ESO/MPC combination.

One limitation remains intentionally visible: delayed inputs cannot alter the earliest predicted samples. If those predicted ring states/rates violate hard bounds, the QP is infeasible regardless of its new decision. A dedicated test verifies this failure is reported. On solver failure the actual previous command is held; this is not proof of constrained recovery. Reports must include solver failure counts/fractions and fallback behavior, separately from the 45° domain stop. Hard angle clipping alone would not establish predicted-rate feasibility.

## ILC sign, baseline and information review

For measured error \(e=r-y\), the implemented objective is

\[
 \|e-S\Delta w\|^2+\lambda\|w+\Delta w\|^2+\beta\|\Delta w\|^2.
\]

The update solves \((S^TS+(\lambda+\beta)I)\Delta w=S^Te-\lambda w\), then relaxes and projects it. The sign is correct. Output and input arrays use consistent axis-major ordering. Projection scales the whole waveform radially, preserving zero mean and smooth endpoints; it does not independently clip samples and accidentally reintroduce DC. It is not an exact constrained quadratic optimizer.

The nominal feedforward comparator uses the **same** nominal closed-loop model, eight-dimensional basis and 2° correction bound. Separate nominal sensitivities are built for current PID, selected PID and ESO. ILC starts from ESO nominal feedforward, so its incremental benefit can be compared directly with the corresponding ESO nominal-feedforward branch rather than only the original PID.

Four complete, measured-attitude support trials update the coefficients. A stopped trial is preserved but cannot supply padded unobserved error to a learning update. Coefficients freeze before three final noise-replicate queries. No query error is fed back into the learned coefficients. True simulated attitude is used for scoring, not the ILC update. The principal score remains error from the **original** desired attitude, not from the corrected reference.

Final conditions are new combinations of physical hypothesis and motion parameters, but each gets four repetitions of that same motion. This is repeated-task adaptation, not zero-shot performance or generalization to a new reference. The changed-motion and query-only nonrepeatable-pulse branches reuse the frozen learned correction without new support. A residual benefit there would not mean the learner predicted the unknown pulse.

## Physical setup and protocol review

`payload_params` updates mass, CG and inertia consistently using the parallel-axis relation. It changes the pivot-to-CG thrust vector and does not add a duplicate gravity moment. Payload positions/effectiveness/delay are declared hypotheses. Every method receives the changed mass and inertia; only lateral trim/effectiveness remain unknown in the structured-estimation task. Therefore this is not an unknown-total-payload-mass experiment.

The two parameter-study branches differ in pre-push excitation. RLS adaptation freezes at 12 s; the later push begins at 14 s and is not previewed. ESO remains causal and continues adapting. This distinguishes learned persistent parameters from instantaneous disturbance rejection. Information eigenvalues diagnose the assumed regression; they are not calibrated physical confidence intervals.

The excited branch also retains its 0.055 thrust-ratio modulation throughout the 12–20 s scored interval, whereas the level branch uses constant requested thrust. Consequently their contrast is **joint earlier attitude excitation plus continued thrust variation**, not a pure calibration-only experiment with identical later inputs. Within-task controller comparisons remain paired. A difference between excited and level branches cannot by itself establish the causal benefit of the earlier identification maneuver. The frozen protocol is preserved; this limitation must accompany its results.

Fairness and interpretation limits:

1. Current PID is preserved. The ILC study additionally tunes angle/rate P gains on two development conditions and gives nominal feedforward to each baseline. This is a bounded tuning comparison, not proof that the globally best PID/I/D/filter/limit configuration was exhausted.
2. Four final physical conditions with three noise queries are **four** physical scenarios, not twelve independent hardware tests. In the parameter/MPC study, four physical cases with/without excitation are paired, not eight independently sampled physical configurations.
3. Common motor/ring limits, command-to-plant timing and sensor-noise hypotheses are used. The assay is attitude-only; full translation is propagated without altitude/contact control. Its displacement cannot be described as a successful hovering or position-control flight.
4. Penalized stopped-tail RMS can be strongly affected by a few failed branches. Present all per-case stop counts, ordinary completed-case errors and intermediate support trajectories; do not report only a mean percentage.
5. Existing U135/U139 data informs configuration/ranges and earlier model choices. These new simulation conditions are not new real-flight validation or blind rediscovery of earlier measurements.

## Provenance review

The initial ILC protocol protected its own sources and production inputs but omitted several transitive study modules and trusted any existing nominal cache. This was reported before final evaluation. The separate `ilc_guarded_final.py` wrapper preserves frozen numerical code and now:

* validates and merges the earlier refinement source lock;
* resolves the shared context and hashes imported repository Python modules;
* locks the protocol, selected configuration, wrapper and pre-existing nominal caches;
* checks every cache against its generation receipt;
* verifies these sources again after final evaluation and records newly generated caches.

This is an appropriate pre-result provenance extension, not a numerical-method change. The parameter/MPC runner already merges the earlier refinement lock and its new computational sources. A separate `parameter_mpc_guarded_final.py` now resolves the lazy controller modules, adds imported repository Python sources, checks selection against protocol/development metrics, and records hashes before final execution. It verifies them afterward and binds final metrics, receipt and every expected trace into a second receipt. Conflicting earlier versus newly observed digests are rejected rather than overwritten. Its CLI import and rejection of changed/conflicting hashes were checked without running a final trial. Tests cited by the final report must be those actually run after the final pre-freeze fixes.

## Final receipt and outcome audit

Both guarded primary final runs completed. `audit_results.py` independently checked the 117 ILC and 116 parameter/MPC locked entries, original protocol/selection bindings, development-only selections, nominal-cache receipts and every hashed final trace. It recomputed all 168 final/negative-query RMS scores and 16 ILC support scores from the CSV trajectories (absolute discrepancy below 1e-10 degrees), and verified that ILC correction samples are identical across all three query repetitions. The audit did not execute a controller or tune a method.

The primary studies contain **569 distinct simulated branches**: ILC 255 nominal-sensitivity branches, 78 development branches, 16 final support trials and 96 final/negative queries; parameter/MPC 52 development and 72 final branches. Nominal finite-difference branches are model calculations, not independent validation scenarios. The primary count excludes later separately declared diagnostic extensions. The machine-readable record is `out/attitude_learning/adaptive_setups/independent_audit.json`. Its `passed: true` accepts integrity and arithmetic, not universal controller superiority. The parent reports 150 focused tests passing after the pre-freeze fixes; this audit separately verified result evidence.

### Repeated-maneuver result

| Method | Mean original-reference pointing RMS, degrees |
|---|---:|
| Current PID | 0.893256 |
| Current PID + nominal feedforward | 0.579354 |
| Development-selected PID | 0.504380 |
| Selected PID + nominal feedforward | 0.294464 |
| ESO | 0.708175 |
| ESO + nominal feedforward | 0.278144 |
| ESO + nominal feedforward + ILC | 0.278203 |

**The new ILC increment did not improve the matched comparator.** Its mean is 0.0213% worse than ESO plus the same nominal feedforward. It wins 6/12 paired noise queries and 2/4 physical-condition means; the two improved condition means change by less than 0.5%. The 5.52% mean advantage over selected PID plus feedforward is also attributable to a different feedback controller, because ESO plus nominal feedforward already achieves that performance. Do not label either comparison a demonstrated learning gain. All 96 final/negative queries and 16 support trials finish without a domain stop.

Frozen correction reused on a different motion gives 0.555486° versus 0.148700° for freshly computed nominal feedforward. This is a failure to transfer the **whole old-motion correction**, which includes its old nominal feedforward. It does not isolate harm from the much smaller learned increment. The query-only pulse comparison is 0.482602° versus 0.482352°, again no incremental learning benefit. A separately declared stale-nominal-feedforward diagnostic is appropriate to expose the changed-motion confound; it cannot retroactively become part of the primary protocol.

The maximum horizontal displacement among primary final queries is 50.34 m, and maximum final height is 41.80 m. These are simulated consequences of an attitude-only assay with prescribed thrust and no altitude/contact controller. The results validate neither a hovering trajectory nor ground/height realism.

### Parameter/MPC result

| Method | Mean assay RMS, degrees | Reduction from current PID |
|---|---:|---:|
| Current PID | 0.520865 | — |
| Current PID + preview feedforward | 0.520862 | 0.001% |
| ESO | 1.042092 | −100.07% |
| Constant adaptive head | 1.043507 | −100.34% |
| Frozen parameter model | 1.583294 | −203.97% |
| Structured parameter adaptation | 0.874625 | −67.92% |
| Exact-parameter oracle | 0.827721 | −58.91% |
| Nominal constrained linear MPC | 0.867537 | −66.56% |
| ESO-offset constrained linear MPC | 0.442189 | 15.11% |

ESO-offset MPC meets the declared average gate: 15.11% lower RMS than current PID, 57.57% lower than ESO, with no extra domain stops. It wins 6/8 paired tasks against PID and 8/8 against ESO. This supports a **conditional advantage over the current PID in this assay**, not superiority over an exhaustively optimized PID. The parameter/MPC protocol did not import the separate ILC study's selected PID gains.

The largest-delay physical condition also changes payload and effectiveness. In that condition offset MPC produces 1.1125°/1.0316° for level/excited tasks versus PID 0.5417°/0.5292°: up to **105.4% worse**. Offset MPC records 293/260 unsuccessful QP solves, of which 111/95 occur during the scored interval; each invokes the declared hold-last-command fallback. Across other tasks it records 1–6 total failures, including a few around the unknown pulse. Thus domain completion cannot be described as uninterrupted constrained MPC operation. Neither the exact-parameter oracle nor structured adaptation recovers PID performance in this combined scenario. Correct trim/effectiveness alone is insufficient there; the experiment does not isolate which remaining model mismatch is causal.

MPC's maximum observed per-trial 99th-percentile update time is 12.72 ms for offset MPC and 12.26 ms for nominal MPC on the laptop under the study's worker load. These are host measurements, not Pi timing validation or a real-time deployment claim.

Level versus excited means are close for structured adaptation (0.8733° versus 0.8759°). This result does not demonstrate a benefit of the earlier calibration motion, especially because the excited assay also retains ongoing thrust modulation. All 72 parameter/MPC final branches complete without a tilt-domain stop, so these means are not inflated by the 45° missing-tail penalty.

### Supplemental work

The three-query stale-feedforward diagnostic has its own protocol, source/result bindings and receipt, all independently verified. On the same changed-motion queries, fresh nominal feedforward gives 0.148700°, stale nominal feedforward 0.556130°, and stale nominal feedforward plus ILC 0.555486°. The tiny learned increment improves the stale feedforward result by 0.000644°. Almost all the changed-motion deterioration therefore belongs to reuse of the old nominal trajectory correction, rather than the ILC increment. This is a posthoc mechanism-attribution result, not a new confirmatory study.

The repeatable-disturbance extension completed with a separate locked protocol and receipt. Its 72 query and 16 support scores were independently recomputed; source/cache/result hashes and unchanged correction across all query groups were verified. All 88 branches finish without a domain stop. The learner, eight coefficients, 2° bound and selected update gains remain unchanged. It receives four completed measured responses, never the pulse's prescribed timing or moment.

| Pulse condition after four support trials | Matched ESO + nominal FF | Same controller + learned correction | Mean reduction | Paired wins |
|---|---:|---:|---:|---:|
| Same pulse repeats | 0.465948° | 0.437963° | **6.01%** | 12/12 |
| Pulse direction reverses | 0.455960° | 0.509106° | −11.66% | 0/12 |
| Pulse timing/direction changes | 0.463774° | 0.479691° | −3.43% | 2/12 |

This is a modest **conditional learning benefit** over a matched strong feedforward comparator when the disturbance repeats. Unlike the primary task, the residual is deliberately repeatable and was not supplied to the nominal model. The same learned correction harms the changed-disturbance comparisons. It therefore does not establish rejection of arbitrary hand pushes or general adaptation to unknown disturbance timing.

This extension was chosen after inspecting the primary null result. Its four physical cases were used earlier; its three query noise realizations per case are fresh relative to support, but they are not independent new physical validation. No neural-network method was introduced here: this is classical trial-to-trial ILC. The primary 569 branches remain hash-identical.

### Posthoc delay-only intervention

A separate eight-branch diagnostic repeats the problematic physical case for current PID, ESO, structured adaptation and offset MPC, with level/excited tasks. Independent protocol comparison confirms that **only actual simulated servo deadtime changes from 50 to 30 ms**. Seeds, payload, effectiveness, reference, requested thrust, voltage and controller settings remain identical. Source/output hashes, all eight trajectory-derived scores and the before/after summary were verified; all 72 primary parameter/MPC traces remain unchanged.

| Method | Level: 50 → 30 ms RMS | Excited: 50 → 30 ms RMS |
|---|---:|---:|
| Current PID | 0.5417° → 0.3760° | 0.5292° → 0.3729° |
| ESO | 2.8800° → 0.7078° | 2.8865° → 0.7227° |
| Structured adaptation | 2.2591° → 0.3916° | 2.2639° → 0.3908° |
| Offset MPC | 1.1125° → 0.1550° | 1.0316° → 0.1600° |

Offset MPC's unsuccessful QP solves fall from 293/260 to 1/1. These paired interventions show a large causal sensitivity to the added 20 ms **within the fixed simulation model**. They support actuator-delay mismatch as an important mechanism in that simulated failure. They do not measure the real servo's present delay, diagnose a particular real flight, or show that changing software alone makes the physical servo faster. The experiment was specified after seeing the primary failure and is not independent final validation. No controller was retuned, and all eight diagnostic trials complete without a domain stop.

### Posthoc fixed tuned-PID pulse comparator

The final additional comparison runs the previously selected PID gains (angle P 4, rate P 8) plus the same bounded nominal-model feedforward on the exact twelve repeated-pulse query seeds. Two existing nominal caches are reused; two missing development-case caches require 34 new nominal finite-difference calculations. The audit independently reconstructed their eight-column central sensitivities and fixed ridge feedforward coefficients from saved traces. All twelve query scores, source/cache/output hashes, identical cases/seeds and unchanged gain selection were verified. The nominal plant contains no pulse, and measured pulse responses never fit these PID feedforward models.

| Fixed matched-query controller | Mean RMS |
|---|---:|
| Development-selected PID + nominal feedforward | 0.684858° |
| ESO + nominal feedforward | 0.465948° |
| ESO + same nominal feedforward + ILC | 0.437963° |

This adds the direct PID comparator requested, but the PID-to-ILC difference changes both feedback and learning. **Only 0.465948° → 0.437963° (6.01%) isolates the learned increment**. The comparator was declared after the pulse result, used fixed existing gains without retuning, and adds no new physical-domain evidence. All twelve additional queries finish without a domain stop.

The final total is **714 branches**: 569 primary, three stale-feedforward diagnostics, 88 repeated-pulse exploratory branches, eight delay-only diagnostics and 46 fixed-PID-comparator branches (34 nominal-model calculations plus twelve queries). Primary and posthoc evidence remain separate in `independent_audit.json`.
