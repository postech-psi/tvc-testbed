# What is worth testing, and what could be a paper

2026-11-10. This is a research plan, not an operating instruction or permission to move hardware. The [completed comparison](REPORT.md) owns numerical findings; the [selection protocol](SELECTION_PROTOCOL.md) owns the criteria fixed before its full-loop and ILC outcomes. Production PID remains the reference.

## A specific research question

**Can command-history and body-response identification without actuator sensing, with explicit prediction uncertainty, improve the recovery and tracking of a narrow-authority TVC vehicle enough to justify a more complex controller?**

This question uses the actual information boundary: attitude, angular velocity, commanded rings/motors, voltage, and historical maps. Actual ring position, RPM, thrust and hand force are not measured. An aggregate command-to-body model may be identifiable without identifying every physical component. This is useful even if the eventual controller remains PID.

Transport/filter delay and mechanical delay can remain inseparable. Informative, sufficiently exciting, contact-free data may identify a useful aggregate predictor without uniquely identifying the actuator. “Body-only” below is shorthand for this command-history/body-response boundary, not a promise of unique identification from passive attitude measurements.

The contribution cannot be just “MPC for TVC,” “adaptive rocket flight,” “TVC with a disturbance observer,” or “learning without a servo encoder.” Closest prior work already includes the [EPFL TVC drone](https://doi.org/10.1109/ICRA46639.2022.9811938), [QuadRocket adaptive free flight](https://arxiv.org/html/2607.02474), [constrained TVC with a reference governor](https://doi.org/10.1016/j.automatica.2021.109586), and [data-driven disturbance estimation on encoder-equipped TVC-related rigs](https://www.mdpi.com/2076-3417/16/16/8330). The distinction must be demonstrated: uncertain, hidden, slow actuation; limited authority; and a measured connection between model information and achievable closed-loop improvement. A literature search cannot certify an absolute first.

## Three paper routes, in order

| Route | Falsifiable central claim | Necessary result | Main reason to abandon or narrow it |
|---|---|---|---|
| A. Information-aware constrained control | Identified command-history dynamics plus credible uncertainty improve the performance/constraint tradeoff beyond a strong simple controller | Held-out multistep prediction, calibrated uncertainty, and repeated physical closed-loop benefit over tuned PID+FF, ESO+FF and identified nominal MPC | A well-tuned fixed controller performs equally well; uncertainty is too large for useful authority; runtime fails |
| B. When repeated-task learning is useful | Learning improves repeatable motions within an empirically measurable transfer region, at a justified repetition cost | Increment beyond the **same** observer/model FF; all support trials counted; repeatability/phase/sign changes; bounded regression under an implementable rule | Learning advantage is only a few hundredths of a degree, requires anticipation of unannounced pushes, or loses to model FF |
| C. Reproducible experimental benchmark | The platform and protocol reveal a meaningful limit of established controllers under hidden actuation | Reusable hardware/data, independent conditions, uncertainty-aware validation and strong baseline reproduction | Only one already-inspected flight or simulation is available; comparisons differ in information or limits |

Route A is the strongest hypothesis, not a demonstrated contribution. Route B is a specialized repeated-task project, not a general hand-push recovery solution. Route C can be scientifically useful if its measurement quality and reusable artifact are substantial; a collection of controller names is insufficient.

The completed coupled-loop comparison selects **ESO as the first conditional physical controller comparator**, with 17.96% attitude improvement and up to 13.20% XY-error deterioration across event/model aggregates. The new MPC implementations do not clear the performance screen. Therefore the immediate experiment is a measurement and PID/ESO comparison; the uncertainty-aware predictive paper remains a subsequent, falsifiable research branch rather than a promised winning controller.

## Physical work that buys the most information

First establish the current loaded command-to-body response while retaining the known stabilizing loop. A props-off servo map alone does not identify propulsion-loaded ring dynamics. A restrained or rotational fixture changes the dynamics, so document it and validate transfer before claiming free-flight behavior. Use the existing project flight/bench procedure and obtain its required authorization when executing a later experiment.

Record synchronized raw gyro/attitude, sent and applied-command timing where available, ring/motor commands, voltage, run configuration, saturation and navigation/reference data. Preserve complete runs. Use an independent external reference excitation with small, separately qualified amplitudes. Include both lateral axes, constant operating points and multiple frequencies rather than relying on a hover log or unknown human force. The convex probe allocation here proposes which frequencies might be informative; its nominal 96 seconds excludes resets and has not been qualified for execution.

Choose the identified map explicitly. A **reference-to-body closed-loop** predictor includes the retained PID and is appropriate for feedforward/governor or outer reference optimization. A **ring-command-to-body** predictor for direct-ring MPC requires an appropriate closed-loop estimator, potentially using the independent reference as an instrument. The first model cannot simply be substituted for the second.

Fit and compare three model classes on the same recordings:

1. The existing physical servo/motor model with a small aggregate gain/delay update.
2. A closed-loop identified input-output predictor (IV/PBSID/SPC or a suitable prediction-error estimator). Include command histories and transport delay, with no numerically differentiated acceleration label required.
3. A small history-based residual predictor only if it materially improves held-out multistep prediction beyond the first two. Constant, linear and physics-feature residuals are mandatory baselines for a neural representation.

Evaluate whole withheld maneuvers and whole changed operating conditions, not randomly shuffled adjacent samples. Freeze normalization, features, uncertainty estimation, controller gains and selection rules before final testing. Report excitation rank/conditioning, frequency coherence, prediction bias, delay/gain ambiguity and coverage of uncertainty intervals. Estimate feedback-correlated noise explicitly; an ordinary least-squares fit is not automatically an unbiased closed-loop model. [Closed-loop IV analysis](https://doi.org/10.1016/j.automatica.2004.09.016), [CL-DeePC/CL-SPC](https://arxiv.org/html/2402.14374).

## A compact controller comparison

Start with four comparable controller families, not every method in the literature:

| Controller | Purpose | Same information and limits |
|---|---|---|
| Current PID and a fairly tuned PID+FF | Operational baseline and stronger simple baseline | Same measured state, command limits and test budget |
| PID/PD + causal ESO + matched FF | Separates disturbance rejection from learning or optimization | No future disturbance and no true ring state |
| Identified nominal constrained MPC/SPC | Tests whether improved prediction alone matters | Same identification data and state/command histories |
| Uncertainty-aware constrained predictor | Tests the value of uncertainty handling | Same horizon, data and actuation; compare finite scenarios against an actual bounded formulation |

The fourth controller should initially be an output-feedback uncertainty formulation with a modest model dimension. Finite-scenario QP is a practical comparator, not a certified robust tube. If an enclosing uncertainty set can be validated, add tube/SLS or an offline LMI-designed controller. The inspected SLS implementation uses state feedback: transferring its guarantee requires an estimator/error bound or a justified measurable history-state formulation, not substituting hidden ring estimates for known states. If only a reliable frequency-response family is available, fixed-order robust DOB/filter synthesis may be a simpler useful branch. [Pinned SLS MPC author implementation](https://github.com/ShaoruChen/Polytopic-SLSMPC/tree/3f6873299ec5d0d2d87630a66486f723788390a4), [frequency-response DOB design](https://doi.org/10.1541/ieejjia.21005770).

Give DeePC, SPC and a parameterized physical predictor the same data, prediction horizon, constraints and tuning budget before concluding that the direct formulation helps. Original quadcopter DeePC retained an inner rate controller and used motion capture; those favorable sensing/architecture conditions must not be silently transferred to this inner servo loop. [DeePC experiment](https://pmc.ncbi.nlm.nih.gov/articles/PMC9291934/), [identification interpretation](https://arxiv.org/html/2101.01273).

Do not add an online learned compensation term on top of an unchanged integral term and credit the total improvement to learning. Use the existing matched I/compensation allocation and continuous transfer, then ablate them explicitly. Under saturation, compare equal anti-windup/freeze logic; no candidate may win by receiving greater travel, PWM, sensing, preview or a more favorable initial actuator state.

## Experiments and splits

Use separate sessions or runs for development and final evaluation. Create an operating-condition matrix before testing, spanning safe voltage and effective-load conditions that the team can independently record. Reserve an entire condition and entire run for final transfer evaluation. Randomize controller order within comparable battery/load blocks so voltage drift is not a controller advantage. Record all runs, failed attempts and intervention decisions.

For repeatable learning, specify the motion/known disturbance schedule in advance. Count every support trial as data and operational cost. Keep unpredictable pushes as a separate rejection/transfer test. A detector may use only past and current measurements; a gate keyed to the future pulse direction or time is an oracle. Compare fixed model FF, projected ILC, exact constrained ILC and the same nonlearning feedback.

For recovery, distinguish release time from contact: a hand can both perturb and constrain the vehicle. An initial-condition forecast has no measured future external force. Use independently annotated contact/release timing, sensor/video alignment and an interval sensitivity instead of fitting a single convenient release instant. Strong pushes at low height can be censored by ground contact before any controller has time to recover. Record clearance and actuator reserve, not just attitude RMS.

No numeric sample count is asserted sufficient from the current archive. Use an initial independent pilot block to estimate paired variability, then choose and freeze the number of independent runs/events and the smallest practically meaningful effect. Treat origins, synthetic model variations and noise seeds as sensitivities, not additional independent flights. Report paired effect sizes with cluster/run-level intervals and all worst cases.

## Required ablations and figure set

| Question | Controlled comparison | Figure or table |
|---|---|---|
| Did identification help? | Historical model vs same-data identified model, fixed controller | Frequency response; held-out multistep error and uncertainty coverage |
| Did robustness help? | Nominal vs uncertainty-aware controller, same model/data/horizon | Performance against delay/gain mismatch; feasibility and tightening/authority |
| Did learning help? | Same observer/FF with and without learned residual or ILC | Incremental improvement and support cost; transfer losses |
| Did hidden actuation matter? | Causal estimated state vs an explicitly labeled simulation oracle | Attainable-performance gap; no oracle in physical ranking |
| Was attitude traded for height? | Identical outer loops and thrust/servo limits | Time-aligned tilt, rates, height, XY, commands, saturation and reserve |
| Is the method executable? | Entire controller update on intended compute path | Median/p95/p99/max time, deadline misses and fallback behavior |
| Does the result generalize? | Unseen run/operating condition and hardware change | Per-condition paired results, not only an aggregate mean |

An online convex QP is not by itself a hard-real-time implementation. Include prediction-matrix updates, actuator estimation, uncertainty processing, solver setup and communication. A terminal-stability or robust-feasibility theorem must use the same uncertainty, estimator and constraint assumptions as the implemented loop. Otherwise label it a numerical controller rather than importing the paper's guarantee.

## Decision boundaries

Proceed to identification even if no advanced controller currently wins: reducing the dominant modeling uncertainty is valuable. Proceed to a limited controller comparison only when held-out prediction and worst-case coupled performance justify the extra mechanism. Keep PID if the gain is small or bought with altitude, saturation, timing or transfer risk. Pursue a paper only after the mechanism of improvement is separated from stronger tuning, extra information and model feedforward, with new independent physical evidence.
