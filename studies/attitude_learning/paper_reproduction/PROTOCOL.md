# Linsen and Spannagl: comparison boundary

2026-11-10. Research code only. The machine-readable experiment protocol and
selection receipt written by the runner are the authoritative case/configuration
lists. This document fixes the interpretation and audit requirements; it does not
claim an experiment has finished.

## What is being compared

The common physical simulator is the archived November 6 vehicle model: full
inertia, coupled motor map, asymmetric gimbal limits, second-order ring dynamics,
ring reaction, motor response, transport delay and the existing voltage-dependent
plant correction. None of these plant states or residual loads is supplied to a
controller as measured feedback. The flight controller and settings in the live
working tree remain unchanged.

The PID reference is the reconstructed **U139 deployed controller**, including its
past filter/integral memory. It is not claimed to include later November 10 live
navigation edits. Linsen's direct NMPC and Spannagl's NMPC-over-attitude-PID are
different architectures. They must not be represented by the same outer QP with
different labels. The method-specific fidelity documents identify the published
equations, source revision, hardware substitutions and unavailable details.

## Data separation

All these flights were examined in earlier work. A split made now is retrospective
controller development/evaluation separation, **not a blind prospective flight
test**. A new controller's weights, estimator settings and setpoint extraction
parameters may be selected using development cases only. Freeze the candidate
grid before development, then freeze the selected configuration and its hash
before computing evaluation cases. No random row split is allowed.

Suitable U135 development origins, established by the earlier video/log audit,
are `push_1` at ARM 61.3508 s and `track_release_push` at ARM 84.0467 s. Their
contact/target-change censoring times are 65.2 and 87.45 s respectively. U135
`push_2` at 97.7499 s, censored at 100 s, can be reserved as an additional attitude
transfer check. If U135 translation is reset to a standard hover condition, label
that case **synthetic recovery initialized with measured attitude/rate**. Such a
case is not a reconstruction or validation of U135 position hold. State exactly
which states, command histories and controller memories are retained or reset.

Keep every U139 physical event out of this study's controller selection. The
available small-event origins are:

| Event | Release estimate [ARM s] | Conservative later origin [ARM s] |
|---|---:|---:|
| U139 push 1 | 80.2521 | 81.2501 |
| U139 push 2 | 87.2483 | 88.2463 |

Use three-second forecasts for these origins. A release estimate is a timing
sensitivity and may still overlap contact; the later origin is the primary
free-response comparison. The strong event has origins 95.8014 and 96.2006 s and
is censored at 96.75 s. The later origin provides only about 0.55 s. Neither
survival to that endpoint nor a lower short-window error establishes recovery.
Longer forecasts, if added, are explicit unobserved continuations and must be
shown separately from the censored evidence window.

The existing three plant hypotheses were already defined using U135 push 1 and
U139 push 1. Therefore evaluation on those models is **conditional control-model
sensitivity**, not independent validation of a newly fitted physical model.
Publish all retained hypotheses, rather than choosing the plant that favors a
controller. Origins of one push and model branches are correlated; the number of
branches is not a count of independent physical experiments.

## Information boundary and initialization

At an origin, all methods receive the same measured 13-state estimate and the
same fixed position/height goal. The physical actuator queues are replayed from
strictly earlier commands and copied identically between candidates. Estimators
may warm up on earlier state estimates and issued commands. They may not inspect
the simulator's true servo angle, true thrust, true load or future flight states.
The quaternion convention is scalar-first, body-to-world; body +z is thrust.

After the origin, feedback comes exclusively from the simulated state. Freeze
external pilot input and voltage at the origin for the primary experiment. Future
recorded attitude targets, throttle changes or actuator commands must not guide
either alternative controller. The implementation uses a fixed100Hz post-origin grid with2ms physical integration and a shortened final interval; native measured timestamps are used for prefix/origin alignment.
Recorded post-origin trajectories may appear in a plot as observed context, not
as the ground truth response of a controller that was never flown.

A switch-continuity adapter, if used, must be common and explicitly reported.
Report both the unconstrained candidate's first proposed command difference and
the applied command difference. Passing a common first PID sample alone does
not prove the next sample is bumpless. Preserve PID integral history unless an
ablation explicitly removes it; do not add a second direct integral-like torque
compensator without testing their interaction.

## Comparable metrics

Use the **common** XY and height goals, vertical tilt, body rates, clearance proxy,
actuator use and domain exits. An attitude error measured against each method's
own chosen attitude target is diagnostic only: changing the target can reduce
that error without improving recovery. Report absolute numbers alongside relative
changes. A controller may trade larger deliberate tilt for faster XY recovery;
neither scalar alone decides superiority.

Every branch has the same planned duration. Terminating at ground-proxy crossing,
45-degree tilt or nonfinite state is an offline model-domain failure, not a new
flight stop rule. Missing time after failure receives an explicit penalty, and
domain exit counts are reported. Do not allow an early crash to produce a better
integrated score. A regular native-sample tail of a few milliseconds is not a
failure. Clearance uses the frozen estimated ground datum and rigid leg geometry;
it is not a measured range or a contact-dynamics model.

Report solver failures, accepted constraint residuals, fallback duration, command
jumps, saturation and update timing. Timings on this Windows laptop are not Pi
deadline measurements. If a slow optimization is applied without a simulated
compute delay, label it a zero-compute-delay algorithmic comparison. A separate
deadline/delay assay is required before recommending an onboard rate.

## Reproduction and source guard

The frozen `research_selection/isolated_full_loop` tree owns its archived imports.
Do not silently import today's `tvc_control` package into yesterday's snapshots.
Record module file paths and hashes, plus the archived source/data manifests.
Capture named live production-file hashes before and after this work separately:
historical correctness and live-tree preservation are different checks. Reject
links/junctions and unexpected archive members; do not rewrite original data.

Before accepting results, test the common rotation/thrust-axis signs, hover
equilibrium, collocation or discretization identities, actuator-bound handling,
split disjointness, future-data exclusion, and failure-tail scoring. Inspect each
method's published-equation correspondence independently of outcome. An
implementation correction after opening evaluation results requires invalidating
the affected receipt and recording what changed; it is not an opportunity to
retune on that evaluation set.

## Claims this study can support

The result can identify a conditional simulation advantage and a worthwhile
physical comparison, or demonstrate why the current formulation is unsuitable.
It cannot establish actual alternate-controller flight performance. Generic
onboard optimization, force/torque coupling and offset estimation are already
present in [Linsen et al.](https://doi.org/10.1109/ICRA46639.2022.9811938) and
[Spannagl et al.](https://arxiv.org/abs/2103.04709). A paper contribution needs an
identified mechanism, an appropriate strong comparator and prospective physical
evidence. Hidden servo-state uncertainty with measured calibration and constrained
authority is a hypothesis to test, not an established novelty claim.
