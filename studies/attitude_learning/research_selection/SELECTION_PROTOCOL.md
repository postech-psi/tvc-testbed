# Research selection protocol — 2026-11-10

This protocol separates numerical correctness, physical-test priority and a possible paper contribution. It is written before the new full-loop and constrained-ILC outcome tables. The completed experiment-design information scores are already known; they are not prospective controller evidence. All earlier U135/U139 runs have been inspected. There is no untouched real-flight test set left in this archive.

## Questions and comparisons

1. Does softening *predicted actuator-state* bounds remove numerical infeasibility without creating unacceptable predicted/physical excursions? Keep calibrated command bounds hard. Compare the previous hard MPC with otherwise matched soft MPC.
2. Does a finite causal delay-model bank improve uncertainty tolerance over the nominal soft MPC? Label it finite-scenario performance, not a robust invariant-set certificate.
3. Does exact constrained/ensemble ILC retain useful learned feedforward with less harm under changed disturbance? Compare against original projected ILC, the same observer/model FF, and the previously selected PID/model FF. The entire PID-to-learning difference is not a learning-only effect.
4. Can convex allocation of predefined probes improve aggregate command-to-body identification information with the same duration/energy budget? Test separately declared model hypotheses, including one outside the design range. Information proxies are not measured identification accuracy.

The new full-loop assay initializes from measured U139 state and past-only controller/actuator histories, holds only the pre-origin targets and pilot/voltage condition, and closes attitude, height and position feedback on the propagated state. It must not replay future measured thrust, inferred attitude targets or selection flags. Recorded sample timing can be retained as a disclosed conditioning variable. Initial-state and physical-model uncertainty remain hypotheses.

## Predeclared screen for a *controller* bench shortlist

These thresholds are research decision criteria, not new vehicle stops, flight certification or universal safety margins.

- No unexplained numerical failure, hidden actuator-state input, future measured output/target/thrust leakage, or undocumented output-limit change.
- Report each physical event before aggregating. Early/release/late origins are timing sensitivities of the same event, not independent replications. Model hypotheses and noise realizations are not extra flights.
- A strong candidate should reduce event-weighted attitude RMS by at least15% **and**0.2° against current PID, while not losing materially to the previously tuned PID. An improvement smaller than those thresholds may still justify a cheap identification experiment, but not controller replacement.
- No additional offline contact/tilt-domain exits relative to the corresponding baseline. Report both exit-penalized errors and common-completion results; do not hide failures by shortening the score window.
- Report worst event deterioration, height minimum/error, horizontal speed/target error and actuator reserve. A mean gain with a >10% worst-event attitude deterioration, or >20% deterioration in height/XY error, stays a conditional research candidate.
- Report solve attempts, fallback, slack, original unrelaxed constraint violations and timing separately. A feasible softened QP does not imply feasible physical actuator states.
- Desktop p99 update time is a computational screening metric. It cannot certify Pi100Hz operation; any selected solver needs optimized implementation and measured timing on the actual compute path before flight.

The stronger fixed PID came from a different earlier assay. It is a comparator, not a claim of globally optimized PID. No new real-data tuning is performed after looking at this assay's final table.

## Learning evidence rules

Each trial's support data must finish before its query begins. Fresh query noise does not make reused physical conditions an independent domain test. Four learning repetitions are part of the experiment cost and must appear in the paper. Keep identical FF/model information and limits for learned/nonlearned comparators. Separate repeated, reversed and irregular disturbances. No gate may use the upcoming disturbance sign/time or the current query's future tracking error.

New ILC hyperparameters may be selected only on explicitly named development configurations; record all candidates, then freeze the selection before final conditions. Model-ensemble weights are not probabilities unless calibrated. Model-predicted command constraints are not certified hardware constraints under an unbounded modeling error.

## Evidence needed to justify physical work

**Identification/bench investigation:** useful even if no controller clears the improvement screen, provided it measures the dominant unknown using existing body attitude/gyro and commanded inputs. The identified object is an aggregate input-output response. Do not claim that unmeasured servo angle, torque, thrust, inertia and CG have all been independently identified from the same response.

**Powered rotational testing:** requires the existing project procedure and a fresh, explicit hardware authorization. A fixture changes dynamics and must be modeled/recorded. Existing archived motor/servo maps are references to earlier builds, not a present loaded-response measurement.

**Free flight:** requires successful current-build checks, independent held-out recorded responses, a controller comparison that includes height/position/recovery reserve, and measured timing. The present simulation alone cannot authorize or select a flight-ready replacement. No hardware command or deployment is part of this study.

## What could support a paper

A controller running on this vehicle is engineering implementation; it is not automatically a methodological contribution. A credible paper needs a precise gap relative to the closest TVC and non-TVC methods, an explicit uncertainty/information boundary, strong comparisons, an ablation that identifies the cause of improvement, and prospective physical evidence with reproducible data.

The outcome must distinguish: **worth measuring next**, **worth a limited physical controller comparison**, **credible paper hypothesis**, and **demonstrated contribution**. The last category remains empty until the required new evidence exists. Negative or conditional findings should remain in the artifact and can motivate the measurement study without being sold as a successful new controller.
