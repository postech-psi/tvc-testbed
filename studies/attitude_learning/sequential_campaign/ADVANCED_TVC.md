# Adaptive and predictive control on the TVC testbed

These implementations use the archived TVC command limits and the same nominal
actuator geometry. They transfer the relevant algorithmic mechanisms from
quadrotor work to a two-ring, two-motor vehicle. The original aircraft,
controllers, training distributions, and flight performance remain distinct.

## Implementations and matched comparisons

| Method | TVC implementation | Matched comparison and interpretation |
|---|---|---|
| L1 TVC | Predicts world velocity and body rate from the issued-command delay and motor/ring model. A Hurwitz error predictor and matrix-exponential piecewise-constant update estimate six-axis acceleration uncertainty. The four-column TVC input Jacobian and its two-dimensional complement separate matched and unmatched effects. Only matched terms are low-pass filtered and subtracted from the cascade command before the common limits. | Compare with the same PI cascade and the existing PI + ESO. This transfers the full predictor/adaptation/filter mechanism. Our actuator model, PI baseline, and TVC channel replace the original geometric quadrotor plant. The paper's closed-loop guarantee does not carry over. |
| GP-MPC | A two-output Gaussian posterior fits angular acceleration residuals using 96 support points from 14 synthetic tasks. Its posterior mean and local Jacobian enter the constrained linear MPC prediction. Posterior uncertainty attenuates the contribution. | Compare with the same linear MPC + ESO, at the same 20 ms solve period and 10 ms modeled command latency. This is a locally linearized residual GP inside the optimization. It does not propagate GP variance into chance constraints or reproduce the original high-speed aerodynamic model. |
| Direct adaptive NMPC | The nonlinear, delayed ring/motor/body predictor uses the effective mass estimated from modeled thrust and vertical kinematics. A force/moment observer estimates the residual. One RTI step optimizes the ring and motor commands. A rejected step schedules the common cascade command as fallback. | Compare against the same optimizer, horizon, simulated 60 ms command latency and fallback with nominal mass and zero estimated wrench. The inertia remains fixed in the predictor. |
| Adaptive outer NMPC | Uses a nonlinear force-projection and acceleration-lag model over a 0.9 s horizon. Online mass and world-acceleration estimates change the prediction and the altitude feedforward. At 10 Hz it adds a bounded acceleration correction before the archived outer-loop and actuator limits, while the existing attitude controller remains active. | Compare against the same outer optimizer, 20 ms simulated solve latency and limits, with a fixed mass and zero disturbance estimate. Its horizon uses a local approximation to the requested path. The force cap in the predictor is separate from the final individual motor and ring limits in the shared simulation. |
| Rapid policy adaptation | Pretrains a bounded, 15-parameter policy that adds small ring and thrust corrections to the cascade. The online version updates effective mass, lateral effectiveness and local residual estimates from causal observations, then takes an analytic gradient step through a differentiable short-horizon delay-and-lag model every 0.2 s. | Compare with the same pretrained policy with frozen weights. Both use the same causal context estimator in their forward pass. This is a low-dimensional TVC transfer of the differentiable policy-adaptation mechanism. It uses a reduced local model and does not reproduce the original network, replay buffers, or parallel simulator. |

Primary sources and equations:
[L1Quad, Algorithm 1](https://arxiv.org/html/2302.07208#S4),
[Torrente et al., GP-MPC](https://arxiv.org/abs/2102.05773),
[Hanover et al., adaptive NMPC](https://arxiv.org/abs/2109.04210), and
[Pan et al., differentiable policy adaptation](https://arxiv.org/html/2508.21065v2#S3).
The adaptive NMPC here updates parameters inside the prediction, while
Hanover et al. combine nominal NMPC with a separate L1 augmentation.

## Test conditions

The test matrix includes nominal and delayed continuous pulse sequences,
a smooth helix, a figure-eight with disturbances, two continuous 0.15–3 Hz
sweeps, off-axis payload drain with and without a hidden 6% thrust deficit, and
a severe sequence. Each trial carries state between pulses. The 2 m XY
containment benchmark is a scoring boundary, separate from simulation exits
at 45° tilt or modeled ground contact. Scores for an early exit are censored
and cannot be ranked by raw RMS against full traces. Latency is fixed in
simulation, and wall times are profiled separately on a concurrent desktop.
Ideal body feedback follows the initial archived snapshot. True actuator
angles, delivered thrust, payload mass, and disturbance schedules remain
hidden from the controllers.

## Results

The completed campaign contains 117 cases across 13 methods and nine
scenarios. The LQR + ESO controller completes and stays within 2 m in four
scenarios, the highest count in this particular matrix. INDI, nominal linear
MPC + ESO, and GP-MPC each contain three. All methods exit the severe sequence.
Neither direct NMPC finishes any of the nine scenarios. Several direct
runs exit before the first planned input disturbance, so these outcomes
diagnose this direct architecture and timing setup. They do not isolate the
effect of adaptation on push recovery.

| Paired contrast | Favorable observation | Cost or failure |
|---|---|---|
| L1 TVC vs PI | In the uncertain swept-sine, XY RMS falls from 35.05 m to 5.98 m and peak tilt from 10.42° to 8.82°. | Both breach containment. XY RMS rises from 0.60 to 0.90 m on nominal pulses and from 0.39 to 2.30 m on delayed pulses. On the matched wet run it rises from 1.95 to 5.20 m. |
| GP-MPC vs linear MPC + ESO | Delayed pulse XY RMS improves from 1.069 to 0.463 m and stays within 2 m. Disturbed figure-eight error improves from 2.776 to 1.195 m. | Nominal pulse RMS rises from 0.469 to 0.694 m and breaches containment. The GP used 1,440 solver fallbacks across the matrix versus 1,391 for nominal MPC. Held-out residual prediction was 1.552 rad/s² versus 1.553 for zero. The observed closed-loop change is not evidence of a broadly accurate learned model. |
| Adaptive outer NMPC vs fixed outer NMPC | On the disturbed figure-eight, XY RMS improves from 3.54 to 2.91 m. | Both breach containment. On the helix, the fixed outer controller achieves 0.017 m and the adaptive version 0.081 m. PI achieves 0.048 m. |
| Rapid vs frozen learned policy | On the disturbed figure-eight, online updates reduce XY RMS from 1.118 to 1.056 m. On the matched wet task they reduce 1.805 to 1.725 m. | Both breach containment in those cases. On the nominal swept-sine, updates worsen XY RMS from 8.72 to 9.00 m. Pretraining reduced the reduced-model rollout objective from 0.69428 to 0.69261. |

The wet run illustrates the importance of reporting what was estimated and
what improved. The adaptive outer controller estimates mass to 9.8 g RMS
with the matched thrust map, versus 69.3 g for fixed initial mass. It still
increases XY and height error. The hidden 6% thrust deficit raises its mass
error to 77.5 g. This outcome is consistent with ambiguity between mass and
delivered force. The hidden-deficit case starts with a smaller 120 g payload
than the earlier 160–180 g wet tests. It does not contradict the earlier
loss of wet-hover clearance with heavier payloads.

The median of branch p99 desktop update times is approximately 3.1 ms for
LQR + ESO, 12.6 ms for linear MPC, 12.8 ms for GP-MPC, and 54 ms for direct
adaptive NMPC. These timings include concurrent desktop load and are separate
from the assigned fixed command delays. Direct NMPC often rejects a predicted
command and uses its delayed cascade fallback. A controller that exits early
can report low RMS over its short trace. The outcome figure omits those RMS
values and marks the exit explicitly.

The [output directory](../../../out/attitude_learning/sequential_campaign_20261114/continuous_recovery_20261114/advanced_tvc/)
contains the outcome figure, traces, event-level recovery, training receipts,
and source snapshots. Verification checked all trace ring/motor bounds and
117 output pairs. The focused suite passed 59 checks. The first 99-case batch
was archived after the source guard detected a benchmark edit while adding
the outer loop. The reported batch reran the full comparison with fixed
sources. The research-only code and all runs preserved 70 production files.

## Prospective experiment design

1. **Identify the loaded vehicle first.** Synchronize software output, both
   physical ring angles, gyro, height, voltage, and thrust or its independently
   checked proxy. Collect repeatable commands in both axes at several thrust
   levels and measure the wet and dry operating points. Use entire withheld
   runs to test whether the model predicts the braking transition and ring
   cross-coupling.
2. **Test return and containment.** Predeclare alternating low and medium
   pulse sequences with a measured release time, direction, and repeatable
   amplitude. Include a matched ordering so a single increasing staircase
   does not confound amplitude with controller memory or battery state.
   Compare PI, PI + ESO, LQR + ESO, and INDI first. Add GP-MPC and the nominal
   MPC only after a matched Pi timing test. Record speed at upright,
   opposite tilt peak, height loss, saturation duration, containment and
   time to joint recovery. Score the pulse as unrecovered if an intervention,
   domain exit, or next pulse prevents observing recovery.
3. **Test predictable motion separately.** Run the same feasible figure-eight
   and helix with the same feedforward and test-area bounds. Compare the
   cascade, fixed outer NMPC, and the best recovery comparator. An additional
   matched disturbed path tests whether tracking improvements survive when
   actuator and height reserve are consumed.
4. **Test adaptation with an independently measured change.** Use weighed
   ballast at fixed wet, intermediate, and dry states before a variable
   drain trial. Reserve a drain and voltage condition for evaluation. Compare
   fixed and adaptive versions with the same controller architecture.
   Report height and position along with independently measured mass and
   thrust. Give the learned policy the same sensing, fallback, and data
   budget as its frozen-weight baseline.
5. **Report tradeoffs by scenario and run.** Establish practical effect
   thresholds and collect a pilot block to estimate trial-to-trial variation
   before fixing the number of independent repetitions. Randomize the
   controller order within matched operating blocks. Use paired differences
   and run-level intervals. Keep exits, containment breaches, solver fallback,
   and deadline tails visible even if mean tracking error improves.

The physical test procedure and authorization are owned by
[FLIGHT_TEST.md](../../../docs/FLIGHT_TEST.md). The simulator has no vehicle
entry point.

## Reproduce

```text
python -m studies.attitude_learning.sequential_campaign.advanced_trials --workers 5
python -m studies.attitude_learning.sequential_campaign.advanced_summary
python -m pytest studies/attitude_learning/sequential_campaign tests/test_adaptive_setup_mpc.py -q
```
