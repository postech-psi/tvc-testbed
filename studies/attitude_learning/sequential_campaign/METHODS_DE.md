# Sequential campaign stages D and E

2026-11-14. These are research-only experiments invoked after stages A–C. The
code can be imported and checked before that point; no D/E campaign result is
claimed until the corresponding stage receipts exist. The shared campaign engine
owns the six-degree-of-freedom plant, source freeze, gains/authority selected in
A, causal initialization, sensor boundary, domain penalties and controller timing.

## D: completed-trial learning of a repeated horizontal motion

The task is a2m forward-and-return reference at1.2m height:2s initial dwell,
8s minimum-jerk outward leg,8s return,2s final dwell. The same original position
reference remains the scoring goal for every controller. The nominal p/v/a
reference satisfies zero velocity and acceleration at both endpoints and at the
turnaround. This replaces the earlier attitude-only ILC assay that permitted
large unregulated translation and height changes.

Three methods share the selected A PID and the same physical authority:

1. PID reference tracking.
2. PID plus the reference's nominal acceleration feedforward.
3. The identical feedback/feedforward plus an eight-coefficient learned
   acceleration signal, four basis functions per horizontal axis.

Each acceleration basis is a normalized second derivative of a compact
displacement bump `s³(1−s)³ sin(kπs)`, k=1…4. It is zero during the two dwells.
Its integral and first time moment are zero, so it does not add a constant trim,
net velocity or net displacement demand alongside the existing PID integral.
The correction is feedforward; it does not move the performance target.

The local lifted sensitivity maps eight acceleration coefficients to the full
sampled XY output. It is computed on one declared nominal simulation by central
finite differences, ±0.02m/s² per coefficient: one zero and16 perturbed rollouts.
It receives no final-condition parameter values. A0.05s grid reduces the output
dimension while preserving the full20s trial. This local response model is a
design assumption, not a nonlinear response or actuator-constraint guarantee.

The norm-optimal convex QP minimizes

`||e − S(w_next−w)||² + λ||w_next||² + β||w_next−w||²`,

with λ=0.01×trace(SᵀS)/8, β=0.3×trace(SᵀS)/8. The applied update uses a fixed
0.35 relaxation. Hard inequalities bound the sampled acceleration correction
to±0.15m/s² per horizontal axis. This is neither a true servo-angle bound nor a
robust-stability theorem. No hyperparameter is selected on query performance.

For each of the three already-declared model hypotheses, four chronologically
completed support trials update the learner. The coefficients then freeze.
Queries use the same condition,0.30V lower battery, and20ms additional servo
delay; each query compares all three methods. Incomplete support cannot provide
a fabricated full-horizon error: learning stops and its incomplete status is
published. A failed nominal sensitivity trial stops the identification stage
instead of inventing a learning model. Planned total is56 rollouts
(17 model +12 support +27 query). The physical hypotheses and changed query
conditions are synthetic sensitivity cases, not independently measured flights.

This study asks whether previous completed movement errors are useful beyond
the same nominal feedforward. It does not give ILC the timing/direction of a new
unannounced hand push. It does not implement DeePC, GP-MPC or a new meta-learning
network; those remain separate research directions.

## E: optimized guidance tracked by the coupled vehicle

The separate original-equation Linsen and Spannagl guidance NLPs are reused:
Linsen's energy/free-final-time CGL transcription and Spannagl's thrust/rate/
speed-slack free-time transcription. A hand-built minimum-jerk reference is the
third planner. Cases are2m horizontal transfer at1.2m height and descent from
2m to0.2m with0.5m lateral displacement. Every controller receives the same
selected A gains and authority, and the same selected feedback variants.

The optimized nodal p/v/a references are quintic-Hermite interpolated, preserving
their p/v/a consistency rather than independently interpolating three signals.
To compare tracking with a common movement budget, each optimizer's trajectory
is stretched to8s, or its own duration if longer. Velocities scale by1/time-scale
and accelerations by1/time-scale². The smooth baseline uses the same8s budget.
All plans include2s initial/final dwells. This time normalization is an explicit
tracking experiment adaptation; it does not preserve the optimizer's original
free-time objective value or establish continuous-time constraint satisfaction.

Each interpolated plan is checked on a0.01s reference grid for speed, acceleration,
nominal thrust norm and inertial force tilt. These are point-mass diagnostics.
The actual evaluation subsequently runs the shared nonlinear rigid body,
actuator dynamics, ring reaction and controller. Record original-goal terminal
position error in addition to tracking error against each planned path. Failed
guidance solves, path violations and physical-domain exits remain visible.

The descent ends at0.2m without a touchdown/contact model. No successful landing
or flight-performance claim follows. No SCvx, SDP or new conic guidance solver is
silently substituted for these NLP implementations. Detailed original-paper
fidelity limits remain in the earlier Linsen/Spannagl fidelity records.
