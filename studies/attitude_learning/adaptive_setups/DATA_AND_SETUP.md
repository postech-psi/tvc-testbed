# Which experiment could actually benefit from adaptation or learning?

2026-11-07. Offline design audit only. Production code, gains, actuator limits and
hardware are unchanged. This audit uses the already declared first-push training
windows, not the nine heldout response labels. All flights were previously seen,
so this is retrospective evidence, not a new blind experiment.

The most defensible next question is **whether a repeatable small maneuver has a
repeatable residual that a previous-trial learner can reduce beyond nominal
model feedforward and PID/ESO feedback**. The current random hand-push records do
not establish a state-dependent nonlinear disturbance that needs a neural
representation. Unknown constant trim is already a favorable case for PID I and
a simple disturbance observer. A stronger neural learner should earn its place
against those comparators, rather than receiving a specially constructed plant.

## What the actual training data contains

The exact rows are U135 58.3508–65.19 s and U139 78.2501–83.25 s after arming.
The first three seconds in each are a pre-first-push prefix. Absence of hand
contact in those prefixes has not been independently established. U139 ends
before the earliest heldout three-second prefix, which starts at 83.5097 s.

| Training segment | Mapped thrust, mean ± SD (N) | Thrust CV | Condition number of [1, T/mean(T)] | Inner command at limit |
|---|---:|---:|---:|---:|
| U135 pre-push, 299 samples | 13.490 ± 0.263 | 1.95% | 102.5 | 21.4% |
| U135 first-push response, 384 | 13.393 ± 0.150 | 1.12% | 178.2 | 0% |
| U139 pre-push, 299 | 12.995 ± 0.191 | 1.47% | 136.3 | 9.7% |
| U139 first-push response, 201 | 12.966 ± 0.128 | 0.98% | 203.3 | 0% |

The combined range is 12.567–14.339 N, or 1.092–1.246 times the historical model
weight, at 10.086–10.385 V. Thrust is a mapped command, not a force measurement;
ring angle columns are commanded calibrated angles, not actuator feedback.
The conditioning statistic deliberately keeps T close to one: centering and
scaling every feature to unit variance would hide the weak physical excitation.
It is an identifiability warning, not a formal estimate-uncertainty bound.

Within a short segment, a constant residual and a thrust-proportional CG residual
are almost collinear. Combining the two runs adds variation but also changes
unobserved mechanical/contact conditions. It does not resolve the confounding.
Command correlation with body motion is closed-loop evidence, not an unbiased
actuator calibration. Prefix limit occupancy also shows why larger static trim
can consume useful recovery authority.

Reproduce the read-only audit with
`python -m studies.attitude_learning.adaptive_setups.data_evidence`.
It refuses to overwrite existing evidence. Results and source hashes are in
`out/attitude_learning/adaptive_setups/data_evidence.json`.

## Which unknowns are observable without adding sensors?

| Candidate unknown | What existing signals can support | What they cannot establish | Suitable comparator |
|---|---|---|---|
| CG/thrust-line offset | A slowly varying aggregate residual moment; its dependence on thrust if thrust is sufficiently varied | A unique physical CG versus servo zero, bias force or thrust error in a nearly constant-thrust run | PID I; constant DOB; two coefficients for constant plus thrust-dependent residual |
| Gimbal effectiveness/cross coupling | Local body angular response to known past command under repeated excitation | Unique separation of servo angle gain, thrust, lever arm and inertia; actual ring angle during flight | Fixed calibrated map; small linear physical adaptive map |
| Voltage-dependent thrust | Scheduling with measured voltage and the existing bench map; aggregate gain drift | A validated voltage slope at every PWM or for replacement motor units | Give the known schedule to every method, including PID; adapt only unexplained residual |
| Servo friction/hysteresis/load dynamics | Repeatable input-history-dependent body response, if motion and load can be repeated without contact | Friction or backlash as a unique cause; exact servo state without feedback | Fixed actuator model; direction/history features; small hysteresis model before a neural model |
| Random hand force/torque | Its effect after body motion is sensed; robustness/recovery | Its future onset or exact force from commands alone | PID/ESO and disturbance rejection; not a justified neural-prediction target |

Uniform gravity produces no net moment about the complete vehicle's CG. For an
offset CG relative to the thrust line, the relevant changed thrust moment is
`Δτ = −Δr × F_thrust`; it scales with thrust and body/thrust geometry. Treating
the entire flying vehicle's offset mass as an independent `m g r` external torque
would misdescribe this mechanism. A restrained bench has different support
reactions and must be modeled separately.

## Bench information to exploit, and its limits

The runtime model in `vehicle.yaml` already contains measured historical static
servo maps, asymmetric limits, delay and second-order servo dynamics. Its inner
and outer hysteresis maxima are 0.43° and 0.65°. At a *hypothetical* 13 N and
97 mm lever these angle differences correspond to about 0.00946 and 0.01431 N·m.
This calculation illustrates scale; it is not an in-flight friction measurement.
The 12.3/10.3 Hz resonance and damping 0.13/0.40 came from props-off hanging
sweeps. Loaded flying response is not thereby identified.

Independent archived August maps also exist in sibling `tvc-data/gimbal/runs`.
The archive recommends passing inner session `2026-08-13_042629` and outer
`2026-08-13_055016`; their hysteresis maxima are 0.735°/0.572°. These were a
different setup and do not agree exactly with the model's selected values.
The inner archive's +15.81° endpoint is **not** evidence that the current vehicle
can use that endpoint. Current limits stay as calibrated in `vehicle.yaml`.
The archive index explicitly says its only combined two-axis grid failed QC;
an image named “grid” must not be taken as an independently validated coupled
map. Exact selected summaries and hashes are in `bench_evidence.json`.

The archived motor voltage fit gives 1.89836 N/V **only at both motors 1850 µs**.
Its loaded reference is PWM-dependent, so applying a universal 12 V correction
would double-count some voltage effects. Applying the slope at other PWM or to
the replacement same-model motors remains an extrapolation. The old 4200 mAh
pack discharge fit is not the current 2200 mAh pack's characterization. Known
voltage information must be shared with fixed-model comparators; withholding it
from PID would create an artificial learning advantage.

## Candidate setups, ordered by how directly they answer the research question

**1. Repeat a small attitude maneuver, with no hand contact during the scored
interval.** Use one smooth maneuver and the same initial settled condition for
several trials. A candidate simulation maneuver is a 6–10 s sequence with
0.5–2° tilt references and 0.2–0.7 Hz content; these are proposed design choices,
not validated flight commands. Use both single-axis and a separate combined-axis
case. Constant-thrust repetitions identify whether command delay, coupling or
history creates repeatable error. A heldout timing/amplitude variation tests
transfer; changing voltage or adding nonrepeatable disturbance tests fragility.
Zero-mean attitude does not guarantee zero displacement, so retain full
translation/height behavior in the simulation and existing flight procedure.

The learner should update a low-dimensional smooth reference correction only
after each complete prior trial. A strong fixed comparator gets a correction
computed from the same nominal plant and the same basis/bounds. Both PID and ESO
can receive this nominal feedforward. Score against the original desired motion,
not the corrected reference passed to the inner controller. Freeze learned
coefficients before final trials with unseen noise and disturbances.

The implementation in `ilc.py` has eight coefficients: two enveloped sine/cosine
harmonics per lateral axis. Columns have zero time mean and zero endpoint value
and slope. The update solves the lifted quadratic objective
`||e − S Δw||² + λ||w+Δw||² + β||Δw||²`, then relaxes and radially projects the
result to a 2° per-axis sampled reference-offset bound. `λ` and `β` are absolute
weights; the caller uses `mean(diag(SᵀS))` to normalize dimensionless settings.
The matrix S is the fixed nominal closed-loop sensitivity, never reidentified
from the current/final trial. This is a compact norm-optimal ILC implementation,
not Schoellig's complete Kalman disturbance estimator or constrained optimizer.
The cited work motivates learning repeatable feedforward errors from previous
executions; it does not establish performance on this TVC vehicle.
[Schoellig, Mueller and D'Andrea, Autonomous Robots 2012](https://doi.org/10.1007/s10514-012-9283-2).

**2. Change a small known payload/CG between repeated runs.** This tests adaptation
to an unknown parameter, and it can be done with existing mass/mounting material
if a repeatable mounting position is available. It does not require a new flight
sensor. The following is a calculation for an assumed 50 mm radial offset at the
old CG height, not a verified mounting plan:

| Added mass | CG shift | Thrust moment at 13 N | Approximate trim-angle change |
|---|---:|---:|---:|
| 10 g | 0.423 mm | 0.00549 N·m | 0.250° |
| 20 g | 0.838 mm | 0.01089 N·m | 0.495° |
| 30 g | 1.247 mm | 0.01621 N·m | 0.736° |

The payload mass and position must be measured; no available battery mass or
mounting radius is assumed to have been measured. Give all controllers the same
known total mass/inertia update. Keep only the predeclared offset or residual
effect unknown. Include both offset signs and a zero-offset case. A constant
offset at constant thrust probably favors ordinary I/DOB; this is a meaningful
negative control, not a disappointing benchmark. For additional excitation,
compare modest declared thrust levels only in simulation first, respecting the
existing cap. Do not jump to the previously assumed wider 9.7–10.8 V domain and
label it measured training coverage.

**3. Test history-dependent actuator behavior before choosing a neural model.**
Repeat reversals at different amplitudes/speeds and repeat the same command from
both approach directions. Existing archived bench sweeps motivate this question;
they do not determine the current flying law. Compare fixed second-order dynamics,
a direction-dependent offset or low-order hysteresis model, and a learned history
feature model with equal causal information. New hardware is not necessary to
test aggregate body-response repeatability, but physically naming the learned
effect as “servo friction” would need further evidence. Never use simulator true
ring angle/velocity in the learner when the vehicle lacks those measurements.

**4. Voltage/load transfer is a useful secondary axis.** Repeat the same motion at
different measured battery voltages while preserving known scheduling. Hold out
whole voltage/load combinations. The 0.30 V range in the two training windows is
not enough to claim a broad battery-dependent nonlinear residual has been learned.
Do not infer that larger voltage excitation by itself makes neural adaptation
necessary: a scalar gain or a physical feature could remain sufficient.

## How to avoid selecting a learner-friendly simulator

- Use the current mapped plant and independently measured historical uncertainty
  as separate evidence levels. Label newly introduced gain/delay/load ranges as
  assumptions; do not describe them as measured present hardware.
- Do not synthesize the unknown residual with the same neural/physical feature
  basis and then claim learning superiority. Include constant bias, zero bias,
  mild model mismatch and nonrepeatable-noise cases where simpler methods should
  remain competitive.
- Share known motor voltage, nominal mass/inertia, servo maps, input limits and
  allowed command histories with all methods. Give fixed nominal feedforward the
  same eight-coefficient basis and amplitude bound as ILC.
- Split complete trials/configurations, not adjacent samples. Tune only on
  development trials; freeze the basis, objective, normalization and selection
  rule before final runs. A learner trained on prior repetitions is allowed to
  know their errors, never the current/future final error.
- Preserve unsuccessful cases, tracking error, rate/command effort, saturation,
  onset jumps, drift/height context and stopped trajectories. Improved attitude
  error with much larger lateral motion is not automatically a better flight.
- Treat Neural-Fly's learned state-dependent representation and composite online
  coefficients as a hypothesis to test after repeatability/excitation is shown.
  Its wind-conditioned aerodynamic problem is different from nearly stationary
  trim and unpredictable hand contact. [Neural-Fly, Science Robotics 2022](https://arxiv.org/html/2205.06908v2).

The present evidence therefore supports an ILC/repeatability study and a physical
parameter-adaptation study first. It supports investigating history-dependent
learning, but does not yet justify claiming that the actual craft has a residual
which a neural representation exploits better than constant/linear estimation.
