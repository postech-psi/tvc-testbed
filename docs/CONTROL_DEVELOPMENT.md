# Controller development: evidence, filters and trim

## 2026-12-09 bandwidth replay on actual flight inputs

The [test-centred bandwidth report](vehicle/eso_bandwidth_replay_20261209.md) replays
15 recent Pi runs / 27 powered-attempt ARM prefixes, scores 18 ARM records and 52 of
72 input-defined tests, and provides five PNG/SVG figures. It preserves recorded states,
issued commands and each archived actuator model. Conditional future rate-increment
error uses recorded future nominal forcing only in the scoring label; this is neither
independent disturbance truth nor a changed-bandwidth closed-loop flight.

At 0.25 s, vertical 0.3→0.75 Hz improves whole-active-record error by a paired median
15.07%, but worsens first-3-s height-input error by 5.25% and LAND by 5.51%.
Horizontal 1→2 Hz improves path-test error by 6.04% while worsening height-input error
by 3.85%. Axial angular 0.5→1 Hz improves all three test types descriptively. Multiple
tests are combined within ARM before comparing records; PI traces are hypothetical
observer inputs, not flown ESO. Keep production bandwidths unchanged and qualify the
force conversion at existing settings first. The replay supports an axial 1 Hz and
horizontal 2 Hz comparison, not a blanket observer-speed increase. State arrivals
remain about 100 Hz; the data cannot establish a new 200 Hz state/control pipeline.

## 2026-12-09 local force-consistent ESO correction

The team requested the implementation after the recovered-flight analysis. Horizontal
ESO is retained. This is a local source change, not an installed or flight-qualified fix.
The configured PI/LQR gains, observer bandwidths, motor caps and servo calibration are
unchanged. `eso_horizontal_enabled` now independently withholds XY correction while
retaining the angular and vertical observers.

### The implemented nominal-map conversion

`control/translation.py` translates the physical-model residual into the outer loop's
declared lean/vertical-force input. It does not subtract instantaneous ring motion from
the target or independently invert the four actuators into six desired accelerations.
With upward world z, `b = R(q)e_z`, and modeled delayed/lagged gimbal force `F_b`:

```text
f_i       = R(q) F_b / m0
a_phys_0  = f_i - g e_z + R(q) learned_bias_body
a_outer_0 = [f_i.z * b.x/b.z, f_i.z * b.y/b.z, f_i.z - g]
d_outer   = d_physical + Q_ESO(a_phys_0 - a_outer_0)
```

`Q_ESO` is implemented by a zero-measurement `RateESO` driven by the difference of
nominal accelerations, with the same bandwidth, sample dt, initialization and validity
as the physical observer. Superposition agrees with an observer using `a_outer_0`
directly when the physical residual is not clipped; an uneven-step, changing-heading
test checks this identity. The map term includes known geometry and learned bias, so
`d_outer` is a compensation-coordinate quantity, not an independently identified wind
or physical fault. The original physical residual remains separately logged and bounded.

The existing altitude loop first forms its bounded thrust request, including vertical
`d_outer.z`. Its projected vertical specific force `f_z_cmd` defines the common force
interface. The baseline lean produces `F_ref = m0*f_z_cmd*b_ref/b_ref.z`; horizontal
correction subtracts `m0*d_outer.xy` before conversion back to a pitch/yaw target.
Zero correction returns the baseline lean exactly. Vertical thrust retains priority
through the current gimballed-force projection and motor limits; the inner attitude
loop and allocator remain dynamic. This is an explicit matched conversion to the outer
nominal input, rather than a static inversion of the non-minimum-phase lateral plant.

The conversion includes actual requested vertical force and heading. The horizontal
correction ramps with existing `transfer_s` after its qualifying gate. A final norm/slew
boundary includes the correction, and the applied force is pulled back into the GPS
integrator's coordinates to reject outward I increments while retaining unwind. The
baseline outer request envelope remains; `FlightController` retains the final applied
target for navigation pause, OFF and manual takeover. Model-bias learning subtracts a
component from the physical ESO and adds it to the nominal-map state in all affected
world axes, conserving total correction through learning and heading changes.

The conservation claim above concerns this slow horizontal body-bias model and its
remaining physical ESO residual. Existing fixed/adaptive six-output residual modes
retain their separate secondary allocator/washout; construction/interface tests cover
them, but this coupled performance matrix does not qualify those augmentation modes.

The current configuration already uses `level_thrust: false`. A nonzero CG-derived
static lean together with enabled six-channel horizontal force compensation is rejected
at construction to avoid duplicate trim conventions. This does not remove nominal CG
moment compensation in allocation, and unmodeled CG/mass/inertia remain valid residual
sources. It does not identify their values or restore lost actuator authority.

CSV now records physical residual, map term, total compensation, horizontal authority,
raw/applied targets and the equivalent supported outer target. ROS message schemas are
unchanged. `RateESO` also owns a copy of its initial measurement so a caller reusing a
NumPy buffer cannot change observer history retroactively.

### Verification and limits

Regression checks cover nonzero modeled ring equilibrium, a wrong ring model with true
level hover, matched-kernel identity during motion, bias conservation, heading changes,
final bounds/slew, anti-windup/unwind, manual takeover, XY-only ablation, invalid-source
recovery and CSV field alignment without importing ROS. The focused suite has 318
passes and 37 subtest passes; four cases requiring real ROS are skipped. This does
not constitute live ROS verification. The full suite's collection is separately blocked by the
pre-existing missing `voltage_model` import from `tools/analysis/u139_model_review.py`.
The PX4 SITL suite refused to start because domain-28 isolation is not verified here;
that guard was not bypassed. Logs: `out/eso_fix_20261209/`.

The [coupled regression](../out/eso_fix_20261209/configured/coupled_regression.png) uses
the production controller, sampled navigation and existing 6-DOF/actuator models:
5 synthetic conditions × PI, PI+ESO XY off/on and LQR+ESO XY off/on, 25 s each.
All 25 completed with finite state and final target norm at most 8°. The largest body
tilt was about 10.34°; a target limit is not an actual-attitude guarantee. Perfect-state
cases omit GNSS error, contact and battery sag. The same configured horizontal bandwidths
are retained (PI+ESO 1 Hz, LQR+ESO 2 Hz), with learning disabled in both ESO arms to
isolate XY compensation. A separate 0.010 m/s horizontal-velocity-noise sensitivity is
stored under `out/eso_fix_20261209/velocity_noise/`; it is not a GNSS-error model or a
population robustness estimate.

All four paired wind/delay noise cases completed at seed 20261209. With XY off/on,
PI+ESO tail XY RMS was 0.437/0.090 m and LQR+ESO 0.418/0.065 m. Noise is synthetic
white velocity noise at the configured 0.010 m/s reference level; the rest of the state
remains ideal. Slow GNSS errors, reset steps and real sensor correlations remain untested.

At mass +8%, CG +2 mm and inertia +15%, PI+ESO's last-five-second XY RMS was 0.144 m
with XY off and 0.0028 m with XY on. For wind plus 20 ms extra delay it was 0.437/0.093 m.
The height-step case retained a worse PI+ESO XY tail, 0.127/0.176 m, and is not omitted.
These are deterministic synthetic regressions, not measured flight gains or a stability
margin proof. Reserved noisy/loaded conditions, coupled margins, actual ring motion,
on-Pi timing and the existing physical test progression remain open. The Pi was reported
powered off; no deployment, hardware command or new flight was performed.

## 2026-12-09 recovered flights and command continuity

The [recovered-source report](vehicle/flight_reanalysis_20261209.md) supersedes the
earlier missing-ULog/unknown-December-5 status. All 29 relevant recent ARM records
have native logs and 28 have CSV ARM prefixes; 72 height/path/LAND events are inventoried.
All 30 active/restored ULogs parse without corruption/dropouts; 17 of 66 Pi MCAP
originals are unclosed/empty, so complete-message prefixes and native coverage are explicit.

Recorded state input continues while command/debug updates pause for about 0.62/0.38 s.
Native AUX remains fixed in matched core samples, with Offboard maintained. The next
recorded dt is clipped at 50 ms although the source interval is larger. Full-callback/
publish/logging/executor timing needs investigation; existing millisecond compute metrics
do not explain which operation blocked. This was not established as the final crash's
cause. Its continuous recorded odometry also restores the previously unscored ESO
1.0→1.5 m test: first-three-second height RMS 0.290 m, with the command interruption
included. No simulation fills the missing controller trace.

The five November 29 short LQR attempts enter PX4 Hold with low-remaining-time flags;
they cannot be counted as uninterrupted candidate-control trials. December 5 manifests
confirm PI fast_plus and the reduced inner limit. Native December 4 crash data confirms
large velocity, no navigation reset, saturated inner PWM, throttle-related idle followed
by tilt-stop forced DISARM; actual ring motion and final ESO internal terms remain unknown.

These findings add runtime continuity and recording reliability to the force-consistent
ESO/final-target design below. They do not validate the local bias learner, physical
parameter identification, or a guarantee against future crashes. No controller source,
gain, candidate setting or deployment was changed in this recovery/analysis session.

The frequency follow-up observes 8 command intervals over 50 ms across 6 of 27 powered
attempt prefixes, over 2,226.2 s / 222,283 intervals. Only two exceed 200 ms (618/385 ms);
all eight occupy 0.080% of observed ARM time. Missing tails and the last crash are outside
that denominator. Report this runtime issue separately, mark affected comparison windows
and add full timing instrumentation. The records do not justify blaming the gaps for the
final crash or replacing the whole runtime. Retain the force-consistent ESO direction.

## 2026-12-08 team clarification: ESO for model uncertainty

The team clarified the intended role: absorb the control effects of uncertain CG, inertia,
mass and commanded-versus-actual gimbal behavior so the nominal controller performs well
on the real vehicle. Treat this as the primary research question. Identify the angular,
vertical and horizontal extensions separately rather than presenting the entire six-channel
configuration as a single qualified model-uncertainty compensator.

The current angular ESO does implement that general intent: gyro response is compared
with angular acceleration predicted from fixed inertia/geometry and a command-driven
actuator model; the lumped discrepancy changes PI angular-acceleration demand or LQR
equilibrium ring targets. CG/inertia/servo errors and external moments can contribute.
This does **not** identify new CG, inertia, mass or actual ring-angle parameters. The
actuator chain predicts ring motion from commands; no measured ring-position update is
available. The nominal vehicle parameters and LQR design remain fixed.

| Source of uncertainty | Relevant compensation and evidence |
|---|---|
| CG/lever-arm and inertia errors | Angular ESO may compensate their net angular-response effect within observable bandwidth and remaining authority; it does not separately identify each physical cause |
| Mass or thrust-scale error | Vertical acceleration/velocity observation can reveal net force-to-mass mismatch; gyro-only angular ESO cannot independently establish mass |
| Gimbal neutral, lag, backlash or loaded tracking error | Their angular-response residual can be compensated conditionally, but actual ring motion remains unknown. Lost travel/actuator authority cannot be restored by estimating a disturbance |
| Horizontal force/direction discrepancy | Requires an appropriate translational observation and control map. Current horizontal ESO uses EKF velocity and adds a GPS-hold tilt correction; this is a separately assessable extension |

GPS is not intrinsically required by an angular ESO. In the current six-channel implementation,
three translational channels were added to three angular channels. Horizontal observation is
qualified using GNSS-aided navigation/heading validity and uses fused `vehicle_odometry`
velocity, not raw GPS position error. Its output is applied to the GPS position loop's attitude
target. Vertical compensation uses the height loop's velocity/validity. The horizontal source
could in principle be another qualified velocity/acceleration observation; GPS is a present
implementation choice, not the definition of ESO.

An ESO estimates lumped dynamics uncertainty, including input-gain error at the current
operating point. It does not automatically produce a more accurate physical parameter model,
recompute optimal feedback gains, or cancel arbitrary delay/faults. Explicit parameter
identification/adaptation is a separate objective. Original ESO and practical ADRC formulations
make the generalized-disturbance distinction explicit: [Guo & Zhao, 2011](https://doi.org/10.1016/j.sysconle.2011.03.008),
[Herbst, Eqs. 1–5](https://arxiv.org/pdf/1908.04610). The horizontal drift diagnosis below
concerns that extension's model/compensation boundary; it does not invalidate all angular
ESO compensation or establish it as physically qualified. This clarification changes no code,
settings, deployment or flight permission.

### Current design direction: retain horizontal ESO with consistent force control

The team's latest clarification is to **retain horizontal compensation while preserving
the model-uncertainty objective**. The preceding removal proposal is now only an ablation
for diagnosis. No source/configuration channel has been removed or disabled.

The recommended correction is to retain the nominal actuator/thrust/rigid-body prediction
and estimate a translational acceleration residual in a declared world frame. The outer
position and height interfaces should produce compatible desired acceleration/specific-force
requests. With up-positive world z, the common force balance is

```text
a_actual = R(q) F_nominal_body / m0 - g*e_z + d_F
F_desired_world = m0 * (a_reference + g*e_z - d_F_estimate)
```

Here `d_F` has units m/s² and includes mass/thrust/direction uncertainty and external forces.
GPS supplies a trajectory reference and usable motion observation; it is not the physical
quantity to be compensated. Convert this force request to body attitude and thrust using
the **same** modeled gimbal/thrust geometry, rather than appending `-d_F/g` to a body-tilt
target. Angular ESO remains attached to angular acceleration/moment demand. Existing PI/LQR
laws can remain the inner feedback comparators; an independent six-output/six-actuator
inversion must not be assumed for this four-actuator vehicle.

This force equation is a consistency specification, **not a complete control law**. The
body/gimbal inversion must account for the attitude loop, servo/motor dynamics, coupled
force/torque and available limits. Do not invert a right-half-plane zero or treat current
ring angle as an independently commandable force direction. Select the compensation band
from the coupled response and uncertainty margins; a blanket bandwidth increase or a static
gimbal subtraction is not a qualified fix. A force-domain DOB with dynamic attitude/thrust
conversion is a relevant precedent, not a recovered implementation for this vehicle:
[Lee et al., T-ASE 2019](https://doi.org/10.1109/TASE.2019.2935792).

The final requested/applied force and attitude targets must share one constraint and
anti-windup boundary with the outer integrals. Changes in learned model bias, ESO authority
and GPS/ALT/LAND state need continuous transfer. Retain compensation for steady model
errors: merely subtracting a residual mean or moving it into a learned model does not prove
better force balance. With adaptation, predict the learned part in the same nominal map,
let ESO estimate the remainder, and compensate their sum once in each implemented channel.
Do not identify that learned term as mass/CG/inertia without a parameter-identification design.

Four **analytical planar equilibrium** checks used nominal parameters plus an exact supplied
residual, with hidden mass/direction/wind changes used only to construct the equilibrium.
A force-consistent inverse returned the original body angle and thrust to floating-point
precision. With a -4 deg modeled ring and zero actual ring, body-only `-d/g` would request
about -4 deg, while the consistent inverse preserves the true level equilibrium. This checks
the algebra only, not estimator convergence, constrained feasibility, dynamics, timing or flight
improvement. [Inputs and results](../out/eso_consistency_design_20261208/equilibrium_checks.json).

The implementation/validation scope is in the [correction protocol](CONTROLLER_EXPERIMENT.md#horizontal-eso-drift-fix-checks-2026-12-08).
No controller code, setting, gain, deployment or hardware state changed in this design review.

### Horizontal compensation and what the existing adaptive option updates

An earlier discussion proposed excluding horizontal ESO from the primary model-uncertainty comparison.
The latest direction above retains it and uses exclusion only to isolate its contribution.
This is a justified comparison scope given the unresolved horizontal compensation boundary,
not evidence that horizontal dynamics are independent of physical model parameters.
`a_xy = (T/m) [R(q) n(delta_actual)]_xy + F_external_xy/m` depends directly on thrust,
mass, attitude and actual gimbal direction; CG/inertia also affect the attitude dynamics.
Keep the same GPS outer loop when isolating angular/vertical compensation in an ablation;
the latest complete-controller direction retains corrected horizontal compensation.
There is currently no independent horizontal-only compensation switch: `eso_channels: 2`
also removes axial and vertical channels. Implementing an independent exclusion is separate
from this discussion; no controller setting has been changed here.

The implemented `lqr_eso_adaptive` is **adaptive residual correction**, not online physical
parameter identification. `TvcController` selects `adaptive_residual`, whose prediction is
`r_i = (1 + k_i) * r_fixed_i(x,u) + scale_i * b_i`. Six offsets and six gains are updated from
valid completed 0.10 s blocks by regularized bounded least squares. The configured memory
is 2 s. Nominal mass, inertia, CG, servo model and LQR gain are not overwritten or redesigned.
`residual_model.py` also contains a research `adaptive_physics` head; that is not what the
station's named adaptive option instantiates.

ESO already updates its disturbance estimate online. Thus the comparison is not online
versus offline: ESO updates a lumped discrepancy; the implemented adaptive residual updates
prediction coefficients and combines that prediction with the remaining ESO discrepancy.
For a constant operating point and slow bias, both may reach similar total compensation.
Different dynamics/input conditions can distinguish them. In `xdot = b*u + w`, an ESO around
`b0` estimates `(b-b0)*u+w`; a learned constant correction is sufficient at one fixed input,
but a changed input changes that discrepancy. An accurately identified input gain could
predict that change; observation delay, model capacity, excitation, noise and output limits
decide whether adaptation actually helps. Performance equality or adaptive superiority does
not follow merely from either controller name. There is no verified adaptive flight cohort
in the analyzed records for an actual-flight ESO/adaptive equivalence claim.

## 2026-12-08 actual-flight comparison and repeatability limits

The [actual-flight comparison](vehicle/controller_flight_comparison_20261208.md) groups
each post-November-18 flight/attempt by controller, profile and operating regime, with
sixteen reproducible figures. Its primary comparison is now the commanded test: equal
height changes over a fixed first three seconds, individual square legs and fixed-horizon
LAND episodes, with initial states, record gaps and censoring retained. Full operating
statistics are context, not a controller-repeatability experiment. It also separates full ALT-control intervals from windows that
exclude three seconds after ALT entry and height-target changes. PI/PI+ESO rankings
depend on that choice; the earlier pooled spectra below must retain their original
window and normalization rather than being quoted as a universal ESO improvement.

The flown LQR+ESO includes its actuator model and command filter. Lower command
activity in a recorded comparison cannot be attributed to the LQR law alone, and
the same-path pair does not show better XY tracking. Existing flights vary input,
pack, conditions and duration. Steps within one flight are not independent repeats.

Horizontal ESO residuals combine real external acceleration with thrust-model,
mounting and estimation error. Hover at zero acceleration can require tilted thrust
in wind. One observed heading change does not independently identify all those terms.
Slow body-fixed bias adaptation changes how steady disturbances are allocated between
ESO feedforward and the GPS integral; its existing replay/simulation result is not a
verified flight improvement. A prospective horizontal-feedforward ablation should keep
the attitude and vertical ESO channels fixed; `eso_channels: 2` changes both and does
not isolate the horizontal contribution. Methods, measurements and presentation claims
are owned by the linked report.

The pre-correction source reviewed on December 8 added horizontal ESO feedforward after the GPS target's norm/slew limits
and anti-windup. A local one-step check passed an 8 degree GPS target and an allowed ESO
residual to a 16.1768 degree attitude target. This verifies a software boundary defect,
not a flown limit violation: the December 4 LAND traces primarily show opposing terms
cancelling correction. The slow-bias learner does not close that integration gap. Integrate
the final target and anti-windup, define a single steady-bias budget and verify continuous
learning/mode transitions before claiming a drift fix. The [proposed correction checks](CONTROLLER_EXPERIMENT.md#horizontal-eso-drift-fix-checks-2026-12-08)
preserve angular/vertical ESO in the horizontal-channel ablation. No flight-control code,
settings, deployment or physical test was changed by this analysis.

The subsequent assumption audit identifies an earlier boundary to resolve: translational
ESO predicts `R(q)*F_model(gimbal,thrust)/m - g*e_z`, but `-d_xy/g` is added to a body-tilt
target without the corresponding nominal gimbal-force inversion (`level_thrust` and CG
feedforward are disabled in the flown snapshot). Thus a correct force-model residual is
not automatically the residual for the outer loop's body-tilt input. A one-axis equilibrium
derivation shows a remaining `g*delta_model` term even with perfect estimation/tracking.
Model-error estimation itself is a normal ESO function; interpreting it as pure wind, or
inferring physical ring trim from a steady hover, is not justified. TVC also has direct
force/torque coupling and a non-minimum-phase lateral response in the simplified rigid
hover model. Its nominal-model zero near 0.9 Hz is not a measured flight frequency and
does not identify the recorded oscillation. Define consistent virtual inputs/residuals and
review the coupled dynamics before choosing compensation bandwidth or treating a final
target clamp as a complete fix. Derivation, source links and limits are in the owner report.

## 2026-12-02 delay and resonance recheck

The November 29 flight logs show a 1.66 Hz peak in both body rate and gimbal-command rate. Across
steady ALT+GPS HOLD segments the combined inner/outer command-rate RMS in 0.5–3 Hz was
10.23°/s with `fast_plus` PI, 16.80°/s with `sim_tuned` PI, 7.81°/s with PI+ESO and 2.50°/s
with full LQR+ESO. Conditions varied between flights. Those signals describe commanded gimbal
movement and estimated vehicle state. The separate 12–14 Hz motion-associated vibration still
needs direct loaded ring-angle measurements.

On the saved model, full LQR with command low-pass 1.25 Hz and ring-command effort weight 6.4
gave a worst 12 Hz command response of 0.04498 rad per rad/s across both rings and the 30–60 ms
delay-design sweep. The November 29 settings reached 0.06046. The selected LQR recovered in
16 of 32 matched disturbance cases, compared with 18 for the November 29 LQR. The new
`pi_eso_delay` profile (angle P 2.5, rate P 9.0, rate I 4.8) doubled PI+ESO recoveries
from 6 to 12 in those cases. `fast_plus` had the best recovery count among the plain PI
profiles tested. See the [offline report](../out/controller_recheck_20261202/RESULTS.md).

Full LQR covers both tilt axes, height/climb in ALT HOLD and thrust-axis rate. GPS HOLD supplies
the horizontal tilt target. Both `pi_eso` and `lqr_eso` estimate three angular and three
translational disturbance channels. Translational compensation is used when the matching hold
loop and its measurements are available. These changes were evaluated offline with the shared
0.90 motor cap used for the archived comparison. See the [bring-up log](bringup_log.md#start-here-next-session)
for deployment status.

## 2026-11-29 simulation-selected candidates

The station now offers `pi`, `pi_eso`, `lqr_eso` and `lqr_eso_adaptive`, with gain profile
`fast_plus` (flown reference) or `sim_tuned`. Values and case tables are in the
[result record](../out/controller_tuning_20261129_full/RESULTS.md); it supersedes the earlier
morning selection.

- `sim_tuned` PI is 3.0/9/7.2 with the 5 Hz filter. Its rate P matches `fast_plus`, so the 12 Hz
  ring response is unchanged.
- `lqr_eso` is the full-state LQR with the six-channel ESO. The full scope adds height and
  climb rate through thrust, and axial rate through motor torque, each with motor lag and
  transport delay in the design (`control/full_lqr.py`). Horizontal position stays in
  PositionHold. Full and gimbal LQR tied in the frozen evaluation. Full was taken by the
  pre-set loss rule.
- The six-channel ESO adds an axial angular channel and three inertial translational channels
  to the two lateral ones. Corrections apply only where their loop is active: vertical thrust
  feedforward in height hold, horizontal tilt feedforward under GPS hold. It beat the
  two-channel ESO for both PI and LQR.
- Horizontal thrust-direction trim (2026-12-04). The translational model takes the thrust
  direction from the *commanded* ring angles and the measured attitude. In the 12-03 and 12-04 hovers
  the horizontal estimate was a steady, body-fixed (+0.2, −0.5) and (+0.6, −0.4) m/s². It stayed fixed
  in body axes when the heading turned 28°. The December 4 interpretation attributed this to a ring or IMU
  trim error of 2–4°; later review could not uniquely identify that cause. Fed forward, it tilted the vehicle by 4–8°, and GPS HOLD drifted
  6–10 m in LAND. The controller now learns that offset in body axes (`eso_horizontal_trim_tau_s` 5 s)
  in height hold below 0.5 m/s, outside LAND, with valid navigation. It adds the offset to the thrust
  model and withholds the horizontal feedforward until 3 s of such hover have been learned in the run.
  The learned value is kept across arm cycles within a run. That unflown revision could transfer steady compensation to
  GPS HOLD's integral; the December 9 correction above conserves the total instead. Historical evidence: open-loop replay of the logged
  estimates (hover feedforward median 4.4° → 0.4° on 12-04, 2.8° → 0.6° on 12-03). Closed-loop rehearsal
  with an unknown ring offset of +3.5°/−1.0° (`FlightConfig.gimbal_offset_deg`): GPS error p95 4.0 → 2.0 m,
  median 0.28 → 0.10 m. With no offset it is unchanged (1.18/1.23 m p95). Not flown.
- The adaptive residual added nothing on top of `lqr_eso` (11 vs 12 of 32 recovered). It remains
  the residual option.

**Method.** Every candidate passes a measured-resonance guard. Its 12 Hz rate-to-ring response
must stay within about 1.15 times `fast_plus`, and its 30 Hz thrust-axis response within
1.15 times the flown roll loop. The simulation plant does not contain the 12.7 Hz ring shake of
2026-10-06. Without the guard the earlier LQR choices had 7-8 times `fast_plus`'s 12 Hz
response. The gimbal LQR therefore has a ring-command low-pass inside its design model.
Under the guard it relies on more tilt weight for low-frequency stiffness.

Development cases cover lateral, vertical, axial and combined disturbances, sensor errors,
measured horizontal-velocity noise and added servo delay. A frozen 32-case evaluation decided
between families. The first evaluation exposed that the development set held too little added
delay. The PI chosen on it (angle P 4.0) limit-cycled with +20 ms. PI was re-selected with three
new delay cases, so its evaluation is less independent.

These are laptop simulation results. The [bring-up log](bringup_log.md#current-state) owns
deployment and every hardware check.

## 2026-11-28 curved position paths and thrust defaults

The team requested circle and figure-eight position tests. Their geometry,
size definitions and timing are in the [software reference](GUIDE.md#horizontal-position-tests).
Both paths use analytic curves with bounded vector speed and acceleration.

The team also requested removal of the 0.90-weight integration gate and the
1.25-weight thrust ceiling. Current defaults use `integrate_fraction: 0.0`
and `cap_fraction: null`. Active attitude control permits integration at
controlled thrust, including for GPS bias learning and pilot lean. The
sequence's upper thrust is the calibrated `VehicleParams.T_max`, including
for manual throttle, height hold, LAND and fraction-mode checks. Explicit
older values remain loadable for replaying archived settings.

With the current mass and thrust map, weight is 11.510073 N and T_max is
17.79 N, about 1.546 times weight. The existing stick-knee map therefore puts
weight thrust at approximately 0.412 stick and the physical-map maximum at
full stick. This is a command-map calculation. Actual hover throttle depends
on delivered thrust. See the [bring-up log](bringup_log.md#current-state) for
deployment and verification.

## 2026-11-23 operator-requested descent

The team selected a constant low descent rate with visual contact confirmation
and operator disarm. The runtime LAND overlay requests a vertical velocity
directly from the existing altitude controller. Its default is 0.10 m/s from
the first step. It uses the existing thrust projection, motor allocation,
anti-windup and 12 N/s configured slew. Ground-zero acquisition and estimated
touchdown height have no role in that velocity target.

LAND cancels finite horizontal motion while preserving its last GPS target,
transfers vertical control from ALT HOLD and retains the attitude loop.
Duplicate LAND is idempotent. Manual release and throttle override start from
the achieved thrust. The operator confirms contact and disarms through the
existing stop path. Stale/invalid vertical estimates and vertical reset release
the overlay to manual. The operational interface and defaults belong to
[GUIDE](GUIDE.md#operator-requested-landing), and the physical test procedure to
[FLIGHT_TEST](FLIGHT_TEST.md).

Implementation screening includes independent ground-zero values, descent
error in both directions, indefinite zero-speed input without auto-disarm,
repeated accepted/refused ROS requests, stale-data release, browser/HTTP/stream
ordering and explicit STOP. Whole-model evidence and validation outputs are
in `out/landing_20261123/`. The new descent mode runs when the operator
requests LAND. Existing kill, tip and link-loss stops retain their policy.

## 2026-11-18 model assessment from flight and bench data

The October hover and support tests identify failure modes under earlier geometry and support conditions. The November 6 U139 ULog and Pi trace identify the outdoor hold, initial braking and command-limit events. The November 15 Pi CSVs and bags give a second hardware/configuration block. Compare each flight against its archived settings. The November 15 position test ended when a duplicate START caused the controller to exit, after 2.32 s of path motion with zero saturation flags. It supplies no completed path score. [October return analysis](vehicle/r6b_r9_validation_20261103.md), [U139 flight](vehicle/u139_hold_review_20261106.md), [November 15 incident](bringup_log.md#2026-11-15-duplicate-position-test-start-and-controller-exit)

Recomputed November 15 values use armed Offboard controller CSV rows with XY and altitude hold active and path testing idle. GNSS accuracy is the median of the corresponding recorded Pi autopilot-status samples. The early height RMS uses the last portion of the hold, starting 10 s after engagement. The three hold segments had consistent navigation reset counters and valid GPS, local position and heading in the observed status messages. These are estimated-state measurements.

| Arm | Simultaneous holds (s) | XY RMS (m) | Median reported GNSS horizontal accuracy (m) | Height tracking in the estimate | Median inner command (°) |
|---|---:|---:|---:|---|---:|
| 16:43 | 84.18 | 0.178 | 0.267 | 0.009 m RMS after 10 s | −4.16 |
| 16:46 | 35.65 | 0.238 | 0.338 | 0.009 m RMS after 10 s | −3.99 |
| 17:16 | 37.71 | 0.161 | 0.379 | Applied targets 0.70 → 1.00 → 1.20 → 1.50 → 0.70 m. Last-second medians were within 0.02 m of each target | −4.36 |

[16:43 and 16:46 Pi recorder](../logs/pi/20261115_071318_station_pi_fast_plus_20261115_163652/controller.csv), [17:16 Pi recorder](../logs/pi/20261115_075712_station_pi_fast_plus_20261115_171223/controller.csv)

- **Effective thrust near hover.** The existing cubic map includes coaxial thrust and reaction-torque coupling. Its input is the two PWM commands. In seven fixed 1850/1850 µs tests, matching load-cell samples to loaded voltage after the first 5 s reproduced 1.898 N/V over 8.929–11.222 V, with 0.513 N pooled RMSE and 0.441–0.593 N leave-one-run-out RMSE. Across the first six narrow-voltage runs the individual slopes were 0.36–0.76 N/V with weak within-run correlation. The broadest run yielded 1.84 N/V. The local uncertainty matters because the field hold commands centered around 1735–1782 µs on November 15. In U139 the reconstructed loaded-voltage model predicts about 12.87 N from the 14.39 N command plateau at 10.25 V. This is bench-based reconstruction. Verify the slope and axial torque response around the actual PWM pairs and rebase each point on the measured voltage behind its PWM map. Independently measure propulsion response time. The 50 Hz motor bench steps leave delay and lag weakly identified. [Raw fixed-PWM runs](../../tvc-data/motor/raw/2026-07-31/A1850_B1850_TESTS), [voltage review](vehicle/u139_model_review_20261107.md), [motor dynamics identification](../../tvc-data/motor/out/dynamics_identifiability.md)
- **Loaded gimbal dynamics and hover equilibrium.** The model includes second-order ring dynamics, reaction inertia and command limits. The August fixture steps report roughly 10 ms to detected motion and 30 ms of effective fitted delay on both rings, plus 32/42 ms rise times for inner/outer. The model's fractional 43 ms includes transport assumptions. Propellers-off body sweeps are evidence for reaction and structural dynamics. Loaded ring angle, lag and reversal hysteresis still need measurement with the current assembly. November's repeated inner command near −4° is evidence of a nonzero equilibrium request. Old CG and inertia entries are reference values from before assembly changes. Measure the present mass properties, ring neutral and thrust line before estimating a load-dependent effectiveness matrix. A gyro fit alone confounds thrust, lever arm, inertia, ring motion and external load. [Gimbal bench](../../tvc-data/gimbal/runs/_sessions/), [body sweeps](vehicle/gimbal_shake.md), [reference parameters](../src/tvc_control/tvc_control/physics/settings/vehicle.yaml)
- **Position and clearance.** U139's 60–80 s estimated XY RMS was 0.075 m. The ULog reports a regular 3D GPS fix, with GNSS horizontal accuracy 0.286–0.333 m across the armed flight. U139 used a barometer height reference. Earlier fixed-floor tests show 0.22–0.34 m of apparent height change under thrust with a 10 s zero. The November 15 height steps establish that the controller followed the estimate. Validate true clearance separately. After RTK installation, compare surveyed stationary or independently tracked positions and the logged estimate on the same quiet hold, 2 m path and measured wind input. Log fixed/float, correction age, position/velocity fusion, heading, resets and the antenna-to-body offset. Use synchronized optical or range measurements for independent height and account for attitude and the measured floor plane. Measure loaded thrust, ring response and CG on the bench. [U139 ULog](../logs/px4/px4_139_20261106_114808.ulg), [barometer tests](vehicle/barometer_validation_20261106.md), [PX4 v1.17 RTK](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/gps_compass/rtk_gps.md), [height fusion](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/advanced_config/tuning_the_ecl_ekf.md#height)

**Compensation to compare.** Validate voltage-aware feedforward in the model and use a common calibrated allocator and actuator limits across arms. First compare flown PI and PI + ESO for the combined slow angular disturbance estimate, then compare delay-aware LQR + ESO with measured actuator timing. In the four-actuator simulation, PI passed 6/20 cases and LQR + ESO passed 16/20. Adaptive physical compensation passed the same 16 and reduced peak XY by a paired median of 2.28 cm. Lateral compensation alone provided 2.31 cm of that change, while the secondary allocation alone provided 0.13 cm. Test a bounded low-dimensional lateral residual against the same ESO and a fixed residual after validating the actuator model. Use held-out complete runs, known wind inputs and matched voltage blocks. Treat whole-vehicle residual corrections as research candidates until their benefit is resolved in closed-loop flight. [Four-actuator study results](../out/attitude_learning/full_state_20261118/RESULTS.md), [run matrix](CONTROLLER_EXPERIMENT.md)

## 2026-11-15 audit of in-flight command handling

The second POSITION TEST START in the 17:19 flight raised a ROS Jazzy logger exception during refusal. The controller exited and the existing command-loss stop fired. The audit covered the flight controller and PX4 bridge callbacks, operator commands over the Pi telemetry stream, station HTTP/browser commands, and writes from the controller and station recorders. [Incident and verification](bringup_log.md#2026-11-15-duplicate-position-test-start-and-controller-exit)

| Path checked | Runtime behavior after the correction |
|---|---|
| Runtime command results | Separate INFO and WARN call sites support accepted and refused requests in the same executor. A duplicate START reports that the existing test is running. The browser disables START while its fresh controller status shows a running test. STOP TEST stays available |
| ALT HOLD and GPS TEST requests | Invalid or oversized ROS requests are refused before control-state changes. Height validation uses membership in the configured finite presets on the Pi and laptop |
| Actuator commands | The PX4 bridge rejects a wrong axis convention, nonfinite actuator value or malformed stamp. Gazebo likewise rejects incompatible or nonfinite actuator values. Valid commands still proceed. Rejected traffic does not renew the command-loss watchdog |
| PX4 odometry and ROS state | Invalid attitude or body rate is discarded before it can enter the attitude controller. Missing odometry height remains unavailable even when the separate PX4 height status still reports valid. In pilot mode the attitude loop can continue and ALT HOLD releases to transmitter thrust |
| Flight CSV, bench CSV and station recording | A file write or flush error closes the affected recording and emits a diagnostic. Control or station telemetry continues |
| Station STOP | A foreign browser origin cannot trigger motor STOP. The station page and local scripted STOP retain access regardless of telemetry freshness |

The firmware still handles its existing Offboard and transmitter failsafes. The bridge applies its configured 1.0 s command-loss stop when no valid controller command arrives. An OS or storage stall and Pi power loss remain capable of interrupting control. A deployed bench run is needed to measure the actual vehicle timing under its logging load. [Stage 0 checks](FLIGHT_TEST.md#stage-0-propellers-off)

## Selectable lateral controllers

The selectable laws use the same pilot, GPS and altitude target path. The explicit residual variants add a bounded four-actuator correction after the base axial-rate controller. `pi` follows the selected gain profile's existing attitude cascade. `pi_eso` subtracts the two-axis body-rate ESO estimate before the lateral command low-pass and shares the gain profile's acceleration budget between the PI integral and ESO. The offline campaign's PI + ESO comparison used its own bias-transfer and feedforward terms. Record the deployed version when comparing results.

`lqr_eso` designs a fixed gain around hover thrust at startup. The state contains tilt error, body rate, estimated ring angles and rates, and five past two-axis ring commands. The design uses 10 ms samples and a fractional 43 ms delay from the 13 ms transport assumption and the configured 30 ms servo delay. The gain is evaluated on received state samples and the command history uses the elapsed sample times. The 0.5 Hz ESO shifts the equilibrium ring target. `indi` filters the gyro-derived acceleration and modeled actuator inputs with matched 5 Hz filters. It adds an incremental ring command from the acceleration error and current modeled thrust effectiveness. Both issue ring targets within the calibrated end stops and account for the selected angles in axial allocation.

The estimates use past issued commands and the run's motor cap. The servo model uses the configured loaded rate and travel limits. The candidate contribution ramps with estimated thrust and the existing floor/integrator hold. With motors inhibited the controller uses PI, so a props-off run can check the launch and recording paths. The propulsion model uses the static bench map and motor lag. Independent ring and thrust measurements are needed to assess those estimates under load.

`controller.csv` adds `attitude_candidate_authority`, `model_ring_inner_deg`, `model_ring_outer_deg`, `model_thrust_N`, and the two `eso_accel_*_rad_s2` terms. Use those fields with the existing ring-command, gyro, saturation and `compute_s` fields. The step timing in a local or SITL run measures that host. The Pi's timing and a powered run need their own readback. [Selection and launch](GUIDE.md#5-on-the-vehicle)

The [2026-11-14 sequential A–E campaign](../studies/attitude_learning/sequential_campaign/REPORT.md) compares authority and local gains, observers/INDI/adaptation, full predictive alternatives, repeated2m learning and guidance tracking using the calibrated archived plant. A2.5/10/6 research PID and ESO/INDI/linearMPC show modest conditional gains; direct nonlinear alternatives remain model-sensitive. Planned velocity/acceleration feedforward explains most repeated-motion improvement (XY0.563→0.190m); ILC adds4.33% after that stronger baseline. A descent duration matching the existing0.20m/s limit makes smooth and optimized plans similar. Integration errors and same-QP solver corrections are preserved with their original outputs. Real gains, limits and deployment are unchanged; final research tests34pass and70production-file hashes match.

The [Linsen/Spannagl reproduction](../studies/attitude_learning/paper_reproduction/REPORT.md) implements their distinct nonlinear control structures with archived hardware calibration, U135-only development and45 locked U139 branches. Spannagl reduces nominal-model late-origin XY RMS17.1%, but all-model mean XY is not better and height/tilt worsen; Linsen has3/6 primary domain exits. Sixteen post-hoc interventions show latency/actuator sensitivity. These are equation-level ports with explicit unpublished-interface/solver differences, not recovered author flight binaries. Keep PID; production70-file hashes are unchanged,27 research checks pass, and no hardware command or deployment occurred.

The [2026-11-10 expanded research study](../studies/attitude_learning/research_selection/REPORT.md) closes position/height feedback after measured U139 origins and compares six fixed inner controllers. ESO reduces small-event attitude RMS17.96% while worsening XY error by up to13.20% in event/model aggregates; the new soft/scenario MPC formulations improve solver feasibility but worsen aggregate attitude tracking. Many later origins favor MPC, so origin/model uncertainty remains decisive. Exact constrained ILC adds2.775% over matched ESO+FF for repeated pulses and worsens reversed pulses5.026%; the stronger PID+FF wins that separate synthetic assay. Convex experiment design improves two conditional information scores but fails outside its design range. First measure loaded aggregate command-to-body dynamics; ESO is the first conditional physical comparator, while uncertainty-aware predictive control is a paper hypothesis requiring new evidence. The study's recovered frozen source differs from concurrent live operational edits; neither numerical ranking nor29 passing research tests qualify those live edits. No hardware or deployment was performed by this research task.

## 2026-11-10 운용 조건 단순화와 실제 제어 동작 변경

팀은 지상국·Pi에서 중복으로 조작을 막는 조건을 제거하고, 비행 중 조건도 필요한 것만 남기도록 요청했다. 아래는 이번 로컬 소스의 변경이며, 설치·검증 상태는 [현재 상태](bringup_log.md#current-state)가 소유한다. 버튼 허용과 Pi의 명령 수락, 실제 제어 적용을 구분한다. 명령 수락·거절은 `/tvc/operator_result`로 지상국 이벤트와 rosbag에 남는다.

| 실제 비행 동작을 바꾸는 항목 | 이전 | 변경 후 | 유지한 경계 |
|---|---|---|---|
| 수동 저스로틀 | 한 번 비행 추력에 도달한 뒤 스로틀 하단 3초면 DONE 및 자동 disarm | 하단을 유지해도 FLY의 idle 출력에 머물고, 다시 올리면 제어 재개. 종료는 명시적 STOP/kill/disarm 또는 기존 failsafe | 하단이 모터 완전 정지를 뜻하지 않는다. idle_motor=0.08이며, 5 N 미만은 자세 제어 OFF |
| RC 표본 부재 | 수동 sequence가 LAND→settle→DONE을 별도로 시작 | 즉시 모터 명령 0, 짐벌 중립. disarm은 PX4의 기존 RC-link-loss 처리에 맡김. 먼저 RC가 복구되면 수동 추력을 상승 제한으로 재개 | RC 없는 ARM 금지, 기존 PX4 링크 상실 failsafe 유지 |
| ALT HOLD 진입 | 적분 허용 상태와 원시 스틱 추력이 각각 0.9 mg 이상이어야 ON | armed Offboard의 FLY에서 유효한 높이·기준면·RC와 사용 가능한 양의 제어 추력이면 ON | IDLE/SPOOL·저스로틀·5 N 미만에서는 거절. 추력 전환 slew, 출력 상한, OFF/스로틀 override는 유지 |
| GPS HOLD 준비 | 비무장 정지 10초 평균을 준비한 뒤 ON 때 다시 현재 XY 포착 | 현재 항법이 유효하면 즉시 ON 가능, ON 때 현재 XY 포착 | 유한값, 실제 GNSS 융합·heading 정렬, source/receipt freshness, 정확도 한계와 스틱 중립 유지 |
| GPS 자세 추종 우선순위 | 자세 오차 >2° 또는 이전 할당 포화면 GPS 기울기 목표 전체 고정 | 비례 보정은 최신 유효 위치·속도로 계속 계산. 같은 조건은 외부 적분만 동결 | 속도·기울기·slew·적분 상한과 anti-windup 유지 |
| GPS 시험의 일시적 항법 이상 | HOLD는 복귀하지만 유한 경로 시험은 중단되어 START 재요청 필요 | HOLD 보정과 경로 시계를 함께 일시정지. 0.5초 유효 자료 후 같은 목표·진행률에서 재개 | 공백 시간을 한꺼번에 따라잡지 않는다. STOP TEST는 자동 재시작하지 않음 |
| 속도만 reset | XY/heading reset과 같이 HOLD·경로 취소 | XY 목표를 유지하고 일시정지·유효 자료 회복 절차 사용 | XY/heading reset과 시간 역행은 목표의 좌표 의미를 잃으므로 취소 |

ALT HOLD의 완화된 진입 조건은 실제 이륙 감지기가 아니다. 지상에서 추력을 올린 뒤 ON하면 선택 높이로 상승을 요구할 수 있다. 실험 절차는 여전히 수동 이륙 후 ON이다. 기존 0.9 mg도 명령 추력에 기반한 추정 조건이었으며 실제 접지 여부를 측정하지 않았다.

자세/각속도 PID 게인·필터, GPS position-P/velocity-PI 계수, 고도 제어식, 추력 맵과 보정, PWM/짐벌 범위는 바꾸지 않았다. 그러나 위의 선택·중단·복귀·보정 갱신 시점은 실제 출력을 바꾸므로 **동일한 제어 동작이라고 보지 않는다**. 특히 GPS 비례 보정이 자세 회복 중에도 갱신되는 효과와 저추력 ALT HOLD 전환은 다음 실험에서 별도로 기록한다.

5 N 하한은 단순히 삭제하지 않았다. allocator가 `T_min`을 사용하므로 sequence의 문턱만 없애면 작은 스로틀 요청을 더 큰 추력으로 올려 적용할 수 있다. 하한 미만은 명시적으로 idle/attitude OFF 사유를 표시한다. 0.9 mg는 선택 금지에서 제거했지만 접지·저추력에서 적분이 쌓이지 않도록 적분 동결에는 유지한다. 별도로 선택하는 자동 `vertical: height`의 10초 지상 기준과 height/fraction 임무의 정상 종료는 해당 임무의 정의로 유지하며, 수동 pilot 운용에는 이 대기·임무 타이머가 없다.

지상국만의 단순화와 남아 있는 조작 조건은 [운용 조건 표](GUIDE.md#operator-conditions)에 모았다. 송신 성공만으로 HOLD/ARM 상태를 켜지 않고 실제 Pi/PX4 피드백을 표시한다. 취소 명령은 오래된 화면 자료나 다른 준비 작업 때문에 막지 않되, 다른 실행으로 전달하거나 재연결 뒤 재생하지 않는다.

The [adaptive setup study](../studies/attitude_learning/adaptive_setups/REPORT.md) implements structured parameter adaptation, repeated-task ILC and constrained linear attitude MPC in an isolated research folder. It uses the vehicle geometry, inertia, actuator/motor maps and causal command-driven actuator estimates. MPC+ESO improves the declared final assay mean by15.1% versus current PID, but worsens the long-delay condition by up to105.4%; a separate fixed-controller delay-only diagnostic confirms strong model-internal delay sensitivity. Known-model feedforward explains the repetitive-motion gain. A separately declared repeated-disturbance extension finds6.0% incremental ILC benefit over matched ESO+FF, but opposite pulses worsen11.7%. Total improvement versus fixed tunedPID+FF is36.05%, which must not all be attributed to learning. Full nonlinear/robust/learned MPC implementations are not claimed. These are synthetic attitude assays with unregulated translation, not demonstrated hover or new measured push validation. Keep production PID and deployment unchanged. Methods, frozen splits, negative cases and posthoc diagnostics are owned by that report.

The [flight-domain follow-up](../studies/attitude_learning/flight_domain/REPORT.md) closes the earlier training-range and filter-regressor gaps, implements explicit DAIML/composite, actuator-space INDI and discrete ESO equations, and preserves the initial negative development results. Command-driven actuator estimates, full inertia and estimated delivered thrust are used in research-only angular allocation. A common PID prefix fixes cold INDI inversion; input-dependent ring reaction stays in the observer/plant but is not directly cancelled as an external bias. Fixed final evaluation favors slow ESO compensation in late measured-origin forecasts (25–42% lower error across the three hypotheses), but M0 early-origin error increases 9.984% and individual events worsen up to29.64%; strong-push recovery is unchanged. Learned features do not outperform the simple alternatives. No production replacement is selected. Full equations, frozen splits, independent audits and plots are owned by the study; actual PID, voltage compensation and deployment remain unchanged.

The [compensation integration follow-up](../studies/attitude_learning/COMPENSATION_REVIEW.md) preserves the PID and all original results. A fixed-trim/frozen-I ablation and a post-hoc shared-bias variant add 405 measured-origin model branches. Shared bias combines the existing Ki error update and residual increments before the original filter, with one bound/anti-windup; constant residual estimates reproduce the full PID continuation exactly. First-command mismatch is removed, but heldout-origin aggregate response still does not beat PID. The [method/data audit](../studies/attitude_learning/METHOD_AUDIT.md) identifies incomplete paper fidelity, synthetic operating-domain gaps, unfiltered-regressor/filtered-label phase mismatch and poor real-query prediction versus a constant prefix mean. This is not evidence that INDI or learning in general fails. Actual gains, voltage compensation and deployment remain unchanged.

The separate [INDI/adaptive/learning study](../studies/attitude_learning/REPORT.md) expands the PID search to 100 combinations, selecting candidates on training pushes only. No candidate passes the cross-model improvement/rebound criteria, so current fast_plus 2.25/9/4.8, 5 Hz and lateral I cap3 remain the baseline. Seven research controllers use available attitude/gyro and past commands, with synthetic task-level representation training and separate measured-state evaluation. Learned residual prediction improves but does not consistently improve control; actuator delay and initial compensation jumps matter. A separately labelled post-hoc linear-innovation ablation tests whether the hybrid's benefit needs learned nonlinear features. These are offline, paper-inspired hypotheses, not production implementations or a validated model/controller replacement. Sources, equations, fixed splits, plots and reproduction instructions are owned by the study folder.

The [attitude-only disturbance study](vehicle/disturbance_attitude_improvement_20261107.md) follows the team's correction to exclude U135 position recovery from this assessment. Two first pushes train three small torque-model families; withheld responses reject the newly fitted family despite a lower aggregate recorded-input error. The study retains all three models for sensitivity and compares 570 conditional control branches from measured post-disturbance states. Angle P 2.25→2.5 reduces conservative late-window target error by 7.7–8.4% (0.089–0.183°), but some early rebounds worsen; rate P 9→10 has a smaller benefit. Existing fast and transient integral freeze do not provide a general improvement. Strong-push saturated branches gain essentially no recovery from these gain changes. Small delay variations preserve late-window signs but do not validate the early physical response. Eleven software checks pass; no new plant, gain or production voltage compensation is adopted. The [whole-session record](vehicle/session_record_20261106_07.md) links the implementation, deployment, flight evidence and later corrections without replacing the current-state ledger.

The [U135/U139 disturbance comparison](vehicle/u135_u139_disturbance_comparison_20261107.md) adds a cross-flight evaluation with **no U135 parameter fit**. Seven visually reviewed handling episodes yield four usable released-response windows and three contact-conditioned diagnostics. The archived U135 PD controller and inner integral limit are restored; the newer U139 PI controller is not substituted. Transferring the fixed U139 residual reduces mean closed-loop XY RMSE from 1.985 to 0.492 m across the four conservative windows, but recorded-command pointing errors of 4.43–14.60 degrees remain. Closed-loop agreement can hide plant mismatch, so command-to-torque/rate and cross-axis response remain unqualified. Stable body tilt and height in U135 coexist with substantial horizontal speed; different initial states, hand forces and control revisions prevent a matched gain comparison. Actual settings and deployment remain unchanged.

The [frozen-split U139 refinement study](vehicle/u139_model_refinement_20261107.md) implemented one effective horizontal-damping parameter but did **not** accept it as an improvement. Training on the first smaller push selected zero added damping; the separately evaluated episodes therefore retained baseline errors and failed the predeclared 10% improvement criteria. Ten software checks passed, including train-only selection and future-state exclusion; this is not a successful physical-model validation. No second family was searched after evaluation. A separate matched comparison finds that removing only the 1900 µs bridge ceiling while retaining cap 1.25 changes nothing in the better-matching voltage+quiet-residual model. Higher PWM at cap 1.50 helps the nominal height transient but not full XY recovery or all initial conditions. Production settings remain unchanged.

The [U139 cap and small-push follow-up](vehicle/u139_thrust_cap_review_20261107.md) adds 160 offline cap/PWM branches and detailed validation of both smaller pushes. Production voltage compensation was explicitly deferred by the team and remains absent. Higher caps improve modeled height survival for the strong event under the frozen-residual model, but none of its 40 model/configuration/origin combinations restores full XY hold within six seconds. The existing-cap survival verdict itself changes with model choice. Small-push validation leaves measurable return-rate timing, cross-axis and horizontal-speed errors despite approximately 1 cm height RMS; these are the next model targets, not evidence for a newly qualified gain or limit. The report separates measured data, static authority estimates and hypothetical continuation.

The [November 7 U139 measured-state model review](vehicle/u139_model_review_20261107.md) distinguishes fixed command limits from physical authority. The team confirms same-model motor replacements and approximately 15-degree one-sided inner travel. Existing fixed-PWM voltage/thrust measurements are usable evidence: the nominal-12 V map was recorded at lower, PWM-dependent loaded voltages, so subtracting from 12 V again would double-count sag. Production allocation still has no voltage compensation. In 96 conditional branches from three hand-disturbance events, a bench-based voltage correction improves height prediction, while a load residual estimated once from quiet flight before all events improves pointing and XY response. Residual actuator/load and recovery-rate errors remain; neither a new gain, expanded range nor successful higher-altitude recovery is qualified. The numerical 1.25-weight thrust cap is an inherited software choice whose quantitative selection rationale was not found in the available record.

The earlier [November 6 outdoor ground-station review](vehicle/outdoor_ground_review_20261106.md) records two armed intervals with GPS HOLD OFF. The later [GPS HOLD diagnosis](vehicle/gps_hold_diagnosis_20261106.md) includes ON flights and the recovered Pi originals; those later records supersede any inference that HOLD has not yet been tried. The team reports that PX4 relative height and the horizontal GPS trace agree well with its own video/observations. This is useful operating evidence, not a synchronized measured error or a closed-loop HOLD trial. The user subsequently requested the following explicit test functions; deployment state belongs to [bringup_log](bringup_log.md#current-state), and the procedure to [FLIGHT_TEST](FLIGHT_TEST.md).

Runtime ALT HOLD overlays `vertical: stick` after manual takeoff. It reuses the same `ground_z` as displayed HEIGHT, captured during idle/spool and frozen during flight, rather than introducing a different zero when switched ON. The separate automatic `vertical: height` mission still uses its stationary ten-second reference. Source freshness, height validity and estimator-reset checks apply; loss of Offboard while armed invalidates the runtime ground reference until actual disarm. This avoids treating an airborne sequence restart as a new ground level. No constant propwash correction or additional filter is assumed. Initial ON captures RC throttle; movement of at least 0.05 releases hold to manual with no automatic re-enable. Only the altitude PID resets on mode changes, while thrust is bounded before allocation with anti-windup and the existing slew limit. GPS and attitude states are preserved.

The horizontal test generator supplies bounded moving targets to the existing GPS position loop. Forward/right returns, squares, circles and figure eights have selectable 2 m or 4 m sizes, defined in the [software reference](GUIDE.md#horizontal-position-tests). Straight legs reach each vertex at zero target speed. Circles and figure eights follow analytic curves continuously through one circuit, starting and ending at zero speed. For curve position p(q), derivative bounds M1 and M2 give speed ≤ M1 |q̇| and acceleration ≤ M1 |q̈| + M2 q̇². Half the acceleration budget is assigned to each term. A triangular/trapezoidal phase profile then respects the configured 0.20 m/s speed and 0.10 m/s² vector acceleration caps, including entry and exit. Target progression is time-based, with START permitted regardless of starting tracking error or speed. START may queue before flight and reference time pauses while flight authority is unavailable. Evaluate actual vehicle tracking separately from reference completion. The frame is bridge-start forward/right. STOP TEST freezes the current commanded target and keeps GPS HOLD. Temporary invalid navigation or velocity-only reset pauses correction and reference time, retaining progress through the 0.5-second valid recovery window. GPS OFF, right-stick override, disarm and frame-invalidating resets cancel selection and path. Synthetic tracking checks establish arithmetic, transforms, bounds and cancellation behavior under stipulated dynamics. Physical path accuracy requires independent measurements.

The later [full physical-model and gain review](vehicle/session_model_and_gain_review_20261104.md) checks 13 model variants on whole-flight holdouts and includes the actual pre-fast profiles, including 1.6/4/3.5, 3/6/3.5 and the later 2/6/3.5. Of 31 simulated gain sets, nine were stressed on 144 common initial/model conditions; no tested value consistently improves both recovery and rebound over 2.25/9/5. Local gain advantages are not a reason to deploy another value.

The [new and old video audit](vehicle/video_session_20261104.md) adds independently reviewed hand/tether context to the frozen forecasts. On 27 held-out 1 s windows without visible active handling, RMS falls from 2.14° to 1.53° with the previously selected bounded residual torque. It worsens handling-window forecasts (8.45° to 10.36°) and the 3 s no-handling subset (2.77° to 2.98°). This supports short conditional initialization, not a universal new plant fit. U119 also reaches about 504°/s about the thrust axis during a hand/line episode. Initial hand input, later recontact, tether constraint and axial spin must be distinguished; the original measured good and bad recoveries remain observations. No further settings were deployed.

The [complete November 3 night–4 session](vehicle/flight_session_20261104.md) includes ten powered trials, later deployment and actual testing of fast_plus 2.25/9/5. Hand/line records yield 153 excursions and 74 usable fixed-two-second rebound labels. Whole-flight-held-out speed-only MAE is 4.39° versus mean 6.11°; adding the old bench-ring estimate gives no consistent additional benefit. A measured new-gain return is 11.93°→27.75°/s→2.35° first rebound. Command saturation and unmatched loads remain visible. Current configuration and record status belong to [bringup_log](bringup_log.md#current-state).

The earlier [November 4 model update and gain screen](vehicle/model_update_and_next_gain_20261104.md) rejected blind replacement-motor coefficient refitting on whole-run holdouts. A constant lateral moment estimated solely from the previous 0.5 s improves local physical forecasts on three of four runs, including fast's 1 s RMS 2.05→0.95°. This is an unmeasured-load state initialization, not motor/servo/CG calibration. That offline stage proposed 2.25/9/5; the [later deployment](vehicle/gain_update_20261104.md) is separate. The [matched TX12 card](FLIGHT_TEST.md#matched-tx12-20261104) specifies the future common 2° input scale; today's actual 5° scale was unchanged.

The [November 3 replacement-motor comparison](vehicle/hover_gain_comparison_20261103.md) adds three candidate trials and one fast trial. Fast 2/8/5 Hz has lower target-error RMS before a common abrupt-motion mark and a measured small-command return, with full contact-confounded records retained. Inputs and support were not matched; frozen-model transfer remains only modestly better than unchanged-attitude prediction with future pilot inputs known. This is new tracking evidence, not a measured gain-effect or a large-upset braking qualification.

The [pre-crossing braking study](vehicle/r6b_r9_braking_20261103.md) compares eight lateral gain/filter settings with two models, the original command histories and actual flights on fast/retuned. The 2 / 8 / 3.5 Hz combination is a proposed comparison point; the late-run archive contains no observed near-weight return with this setting.

[All-return comparison](vehicle/r6b_r9_all_returns_20261103.md) tests the speed-only and dynamic-ring predictors across both flights. It distinguishes marginal ring benefit from the measured braking limits in the final R6b upset.

The [November 3 comparison](vehicle/r6b_r9_validation_20261103.md) checks the October 11 R6b/R9 recoveries against the recovered onboard gyro and output logs, then tests models trained on different runs. The [qualification and experiment card](vehicle/hover_qualification_and_experiment_20261103.md) defines the proposed independent test.

**2026-10-15 evidence update:** [October 11 research archive](vehicle/research_archive_20261011.md) records successful short attitude-control flight intervals with a safety line present, all candidate/fast/retuned trials, supplied videos and the final power event. Candidate, retuned and fast are selectable bounded-integral vehicle profiles; the default profile remains baseline. The old fitted cross-axis matrix and optional notch were not deployed in those runs. Earlier “offline only” statements below describe their historical review stage. Neither a matched best-gain result nor measured free-flight trim is established.

The [Pi-only quantitative follow-up](vehicle/research_archive_20261011.md#61-gain-comparison-using-one-declared-data-gate) separates absolute tilt from target error, uses one neutral-stick/thrust gate across profiles, and censors incomplete recovery observations. Candidate's observed returns take several seconds; fast and retuned lack matched eligible disturbance responses. A 2×2 command-response model performs worse than the diagonal model in aggregate blocked validation on R2/R5b/R6b, despite small improvements on fitted data. This does not justify a fixed residual map or prove coupling eliminated. Quiet supported records and short rising successes remain useful evidence; causal gain ranking and physical ring/tether identification remain open. These results use Pi logs and supplied videos; late ULogs are deferred.


**2026-10-28 R9 correction:** the team confirms the overhead safety string was slack in R9. The [focused R6b/R9 review](vehicle/r6b_r9_comparison_20261028.md) therefore treats R9 as sustained candidate attitude/recovery flight with a safety catch, not demonstrated line-supported stability. Both runs have identical active candidate gains and control/geometry settings; the throttle curve and operating point differ. R6b's final return amplifies from 15.6° to 37.6°, versus R9's selected 17.4° to 9.6° response. Near vertical the rates are 113 versus 44°/s, with longer ring-request saturation in R6b, before its throttle cut. This establishes a braking-state difference and positive R9 stabilization evidence; unequal unmeasured forces and R6b support loading prevent a unique causal attribution. Slow dwell-based recovery and the physical coupling question remain open.

Reviewed 2026-10-07 against the repository, the recorded tests and the primary references below. This is a design review, not a new controller release or permission to run hardware. The next test sequence is in [FLIGHT_TEST.md](FLIGHT_TEST.md); current readiness is in [bringup_log.md](bringup_log.md#current-state).

Updated 2026-10-10 after [reprocessing the hover CSV and ULog](vehicle/first_hover_attempt.md#9-2026-10-10-reproducible-audit-of-the-explanations). Current PID/filter/allocation replay reproduces the recorded ring commands within 0.00133 degrees. The integral was enabled before lift-off and contributed substantially by the stop; both lateral integrators also froze during 0.260 s of saturation. The airborne controller steps remained about 10 ms. These findings distinguish inadequate physical response from an unobserved long computation stall. Rate reversal in one axis did not demonstrate two-axis settling. No gains, filters or flight behavior changed during that replay audit.

Further work on 2026-10-10 added a [reproducible two-axis model and controller comparison](vehicle/hover_controller_comparison.md). The coupled model with the actual baseline controller reaches 25.39 degrees versus the recorded 25.10 degrees, with 0.260 s of allocation saturation. A fixed approximate moment-map inverse, no CG feedforward/level-thrust offset, bounded directional integral action and gains 3/6/4.8 reach 4.43 degrees in that model; 16 independent bias directions/magnitudes give 3.12–6.64 degrees. A different long-delay model that also explains the short record rejects the candidate. Thus the useful next candidate is **cross-axis compensation with measured-response validation**, not a flight-approved gain change or a proven mounting-angle correction. `control/experimental.py` is opt-in and not selected by vehicle launch; operational gains/filters remain unchanged; the later rebuilt-frame update below disables unverified CG offsets. The linked report owns all assumptions, numerical results and limits.

The subsequent [frame and delay validation](vehicle/frame_and_delay_validation.md) checks five single-ring sweeps, original hover attitude/rates, servo commands and recorded PX4 parameters. Internal attitude/rate transforms and command channel assignments agree. This does not exclude the same incorrect physical mounting angle applied to both signals. Frequency- and fixture-dependent cross-axis response rejects a fixed frame rotation as the complete explanation. Blocked hover predictions favor mixing models over diagonal long-delay models within the tested families; neither the fitted direction nor delay is a physical measurement. Confirm mechanical axes independently before changing the frame or adopting a moment-map inverse, then identify the remaining dynamic coupling. Do not apply both corrections to the same effect.

### Rebuilt configuration, 2026-10-10

The team confirmed that hardware was rearranged after the old hover: board/GPS arrows now face between legs 2/3; inner motor travel is toward/away from leg 1 and outer travel is perpendicular. The nominal body x/y directions are 180/270 degrees from leg 1. Project mounting offset changes -150 to 0 degrees, with the physical board reference recorded separately. The [geometry report](vehicle/mass_properties.md#2-frames-and-gimbal-orientation) owns the definitions and historical tensor transform. Old records keep their own configuration.

The allocator now supports one validated static residual moment map, default identity. It converts desired BODY moments through the inverse once and reports bounded-command moment residuals back in BODY coordinates. This allows measured unequal strength or small nonorthogonal ring axes without falsely rotating sensor data. A constant map is only justified where direction and phase are repeatable; servo delay, moving-stack reaction and fixture dynamics remain separate. No old fitted map or stronger gains were installed in the operational defaults.

Both stored-CG feedforward and level-thrust lean are disabled for the rebuilt configuration. Existing PI feedback remains; this alone is not a controller improvement sufficient for lift-off. The opt-in experimental controller uses bounded, directional integral recovery; the vehicle's baseline still freezes both lateral integrators after saturation. Proposed gains/notch/compensation remain offline candidates pending the [new calibration and response tests](FLIGHT_TEST.md#stage-0-propellers-off).

A first full regression with the new untrimmed defaults failed four flight-performance assertions on the historical-reference plant: RMS thrust tilt 3.53 degrees, push peak 12.80 degrees, an unmet pilot-versus-unpiloted drift ratio, and a tip exceeding 51 degrees at 85% thrust scale. The same nominal default run also overturned after its sequence-declared landing/disarm (whole-run peak about 180 degrees); turning known trim back on did not prevent post-landing overturning in one new-frame push case. Complete metrics/events are saved in `out/frame_validation/new_defaults_rehearsal.json`. These failures are evidence against declaring the new defaults flight-ready. The known-geometry software benchmark is specified explicitly in its tests; passing that benchmark does not reverse this result. New mass properties, loaded response and unknown-bias recovery remain unverified.

The historical 156-case direction-error comparison is reported in [the frame analysis](vehicle/frame_and_delay_validation.md). Small static angle errors were tolerated in two coupled model families but every tested long-delay case failed. Gain selection therefore still depends on measuring actual ring motion and separating delay from apparent cross-axis response.

### Hardware continuation and input gate, 2026-10-11

The [new-build report §10–12](vehicle/frame_and_delay_validation.md#10-같은-세션의-실-매달기와-방향-재검사) now includes the bounded props-off direction replay and initial low-thrust hanging records. Command replay agrees within 0.0043 degrees; same-side commands during return motion mostly follow rate braking. This supports the software interpretation, not instantaneous physical ring tracking. The quiet armed 0.5-thrust run reached 1.19 degrees and did not saturate its temporary ring caps, but had no deliberate input. Gains, notch and residual map remain unselected.

When preparing the team's chosen RC input test, source inspection found pilot lean is enabled by `not seq.hold_integrators`. Offline reproduction gives zero target at 0.5 thrust despite 0.2 forward stick, versus a 1-degree target at 0.95 thrust. Thus the planned low-thrust RC test needs an explicit input-enable condition independent of integral permission. Do not lower the integral threshold or raise hanging thrust to work around this. Since 10-11 the setting `pilot_lean_supported` (default false, a launch argument per run) does this: tests cover both stick directions, the return to neutral, held integrators, the reset on disarm and unchanged commands above the threshold. The [procedure](FLIGHT_TEST.md#restrained-rc-target-response) owns the next run plan.

The same day the lateral candidate became selectable on the vehicle as the gain profile `candidate` (3.0 / 6.0 / 4.8, integral contribution bounded to 2 rad/s², the 3.5 Hz filter, identity moment map). Selectable is not validated: it has not run on the vehicle. On the line the integrators stay held, so its integral handling would first act at a free lift-off. In the Python rehearsal, with a 3.7 mm CG offset the controller is not told, both profiles take off and land; the candidate halves the thrust-tilt RMS (1.59 against 2.99 degrees) and the drift (2.3 against 5.2 m). That plant is not validated for this build. `tools/analysis/lean_response.py` is the check against the vehicle: it fits the response matrix and each ring's delay from stick pushes at thrust, which is what separated the model families in which the candidate recovered from the one in which it failed.

## 1. Is the development approach sound?

Measuring the vehicle, recording commands and motion, identifying missing dynamics, and iterating the model and controller is the right general approach. The progression to free flight was not adequately supported by the tests. In particular, a quiet supported vehicle did not establish correct control signs, free-body bias rejection, or behavior through lift-off.

Keep the shared controller code, separate allocation, measured parameters, high-rate records, interface tests and explicit failure reports. Change how evidence permits the next test: verify physical signs independently, validate models on records not used to fit them, and test the operating conditions where the controller changes behavior. NASA's empirical dynamic-model validation framework uses declared allowable prediction errors and sets of model parameters satisfying those requirements. Apply that principle here rather than treating a fitted curve as a validated plant. [NASA, *A Formal Approach to Empirical Dynamic Model Optimization and Validation*](https://ntrs.nasa.gov/citations/20140011905).

| Evidence | What it establishes | What it does not establish |
|---|---|---|
| Props-off sweeps and the 12.7 Hz limit cycle | A serious command-to-body reaction path was missing from the original model | Loaded actuator dynamics or free-flight stability margins |
| Lower gains plus a 3.5 Hz lateral command filter stopped the shake | That combined change worked in the tested conditions | That 3.5 Hz is optimal, or that the filter alone caused the improvement |
| A 5 Hz roll filter removed strapped 30 Hz motion | Filtering suppressed that closed-loop motion | Correct feedback sign: it was still reversed at the time |
| Open-loop motor tests after the spin | Motor A produces positive body-z torque; B produces negative torque | Accuracy of the full torque map over voltage, speed and thrust |
| Hanging at 0.5 and 0.8 weight thrust | Behavior of a supported, thrusting pendulum in those runs | Lift-off stability: the support changes the plant and the rate integrators were frozen |
| Nominal rehearsal and Gazebo agreement | Implementation consistency under shared assumptions | Independent correctness of signs, CG, contact or actuator models |
| PX4 SITL checks | Interfaces, arming and stop logic against PX4 v1.17.0 | Flight dynamics of this vehicle; SITL uses a quadrotor |
| The first hover | Lateral feedback did not reject the initial bias before a large lean; the pilot's kill worked | A unique numerical estimate of the true CG or required gimbal trim |

Measured details belong to the [shake](vehicle/gimbal_shake.md), [thrust](vehicle/first_thrust_tests.md), [filter comparison](vehicle/gimbal_filter_tradeoff.md) and [hover](vehicle/first_hover_attempt.md) reports.

## 2. What the filters actually do

The lateral 3.5 Hz and roll 5 Hz filters are second-order low-pass filters on the **whole rate-controller output**, before allocation. They delay proportional and integral correction alike. They are not gyro notches. PX4 also filters its published rate, and the estimator, sampling, transport and actuators contribute additional dynamics. The implementation is in [attitude.py](../src/tvc_control/tvc_control/control/attitude.py) and [lowpass.py](../src/tvc_control/tvc_control/control/lowpass.py); configured values are in [gains.yaml](../src/tvc_control/tvc_control/settings/gains.yaml).

### Lateral filter: a justified mitigation, an unproven final design

Accelerating the moving motor stack reacts against the body. A simplified single-axis model, with signs chosen so positive gimbal angle produces negative low-frequency body torque, is:

```text
I * body_angular_acceleration = -T * L * gimbal_angle - J * gimbal_angular_acceleration
```

For sinusoidal motion the reaction term opposes the low-frequency thrust contribution. Their magnitudes cross near `sqrt(T*L/J)/(2*pi)`: about 6.4 Hz at weight thrust for the fitted inner-axis J, and 4.5 Hz at half weight thrust. These are model estimates, not measured bandwidth limits. They show why suppressing one narrow servo peak may not solve the whole problem.

The 3.5 Hz filter contributes approximately 50 degrees of phase lag at 2 Hz; its magnitude at 12 Hz is about 0.085. This is a substantial trade: less excitation near the resonance, slower correction below it. A 40 ms pure delay would add another 29 degrees at 2 Hz. When assembling the model, do not count the same fitted end-to-end delay again as a separate servo delay. Filter cutoff, control-loop crossover, and the 100 Hz execution rate are three different quantities.

The earlier study estimated roughly 25 degrees of phase margin at a 0.70 Hz crossover for the full lateral cascade. That result uses a fitted model and an unarchived scratch calculation. It is a reason to reproduce and challenge the analysis, not a measured flight margin. Raising the cutoff also raises gain around the floor/structure modes. Conversely, increasing integral gain to learn trim faster can consume low-frequency phase margin. Tune those choices together.

PX4's filter guide describes the noise-versus-latency trade and the need to distinguish vibration from control oscillation. Its numerical settings and gyro-filter locations cannot be copied directly to this custom command-filter path. [PX4 v1.17 filter tuning](https://docs.px4.io/v1.17/en/config_mc/filter_tuning).

### Roll filter: necessity remains unresolved

The 5 Hz roll filter was introduced while the torque sign was wrong. After correcting the sign, the half-weight hanging runs were quiet both with and without it. The controlled comparison at the higher thrust where the original motion appeared was not completed. Retaining it is a conservative historical setting, not proof it is required; removing it for all operating conditions is also unsupported.

### Compare candidates before choosing

| Candidate | Potential benefit | Required evidence |
|---|---|---|
| Retune gains with the present filter | Changes little in the implementation | Bias recovery, damping and margins across the operating envelope |
| Raise the cutoff | Less low-frequency lag | No re-excitation of floor, stack or loaded-servo modes |
| Notch plus appropriate high-frequency roll-off | Reject a localized mode with less lag elsewhere | Mode frequency and width under load, voltage and geometry changes; stability outside the notch |
| Mechanical change to the moving stack or servo mounting | Change the physical limiting dynamics | New mass properties, actuator response and sign/calibration checks |
| Faster execution on the Pixhawk | Reduce computation/transport delay | A measured timing improvement; it does not remove servo delay or correct a wrong sign |

No candidate is selected by this review. In particular, **a notch is a hypothesis, not the documented fix**. Use the discrete full loop, all relevant crossovers, actuator limits and coupled nonlinear simulations. Compare rate-loop behavior before adding the outer attitude loop, then test the complete cascade. PX4's tuning guide supports staged rate/attitude tuning and logged incremental changes; its multicopter maneuver recommendations are not a test procedure for this TVC vehicle. [PX4 v1.17 PID tuning](https://docs.px4.io/v1.17/en/config_mc/pid_tuning_guide_multicopter).

The 3.5-versus-5 Hz push tests did not isolate filter cutoff: the dominant axes, push rates and saturation differed. The fitted damping ratios describe those records, not a demonstrated twofold improvement from the filter.

## 3. Separate four meanings of trim

| Term | Meaning | How to establish it |
|---|---|---|
| Servo neutral | Pulse corresponding to a defined physical ring angle | Mechanical calibration and angle observation |
| Geometric feedforward | Predicted balancing command from CG and thrust geometry | Measured geometry with independently checked frames and signs |
| Feedback bias correction | Integral or observer state that rejects residual torque | Transient and steady response with uncertain bias and actuator limits |
| Level-thrust attitude | Body attitude that makes the net thrust vertical | Thrust-axis geometry and motion evidence; zero body rate alone is insufficient |

A vehicle with an offset thrust line needs a balancing moment. Removing a value from a file does not remove that physical requirement. In a simplified axis, `torque = T*(d - L*delta) + other_torque`, so the equilibrium angle depends on both geometry and other torque. At L = 97 mm, a 1 mm offset corresponds to about 0.59 degrees. Correct feedforward can reduce a transient; feedback must tolerate its error.

The team's requirement after the hover is sensible: **successful lift-off must not depend on a correct hand-entered CG trim**. Demonstrate zero, wrong-sign and biased controller geometry against an independently varied plant. Optional feedforward should improve performance without being the only mechanism that prevents a tip.

The current rehearsal already exposes `FlightConfig.cg_belief` and separates controller compensation from the plant parameters. That capability does not validate the plant or its predictions. The unarchived one-axis model's peak-angle table, millimetre sensitivity and ramp recommendations are not accepted gain-selection or mechanical-tolerance evidence; the [raw audit](vehicle/first_hover_attempt.md#95-claims-that-the-record-cannot-support) explains the specific limits.

### What the code does now

- [controller.py](../src/tvc_control/tvc_control/control/controller.py) can use configured CG for static gimbal compensation and a level-thrust attitude target. Both are off in the rebuilt defaults; they remain separate assumptions to test.
- [attitude.py](../src/tvc_control/tvc_control/control/attitude.py) already has rate integral action. The issue is not that feedback trim is absent.
- The earlier [sequence.py](../src/tvc_control/tvc_control/control/sequence.py) profiles froze rate integrators below 0.9 of commanded weight thrust. The historical 0.5/0.8 hanging tests therefore held integration. Current defaults use a zero threshold as of November 28.
- Lateral saturation freezes both lateral integrators based on the previous allocation. That is limited anti-windup, not complete tracking of the torque actually achievable after every actuator clamp. The bridge's motor limit is downstream.

### What must improve

Define an allowable lift-off transient first: tilt, body rate, lateral excursion, recovery time and actuator reserve. No causal feedback starting with zero error and zero bias estimate can cancel an unknown disturbance instantaneously. The controller must identify and reject it soon enough to stay within those declared bounds.

Compare a bounded rate-integral design with explicit anti-windup and a disturbance/bias estimate only if the simpler design cannot meet the requirement. Include initialization, support-to-free transition, thrust dependence, saturation recovery, filter state and landing/reset behavior. Do not simply integrate against the floor or a string: the learned value would include support torque. Do not abruptly enable a stored correction at lift-off.

PX4 v1.17's rate-controller source provides a useful concrete example: it limits integral contribution, blocks integration in the direction of actuator saturation while allowing unwinding, and inhibits integration when landed. These ideas need adaptation to this allocator and contact problem; copying its gains or landed logic is not a solution. [PX4 v1.17.0 rate control source](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/rate_control/rate_control.cpp).

### What the hover record cannot tell us

The commanded trim was inconsistent with the balancing action needed during the observed take-off. However, the record does not uniquely separate CG error, thrust-axis misalignment, servo neutral, foot contact and transient actuator response. The earlier positive-trim estimates vary with the fitted lag and regressors; they are hypotheses, not a calibrated replacement value.

Hanging equilibrium is also unsuitable for reading off free-flight trim. The string supplies torque and changes the relationship between body lean and ring angle. A quiet mean ring command on the string is not a free-body equilibrium measurement. Finally, learning a torque bias does not by itself prevent horizontal drift; moment balance and vertical net force must both be addressed.

## 4. Make each iteration test a claim

For each change, write the expected result, conditions and rejection criteria before the run. Retain unsuccessful runs. Separate the data used to fit a model from the runs used to check its predictions. Record model discrepancies instead of adjusting several parameters until one short trajectory looks right.

For filter comparisons, use the same axis, restraint, thrust, gains, disturbance and measured supply conditions. Prefer small, repeatable excitation without saturation for identification. Repeat the baseline after the candidate to expose drift; at least three repeats per condition is a practical starting point, not statistical proof. Free decay under feedback is not by itself an open-loop frequency response.

Represent uncertainties independently: controller belief versus actual CG/neutral, thrust/torque effectiveness, inertia, servo resonance/damping, stack reaction, voltage, delays and support/contact dynamics. Include combinations and adverse cases, not only one-at-a-time nominal sweeps. A nominal model that substantially underpredicts the failed hover is not ready to select flight gains.

NASA's launch-vehicle stability bulletin calls for both frequency-domain margins and dispersed time-domain evaluation, including relevant coupled dynamics. Its launch-vehicle numerical margins are not certification criteria for this demonstrator. Set and justify this project's targets before comparing candidates, and report where model uncertainty prevents a credible margin claim. [NASA NESC Technical Bulletin 22-05](https://www.nasa.gov/wp-content/uploads/2015/04/tb_22-05_margin_reductions_080122v5.pdf).

The [test plan](FLIGHT_TEST.md#3-test-progression) translates these requirements into gates. A simulation pass, a supported quiet run and a flight pass answer different questions; none substitutes for the others.

## 5. Reproducibility and documentation

The launch saves settings and run arguments, but the deployed `VERSION` identifies an uncommitted tree only as a commit plus a dirty marker. Different source trees can therefore have the same apparent version. Future records need a source snapshot or content manifest/hash and the exact configuration, firmware, geometry, restraint and battery state. This can be archived without committing or pushing.

Use the [run card](FLIGHT_TEST.md#4-run-card) and update the bring-up log after each hardware session. Keep measured results in dated reports; update interpretations in place with the reason for correction. Current readiness belongs only in the bring-up log. Parameter values belong in settings; a report repeats them only to identify the configuration actually tested.

The original review changed documentation only. It did not implement a new bias estimator, notch, anti-windup scheme, timeout or test fixture, or revalidate the controller on hardware. Later implementations and their evidence are identified separately below and in the dated reports.

## 6. GPS horizontal hold and relative height, 2026-11-06

This section records the November 6 implementation and evidence. Its former 10-second GPS qualification, whole-target tracking freeze and test-abort behavior were superseded by the [November 10 changes above](#2026-11-10-운용-조건-단순화와-실제-제어-동작-변경). Replay of those earlier experiments uses their archived controller, not the revised runtime.

The team's requested GPS mode adds a slow horizontal outer loop around the existing attitude controller. Ten fresh, stationary, disarmed seconds qualify navigation; each OFF-to-ON selection then captures the current GNSS-aided local XY as the hold target. Repeated ON requests leave that target unchanged. Source freshness, actual GNSS fusion and trustworthy heading are necessary: a receiver fix or a startup heading subtraction does not establish the direction in which to correct position. Transient invalid/stale navigation pauses correction while preserving ON and the target, shown as ON · WAIT; correction resumes after 0.5 s of continuously valid local-position and GPS source samples. OFF, deliberate right-stick takeover and disarm cancel selection. Position, velocity or heading resets and backward source timestamps invalidate the reference and require disarmed qualification again. These transitions add no motor-stop condition. A horizontal test stops at its latest target during a navigation interruption; only HOLD resumes automatically. The [software guide](GUIDE.md#gps-horizontal-hold) owns the interface and precise gates; [flight procedure](FLIGHT_TEST.md#1-intended-flight-and-existing-behavior) owns operation.

The later ON flights retained their captured targets and fresh onboard navigation, yet the first drifted approximately 51 m. Stable attitude does not establish zero horizontal force: a steady gimbal deflection balancing an unknown moment can leave a lateral thrust component. Commanded gimbal angles support this interpretation but are not measured actuator angles or proof of the exact centre of gravity. The second flight exposed an overly restrictive thrust threshold for proportional GPS correction. The detailed report separates those observations from contact and model assumptions.

The experimental revision uses position P → bounded velocity target → velocity PI → the existing quaternion attitude/rate controller and calibrated allocation. The velocity integral learns persistent horizontal bias without treating commanded gimbal angle as measured feedback. Directional anti-windup covers both tilt and slew limits. The target-speed cap is 0.5 m/s, the integral tilt cap 5 degrees and total body-target tilt cap 8 degrees, with 3 degrees/second slew. These are request bounds; actual velocity can exceed the cap. More than 2 degrees of inner tracking error or prior allocation saturation holds the previous GPS tilt target and freezes the outer integral. That revision used a 0.9-weight bias-learning threshold. The November 28 defaults permit learning at controlled thrust, subject to attitude/allocation anti-windup. OFF/new ON, manual takeover, disarm and frame reset clear the integral; a temporary navigation suspension preserves it without learning.

Only fast_plus's inner rate-integral acceleration limit changes from 2 to 3 rad/s²; attitude/rate gains, filters, calibrated servo limits and pilot throttle remain unchanged. This admits the observed approximately 2.8 rad/s² steady trim demand without selecting the more saturation-prone 4 rad/s² limit. The selected outer gains are kp_pos=0.05, kd_pos=0.10 and ki_velocity=0.01 (position-to-velocity ratio 0.5/s). A pretrimmed 6 mm-offset coupled-model case with initial speed 0.4 m/s reached 2.167 m maximum error and 0.0055 m error at 60 s under ideal navigation. Earlier untrimmed starts produced much larger excursions; these conditional simulations do not prove physical containment. Deployment provenance is recorded separately. This is an experimental controller, not an established hover envelope. A ten-second navigation average cannot remove slowly varying GNSS bias.

The cascade and anti-windup structure are consistent with the [PX4 v1.17 position controller](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mc_pos_control/PositionControl/PositionControl.cpp) and the related [E-Rocket TVC cascade](https://arxiv.org/html/2512.06535v1#S4.SS2). Neither source validates these gains on this vehicle; E-Rocket's baseline simplifies force/torque coupling. Coupled rigid-body checks and the isolated PX4 interface checks address different questions. Deployment and remaining physical tests are recorded in the bring-up log.

The [barometer reanalysis](vehicle/barometer_validation_20261106.md) tests the proposed 10-second ground zero against existing records. In the five old floor-restrained thrust runs, the estimate still ended about 22–34 cm above that zero although the vehicle was held on the floor. Causal smoothing retained that offset and added response delay. November records contain actual movement and lack an independent clearance reference, so they cannot establish 0.5–1 m true-height accuracy. No added runtime altitude filter or fitted propwash correction is justified by these comparisons.

Height mode now collects a valid, stationary, disarmed baseline and freezes it at arming, using source timestamps rather than clamped controller time. This improves the relative-zero procedure and keeps motor-spool effects out of the reference. The existing fused height/climb-rate control law remains. It does not turn the baseline into true ground altitude; an independent height measurement across the intended thrust/clearance range remains the test of that claim. Transmitter throttle is unaffected by this preparation gate. Detailed measurements and implementation checks stay in the linked report, and current hardware readiness stays in the bring-up log.
