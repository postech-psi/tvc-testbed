# Sequential research campaign audit

2026-11-14. This audit applies to the new A→E offline campaign. It does not
certify the real aircraft or replace the recorded November 6 deployment state.
Numerical stages execute in order; preparation of later modules may occur in
parallel. The stage manifests and completed receipts own case lists and status.

## Information and comparison boundary

The controller receives the measured initial body state, causal past commands,
the declared reference and available voltage. It must not receive the plant's
true ring angle/rate, delivered thrust, external wrench or effective-lever model
identity. The three previously fitted model hypotheses are correlated
explanations, not independent vehicles or calibrated confidence bounds. U139 has
already been analyzed extensively and is a retrospective controller evaluation.

U135 development uses standardized translation and height with measured
attitude/rate. This is a synthetic recovery task initialized from real signals,
not validation of U135 position control. Whole events, conditions and tasks must
be separated; a random split of adjacent samples is insufficient.

The latest local control source differs from the archived U139 controller.
Use the hash-verified frozen plant/controller dependencies and retain that
distinction. Capture current production hashes before and after this campaign;
do not describe a local source change as a Pi deployment.

## Authority experiments

Six planned limits distinguish the historical configuration, PWM-only change,
thrust-only change, thrust/PWM change, negative-inner-angle change and their
combination. Negative inner travel to−15° is a hypothesis based on the team's
one-sided travel observation. Loaded dynamics over that expanded range have not
been measured. Motor commands remain in their calibrated normalized domain;
there is no physically meaningful unlimited PWM experiment.

Every limit must propagate through the allocator, controller force cap,
per-motor clipping, command-to-force map and physical actuator chain. Preserve
the actual pre-origin ring/motor/FIFO state before changing future limits.
`base.command` historically clamps each motor at0.9 and cannot be reused
unchanged for a1.0 experiment. `FlightSequence.cap_n` is cached at construction;
changing only its profile does not change the effective cap. Gimbal maps and
parameter objects must be privately copied, not mutated in shared contexts.

Calculate force and axial torque again after clipping both motor commands.
More total force does not preserve the requested differential torque
automatically. Wider bounds must be identical for every paired controller;
controller-only benefit must not include authority available only to that
controller.

## Controller initialization and scoring

Use the same experimental PID implementation in development and evaluation.
The plain `AttitudeController` does not gain signed anti-windup merely by
assigning an `integral_limit_rad_s2` attribute. Positive Ki changes preserve the
existing Ki×integral contribution subject to the unchanged contribution cap.
Do not reset filters, previous errors or actuator history to favor a candidate.

An observer's latest previous command must be synchronized after prefix warming.
For standardized initial-state resets, synchronize its observed p/v state without
presenting the reset as a new physical disturbance or erasing inferred offsets.
Publish first command differences and subsequent command steps. A common first
sample alone does not establish bumpless continuation.

Compare all controllers against the same XY/height reference and report tilt,
rates, actuator use and domain exits. A method's error against its own chosen
attitude target cannot rank methods that choose different target attitudes.
Attribute failed remaining time explicit penalties; an early domain exit must
not earn a smaller score by shortening the integral. Censored strong-event
windows and an unobserved six-second continuation must be reported separately.

Report solver failures/fallback, original constraint residuals and full update
time. Instant application after a slow solver is an ideal-compute experiment;
desktop timing is not Pi timing. Controller improvements under unknown
disturbances require no knowledge of the future pulse. ILC may use completed
support trials only, with a matched feedback/feedforward baseline.

## Issues found during preparation

1. The historical force conversion hard-caps motor commands at0.9. A wider
   experiment must replace that conversion in the research engine.
2. `FlightSequence` caches its thrust cap. All relevant copied objects must be
   synchronized when the cap changes.
3. The older paper-study U135 development adapter constructs the plain attitude
   controller. The new campaign needs the experimental PID actually used in
   the archived flight, especially for B's observer/anti-windup interface.

These findings were reported to the root agent before the new numerical lock.
Old studies and their outputs are preserved with their original assumptions.

## Initial integration checks

The first focused run passed10 tests in14.99s. The checks cover copied authority
at every control/plant layer, retained measured initial state and actuator FIFO
history, physical use of the expanded negative angle range, force and torque
recalculation after individual motor clipping, gain-switch integral continuity,
the experimental PID development class, exactly one first-sample PID memory
advance, failed-tail scoring, separate censored/unobserved strong-event jobs and
future-measurement poisoning. These are software/information checks, not
physical validation of the expanded ranges or controllers.

The first-sample adapter initially advanced a separate baseline but copied only
its allocation back to the candidate. That left the candidate's PID/filter
history one sample behind. The root agent corrected this before stage A by
advancing both private copies once and applying the common baseline command;
the manual PID-continuation test now passes. The final prefix-to-origin observer
interval was also restored before stage A's lock.

## B–E preparation review

After the accepted A stage, two additional handover tests passed, bringing the
audit file to12 checks. The reactive observer stops at the final prefix sample
and consumes the origin exactly once inside its first control update. The direct
predictor is explicitly synchronized to a constructed initial rigid-body state
without discarding its causal hidden-actuator/wrench history. The combined audit,
task and predictor suite has27 checks; the individual12-check audit run took7.25s.

The D learner scores the unchanged position path and adds only acceleration
feedforward. Its central finite-difference sensitivity uses completed nominal
trials, and each subsequent update checks the coefficients used for that exact
completed trial. Query coefficients freeze before query conditions are run.
The QP's±0.15m/s² inequalities are imposed on the0.05s learning grid; this is a
sampled bound, not a continuous-time bound unless separately verified. It is not
a physical servo or robust feasibility guarantee.

E converts optimized nodal p/v/a into a mutually consistent quintic-Hermite
reference and explicitly stretches time to a common movement budget. The fine
reference-grid audit must retain any speed, force or direction excursions caused
by interpolation. Tracking is performed with the coupled body/actuator model;
ending at0.2m provides no contact/touchdown validation.

The new C predictor includes a19-state actuator/body model, separate ring/motor
delays, physical clipped ring updates, motor recursion, full inertia, CG geometry,
ring reaction and the existing voltage hypothesis. Independent predictor tests
cover physical-step parity, derivatives and command constraints. Its one-QP RTI
update and nonlinear line search are a research algorithm, not converged NMPC
or a new SCvx convergence guarantee. A40ms-resampled prehistory is still an
approximation to the recorded100Hz command history. No true plant lever/wrench
or latent ring state is supplied through this interface.

The original Spannagl port retains a conservative symmetric outer thrust
pyramid: it uses the smaller absolute endpoint in each ring direction. Widening
negative inner travel alone therefore does not enlarge that outer pyramid,
although its inner attitude allocator can exploit the wider negative range.
This is a port limitation, not equal exploitation of asymmetric authority by all
predictors. C's direct actuator formulation uses the actual asymmetric bounds.

Origin voltage is held fixed during the new campaign's observer prefix and
future evolution. The loaded reference-voltage grid spans1000–2000µs, but the
force-per-volt slope was measured only at1850/1850µs. Exact reproduction of that
interpolated formula does not validate its physical extrapolation across all
commands or predict additional sag under wider future output.
