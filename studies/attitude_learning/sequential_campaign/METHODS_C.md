# Track C: predictive control and the actual information boundary

2026-11-14. This record describes the new predictor extension and distinguishes
it from the Linsen/Spannagl original-equation ports. The campaign's protocol,
selection and output receipts own completed outcomes; this file alone does not
claim a simulation stage has run or a physical experiment has taken place.

## Comparators and new extension

The existing `paper_reproduction.linsen.LinsenController` and
`paper_reproduction.spannagl.SpannaglMPC` remain equation-level paper transfers.
Their original fidelity records continue to apply, including unavailable author
settings, optimizer substitution and Spannagl's undocumented quaternion-target
extraction. Widening common actuator limits does not turn those reconstructions
into the authors' flight software.

`predictive.ActuatorAwareNMPC` is a **separate research extension**, rather than
another name for one of those methods. Its 19 states comprise the quaternion
rigid-body 13 states, two ring positions, two ring rates, and achieved motor-pair
thrust and axial torque. Its four inputs are two ring command angles and two
normalized motor commands. Its nominal model exploits the known measured mass,
full inertia, pivot/CG geometry, asymmetric ring endpoints, per-axis slew limits,
ring natural frequency/damping/reaction inertia and motor time constant.

Both optimizers use15 intervals of40ms, a0.6s horizon
and a40ms command update. A full13-state upright-quaternion penalty, lateral
angular-rate cost and explicit height emphasis accompany position/velocity
tracking. These are fixed engineering weights for this study, not a proof of
lexicographic attitude priority. Command angles/rates, individual motor domain,
nominal total thrust and axial torque are constrained. Predicted actual ring
states are projected at physical rate/angle stops by the actuator equations;
the optimization cannot obtain extra authority by predicting an angle past a
configured hard stop.

The `solver='nlp'` numerical algorithm is CasADi/IPOPT with direct multiple
shooting, analytic derivatives and a
bounded iteration count (default30). A finite iterate satisfying every checked
constraint within5e-4 can be accepted at the iteration cap; this is explicitly
not an optimality/convergence claim. The diagnostics separately report the
solver's convergence flag, feasible-iterate acceptance, residual, iterations and
runtime. A rejected iterate retains the last applied command. Desktop runtime
is not silently charged to the plant clock and is not Pi real-time evidence.

The campaign can explicitly choose `solver='rti'`: one condensed Gauss–Newton
SQP update per control period. The exact same nonlinear delayed actuator model
is rolled forward; analytic state/input/history Jacobians propagate sensitivities
to60 planned-command variables. The positive semidefinite Gauss–Newton Hessian
plus fixed regularization defines a convex QP solved by OSQP. Its affine
constraints include individual input/rate bounds, a fixed trust box, linearized
coupled thrust/torque bounds and predicted nonnegative height/45-degree tilt.
The proposed step is checked by the original nonlinear rollout with at most
four line-search fractions1/0.5/0.25/0.125. Acceptance requires actual input and
predicted nodal constraints within5e-4 plus a nonincreasing nonlinear cost.
Infeasible/rejected steps retain the previous command and are counted. One
accepted SQP update is not convergence of the nonconvex MPC problem, and nodal
feasibility is not a continuous-time robustness or safety guarantee.

This is a new independent sequential-QP implementation, not SCvx with a cited
convergence theorem or the paper authors' real-time solver. The algorithmic
motivation is consistent with fast nonlinear MPC using QP subproblems; see the
[PolyMPC overview](https://polympc.readthedocs.io/en/latest/overview.html) and
[OSQP's convex-QP problem definition](https://osqp.org/docs/solver/index.html).
Cold optimizer smoke on the laptop gave about0.20s graph construction and
26–27ms per RTI update for the small declared hover example, compared with
roughly2s for the converged direct NLP. These are implementation smoke timings,
not campaign recovery results or Pi deadlines.

## How available calibration is exploited

The normalized motor commands pass through the exact existing cubic
two-command thrust/torque map. Loaded reference voltage is interpolated
bilinearly from the original121 dwell voltages, then the existing measured
1.898355422N/V thrust slope is applied. The interpolation reproduces the old
voltage model numerically, including the expanded calibrated PWM domain.
**The slope itself was measured only at1850/1850us**; using it elsewhere or for
the replacement motors remains a physical-model hypothesis. Torque is not
voltage-corrected because those measurements do not exist. The predictor uses
the frozen observed origin voltage; it does not predict additional sag from
the larger future current demand.

Different command delays are represented explicitly: nominal13ms transport
for motor commands and43ms combined transport/servo delay for ring commands.
Each prediction interval is split at the fractional-delay transition times,
then integrated with steps no larger than2ms. Ring updates use the archived
speed-then-angle integration and its rate/angle clipping; motor updates use
the archived first-order recursion. The rigid body is RK4-integrated with the
achieved ring/thrust/torque and ring-reaction acceleration. Earlier prefix
commands are resampled into prediction-interval history; subinterval changes
in the actual100Hz prefix are an initialization approximation, not new sensed
actuator information.

## Hidden-state and disturbance initialization

`CommandObserver` reconstructs the actuator state from only the known nominal
model and past issued commands at up-to2ms integration. It never copies the
simulation plant's latent ring or motor state. Measured pose/velocity/rates
correct the rigid-body part at each observation. An optional slow constant
aggregate wrench update uses the difference between the previous model
prediction and the current measured velocity/angular-rate increment. The force
and moment estimates are bounded and kept constant within each MPC horizon.

The force is world-fixed and the moment body-fixed. This is an aggregate
residual, not identified wind, CG or a physical hand-force measurement. It can
also contain timing/model errors and prefix hand contact. Disabling that update
is an explicit mechanism comparison; zeroing it with privileged knowledge of a
future hand release is not permitted. The direct NMPC has no concurrent PID
integral, so it does not introduce a second direct torque integral beside the
existing PID. Its estimated physical actuators and wrench are nominal beliefs,
not the true selected plant hypothesis's lever multiplier or external load.

At handover the latest applied command and current observed rigid state are
synchronized while latent actuator/wrench estimates retain their causal prefix.
The first optimized command-angle change uses the actual elapsed handover
interval. Subsequent updates use the40ms solve interval. This does not change
the vehicle's operating controller or its stop conditions.

## Checks completed before campaign use

Seven focused tests cover: exact symbolic voltage-correction parity over the
expanded motor domain;2ms full actuator/body-step parity with the archived
plant to1e-12; rate/angle stop projection; separate motor/ring delay response;
command-only observer ownership/no oracle disturbance supply; first RTI
feasibility/cost descent/actual handover-slew and sample hold; and full condensed
state/residual sensitivities against finite differences. These checks
establish implementation consistency, not predictive validation of the real
vehicle or suitability for free flight.

The complete predictor is intentionally richer than the paper nominal models.
If it does not improve recovery, the result can distinguish useful physical
information from remaining estimator/model/optimizer limitations. The same
capacity, sensor boundary and initial history must be used by all comparators.
Known calibration must not be withheld from a nominal comparator merely to make
this extension appear superior.
