# Linsen / Spannagl equation-level transfer study

2026-11-10. **Keep the archived PID reference; neither transferred controller is qualified as an overall replacement.** This study changes no flight control, deployment or hardware. Source preservation is recorded in [verification.json](../../../out/attitude_learning/paper_reproduction/verification.json).

Spannagl's NMPC-over-PID has a useful conditional advantage: baseline-plant late-origin XY RMS improves **17.1%**, from 0.932 to 0.773 m. Across all three competing plant hypotheses it improves XY in **5/6** late-origin branches, but the worst branch worsens **96.3%**. Height and tilt cost increase. Linsen's direct NMPC is substantially more fragile on these uncertain actuator/torque models.

## Locked validation result

Two physical small pushes × three correlated model hypotheses, with one conservative later origin per push. Failed remaining time receives 3 m XY, 1 m height and45° tilt penalties; exits are counted separately. These are conditional counterfactual simulations, not six independent flight tests.

| Method | XY RMS m | Height RMS m | Tilt RMS deg | Domain exits /6 |
|---|---:|---:|---:|---:|
| PID (archived U139) | 0.960 | 0.003 | 3.38 | 0/6 |
| Linsen NMPC | 1.449 | 0.464 | 21.26 | 3/6 |
| Spannagl NMPC + PID | 0.970 | 0.135 | 6.28 | 0/6 |

The six release-origin sensitivity branches add additional failures: Linsen 3/6, Spannagl 1/6, PID 0/6. Full per-branch metrics and traces are retained, including negative results.

At the nominal model, Spannagl trades XY 0.932→0.773m against height RMS 0.0028→0.0306m and vertical tilt RMS 2.92→4.58°. In the effective-half-lever hypothesis, the second push's Spannagl response has large XY/height error even without a45° domain exit. This prevents selection based only on the nominal positive result.

The strong-push comparison is censored at ARM96.75s: only0.5494s after the chosen initial state, with roughly2.60m/s horizontal speed and0.574m initial relative height. None establishes recovery. Linsen frequently fails its NLP and retains earlier commands in this window; numerical overlap with PID is not successful nonlinear control. Domain survival to a short endpoint is not landing or recovery evidence.

## What was implemented faithfully, and what was adapted

**Linsen:** direct actuator NMPC, full13-state quaternion Newton–Euler model plus two command-angle integrators, exact coupled thrust/moment geometry, degree6 CGL,2s horizon/50Hz, input/rate/motor constraints, CARE terminal cost, and21-state augmented EKF. Separate energy/free-time guidance uses two degree7 CGL segments. Detailed equation/source correspondence: [LINSEN_FIDELITY.md](LINSEN_FIDELITY.md).

**Spannagl:**16-state nonlinear outer MPC including body thrust lag, nine constant offsets,25Hz RK4, thrust pyramid and offset-free cost, retaining the common archived attitude PID. Separate30-node free-time guidance uses thrust-rate input and endpoint/corridor constraints. Detailed correspondence: [SPANNAGL_FIDELITY.md](SPANNAGL_FIDELITY.md).

Both are **nonlinear programs** here. They are not relabelled convex QPs/SOCPs. CasADi/IPOPT replaces PolyMPC SQP and FORCESPRO. The unavailable original revision and unreported numerical settings prevent a bit-exact author flight-software reproduction. Spannagl's q_sp extraction is especially underspecified: the development-only lookahead sweep selects0.5s, implemented at the nearest40ms stage (0.48s). Its outer model does not include our complete slow inner PID dynamics. Linsen follows the paper's upright-quaternion penalty where the accessible copy has a conflicting componentwise-subtraction implementation.

## Separation and data use

Development used two U135 measured attitude/rate origins (61.3508/84.0467s), with measured past commands and standardized position `[0,0,.8]`, velocity zero. This is **synthetic recovery initialized with measured attitude/rate**, not U135 position validation. Eight fixed candidates produce16 development branches: Linsen effort scales0.5/1/2 and Spannagl lookaheads0.04/0.12/0.24/0.5/1s. The selected values and source hashes were frozen before45 U139 branches. No U139 response was used to select these new controller parameters.

All historical flights were previously inspected; the existing model residual/lever hypotheses were partly fitted on U139push1. Consequently this is a retrospective controller holdout and physical-model sensitivity study, **not blind flight validation or an independently validated plant**. Origins/models of the same hand push are correlated. Feedback after each origin uses only simulated state; future recorded actuator/target/throttle/voltage sequences are excluded. A future-data poisoning test covers this boundary.

The shared plant preserves the archived full inertia, motor map, real asymmetric gimbal endpoints, servo/motor dynamics, ring reaction and transport delay. The baseline is the November6 U139 controller, not later live November10 navigation changes. Simulation advances at100Hz with2ms physical integration, sharing the same initial actuator queues. Voltage/RC are frozen at origin. Ground clearance uses estimated ground and rigid leg geometry; no contact/range-sensor model is claimed. Measurement feedback is ideal after initialization; GPS/attitude noise robustness remains untested.

| Vehicle/data information | Linsen | Spannagl | Limitation |
|---|---|---|---|
| Measured mass, full inertia, lever/known lateral CG | Direct rigid-body prediction | Direct rigid-body prediction | Historical calibrated geometry, not a new CG measurement |
| Coupled motor map and asymmetric gimbal range | Inside motor feasibility and inverse | Common inner allocator; conservative symmetric outer pyramid | Replaced motors' dynamic map not newly measured |
| Servo delay/resonance/ring reaction | Present in plant, absent nominal MPC | Present in plant, only scalar thrust lag in MPC | Largest unexploited measured dynamic structure |
| Actual thrust/voltage domain | Real prefix nominal map; EKF thrust scale; frozen actual voltage in plant | Real prefix; thrust-state/acceleration-offset estimate; frozen voltage in plant | Neither implements explicit measured-voltage feedforward; production voltage compensation stays unchanged |
| Real attitude, rate, XY, height and velocity | Full state plus past-only observer | Full state plus past-only offset filter | No servo/RPM feedback or oracle load supplied |
| Existing PID integral | Direct MPC replaces inner loop in simulation | Preserved; offsets affect outer prediction, no extra direct torque integrator | Outer offset/inner integral interaction still needs qualification |

## Mechanism, computation and paper decision

The primary comparison applies each computed command without charging its wall time to physical evolution. Desktop concurrent p99 update times can exceed20/40ms, especially on difficult NLPs. This is an ideal-compute control-law assay, not Pi real-time certification. [diagnostics/manifest.json](../../../out/attitude_learning/paper_reproduction/diagnostics/manifest.json) defines separate post-hoc instant-actuator, observer-off and added-command-delay checks; these do not change selection and cannot be counted as fresh heldout tests.

The post-hoc checks separate useful mechanisms. Removing actuator dynamics reduces Linsen baseline-plant mean cost from4.004 to2.828, but does not remove its height tradeoff. Turning its observer off causes a45° exit in the second push, so the observer is not simply a harmful extra term. Adding20ms command latency to Linsen or80ms to Spannagl causes a second-push domain exit; Spannagl with40ms extra latency remains comparable in these two baseline-model cases. These interventions support latency/model sensitivity, not a unique diagnosis of the real aircraft or a hardware improvement claim.

The defensible research direction is **preserving attitude/height recovery margin while exploiting predictive XY control under hidden servo-state and moment-effectiveness uncertainty**. The positive nominal Spannagl result identifies room for improvement; the shifted-model failure identifies the mechanism that a proposed method must address. Generic onboard optimization, force/moment coupling and disturbance-offset estimation already appear in both papers and are not new contributions.

Before claiming a paper contribution, compare an actuator-augmented nominal predictor against an uncertainty-aware version, the full transplanted methods and the unchanged tuned PID, with the same known maps, compute budget and constraints. Required prospective evidence is loaded command-to-body response and repeated released disturbances across battery/payload conditions. Existing data cannot identify servo state, CG and load uniquely. A robust QP/SOCP or sequential-convex implementation is a candidate implementation tool; merely using that solver is not novelty. These results do not yet justify a free-flight replacement of PID.

## Verification and mistakes retained

Twenty-seven mathematical/integration/causality checks passed before the locked rerun. The first16 development outputs were invalidated because previous-command/fallback synchronization after the observer prefix was incomplete. They are preserved in `invalid_prefix_sync/`; the same candidate grid was rerun before any U139 validation. Coordinate/order, quaternion-heading and known-CG mismatches found during independent review were fixed before the lock. No validation-driven gain change was made.

Sources: [Linsen ICRA2022 original manuscript](https://infoscience.epfl.ch/bitstreams/ad287a78-7931-46c9-8028-1e541a1e3a40/download), [pinned non-author source copy](https://github.com/junwoo091400/tvc_drone/tree/da996af336ad7875bd16970225b32ba2cec84fec), [Spannagl IROS2021 original paper](https://arxiv.org/abs/2103.04709). Consult the two fidelity records for precise source depth and adaptations.

Post-hoc diagnostic means (two late origins, baseline plant only; same fixed controllers):

| Method / intervention | Common-goal cost | XY RMS m | Height RMS m | Tilt RMS deg |
|---|---:|---:|---:|---:|
| Linsen NMPC / extra_delay_20ms | 78.224 | 1.439 | 0.523 | 22.09 |
| Linsen NMPC / instant_actuation | 2.828 | 0.669 | 0.102 | 6.57 |
| Linsen NMPC / observer_off | 70.095 | 1.292 | 0.372 | 19.52 |
| PID (archived U139) / instant_actuation | 4.078 | 0.933 | 0.003 | 2.92 |
| Spannagl NMPC + PID / extra_delay_40ms | 2.871 | 0.747 | 0.038 | 5.72 |
| Spannagl NMPC + PID / extra_delay_80ms | 63.684 | 1.289 | 0.308 | 16.02 |
| Spannagl NMPC + PID / instant_actuation | 2.981 | 0.783 | 0.033 | 4.40 |
| Spannagl NMPC + PID / observer_off | 3.511 | 0.867 | 0.069 | 4.59 |
