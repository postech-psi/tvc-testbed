# Spannagl reconstruction and explicit limits

Source: Lukas Spannagl et al., [Design, Optimal Guidance and Control of a Low-cost Re-usable Electric Model Rocket](https://arxiv.org/pdf/2103.04709), IROS 2021, DOI [10.1109/IROS51168.2021.9636430](https://doi.org/10.1109/IROS51168.2021.9636430). Read all eight pages, with equations 1–12 and Figure 3 used to establish the implementation contract. The retrieved arXiv v1 PDF has SHA-256 `d532df2b69b7cae5f8a9e0b62f86ef6d69151db04814487ef137e2045fcade66` and is retained under `out/attitude_learning/research_selection/literature/`.

The implementation is an equation-level reconstruction adapted to this vehicle. It is not the authors' flight software or an exact numerical replication. The paper does not publish enough numerical settings to make that stronger claim. No author implementation was identified in the paper or the targeted public search. In particular, a generic public SCvx rocket repository is not treated as EmboRockETH software.

## Implemented structure

`spannagl.py` contains two independently callable optimizers. `solve_guidance` transcribes equation 1 with 30 nodes and forward Euler, free final time, thrust-rate input, integrated thrust magnitude/rate/speed-slack cost, endpoint tolerances, thrust bounds, velocity slack, inertial thrust-direction cone, and the ascent or descent corridor. Its optional `transfer` phase disables both corridors for horizontal tests and is explicitly an adaptation. This guidance formulation remains nonlinear: free time, the positive thrust lower bound when selected, and the nonlinear direction constraints have not been relabelled as a convex SOCP.

`SpannaglMPC` transcribes equations 2–8. Its 16 states are position, velocity, quaternion, body angular velocity and body thrust vector. Its three inputs are desired body thrust. The model couples lateral force to moment through the same physical lever arm and retains the gyroscopic term and first-order thrust lag. Four RK4 substeps integrate each 40 ms interval. The prediction keeps nine estimated offsets constant. The input pyramid and its maximum-thrust inscription follow equations 5–6. The objective penalizes position, offset-corrected velocity, lateral angular velocity, and thrust/input deviation from the offset-corrected equilibrium; the terminal term penalizes position. There are no additional state constraints in this paper reconstruction.

The world/body convention is transformed from the paper's thrust-along-x coordinates to our thrust-along-z coordinates by a right-handed cyclic permutation. Quaternions are stored wxyz. `symbolic_dynamics` uses the same force/torque sign as the archived physical model. The observer's past-command body-force conversion uses the actual sequential ring map, including both cosine factors in their proper axes. An independent frame test compares it with the shared model.

## Port choices not specified by the publication

| Item | What this reconstruction does | Consequence |
|---|---|---|
| Numerical optimizer | CasADi automatic differentiation and IPOPT, replacing FORCESPRO | NLP equations are reproduced; original iteration counts, timing and numerical behavior are not |
| Horizon and cost values | Explicit configuration; initial candidate N=25 at 40 ms, all weights visible in source | The paper states N and weighting matrices symbolically but does not report their flight values; development selection is required |
| MPC-to-attitude interface | Sends a predicted quaternion at a fixed lookahead and the first optimized axial thrust; lookahead candidates 40/120/240/500/1000 ms are development-only choices | Figure 3 specifies q_sp and T_x, but the paper does not say which predicted attitude is dispatched; this is the largest unresolved interface fidelity limitation |
| Inner loop | Common archived vehicle attitude/rate PID and allocator at the actual simulated sample cadence | This preserves the requested PID baseline and hardware port; the paper's 250 Hz attitude/1 kHz rate implementation is not recreated |
| Mass, inertia, pivot/CG offset, lag and limits | Our archived measured/configured values supplied by `common.make_spec`; the full known lateral pivot offset is retained in prediction and equilibrium | Paper hardware numbers are not imported into our plant; its purely axial arm is extended to our known geometry |
| Gimbal asymmetry | Symmetric inner/outer travel uses the smaller absolute measured endpoint in each axis | This is conservative relative to the actual asymmetric limits; rectangular pyramid corners are checked against the real sequential ring geometry |
| Thrust equilibrium | Solve the physical lateral torque cancellation after the coordinate transform | The printed equation 9 has a lateral sign inconsistent with equations 2 and 10; reproducing that sign literally would add the same moment rather than cancel it |
| State/disturbance estimation | A joint augmented continuous/discrete EKF predicts the 16 states and nine constant offsets, then measures p/v/q/omega | The paper describes separate EKF and CT-DT Kalman blocks and assumes direct acceleration/angular-acceleration information. Its measurement matrices and covariances are not supplied; our estimator only consumes signals available in the stated information boundary |
| Observation noise and offset process noise | Explicit numerical configuration and Joseph covariance update | These are reconstruction choices, not identified author parameters or verified real sensor covariances |
| Infeasible/failed NLP | Retain the previous output and count each failure | This simulation fallback is documented; the paper does not specify its failure policy |

The body thrust equation excludes a separate propeller differential torque, as equation 2 does. The common inner PID can damp axial rotation, but the outer prediction has no axial-moment command. This is different from Linsen's four-input direct-actuator NMPC.

The nine observer offsets are `dv`, `da` and `dalpha`, with units m/s, m/s² and rad/s². Only past command and current observations are supplied. Neither simulated true gimbal angles nor true applied disturbances are supplied. The estimated angular disturbance changes the MPC prediction and its input-equilibrium cost; it is not added as a second torque correction beside the inner PID integral. Thrust hidden-state estimates account for the commanded first-order lag, not the unknown true loaded servo state.

## What the comparison can establish

Fixed-target recovery uses the same constant position/height target for all controllers, matching the paper's indoor position-controller experiment without guidance. It tests the transferred tracking architecture, not powered-descent success. The separate guidance smoke verifies that equation 1 is implemented and numerically feasible for a declared scenario; it does not validate touchdown or a full descent pipeline.

The full plant retains actuator lag, delay, ring reaction and the three competing previously frozen wrench/model explanations. These are absent or simplified in the nominal MPC. Performance across those branches measures transfer sensitivity, not independent experimental replication. Measured initial state and causal prefix initialization do not make simulated future response new flight evidence. The retrospective U139 evaluation has been seen historically; no blind-data claim is appropriate.

No production file, deployment, flight gain, network setting, Pixhawk parameter or actuator command is changed by this module. Solver wall times are desktop profiling, not Raspberry Pi deadlines.
