# Controller comparison with archived flight limits

The November 14 follow-up uses the archived U139 limits. The thrust request cap is
1.25 times vehicle weight (14.39 N), individual motor commands are capped at 0.90
(1900 µs), and inner/outer gimbal command angles are −6.98° to +6.46° and
−6.86° to +6.77°. The plant retains the earlier loaded-voltage hypothesis,
command-history initialization and three correlated effective-moment hypotheses.
The archived controller retains its 8° GPS lean magnitude and 3°/s slew limits.
The research controllers share the fixed earlier gain selection and receive ideal
simulated feedback after initialization. The archived control modes and the
reconstructed U139 states differ from a prospective Pi test.

## Predictive control and LQR

The timer covers observer, controller and final command mapping. A solve update
is compared with its configured 20 ms or 40 ms period. The other samples are
checked against the 10 ms control update interval. Counts and timing distributions
are recorded separately. The 20 ms common-latency sensitivity holds the previous
output until a computed result becomes available and permits one solve in flight.
The second latency sensitivity uses each method's pooled primary desktop p95
solve-update time, rounded up to the 10 ms grid. This fixed delay is a stress
condition derived after profiling. It gives neither a distribution of deadlines
on the Pi nor a model of ROS scheduling. The allocator's gimbal/thrust/motor
command limits remain in force while the plant models ring motion and lag.

Mean primary RMS and domain exits over two U139 small disturbances and three
model hypotheses follow. The short strong-event window was run separately.

| Controller | XY, m | Height, m | Tilt, ° | Exits |
|---|---:|---:|---:|---:|
| Cascaded PI | 0.913 | 0.0028 | 3.157 | 0/6 |
| Hover LQR | 0.902 | 0.0028 | 3.074 | 0/6 |
| Hover LQR + ESO | 0.894 | 0.0028 | 2.912 | 0/6 |
| Linear MPC + ESO, immediate command | 0.901 | 0.0028 | 2.875 | 0/6 |
| Linear MPC + ESO, common 20 ms latency | 0.901 | 0.0028 | 2.875 | 0/6 |
| Linsen direct NMPC, immediate command | 1.440 | 0.460 | 21.123 | 3/6 |
| Spannagl outer NMPC, immediate command | 1.024 | 0.161 | 6.933 | 0/6 |
| Actuator-aware RTI, immediate command | 1.112 | 0.126 | 11.936 | 2/6 |

The historical bounds remove the XY improvement previously seen with Spannagl
under expanded limits. On immediate-command primary traces, 98 of 712 Linsen
solve updates exceeded 20 ms and 450 of 450 Spannagl solve updates exceeded
40 ms. Linear MPC exceeded 20 ms in 8 of 900 solves. At the desktop-derived
latencies of 10/100/140/60 ms for linear MPC/Linsen/Spannagl/RTI respectively,
exits were 0/6, 6/6, 2/6 and 6/6. All methods finished the separate 0.549 s
censored strong-event window. That duration cannot establish recovery.

LQR uses the nominal hover model with 18 states. The eight physical states
describe lateral attitude and rates, ring positions and ring rates. The other
ten are two axes of command history across five samples for 43 ms nominal delay.
The gain is fixed at hover, uses the linear MPC stage and effort weight scales,
and has a nominal discrete closed-loop pole radius of 0.933. Both LQR variants
retain the existing outer loops, axial control and common allocator. The ESO
variant uses the estimated angular-acceleration residual in its trim. The ring
command is clipped and the modeled ring obeys its physical rate limit. LQR
performs no online constraint prediction. The timing counts in its traces refer
to gain evaluations and do not indicate online optimization. Mean branch p99
full update was about 1.9 ms for LQR and 12.8 ms for linear MPC with ESO. These
values are desktop observations from the respective runs.

## Tracking and guidance

Horizontal feedforward enters before the combined lean-angle and slew bounds.
The directional anti-windup calculation includes any residual introduced by
that limiting. The archived attitude-priority gate is retained. Vertical
velocity enters before its speed cap and acceleration enters before the thrust
limits. Across the 83 historical-limit D/E/E18 traces, the recorded horizontal
lean changed at no more than 3°/s, to floating-point precision.

The nine repeated-move queries per method give 0.56344 m XY RMS for feedback,
0.19019 m with known trajectory velocity and acceleration, and 0.18195 m after
ILC. ILC adds 4.33% (8.24 mm) over the same feedforward. The corrected
expanded-limit D comparison gives the same scores to five decimal places.
In the 8 s horizontal transfer, the smooth path gives 0.210 m RMS versus
0.256 m and 0.313 m for the adapted Linsen and Spannagl paths. At the 18 s
speed-feasible descent duration, all three give 0.138–0.139 m horizontal
RMS. The modeled descent ends above the floor. No touchdown model or
independent height measurement supports a landing claim.

## Paper decision

The evidence favors loaded actuator identification and recovery within the
vehicle's available authority. Compare the flown cascade, a matched observer
version, and delay-augmented LQR with the same observer. Include nominal
constrained linear MPC if the study tests a regime in which its predicted
constraints should matter. Compare peak tilt, height loss, saturation duration,
position recovery and deadline tail on held-out physical runs. Direct nonlinear
MPC, ILC and guidance can remain sensitivity results unless prospective evidence
shows an advantage over the corresponding strong baseline.

The new runs total 253 branches, including 65 expanded-limit sensitivity
branches and 14 LQR branches. These are correlated retrospective simulations.
The run receipts verified 70 production files, and the focused software suite
passed 144 checks. Source locks, declarations, metrics and traces are in the
[campaign output](../../../out/attitude_learning/sequential_campaign_20261114/).
The [commands](README.md) reproduce the corrected comparisons with new output
directories or preserved stage snapshots.
