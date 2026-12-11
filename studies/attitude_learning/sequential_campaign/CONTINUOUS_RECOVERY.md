# Continuous recovery, tracking, and changing mass

## Braking from the worked example

The simulated initial attitude is +3° body-x tilt, with −10°/s about body x.
The outer ring and its command history start 4° above the calculated hover
trim, ring rate is zero, and thrust starts at vehicle weight. The PI starts
with zero lateral integral and the stated restoring filter memory. The
actuator-aware controllers start with that declared command history and a
consistent observer state. Linear MPC has a fixed 10 ms compute latency.
The four attitude controllers see the same modeled actuator bounds, hover
thrust, 13 ms transport and 30 ms servo dead time. Timing is a model result.
The position and altitude outer loops are held out of this isolated example.

| Method | Command crosses trim | Ring crosses trim | First positive body acceleration while returning | Rate at first upright sample | Opposite tilt peak |
|---|---:|---:|---:|---:|---:|
| PI | 70 ms | 130 ms | 150 ms | −22.51°/s | 2.01° |
| PI + ESO | 60 ms | 130 ms | 140 ms | −18.87°/s | 1.23° |
| LQR + ESO | 0 ms | 80 ms | 50 ms | −3.30°/s | 0.16° |
| Linear MPC + ESO | 30 ms | 90 ms | 60 ms | −3.41°/s | 0.14° |

Body acceleration is the change in simulated gyro rate over the preceding
10 ms. The first positive interval can be brief. The modeled reaction of
the moving gimbal stack can start slowing the body before the ring crosses
its static trim. Loaded ring dynamics and reaction need independent measurement
before these millisecond values can describe the vehicle.

## Continuous disturbances and planned trajectories

Each controller carries its state, integrators, estimator, and actuator history
through the whole sequence. The first two sequences apply eight force/moment
pulses, changing direction and scaling from 0.2 to 3.8 times a reference pulse.
The second changes order, adds 20 ms of plant ring delay, reduces the nominal
moment lever to 82%, and uses the corresponding archived bias hypothesis.
All ten methods finish both sequences. The score counts a return to within
0.25 m XY, 0.10 m height, 0.15 m/s XY, 0.10 m/s vertical speed, and 5° tilt for
0.5 s before the next pulse. XY error can exceed a practical flight area while
the vehicle remains upright.

The post-hoc severe sequences vary pulse width from 0.08 to 0.65 s and start at
0.85 m with a 1.2 m height target. The first pulse arrives after 4 s. The last
three scheduled pulses are censored by earlier failure.
Every method crosses 45° during pulse five in both model conditions. Every
method also crosses the 2 m XY containment marker before that. As the sequence
carries its history, these events are not independent samples and the result
does not identify a standalone force threshold or a frequency response.

The separate swept-sine disturbance runs continuously from 0.15 to 3 Hz
with quadrature force/moment components. Every controller breaches 2 m in
both model conditions. Linear MPC also crosses 45° in the uncertain case at
9.09 s, around 0.77 Hz on the input sweep. INDI holds the lowest tilt in the
two chirps, but even its nominal XY RMS is 2.15 m. These are transient,
nonlinear closed-loop trajectories. The time-frequency axis describes the
input and gives no linear gain or phase estimate.

The tracking tests run a figure eight with height modulation, a rising helix,
a three-axis multisine path, and a faster figure eight with two disturbances,
lower voltage, 20 ms added delay, and reduced effectiveness. The same archived
outer loops and bounded reference feedforward are used across methods. Peak
reference XY speeds are 0.533, 0.278, 0.547 and 0.738 m/s respectively. Three
paths deliberately request motion above the archived 0.5 m/s velocity target
cap during part of the maneuver. That is a useful tracking stress condition,
not a feasibility claim.

| Method | Ramp XY RMS (m) | Reordered XY RMS (m) | Figure eight | Helix | Multisine | Stressed figure eight |
|---|---:|---:|---:|---:|---:|---:|
| PI | 1.095 | 2.022 | .057 | .026 | .572 | .386 |
| PI + ESO | 1.467 | 2.235 | .060 | .029 | .542 | .326 |
| LQR + ESO | .575 | .551 | .059 | .055 | .068 | 1.195 |
| Linear MPC + ESO | 1.318 | .611 | .059 | .055 | .067 | 1.056 |
| INDI | .711 | .605 | .204 | .194 | .610 | .793 |
| RLS trim/effectiveness | 2.000 | 4.695 | .060 | .028 | .540 | .466 |
| Constant composite | 1.642 | 2.604 | .076 | .054 | .542 | .298 |
| Physics composite | 1.838 | 2.959 | .095 | .078 | .542 | .280 |
| Linear-feature composite | 3.522 | 59.039 | .061 | .030 | .544 | 29.820 |
| DAIML composite | 1.915 | 31.892 | .076 | .053 | .543 | .704 |

All tracking cases finish the angle/clearance domain check. Large XY errors
show that domain completion alone can be misleading. LQR + ESO had the
lowest XY RMS in both moderate hover sequences. INDI met the joint recovery
criterion on seven of eight reordered pulses versus six for LQR + ESO.
On the stressed figure eight, physics/constant composite and PI + ESO
tracked better than the two delay-aware linear controllers. The result is
task-dependent. A common excitation and uncertainty protocol is needed
before claiming general robustness.

These runs cover the available ESO, INDI, structured RLS, and constant,
physics-feature, linear-feature and DAIML composite controllers. The
learned representation is frozen from the earlier campaign. An additional
18-branch comparison tested a fast estimator with a separately filtered
compensation channel, and linear and RBF kernel residuals blended into the
same bounded bias channel. The filter variant uses the L1 design intuition
without reproducing L1Quad or its guarantee. The residual predictors fit 14
earlier synthetic tasks and scored on four whole held-out synthetic tasks.
Their residual RMSE was 0.448 and 0.528 rad/s² versus 0.739 at zero
prediction. Neither beat LQR + ESO on both hover sequences or PI + ESO on
the stressed figure eight. A published
architecture such as full L1Quad, adaptive NMPC, GP-MPC, or rapid learned
policy adaptation would require a separate TVC implementation and matched
inputs. ILC from the earlier repeated task is not a surprise-push controller.

## Mass schedule and physical transfer

The software-only case deliberately ramps the altitude controller's mass
belief while the simulated vehicle mass stays 1.174 kg. This tests a mass
model mismatch. Separate simulations lose 0.16 or 0.18 kg from an axial or
off-axis point payload. The plant mass, CG, and inertia tensor change
together using the parallel-axis theorem. The same absolute actuator
limits apply throughout. The altitude mass schedule changes the vertical
force calculation only. It does not schedule lateral inertia gains.

Four training episodes per source precede evaluation. The first source
provides scheduled software labels on a fixed-mass plant. The second uses
simulated actual changing mass as a training label. The linear and small
neural models predict a mass residual from past/current thrust proxy and
vertical motion. The vertical RLS baseline estimates inverse mass from
the same causal signals. All learners affect the same altitude PI.

| PI altitude mass estimator | Axial drain mass RMSE | Off-axis drain mass RMSE |
|---|---:|---:|
| Fixed full-payload belief | 92 g | 104 g |
| Software-label linear model | 141 g | 152 g |
| Software-label neural model | 125 g | 142 g |
| Causal vertical RLS | 9 g | 11 g |
| Linear model trained on simulated real mass change | 3 g | 3 g |
| Neural model trained on simulated real mass change | 4 g | 5 g |

For PI, the off-axis test height RMS stays around 3.3–3.4 cm across these
methods despite the different mass errors. The vertical PI already rejects
much of the slowly changing weight. The thrust estimator uses the same
actuator modeling family as the simulated plant, so the mass accuracy is
an optimistic estimate. Actual water motion, drain reaction, variable-mass
momentum flux and slosh are absent. The result represents instantaneous
rigid-property changes, not a water-propulsion simulation.

The ±6% delivered-thrust sensitivity makes this dependence explicit. With
6% more thrust than estimated, the RLS, linear and neural mass estimates are
biased by about 67–71 g RMS during the drain. With 6% less thrust, all five
vertical strategies in each wet case reach the clearance boundary before the
drain begins. That is a modeled wet-hover authority problem, and the mass
estimates in those cases have no scored drain interval.

A physical transfer experiment could start with weighed dry/full and
intermediate fills and independently measure mass flow on a stationary
fixture. Measure wet/dry CG and inertia, tank position, and any outlet force.
Record voltage, actual ring angles and thrust or an independently checked
thrust estimate. Include fixed-ballast runs and a separate drain profile so
the paper can distinguish mass adaptation from thrust-map error and from
fluid motion. A slowly discharged payload isolates parameter variation.
Propellant thrust and open-system effects require their own model.

## Reproduce

```text
python -m studies.attitude_learning.sequential_campaign.continuous_campaign flight
python -m studies.attitude_learning.sequential_campaign.continuous_campaign mass
python -m studies.attitude_learning.sequential_campaign.stress_sequence
python -m studies.attitude_learning.sequential_campaign.stress_sequence --chirp
python -m studies.attitude_learning.sequential_campaign.mass_sensitivity
python -m studies.attitude_learning.sequential_campaign.adaptive_extension
python -m studies.attitude_learning.sequential_campaign.benchmark_plots
python -m pytest studies/attitude_learning/sequential_campaign -q
```

The [output folder](../../../out/attitude_learning/sequential_campaign_20261114/continuous_recovery_20261114/)
contains 181 evaluation traces, eight mass training traces, source snapshots,
timing and event CSVs, and figures. These are retrospective model experiments.
The test harness assumes ideal state feedback and uses historical limits and
the calibrated-model actuator chain. It has no hardware entry point.

The first chirp batch was rejected by the source guard because the shared
benchmark gained the optional thrust-map scale during the run. It is preserved
in `invalid_chirp_source_changed`; the results above use a complete rerun
from fixed sources. An initial thrust-transfer run exposed a list/array
conversion error when reloading the neural weights. The accepted rerun
converts the saved weights to arrays and includes all 20 cases. These fixes
did not change the existing flight and mass output files.
