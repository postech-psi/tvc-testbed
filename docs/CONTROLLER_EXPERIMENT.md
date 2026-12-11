# Controller comparison on the TVC vehicle

## 2026-12-09 gym campaign: XZ ascent, fan crossing and landing

**Latest team brief.** The main experiment is a vertical-plane XZ trajectory: take
off, climb and translate, cross a fan-generated wind field, brake and descend, land.
Compare disturbance rejection and trajectory tracking with changed CG. Static and
dynamic CG are separate conditions. The gym has no motion-capture system; cameras
and GoPro recording appear available. A moving-ballast mechanism and a real-time
indoor pose link have not been established. This campaign refines the recovery
question below and supersedes its generic braking-only main-test priority.

**Main question:** under measured CG changes and a fixed wind field, how well does
a servo-gimballed TVC vehicle follow the same time-parameterized XZ ascent/landing
reference while retaining attitude, vertical-force and actuator authority?

This is a proposed protocol. Existing physical stages, limits and same-session
authorizations in [FLIGHT_TEST.md](FLIGHT_TEST.md) apply; no physical values below
are an instruction to execute an unqualified maneuver.

### Geometry and reference

- Fix a ground world frame: X is the planned forward direction, Z is up, Y is out
  of the intended plane. The desired Y is constant. Keep full 6-DOF stabilization
  and log Y motion and rotation about the thrust axis; a planar reference does not
  mechanically constrain the real vehicle to 2D.
- Choose a fixed body reference point tied to the marker/IMU frame for trajectory
  scoring. Moving CG must not silently move the point whose error is scored.
  If CG motion is analyzed, reconstruct it separately from body pose and measured
  ballast position. Calibrate the floor and record body/feet geometry for landing.
- Use three continuous reference phases: vertical rise to a qualified airborne
  baseline; an XZ climb/transfer/descent arc; vertical final descent at the landing
  X. Insert an explicit pre-mission settle only if it is common to all methods.
  Keep X/Z reference position, velocity and acceleration continuous at joins.
  Log the planned and applied reference and any pause/refusal/intervention.
- A dimensionless design shape is `x/L=s(u)`,
  `z/H=a+4*(1-a)*s(u)*(1-s(u))`, with `a=0.25` only for the schematic and
  `s(u)=10u^3-15u^4+6u^5` during the transfer phase. Vertical entry/exit use the
  same smooth blend. L, H, phase times, a and all dynamic limits await site,
  measurement and actuator-feasibility qualification; this is not a flown reference.
- Position the fan outside the flight/landing corridor, with its mean wind in XZ.
  Map the actual flow first, then choose a reference intersection during the
  descent/braking part of the arc. A shaded region on a drawing is not a measured
  rectangular gust. Account for upstream flow, jet spreading, walls/floor and any
  unintended second crossing. Freeze fan geometry and the reference before comparison.
- During trajectory tracking, permit the controller's necessary lean and evaluate
  its feasible attitude target plus actual tilt. Upright attitude is a terminal
  requirement, not a simultaneous hard zero-tilt requirement throughout a windy path.
  In this repository XZ tilt is not automatically `pitch_deg`: report the world
  thrust-axis angle `theta_XZ=atan2((R e_z).x,(R e_z).z)` and its sign convention.

[Proposed geometry and CG timing](../out/gym_xz_design_20261209/gym_xz_experiment_schematic.png)
are illustrative and normalized, not measured flight data.

### Guidance and the common time reference

The first campaign needs a small guidance/mission layer, not an online optimal
guidance research project. Keep the roles explicit: guidance selects the landing
goal, phases and constraints; a trajectory generator supplies `r_d(t), v_d(t),
a_d(t)`; navigation estimates the actual state; feedback and the TVC allocator
track the reference. The controller must respond to the wind rather than guidance
quietly routing one controller around the fan.

Use the same precomputed reference, clock, preview information and feedforward
availability for both controller arms. The reference is `r_d=(x_d,y_0,z_d)` with
analytic derivatives, not a succession of position steps. Choose a vertical rise,
the continuous climb/transfer/descent arc above, and a final vertical approach at
`x=L`. For a rest-to-rest segment of duration T, use
`p(t)=p_0+(p_1-p_0)*S(t/T)`, `S(u)=10u^3-15u^4+6u^5`.
This has zero endpoint velocity and acceleration. At a through-waypoint, use shared
position/velocity/acceleration boundary conditions instead of restarting this blend
and unintentionally stopping at every waypoint. Derive the reference velocity and
acceleration from the polynomial; do not numerically differentiate measured video.

Determine L, peak height and phase times from the calibrated camera volume and
qualified vehicle envelope. Before flight, check the reference with the coupled TVC
model over the proposed CG conditions, including gimbal angle/rate, thrust, vertical
support, body motion and measured sensing/actuation delay. Point-mass acceleration
limits alone cannot establish feasibility because gimbal force and moment are
coupled. First lengthen phase times to restore margin: multiplying duration by k
reduces velocity by 1/k, acceleration by 1/k^2 and jerk by 1/k^3 for the same curve.
Freeze the resulting reference before controller comparison.

The final landing phase needs a separately qualified contact/termination transition.
The floor's `z=0` is not necessarily the tracked body point's contact height. Use
the measured marker-to-feet geometry, a common final-approach condition and a bounded
descent/contact policy. A polynomial reaching a nominal height is not evidence of
touchdown and must not by itself trigger motor cutoff. Log reference phase, actual
contact evidence and interventions. Navigation loss also needs a qualified degraded
state policy; pausing a path clock does not physically stop a drifting vehicle.

Online replanning/reference governors can be studied later, after the fixed-reference
experiment. If they modify the target, retain both nominal and applied references
and score both. Otherwise slowing or diverting a difficult mission can masquerade
as improved tracking. Current `control/types.py:Setpoint` carries position/attitude
targets, not a joint trajectory velocity/acceleration contract; `control/altitude.py`
has a climb-rate override but no explicit reference-acceleration feedforward input.
That interface and common XZ phase handling remain to be implemented and verified.

### Separate static/dynamic CG from static/dynamic airflow

Static versus dynamic **task** is a third distinction: A uses a stationary reference
and B a moving XZ reference. A dynamic trajectory does not require an in-flight CG
mechanism. The first main campaign therefore combines a dynamic trajectory with
fixed-per-flight CG; moving CG is an extension, not a prerequisite for useful results.

| Factor | Definition | Controlled implementation |
|---|---|---|
| Static CG | Constant during an individual flight, changed between flights | Same secured ballast at center and measured ±X offsets in the body frame. Keep total mass, hardware and external aerodynamic shape common; prefer moving ballast inside an unchanged body/cover. Record actual CG and inertia, including unintended Y/Z changes. |
| Dynamic CG | CG changes during flight | Same ballast moved by a restrained, measured carriage with fixed travel. Log actual position and motion, not only its command. Keep total mass constant and characterize inertia changes, internal reaction and drive/power effects. An unlocked pendulum or draining tank is a different disturbance. |
| Steady fan field | Fan reaches its repeatable operating condition before the trajectory | Freeze fan placement/setting and map `w(x,z)` plus temporal fluctuations. Motion through this field still creates a time-varying exposure at the vehicle. |
| Temporal gust | Airflow changes while the vehicle is in a defined location/phase | Characterize fan spin-up/decay and define onset from measured flow. The electrical fan switch edge is not the airflow arrival time. Treat this as a later separate cohort. |

For a first dynamic-CG comparison, use one measured smooth change from center to
the same final offset already tested statically. Trigger it at a common reference
clock phase, initially before fan entry with enough separation selected in pilots.
Test CG change with fan OFF first. Compare slow and faster qualified carriage profiles
only later; overlapping CG movement with wind entry is the final interaction test.
Do not change amplitude, rate, timing, fan level and trajectory simultaneously.

### Two experiments, with one main mission

**A — attitude/disturbance mechanism test.** Establish the same qualified height,
body reference attitude and initial motion. For each fixed CG condition, apply one
repeatable, short fan exposure and recovery window. Keep the feedback/altitude mode
common. Score attitude error, angular rate, peak excursion and recovery, together
with X/Z displacement and commands. An attitude-only experiment permits displacement
and treats it as an outcome/containment cost; do not demand arbitrary independent
position and attitude outputs from the same gimballed force. If common position
feedback is enabled, label the test integrated hover control rather than isolated
attitude control. Compare both wind/offset signs after the first qualified direction.

**B — main XZ trajectory experiment.** Give all controllers the same X/Z position,
velocity and acceleration reference and mission clock, same starting state band,
same installed ballast, limits, sensing, allocator and final anti-windup boundary.
Compare fan OFF versus the continuously operating mapped fan. Use one scored
ascent/transfer/descent/landing mission per independent flight.

Initial controller arms are a well-tuned PI baseline and the same feedback with
corrected ESO; freeze gains/model across CG conditions. Add LQR+ESO only after its
same mission qualifies. Changing both feedback and observer cannot isolate ESO.
Constant CG can be rejected by PI integral action, so the hypothesis concerns
transients, wind crossing, braking and terminal recovery rather than just hover bias.

| Main confirmation cell | Levels |
|---|---|
| Static CG | center, +Delta X, -Delta X |
| Wind | fan OFF, fixed mapped fan ON |
| Controller | PI, same PI + corrected ESO |
| Total | 12 conditions × r independent flights |

A smaller development pilot uses center and one offset × OFF/ON × two controllers:
eight conditions, one flight per condition as a first qualified block, followed by
another power block if needed. These are development data, not a sufficient
confirmation sample. A provisional r=3 would make 36 confirmation flights; choose
and freeze r from pilot variability, measurement resolution and the effect worth
distinguishing before confirmation data are opened. Balance controller and fan
order within build/power blocks and CG order across blocks. Do not count several
events in one flight as independent replicates.

After static-CG confirmation, a first dynamic-CG extension adds one direction and
one measured motion profile × OFF/ON × two controllers (four conditions), compared
against the matched static endpoint records. Expand sign and movement rate only
as separate qualified factors. Retain the same carriage/hardware mass in all arms.

### Cameras, GoPro and the missing online feedback path

- Put a calibrated fixed side camera approximately normal to XZ, viewing takeoff,
  wind crossing and landing without panning. Use surveyed reference points/scale,
  lens calibration, fixed settings and known rigid body markers. A second fixed
  view observes Y motion and checks the planar projection assumption. A single
  pixel-to-plane mapping is invalid when unmeasured Y motion changes perspective.
- Record GoPro/fixed-camera video for external X/Z, attitude, touchdown and ring
  diagnostics where markers remain visible. Calibrate body-marker-to-reference and
  marker-to-foot transforms. Use actual timestamps and a shared visible/electronic
  timing event; verify offset and drift across the mission. Camera frame rate and
  blur must resolve the quantity being claimed. Existing handheld 30 fps clips
  cannot independently identify tens-of-ms ring delays.
- Recorded footage alone cannot provide autonomous real-time position feedback.
  Proposed control path: calibrated live camera/tag pose -> timestamped external
  odometry -> PX4 estimator -> existing Pi control. Qualify capture-to-state delay,
  covariance/accuracy, dropouts, frames and fusion before an autonomous XZ mission.
  PX4 v1.17 supports external pose; its documentation specifies frame conversion,
  measurement delay and message-rate requirements:
  [official external-position guide](https://docs.px4.io/v1.17/en/ros/external_position_estimation).
  No GoPro live-output capability or low latency is assumed without the actual model/test.
- If the same vision system supplies feedback and evaluation, retain raw external
  measurements separately from the fused onboard state and characterize their
  uncertainty. It is an external reference, not a second independent sensor.
  Compare camera-derived results and EKF tracking errors explicitly.
- Current source requires `gps_valid` in `PositionHold._quality_reason`; its finite
  paths are XY with separate ALT selection. Simply taking it indoors or deleting
  the GNSS gate does not implement a qualified camera-based XZ mission. Source-aware
  navigation validity, external-pose integration, joint XZ reference generation and
  test/landing timing need separate implementation and verification. No production
  navigation or PX4 parameter was changed for this design.

### Indoor localization decision without commercial motion capture

**First candidate:** a fixed live camera connected to the ground computer, tracking
known-size rigid AprilTags on the existing body, with a second calibrated view if
depth uncertainty, out-of-plane motion or occlusion requires it. This is a custom
optical positioning system, not commercial motion capture. It is the first candidate
because cameras may already be available and the estimator can run offboard without
adding a heavy camera/computer to the vehicle. This is a design recommendation;
live output, coverage, accuracy and delay are not yet measured.

A calibrated single camera can estimate metric 3D tag pose from known geometry;
it is not restricted to a 2D pixel-to-plane scale. However planar-pose ambiguity,
weak depth geometry, motion blur and loss of marker visibility must be tested.
Prefer small rigidly located markers on existing surfaces or a known multi-face
layout; a large added board changes the fan-loaded aerodynamic plant. See
[AprilTag's pose interface](https://github.com/AprilRobotics/apriltag#pose-estimation)
and [OpenCV's PnP model](https://docs.opencv.org/4.13.0/d5/d1f/calib3d_solvePnP.html).

| Candidate | Useful role here | Main qualification / integration cost |
|---|---|---|
| Ground live camera + rigid body tags | First candidate for absolute pose in the short XZ corridor; second view can improve depth/visibility | Intrinsic/extrinsic calibration, body/world transforms, visible marker pixels throughout tilt, capture timestamps, link delay and occlusion. GoPro recording is offline evaluation unless the actual model's live output is tested. |
| Downward optical flow + downward range | Onboard local velocity/height; useful addition when camera corrections are intermittent | Add sensors rigidly to the body, with clear floor view, texture/light, range and tilt qualification. Flow alone is not a drift-free absolute landing position. Keep an absolute landmark/camera correction or measure accumulated drift. |
| Onboard camera + surveyed floor/wall tag map | Absolute visual anchors without tracking the vehicle from the ground | Adds mass/compute and requires persistent tag visibility, calibrated camera/body pose and a mapped world. The fan/landing attitude must not hide every anchor. |
| Stereo/visual-inertial odometry | Later onboard autonomy and local motion estimate | Camera/IMU timing, extrinsics, vibration, feature loss, compute and drift testing. An existing research implementation is not automatically a ROS 2 Jazzy/PX4 integration. |
| UWB anchors + onboard tag | Alternative room position source if optical coverage is poor | New infrastructure, measured anchor geometry, multipath/obstruction and vertical-geometry tests. Validate actual precision/rate and a PX4 external-odometry bridge; no native support or centimetre accuracy is assumed. |
| Body-mounted ranges to floor and a known wall | Restricted-geometry alternative for Z and wall-normal X | Correct for full attitude, sensor offsets and known surface intersections. Two ranges do not observe out-of-plane Y; provide another observation. Wall/fan/leg returns and custom state estimation must be addressed. |

PX4 v1.17 documents [flow plus range for velocity estimation](https://docs.px4.io/v1.17/en/sensor/optical_flow).
The [VINS-Fusion reference implementation](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion)
illustrates camera/IMU options but its documented ROS 1 stack is not a drop-in for this
vehicle. [Bitcraze's UWB description](https://www.bitcraze.io/loco-pos-system/) and
[anchor-placement guidance](https://www.bitcraze.io/documentation/tutorials/getting-started-with-loco-positioning-system/)
support the anchor/tag concept, not a claimed compatible kit or achieved accuracy
on this vehicle. IMU integration and barometer alone do not provide bounded X.

The proposed live path is `camera -> ground pose estimator -> timestamped ROS 2
odometry -> Pi/DDS -> PX4 EKF -> existing Pi controller`. Send pose/uncertainty, not
compressed video, to the Pi when processing on the ground. PX4 v1.17.0's
[pinned DDS input table](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml)
includes `/fmu/in/vehicle_visual_odometry` (`VehicleOdometry`). This establishes an
upstream interface, not current runtime fusion. The versioned
[external-position guide](https://docs.px4.io/v1.17/en/ros/external_position_estimation)
requires correct frames, measurement delay/covariance and a sufficiently fast stream
(it specifies 30--50 Hz). Measure delivered new measurements and their age; repeating
an old image pose at a faster publish rate does not improve the source. The IMU-based
attitude loop can remain faster than the visual corrections.

Replace GNSS-specific controller admission with source-aware navigation health in a
future implementation: fresh usable position/velocity, uncertainty, fusion/source
status, aligned heading and reset/clock handling. Do not fabricate `gps_valid=true`
or remove validity checks. Retain this vehicle's custom TVC controller and direct
actuator interface; the external-position guide's ordinary PX4 Position/Land flight
instructions do not establish that those modes can control this vehicle.

Qualification order, before the controller comparison:

1. With no actuation, calibrate a live camera and the rigid marker/floor/body frames.
   Measure pose at known X/Y/Z points and attitudes throughout the intended volume;
   then record representative motion. Report bias, repeatability, P95/peak error,
   capture-to-pose/state age, update rate and consecutive missing-measurement times.
   Evaluate the unobserved/weakly observed Y direction, not just a side-view overlay.
2. Choose trajectory speed and sensing acceptance limits from those results and the
   smallest controller effect the experiment needs to distinguish. As an illustrative
   delay budget, 0.5 m/s times 0.10 s is already 0.05 m of motion before compensation;
   this is arithmetic, not measured camera latency or a proposed flight speed.
3. Implement/log external-pose fusion, source health and the joint XZ reference;
   verify transformations, delay, reset/dropout behavior and actuator continuity in
   software and under the existing physical stages. Then qualify fan-OFF/fixed-CG
   tracking before adding wind, offset CG and finally moving CG. Add flow/range if
   the live-camera evidence shows that it is needed rather than buying every option.

### What to score and plot

1. **Time tracking:** common-clock `e_x(t)`, `e_z(t)` and XZ norm; report RMSE, P95
   and peak for the full mission and planned wind-entry, crossing, exit/recovery and
   terminal windows. Geometric cross-track error and phase lag are secondary; never
   time-shift each flight to make a delayed trajectory look accurate.
2. **Disturbance increment:** paired OFF/ON results for each CG/controller, including
   attitude tracking, angular rates, X/Z excursion, recovery time and actuator-limit
   time. Hold the exogenous fan field fixed. Report actual exposure/trajectory
   differences without discarding poor tracking that leaves the wind jet. Wind
   velocity is not measured aerodynamic force; an ESO residual is not wind truth.
   For a fixed metric J, plot `DeltaJ_wind(c)=J(c,ON)-J(c,OFF)` against measured
   CG c. The difference `DeltaJ_wind(c)-DeltaJ_wind(center)` describes the
   CG-by-wind interaction. Compare these curves across controllers and retain the
   underlying J values/completion outcomes; this distinguishes ordinary tracking
   from how CG changes the cost of wind rejection. A directional interaction may
   involve asymmetric gimbal/moment reserve; verify that mechanism with ring and
   attitude/thrust records rather than assuming it from the error curve alone.
3. **TVC tradeoff:** show actual/commanded ring motion distinctly, total thrust/PWM,
   attitude target/actual, vertical support and height loss on the same event clock.
   A lower attitude error bought with worse Z tracking, saturation or intervention
   is a tradeoff. Keep both rings/6-DOF feedback active and report Y departures.
4. **Terminal outcome:** externally observed touchdown position, horizontal/vertical
   speed, body tilt and first contact, with uncertainty and common limits. Retain
   interventions, incomplete paths, tracking loss and recording loss. A failed short
   prefix must not rank better merely because its RMSE window ended early.
5. **Dynamic-CG increment:** plot measured CG position alongside X/Z/attitude error;
   compare pre-change, change, recovery and fan crossing separately. Static initial,
   static final and moving-between-endpoints arms separate steady trim from change
   transients. Describe the combined changing-mass-property/internal-motion effect;
   do not claim unique CG identification from the observer.

Main paper figures should be the gym XZ setup and measured wind map; time-colored
XZ reference/actual paths with common axes; synchronized X/Z/attitude/actuation traces;
OFF/ON performance versus measured CG; and the later measured moving-CG transient.
All examples above are experimental design. No new flight outcome, calibrated wind
field, camera pose accuracy or moving-CG performance has been measured.

## 2026-12-09 lab-meeting revision: study the TVC recovery limit

The team reports the professor's assessment that the current flight demonstrations do
not sufficiently exploit this platform: ordinary position/height tracking is already
well served by commercial multirotors. The recent square/circle/height plots remain
qualification and baseline evidence. They no longer define the primary research claim.
This revision supersedes the main-figure priorities in the historical November plan
below; its operating gates remain in force. No new physical test is authorized or run.

**Primary question.** With a single gimballed thrust source, uncertain mass properties
and limited, delayed servo actuation, does model-consistent compensation increase the
experimentally demonstrated set of body states from which the vehicle can brake and
recover without excessive horizontal excursion or loss of height?

This is a proposed question, not an established novelty claim. The E-Rocket already
demonstrates a closely related servo/coaxial electric platform and PID tracking
([Santos et al., author version](https://arxiv.org/html/2512.06535v2)). QuadRocket already
demonstrates adaptive free-flight TVC and addresses non-minimum-phase force/moment
coupling; its quadrotor actuator deliberately avoids servo travel/rate/backlash
constraints ([Santos et al., 2026, Sections I-A and III-C](https://arxiv.org/html/2607.02474v1)).
The testable distinction here is measured servo-limited, uncertain TVC response and
its recovery tradeoff, not simply using TVC, ESO, adaptation or a different path.

### Why this particular vehicle is useful

In the declared model, the same gimbal-generated lateral force also generates a
moment about the offset CG: `M = r_CG_to_pivot × F + reaction terms`.
Changing the actual thrust direction changes translation and attitude together.
The two rings have travel/rate/dynamic limitations, and swinging the motor stack can
produce a reaction moment. These effects can alter braking even when the visible
body angle/rate look similar. Non-minimum-phase response and its size must be measured
for the chosen input/output and operating condition, not assumed from the vehicle name.
`physics/rigidbody.py` is a model hypothesis, not an independent ring-angle measurement.

### Experiments in order

| Experiment | Factor and controlled comparison | Primary evidence |
|---|---|---|
| Mechanism pilot | Retain one stabilizing controller. Compare bounded lean/return histories, first in one axis and both signs; record loaded ring motion independently where possible. Match body angle/rate, thrust, other-axis motion, integral state and recent-command history as applicable. Use the older two-history recipe only as an unqualified starting proposal, never as an already matched physical input. | Time-aligned issued command, actual ring angle/rate, body rate and externally observed motion; command reversal versus actual reversal, and any initial response opposite the eventual correction. If ring motion is absent, report command-history dependence without uniquely attributing it to a servo fault. |
| Main: CG-conditioned braking/recovery | Move the same secured ballast between measured positions. Keep total mass constant; measure CG and record all inertia changes rather than claiming CG is the only changed property. Freeze the nominal controller model and gains across builds. Compare a strong PI reference with the same feedback plus corrected ESO, using identical allocation, final limits, anti-windup, sensing, thrust budget and initialization policy. Begin at one qualified input level; expand only within the existing approved envelope. | Actual entry-state bins, opposite-side tilt overshoot, angular rate at upright crossing, XY excursion, height loss, recovery time, time at command limits, and completion/intervention. Plot results versus measured CG offset and entry state, not just controller names. |
| Later: terminal capture | After recovery is qualified, compare lateral braking during a prescribed descent with common entry height, horizontal speed and available thrust. Keep the landing target and touchdown limits fixed. Use an independently observed floor/contact reference. | Joint terminal position, lateral/vertical speed and tilt, height/clearance consumed while correcting, and completion under the same constraints. Do not count a GPS-only or barometer-only score as independent landing accuracy. |

For the initial main pilot, use nominal and one small measured CG-offset build,
two controllers and two power blocks: eight independent pilot flights if each cell
qualifies. This is an information-gathering proposal, not a sufficient publication
sample size. Select the ballast position, input amplitude, entry bands and limits from
measured authority and the existing stages, not historical YAML values. Choose the
confirmation count from pilot variability and freeze it before examining confirmation
outcomes. Mirror the input/offset sign and reserve a third condition for later transfer
testing when the pilot supports that expansion.

Constant-CG hover alone may show little benefit because PI integral action also rejects
steady bias. The informative endpoint is transient braking/recovery and its height/XY
cost under changed physical conditions. A better angular trace bought with worse
containment, height loss or greater actuator authority is a tradeoff, not superiority.
Use channel ablations only after the first comparison to locate the mechanism; changing
PI to LQR and adding ESO simultaneously does not isolate the observer contribution.

### Primary figures and claim limits

1. **Measured coupling:** ring reversal, body angular response and translational
   response on one event clock, with measurement/time uncertainty.
2. **Recovery phase portrait:** signed tilt versus angular rate at a common event;
   show initial-state bins, both input signs and all independent attempts. Distinguish
   completed recovery, intervention and indeterminate measurement.
3. **Condition map:** measured CG offset versus entry state/input level, showing the
   tested outcomes and height/XY cost for each controller. Sparse samples establish a
   tested recovery set, not a certified continuous viability boundary or failure probability.
4. **Transfer/ablation:** one physical condition withheld from tuning, fixed source,
   same information and limits; show individual flights and whether angular gains
   persist without extra height loss, saturation or intervention.

The strongest immediate measurement need is independent loaded ring motion plus body
motion and event timing. Existing 30 fps handheld videos cannot resolve a tens-of-ms
servo delay by themselves. A calibrated fixed-view, sufficiently fast one-axis optical
measurement can support a bounded planar study; it does not automatically establish
3D pose, force or touchdown accuracy. Historical mass/CG/inertia values are model
references after rebuild and must not be presented as fresh physical measurements.

Draining water, slosh, online mass change and deliberately injected software delay are
separate later experiments. Water changes mass, CG, inertia, outlet reaction and slosh
together. A software command bias/delay is an emulated fault unless the physical
response is independently measured. Neither should be introduced merely to make the
platform appear rocket-like or to guarantee an adaptive-controller advantage.

The earlier research-selection plan already identifies the hidden-actuation information
boundary and appropriate strong baselines; retain that analysis rather than creating
another controller-name survey:
[research question and comparison rules](../studies/attitude_learning/research_selection/PAPER_AND_TEST_PLAN.md).

## Historical November comparison protocol

Proposed 2026-11-14 KST. Use this protocol with the [operating procedure and run card](FLIGHT_TEST.md#4-run-card). The [bring-up log](bringup_log.md#current-state) owns deployment and readiness. The numbers here are proposed research criteria. Freeze them after the pilots and before opening confirmation results. Physical limits and each powered stage require the approvals already in the [team rules](../AGENTS.md#4-working-rules-set-by-the-team).

**Paper question.** Which controller increases the range of disturbances from which the vehicle can brake, stay contained, and recover height and position? Test planned tracking and changing payload as separate tasks under the same available actuator authority.

**First paper comparison, 2026-11-18.** Use a TX12 lean and return in B to check the attitude loop. Begin the main disturbance comparison with one reproducible fan exposure in D. Qualify `fast_plus` PI and delay-aware LQR + ESO first and balance the flight order within battery blocks. Add PI + ESO as an ablation when it qualifies under the same conditions. Give every eligible flight the same disturbance profile from the same quiet-hover band. The attained tilt and body rate are outcomes. Nominate one scored exposure per flight.

**Main figures.** Figure 3 aligns the controller traces at fan onset and wind decay. Show individual flights, the median, and the interquartile range where sample size supports it. Figure 4 compares XY root-mean-square tracking error on the same 2 m out-and-back reference and scoring window, first in a qualified setting and then indoors and outdoors. Report onboard-estimated error when it is the only position source. Independent tracking supports physical position-accuracy claims. Figure 5 sweeps the measured wind condition and shows peak excursion, completion and gimbal command-limit time. The U119 hand push and U139 hold record retain their role as historical examples.

### Follow-up from the 18 November lab meeting

Use RTK GNSS for outdoor position-control comparisons. Fly the baseline with the same sensing and reference as the candidate controllers. Before scoring, verify correction delivery, heading alignment and estimator fusion. Record the time spent in RTK fixed and float, reported horizontal and vertical accuracy, and any loss of fix or estimator reset. Use synchronized independent pose and clearance measurements when scoring absolute position and height. The selected U139 hold's 0.075 m RMS was relative to the goal in the onboard estimate. [PX4 v1.17 RTK guide](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/gps_compass/rtk_gps.md), [fix types and accuracy fields](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/SensorGps.msg), [U139 hold review](vehicle/u139_hold_review_20261106.md#2-gps-hold는-무엇을-했나)

1. **Check the actuator model first.** Measure both gimbal angles and rates under load against time-aligned PWM, verify the assembled mass properties and check the existing loaded-voltage thrust data for the two-motor setup. Measure command-to-motion delay and compare the model with reserved runs at a different voltage or thrust level. These measurements help resolve whether gyro prediction errors come from gimbal motion, thrust, or a remaining load. [Controller model](CONTROL_DEVELOPMENT.md), [U139 voltage and thrust review](vehicle/u139_model_review_20261107.md)
2. **Isolate the effect of feedback and allocation.** Compare the flown PI with delay-aware LQR + ESO at the same height and position settings, limits and allocator. Add PI + ESO to assess the observer's contribution. Where actuator limits dominate, hold feedback fixed and test joint allocation of the two gimbal angles and two motor commands with angle, slew and thrust constraints. Record undisturbed XY and height tracking as well as wind-onset excursion, recovery time and saturation. [Mancinelli et al., 2023](https://doi.org/10.1007/s10846-023-01865-8)
3. **Test what the data can predict.** Use a bounded onboard residual if signals such as loaded voltage, recent commands and body rates predict the remaining error in whole flights held out from fitting. Compare ESO, a frozen residual with ESO, and the same residual with online adaptation. Compare prediction, closed-loop recovery and Pi timing. The 18 November hover study found similar prediction and simulated recovery with frozen and adaptive filtered residuals. The flight recordings in that study establish forecast error under the flown PI. [TVC residual study](../studies/attitude_learning/adaptive_residual/README.md#18-november-2026-results), [O’Connell et al., 2022](https://arxiv.org/abs/2205.06908)

### Horizontal ESO drift fix checks, 2026-12-08

**Implementation update, 2026-12-09:** the local correction uses an ESO-kernel-matched
nominal-map translation and a shared final horizontal force/target boundary. XY-only
ablation, total-bias conservation and offline regressions are implemented. See
[the implementation and limits](CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction).
It is not installed or flight-qualified; the physical comparison protocol remains below.

The [actual-flight test analysis](vehicle/controller_flight_comparison_20261208.md#1-시험별-비교--주분석)
finds a GPS/ESO compensation conflict and a separate final-target limit bypass in current local
source. This is a proposed software correction and verification plan, not a completed deployment
or another physical-test permission. Keep the existing [flight stages](FLIGHT_TEST.md#3-test-progression).

Before implementing a target clamp or changing gains, define the **same nominal virtual
input** for observation and compensation. The current observer predicts body attitude plus
gimbal thrust, while its `-d/g` compensation inverts body tilt alone. Reconcile these maps
or explicitly transform the residual into the outer loop's nominal coordinates, with matching
time alignment and filters. Verify zero-offset equilibrium even with a nonzero modeled ring
trim. Review the TVC direct force/torque coupling and non-minimum-phase lateral response;
the static body-tilt approximation and the chosen ESO bandwidth need a closed-loop margin
check. A lower residual after trim learning is not enough to qualify that model boundary.
The one-axis derivation and evidence limits are in the report's ESO assumption review.

**Latest design direction: retain horizontal ESO.** The OFF arm below is a diagnostic
ablation, not the final controller architecture. Preserve the team's CG/inertia/mass/gimbal
uncertainty-compensation objective. Implement the correction in these reviewable stages:

| Stage | Concrete change | Required evidence |
|---|---|---|
| Common physical interface | Express outer position/height requests and translational ESO residuals in compatible acceleration/specific-force units and one declared frame/time base. Form `F_des = m0*(a_ref + g*e_z - d_F)` before actuator/attitude inversion. | Zero-residual parity with the declared baseline interface; equilibrium preserved with nonzero modeled ring trim and exact residual |
| Consistent TVC conversion | Use the same thrust/gimbal model for force prediction and force-to-body-attitude/thrust conversion, retaining PI/LQR inner feedback. Include the stabilized inner loop and motor/servo state in the response assessment. | Bounded coupled response across unknown CG/inertia/mass/actual ring offsets and delay; no unstable inversion of the lateral non-minimum-phase channel |
| One applied-command boundary | Combine feedback, reference FF and observer/model correction before the final norm/thrust/slew/allocation limits. Expose the applied residual to the relevant integral/observer states. | No bypass of existing command bounds; correct unwind and continuous GPS/ALT/LAND/learning handover; no duplicate steady compensation |
| Honest model-gap validation | Evaluate estimated response versus observed response and actual tracking, not merely a smaller ESO estimate. Keep slow model bias if used, with conserved total compensation and a declared initialization policy. | Independent reserved conditions, retained failed/censored trials and actual ring/pose limits stated; replay is not a counterfactual flight |

The force equation alone does not solve the underactuated force/torque problem. Do not
assign six independent corrections to four inputs, or treat a held/predicted ring position as
a separately controllable thrust vector. Choose the horizontal correction bandwidth only
after the coupled response/margins are established. The inner angular and vertical channels
remain separately identifiable. Fixed and adaptive residual variants must share these
interfaces; learned prediction plus remaining ESO discrepancy is compensated once.

For offline evaluation, keep nominal parameters fixed across methods while hiding true
CG/inertia/mass/ring changes in the plant. Include steady hover, target changes, thrust/height
changes, heading changes, changed wind and actuator lag. Pair the same initial state/input
and disturbance/noise realization. Report steady offset, transient excursion/settling,
saturation and intervention separately. Four algebraic equilibrium checks are available in
`out/eso_consistency_design_20261208/equilibrium_checks.json`; they are not closed-loop
performance, loaded-model qualification or evidence authorizing physical trials.

1. **Isolate the channel.** Add an explicit horizontal-feedforward enable/authority, retaining
   angular and vertical ESO, position gains, actuator model and allocation in both arms.
   `eso_channels: 2` removes vertical compensation as well, so it is a different comparison.
   Verify zero-horizontal-FF equivalence to the same six-channel controller with its horizontal
   contribution withheld. Plain PI remains a separately identified full-system baseline.
2. **Own the final horizontal target in one place.** Form position feedback, path acceleration FF
   and horizontal ESO correction in the common force/acceleration interface above; use the
   consistent TVC conversion before final target limits. Feed the final raw-to-applied residual
   to the outer anti-windup. Log every component,
   their sum, applied target and the integral-freeze reason. Preserve manual lean behavior and
   physical actuator limits. A post-sum clamp alone does not resolve persistent opposing biases.
3. **Define the steady-bias allocation.** Treat the slow body-frame estimate as an effective
   bias that may include wind, rather than an independently measured ring error. Allocate the
   steady term once; avoid asking a bounded GPS integral to cancel a second persistent trim
   command. Transfer compensation continuously and within available bounds when learning or
   FF authority changes. Readiness crossing must not insert the entire residual in one step.
   Preserve or deliberately reset learned state according to the declared run policy.
4. **Exercise transitions before scoring performance.** In local closed-loop checks, vary a
   commanded-versus-actual ring offset, steady/changing world-frame wind, heading and loaded
   thrust separately and together. Check GPS OFF/ON, navigation pause/reset, ALT-to-LAND,
   pilot takeover and disarm/rearm. Include both signs of observer residual, outer I at its
   limit, integral freeze, and actuator saturation. Require finite output, the configured final
   target bounds, zero-FF parity and a continuous transfer under the declared slew policy.
   Reserved flight records can reproduce estimator/command behavior; replay cannot demonstrate
   the unobserved closed-loop trajectory after a changed command.
5. **Then compare the same physical test.** After the existing repair and test stages, freeze
   source/settings, sensing, manual-takeoff/ALT procedure, one common initial height/XY/speed band,
   pack block and the observer/integral initialization policy. Compare horizontal FF withheld
   against the corrected horizontal FF while retaining the other ESO channels. Alternate order
   within blocks. Use one prescribed height change or one prescribed LAND per independent flight;
   the first 3 s and completion/intervention are separate endpoints. Fix acceptance thresholds
   from the existing approved volume and controller task before opening confirmation results.
   Retain every attempt and identify missing sources or a missed entry band. A few repeats are
   development evidence, not a failure-rate or population-variance estimate.

At the December 8 analysis the unflown learner's FF entered after the outer limits. The
December 9 implementation above corrects that boundary and conserves learned plus residual
compensation locally. Offline passing checks do not qualify loaded hardware performance.
Installed hardware and deployment status remain in the bring-up log.

## 1. Run matrix and entry gates

A run is a fresh, independently initialized trial with its own ID. In flight it includes takeoff, the scored segment, and landing/disarm or intervention. A block uses a matched vehicle configuration, site, fixture and loaded-voltage band. Use at least two qualified power blocks. The pilot and confirmation counts below are separate. Size any expansion from pilot variance before confirmation data are opened.

| ID | Purpose and factors | Allocation |
|---|---|---|
| **I** | Props-off axes, servo mapping, independent instruments, run sequencer, one controller, installed-build identification, stop and fallback checks. Profile each candidate on the Pi under the same replay and logging load. | One complete checklist per build and candidate. Repeat affected checks after a change. |
| **A** | Loaded actuator identification at two qualified thrust levels. Excite each ring in both directions, then use a small two-ring input. Measure actual ring angles and fixture reaction. | **6 restrained runs** = 2 thrust levels × 3 runs. Fit on two per level, reserve the third with a different input order and qualified power block. |
| **B** | Free-flight commanded lean and return on body x, the outer-ring axis. Start with low-amplitude returns in both signs. Match height, control mode, thrust band and battery condition. | **2 PI pilot flights**, then **12 confirmation flights** = PI and LQR + ESO × 3 per controller × 2 blocks, after each controller qualifies for the maneuver. Higher-amplitude and other-axis tests are separate cohorts. |
| **D** | Dry hover with a common qualified height and position mode. One remotely triggered fan exposure per scored flight. | Start with **2 PI pilot flights**, qualify LQR + ESO under the same low exposure, then **12 confirmation flights** = two controllers × three independent flights × two power blocks at one setting. Add PI + ESO and further measured wind levels after reviewing pilot variability and available flight time. |
| **T** | Planned tracking. Clean helix, clean figure-eight, and the same figure-eight with two low pulses. One path per run. | **3 PI feasibility runs**, one per path condition. Then **12 confirmation runs** = PI + bounded feedforward and fixed outer NMPC using the same inner PI and feedforward × 3 conditions × 2 blocks. |
| **M0** | Weighed dry/intermediate/full fixed ballast. Establish wet thrust reserve. Measure drain flow and outlet reaction on a stationary fixture. | **6 fixed-ballast fixture runs** = 3 masses × 2 blocks. **3 stationary repeats per drain profile**. |
| **M1** | Off-axis or axial fill, fixed as one geometry across all arms. Paired wet hold with the outlet closed and slow drain, with a reserve drain profile or voltage condition for evaluation. | **2 baseline pilots**, wet hold and drain. Then **12 confirmation runs** = fixed outer NMPC, the same adaptive outer NMPC, and PI with fixed initial wet mass × hold/drain × 2 blocks. |

The figures are a starting confirmation design, not a reliability sample size. Repeat the D and T blocks if pilot variability prevents resolving the planned effect. For M1, the fixed and adaptive outer NMPC pair isolates the estimated-model update. Use vertical RLS as a mass-estimation reference. Run the rapid learned policy only with its matched frozen-weight control. Compare L1 TVC against PI and PI + ESO under a separately qualified persistent disturbance. Compare GP-MPC against the corresponding linear MPC + ESO once held-out residual prediction and Pi timing qualify. The direct NMPC variants exited all nine offline scenarios. Their first physical entry problem is hover handover, to be investigated in simulation or HIL. [Offline comparison](../studies/attitude_learning/sequential_campaign/ADVANCED_TVC.md#results)

The advanced controllers and complex references need qualified vehicle entry points, deterministic replay, interface/stop checks, and installation readback before powered comparison. Lock the same navigation and height behavior for all arms. Resolve the difference between the archived deployment and later local source explicitly in the run card. Begin with a short dry baseline takeoff, hold and landing before adding a path or perturbation. Follow the existing [flight progression](FLIGHT_TEST.md#3-test-progression) and same-session approval rules. Where a fixture is unavailable, B scores the supported evidence from a free-flight commanded return. Fixture-dependent loaded-model claims in A, physical-pulse qualification in D and wet-thrust evidence in M0 stay open until measured. Research scores use the [existing operator and automatic stop paths](FLIGHT_TEST.md#2-three-emergency-stop-situations).

## 2. Stimuli and order

**A — loaded steps.** Start with the existing props-off checks. Under separately authorized fixture thrust, start with ±0.5° requested ring steps. Advance to ±1° and small two-axis excitation after reviewing actual motion. Choose the two delivered-thrust targets inside the approved fixture range, separated by at least **0.15 times measured vehicle weight**. Match each target within **±5%**. Measure fixture torque and resolve sign on both axes. Keep the calibrated PWM, ring limits and common recorder.

**B — braking in free flight.** After qualifying dry hover and the test volume, use the flown PI for the first two pilots. Select one common altitude and keep ALT HOLD on if it has qualified on the tested build. Use direct pilot lean with GPS HOLD explicitly OFF throughout the maneuver so the input and centering do not switch horizontal modes. Center the stick and establish quiet hover with low lateral speed before each input. Use the documented transmitter pulse as the pilot starting point, with a common configured **2° maximum lean** and **0.5 s** input, followed by **4 s** with the stick centered. Treat those as proposed starting values. Verify the stick scale and axis signs disarmed and confirm the actual target from the log. This setting has not been applied to the vehicle for this plan. Run one direction, review the trace, then mirror it on the same axis. Recenter and re-establish the start band between pulses. [Existing TX12 pulse card](FLIGHT_TEST.md#matched-tx12-20261104)

The primary comparison uses the same accepted input waveform and common initial hold band for each controller. Record the actual smoothed lean target because it keeps changing after the stick returns. Set t₀ to the logged return-to-neutral input edge. Report whether the target-relative body rate is already toward upright at that edge. A secondary mechanism comparison can match the measured state at a common point on the return, using pilot-established bins for tilt, rate, actual ring motion and thrust and preserving the preceding **100 ms** of commands. The example values **3° and 10°/s** are analysis reference points. The free-flight trial need not reproduce them. Without independent ring motion, report command-to-body braking and overshoot and leave actual ring reversal and loaded actuator delay indeterminate. Use **ABBAAB** in block 1 and **BAABBA** in block 2, with A = PI and B = LQR + ESO.

### Free-flight comparison of two gimbal histories

Proposed 2026-11-18. Keep `fast_plus` PI active in **both** histories. Command two stick-equivalent sequences that move the body toward an identical angle and rate while sending different recent instructions to the outer ring. The comparison marker is sampled in the middle of a common trim-target hold. The attitude controller runs continuously with its existing allocation, output limits and filter states. Use the [existing flight progression](FLIGHT_TEST.md#3-test-progression) for the installed build and site. This is a planned pilot experiment with no fixture, hand push or tether load in the scored free-flight interval.

**Setup.** Use the right/left stick axis, which excites body x and principally the outer ring. Keep GPS HOLD off and use the same qualified altitude mode, loaded-voltage band and quiet hover trim. Hold the other axis at the same trim target. Stabilize for two seconds before the first input and capture the common reference attitude for the block. Determine the exact physical sign from the applied pitch target and measured gyro in the logs. Use one excitation sequence per independent flight for the confirmation comparison.

**Input recipe.** Play the following raw lean offsets before the normal 0.15 s pilot smoothing. Add each offset to the common quiet-hover reference and keep the combined commands inside the installed pilot authority. At the recorded full-stick scale of 5°, the largest offset is 0.40 of full stick. Use a timestamped one-shot replay on the controller, with ordinary pilot takeover and the existing stops. This replay is a proposed research input path. Verify the waveform, timing, cancellation and recorded common target in the disarmed rehearsal before any powered use. Start all times at the first applied programmed slot.

| Slot start (s) | History A offset (°) | History B offset (°) |
| ---: | ---: | ---: |
| 0.00 | +2.00 | −0.70 |
| 0.08 | +0.37 | +2.00 |
| 0.16 | +2.00 | +2.00 |
| 0.24 | +2.00 | +1.83 |
| 0.32 | +2.00 | −0.07 |
| 0.40 | +1.33 | +2.00 |
| 0.48 | −1.37 | +1.84 |
| 0.56 | +0.95 | −0.86 |
| 0.64 | +1.36 | −2.00 |
| 0.72 | −1.34 | +0.70 |
| 0.80 | 0.00 | 0.00 |

At **0.83 s** log the comparison marker on the feedback clock. Continue the common trim target to 2.0 s after the marker while the operator confirms the observation can continue. A pilot takeover interrupts scoring and takes priority over completing the observation. At the marker, define signed tilt relative to the common trim quaternion, projected along the initial body-x axis. Project the gyro onto the same inertial axis with quaternion rotation. Use the first feedback sample at the marker and the actual source timestamp for alignment. Keep the marker fixed by the waveform schedule for both histories.

**Pilot target and matching.** Aim for **+0.90°** relative tilt and **−3.0°/s** toward trim. Start with two development flights, one for each waveform. Use the achieved state and ring traces to adjust the amplitudes of earlier slots and neutralize the applied target using the final slot. Keep the same amplitude bound. Freeze two revised waveforms and tolerances before the confirmation set. The following are proposed criteria for whether a pair is usable for the mechanism comparison. They are analysis criteria.

| At the marker or common pre-event window | Proposed matching criterion |
| --- | --- |
| Signed attitude and rate | Each within 0.25° and 1.3°/s of the pilot target. Difference within **0.15°** and **0.75°/s** on the test axis. Match the other-axis tilt and rate within 0.3° and 1°/s. Log rotation about the thrust axis and reject an axis change or loss of reliable projection. |
| Common continuation | The applied reference is within 0.10° of trim on both axes and stays at the common reference during the following scored interval. Keep the same controller, mode and gain state initialization procedure. Keep current integral contributions within 0.20 rad/s² between histories on the test axis. |
| Position, power and altitude | Same clear hover area, height within 0.10 m between starts, lateral speed difference within 0.05 m/s and vertical speed difference within 0.05 m/s at the marker. Match loaded battery voltage within 0.15 V and requested thrust within 0.05 times weight. Use the logged channels to record any intervention, saturation or loss of a valid estimate. |
| Different preceding history | Target **at least 0.8° measured physical outer-ring separation** at the marker and **at least 0.5° difference in the signed mean outer command over the preceding 100 ms**, relative to common hover trim. Report measured angle, rate and uncertainty. A commanded difference supports a command-history comparison when physical ring data are missing. |

**Instrumentation.** Put small rigid marker groups on the fixed body and moving outer ring. Use a calibrated external high-speed camera looking along the tested hinge axis or two synchronized views when out-of-plane motion matters. Measure ring rotation relative to the body within **0.2°** and sample at **200 Hz or faster**. A calibrated 240 fps view is a pilot option. Synchronize the external footage to Pi and PX4 within **5 ms**, for example with logged light pulses at both ends of the flight and a checked camera timing offset. Record independent body position and height from mocap or calibrated video. Save PX4 attitude and gyro with source timestamps, the actual applied target, the last 200 ms or more of PI rate demand, integral contribution and filter output, Pi-to-PX4 commands, both ring commands, actual PX4 output values where logged fast enough, battery voltage and normalized motor requests. PX4 v1.17 requests `actuator_outputs` at a 100 ms interval in the default logger topic set. Verify effective channel rate from a trial log and arrange a higher-rate driver record to measure output-to-motion delay. Keep the Pi command, driver output and optical motion as three separately labeled signals. [PX4 v1.17 odometry](https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/msg/versioned/VehicleOdometry.msg) · [PX4 v1.17 logger defaults](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/logger/logged_topics.cpp)

**Score.** Use how much angular speed toward trim builds in the first **200 ms** after the marker as the primary low-amplitude result. Also report first upright-crossing speed when applicable, peak opposite tilt over 2 s, and when the ring and body each begin braking. Treat a monotone return as a separate outcome. Retain all attempts, with fixed-marker matching and telemetry failures scored before inspecting rebound. Alternate A/B and B/A in matched power blocks. Plan six independent matched pairs for confirmation and revise the count from the pilot measurement variance before freezing it. Analyze paired flight-level differences. Evaluate predictors with and without command history on held-out runs before comparing controllers.

The offline waveform screen used a balanced near-hover start, fixed hover thrust, the archived U139 PI and actuator model, and the ordinary pilot smoothing. The nominal pair achieved 0.901° and about −3.0°/s, with outer ring offsets **−0.10° and +0.92°** at the marker. With 20 ms extra servo dead time or 18% less torque lever, the modeled pair differences stayed within 0.053° and 0.60°/s and outer-ring separation stayed above 0.95°. The 3°/24°/s simulated map point was outside the feasibility of the screened 0.8 s waveform family, even with a 5° raw offset bound. Start the flight experiment at the small point and use the pilot to confirm both matching and history separation before relying on that model.

**D — noncontact fan exposure.** Fix and mark the fan location, direction, distance, and nominal hover point. Measure airflow at hover height and at several points in the intended test volume with the vehicle absent. Repeat trigger-on and trigger-off to characterize rise, peak and decay. Use the lowest repeatable setting first. Time-align the trigger and airflow record or calibrated repeatable profile with the flight log. Freeze the onset and decay definitions from those pilot profiles. For example, a predeclared crossing fraction of the measured reference-flow plateau defines an event for a sustained exposure. Mark the inlet direction and hold target once per block. Match the actual exposure duration, initial hover band, heading, height, vehicle build, actuator limits and loaded battery condition. Position-control entry depends on the qualified localization available at the site. Without calibrated airflow, label the conditions by fan setting and use the trigger with the recorded timing uncertainty.

Score the wind-on interval and the recovery after wind decay. Plot signed tilt and XY error against the frozen target. Report peak XY excursion, the joint recovery time, completion, and command-limit dwell. An intervention remains an incomplete outcome in the denominator. A second or third pulse in a flight is a repeated observation for development. The primary confirmation unit is one independently initialized flight. A later measured-force release on a fixture can identify moment-specific response and needs a separate protocol.

**T — paths.** First qualify the available 2 m out-and-back input and save the accepted time-stamped reference. For the follow-up curved paths, command **2 s initial dwell, 26 s motion, 2 s final dwell**. Define normalized motion time s from zero to one, b = 10s³ − 15s⁴ + 6s⁵, and φ = 2πb. Coordinates are metres in the verified navigation frame, with x and y relative to the start and z referenced to the declared hold datum:

| Path | Position through the motion | Peak requested XY speed |
|---|---|---:|
| Figure-eight | x = 0.60 sin φ, y = 0.30 sin 2φ, z = 1.0 + 0.10(1 − cos φ) | 0.384 m/s |
| Rising helix | x = 0.45(cos φ − 1), y = 0.45 sin φ, z = 1.0 + 0.20b | 0.204 m/s |

Freeze a common reference file with position, velocity and acceleration. Verify full vehicle clearance, credible thrust reserve, and the applied tilt and slew limits in HIL. The disturbed figure-eight has two qualified low releases at **8 and 18 s into motion**, with the same directions in every matched repeated run. Set directions to x+ then y− for the first cohort. In each block run both arms per condition and reverse their order in the second block.

**M — payload.** Weigh the rebuilt assembly and ballast or tank. Select full fill from the measured wet-authority gate, then use approximately half that fill for the intermediate point. On the fixture freeze drain duration, measured flow band, tank geometry and allowed outlet reaction before choosing a flight condition. Use a wet-hold window matched to the drain duration and post-drain window. Start drain after **3 s inside the D pre-release hold band**. Match initial fill within **±5 g** and net drained mass and drain duration within **±10%**, unless calibration requires wider documented bins before confirmation. For A = fixed outer NMPC, B = adaptive outer NMPC and C = PI, use **hold ABC then drain BCA** in block 1 and **drain ACB then hold CBA** in block 2. Keep the second block's drain profile or voltage condition out of tuning. Treat it as a separate transfer condition if it differs from block 1. Water provides a changing-payload experiment. Outlet momentum, slosh and CG movement require separate evidence. [NASA variable-mass dynamics](https://ntrs.nasa.gov/citations/19720026094)

## 3. Measurements

The values below are proposed instrument and logging requirements. Confirm them with static calibration and a dynamic synchronization event before scoring.

| Measure | Requirement and use |
|---|---|
| **Time and stimulus** | Pi monotonic/source timestamps, PX4 output timing, independent force/release event and external sensors on an aligned clock. For braking, aim for alignment error **≤5 ms**, physical ring and stimulus data **≥200 Hz**, gyro source **≥100 Hz**, and gaps **≤20 ms** in the scored window. Record synchronization at both ends of each run and check clock drift. |
| **Controller and actuator** | Save reference, measured state fed to the controller, raw rate/moment request, filtered request, allocated ring/motor commands, command/PWM limit flags, solver state and fallback, and estimator/weight updates. Independently measure actual angles of both rings and compute rates. Log timestamped PX4 output values. Those values are the flight controller's output record. Physical angles come from the ring instrumentation. [PX4 v1.17 actuator outputs](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/ActuatorOutputs.msg) |
| **Independent pose and clearance** | 3D pose **≥100 Hz** and measured floor plane. Target expanded uncertainty **≤0.02 m**, **≤0.5°**, **≤0.03 m/s** translational speed and **≤3°/s** angular rate. Use measured leg geometry to derive lowest-foot clearance. Compare onboard relative heights and XY against the independent reference. Freeze derivative filters before confirmation. |
| **Disturbance and support** | For the fan, record the spatial airflow check, the repeated airflow profile at hover height, the trigger and timing uncertainty. For a later measured-force test, record direction, point of application, integrated linear/angular impulse and actual release with calibrated force/torque **≥200 Hz**. Record any tether load, contact or intervention. The [hover qualification](vehicle/hover_qualification_and_experiment_20261103.md) describes support evidence. |
| **Propulsion and wet properties** | Loaded voltage/current, bench delivered thrust across the declared voltage and command range, and an independently checked flight thrust proxy with uncertainty. Target **≤5%** thrust expanded uncertainty at operating points, **≤5 g** mass uncertainty, and independently timed remaining mass or calibrated mass flow. Log wet/dry CG, inertia, outlet force, tank position and any slosh or spillage. |
| **Compute and communication** | With target Pi and common logging load, report p50/p95/p99/max input-to-command age, missed control releases and solve deadlines, longest command gap, fallbacks and throttling. Proposed entry screen is **≤10 ms p99 synchronous control compute**, **≤1% missed deadlines** for the declared solver schedule, and **zero pairs of consecutive missed command releases**. Verify asynchronous hold behavior as exercised. Record transport liveness separately. [PX4 v1.17 Offboard](https://docs.px4.io/v1.17/en/flight_modes/offboard) |

## 4. Pass and fail criteria

Freeze each window, reference frame, sign convention and uncertainty before the confirmation block. An interval wholly inside a bound passes. A definite exceedance fails. A missing channel, interval overlapping the threshold or stimulus outside its matching bin is **indeterminate** for that metric. A human stop, catch or contact before the required endpoint is **task noncompletion**, including when cause remains indeterminate. Preserve all attempts.

| Test | Pass thresholds | Primary comparison |
|---|---|---|
| **A — loaded model** | Correct physical sign in both directions and axes. On each withheld thrust run, actual ring prediction RMS **≤0.5°**, median ring-motion onset timing error **≤10 ms**, and correct braking-direction prediction on every prescribed reversal. | Withheld actual ring and body-rate prediction. Unresolved sign or timing keeps model-dependent candidates in development. Report peak and tail errors, cross-axis motion and voltage dependence. |
| **B — braking** | Within **1.5 s** of release, enter **±1° and ±5°/s** on the test axis for **0.5 s**, with the hold interval complete by **2.0 s**. Peak opposite-side tilt **≤3°** and absolute rate at first upright crossing **≤10°/s**. A monotone settle can pass the settling and overshoot criteria and receives a separate no-crossing label. | Paired **peak opposite tilt**. Report crossing speed, onset times, rate on the other axis, and time in saturation as separate metrics. |
| **D — disturbance recovery** | During the **1 s before wind onset**, satisfy the joint recovery band. Within **6 s after wind decay**, hold **XY error ≤0.25 m**, **absolute height error ≤0.10 m**, **XY speed ≤0.15 m/s**, **vertical speed ≤0.10 m/s**, **tilt ≤5°** for **0.5 s continuously**. From onset through that window stay **≤1.0 m XY** from the hold target, with **≤0.20 m height loss** from the pre-onset datum, inside the approved physical volume. | Joint recovery time, task completion and containment. Report peak errors and interventions for all attempts. |
| **T — tracking** | Over the fixed motion window, clean paths require **XY RMS ≤0.15 m**, **height RMS ≤0.07 m**, **peak XY error ≤0.40 m**. The disturbed case requires **XY RMS ≤0.25 m**, **height RMS ≤0.10 m**, **peak XY error ≤0.60 m**, and return to **≤0.25 m XY and ≤0.10 m height** within **6 s** of each release, held for **0.5 s** against the moving reference. In the last second of final dwell, terminal XY **≤0.20 m** and height error **≤0.10 m** throughout. | Paired XY RMS against the original scheduled path. Keep reference pauses in the recorded wall-time result. Report saturation, maximum tilt and actual path duration. Intervention or truncated time fails completion. |
| **M0 — wet authority** | At the lowest qualified voltage, the lower measurement bound on available vertical thrust at the unchanged actuator cap is **≥1.15 × wet weight**, accounting for the planned maximum tilt. Verify wet, intermediate and dry fixed-ballast operation and repeatable stationary flow. | Wet thrust reserve and outlet-force evidence. Insufficient reserve or unresolved outlet behavior keeps the drain experiment at fixture or offline level. Recheck if fill is reduced. |
| **M1 — changing mass** | Complete the drain and **5 s afterward** with **height RMS ≤0.07 m**, **peak height loss ≤0.15 m**, **peak XY ≤0.50 m** and **tilt ≤8°**. Use matched scoring duration for fixed wet hold. For an estimator claim, separately require **mass RMS error ≤20 g** against independent truth during the drain. | Primary flight outcome is paired height RMS and completion. Compare mass error separately. Report thrust reserve, saturation and peak XY, and retain the nominal fixed version. |

**Braking onset.** Let t₀ be the recorded neutral input edge for B or independent release for a physical pulse. Use the sign of tilt at t₀ to define the original side. Log raw-request reversal where defined, allocated-command reversal, actual ring crossing through the measured trim when observed, and the first **20 ms** of sustained acceleration opposing return motion while tilt remains on the original side. Time uncertainty includes sampling, derivative-filter delay and clock alignment. Use the first verified signed tilt zero crossing and synchronized gyro to estimate crossing rate. Score opposite tilt through **t₀ + 2 s**. An early intervention leaves a partial extreme and fails completion. The earlier example used a single 10 ms braking interval. [Simulated example](../studies/attitude_learning/sequential_campaign/CONTINUOUS_RECOVERY.md#braking-from-the-worked-example)

**Scoring clocks and datums.** D uses the fixed hold point, the independent height datum and the mean height over the last 1 s before airflow onset for peak height loss. For T, time zero is the recorded reference start and error is evaluated against the intended position at that elapsed time. The disturbed path's recovery hold must finish within six seconds of its release. Derive M1 height loss from the last 1 s before drain or its matched wet-hold marker. Use a shared evaluation grid only across measured or acceptably interpolated data. Retain a separate onboard tracking view for diagnosis.

## 5. Fair comparison and decision

- Freeze the same source/settings snapshot, allocator, output limits, sensing, preview, external reference and recording setup for matched arms. Change only the declared controller or factor. Use external instruments for scoring. Comparing a controller with new sensing is a separate condition. Use one candidate at a time and the same initial reset/warm-up protocol. Retain integrator and learning state across pulses within a run. Reset to the frozen initial policy or observer state between runs.
- Match loaded battery voltage provisionally within **±0.15 V** at the pre-event operating point and log current, pack temperature, elapsed use and conditions. Use two power blocks and the declared orders. Freeze candidate tuning on development runs. Keep entire runs and at least one changed condition out of model fit or tuning.
- Predeclare improvements worth distinguishing. Draft targets are **≥1° less opposite tilt or ≥10°/s less crossing speed** for B, **≥0.5 s faster joint recovery or ≥0.05 m less height loss** for D, **≥0.05 m less XY RMS** for T, and **≥0.03 m less height RMS** for M1. Use the pilot to check that measurement uncertainty and between-run variability can resolve these differences. A controller must meet the task thresholds and show no extra containment failures in the matched cohort to claim an improvement in that condition. Report improvements smaller than the resolution as unresolved.
- Analyze paired differences by run and power block, with intervals and all attempts reported. Pulses inside a continuous sequence share history and are repeated observations. In the paper plot tilt versus rate with command/ring reversal markers, recovery versus impulse and direction, cross-track/height error versus reference, and true/estimated mass versus thrust reserve. Report fallback and timing alongside performance. Use separate larger samples for any population failure-rate claim.

### Run packet

Append these fields to the existing [operating run card](FLIGHT_TEST.md#4-run-card).

```text
Matrix ID / power block / planned order / independent run ID
Controller and installed source/settings hash / pilot, development or confirmation
Site and fixture / named pilot, stimulus operator and recorder / applicable approval
Approved physical volume and clearance / human-intervention limits / landing criteria
Payload mass, CG and geometry / voltage and thrust band / calibrated command limits
Reference, pulse or drain file hash / intended and measured input / release state
Clock-offset and drift checks / calibration IDs / independent channels present
Raw log paths and checksums / limit flags, fallbacks, contacts and interventions
Pass, fail or indeterminate by metric / task completion / not-reached events and reason
```

Archive Pi CSV and bag, PX4 ULog, external sensor files, references and raw stimuli with the run manifest and score export under the run's log folder. Number any repeat as a new attempt. Keep physical evidence and simulations traceable to their source configurations.
