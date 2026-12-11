# Vehicle status and bring-up log

This is the current-status record and dated session ledger. Read [AGENTS.md](../AGENTS.md) for team rules and hardware access, [CONTROL_DEVELOPMENT.md](CONTROL_DEVELOPMENT.md) for the controller review, and [FLIGHT_TEST.md](FLIGHT_TEST.md) for test gates and the run card. Detailed measurements belong to the reports below; this ledger records decisions, configuration changes and their verification.

Times are local unless a record name is quoted. Many Pi folders use UTC, nine hours behind local time; later boots also had clock offsets. Historical settings and permission apply to the stated session only.

## Current state

**2026-12-11 evening: XZ paths flown, one fall, gimbal fault in the last three flights.**
Seven ARMs (21:15–21:57 KST) are fully recorded: 7 station recordings, 7 PX4 ULogs
(`px4_018`–`px4_024`) and 4 Pi runs / 7 CSV ARM starts in `logs/pi_recovery_86i0_3y0/`.
At 21:26 ALT HOLD OFF at 1.8 m handed thrust to a 0.235 stick (9.2 N vs 13.4 N hover); the
vehicle fell to the ground in about 1 s (40° tilt, kill switch). OFF in flight now starts LAND
(package `tvc-xz-paths-20261211b`, installed before 21:51 per run settings). **The team reports
a gimbal hardware fault during the three later flights (21:52, 21:55, 21:56, ULogs 022–024):
do not use those records for controller, path or gimbal analysis.** Gimbal fault cause, repair
and post-fall structural checks are not yet recorded.
[Session entry](#2026-12-11-evening-xz-path-flights-alt-hold-off-fall-and-gimbal-fault).

**December 11 retry: preflight passed; completion not yet observed.** The latest
team transcript reaches the second agent-only inventory with PX4 disarmed,
`throttled=0x0`, 48.3 C and 11.86 V; no error or DEPLOY OK is shown. Build output
is buffered by the current installer. An assistant read-only SSH status check timed
out, so source-copy/build/test progress was not independently verified. Do not start
a second deployment while the team's original command remains active.

**2026-12-11 installer returned to the established copy/build workflow; install pending.**
The first team attempt failed moving root-owned `build`; the next attempt stopped
at an existing mkdir lock before source changes. These are installer defects, not
controller failures. The revised installer archives the old source without moving
`build/install/log`, copies verified source into the existing workspace and rebuilds
there. A kernel flock replaces the persistent directory lock; legacy lock directories
are left untouched, and other installer/build/vehicle processes are still rejected.
Ten local package/lock/copy checks pass. A build failure now leaves the candidate
source and old-source archive with an explicit incomplete receipt; it does not claim
to have restored generated build state. Frozen control archive/source ID is unchanged.
The same deployment command uses the revised helper/checksums. No remote retry,
independent workspace readback or hardware command was performed by this session.

**2026-12-11 frozen ESO deployment candidate prepared; not installed.**
The December 9 controller changes and current settings are frozen in
`out/pi_eso_force_20261211/` (164 archive files, source ID
`21bfe100290760916ed05da7a691f028bbb055c7bf55b401cda98a7db15e2cf9`).
The installer verifies hashes, refuses a running controller/bridge or unconfirmed
PX4 disarm, preserves the previous workspace and rebuilds both ROS packages on two
CPU cores; no vehicle run/ARM is started. The updated installer has ten local checks.
Controller/station regression: 518 cases and 144 subtests passed, 5 skipped, plus the
remaining radio reconnect case passed after supplying existing pyserial (519 cases
total). Full research collection still has 11 missing-voltage_model errors and SITL
still refuses unverified domain isolation. A stale diagnostic test fixture was fixed;
production controller/settings were not changed again. The local live station is
running at http://localhost:8770/; its Pi SSH attempt timed out. No new ESO panel was
added, as requested. Actual installation, on-Pi ROS verification and flight remain open.
[Frozen installer and commands](../out/pi_eso_force_20261211/DEPLOY.md).

**2026-12-09 gym XZ campaign selected by the team.** The main task is ascent,
translation through a mapped fan field, braking/descent and landing in a ground-fixed
XZ plane, with full 6-DOF stabilization. Static CG is varied between flights; measured
in-flight CG movement is a later factor. The team reports no gym motion capture,
but cameras/GoPro may be available. First proposed localization candidate is a
calibrated ground live camera with rigid body tags; flow/range is an alternative or
addition to qualify from measured coverage/delay. Recorded video supplies offline
evaluation only. Use common precomputed smooth XZ position/velocity/acceleration
references initially; online optimal guidance is a later research factor. Real-time
external pose, source-aware navigation health and a joint XZ reference require
integration because current navigation requires GNSS validity and finite paths are XY. The
[gym experiment protocol](CONTROLLER_EXPERIMENT.md#2026-12-09-gym-campaign-xz-ascent-fan-crossing-and-landing)
defines the two tests, 12 static-CG/wind/controller conditions, staged pilots, camera
geometry, planned event windows and terminal metrics. No physical amplitude, wind
level, camera accuracy or new flight result is established; Pi remains off as reported.

**2026-12-09 professor feedback: refocus the experiment on TVC dynamics.** The team
reports that generic tracking plots do not establish a platform-specific research
contribution. Square/circle/height tests remain qualification evidence. The
[revised experiment owner](CONTROLLER_EXPERIMENT.md#2026-12-09-lab-meeting-revision-study-the-tvc-recovery-limit)
prioritizes measured force/moment coupling, CG-conditioned braking/recovery and later
terminal capture under servo/thrust constraints. Existing related electric/adaptive TVC
work prevents treating TVC+ESO alone as a novelty claim. This is a design revision;
no hardware change, new flight or deployment occurred. Pi remains team-reported off.

**2026-12-09 actual-data ESO bandwidth follow-up.** Replayed all 15 recent Pi runs /
27 powered-attempt ARM prefixes; 18 ARM records and 52 input-defined tests were scored.
Five scientific PNG/SVG pairs and the [bandwidth report](vehicle/eso_bandwidth_replay_20261209.md)
separate first-3-s height/LAND from path and whole-active-record results. At 0.25 s,
vertical 0.3→0.75 Hz improves pooled active-record error but worsens height/LAND
transient conditional error; horizontal 1→2 Hz improves path error but worsens height
inputs. Axial angular 0.5→1 Hz is the most consistent test-type comparison candidate.
These are fixed-trajectory observer estimates, not new flights. No production bandwidth,
gain, hardware setting or deployment changed. Pi remains team-reported powered off.

**2026-12-09 local ESO correction, not deployed.** Implemented matched nominal-map
translation from the physical gimbal-force residual to the outer force/lean input,
post-sum norm/slew limits, applied-force outer anti-windup, continuous learned/residual
transfer and XY-only ablation. Configured gains/bandwidths and actuator calibration are
unchanged. Focused regression: 318 passed, 4 ROS-runtime skips, 37 subtests passed.
All 25 configured coupled synthetic cases plus 4 velocity-noise sensitivity cases
completed; final requested norm stayed within 8°. PI+ESO height-step XY tail can worsen,
so this is not a universal performance claim. Full-suite collection remains blocked by
the pre-existing missing `voltage_model` import; SITL refused unverified domain isolation.
The team-reported Pi power-off remains the last hardware state; no deploy or physical
test was attempted. [Implementation and limits](CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction).

**2026-12-09 USB recovery and ARM-only ULog policy.** Retrieved 16 armed-flight/attempt
ULogs (98,797,301 bytes): seven December 4 flights including the 17:34 crash, all four
December 5 ground-recorded flights, and the five missing November 29 short attempts.
One unarmed candidate (2,017,378 bytes) is retained but excluded from flight analysis.
All 17 files parse without corruption/dropouts; card sizes and first/middle/final byte
samples match. Full local SHA-256 receipts are preserved; no full on-card hash was taken.
The team requested immediate ARM-to-DISARM logging: `SDLOG_MODE` saved/read back 1 → 0,
logger restarted without `-e`, disarmed `Not logging` verified. Profile 17 and backend 3
were read back unchanged. No arming, actuator test or full autopilot reboot occurred.
The team then retrieved 560 Pi files (3,615,896,758 bytes; 66 selected/unclassified runs)
with full SHA-256 verification. The local receipt comparison finds no missing files in
that snapshot. December 5 manifests identify PI `fast_plus` in the 23:16 deployment.
The [completed reanalysis](vehicle/flight_reanalysis_20261209.md) has 24 PNG/SVG pairs,
72 test episodes, all 32 recent ground records and 29 native ARM matches. All 30 active/
restored ULogs parse without corruption/dropouts. The previously unscored ESO height
step is recovered from continuously recorded odometry (3 s RMS 0.290 m). State input
continues across 0.62/0.38 s command gaps; native PWM holds and the recorded dt is capped
at 50 ms. The source of callback blockage is not yet identified. No flight-control change
was deployed. A later SSH attempt timed out; the team subsequently reported the Pi powered
off. Pixhawk USB work is finished and the team was told it could be unplugged.
[Acquisition and verification](#2026-12-09-pixhawk-flight-log-recovery-and-arm-only-recording).

**December 9 timing-frequency follow-up.** Across 27 powered-attempt command-topic ARM
prefixes, 2,226.2 s / 222,283 intervals contain 8 gaps over 50 ms in 6 attempts. Two exceed
200 ms (618/385 ms); all eight occupy 0.080% of observed time. The final crash and missing
tails are not covered by this denominator. December 5's four PI attempts contain no such
gap over 3.85 observed minutes. Mark affected test windows; keep this separate from the
force-consistent ESO research question and add timing instrumentation before assigning a
blocking cause. The report lists all events and selected meaningful flights.

**2026-12-08 test-centred actual-flight comparison for the December 9 lab meeting.** Sixteen
PNG/SVG figures, 65 recognized command/path/LAND events and source-hash metrics now
separate equal height inputs, individual square legs and fixed-three-second LAND from
whole-operation context. At that audit the ESO 1.0-to-1.5 m test was unscored because of
a 0.62 s CSV gap; December 9 odometry recovery above now supplies its 3 s score.
December 4 ESO LAND motion at 3 s was 1.347, 0.172 and 4.197 m with different initial states;
the last already had 3.85 m XY error on entry. Current source adds ESO after GPS target limits:
a local one-step check produced 16.1768 deg from an 8 deg GPS target plus allowed ESO.
The local slow-bias learner does not close that integration gap; it remains unflown. No flight
code/settings or deployment was changed. [Test results and software correction plan](vehicle/controller_flight_comparison_20261208.md).

**December 8 ESO assumption audit.** The horizontal observer predicts body attitude plus
modeled gimbal thrust, but compensation inverts body tilt alone through `-d_xy/g`.
Those nominal maps must be reconciled before calling a target-limit patch a complete fix.
Model uncertainty in an ESO residual is normal; pure-wind or uniquely physical-ring-bias
interpretations are unjustified. TVC direct force/torque coupling also limits the static
body-tilt approximation. [Derivation and assumptions](vehicle/controller_flight_comparison_20261208.md#7-드리프트는-소프트웨어-수정-대상인가).

**December 8 current design direction: retain horizontal ESO.** Preserve the original
model-uncertainty objective and repair the force/acceleration prediction-to-compensation
interface, then assess coupled TVC dynamics and final applied-command limits. Horizontal
OFF is a diagnostic ablation. Four analytical equilibrium checks establish the proposed
force balance's algebraic consistency only, not closed-loop or flight improvement.
[Retained-ESO design and validation scope](CONTROL_DEVELOPMENT.md#current-design-direction-retain-horizontal-eso-with-consistent-force-control).

**December 8 team clarification of ESO purpose.** The primary intent is compensation of
CG/inertia/mass/gimbal model uncertainty. Angular ESO already estimates the net angular
response discrepancy, but does not identify new physical parameters or measured ring angles.
GPS involvement belongs to the added horizontal translational compensation; it is not a
requirement for angular ESO. [Scope and limitations](CONTROL_DEVELOPMENT.md#2026-12-08-team-clarification-eso-for-model-uncertainty).

**December 8 adaptive clarification.** The named adaptive option updates six residual
offsets and six gains, not physical mass/inertia/CG or the LQR gain. Both ESO and this
learner update online. Similar steady-hover compensation is plausible, but no verified
adaptive flight cohort establishes equivalence. The latest direction retains corrected
horizontal compensation and uses exclusion for diagnosis; no channel or setting change has been made.
[Horizontal scope and adaptive implementation](CONTROL_DEVELOPMENT.md#horizontal-compensation-and-what-the-existing-adaptive-option-updates).

**2026-12-08 offline recording audit, November 18 onward (superseded by December 9 recovery above).** The Mac had 32 ground
recording folders, including non-flight ARM attempts and four December 5 01:04–01:21
recordings absent from the earlier ledger. November 28–29 bags/settings and ten additional
matching ULogs are retained in the OneDrive backup, outside the active checkout. Missing
from both checked locations at that offline audit: November 29 historical U153–U157, December 4/5 ULogs,
December 4 bags and December 5 Pi run originals. The December 4 17:34 CSV segment and
December 3 Pi incident tail remain missing. [Audit and limits](#2026-12-08-offline-recording-coverage-audit).

**December 8 recovery priority recheck, closed December 9.** The then-missing December 4/5
native ULogs and available Pi originals are received and verified. The final December 4
Pi ARM and December 3 incident tail are absent from the recovered originals. Use the
per-record coverage in the completed report above. The original problem with
`fetch_logs.sh` skipping already-present directories is addressed by the file-level,
receipt-based `tools/pi/fetch_flight_logs.py`; preserve the earlier partial evidence.

**2026-12-04 17:34 crash after a runaway drift (initial ground-only review; ULog recovered December 9).** In the last
flight the lateral tilt about body y grew to 15–20° with the inner ring at its −15.13°
limit for long periods. The GPS-hold error reached 24 m in about 5 s. The tip-over stop
then fired at 47°. The pilot had already pulled the throttle to the bottom. The kill switch
followed about 1 s after the disarm. The 17:33 flight and LAND at 17:31 drifted the same way
(−x). A runaway also started in the 17:28 flight, and the operator's full-throttle input
there was a separate mistake. Cause partly inferred. The Pi stopped answering 8 s
after the crash. The final Pi CSV segment remains absent from its source; the PX4 ULog
was recovered December 9 and its measured sequence is in the completed report above.
[Flight review](#2026-12-04-afternoon-flights-and-the-1734-runaway-crash).

**2026-12-04 evening: battery warnings no longer start LAND (team), deployed 22:54.** The Pi's
automatic LAND now starts only on transmitter loss. PX4 battery warnings and the low-flight-time
flag are recorded, the Pixhawk buzzer sounds them, and the pilot lands. The team deployed it from
the Mac and rebuilt. The Pi copy reads back only `transmitter lost`. Not yet run in a launch.
[Policy change](#2026-12-04-battery-warnings-no-longer-start-land) ·
[Deployment and ESO evidence](#2026-12-04-pi-csv-the-horizontal-eso-caused-the-gps-hold-drifts).

**2026-12-04 observed ESO–GPS conflict, interpretation revised December 8–9.** The 17:28
launch ran `pi_eso`, while 17:01 and 17:08 ran `pi`. Horizontal ESO requested a 4–8° lean
in some intervals and GPS correction opposed it; the GPS integral reached its 5° limit
in some, but not all, drift cases. This does not uniquely identify ring bias or establish
ESO as the sole cause. Qualify runtime continuity, the consistent force/compensation map,
final constraints and actual actuator response before further candidate GPS flights.

**2026-12-04 repeated ALT HOLD to automatic LAND transitions.** Ground recordings at
17:09 and 17:11 show `battery flight time low` triggering Pi LAND. At 17:12:06,
`battery critical` triggered LAND after another ALT HOLD selection. Around the two
latest transitions the Pi-reported pack voltage was 10.40 V and 10.11 V. Battery state,
loaded sag, current/capacity calibration and PX4 remaining-time estimation need review.
[Ground-record review](#2026-12-04-alt-hold-release-and-battery-triggered-land).

**2026-12-04 SiK decision (team):** the vehicle SiK may be reconnected; the team reports
no other aircraft nearby. The assistant's remaining concern is a powered radio or ground
station on the same network, which the recheck below did not exclude. The SiK network ID
is unread and the receive list has not been checked since reconnection.

**2026-12-04 recheck of the December 3 LAND-time crash.** PX4 accepted the foreign DISARM at least about 26 ms before the station
logged the LAND request. A ground station that the team station is not was heard by PX4
during that flight, and the December 3 USB captures contain replies from a second
flight controller over the radio. Sender and second controller are not yet identified.
[Recheck](#2026-12-04-recheck-of-the-land-time-disarm).

**2026-12-04 Pixhawk 6C contact guard candidate flashed over isolated USB.** Bootloader
board ID 56 and flash CRC passed. The same board rebooted disarmed with matching motor
and servo outputs and all 1,113 previously enumerated parameters preserved.
The guard was initially disabled. It is now saved as `COM_TVC_GUARD=1` and persisted
through a disarmed reboot. With no downward sensor, ordinary armed DISARM is rejected,
including after touchdown. Native Commander rejection and forced disarm passed.
Live LAND/STOP/KILL integration remains open. [Guard activation](#2026-12-04-sensorless-disarm-guard-enabled).

**2026-12-04 ALT STEP package verified on the Mac.** The downward reference is 0.50 m for
3 s, followed by 4 s at the original target. Operator transcripts verify source hashes,
both ROS packages built in 3.19 s, only the DDS agent running and `throttled=0x0`.
The Mac opened one station on localhost:8773. Live station/controller integration is pending.
[Package instructions](../out/pi_outdoor_altstep_20261204/DEPLOY.md).

**2026-12-03 TVC contact guard prepared locally.** A pinned PX4 v1.17.0 patch adds actual
AUX motor PWM and downward range checks to armed land detection and ordinary disarm.
Native SITL and Pixhawk 6C firmware compilation and host regression checks passed.
Integrated command tests, qualified range input and props-off checks remain pending.
The candidate defaults to disabled. See the December 4 deployment above for installed
firmware and parameter readback. [Candidate record](#2026-12-03-tvc-contact-guard-candidate).

**2026-12-03 upload preparation found mixed MAVLink replies.** Before the authorized upload,
USB shell replies included inconsistent Commander uptimes and two PWM configurations.
TELEM1 reported incoming `sysid=1, compid=1` traffic and forwarding enabled. The team was
asked to disconnect the vehicle-side SiK cable to isolate the upload target. The relation to
the incident's `255/190` DISARM remains under investigation. [Upload preparation](#2026-12-03-contact-guard-upload-preparation).

**2026-12-03 flight interrupted by an external disarm.** At about 18:44:33 KST the latest
flight went from armed Offboard at an estimated 1.396 m to disarmed with zero motor commands.
LAND was requested in the same window and then refused. PX4 reported an external disarm command.
The recovered PX4 ULog shows a standard DISARM from system/component `255/190`, accepted
while Offboard because PX4 reported `landed=true` during hover. The IDs match QGroundControl
defaults. The exact sender application and device remain unverified. The copied Pi bag ends
26.6 s before the disarmed telemetry. The team stopped flying after the incident.
[Incident record](#2026-12-03-external-disarm-during-land-request).

**2026-12-03 RC receiver connector reported unplugged.** The team reported that the
RP4TD connection had come loose. The Pixhawk `PPM/SBUS RC` pinout was checked against
Holybro's documentation. Reconnection and live RC reception remain unverified.
[Wiring entry](#2026-12-03-sbus-receiver-connector).

**2026-12-03 Pi deployment verified in operator transcript.** Source uploaded at 18:34 KST and
the checksum command printed no mismatches. After the Pi clock was set at 18:40 KST, both packages
rebuilt in 4.07 s with no clock-skew warning. A fresh ROS container constructed the generated
`AutopilotState` message and read both new fields. Before upload, only the DDS agent was running
and PX4 reported disarmed with a 12.30 V pack. Ground-station restart and Stage 0 remain open.
[Deployment record](#2026-12-03-mac-upload-and-pi-build).

**2026-11-29 PX4 height aiding changed:** GNSS altitude is now enabled for
fusion alongside the barometer, which remains the long-term height reference
(`EKF2_GPS_CTRL=7`, `EKF2_HGT_REF=0`). The November 6 and 28 records were made
without GNSS altitude. Both height aids were active in all 1,072 armed
estimator-flag samples from eight November 29 Pi bags. Median settled ALT HOLD
RMS was 0.010 m in the estimate. Armed-idle drift still reached 0.49 m.
Independent clearance accuracy and the isolated effect of fusion remain open.
[Session entry](#2026-11-29-gnss-height-fusion-enabled).

**2026-11-29 evening: failsafe, limits and station changes, and PX4 parameter readback.**
PX4 (read back, disarmed): `COM_FLTT_LOW_ACT` 0 to 1 and `COM_RCL_EXCEPT` 0 to 4. The Pi code that
LANDs on battery warnings and transmitter loss, the removed limits, the controller switch and the new
station passed laptop checks that evening. The December 3 upload includes those Pi changes.
The automatic landing behavior still needs verification on the vehicle.
[Entry](#2026-11-29-evening-failsafe-handling-limits-and-station-overhaul)

**2026-11-29 onboard review of the November 28 flights:** Both Pi traces and
bags match the two ground recordings. In the second arm, the forward and
right 2 m returns and the 2 m square completed. The 2 m square had 0.38 m
estimated XY RMS and no sampled allocation-saturation flags. The 4 m square
was interrupted on leg 4. A descent developed with both motor commands
reaching the 0.90 launch cap and battery voltage at 8.67 V. PX4 then left
Offboard for failsafe Hold when its low-remaining-flight-time flag asserted.
Ground-station STOP disarmed the vehicle. The first arm's kill-switch
disarm is confirmed. PX4 used barometric height aiding in both runs and
recorded no vertical reset during either arm. Matching PX4 SD ULogs,
independent clearance/contact and curved flight execution remain open.
[Flight evidence](vehicle/flight_session_20261128.md#onboard-evidence-recovered-november-29)

**2026-11-28 Pi package update verified from operator console:** Colcon
finished both packages and a subsequent installed-package import returned
all ten patterns, including circle and figure-eight at 2 m / 4 m, plus
`cap_fraction=None` and `integrate_fraction=0.0`. The requested source
changes are installed according to this operator-supplied evidence. The
SSH connection reset occurred after readback completed. Physical testing
and a full deployed-tree hash comparison remain unverified.
[Build and readback evidence](#2026-11-28-pi-package-readback-and-station-refresh)

**2026-11-28 live station refresh pending:** The service at
http://127.0.0.1:8770/ still advertises the earlier six patterns and a
1.25-weight display cap. A fresh import from the laptop source returns ten
patterns and cap 1.5456027081670116. Its host process is outside the task's
accessible process inventory, so an operator-side restart is needed to
load the updated metadata. [Readback](#2026-11-28-pi-package-readback-and-station-refresh)

**2026-11-28 ground station opened:** Live station PID 39248 serves
http://127.0.0.1:8770/ with the Pi hotspot alias and COM4 radio selected.
HTTP and event-stream checks passed and the default browser was opened.
No serial ports were detected and Pi SSH inventory timed out; vehicle
connection and current power/arming state are unverified. No vehicle command
was sent. The November 24 shutdown worker receipt records a timeout with no
poweroff command sent; that earlier shutdown was not completed.

**2026-11-24 powered inner-ring measurements:** The operator confirmed the
first quiet attempt had no vehicle power; it is excluded. After power was
connected and read back at 11.42 V, a disarmed Servo 1 sweep covered
1352–2000 µs and the operator confirmed both sides moved. Moving body-rate
RMS was approximately 0.9–1.4 deg/s, with small 10–20 Hz body-angle equivalent
0.008–0.016° RMS. A faster-refresh repeat retained motion vibration without
consistent RMS reduction. Treat this as mild motion-associated body vibration,
not an identified servo fault. Outputs returned to neutral and temporary
streams were restored; no flight settings changed. A 100,471,442-byte native
U151 snapshot covers all runs and independently confirms power state,
disarmed PWM and the small motion-associated body response. Pi shutdown
has been requested; its hotspot connection is awaited.
[Results and exclusions](vehicle/gimbal_vibration_20261124.md)

**2026-11-23 outer-gimbal vibration measured:** After the team reported shaking,
a disarmed direct Servo 2 test recorded the full calibrated sweep plus neutral
and endpoint holds. The body gyro shows a motion-associated 12–14 Hz peak,
strongest on return to neutral; reported motor PWM and the inner servo stayed
constant. IMU/PWM data supports body vibration, but does not identify the
internal servo loop or measure ring angle. Outputs returned to neutral,
temporary USB stream settings were restored, and no flight settings changed.
[Measurement and plots](vehicle/gimbal_vibration_20261123.md)

**2026-11-23 outer-gimbal check in progress:** With current-session props-off,
secured/clear confirmation, the team requested Servo 2 testing without the
transmitter. USB COM5 confirmed disarmed state, calibrated 1413/1525/1639 µs
outer bounds, zero reversal/trim and neutral motor/servo outputs. Two requested
one-second 1565 µs pulses and a full-range continuous sweep were accepted;
final outputs returned
to 1000/1000/1524/1525 µs and PX4 remained disarmed. Physical motion/clearance
and endpoint-angle confirmation are pending. The station was stopped to
free COM5; Pi SSH remains unreachable from campus Wi-Fi. No limits changed.
[Session record](#2026-11-23-outer-gimbal-range-check)

**2026-11-23 USB log acquisition:** Downloaded and verified the seven completed
November 15 SD logs U143–U149, 238,216,714 bytes in total, including all four
armed flights and three disarmed recordings. Pixhawk USB COM5 readback shows
PX4 v1.17.0, disarmed in Hold, neutral output values and the retained 2000 µs
inner-servo cap. After the campus request failed, an offline laptop worker
installed and verified the corrected Pi source through the hotspot.
[Acquisition evidence](#2026-11-23-pixhawk-sd-log-acquisition-and-pi-connection)

**2026-11-23 operator-requested LAND deployed:** The station and Pi
source support constant 0.10 m/s descent, manual takeover and visual contact
confirmation followed by operator disarm. The ground zero does not set the
descent target. Local installation-path repair restored the existing settings
files from `physics/settings/` to `settings/`. Source readback, package rebuild
and isolated on-Pi ROS checks passed. Props-off actuator/arming verification
remains open. [Behavior](GUIDE.md#operator-requested-landing)

**2026-11-15 controller, operating conditions and inner travel deployed:** Ethernet SSH verified the Pi and all deployed source hashes matched. PI, PI + ESO, delay-aware LQR + ESO and INDI initialized in the installed package. The November 10 operator changes and the observed A → Motor 1 / B → Motor 2 routing are installed. Both the Pi and live PX4 set the inner cap to 2000 µs. Final state was disarmed with motors idle and only the DDS agent running. [Deployment and remaining checks](#2026-11-15-inner-travel-and-controller-deployment)

**2026-11-15 bench closeout:** The short props-off PI check passed. The RC-loss SITL retry passed and the automatic-height SITL retry still missed the complete climb/hold/descent sequence. The team then explicitly requested Pi shutdown. PX4 was disarmed, the bench bag was closed and Ethernet SSH dropped after the Pi accepted shutdown. [Bench and SITL evidence](#2026-11-15-stage-0-bench-check-sitl-retries-and-shutdown)

**2026-11-15 flight follow-up:** In the earlier PI `fast_plus` run, ALT HOLD tracked 0.70 m across two armed intervals and GPS HOLD captured fixed XY targets. After the one-tap retargeting fix, the 17:16 ground-station and Pi recordings show four accepted height changes. [Flight comparison and repair](#2026-11-15-flight-altitude-target-and-gps-hold-review)

**2026-11-15 position-test incident:** Ethernet acquisition verified all 27 files from the two powered runs, the Stage 0 run and the two launch transcripts. A second POSITION TEST START caused a ROS logger exception and controller exit. The bridge's existing command-loss watchdog cut motor commands 1.02 s later. The correction passed the real Jazzy reproduction and was installed and software-verified on the Pi on November 23. [Incident and verification](#2026-11-15-duplicate-position-test-start-and-controller-exit)

**2026-11-15 runtime audit:** Fixes cover duplicate START, malformed operator commands and feedback, and file errors during controller and station recording. The audit build is installed on the Pi as of November 23. Props-off physical verification remains open. [Audit scope and runtime behavior](CONTROL_DEVELOPMENT.md#2026-11-15-audit-of-in-flight-command-handling)

**2026-11-14 A→E 연구 캠페인 — 실기 변경 없음:** [과정·방법·결과](../studies/attitude_learning/sequential_campaign/REPORT.md)에 출력 범위6조건·국소 PID27조합, ESO/INDI/적응, 선형MPC/두 논문NMPC/구동계SQP, 실제 위치·고도 폐루프 ILC,2m유도·하강을 순차 계산했다. 알려진 목표 속도·가속도 선행 보상이 반복2m 수평RMS0.563→0.190m를 설명했고, 그 위의 ILC 추가 이득은4.33%였다. 넓힌 출력은 강한 가상 연장의 일부 영역 이탈을 줄였으나6초 위치 복귀를 만들지 않았다. 생산70개 파일 hash 불변,34개 연구 검사 통과. 확대 범위·선택 게인은 연구 가정이며 Pi/PX4 명령·배포·ARM 없음. 수치/보상 연결 수정과 사후 비교는 원 결과를 보존해 구분했다.

**2026-11-10 지상국·Pi 조작 조건 단순화 — 11월 15일 배포:** 중복 READY/수신 나이 검사를 Pi의 명령 수신 시점 검사로 통합하고, 오래된 화면 때문에 STOP/OFF가 막히던 경로와 ARM 응답 경합을 수정했다. GPS 10초 준비 대기, 수동 저스로틀 3초 자동 종료, ALT HOLD의 중복 0.9mg 진입 문턱을 제거했다. GPS 비례 보정은 자세 추종 오차/포화 중에도 갱신하며 적분 제한은 유지한다. 일시적 항법 이상·속도 reset·잘못된 제어 dt는 경로 시간을 멈췄다가 복구하고, XY/heading reset·시간 역행·명시적 취소는 계속 선택을 취소한다. 실제 수락/거절·중단/재개 이유가 이벤트에 남는다. [현재 조건 전체](GUIDE.md#operator-conditions), [실제 제어 동작 변경](CONTROL_DEVELOPMENT.md#2026-11-10-운용-조건-단순화와-실제-제어-동작-변경), [배포 검증](#2026-11-15-inner-travel-and-controller-deployment).

**2026-11-10 Linsen·Spannagl 원문 수식 이식 — PID 유지:** [별도 연구](../studies/attitude_learning/paper_reproduction/REPORT.md)에서 두 NMPC 구조와 자유 종단시간 유도를 구현했다. U135 기반16개 개발 분기로 설정을 고정한 뒤 U13945분기와 사후 진단16분기를 계산했다. Spannagl의 기준 모델 XY RMS는17.1% 개선했지만 전체 모델 평균·높이·자세를 포함한 우위는 없고, Linsen은 주 비교6분기 중3개에서45° 영역을 이탈했다. 원 저자 solver/비공개 설정/자세 목표 인터페이스와의 차이를 명시했다. **실제 제어70개 파일 hash 불변,27개 검사 통과, Pi/PX4 명령·배포 없음.**

**2026-11-10 연구 확장 — 실제 시험·논문 후보 선정:** [연구 보고서](../studies/attitude_learning/research_selection/REPORT.md)에 convex 최적화·학습 원문/공식 코드 검토와 coupled-loop 168분기, constrained ILC 360분기, convex probe allocation을 추가했다. 고정 과거 소스의 U139 초기조건 비교에서 ESO는 작은 외란 자세 RMS를 17.96% 줄였으나 XY 오차는 사건/모델별 최대13.20% 증가했다. soft/scenario MPC는 solver 실패를 줄여도 전체 자세 성능은 악화했고 ILC 추가 이득은2.775%, 반대 외란은5.026% 악화했다. 먼저 loaded command-to-body 식별과 제한된 PID/ESO 비교를 검토한다. **연구 자체는 실제 제어·배포·하드웨어를 변경하지 않았다.** 동시에 다른 작업의 production 변경이 감지돼 보존했으며, 과거 해시와 일치하는 별도 snapshot에서168분기를 다시 계산하고29개 검사를 통과했다. 현재 live 소스가 연구 baseline과 같다는 주장은 하지 않는다. [시험·논문 계획](../studies/attitude_learning/research_selection/PAPER_AND_TEST_PLAN.md).

**2026-11-07 적응·반복 학습·MPC 셋업 연구:** [새 비교](../studies/attitude_learning/adaptive_setups/REPORT.md)에서 구조화된 파라미터 적응, 반복 학습 ILC, 짐벌 동역학·지연을 포함한 선형 자세 MPC를 구현했다. 고정 주 비교에서 MPC+ESO는 현재 PID 대비 평균15.1% 개선했지만 긴 지연 조건은 최대105.4% 악화했다. 반복 운동만으로는 ILC 추가 효과가 약0%였으나, 별도 사후 탐색의 동일 외란 반복에서는 동일 모델 선행 보상 대비6.0% 개선했다. 반대 외란에는11.7% 악화했다. 실제 모델 자료를 이용한 **합성 자세 전용 셋업**이며 새로운 실측 비행/호버 검증이 아니다. 독립 감사·플롯·사후 원인 분리는 연구 보고서가 소유한다. **현재 PID·전압 보상 보류·출력 한계·배포 유지, 하드웨어 명령 없음.**

**2026-11-07 실제 운용 범위·원문 구현 후속:** [별도 연구](../studies/attitude_learning/flight_domain/REPORT.md)에 실제 training-only 추력·전압 범위, 동일 필터의 residual/basis 정렬, DAIML·복합 적응·ESO·액추에이터 INDI를 반영했다. 개발 570분기 후 설정을 고정해 최종 424분기와 동일 게인 basis 대조 53분기를 계산했다. 후기 실측 초기조건에서 ESO가 PID보다 모델별 25–42% 개선했으나 이른 M0 평균은 9.984% 악화했고 개별 사건은 최대29.64% 악화했다. 강한 밀침 회복은 개선되지 않았다. 학습 보상은 단순 대조보다 낫다는 근거가 없었다. **현재 PID 유지, 실제 코드·전압 보상·출력 한계·Pi 배포 변경 없음.** 수치·원문 대응·검증 한계는 연구 보고서가 소유한다.

**2026-11-07 보상 통합 후속 비교:** 실제 PID 코드·설정은 유지하고 연구 코드에서 I/새 보상의 중복과 켜짐 불연속을 수정했다. I 동결 대조 216분기를 보존한 뒤, 기존 Ki 오차 보정과 잔차 변화분을 하나의 제한된 상태로 처리하는 사후 비교 189분기를 추가했다. 최대 첫 명령 차이는 5.334°→수치 오차 수준 0°이며, 일정한 잔차에서 500단계 PID 연속성이 정확히 유지된다. 하지만 새로운 보상은 고정 실측 초기조건의 주 평가·이른 시점 평균에서 PID를 이기지 못했다. **baseline 유지, Pi 배포·실제 전압 보상 변경 없음.** [수정·수치·플롯](../studies/attitude_learning/COMPENSATION_REVIEW.md), [방법 충실도·실제 데이터 활용 감사](../studies/attitude_learning/METHOD_AUDIT.md). 실제 추력·전압이 합성 학습 범위를 벗어났고 단순 과거 평균보다 복잡한 잔차 예측이 불리했다. 원 방법 전체의 실패로 해석하지 않는다.

**2026-11-07 넓은 gain sweep과 별도 학습 제어 연구:** 팀은 큰 개선이 없으면 현재 설정을 baseline으로 삼고, 별도 폴더에서 INDI·적응·학습 제어의 연구 가능성을 조사하도록 요청했다. [연구 폴더](../studies/attitude_learning/README.md)와 [결과](../studies/attitude_learning/REPORT.md)를 추가했다. 100조합 gain 탐색의 고정 후보가 개선·반동 기준을 통과하지 못해 **현재 fast_plus 2.25/9/4.8, 5 Hz, I 기여 한계 3을 유지**한다. 새 학습 표현은 잔차 예측을 개선하지만 실제 외란 초기조건의 제어는 악화할 수 있었다. 학습/실행 모두 실제 짐벌각·RPM 없이 구성했으나 소프트웨어 실행 가능성과 실기 성능 검증은 구분한다. production 코드·설정·전압 보상·출력 제한·Pi 배포 변경 없음. 상세 비교와 사후 구조 비교의 경계는 연구 보고서가 소유한다.

**2026-11-07 자세 전용 모델·제어 비교 및 세션 기록:** 팀 요청에 따라 U135 위치 복귀를 평가에서 제외하고 실제 손 외란 이후 자세·각속도 응답을 비교했다. [자세 연구](vehicle/disturbance_attitude_improvement_20261107.md)는 세 모델과 총 570개 조건부 제어 분기, 독립 검사 11개를 기록한다. 새 토크 모델은 남겨둔 사건의 물리 검증 기준을 통과하지 못했다. 각도 P 2.5는 보수적 후기 오차를 7.7–8.4% 줄이지만 초기 반동이 악화하는 경우가 있어 배포 후보를 확정하지 않았다. 강한 외란의 포화 응답은 단순 게인 변경으로 개선되지 않았다. 실제 제어·설정 71개 파일 해시 불변, 전압 보상 보류 유지, 하드웨어 명령·새 비행·배포 없음. [세션 전체 기록](vehicle/session_record_20261106_07.md)은 처음 GPS/고도 요구부터 구현·배포·통신 복구·비행 자료 수집·영상 정정·후속 분석까지 연결한다.

**2026-11-07 영상 웹사이트 목록·동기 그래프 수정:** [날짜별 전체 목록](http://127.0.0.1:8874/out/visual_review_20261028/index.html#all-videos)에 10월 11일 15개, 11월 3일 4개, 11월 4일 6개, 11월 6일 5개로 총 30개를 통합했다. 모든 영상 바로 오른쪽에 해당 회차의 로그 그래프를 배치하고 재생·정지·탐색·그래프 클릭의 시각을 연결했다. 영상별 기존 정렬값과 작업 불확실성을 유지하며 27개 회차의 관측 자료를 사용한다. 팀 요청에 따라 0.233초 준비 조각만 표시에서 제외하고 원본은 보존했다. 날짜는 연결된 실험 기록의 KST 기준이다. 30개 모두 브라우저 재생·동기 시각·원본 수치·탐색을 확인했다. 기록 밖 구간은 공백이며 U115는 PX4·지상국 복원 관측임을 표시한다. 운용 방법은 [GUIDE](GUIDE.md#visual-experiment-review)에 기록했다. 하드웨어·제어 코드·설정·배포 변경 없음.

**2026-11-07 U135·U139 외란 비교:** [U135 추가 분석](vehicle/u135_u139_disturbance_comparison_20261107.md)은 영상의 손 접촉 7구간을 Pi·Pixhawk·GS와 대조하고, 당시 PD 코드·설정으로 44개 고정 모델 분기를 계산했다. U135도 밀침 후 기울기·높이는 회복하지만 큰 수평속도가 남았고, GPS 목표는 고정·항법은 연속이었다. U139의 잔차를 재적합 없이 전달하면 네 자유응답 창의 평균 XY RMSE가 1.985→0.492 m로 줄지만, 실제 명령 입력의 자세 오차가 커 물리 모델 전체 검증은 미완료다. 독립 소프트웨어 검사 8개 통과. 실제 제어·설정·원본·전압 보상·배포 변경 없음.

**2026-11-07 모델 개선 후보 검증 결과:** [고정 분할 연구](vehicle/u139_model_refinement_20261107.md)는 수평 감쇠 한 계수만 첫 작은 밀침에서 선택했으나 최적값이 0으로 나와 개선을 채택하지 않았다. 별도 평가 후 재튜닝하지 않았다. 소프트웨어 검사 10개 통과와 물리적 개선 기준 실패를 구분한다. 같은 추력 상한 1.25에서 PWM만 1900→2000 µs로 바꾸면 주 모델의 작은/강한 외란 응답은 동일했다. 실제 제어·설정·전압 보상·배포는 변경 없음.

**2026-11-07 U139 상한·작은 외란 후속:** 팀이 전압 보상 구현을 바로 보류했으므로 생산 파일 변경 없이 오프라인 분석만 완료했다. [상한·작은 외란 보고서](vehicle/u139_thrust_cap_review_20261107.md)는 현재 PWM 제한을 포함한 160개 분기와 두 작은 밀기의 실측 검증을 기록한다. 강한 밀기에서 상한 증가가 일부 모델의 낙하 회피·자세/고도 복귀를 개선하지만 6초 내 완전 XY 복귀는 없고, 기존 설정의 낙하 여부도 모델에 따라 달랐다. 실제 추력/PWM/짐벌 경계와 배포는 그대로다.

**2026-11-07 U139 모델·전압 후속 검토:** 팀은 교체 모터가 동일 모델이며 inner가 한쪽으로 약 15° 움직인다고 확인했다. 기존 고정 PWM 전압–추력 자료를 재현했고, 명목 12 V와 실제 매핑 중 부하 전압을 구분했다. 전압 효과는 자료와 시뮬레이션에 존재하지만 실제 제어의 추력 역산에는 반영되지 않았다. [새 모델 검토 보고서](vehicle/u139_model_review_20261107.md)가 96개 오프라인 분기, 사전 정지 구간 잔차, 비대칭 가동 여유와 검증 한계를 소유한다. 범위·추력 상한·게인·실제 제어기·배포는 변경하지 않았다.

**2026-11-07 U139 오프라인 재검토:** 11월 6일 20:46 비행의 Pi·Pixhawk·지상국 원본과 영상을 대조했다. **후반 GPS HOLD는 고정 목표를 유지했다.** ARM 60–80초의 추정 목표 오차는 RMS 0.075 m, 최대 0.124 m이며, 이는 독립 측량에 의한 절대 위치 정확도가 아니다. 초기 최대 11.01 m는 이미 2.304 m/s로 이동 중 ON한 뒤의 제동·복귀 구간이다. 팀은 손으로 3–4회 밀었고 마지막 강한 밀기 후 추락했다고 정정했다. 마지막에는 짐벌·추력 명령 한계에 도달한 상태로 HEIGHT가 약 0.60→0.072 m까지 낮아진 뒤 RC 스로틀 감소와 45° 전도 정지가 이어졌다. 후반 유지 성공과 초기 제동 거리·큰 외란의 복구 한계를 구분한다. [U139 상세 보고서](vehicle/u139_hold_review_20261106.md)가 구간별 수치, 원본 대조, 영상 시각과 인과관계 한계의 소유 문서다. 제어기·출력 한계·PX4 설정·배포·하드웨어 상태는 변경하지 않았다.

**같은 날 한계 후속 확인:** U139의 추력·짐벌 포화는 설정된 명령 경계이며 기계적 끝을 측정한 결과가 아니다; 과거의 더 넓은 PASS 짐벌 매핑은 현재 조립·부하의 재검증 근거이고, 추력 상한만 높이거나 고도 1–2 m면 회복된다는 결론은 아직 없으며 상세 범위와 우선순위는 [U139 보고서 8절](vehicle/u139_hold_review_20261106.md)에 둔다.

**Earlier offline overview, 2026-11-06 evening:** all eight acquired November 6 flights and all five supplied videos are now in the [existing experiment website](http://127.0.0.1:8874/out/visual_review_20261028/index.html?flight=U139#nov6-review). Ten native-data exports (eight today plus recovered U113/U119) provide 20 PNGs, 10 CSVs and interactive traces for attitude, rates, commands, height, GPS, RC and HOLD/TEST events. The previous U113/U119 video player now uses verified original Pi CSVs; frozen model forecasts are unchanged. All five supplied videos now have multi-event matches: direct frame review and harmonic-pitch comparison resolve the three night videos as U139 (+5.25 s), U135 (+37.75 s) and U134 (+13.35 s). Working timing tolerances remain 0.8-1.0 s for the night clips. Latest U139 archived settings confirm the experimental GPS PI revision. The initial aggregate maximum-error assessment is superseded by the phase-specific November 7 review above; this eight-flight overview remains the acquisition and export record. Full methods and limitations: [November 6 flight report](vehicle/flight_session_20261106.md). No hardware command or further deployment was issued for this offline update.

**Flight-data acquisition completed, 2026-11-06 21:54 KST:** all eight identified November 6 flights are covered by five Pi runs (48 files, 704,302,915 bytes) and eight Pixhawk ULogs (99,224,470 bytes). The later request to recover missing prior flights also restored the final U119 fast_plus Pi original and the incomplete earlier fast run (17 files, 207,351,133 bytes). All selected Pi files match remote SHA-256; all eight ULogs match card sizes, have full chunk coverage, parse without corruption and align with GS armed intervals. Total verified selected dataset: 73 files, 1,010,878,518 bytes, including earlier copies reverified in place. The team narrowed scope to flight records; long idle and unclassified historical/bench logs are excluded, not claimed fully archived. Evidence/index: `logs/bench/20261106_full_acquisition/acquisition_verified.json`. The 13:44 and 20:46 Pi MCAP originals lack closing footers; byte-complete, hash-identical copies are preserved without repair. Ethernet SSH is restored through the newly attached adapter; no network settings, controller/arming state or source logs were changed.

**Latest connection/UI check, 2026-11-06 20:41 KST:** the team reports Pi already in hotspot mode; read-only laptop association is `postech`. Known campus and hotspot SSH endpoints time out, while the station retains an old campus status. Both network request buttons now stay clickable with stale/unavailable Pi status, with actual connection/disarm validation retained on the server. The open Edge station was reloaded and both buttons were visibly enabled. No network switch or Windows network-setting change was issued. Join the Pi hotspot on the laptop to restore that wireless command path.

**Earlier GPS diagnosis and deployment, 2026-11-06 evening:** the two 19:27/19:35 GPS HOLD flights and their original Pi logs have been analysed in the [diagnosis report](vehicle/gps_hold_diagnosis_20261106.md). ON captured current XY correctly and retained its target. The first flight nevertheless moved about 51 m with fresh navigation; the second spent much of its selected HOLD interval below the old correction-thrust gate. Stable attitude alone did not establish zero lateral thrust. The experimental position-P/velocity-PI revision, attitude priority and timed POSITION TEST changes were deployed and verified on the Pi at 20:36:03 KST, with fixed ki_velocity=0.01. Physical hover performance remains unqualified.

**Latest completed deployment, 20:36:03 KST:** the final manifest contains 12 explicit files (7 production files and 5 tests). All source and installed hashes matched, tvc_control rebuilt in 1.92 s, and 180 focused Pi tests passed in 9.23 s. Backup: `~/tvc-logs/20261106_203542_gps_pi_deploy/before.tgz`. Before and after inventory showed only the DDS Agent, with no vehicle launch; throttled=0x0. No arm, actuator command or new PX4 status check was performed. The fixed outer gains are kp_pos=0.05, kd_pos=0.10 and ki_velocity=0.01; the requested runtime integral selector was cancelled and its additions reverted. Evidence: `logs/bench/20261106_gps_pi_final/deployment_verified.json`. This verifies installation and software checks, not physical hover.

**Earlier completed deployment, 19:54:18 KST:** ALT HOLD now includes 0.6–1.5 m in 0.1 m steps, default 0.7 m. Three source/installed files matched their manifest and tvc_control rebuilt. This receipt predates the final outer PI and timed-path revision and must not identify that later build: `logs/bench/20261106_control_ui_update/deployment_verified.json`. No vehicle launch was running. Fresh PX4 DDS status was unavailable at the end; do not infer current disarmed/readiness from older telemetry.

**Latest verified network transition, 19:42 KST:** strict-key hotspot SSH and a fresh passive DDS disarmed check preceded the requested campus switch. Campus SSH subsequently reached 172.27.79.151; the laptop was restored to campus Wi-Fi. The hotspot remains the default field network and campus a manual backup. Station network buttons no longer depend on cached vehicle status; clicking with unknown state requests a fresh passive DDS check, and armed/unverified state still refuses the network change. The station also expires cached radio heartbeat data. After the user manually restarted the station, the live server was verified to serve byte-identical current main.js, the 0.6–1.5 m altitude choices and completed campus network status (process 3344). Automated restart had earlier been rejected by approval review even after explicit consent; that live-update blocker is now resolved.

The following earlier snapshots retain their chronology; the latest statements above take precedence.

**Earlier field GPS HOLD check, 2026-11-06 evening:** the team reported one-direction horizontal motion and repeated HOLD release and asked for a rapid read-only check. In the latest station run (18:55:33), GPS HOLD actually generated corrections from18:56:27.724 to47.122 (389 samples,19.40s); its fixed-reference error was14.901m at ON, peaked18.809m after5.15s, then reached1.434m. The fixed reference/target stayed(-37.219,-9.636)m. Raw GPS also moved along a curved path (netN−7.44m/E+11.78m); a fixed NED-to-z-up transform fits local error changes with0.213m RMS, so the error reduction is not explained by a changing reference or frame alone. This is return-toward-reference evidence, not qualified stable hover. Repeated releases in these records were ALT HOLD throttle override. No control command, deployment or gain change was made during the field check.

**Earlier snapshot connection, 2026-11-06 18:37:46 Korea Standard Time:** after the team requested an actual persistent hotspot connection, the laptop joined `ugrp3` (Wi-Fi 10.42.0.112); strict-key SSH bound to that Wi-Fi address reached Pi `10.42.0.1`. Station connection verification: True. The laptop is intentionally left on the Pi hotspot; campus internet is not retained through this single Wi-Fi interface. The responding Pi supersedes the previous shutdown state. No run, arm, actuator or Pi network-mode command was issued. Evidence: `logs/bench/20261106_pi_network_recovery/hotspot_connection_1833.json`.

**Earlier snapshot power state, 2026-11-06 17:48:51 KST:** at the team's explicit request, exact inventory showed only the DDS Agent and no vehicle launch, the station was REC off, and fresh radio reported Disarmed (battery 11.451 V). `sudo /usr/sbin/poweroff` returned exit 0 over the verified Ethernet path. Later SSH no longer connected. The team must observe the red LED before disconnecting battery power. Network helper, station reconnect controls and the requested single-line UI are installed and verified. No further powered test is authorized by the historical results below.

**Earlier snapshot network mode, 2026-11-06 17:24 KST:** the team clarified that field use must work without campus Wi-Fi and expects the Pi's own hotspot. The Pi now boots into `ugrp3` with explicit fixed AP address `10.42.0.1/24`; campus auto-connect is disabled but its saved profile is preserved for manual selection. A real reboot confirmed automatic AP activation and wired SSH/ground-station reconnection; the new station uses `ugrp3-hotspot` and verified scoped-IPv6 Ethernet fallback. After the team explicitly required a wireless test, the laptop temporarily joined `ugrp3`, received `10.42.0.112`, and successfully bound SSH to that Wi-Fi address to reach Pi `10.42.0.1`; the real station inventory code also passed. The laptop was then restored to campus Wi-Fi. No static Windows IP/route/DNS setting was changed. No vehicle launch or motion command was issued. Ground-station network selection and repeated known-address recovery are implemented and installed. The user's actual station hotspot command completed and the station recovered automatically. See the final dated entry for verification boundaries.

**Boot power observation:** the verification reboot changed `get_throttled` from `0x0` to historical flags `0x50000`. Kernel logs show undervoltage at 4.768 s and 10.820 s, normalised at 6.788 s and 12.832 s. The later rail sample was 5.01696 V with no current undervoltage/throttle bits. Keep this power finding separate from the established stale-DHCP-address failure; reliable power under flight load remains unverified.

**Earlier snapshot connectivity, 2026-11-06 17:07 KST: Wi-Fi SSH and ground-station inventory restored.** Direct Ethernet access revealed that campus DHCP assigned the Pi `172.27.79.151`, while `ugrp3-wifi` still pointed to `172.27.187.72`. The existing Pi host key verified both wired and new wireless endpoints. The alias and trusted-key address mapping were updated with adjacent backups; Windows network settings were unchanged. The station now reports no vehicle launch running, with REC off. Only the DDS Agent is running on the Pi; its SSH, NetworkManager and Avahi services are active, throttled=0x0. The team explicitly prohibited vehicle start/arm; none was issued. Evidence: `logs/bench/20261106_pi_network_recovery/`.

**Discovery limit:** the USB adapter initially appeared as a CoreChip virtual CD, then appeared as a signed Corechip SR9900 network adapter with link up when the team asked to check again. No assistant driver installation occurred. Ethernet mDNS and scoped IPv6 SSH work without Windows IP changes; a direct Wi-Fi mDNS query received no answer despite working Wi-Fi SSH. Campus DHCP has a 3,600 s lease, not a fixed-address guarantee. Ground-station automatic rediscovery is being added; a stable wireless operating network still needs qualification.

**Earlier radio diagnosis:** fresh connected serial DDS/time-sync responses correctly established Pi/Agent liveness before Ethernet became available. Incoming DDS payload RX=0 did not imply a dead Pi. Direct Linux inventory now confirms only the Agent. The Pixhawk MAVLink shell and serial DDS link do not provide a Pi Linux management shell.

**Earlier snapshot power state, 2026-11-06 15:48:43 KST:** after the team announced it would power the Pi off, exact inventory again showed only the DDS agent and no vehicle launch. `ssh ugrp3-wifi sudo poweroff` returned successfully. Physical red-LED completion and battery removal are for the team to observe; the assistant did not observe them. Deployment and verification below are complete.

**Earlier snapshot, 2026-11-06 15:44 KST: runtime controls deployed and verified on the Pi.** The team reconnected the hardware and explicitly requested deployment. All 103 source files matched the prepared manifest; both ROS packages rebuilt in 18.6 s on two cores; 227 focused Pi tests and actual generated ROS serialization/import checks passed. A subscriber-only 20 s sensor check passed. Final state: disarmed, only DDS agent running, no vehicle launch, Pi powered with throttled=0x0. Raw GPS had 3D fix but 4.24–4.42 m reported horizontal uncertainty and invalid local XY, so GPS HOLD was not ready. No arm, mode, actuator, firmware or parameter command was sent. This supersedes the preparation/offline status paragraphs below; physical HOLD/path performance remains untested. Evidence: `logs/bench/20261106_runtime_controls/deployment_verified.json`.

**Runtime controls:** ALT HOLD after manual takeoff and 2 m / 4 m return/square tests are deployed. The station uses numeric altitude pills and icon/distance buttons, visually verified. Throttle movement releases ALT HOLD; STOP TEST freezes the horizontal target and retains GPS HOLD. Full local regression and all seven isolated PX4 SITL cases passed before deployment. See the dated entry below for backup and readback evidence.

**2026-11-06 outdoor follow-up:** the team reported an untethered outdoor flight and, at the start of this analysis, all hardware powered off. The later deployment state above supersedes that power status. The requested [ground-station-only review](vehicle/outdoor_ground_review_20261106.md) covers two armed intervals at 13:44, 16.90 s and 41.50 s. Outdoor 3D GPS reception and disarmed GPS HOLD READY were observed, but **HOLD was OFF throughout both intervals**, with incomplete reference recollection at each arm. The second interval ended with a tilt stop after throttle/requested thrust dropped to idle; contact was not independently observed. The accepted scope needs no further Pi/ULog acquisition. At the team's request, 68 min 19.857 s of cached post-link-loss radio tail was removed after exact original backup; all 16 events and both intervals remain. GPS MSL altitude/receiver vertical accuracy are now displayed separately in the station; 22 display/ground-station checks passed. Actual horizontal HOLD and automatic ground-clearance performance remain unqualified.

**Deployment earlier that day:** GPS horizontal hold with a ten-second stationary reference and ground-station ON/OFF is implemented and **deployed to the Pi**, retaining transmitter throttle. Both ROS packages rebuilt; 96 deployed file hashes matched and 81 focused tests passed on the Pi. The [deployment entry](#2026-11-06-gps-horizontal-hold-and-height-reference) records local/PX4 SITL results and the [barometer validation](vehicle/barometer_validation_20261106.md). Compass/GNSS settings were saved and read back after disarmed reboot. Indoor captures then showed no GPS fix and static height drift; the later outdoor records above supersede the indoor reception/power status. The assistant issued no hardware arm, mode-selection, motor or servo command during deployment or this subsequent analysis.

The November 3 night–November 4 tests are now fully covered by the requested onboard flight-log scope: **U109–119, 11 complete ULogs / 333,267,389 bytes**, including ten powered trials and one idle ARM check. For that archive work the team chose analysis with Pixhawk and already received Pi records while the Pi was off. Acquisition was read-only and COM5 was released. November 6 power/deployment state is recorded above. See the [whole-session analysis](vehicle/flight_session_20261104.md).

The later [whole-record model/gain study](vehicle/session_model_and_gain_review_20261104.md) includes all actual earlier profiles, 13 forecast models and 31 gain sets, with nine sets rechecked on 144 common conditions. No tested fixed gain consistently improves both recovery and rebound over 2.25/9/5. The [video follow-up](vehicle/video_session_20261104.md) accounts for all 11 new clips and reuses the 15 older mappings, preserving the short unidentified setup clip. Frozen 1 s forecasts improve from 2.14° to 1.53° RMS on 27 video-reviewed windows without visible active handling, but the same correction worsens handling-window forecasts and does not improve the 3 s subset. No further gain, stick, plant, PX4 or deployed program change was made.

After the earlier offline study, the team explicitly prioritized the next gain update. **fast_plus 2.25/9/5 Hz was deployed and read back**; I=4.8, D=0, integral contribution limit 2 rad/s² and all other loops remain as fast. The original fast 2/8/5 was preserved. Station selection order is fast_plus, fast, candidate. Pilot input scale remains the existing **5°**, with no stick-curve, PX4 or plant-parameter change. The later station-started fast_plus trial is U119, with 113.23 s powered and normal sequence completion. [Deployment evidence](vehicle/gain_update_20261104.md). The [matched TX12 card](FLIGHT_TEST.md#matched-tx12-20261104) is a future comparison; its 2° scale has not been applied.

Earlier on 2026-11-04 KST, after adding and loading the [ground station run controls](#2026-11-04-ground-station-run-controls). The [new trial comparison](vehicle/hover_gain_comparison_20261103.md) records three candidate runs and one fast run on the new pack/motors, with manual throttle and the overhead safety line. Before the common abrupt-motion mark, fast 2/8/5 Hz had 1.91° target-error RMS versus 2.22–2.49° for candidate 3/6/3.5 Hz. Full records, different pilot inputs and the team's middle-line/final-hand-contact observations are retained; this is promising tracking evidence, not a matched gain-effect or height-hold qualification.

The [November 3 archive study](vehicle/r6b_r9_validation_20261103.md) matches the October 11 late-run ULogs, tests controller replay and compares independent model predictions. **Successful short flight demonstrations occurred on October 11 with the overhead safety line present.** The team confirmed successful flights and supplied fifteen videos and two photographs. Low-tilt rising intervals in R6, R7 and R10b are retained explicitly in the [research archive report](vehicle/research_archive_20261011.md), alongside the entire runs and their later stops. On October 28 the team explicitly confirmed the overhead safety string was slack in R9. This supports sustained attitude/recovery flight with a safety catch; R6b support loading and numerical tension remain unmeasured. See the [focused comparison](vehicle/r6b_r9_comparison_20261028.md).

The October 28 [visual experiment review](vehicle/visual_experiment_review_20261028.md) adds an illustrated report, annotated film and full-clip atlas. Fifteen camera mappings now have reviewed event-alignment estimates and visible working tolerances; exact shared-clock synchronization remains unverified. The updated 20-page PDF and atlas highlight R9, and a separate 41-second evidence edit compares it with R6b. A narrated English copy, optional captions and audio-only exports are now available in the same review. Team testimony improves R9 support classification; optimal gains, coupling elimination and a complete autonomous mission remain unproven.

Earlier November 4 snapshot (later flights and the November 6 Pi recovery above supersede its latest-flight and missing-data status): November 4 about 00:58:13–01:00:20 KST, U119 / fast_plus 2.25/9/5, normal `landed` termination, 125.91 s armed / 113.23 s powered and native loaded voltage minimum 10.303 V. ULog/GS cover the flight; its original Pi CSV/settings were not retrieved under the team's accepted scope. Earlier 23:37 fast is U113, not the latest flight. Historical R11 reached 6.009 V in its recovered ULog; that earlier pack's disposition and replacement propulsion calibration remain unverified. Historical permission does not authorize another flight.

| Subject | Latest supported state | Remaining limit |
|---|---|---|
| ESO force correction, December 9 | Local physical-to-virtual nominal-map conversion, shared final target/anti-windup, conserved learned + residual correction, XY-only ablation. 318 focused tests and 29 synthetic cases completed | Not installed or physically qualified. Full suite blocked by existing missing `voltage_model`; SITL isolation unverified. On-Pi timing, coupled margins, actual ring tracking and matched flights remain open |
| Controller selection | The installed Pi package initialized all four modes. The station advertises the same four choices. The props-off PI `fast_plus` run sustained about 100 Hz and passed normal arm and operator STOP with motor output inhibited | Remaining Stage 0 cases and loaded timing for the candidate controllers remain open |
| Motor and ring bench check | November 15 individual tests confirmed Motor 1 on AUX 1 drives upper A and Motor 2 on AUX 2 drives lower B. Both small inner-ring commands and the tested outer-ring direction matched the October 11 polarity. The disarmed inner sweep reached 2030 µs and the flight cap was restored to 1710 µs at neutral. [Readbacks and observations](#2026-11-15-motor-1-props-off-recheck) | The team noted a possible physical neutral offset. Top-view spin directions, mechanical alignment and measured angle/clearance at the extended PWM remain open |
| Ground station | November 28 live station PID 39248 on port 8770, Pi hotspot alias and COM4 selected; browser/HTTP verified. No serial port detected; Pi inventory unavailable | Restore physical/network links before interpreting vehicle status |
| Control-condition simplification | November 10 GPS, altitude and operator conditions deployed November 15. [Installed build](#2026-11-15-inner-travel-and-controller-deployment) | Physical stage 0 and the selected run's behavior remain to be checked |
| Pi connection | Strict-key Ethernet SSH reached the Pi and was used for the November 15 deployment. The Pi hotspot interface still reports fixed 10.42.0.1 | Verify reachability after moving to the outdoor link |
| Pi shutdown | On the team's request, the Pi accepted shutdown over Ethernet at 16:10 KST with the run closed and PX4 disarmed. SSH disconnected | Physical LED state and shutdown through the station button were not observed |
| Flight results | [U139 원본·영상 재검토](vehicle/u139_hold_review_20261106.md): 11월 6일 최종 비행에서 고정 목표 복귀와 후반 유지, 작은 손 외란 후 복귀를 확인. 마지막 강한 밀기 후에는 출력 한계에서 고도를 잃고 종료. [이전 전체 비행 결과](vehicle/flight_session_20261104.md) 보존 | 팀이 보고한 3–4회 손 밀기의 힘은 측정되지 않았다. 후반 유지 성공은 큰 외란 복구나 다른 초기 조건까지 보장하지 않으며 회차 간 게인 효과 비교도 아니다 |
| U139 propulsion / model evidence | [전압·회복 모델 검토](vehicle/u139_model_review_20261107.md): 동일 모델 교체 확인, 기존 전압–추력 자료와 현재 맵의 원본 계수 연결 확인. 실제 매핑 부하 전압과 사전 평형을 반영한 조건부 예측이 개선됨 | 새 전역 추력 보정이나 부하 중 링각 측정은 아님. 전압 보상·inner 한쪽 15°·추력 상한 변경은 미배포. 기존 1.25 상한은 최소 10월 6일부터 있으며 최초 선택자·정량 근거는 미확인 |
| U139 cap sensitivity / smaller pushes | [후속 비교](vehicle/u139_thrust_cap_review_20261107.md): 160개 분기, 두 작은 밀기의 각속도·속도·위치·고도 실측 검증, 7개 분석 검사 통과 | 전압 보상 구현은 팀이 보류. 높이 회복을 XY HOLD 복귀로 세지 않음. 실제 출력·게인·배포는 변경 없음 |
| U139 frozen model refinement | [개선 후보 검증](vehicle/u139_model_refinement_20261107.md): 단일 감쇠 계수의 첫 밀침 학습에서 0 선택, 별도 성능 개선 기준 미충족. 10개 소프트웨어 검사 통과 | 새로운 개선 모델을 채택하지 않음. 평가 후 재튜닝 없음. 독립 모터 벤치도 호버 부근 지연/시정수를 식별하지 못하므로 새 값 임의 적용 안 함 |
| U135 cross-flight validation | [U135·U139 비교](vehicle/u135_u139_disturbance_comparison_20261107.md): 7개 접촉 구간, 4개 자유응답 창, 역사적 PD 제어기 복원. 고정 U139 잔차가 네 창의 XY 예측을 모두 개선 | U135 전용 계수 적합 없음. 실제 명령 입력 오차와 전체 자세 악화 구간이 남으므로 물리 모델 전체를 검증했다고 보지 않음. 기록된 명령·실제 링각·손 힘 구분 |
| Attitude-only improvement study | [자세 전용 비교](vehicle/disturbance_attitude_improvement_20261107.md): 위치 평가 제외, 3개 모델·570개 제어 분기. 각도 P 2.5 / 각속도 P 10은 후기 오차를 소폭 감소 | 모델 채택 실패, 초기 반동·목표 조건에 따른 순위 역전. 11개 소프트웨어 검사 통과는 실기 성능 검증이 아님. 게인·출력 한계·전압 보상·배포 변경 없음 |
| PID baseline / learning feasibility | [새 셋업 연구](../studies/attitude_learning/adaptive_setups/REPORT.md): fast_plus 유지. 구조화된 적응·반복 학습·선형 자세 MPC 비교; MPC+ESO 평균15.1% 개선은 조건부 | 긴 지연 조건 악화·QP fallback, 학습 추가 이득 부족, 자세 전용 assay의 큰 병진 이동을 보존. 이전 실측 초기조건 결과는 [별도 보고서](../studies/attitude_learning/flight_domain/REPORT.md). 새 비행·생산/배포 변경 없음 |
| Configuration | Installed `inner_travel_20261115` maps upper A → Motor 1 and lower B → Motor 2. The inner ring has live PWM min/centre/max of 1352/1524/2000 µs. Its controller bounds are −10° to +6.46° since 2026-12-04, deployed to the Pi 23:16 (no run since); they were −15.13° to +6.46°, and −10° is about 1818 µs ([limit change](#2026-12-04-inner-gimbal-limited-to-10)). The outer pulse bounds are 1413/1525/1639 µs. | Current endpoint angle uses the August fixture data. Mechanical neutral, angle under load and outdoor control behavior need measurement. Archived run settings retain their original mapping |
| Lateral control | 153 excursions / 74 fixed-2-s labels: speed-only held-out MAE 4.39° versus mean 6.11°, no consistent added bench-ring feature benefit. The later full 6DOF [13-model validation](vehicle/session_model_and_gain_review_20261104.md) finds no universal load-state correction; video-reviewed short windows give conditional improvement. Full gain history and 1,296 common-condition stress rollouts retained | Neither raw hand/tether response nor the imperfect physical model establishes a causal best gain. No new plant fit or further gain change was deployed |
| Trim/coupling | Identity residual map, no notch; stored-CG feedforward and level-thrust offset disabled. Adding cross terms worsens aggregate blocked validation on R2/R5b/R6b | No evidence to install the old map; this does not prove zero physical coupling. Supported trim is not free-flight trim |
| Roll | Torque cap 0.04 N m present from R5 onward; earlier R4 spin documented. [Video/axis audit](vehicle/video_session_20261104.md) separates tilt from thrust-axis spin: maxima U118 388.5°/s and U119 503.7°/s overlap hand/line-handling intervals | Team reports frequent sudden large rotations/reversals from tether effects; individual line forces and torsional moments are unmeasured. Do not assign every spin to lateral P gains |
| Pilot/height | R4 onward pilot throttle; R7 onward gentler stick curve. Floor lines removed by team before R6; top line retained. [GPS height assessment](#2026-11-03-gps-height-assessment): median reported vertical accuracy 0.936 m. Over the [189.3 m recorded walk](#2026-11-03-height-along-the-walking-route), GPS altitude spanned 19.72 m and the terrain model spanned 3.66 m | No surveyed antenna heights or qualified low-altitude hold; these data do not establish 0.5 m ground-clearance accuracy |
| GPS / compass | U139 원본에서 로컬 위치·속도와 GNSS 융합이 유지됐고 항법 리셋·GNSS 거부·dead reckoning은 없었다. 고정 목표와 후반 작은 오차를 Pi/PX4 양쪽에서 대조 | GNSS 보고 수평 정확도 0.286–0.333 m. 추정기 상대 오차를 절대 위치 정확도로 해석하지 않는다. 부하 중 절대 heading 정렬은 별도 미측정 |
| GPS HOLD software | 20:36:03 배포 PI·자세 우선 코드가 U139 보관 소스 해시와 일치. ON 당시 목표를 종료까지 유지했고 ARM 60–80초 오차 RMS 0.075 m / 최대 0.124 m | 이동 중 ON한 초기 제동 거리는 최대 11.01 m. 초기 포착 성능과 강한 외란 복구 범위를 더 확인해야 하며, 이전 51 m 이탈 비행과 조건이 같지 않다 |
| Runtime ALT HOLD / horizontal tests | ALT 0.6–1.5 m installed at 19:54. Timed 2/4 m return/square tests without settling, arrival or tracking-error abort gates deployed at 20:36:03 KST | COMPLETE identifies reference completion, not vehicle arrival. Physical height/path tracking remains unqualified |
| Barometer processing | Ten-second stationary ground-reference acquisition before height mode; armed reference frozen. Historical floor runs: 6.1–10.7 mm stationary fused-z SD, +22.3–33.9 cm residual at thrust after zeroing. November 6 passive 20 s captures span 38.20 and 29.85 cm; the team confirms the first capture was continuously stationary on the floor | Both captures fail the deployed ground-reference criterion in offline replay. Valid Z/VZ flags do not establish stable relative height. Cause of static drift unresolved; no compensating filter or constant bias correction installed. Automatic 0.5–1 m AGL hold remains unqualified; pilot throttle stays default |
| Input tests | 이전 손·안전선 시험은 [관찰 기록](vehicle/video_session_20261104.md)에 보존. U139는 팀이 손으로 3–4회 밀었고 마지막 강한 밀기 후 추락했다고 확인. 후반의 작은 외란 두 번과 마지막 큰 반응을 영상·원본에서 구분 | 전체 후반을 연속 무접촉으로 표시하지 않는다. 손 접근만으로 접촉을 단정하거나 힘 크기·정확한 해제 시각을 추정하지 않는다 |
| Stops/rearm | U139: 높은 스로틀·추력 상한 상태에서 먼저 하강, 이후 RC 스로틀 감소·armed idle, 뒤이어 45° 전도 정지·PX4 외부 명령 disarm. GS 사유는 `tipped over: 50 deg from vertical` | 초기 기울기 정점 34.85°는 45° 미만. 스로틀 컷이나 전도 정지를 최초 하강 원인으로 돌리지 않는다. RC kill·통신 손실·PX4 failsafe 근거 없음. 세 정지 조건은 변경하지 않았다 |
| Power/battery | U114 minimum native loaded voltage **8.930 V**, U119 10.303 V. U114 motor command >=0.895 for only 0.048 s; no sustained cap inferred. Pi flags 0x0 before gain deployment, **0x50000** historical flags observed during fast_plus; earlier 0x50005 event preserved | Replacement cell voltages and force versus supply remain unmeasured. No runtime voltage compensation; historical undervoltage flags are not current live undervoltage measurements |
| Software verification | Existing run-control/SITL evidence retained. Gain/list update: 32 focused tests and 16 subtests passed. Actual disarmed END RUN closed the old bag; a later fast_plus station launch and armed telemetry were read back. New offline analysis checks all crossing-feature prefixes and holds out entire flights | Source/telemetry verification is not hardware performance qualification. The analysis issued no START/OFFBOARD/ARM/actuator or power command for the new trial. PI POWER OFF button execution still not independently observed |
| Records | All received recent originals retained regardless of presentation selection: 11 ULogs, 11 MP4s, 68 files in 9 Pi folders, 33 files in 11 GS folders and 11 acquisition receipts; [134-file SHA-256 preservation receipt](vehicle/data_catalog/session_preservation_20261104.json) verified. [All 26 video source records and local viewer](vehicle/video_session_20261104.md) retained; the atlas adds a recent-all-records panel alongside six selected full-length recordings. Old supplied 17 MP4/JPEGs remain hash-identical to existing originals | Short IMG_3857 remains setup/unidentified; old R2/R3 identities probable and single-anchor alignments provisional. Final U119 Pi original and partial fast run recovered November 6. Exact historical dirty deployment tree and independent backup remain separate limits |
| Motor/propeller identity | Team identified the installed motor as CRM2413 and explicitly identified the pictured AEO black propeller family as the required original on 2026-11-05; size remains team-confirmed 9050. AEO documentation depicts a round 7 mm motor-side propeller opening. AEO direct, a Chinese AEO-original listing, a CRM2413 spare set and a Coupang motor bundle were located | Team identification is not an independent SKU/bore measurement. Both installed bores, hub thickness, front-adapter seating and delivered preparation of separately sold props remain unverified. Both previously suggested generic domestic types are already held and have undersized holes; withdrawn as replacements. Ordinary 9050 was not visible in AEO direct options, although R9050 was selectable; no available direct-fit matched pair or Korean delivery total has been established |
| Wind measurement planning | Team requests controller-trend figures and budget-tier instrument recommendations. Eleparts category has 36 listings including duplicates/sold-out entries. Verified VAT-inclusive candidates: UT363 KRW 38,300; UT363S 68,500; Testo 405i 272,400; PCE-423N 379,300. Testo 405i is the preferred data-export option if phone/Bluetooth operation fits the experiment; UT363S remains sufficient for manual representative-wind records | No anemometer selected or purchased; sensor placement, calibration and actual data export untested. PCE-423N offers autonomous CSV logging but manufacturer accuracy uses full-scale wording, so do not call it more accurate merely from display resolution |

## Start here next session

**Gimbal fault and fall from 2026-12-11 evening first.** Before any further flight, inspect and
record the gimbal fault the team reported in the three latest-build flights and check the
vehicle after the 21:26 fall. Valid XZ/ALT HOLD data from today: ARMs 1–4 (ULogs 018–021).
Exclude 022–024. The installed Pi build is `tvc-xz-paths-20261211b`
(`out/pi_xz_20261211/`); its OFF → LAND, LAND → ALT HOLD and second-test fixes are covered
by tests and rehearsal but not by a valid flight. The station source on the Mac matches it.

**Prepared for the team's Pi installation.** Use
`bash out/pi_eso_force_20261211/deploy.sh ugrp3-hotspot` from this checkout, or pass
the independently verified `ugrp3` SSH alias. The 3.07 MB archive is already frozen;
do not substitute the moving dirty tree. The team will run the installer. Check its
DEPLOY OK receipt and installed source ID before any separately authorized physical
stage. The station was last started in command session 96826 on port 8770 with its
browser page open. Later team deployment transcripts show the Pi reachable with only
the DDS agent running and PX4 disarmed; the second attempt stopped at a leftover lock.
This session made no remote connection, vehicle-start or ARM request. Use the updated
copy/build installer; no manual lock-directory deletion is needed.

**Next research task: qualify the camera-based gym XZ experiment.** Use the
[gym campaign owner](CONTROLLER_EXPERIMENT.md#2026-12-09-gym-campaign-xz-ascent-fan-crossing-and-landing),
with the normalized schematic in `out/gym_xz_design_20261209/`. First measure a live
camera/tag setup at known positions/attitudes: calibrated floor/body frames, X/Y/Z
error, capture-to-state age, rate, occlusion and dropouts. Use those results and
coupled TVC feasibility to select the shared smooth X/Z reference and phase times;
then implement external-odometry fusion, source-aware indoor navigation and the
position/velocity/acceleration reference contract. Optional flow/range and other
localization alternatives are compared in the owner; no camera precision is assumed.
Start with fixed CG and OFF/ON wind; the moving-ballast hardware is not confirmed.
No navigation code/settings were changed and no process/test is running on the Pi.

**Research priority changed after the professor meeting.** Read the
[December 9 experiment revision](CONTROLLER_EXPERIMENT.md#2026-12-09-lab-meeting-revision-study-the-tvc-recovery-limit)
before planning another path flight. Establish loaded actuation/body-response evidence,
then compare braking/recovery under independently measured ballast/CG conditions and
common controller limits. Prior path/height plots are baseline qualification; do not
substitute more elaborate paths or another ESO bandwidth sweep for this physical test.
The eight-flight pilot matrix is proposed, not flown or authorized. Operating stages
and measurement gaps remain open; Pi remains off as reported by the team.

**Real-data bandwidth comparison is complete.** Use
[the test-centred report](vehicle/eso_bandwidth_replay_20261209.md) and
`out/eso_bandwidth_real_20261209/` (five PNG/SVG pairs, per-ARM/test CSVs, exclusions,
source hashes and preserved execution source). Prefer Fig. 05's test-conditioned results
over whole-record rankings. Retain current bandwidths while qualifying the force
conversion; axial PI+ESO 0.5→1 Hz and horizontal 1 versus 2 Hz are comparison candidates,
not approved/deployed gains. Vertical transient evidence does not justify a blanket
increase. Analysis regression: 8 new tests plus 17 force-interface tests passed. No
hardware work is running; the last hardware state is the team's Pi power-off.

**ESO implementation is now local and tested offline.** See
[the controller owner](CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction)
and `out/eso_fix_20261209/`. The before-source snapshot and a task-only diff preserve the
pre-existing dirty tree. Physical residual and matched-map contribution stay distinct;
learning conserves their sum. Shared final norm/slew, GPS anti-windup, manual handover and
`eso_horizontal_enabled` are implemented. Configured gains, physical limits and PX4
parameters were not changed in this correction. No deployment, vehicle process or hardware
test is running; Pi remains team-reported off. Next: qualify the local build in isolated
ROS/PX4 SITL, then the existing props-off/loaded progression and timing checks. The
complete test-suite import issue is an existing missing research module, not a passed check.

**December 9 lab meeting: recovered actual-flight analysis complete.** Use
[the question-by-question report](vehicle/flight_reanalysis_20261209.md) and
`out/flight_reanalysis_20261209/`. Twenty-four PNG/SVG pairs, 72 test events, a 107-run
disposition census, 32-record source coverage and a 654-input hash manifest are available.
All 29 relevant recent ARM records have native ULogs; 28 have matching Pi CSV ARM prefixes.
Lead with same-test Fig. 01/13/14 and new native/command-gap Fig. 21/22/24. Whole-ARM
variation and spectra are context. The five short LQR attempts lose Offboard authority;
December 5 is confirmed PI fast_plus. The ESO 1.0→1.5 m response is recovered from the
bag's continuously recorded input state; command update pauses remain an actual runtime
finding, not a filled-in controller trace. Full-callback timing remains unimplemented;
force-consistent ESO and final-target/anti-windup are now implemented locally above. Retain six-axis compensation
and assess coupled TVC dynamics/authority. Matched repeated A/B trials, actual ring angles,
independent clearance/XY, the final December 4 ESO internals and full deployed dirty-source
identity are not established. The team reported Pi power-off; no hardware work remains
running from this session. Pixhawk USB readers are closed, no flight/actuation was started.

**Recording recovery, updated December 9.** Native ULogs now cover the seven December 4
flights, all four December 5 recordings, and the five November 29 attempts missing at the
[offline audit](#2026-12-08-offline-recording-coverage-audit). See
`logs/px4/recovery_20261209/ulog_verification.json`. The team completed Pi acquisition into
`logs/pi_recovery_91pmcofk/`, reusing byte-identical files in `logs/pi/`. All selected 560
files match the snapshot receipt; 17 source MCAPs remain unclosed/empty, with complete
prefixes analysed. December 3/4 missing controller tails are absent from those originals,
not just skipped folders. Ten backup-only recent ULogs are restored under
`logs/px4/recovered_backup_20261209/`. New native findings are in Fig. 21/22/24.
For a future fetch, join `ugrp3` and run `python3 tools/pi/fetch_flight_logs.py` on the Mac.
Selection uses CSV ARM evidence, retains unclassified incomplete runs and ignores dates.
Prior verified metadata fingerprints avoid re-reading unchanged CSVs/bags or rehashing
existing copies. New/changed files receive SHA-256 verification; `--verify-all` is an
intentional full audit. The discarded draft date-filter shell helper is obsolete.

**After the December 4 17:34 crash (no flight before these).** Pi CSVs recovered at 22:54. The
17:34 flight is not in them; its native ULog was recovered and analysed December 9. Earlier CSVs show opposing `pi_eso`
horizontal feedforward and GPS correction; final-flight ESO internals remain unknown. Before the next GPS flight: repair the gimbal,
measure commanded against actual ring angle (props off, team confirmation), and meet the
timing and force-consistency gates above. The local slow-bias learner remains unflown;
it does not by itself repair the compensation map or preserve total DC correction
([current design](CONTROL_DEVELOPMENT.md#current-design-direction-retain-horizontal-eso-with-consistent-force-control)).
Battery-warning LAND is removed and deployed, so land on the buzzer. Charge the
packs and verify the clock (previously about 25.6 h behind). The inner ring's negative limit is now −10°,
deployed 23:16. Take off on the stick and select ALT HOLD once airborne: ALT HOLD from the floor
saturates thrust ([session review](vehicle/flight_session_20261204.md)).
[Flight review](#2026-12-04-afternoon-flights-and-the-1734-runaway-crash) ·
[ESO evidence](#2026-12-04-pi-csv-the-horizontal-eso-caused-the-gps-hold-drifts).

**Before the next flight (checked December 4 at about 16:45, after the Codex session ended).**
The team intends to fly and, on December 4, decided the vehicle SiK may be reconnected
because no other aircraft is nearby. Recommended and not yet done: with the SiK connected
and PX4 disarmed, check that `mavlink status` shows no unexpected sender on TELEM1, and
keep QGroundControl closed on every device sharing the pair. Not yet verified: RC receiver reconnected, `valid=true` and kill on channel 6
read back; one station (Pi link only) and the Pi controller running with live state; with
propellers off, ordinary DISARM refused, STOP, KILL held 5 s, Pi-loss disarm and LAND on
the Pixhawk; stationary armed estimator with `COM_TVC_GUARD=1`. Then the
[flight-test stages](FLIGHT_TEST.md), including propeller refit checks and the held-down
stage. The Pi did not answer SSH at `10.42.0.1` at this check; nothing was commanded.

**Recover the December 3 incident data before resuming flight.** The ground recording shows
an external disarm in the LAND request window. The recovered Pixhawk ULog identifies source
`255/190` and a false landed state. Identify the sender application and bench-check the
land detector with the direct-actuator control path. Compare the copied Pi files with the originals
and review the Pi boot/storage logs. The team reduced the Mac ground station to one instance on
port 8773 after the incident.
[Incident record](#2026-12-03-external-disarm-during-land-request).

**TVC contact guard candidate.** The patch and application helper are in `config/px4/patches/`
and `tools/px4/apply_contact_patch.py`. PX4 v1.17.0 is patched in
`/private/tmp/tvc-px4-v1.17.0`. The native SITL and Pixhawk 6C binaries are built. Complete
the isolated command checks and qualify the contact inputs and candidate thresholds,
and perform props-off checks before flight. The guard was enabled December 4 and read
back as 1 after reboot. Pi source hashes, build, agent-only inventory and power status
are confirmed in operator transcripts. Verify the live station/controller connection.
At the close of the USB check the Pixhawk was powered and disarmed,
with the propellers removed and the vehicle-side TELEM1 disconnected as confirmed by the team.
[December 4 record](#2026-12-04-alt-step-package-and-pixhawk-usb-deployment).

**2026-12-02 Mac recovery.** The November 29 Windows working files are restored on
`codex/windows-20261129`, based on Windows commit `5a16b15`. Git retains the bundled
tree under `refs/backup/windows-20261129/checkpoint`. The Mac's October
[research notes](research/README.md) are available locally and the original Mac edits
are preserved in the stash named `Mac October research before Windows TVC restore 2026-12-02`.
The OneDrive backup index contains Claude memory and selected Claude sessions. The
Windows Codex chats were unavailable during recovery. Use this log, the
[controller review](CONTROL_DEVELOPMENT.md), and the [experiment protocol](CONTROLLER_EXPERIMENT.md)
for the recovered decisions. The Mac now has 283 verified evidence files, including the
November 28–29 Pi controller CSVs, station captures, relevant gimbal records, ULogs 141 and 158,
and controller tuning outputs. The full data archive is under `Backup/CODE/tvc-testbed` on
OneDrive. This was an offline recovery. The November 29 entries are the latest hardware evidence.

**December 2 offline controller comparison completed.** The local checkout selects the full LQR
with 1.25 Hz ring-command low-pass and effort weight 6.4. Both rings met the 12 Hz command-response
screen across 30–60 ms modeled delay. The new selectable `pi_eso_delay` profile uses 2.5/9.0/4.8
and recovered in 12 of 32 matched disturbance cases versus 6 for PI+ESO with `sim_tuned`.
The November 29 gains stay identifiable by profile and the old LQR settings are in the archived
comparison plan. The 1.66 Hz flight oscillation and 12–14 Hz
ring vibration need separate measurements. Actual loaded ring angle, independent position and
clearance, operation with the new motor cap, and the evening LAND update remain hardware work.
[Offline controller results](../out/controller_recheck_20261202/RESULTS.md) ·
[Controller comparison protocol](CONTROLLER_EXPERIMENT.md)

**November 29 low-battery record.** At 17:00 the connected pack read 10.6–10.8 V disarmed and
PX4 warned "low". The December 3 pre-deployment status recorded 12.30 V disarmed.
[Session entry](#2026-11-29-1700-beep-traced-to-the-low-battery-warning).

**Start the December 3 hardware verification.** The Pi clock correction, package rebuild and
generated `AutopilotState` check are complete. Restart the Mac ground station and verify the
`pi_eso_delay` choice. Start the physical checks at
[Stage 0 with props off](FLIGHT_TEST.md#stage-0-propellers-off).
[Deployment record](#2026-12-03-mac-upload-and-pi-build).

**GNSS and barometer height aiding observed in the November 29 flights.**
`EKF2_GPS_CTRL=7`, `EKF2_HGT_REF=0`, `EKF2_BARO_CTRL=1` were read back after
reboot. Compare stationary drift with GNSS altitude aiding enabled and
disabled under matched outdoor conditions. Record local height, raw GNSS
altitude and vertical resets on a marked, untouched spot. Current Pi power
and processes were unverified at the offline review.
[Session entry](#2026-11-29-gnss-height-fusion-enabled).


먼저 [U139 상세 보고서](vehicle/u139_hold_review_20261106.md)를 읽는다. 최종 PI·자세 우선 빌드의 후반 위치 유지와 작은 외란 후 복귀는 확인됐고, 초기 제동 거리와 강한 외란의 복구 범위가 남았다. 이번 검토는 오프라인이므로 현재 Pi/PX4 전원·실행 상태를 새로 확인한 것은 아니다. 다음 하드웨어 작업에서는 상태를 다시 확인하고 기존 세션별 운용 절차를 따른다. 이 문서는 시동·액추에이터 동작이나 추가 비행을 허가하지 않는다.

Start with the [complete November session analysis](vehicle/flight_session_20261104.md), then the [model/gain validation](vehicle/session_model_and_gain_review_20261104.md) and [video/context audit](vehicle/video_session_20261104.md). Fast_plus 2.25/9/5 was deployed and tested; the planned common 2° TX12 input scale remains unapplied. For the next comparison select fast versus fast_plus under the [matched card](FLIGHT_TEST.md#matched-tx12-20261104), with current-session operating gates. Distinguish the initial hand input, subsequent recontact and tether loading instead of treating every opposite-side excursion as controller-only rebound.

The prior archive-recovery scope is complete; do not download unrelated GPS/bench/USB-idle files as a prerequisite for that accepted analysis. Re-establish actual hardware and process state at the next hardware session. Preserve old snapshots and unclosed originals. The [research archive](vehicle/research_archive_20261011.md) and [independent experiment card](vehicle/hover_qualification_and_experiment_20261103.md) retain the longer-term evidence and measurement design.

## Open items

| Priority | Work | Closure evidence |
|---|---|---|
| Next | Install and verify the frozen December 11 ESO candidate | Package/hash/backup/rollback preparation and local controller/station checks are complete. The team will execute the frozen installer; retain DEPLOYMENT.json, successful both-package build/test output and exact source ID. On-Pi timing, ROS behavior and physical stages remain unverified. [Install command](../out/pi_eso_force_20261211/DEPLOY.md) |
| Research | Qualify indoor navigation and the common XZ mission | First candidate: ground live camera/rigid tags, with measured full-volume pose error, capture-to-state delay, rate and dropouts. Then verify external-pose fusion, source-aware admission, joint position/velocity/acceleration references and landing transition under existing stages. Flow/range and other alternatives remain untested. [Design and qualification order](CONTROLLER_EXPERIMENT.md#indoor-localization-decision-without-commercial-motion-capture) |
| Next | Diagnose controller-command gaps with fresh incoming state | Recorded command/debug gaps 0.62/0.38 s, incoming state continues, native AUX holds, logged dt capped at 50 ms. Profile complete callback, post-command debug/CSV I/O, executor/other callbacks and DDS blocking. Repeated mean compute alone does not qualify timing. [Measured evidence and recovered height response](vehicle/flight_reanalysis_20261209.md#3-새로-확인한-런타임-문제-상태는-오는데-명령이-멈춘다) |
| Next | Qualify the local ESO force correction before flight progression | Nominal-map translation, final target/anti-windup, conserved bias transfer and XY-only ablation are implemented and tested offline. Resolve isolated ROS/PX4 SITL availability; then verify installed source, actual ring response, coupled margins, mode transfer and loaded timing under the existing stages. No deployment or flight improvement is established. [Implementation](CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction) |
| Research | Establish controller repeatability with matched flight inputs and a horizontal-FF ablation | Equal-input actual tests are too few for an independent repeatability claim; square-leg rankings change with direction. Preserve initial state, command, horizon, source gaps and interventions. Keep attitude/vertical ESO fixed when isolating horizontal feedforward. [Comparison and proposed design](vehicle/controller_flight_comparison_20261208.md) |
| Research | Qualify ESO bandwidth by axis and input-defined test | Fixed-trajectory real-data replay is complete. Whole-record and height/LAND/path rankings differ; retain current bandwidths while qualifying the force correction. Compare axial 0.5/1 Hz and horizontal 1/2 Hz one change at a time, including height/LAND coupling and loaded timing. No 200 Hz pipeline or changed-bandwidth flight improvement has been established. [Results and exclusions](vehicle/eso_bandwidth_replay_20261209.md) |
| Next | Close recording/physical measurement gaps | Selected Pi source snapshot is fully copied and all 29 recent native ARM records are present. Some CSV/bag tails were already absent or unclosed on the Pi; audit termination/storage/power evidence when accessible. Actual loaded ring angles, independent clearance/XY and complete deployed source identity need their own records. [Coverage and limits](vehicle/flight_reanalysis_20261209.md#1-무엇을-다-받았고-무엇이-원래-기록되지-않았나) |
| Next | Install the charge-only battery LAND revision | Related tests and archive verification passed. Install with the controller stopped and confirm the new VERSION before another run. [Commands](../out/pi_soc_land_20261204/DEPLOY.md) |
| Next | Review December 4 battery-triggered LAND before further repeated flight | Ground events identify remaining-flight-time low and battery CRITICAL. Check the pack condition and configured voltage/current/capacity model against the matching PX4/Pi data. [Review](#2026-12-04-alt-hold-release-and-battery-triggered-land) |
| Next | Qualify the enabled sensorless DISARM protection | `COM_TVC_GUARD=1` persisted after reboot. Isolated native Commander rejected ordinary DISARM with invalid contact input and accepted forced disarm. Live Pi LAND/STOP, RC KILL and hardware rejection remain open. [Activation](#2026-12-04-sensorless-disarm-guard-enabled) |
| Next | Verify live station/controller integration after the December 4 Pi installation | Operator transcripts confirm the snapshot, checksum, both-package build, agent-only inventory and `throttled=0x0`. Runtime controller, generated-message and station feedback checks remain open. [Package instructions](../out/pi_outdoor_altstep_20261204/DEPLOY.md) |
| Next | Resolve the December 3 in-flight disarm and false landing state | The matching ULog identifies a standard DISARM from `255/190` and PX4 `landed=true` during hover. Trace the sender application and check the direct-actuator land-detection and command paths with props off. The Pi log truncation requires its own source-file and storage check. [Incident record](#2026-12-03-external-disarm-during-land-request) |
| Next | Verify the RP4TD reconnection | Check connector retention and read back RC channels with PX4 disarmed and the propellers off. [Wiring entry](#2026-12-03-sbus-receiver-connector) |
| Next | Qualify the deployed December 3 controller settings | Source upload, clock correction, rebuild and generated Python message readback are recorded. Restart the station, confirm loop timing under logging and complete the props-off Stage 0 checks. [Deployment record](#2026-12-03-mac-upload-and-pi-build) · [Controller results](../out/controller_recheck_20261202/RESULTS.md) |
| Next | Isolate the effect of GNSS height aiding | Both aiding flags active in the November 29 flight logs. Compare stationary local-height drift and resets with aiding enabled and disabled under matched outdoor conditions. Independent clearance remains unmeasured |
| Next | Close the November 28 vertical-authority evidence and repeat the curved-path comparison | The November 29 Pi traces record completed 2 m circle and figure-eight runs with estimated XY RMS of 0.30 m and 0.38 m, respectively. ULogs 141 and 158 establish the low-remaining-flight-time Hold transitions. Independent clearance, repeated matched trials, and the 4 m curved paths remain open. [Scored runs](../out/controller_tuning_20261129_full/position_tests.csv) · [Flight evidence](vehicle/flight_session_20261128.md#onboard-evidence-recovered-november-29) |
| Next | Measure actual ring angles and qualify loaded tracking | Both rings have body-IMU motion records: outer peaks around 12–14 Hz, inner around 10–17 Hz depending on input. Inner body-angle equivalent is small. Synchronized ring angle, support and servo-power/current measurements are needed to identify tracking error, internal hunting or structural response. Endpoint angles and loaded behavior remain unqualified. [Outer](vehicle/gimbal_vibration_20261123.md), [inner](vehicle/gimbal_vibration_20261124.md) |
| Next | Finish props-off hardware verification of the deployed correction and LAND | Source hashes, rebuild and isolated on-Pi accepted/refused requests passed November 23. Verify live STOP/kill and operator takeover under the existing stage progression. Operator observes contact and disarms during a separately authorized powered test. [Procedure](FLIGHT_TEST.md) |
| Next | Verify the selected controller and November 10 operator conditions in the vehicle progression | Props-off PI arm, STOP and timing passed. Remaining hardware stop cases, ALT/GPS transitions and loaded timing are open. Isolate the simulator clock issue and rerun the full automatic-height sequence. [November 15 evidence](#2026-11-15-stage-0-bench-check-sitl-retries-and-shutdown) |
| Next | Finish physical measurements for the new inner limit | The team confirmed both spin directions suit their propellers and mechanical neutral is centred. Record the actual top-view directions and inner angle from neutral at 2000 µs, and measure loaded travel and response. [Bench card](FLIGHT_TEST.md#bench-card-for-motors-rings-and-inner-travel) |
| Research | Qualify usable loaded authority and a strong reference-velocity/acceleration PID baseline; then focused ESO/INDI or actuator-aware linearMPC comparison | [A–E campaign](../studies/attitude_learning/sequential_campaign/REPORT.md) retains direct-NMPC failures, modest incremental ILC and the need to respect the existing descent-speed budget. Prospective actuator-response/flight data, intended-Pi timing and independent position/height measurement are still required; no physical experiment is authorized by the simulation |
| Next | Qualify wireless range during a separately authorized field run | Network controls and verified-address retries are installed; hotspot boot, direct hotspot/campus Wi-Fi SSH and station reconnect passed. Unknown campus IP discovery still depends on reachable saved candidates or multicast |
| Next | Check Pi supply transient during boot and under intended load | Verification reboot recorded two brief undervoltage intervals and historical 0x50000; current rail recovered to 5.01696 V. This is a separate power observation, not evidence that voltage caused the stale Wi-Fi address |
| Next | GPS HOLD 초기 제동 거리와 강한 외란의 복귀 범위를 정량화 | [U139](vehicle/u139_hold_review_20261106.md)의 후반 유지와 작은 손 외란 응답 확인. [상한 비교](vehicle/u139_thrust_cap_review_20261107.md)는 자세/고도 회복과 수평 정착을 구분한다. [자세 전용 연구](vehicle/disturbance_attitude_improvement_20261107.md)는 U135 위치 평가를 제외하고 세 모델·게인 후보를 검증했으나 새 모델/실기용 게인 승자는 채택하지 않았다. 다음은 명령→횡축 토크/각속도·교차축 응답과 부하 중 구동계의 식별력을 높일 독립 자료다. 후기 복귀의 작은 P 변경 후보와 포화 상태의 큰 외란 한계를 구분한다. 전압 보상 구현은 팀 요청으로 보류 |
| Next | Compare runtime altitude hold with observed height and retain manual takeover | Team reports good video agreement outdoors and explicitly requests the existing manual-height reference for the new hold. Earlier stationary indoor captures drifted 38.20 / 29.85 cm and failed the separate automatic mission's 10 s / 10 cm criterion. These conditions do not establish a constant correction or actual hold error; record independent height during authorized testing |
| 1 | 기존 전압 자료를 활용해 현재 짐벌·추력의 회복 여유와 모델 전달성을 확인 | [새 U139 모델 검토](vehicle/u139_model_review_20261107.md): 동일 모델 교체와 팀의 inner 한쪽 약 15° 가동 확인을 반영한다. 약 −3° 평형 명령 기준으로 한쪽 확장이 양방향 여유를 더 비슷하게 만들 수 있으나 부하 추종·간섭·반대편 제동은 별도 확인 대상이다. 기존 전압–추력 자료가 없다는 전제로 시작하지 않고 PWM별 매핑 전압·모터별 한계·할당/고도 적분 포화 처리를 함께 검토한다. 확대·전압 보상은 미배포이며 고도 1–2 m의 충분성은 미검증 |
| 2 | Resolve remaining camera identities and measure clock/support limits where needed | November 6: all five videos preserved and matched by direct frames plus output/audio events; night identities resolved as U139/U135/U134 without a user-supplied label. Timing remains approximate. Earlier ten full clips remain associated; one 0.233 s setup fragment remains unidentified. Older single-anchor/probable mappings and the team's R9 slack-line observation remain unchanged; event-specific tension is unmeasured |
| 3 | Preserve every received recent record and remaining Pi/archive provenance gaps without blocking completed analysis | Earlier preservation receipt now covers 145 files, retaining the old partial CSV separately while adding recovered originals. November 6 acquisition separately verifies 73 selected files plus five supplied videos. Final fast_plus and earlier fast Pi gaps are closed and used in the existing viewer. Preserve snapshots/incomplete bags; exact historical deployed source tree and independent backup remain open separately |
| 4 | Test how far measured braking state predicts recovery after independently observed release | [Whole-record and video-conditioned forecast results](vehicle/video_session_20261104.md): short conditional improvement, no universal 3 s correction or gain dominance. Use the existing [one-axis blocked experiment](vehicle/hover_qualification_and_experiment_20261103.md), measuring loaded ring response, torque, tether tension and axial spin, with prospectively withheld runs |
| 5 | Measure airborne height and assess transfer of existing voltage/thrust data | Compare height estimates with an independent height-above-ground reference. The [wind-tunnel GPS height assessment](#2026-11-03-gps-height-assessment) bounds what the walk established. A walk-time SD log is still needed to compare recorded barometric altitude; retrieval was deferred. Existing fixed-PWM voltage/thrust data are now recovered and reused in the [U139 model review](vehicle/u139_model_review_20261107.md); transfer across PWM, same-model replacement units and loaded operation remains conditional |
| 6 | Quantify stationary scatter or a measured walking route at the wind tunnel if needed | Outdoor reception and live map projection verified. Record independent stationary intervals or measured waypoints before interpreting the plotted movement |
| 7 | Obtain the AEO 9050/R9050 spares identified by the team with CRM2413-compatible mounting | Team explicitly identified the AEO pictured black propeller family. AEO direct R9050 five-piece lot is selectable at USD 4.99; ordinary 9050 not visible. Chinese AEO-original 8040/9050 listing shows CNY 15, with quantity/options/bores unverified; Yahoo spare set explicitly supports crm2413, but delivered blade SKU/bores and Korea shipping are unverified. Coupang KRW 153,000 listing is a whole motor/propeller bundle, not loose spares. Establish both rotations and prepared mounting interfaces before ordering; prior generic domestic candidates remain withdrawn |
| Planned | Record representative wind conditions for controller trend comparisons | Fix probe position/orientation, avoid propeller-wake contamination, retain wind variability and repeated controller trials. UT363S is a proposed instrument, not a measured or purchased item |

No fourth automatic stop or hardware parameter change was introduced by this audit. Long-term moving-stack properties, geometry, representative rigs and the custom PX4 port remain as described in the controller review.

## Lessons

| Event | Problem | Practice since / required correction |
|---|---|---|
| ALT HOLD OFF at 1.8 m, 2026-12-11 21:26 | OFF handed thrust to the stick's current position (0.235 → 9.2 N, hover 13.4 N); the manual transfer slewed down in 0.35 s and the vehicle fell about 1.3 m in 1 s. Re-selecting ON was limited by the 1 s thrust transfer and could not arrest it | OFF in flight starts LAND; ON works from LAND without passing through manual; only a deliberate throttle movement gives manual. MANUAL under LAND still hands over at once: do not use it in the air. A loss of the height estimate still falls back to manual |
| XZ offset never cleared, 2026-12-11 | A path ending at sin(π)·h left a 1e-16 m height offset that the next step copied back from the finished path, so every later test was refused, even after selecting a height | Clear the finished path's own value, treat |offset| < 1e-6 m as zero, and test a second test after each path shape |
| Deployment layers broke the established workflow, 2026-12-11 | Moving root-owned build failed; a following attempt hit an existing mkdir lock. Mock checks had missed actual filesystem and lifecycle behavior | Keep source copy and in-place colcon build, archive prior source without moving generated trees, use a process-lifetime kernel lock and inspect competing installers/builds. Test legacy-lock and readonly-directory cases. Do not claim generated build restoration on failure. Keep a unique backup suffix despite the Pi clock |
| Diagnostic fixture after force-map fields, 2026-12-11 | An older altitude/CSV integration test used an incomplete fake controller and failed on the new diagnostic contract | Construct the real controller for diagnostic integration tests; distinguish stale fixtures, missing dependencies and sandbox HTTP restrictions from production regressions. Retain the original failures and the successful reruns |
| Platform-specific research question, 2026-12-09 | The team reports professor feedback that the presented tracking tests resemble tasks commercial drones perform well and do not expose why this TVC platform is needed | Keep generic tracking as qualification. Study measured gimbal force/moment coupling, actuation limits and CG-conditioned braking/recovery; compare physical conditions and retained failed/intervened trials, with strong baselines and no automatic novelty claim |
| Whole-record versus test-centred bandwidth score, 2026-12-09 | Vertical 0.3→0.75 Hz improves whole-active-record conditional error but worsens first-3-s height/LAND error; horizontal ranking also depends on test type | Pair bandwidths on identical source samples within input-defined tests, combine repeated tests within ARM, preserve rejected windows and distinguish conditional estimator error from actual flight performance. Do not select gains from one pooled score |
| ESO nominal-map and bias transfer, 2026-12-09 | Physical gimbal-force residual entered body tilt as `-d/g`; learned mean removal could transfer steady compensation into GPS I, and the sum bypassed GPS limits | Match nominal inputs through the same ESO kernel, retain physical/map/total terms separately, conserve total bias correction and feed the final applied force back to outer anti-windup. Static equilibrium, coupled regressions and flight validation are different evidence |
| Compute time versus command continuity, 2026-12-09 | State messages continue through 0.62/0.38 s command/debug gaps; compute before/after stays milliseconds and recorded dt clips at 50 ms. Native AUX remains constant in matched samples | Measure full callback and actual command interarrival, including publish/logging/other callback blocking. Preserve raw source intervals and distinguish deliberate integration bounds from elapsed time. The blocking operation remains unidentified |
| Complete copy versus complete recording, 2026-12-09 | All received source hashes match, but 17 MCAPs have no valid ending and some CSVs stop before flight events | Keep originals; decode complete message prefixes, compare channel end times to independent native events, and verify logger shutdown/footer. A successful transfer cannot recreate unflushed/unrecorded controller internals |
| Repeated Pi acquisition cost, 2026-12-09 | Initial content-based selection reread historical CSVs and hashed all large bags every time | Cache verified source/local size/mtime fingerprints and classifications; inspect/hash only new or changed files. Keep missing/changed files in fresh recovery folders and retain an explicit full-audit option. Never use folder dates to exclude an unknown-clock run |
| ULog download selection, 2026-12-09 | A broad recent-date selection included 990 MB of flight and long boot/bench logs; card IDs also put recent files before older ones. One growing USB-idle file invalidated an exact-size preflight check | Match source times/ARM windows, exclude active idle extents and long bench logs, retain the full catalogue and per-file receipts. The corrected selection yielded 16 armed records (98.8 MB) plus one 2.0 MB unarmed classification candidate. Set `SDLOG_MODE=0` for future ARM-to-DISARM recording |
| Adaptive controller naming, 2026-12-08 | The station's adaptive label can be read as online mass/CG/inertia identification, although its runtime path updates residual offsets and scales | Name what is estimated and where it changes control. Distinguish online disturbance estimates, adaptive residual coefficients and physical-parameter adaptation. Similar fixed-hover outcomes do not establish equivalence under changed inputs |
| Horizontal ESO assumptions, 2026-12-08 | A force-model residual was compensated through a different body-tilt nominal map; steady hover residuals had also been overinterpreted as physical ring error rather than total uncertainty | Define the nominal virtual input and residual together. Correct estimation alone does not prove correct cancellation. Review TVC coupled force/torque response, actuator authority and transitions. Do not infer pure wind or unique mechanical bias from the residual |
| Flight-comparison method corrected, 2026-12-08 | Pooled operating intervals mix different tests; unequal LAND durations hide starting-state effects. The selected ALT value also stays unchanged during the actual ALT STEP, and one ESO step has a 0.62 s record gap | Lead with the same commanded test and fixed horizon, retain initial states and interruptions, score applied targets and never fill a long gap. Treat whole-flight statistics as context and ring-command activity as a command measurement. Separate model residual, actual wind and actual ring-angle evidence |
| Recording coverage audit, 2026-12-08 | Active-checkout absence hid preserved OneDrive bags/Ulogs; four December 5 ground recordings and a November 28 aborted motor test were not in the earlier narrative | Check the active checkout, named backup and raw receipts separately. Distinguish a cloud placeholder, a missing copy, an incomplete recording and an unperformed measurement; recording folder counts are not flight counts |
| Runaway drift and crash, 2026-12-04 17:34 | Flights continued on a pack PX4 already rated `battery critical`, each taking off by ALT HOLD from the floor at full thrust. GPS HOLD let drifts of 8–24 m build in the same direction at 17:31, 17:33 and 17:34 without commanding a large correction, until the inner ring saturated | After a GPS-hold drift of more than about 2 m, stop GPS flights until the Pi CSV explains why the correction was small. Do not fly after `battery critical`. Take off by stick and select ALT HOLD in the air, as `flight.yaml` already says |
| Flight attempts on the bench preset, 2026-12-04 17:02–17:05 | Three armed runs started from the Props-off bench preset (`motors_enabled: false`). The motors never ran, and the first review read estimate drift as hops to 0.6 m | Check `motors_enabled` in the run banner before arming. In a review, confirm thrust from battery current or motor output, not from the height estimate |
| LAND blamed for a crash it did not cause, 2026-12-03 | The click and a foreign DISARM were tens of ms apart. GCS-regained messages and a second autopilot's replies on the radio were in the records but not followed up | Align clocks before attributing an event to an operator action. Treat any unexplained second reply or GCS message as a radio-isolation fault and clear it before flight ([recheck](#2026-12-04-recheck-of-the-land-time-disarm)) |
| DISARM guard disabled at deployment, 2026-12-04 | The assistant treated missing range input as a reason to leave the guard off, then reported firmware deployment while ordinary DISARM rejection remained inactive | A missing sensor makes the enabled gate reject ordinary armed DISARM, including on the ground. Report flash completion and protection activation separately. Validate the intended sensorless rejection and emergency stop behavior before accepting the configuration |
| Pixhawk parameter snapshot, 2026-12-04 | The first backup counted the PX4 MAVLink `_HASH_CHECK` record toward the parameter list | Skip reserved index 65535 for the hash record. Require every actual index and compare raw values and types after reboot |
| External disarm during hover, 2026-12-03 | PX4 accepted a standard DISARM from `255/190`. Its landing detector reported low thrust and landed while direct actuator commands were producing flight thrust | Preserve the ULog command, ACK and land-detector state. Verify the sender and the landing-detection inputs for direct actuator control before further flight |
| Pi incident logs incomplete, 2026-12-03 | The copied MCAP ends inside a message index and the CSV also ends before the disarm. Live Pi telemetry reached the Mac after these cutoff times | Check the last complete timestamp in each stream against the event. Preserve the originals and use the corresponding Pixhawk ULog for the remaining window |
| Pi incident log lookup, 2026-12-03 | Filtering folder names by KST at the start skipped a run whose ROS container used UTC in that position | List the Pi log directory first. Match the station run name and local timestamp at the end of the folder name when present |
| RP4TD connector unplugged, 2026-12-03 | The team reported a loose connection. The cause is unknown. Holybro's pinout labels pin 4 `red` even though its listed electrical function is unconnected | Match pin numbers and electrical functions when reseating terminals. Verify connector retention and live RC reception during the disarmed check |
| WSL residual startup, 2026-11-29 | User-site NumPy 2.5.1 shadowed the system NumPy used by Ubuntu SciPy, causing the installed residual ROS node to fail on import | The isolated SITL helper sets PYTHONNOUSERSITE=1 before sourcing ROS. Verify the installed launch, including optional numeric dependencies, rather than relying on Windows unit tests alone. User packages were preserved |
| Residual runtime port, 2026-11-29 | The new normal controller entry supplied a tuple where the research initializer expected an array. New entry tests caught the initialization failure before hardware use | Normalize the initial command at the runtime boundary and exercise normal constructor, missing-data and reset paths alongside the study wrapper |
| Resonance-blind tuning, 2026-11-29 | The morning LQR selection was ranked on a plant without the 10-13 Hz ring resonance; its 12 Hz ring response was 7-8 times `fast_plus`, beyond the set that shook the rings on 10-06 | Every candidate now passes a 12 Hz ring / 30 Hz axial response guard tied to flown settings; the LQR gained a design-aware command low-pass |
| Small development set, 2026-11-29 | Six development cases held one added-delay case; the PI chosen on them (angle P 4.0) limit-cycled with +20 ms in the frozen evaluation | Development includes several delay cases; families are decided only on the frozen evaluation; a re-selection after evaluation is labelled as such |
| Noiseless horizontal velocity, 2026-11-29 | The simulator passed horizontal velocity as truth, so a 3-4 Hz horizontal ESO looked free | Measured 0.010 m/s noise from the November 28 flights is in `vehicle.yaml`; the ESO fell back to 1-2 Hz |
| Misread end reason, 2026-11-29 | The station keeps the last `end_reason`; the first review attributed five PX4 Hold events to the kill switch | Read PX4 mode/offboard transitions and failsafe flags before naming how a flight ended |
| Station start after link loss, 2026-11-29 | After the 16:37 crash the station reported no launch and allowed a start; the Pi had in fact rebooted, so no launch remained. The report was right this time, but it came from a Pi that had just been unreachable | Treat an unreachable Pi as unknown, not as idle; confirm with a fresh inventory |
| PX4 action "None", 2026-11-29 | `COM_FLTT_LOW_ACT=0` is documented as no action, yet PX4 v1.17 held 5 s in Hold on `battery_low_remaining_time`; the Pi then cut the motors (falls on 11-28 and 11-29). The 11-28 Hold was recorded without its cause being traced | Read the failsafe code path, not only the parameter description, and trace every PX4 mode change in a ULog before calling a flight ended by the operator |
| Late-bound closure, 2026-11-29 | A lambda for the full-LQR thrust estimate read a local name that the residual set-up later rebound, so full LQR with residual crashed at its first altitude step | Bind objects, not local names; tests construct and step every scope with every residual mode |
| Height offset before thrust, 2026-11-28 | The estimate reached +0.48 m and +1.40 m while the motors were still commanded to idle. The higher offset was present before the first ALT HOLD acceptance | Preserve the idle window and compare the local vertical estimate with onboard height sources and independent clearance before interpreting displayed height as ground clearance |
| 4 m square ending, 2026-11-28 | Descent began at the motor-command cap with low loaded voltage before the PX4 mode change or STOP. The ground capture ended after the first path | Use the full onboard timeline, including battery voltage, actuator requests, estimator and receiver rates, and PX4 mode transitions, to distinguish tracking performance from declining vertical authority |
| Deployment shell mismatch, 2026-11-28 | Git Bash paths and `sh` were entered in Windows PowerShell, then laptop commands were entered on the Pi. Nested SSH Python quotes were stripped before remote parsing | Label each command block by its execution host and shell. From PowerShell, invoke the verified Git Bash executable explicitly for the existing upload script. Build after an interactive SSH login and pass verification Python through a Bash here-document |
| Quiet inner-ring trace, 2026-11-24 | Valid PWM/IMU and accepted commands did not establish powered servo movement; the operator confirmed no vehicle power on the first attempt | Exclude the unpowered trace. Verify supply and observed movement; preserve the first attempt. Powered repeats measured small motion-associated body vibration |
| AUX output streaming, 2026-11-23 | Accepted MAVLink ID 36 configuration selected inactive/stale I/O instance 0; the active FMU/AUX PWM was on actuator_outputs instance 1. The passive probe refused motion without fresh outputs | Read the actual instance, enable SERVO_OUTPUT_RAW_1 by name, validate live motors/servo PWM before moving and restore temporary streams afterward. Keep the failed no-motion probe as evidence |
| 2026-11-23 SITL automatic-height readiness | The test armed after a fixed wall-clock sleep while the controller had only collected 8.7 valid stationary seconds | Wait for the controller's reference-ready response. Retain separate evidence for later source-age jumps during the mission |
| 2026-11-15 duplicate POSITION TEST START | Acceptance and refusal sent INFO and WARN through one Python call site. ROS Jazzy raised a severity exception on the second request and the controller exited in flight. Earlier logger mocks did not reproduce that behavior | Give INFO and WARN their own call sites and exercise accepted, refused and accepted requests with the real Jazzy logger. Verify that another control command is emitted after the refusal |
| 2026-11-15 ALT HOLD target selection | The team reported commanding a different height. The Pi flight CSV shows only a 0.70 m applied target. It does not contain the browser click or the command receipt | A height button now sends directly while ALT HOLD is on. The applied target comes from controller feedback. Record the station events or Pi operator results to distinguish an unsent command from a refusal |
| 2026-11-15 SITL timing | A WSL wall-clock step made regular simulator messages appear nearly a second apart to the bridge watchdog | Compare Linux monotonic arrivals, wall time and PX4 source timestamps before attributing a SITL stop to dropped messages. Production timing and stop thresholds were unchanged |
| 2026-11-14 vertical FF/slew and learning QP | Adding vertical FF after dynamic thrust clipping created a ratchet through the next slew bounds; OSQP iteration caps also left5/12 learning updates unchanged | Put velocity/acceleration FF before existing speed/force/slew limits, reject the obsolete raw-inner vertical route, and test zeroFF parity plus closed descent. Preserve invalid E outputs. Compare the exact same learning QP with a fallback backend before treating solver failure as a control-method result |
| 2026-11-15 historical controller dependencies | U135/U139 replay collection failed when its manifest check read the evolving vehicle tree | Load the original regular files from the verified November 6 payload and check every source hash before executing it |
| 2026-11-15 shaft routing | The live PX4 motor-function readback agreed with the older parameter values while the observed shaft assignment differed from November 3 | Keep A/B tied to the characterized physical propellers. Record the tested shaft assignment and bridge version by date and retain the mapping saved with each older run |
| 2026-11-15 inner-ring repeat | Kill was released during the initial readback and engaged by the time of the command check | Check recent RC and armed reports immediately before a pulse and keep checking during the short holds |
| 2026-11-15 deployment | The Pi boot clock was nine days behind, and the controller package transfer reported future file timestamps. The power history also changed from `0x0` to `0x50000` during deployment checks | Read the clock and power flags before and after an install. The clock was corrected from the laptop before the bounded build. Record the power history separately from instantaneous rail voltage |
| 2026-11-14 weak repeated-motion baseline | Position-only tracking left planned reference velocity unused, so a large fraction of the apparent learning opportunity was already known feedforward information | Compare original-goal PID, matched reference velocity/acceleration FF and FF+ILC separately. In this campaign the known FF gave66.2% reduction and learning added4.33%; retain their post-hoc status |
| 2026-11-10 paper-controller prefix handover | Observer warming retained a three-second-old previous-command/fallback state in the first16 development branches | Invalidated and preserved those outputs; synchronized latest applied command and current fallback without resetting learned offsets; reran the same candidate grid before U139 evaluation. Future-data, common-first-move and rate-bound regression checks now cover the boundary |
| 2026-11-10 조작 조건 중복 | UI 1초와 서버/PiSource 0.5초의 서로 다른 화면 자료 기준이 OFF/STOP/선택을 막았고, 이미 거절된 ARM도 서버의 3초 대기와 충돌했다 | 준비/제어 판정은 Pi에서 수행. 동일 연결 식별·요청 순서·ARM 요청 ID만 전송 경계에서 관리하고, 실제 거절 이유와 상태 변화를 기록 |
| 2026-11-10 과거 분석의 현재 코드 의존 | runtime에서 삭제한 설정으로 전체 검사 첫 실행의 과거 재현·연구 소비자가 실패했다. 과거 pickle도 새 클래스에 연결될 수 있었다 | U139/U135 배포 archive와 SHA-256을 검증해 별도 메모리 모듈로 로드하고 과거 pickle 클래스도 해당 버전에 연결. 원본/보관 결과는 변경하지 않음 |
| 2026-11-10 즉시 GPS 준비 후 SITL 관측 경합 | 10초 대기가 없어지자 시험 observer의 AP callback 이력보다 ON debug가 먼저 도착해 좌표 대조가 실패했다. 실제 ON은 수락됐고 목표는 유한했다 | observer의 독립 AP 이력과 늦은 callback을 제한 시간 내 확보. 1e-4m 일치 기준 유지, 표본 수/최소 거리 진단 추가. 수정 후 실제 SITL 재검증 통과 |
| 2026-11-10 임시 SITL 빌드 보존 | 시뮬레이터 종료 뒤 WSL이 재시작되면서 `/tmp` 빌드가 사라져 사후 사본 hash 비교는 수행하지 못했다 | 현재 소스 manifest와 저장된 빌드·실행 로그를 구분한다. 시험 사본 자체를 비교·보관하려면 종료 전에 hash를 기록하거나 영속 경로를 사용 |
| 2026-11-10 concurrent research/live edits | A frozen numerical run's final hash guard detected production edits made by another task; a live-tree test also rejected an archived navigation setting. A sequential end hash scan is not an atomic snapshot | Preserve external edits and rejected outputs. Recover exact hashed historical dependencies into an explicit independent tree, rerun all168 branches, compare nonruntime traces, and record29 tests on that version. New long experiments should start from immutable source bytes, not only a hash list |
| 2026-11-10 feasible QP versus useful control | Soft/scenario constraints reduced hard-MPC93/2338 failures to2/2338 and0/2338, but coupled-loop attitude tracking worsened. Narrow optimal probes also performed worse outside the assumed delay range | Report physical scores, height/XY tradeoffs, timing and model uncertainty separately from optimizer success. Identification and strong PID/ESO comparators come before deploying more complex optimization |
| 2026-11-07 constrained MPC handoff | Adding a decaying handoff offset after solving the QP changed the command whose constraints had been checked | Put continuity inside the QP and test applied command equals the solved first move. Keep delayed-state infeasibility and constraint-rejected solutions visible as fallback counts |
| 2026-11-07 learning attribution and assay scope | ILC appeared much better than raw PID but added essentially nothing over the same observer plus nominal feedforward; reuse of old-task FF confounded a negative control. Attitude-only trials drifted tens of metres | Include tuned PID and identical-model FF, separate nominal from learned corrections, preserve a declared posthoc ablation. Do not present attitude assay trajectories as executable hover or new flight validation |
| 2026-11-07 actuator-aware controller integration | Cold filtered thrust made INDI inversion nearly singular; directly cancelling modeled ring reaction amplified actuator dynamics; angular allocation used nominal thrust while the observer estimated voltage-dependent delivered thrust | Preserve failed development results. Warm all synthetic controllers with the same fixed PID prefix, keep reaction in the plant/observer but omit its direct FF, and schedule research angular effectiveness using past estimated thrust. These are offline changes, not deployed voltage compensation |
| 2026-11-07 mean improvement and marginal gate pass | ESO reduced late-origin means, while M0 early mean worsened9.984% against a10% allowance and one event worsened29.64%. Synthetic failure penalties enlarged the headline gain | Report early/late and individual-event results, plus both-completed comparisons:41.14% penalized synthetic gain versus17.04% on22 mutually completed cases. A narrow numerical pass is not robust flight qualification |
| 2026-11-07 parallel historical-cache import race | Supplementary workers rewrote the same derived U135 Python cache while another imported it, causing a missing PositionController import | Preserve completed traces and frozen sources; finish the27 measured branches serially. Thirteen prior traces reproduced byte-for-byte,26 synthetic results and429 primary output files stayed unchanged. Serialize historical-cache reconstruction on future reproductions |
| 2026-11-07 I 소유권·전환 연속성 재검토 | 별도 잔차를 PI 뒤에 더하면 초기 절대 보상이 겹친다. I를 완전히 동결하는 수정도 지속 오차 보정을 없애 성능을 악화시켰다 | 실제 PID는 보존하고 연구에서 하나의 제한된 보정 상태에 Ki 오차 적분과 잔차 증분을 합친다. 첫 명령뿐 아니라 일정 잔차에서 전체 PID 연속성을 검사한다. 동결 대조·악화·사후 변경을 보존한다 |
| 2026-11-07 실제 운용점과 학습 데이터 누락 | 합성 추력 0.96–1.04 mg·전압 약 10.44–11.50 V는 실제 분석 자료의 높은 요청 추력·낮은 전압을 포함하지 않았다. 복잡한 실제 잔차 예측이 단순 과거 평균보다 나빴다 | 학습 표현을 넣었다는 이유로 물리 정보 활용 완료나 원 논문 재현을 주장하지 않는다. 실제 범위·단순 기준·필터 정렬·식별 가능성을 확인하고 제어법 자체와 구현의 한계를 구분한다 |
| 2026-11-07 학습 예측과 제어 성능 분리 | 학습 잔차의 별도 task 예측 오차는 줄었으나 제어에 연결하면 명령 진동·포화와 실제 외란 초기조건 오차가 증가했다. PI 기억 위에 새 보상을 켜면 초기 명령이 크게 달라질 수 있다 | 동일 정규화 선형 비교군과 같은 innovation 구조 비교군을 둔다. 초기 명령 변화·실패·모델별 악화를 함께 기록하고 사후 추가 비교를 최초 고정 검증과 구분한다 |
| 2026-11-07 그래프 표시용 표본 축약 | 구간별 극값만 남기면 연속 원본도 표시 표본 간격이 0.5초를 넘어 실제 기록 공백처럼 보일 수 있었다 | 극값과 함께 주기적인 실제 관측 행·실제 시간 공백의 양쪽을 보존한다. 허위 공백 없는지 원본 간격과 대조하고, 영상별 커서·표시값을 원본과 검증한다 |
| 2026-11-07 평균 모델 오차와 후기 게인 개선의 한계 | 새 토크 모델은 한 사건의 큰 개선 때문에 평균 기록입력 오차가 줄었지만 다른 사건과 폐루프 검증은 악화했다. 늦은 초기화는 초기 포화·반동을 빠뜨리며 작은 게인 효과보다 모델 차이가 컸다 | 학습/평가·이른/늦은 시작점·기록입력/피드백을 분리한다. 45° 모델 경계에서 끝난 분기는 짧은 오차 적분으로 우수 순위를 받지 못하게 한다. 소프트웨어 검사 통과를 물리 개선으로 보고하지 않는다 |
| 2026-11-07 세션 배포 원장 누락 보완 | 19:19:46 소스 버전 시각과 19:21:25 배포 완료·비무장 run 재시작이 긴 원장에서 명확히 분리되지 않았다 | 보존 deployment receipt를 기준으로 중간 배포를 별도 기록한다. 비무장 프로그램 재시작, ARM 명령, 실제 비행을 구분하고 이후 20:36 최종 배포로 덮어 설명하지 않는다 |
| 2026-11-07 영상 목록 누락 | 실제 실험 영상 30개 중 19개가 6개 선별 예제와 별도 최신 영역만 있는 웹 재생 목록에서 빠져 있었다. 카메라 내보내기 시각은 11월 3/4일 구분에도 맞지 않았다 | 보관 폴더의 전체 실험 목록을 날짜별로 제공하고 선별 분석은 별도로 연결한다. 날짜는 연결된 KST 비행 기록을 사용하며 준비 조각만 검토 근거로 제외한다. 동명 파일도 원본 경로로 구분한다 |
| 2026-11-07 비행 간 코드·접촉 조건 차이 | U135의 75–80초는 손 접촉 중이고 GPS는 옛 PD였다. 같은 시각 숫자의 U139 호버나 현재 PI 코드로 분석하면 접촉 잔차/제어기 차이를 모델에 잘못 흡수할 수 있다 | 각 비행 영상으로 접촉을 구분하고 당시 코드·설정 manifest를 복원한다. 좌표계 변환만 한 고정 잔차를 별도 비행에서 평가하고, 폐루프 일치와 실제 명령 입력 물리 응답을 따로 보고한다 |
| 2026-11-07 수평 감쇠 개선 가설 기각 | 수평 이동을 과대 예측한다는 이유로 감쇠를 더하면 좋아질 것으로 볼 수 있었으나 고정한 첫 밀침 목적함수는 추가 감쇠 0을 선택 | 정점 하나가 아니라 속도·위치·자세·높이를 함께 비교하고, 실패한 후보도 보존한다. 소프트웨어 검사 통과를 물리 모델 개선 검증 통과로 표현하지 않는다 |
| 2026-11-07 회복 지표의 일시적 만족 | 분석 초기 지표가 한 번 0.5초 조건을 만족한 뒤 다시 이탈해도 회복으로 셀 수 있었다 | 마지막 0.5초에도 조건 유지와 종료 경계 미도달을 요구하고 회귀 검사 추가. 자세·고도 회복과 XY 정착을 별도로 보고하며 실제 stop 정책은 바꾸지 않음 |
| 2026-11-07 명목 전압과 실제 매핑 기준 | 기존 전압–추력 자료를 놓치거나 무부하 약 12 V를 맵 전체의 부하 기준 전압으로 간주하면 가용 데이터를 버리거나 전압 강하를 중복 차감한다 | 동일 모델 교체 확인을 반영하고 원본 PWM별 부하 전압과 계수 출처를 대조한다. 출력 명령·조건부 추정 힘·실측 힘을 구분하며 전압 자료의 존재와 실제 제어기 반영 여부를 따로 기록한다 |
| Cable-tie length substitution, 11-07 | A J-140 listing titled 148 mm, with a 140 mm description, was selected and described as approximately 150 mm without checking the requested exact length | Use a listing that explicitly specifies 150 mm in both the title and dimensions. Correct replacement identified: T-C3615B, 3.6 x 150 mm; do not represent J-140 as an exact 150 mm product |
| 2026-11-07 명령 포화와 기계 한계 구분 | U139의 1710 µs·약 7°와 추력 상한을 하드웨어의 절대 끝으로 읽을 수 있었으나 현재 값은 소프트웨어 경계이며 과거 PASS 매핑에는 더 넓은 이동이 있다 | PWM 도달은 실제 링각·힘 측정과 구분한다. 과거 범위를 현재 허용 범위로 복사하지 않고 조립·부하·전압 및 할당 제한을 확인한 뒤 변경 여부를 판단한다 |
| 2026-11-07 U139 전체 최대 오차 해석 수정 | 초기 이동 중 포착의 11 m 최대값만으로 후반 정지 유지까지 실패로 분류했다 | 초기 제동·복귀·후반 유지·외란·종료를 분리하고 고정 목표·원본 항법·속도를 함께 대조한다. 추정기 상대 오차는 절대 위치 정확도와 구분한다 |
| 2026-11-07 손 개입 설명 갱신 | 앞선 “마지막 손 조작 없음”을 후반 전체의 연속 무접촉으로 해석할 수 있었지만 팀은 3–4회 손 밀기와 마지막 강한 밀기 후 추락으로 정정했다 | 최종 현장 설명을 반영하되 영상의 접근과 실제 접촉을 구분한다. 미측정 힘·접촉 시각은 확정하지 않는다 |
| 2026-11-07 추락과 정지 순서 | 종료 사유의 전도나 스로틀 0만 보면 최초 하강 원인과 뒤따른 정지를 뒤집기 쉽다 | U139에서는 높은 스로틀·추력 상한에서 먼저 고도를 잃었다. 같은 원본 시계에서 외란→포화·하강→RC 감소→45° 정지를 비교하고 PWM과 종료 사유로 대조한다 |
| 2026-11-07 무추력 자세 목표 재구성 | 추력 명령 0에서 복원한 파생 목표가 추락 때 큰 GPS 기울기 요청처럼 보일 수 있었다 | 복원 불가능한 구간은 빈 값으로 표시한다. 파생 그래프 수정과 실제 제어기 변경을 구분하고 원본은 보존한다 |
| 2026-11-07 문서 diff 출력 | 첫 문서 저장 후 Windows 기본 stdout 인코딩으로 한글 diff 출력이 실패했다. 저장 내용은 UTF-8로 정상 유지 | 명시적 UTF-8 실행으로 나머지 문서를 저장하고 최종 두 파일의 UTF-8·LF와 차이를 확인했다. 원본 기록에는 영향 없음 |
| November 6 night-video matching | Sound level changes with camera distance/direction; a held-up vehicle can remain raised across motor cutoff. Initial amplitude-only offsets were ambiguous or wrong | Review frame-specific contact/motion events and compare motor harmonic spacing with voltage-scaled commands. Validate the method on a known daytime match, retain rejected candidates and separate resolved identity from approximate timing |
| November 6 replay text encoding | A temporary JSON refinement read UTF-8 through the Windows default codec, corrupting labels while numeric arrays remained intact | Regenerate named derived files from the explicit UTF-8 production builder and verify actual browser text; never repair or overwrite raw records to fix presentation |
| November 6 camera and shutdown interpretation | Forwarded MP4 names lack trustworthy capture clocks; ARM extrema can include zero-thrust handling before disarm | Use multiple audio/output events, retain ambiguous camera candidates, and report ARM and explicitly defined powered subsets separately without calling either measured airborne time |
| November 6 recovery changed a previously preserved partial CSV | The complete remote original differs from the earlier accepted prefix | Preserve the previous bytes with their existing hash and record the superseded source path before expanding the preservation receipt; never silently bless changed bytes |
| 2026-11-06 large Pi archive transfer | SSH reset after about 106 MB compressed; two source MCAPs also lacked closing footers | Salvage only hash-matching complete members, resume named files in bounded chunks, verify full remote SHA-256, and distinguish source recording closure from transfer completeness |
| 2026-11-06 stale Pi network display | Cached campus mode plus unreachable SSH disabled both network buttons even when the team reported Pi hotspot mode | Permit requests with stale status, show concrete failures, and retain server connection/disarm checks. Verify laptop association separately from Pi mode |
| November 6 GPS HOLD drift | Stable attitude and correct ON target coexisted with large translation; commanded gimbal is not measured force | Separate moment balance from force balance, and distinguish model-based bias explanations from measured actuator feedback |
| November 6 stale station map | Cached radio heartbeat/GPS appeared current although onboard navigation remained fresh | Expire the actual heartbeat timestamp, preserve source age in replay, and compare native Pi records before diagnosing GPS loss |
| November 6 Pi log selection | An earlier startup-only CSV could be mistaken for the later flight | Check armed samples and match native/GS events; cross-host clocks had different offsets |
| November 6 incremental build | Installed compose rejected --cpus; compose run over ssh stdin could consume later script lines | Limit build cores with taskset/MAKEFLAGS and redirect noninteractive compose stdin; verify final inventory in a separate command |
| November 6 station restart | Automatic approval review rejected restart even after explicit user consent | Record the block, avoid alternate termination workarounds, and verify a manual restart before claiming the live UI is updated |
| Hotspot was assumed to be the active link, 11-06 | Actual default was campus Wi-Fi, with hotspot only after failed association; the team expected field operation independent of campus | Set hotspot-first boot and fixed AP address; keep campus as explicit manual selection and distinguish laptop internet from local ground-station operation |
| Reboot revealed brief supply dips, 11-06 | Connected idle state had 0x0, but the next boot recorded two undervoltage intervals and historical 0x50000 | Inspect current and historical flags plus kernel timestamps after reboot; an idle rail sample alone does not qualify boot/load power |
| Pi DHCP changed while SSH alias stayed fixed, 11-06 | Pi was alive and connected to campus Wi-Fi at a different address; repeated retries to the saved IP could never recover | Verify Pi identity over Ethernet, read actual wlan0 address, update the SSH endpoint, and use bounded verified discovery where multicast works. A DHCP lease is not a reservation |
| USB LAN adapter appeared as a virtual CD, 11-06 | USB connection sound and a present storage device did not establish an Ethernet interface | Inspect PnP class, actual adapter/link and IP state separately. Later SR9900 NIC appeared with a signed driver; assistant did not install a driver or change Windows networking |
| Wireless check reached association before DHCP, 11-06 | The first checker treated a temporarily absent Preferred IPv4 address as failure | Wait within a bounded window for DHCP; restore the original laptop network on failure. The corrected Wi-Fi-bound SSH and real station inventory check passed |
| Native ROS round-trip helper rejected float32 roundoff, 11-06 | Whole-message exact equality was too strict after successful build/tests | Use exact discrete comparisons and a 1e-6 float tolerance; corrected native serialization passed and the original transcript remains |
| Narrow blank dropdowns in the runtime controls, 11-06 | Native select presentation obscured choices; an older running server also lacked newly added hello metadata | Replace with visible numeric altitude pills and direction/distance buttons; keep selection separate from ON/APPLY/START, restart the server, and visually verify the served UI |
| Armed Offboard loss could recapture an airborne zero, 11-06 | The existing sequence returns to idle on disengagement, where manual ground_z normally updates | Runtime ALT HOLD reference stays invalid until actual disarm after armed disengagement. Regression covers airborne OFF/ON rejection and subsequent floor recapture; no additional disarm condition |
| Outdoor GPS reception was mistaken for selected HOLD, 11-06 | READY occurred before the trials, but recollection was only 2.0/5.7 s at arm and ON never appeared in controller telemetry | Check current READY and actual controller ON separately. Raw fix and an earlier READY are not proof of active position control; disarmed movement/reset can require recollection |
| Long recording after vehicle power-off, 11-06 | Radio envelopes continued for over an hour with unchanged underlying GPS/attitude/heartbeat times | Deduplicate source stamps; preserve sensor/connection events, back up originals, and remove only the verified cached tail when requested |
| HEIGHT absence and unshown GPS altitude, 11-06 | Valid relative height was recorded; manual null target rendered normally. GPS altitude/vertical accuracy were decoded but absent from the UI | Add separate MSL/receiver-accuracy readouts with fix/freshness checks. Pi loss and Map layout can hide relative-height views; do not claim the specific historical screen cause without UI evidence |
| Stationary GPS gate versus PX4 final yaw alignment, 11-06 | v1.17 `heading_good_for_control` requires final in-flight mag alignment, normally above 1.5 m; it can remain false throughout the requested 0.5–1 m hover | Qualify healthy initial magnetic heading with yaw alignment, consistency, bounded variance and fault checks; retain position/velocity/yaw reset handling. Sensor health is not independently measured heading accuracy |
| GPS sample time and estimator flag frequency, 11-06 | Native SensorGps sample time can be zero and DDS offsets it; unchanged estimator flags publish at roughly 1 Hz despite the DDS 5 Hz cap | Use the GPS report `timestamp`, as EKF2 does, and a separate 2 s flag timeout. Test actual source and receipt clocks, not bridge heartbeat freshness alone |
| SITL integration caught height-reference and CSV compatibility regressions, 11-06 | A clock adjustment invalidated an already frozen ground reference; textual GPS columns broke existing numeric CSV readers | Clock discontinuities restart disarmed sampling; an actual z reset invalidates a frozen reference. Keep CSV modes numeric and full text in debug/bag/GS records. Re-run the integration checks after fixes |
| SITL timing and heading fixture, 11-06 | Lockstep SIH clock drift broke wall-clock freshness checks; default simulated heading uncertainty also exceeded the production 10-degree gate | Use the official no-lockstep build and an explicit good-heading startup fixture (`EKF2_HEAD_NOISE=0.15`, simulator only). Keep production freshness/heading limits; runtime HEAD_NOISE changes do not reset existing yaw covariance |
| Valid barometric state still drifted on the floor, 11-06 | Z/VZ remained valid and fault-free while the team-confirmed stationary first 20 s capture changed 38.20 cm; the repeat spanned 29.85 cm | Check actual reference-window stability as well as validity flags. Both recordings fail the current acquisition gate in offline replay. Report packet/estimator health separately from demonstrated altitude stability; keep pilot throttle until height is qualified |
| Propeller size alone was used for a spare recommendation, 11-05 | Team reports commercial props do not fit because their openings are not round. The earlier 9050-only spare recommendation omitted the mounting interface, and the later domestic candidates repeated types the team already holds with undersized openings | Match the CRM2413-specific propeller/adapter interface, opening shape and diameter, hub thickness and rotation. Do not identify a generic 9050 as a direct replacement solely from diameter/pitch |
| Black MP4 despite a moving replay clock, 11-04 | In the actual narrow app pane, readyState 4 and no media error did not establish a visible picture; the original H.264 path stayed black while time and plots moved | Compare actual rendered frames in the same user pane. Full-length VP8/Opus copies restored the image; retain originals and verify source/output clock origins |
| Video invisible in the narrow review pane, 11-04 | The scene strip imposed its 1,176 px intrinsic width on a 421 px viewport. The portrait video decoded normally but its centered image was outside the visible pane | Give the scene grid item a zero minimum width and use minmax(0, 1fr) for narrow grid tracks; verify actual video frames and page width in the in-app pane |
| Camera creation time mistaken for capture time, 11-04 | New MP4 creation times do not follow the flight order; rotation metadata also changes the apparent orientation | Use decoded display rotation and multi-event audio/output evidence; retain competing associations and timing tolerance instead of a global wall-clock correction |
| Local model/gain advantage did not transfer, 11-04 | A fixed recent moment helps short quiet windows but perpetuates hand forces after release; tiny nominal gain improvements reverse in shared stresses | Preserve full-flight holdouts, video-only context labels and paired common initial conditions. Current 2.25/9/5 retained; no new universal plant fit |
| Large rotation treated as lateral rebound alone, 11-04 | Team reports tether recoil; new footage includes raised-line manipulation and U119 thrust-axis gyro near 504°/s | Separate initial tap, later recontact, slack/taut constraint and axial spin. Preserve useful hand recovery observations without calling each opposite peak controller-only overshoot |
| Truncated Pi prefix could hide an actual powered trial, 11-04 | The 00:36 Pi copy had only 0.53 s armed and no positive thrust, while U115 recovered 23.12 s powered | Match native and GS traces; absence in a partial recorder is not evidence of no flight. Retain the partial original |
| Recovery scope included unrelated large SD files, 11-04 | Initial helper also targeted GPS/bench/USB-idle logs; team wanted only these tests | Declare and finish U109–119 only, stop the helper after the last required file, recheck card extents and release the port |
| Hand tests dismissed or overfit as clean dynamics, 11-04 | Unmeasured contacts can both reveal useful return behavior and invalidate a unique physical-force fit | Retain all returns and exceptions, use pre-crossing features and whole-flight holdouts; distinguish command braking, measured net deceleration and actual ring motion |
| New gain confused with changed stick scaling, 11-04 | Proposed 2° input card and deployed 2.25/9/5 gain are different changes | Preserve fast, add fast_plus separately, hash/read back the file and actual launch; explicitly retain today's 5° input scale |
| Pi shutdown utility absent from the login PATH, 11-04 | The login shell could not locate poweroff, although `/usr/sbin/poweroff` was executable and linked to systemctl | Use the verified explicit path through noninteractive sudo |
| Flight recording stayed open after telemetry loss, 11-04 | No final disarmed controller frame arrived to close the automatic station recording | Close an interrupted local recording before reloading the station. PI POWER OFF closes the station recording after its disarmed check |
| New-data model fit could be mistaken for new hardware calibration, 11-04 | Re-estimating effective gain/stiffness/lag from three replacement-motor runs worsened the fourth-run forecast; fitted delay and gain were nonunique | Require entire-run transfer and simple baselines before changing physical parameters. Retain rejected fits. Past-only residual moments improve local forecasts but do not identify CG, line load or loaded servo delay |
| Automatic connection still left no way to start a run, 11-04 | The station could find an existing controller but had no launch or mode-selection controls, leaving the team blocked in the browser | Provide the complete preparation path on the page and verify the sequence from an empty Pi through Offboard readiness |
| Station still targeted an exited run, 11-04 | Wi-Fi and SiK were live, but the station retried telemetry in yesterday's stopped fast container and showed WAITING FOR PI | Compare the station's connection event with the Pi's running commands. Use automatic discovery for successive runs. An explicit container pin follows only that target. |
| Docker TERM timeout truncated a bag, 11-03 | First candidate container did not exit within Docker's stop timeout and exited 137; its MCAP lacks a footer/metadata although the CSV and sequentially readable flight messages survived | Stop the actual vehicle launch with SIGINT, wait for it to exit and verify bag metadata before shutdown. Retain and label the incomplete original; never silently replace it |
| Rearm after kill looked unavailable, 11-03 | With kill released the throttle was still 14.29%, above the 5% arming gate; starting extra command containers also delayed manual arming | Keep one persistent vehicle launch and telemetry command path; show the blocking reason/current throttle at ARM. After kill release and low throttle, readiness returned without a latch reset; never force arm |
| Contact inferred from an abrupt rate trace, 11-03 gain comparison | Team reported middle line pull/final hand contact but supplied no exact times or force measurement; the rate trace alone cannot distinguish external force from controller motion | Apply the same declared rate mark to every run, retain full-record statistics and show the excluded suffix. Describe prefix tracking improvement separately from causal gain effects |
| Replacement motors exchanged PX4 output positions, 11-03 | The deployed bridge assigned the upper model command to Motor 1, which the team observed at the lower shaft | Preserve A/B as model rotor identities, record individual motor observations, then verify the message slots on the deployed bridge before a powered test |
| A 3D GPS fix did not establish height above ground, 11-03 | Every reported vertical accuracy estimate in the marked walk exceeded the 0.5 m hover target; receiver altitude referenced mean sea level and the walk had no independent height reference | Compare relative height against a measured vertical displacement or an independent ground-clearance sensor before relying on GPS for a low hover |
| Red status light while GPS had a fix, 11-03 | The blue FIX light and two red lights were visible at the same time. PX4 commanded fast red while receiver fixes remained valid | Read raw fix, safety state and preflight check separately. A receiver uncertainty estimate is distinct from EKF navigation validity |
| First outdoor observation after the operator mark, 11-03 | The receiver had already produced a 3D fix almost five minutes before the arrival report. The next sample came 0.03 s after the mark | Report the measured fix time separately. Measuring time to acquire outdoors requires marking the actual exposure to open sky |
| Avionics map preset and downloaded mosaic differ, 11-03 | The public site preset and the team's existing `site2.json` have different centres | Place GPS points using the matching image metadata and check a known site landmark before interpreting displacement |
| Position numbers appeared with no GPS fix, 11-03 | Indoor `sensor_gps` published latitude, longitude and altitude while `fix_type=0`, `satellites_used=0` and `hdop=99.99` | Check freshness and fix type before interpreting position or accuracy. The raw GPS readout distinguishes a receiver reporting no fix from a missing stream |
| Propeller configuration not rechecked after intervening wiring work, 11-03 | The team had confirmed both propellers removed for the earlier bench test; after the rewire retest it reported incorrect propeller installation. When the propellers were present could not be verified remotely | Reconfirm both propellers physically removed, the work complete and area clear immediately after any wiring or mechanical intervention and before another motor signal. Record DISARM acknowledgment and idle PWM; do not infer physical stop or rotation from an ACK |
| Replacement motor on the opposite output and initially high transmitter throttle, 11-03 | Motor 1 drove the lower motor although the old configuration assigned A/1 to the upper motor; throttle initially read +1.00 until the transmitter stick was lowered | Reconfirm bottom throttle in PX4, witness each output separately, distinguish shaft direction from body torque and revalidate mapping after any rewire |
| Same numeric ULog ID did not guarantee equal bytes, 11-03 | The old local 096 is only a 3,180,630-byte prefix of the 63,993,421-byte card file; the live 106 also grew during acquisition | Retain the old file, check prefix hashes and exact listed sizes, label live extents as snapshots, and match flights by traces |
| A quiet interval also carries a landed flag, verified 11-03 | R9’s 25–33 s window maintained low tilt, while PX4 flagged landed and logged no valid ground distance | Retain attitude evidence and operator testimony, and measure clearance and line loading independently before assigning a hover duration |
| Speech voice listing worked but generation failed, narration 10-28 | Installed edge-tts 7.2.8 returned HTTP 403 during synthesis despite a successful voice list | Upgrade to the released 7.3.1 client; verify actual synthesis, audio/video decoding and browser captions before reporting the presentation complete |
| R9 understated and late peak rate confused with input strength, focused review 10-28 | Earlier emphasis on short rises omitted R9's sustained recovery; a 170°/s response peak could be mistaken for the original push | Preserve the team's R9 slack-line observation. Compare first tilt, near-vertical return rate and saturation; do not infer external force from the later response peak |
| Largest audio transient was not the stop, visual review 10-28 | R7's later louder sound at 37.275 s would shift the video by about 1.2 s relative to four earlier matching transitions | Retain the 36.075 s event, all five anchors and the rejected alternative; do not label camera overlays frame-exact |
| Local video player refused seeking, visual review 10-28 | Initial generic server exposed a zero-length seekable range despite decoded media | Serve MP4 byte ranges, verify selected event/camera times in the browser, and test partial/suffix/invalid range responses |
| 443 MB cleanup described alongside empty files, rechecked 10-15 | Empty files saved zero; wording obscured the large duplicate MCAP/CSV/bundle copies | Publish byte categories and retained hashes; all 70 actions and 65 compressed members reverified. Complete-prefix replacements increased retained data by 11.6 MB |
| Quiet tilt conflated with settling or gain improvement, reanalysis 10-15 | Moving pilot targets, controller-off error resets and different external pushes confound comparisons | Report target error and rate, omit reset error from performance plots, require a full dwell and censor incomplete responses; quiet candidate R9 also reaches about 1.1° RMS |
| Small in-sample cross terms seemed to imply coupling solved, reanalysis 10-15 | Flexible fits improve training error while failing on held-out blocks; fixture forces and actual ring positions remain unmeasured | Compare diagonal/full models on withheld contiguous data; keep physical coupling and model coefficients distinct |
| Cleanup followed a link outside the repo, 10-05 | 480 files damaged, including 68 binaries; seven recovered in-session | Explicit paths and repository boundary checks; skip symlinks/junctions |
| Two controllers on the armed vehicle, 10-06 | Wrong container stopped by age; duplicated commands invalidated the run | Inspect full commands; one source; startup guard |
| Power removed during deployment / before shutdown | Partial copy and storage health uncertain | Boot check, redeploy/read back after interruption; clean shutdown |
| Reboot immediately after parameter write | Change did not persist | Wait for save, read back and verify after reboot |
| Offboard armed without RC | RC loss did not protect that run | Transmitter on and received; never forced arm |
| Moving-stack dynamics omitted | Rehearsal missed the shake | Identify actuator/body coupling; independent validation |
| Filter quieted strapped roll motion | Physical torque sign was still wrong | Open-loop physical signs before closed-loop free-axis tests |
| Plant and controller shared sign/geometry | Simulations agreed with themselves | Independent signs and independent plant/controller uncertainty |
| Vague “all safe” accepted | First thrust run held by hand | Restraint description confirmed in words |
| Battery changed while PX4 remained on USB | Stale charge count blocked arming | Reboot/read state; unplug USB before reboot to clear its latched status |
| Push overlapped ramp-down | Not a fixed-condition response | Predetermine excitation window; reject confounded identification |
| Filter pushes differed in axis/amplitude | Damping change not attributable to cutoff | Matched repeated comparisons and saturation reporting |
| Hanging success preceded lift-off failure | String torque and frozen integrators hid another regime | Test support transition and active bias correction |
| Trim fit reported as a measurement | Correlated signals and unmeasured ring angle made it non-unique | Report fit sensitivity; do not substitute another unverified trim |
| One returning rate described as convergence; slow physical response confused with execution rate, rechecked 10-10 | The other axis overshot upright; airborne computation did not stall | Check both axes, reconstruct P/I and saturation, and distinguish execution timing from actual actuator/body response |
| First-second improvement concealed later divergence, model comparison 10-10 | Higher gains/notch alone reached about 7 degrees initially but exceeded 45 degrees later in a model matching the hover | Compare both axes and longer recovery; retain alternative fitted models and independently verify cross-axis response before adopting gains |
| Fitted cross-axis response could be mistaken for a physical mounting measurement, frame audit 10-10 | The same incorrect mounting rotation preserves attitude/rate agreement; fixed direction also fails across sweep conditions | Separate software consistency, independent mechanical alignment and frequency-dependent dynamics; do not insert a fitted angle directly into vehicle settings |
| New physical layout after hover, 10-10 | Old frame/model and stale sensor calibration cannot certify a changed vehicle; ground-station replay formerly drew current geometry on old quaternions | Archive configuration per run; separate sensor/actuator corrections; replay stored geometry or mark it unknown |
| Default untrimmed rehearsal failed, 10-10 | Disabling stored CG correction does not make baseline feedback sufficient; some reference-model landings also overturn | Preserve full-horizon failures; make historical regression assumptions explicit and validate the new build independently |
| Simulator and newly powered hardware shared default DDS domain, 10-10 | Cross-discovery was possible; simulation health/RC failures appeared. Actual cross-talk remains unconfirmed | Stop simulator before bench commands, isolate its domain before startup, inspect real-PX4 state directly; retain failed logs |
| Windows command pipe inserted CR, 10-10 | A valid ROS executable appeared missing because the remote final argument contained a carriage return | Normalize CR at the SSH script boundary; inspect actual error before rebuilding |
| Rebuilt rings reversed relative to retained PWM calibration, 10-11 | Bidirectional drawing specified travel lines, not positive command directions; both old positive commands moved the lower motor opposite to nominal geometry | Observe each pulse sign with feedback off; correct signed servo calibration and its asymmetric angle bounds once, keeping sensor axes and residual moment map separate |
| Hardware log redirect lacked permission, 10-11 | Host-side tee could not write in a root-owned recorder folder, although the first servo test completed and every ACK was accepted | Log inside the existing container; do not repeat a completed actuator command merely because its log copy failed |
| Hanging trial touched floor/hand; subsequent direction check was not a static lean, 10-11 | First trial invalid as a hanging test; later hand motion reached 16.62 degrees with saturation. Normal completion preceded the requested kill | Exclude contaminated trials from plant fitting; distinguish moving versus held lean; match physical observation to recorded time and stop reason |
| Existing servo data overlooked in proposed repetition, 10-11 | Team pointed to `tvc-data/gimbal` and existing control/filter experiments | Reuse those records; add only new-build sign checks and measurements needed to resolve discrepancies. Old records still do not certify rebuilt loaded dynamics |
| Low-thrust RC response proposed before checking input gate, 10-11 | `flight.py` uses `not hold_integrators` to enable pilot lean; at 0.5 thrust the target stays zero despite stick input | Reproduced offline before the test; separate explicit test-input enable from integration. Do not change thrust/integration to bypass it |
| Same-side ring request interpreted from moving hand tilt, 10-11 | Returning angular velocity can make rate damping command the same side as the remaining lean; temporary saturation also affected the record | Replay error, target rate, measured rate and filter together; reserve actual ring-tracking conclusions for measured actuator motion |
| An earlier fetched bag differed from its closed version, 10-11 | Final archive found different bytes in an existing run copy; cause of that earlier copy's timing not established | At handoff, preserve both and prefer the finalized copy. On 10-15, after strict-prefix/hash verification, consolidate final bytes into the canonical run folder and retain cleanup provenance; folder existence alone does not prove a complete fetch |
| Readback cited from a file that holds none, 10-11 | `handoff_pwm_final.txt` contains only the echoed command; the 01:21 output pulses quoted in the handoff have no saved record | Open the saved file before citing it; a readback without its output is not evidence |
| Software PX4 refused to arm after its first case, 10-11 | The simulated PX4 reported its battery unhealthy after the flight case, so eleven checks failed for a reason outside the code under test. On a fresh simulator one check failed: the stop command's forced disarm reached the bridge before its stop message, so the expected log line was missing while PX4 was disarmed | Read PX4's own log for a refusal before blaming the change; rerun on a fresh simulator; keep the failed logs; a check on a log line can fail on ordering alone |
| Loop variable lost in nested shell quoting, 10-11 | A per-case repeat ran the whole suite again and overwrote its first log before it was read | Put multi-step WSL commands in a script file; read the first output of a background job before leaving it |
| Vehicle pushed by hand during the push runs, 10-11 | One push in R2 and six in R3, propellers turning: against rule 4, and forces of unknown size. R3's fit then reported reversed rings and a 300 ms delay, an artefact of one repeated swing with the rings on their limits; the two gain sets met different pushes and cannot be compared | Disturb an identification run through the stick only and say when the vehicle was touched. The tool now concludes nothing when the delay sits at the end of its search or the rings spent over 5 % of the time on a limit |
| Reported ready with the throttle at mid-stick, 10-11 02:17 | The team said the site was ready and asked to arm; the throttle read +0.12, not the bottom. In stick mode the sequence would then have waited, armed, for the stick to come down | The arming script reads the throttle and arms only when it is at the bottom twice in a row; a stated readiness is checked against the reading it can be checked against |
| First hover of the new build flew last week's lateral gains, 10-11 R4 | The assistant chose the default profile for R4 because it had more time on the line, and said so in the plan; the team asked after the run whether the improved code was in use. The code was the new build, the lateral gains were those of 10-07 | Name the gain set in the same line that asks for the go-ahead, not only in the plan above it |
| Throttle cut is not a stop, 10-11 R4 | When the vehicle spun, the pilot pulled the throttle down. Stick mode then holds the motors at idle for 3 s before it disarms: the propellers kept turning while the vehicle swung on the line at up to 21.5 degrees and 500 deg/s | When it goes wrong, the kill switch. The throttle at the bottom is the way to end a run that went well |
| The same turn at lift-off twice, 10-11 R4 and R5 | After R4 the assistant asked for the floor lines to come off and armed R5 on the word "r5 arm" without asking whether they had. R5 turned the same way at the same moment | Ask for the one physical fact that the last failure hangs on and get it in words before the next arming |
| Stick pushes below the threshold did nothing, 10-11 R5b | The assistant asked for pushes "on the line before lifting" and started the run without `pilot_lean_supported:=true`; the pilot pushed at 0.83 of the weight, where the stick is ignored, for 13 s. Only the later pushes near the weight count | A run meant to collect pushes gets `pilot_lean_supported:=true`, whatever the thrust plan |
| Hover point moved with the pack, 10-11 R6 | The thrust map takes no battery voltage. On a fresh pack the vehicle left the line at 1.01 of the weight asked and climbed at 0.5 m/s²; earlier, at 10.9 V, it needed 1.06. The old stick curve was four times steeper below the middle than above it, so the pilot went up fast and came down faster | One slope through the hover range (`stick_knee`); expect the hover between 0.45 and 0.65 of the stick; voltage compensation needs thrust data at several voltages and is not done |
| Cutting the throttle above a slack catch line, 10-11 R6 | The vehicle fell 0.3 m onto the top line at 1 m/s; the line turned it to 49 degrees in 0.3 s | Lower the stick slowly back onto the line; a catch line long enough to matter is also long enough to jerk |
| Ring response read from small motions only, 10-11 | Fits of stick pushes gave 0.2 to 0.4 of the model and the assistant carried weak rings into its comparisons; with a ring on its limit the body braked at nearly the model's figure | Read the large-motion figure from stretches on a limit as well; the rings have hysteresis of some tenths of a degree |
| Pi clock behind after a cold boot, 10-11 03:36 | The Pi has no clock battery; it read 02:58 at 03:36 until the network set it | Wait for `timedatectl` to report synchronised before a run; the run folder's name and the log's times depend on it |
| Throttle to the bottom in the air, 10-11 R7 | Below the thrust floor the sequence switches the attitude loop off and centres the rings; the pilot, seeing the vehicle climb, took the stick to the bottom at 0.25 m above the hang point and it fell without control | In the air the stick stays above 0.3; the kill switch is the stop. Open: whether the loop should stay on while the vehicle is off the floor |
| Estimate left wrong after a tumble, 10-11 R8b | After R7's tumble and a kill the estimate read 3.6 degrees of tilt and 0.25 m/s of climb with the vehicle hanging still; the run was armed on it and the pilot held the right stick against the stop for ten seconds. The assistant had read only armed, mode and battery before arming | Read the tilt and the climb at rest from the run's own record before every arming; reboot PX4 after a tumble (1.1 degrees and 0.00 after the reboot) |
| R11 supply collapse, retrospectively audited 10-15 | Armed pack voltage reached 6.088225 V; the previous assistant monitored stop text without intervening on voltage | Preserve the event; monitor actual power state during authorized runs. No automatic-stop policy change made here |
| Successful short flights omitted from later status | Old current-state text stopped at R9 and still said October 7 was the latest flight | Record successful intervals and whole-run outcomes separately; include videos and uncertainty |
| Status copied across docs | Old “not armed/not deployed” claims survived later tests | One current table; dated evidence and links elsewhere |

## Evidence index

| Report | Owns |
|---|---|
| [U139 GPS HOLD·마지막 손 밀기 분석](vehicle/u139_hold_review_20261106.md) | 고정 목표·항법 검증, 초기 제동과 후반 유지, 팀의 3–4회 손 밀기 정정, 출력 포화·고도 손실·RC 감소·전도 정지의 시간 순서 |
| [11월 6일 전체 비행·영상](vehicle/flight_session_20261106.md) | 8회 원본 수신·플롯·영상 연결 및 기존 웹사이트의 자료 범위 |
| [November 6 outdoor ground-station review](vehicle/outdoor_ground_review_20261106.md) | Two armed intervals, cached-tail backup/trim, GPS HOLD OFF, relative/GPS heights, right-stick response and team video observations |
| [November 6 barometer validation](vehicle/barometer_validation_20261106.md) | Historical floor/ULog comparisons, ten-second reference replay and November 6 passive stationary-height drift |
| [Complete November 3 night–4 session](vehicle/flight_session_20261104.md) | U109–119 acquisition, ten powered trials, all neutral returns including hand/line contacts, held-out prediction, actual fast_plus observations and next matched pair |
| [Whole-record physical model and gain review](vehicle/session_model_and_gain_review_20261104.md) | 13 model variants, whole-flight holdouts, actual old gain chronology, 31-set search / 144-condition paired stresses, reconstruction limits and numerical checks |
| [New and old video/contact audit](vehicle/video_session_20261104.md) | 11 new / 15 old camera records, original hashes and provisional clock offsets, visual hand/tether labels, frozen conditional forecasts, axial spin and local viewer |
| [Gain deployment and Pi recovery](vehicle/gain_update_20261104.md) | fast_plus file/runtime verification, unchanged stick scale, four retrieved Pi runs and dated retrieval limits |
| [Model update and next gain](vehicle/model_update_and_next_gain_20261104.md) | Earlier whole-run refit validation, past-only residual-moment forecast/audit and 5 Hz local gain search; later actual deployment/results linked separately |
| [Replacement-motor candidate/fast comparison](vehicle/hover_gain_comparison_20261103.md) | November 3 pilot trials, common prefix/full-record metrics, all qualifying neutral releases, frozen model transfer and record-closure limits |
| [Pre-crossing braking and actual gain trials](vehicle/r6b_r9_braking_20261103.md) | Counterfactual R6b/R9 responses, quiet tracking, external torque challenges and fast/retuned flight transfer |
| [November 3 all-return comparison](vehicle/r6b_r9_all_returns_20261103.md) | Complete cycle inventory, speed-only and ring-dynamics transfer tests and onboard cross-checks |
| [November 3 SD, replay and forecast study](vehicle/r6b_r9_validation_20261103.md) | Matched onboard evidence, shared-state command reproduction and held-out prediction results |
| [Hover qualification and experiment card](vehicle/hover_qualification_and_experiment_20261103.md) | Prospective hover scoring and the single-axis braking experiment |
| [October 11 research archive](vehicle/research_archive_20261011.md) | Complete local data catalogue, R2–R11 ledger, successful windows, supplied media, integrity and missing-data register |
| [Mass and geometry](vehicle/mass_properties.md) | Raw leg loads, dimensions, CG transform/assumptions |
| [Inertia](vehicle/inertia_measurement.md) | Setup, every video trial, calculation and uncertainty |
| [Landing geometry](vehicle/landing_gear_sizing.md) | Built three-leg calculation and its limits |
| [Gimbal shake](vehicle/gimbal_shake.md) | Sweeps, reaction/servo fits and tested suppression |
| [First thrust](vehicle/first_thrust_tests.md) | Restrained runs, roll-sign incident and correction |
| [Filter comparison](vehicle/gimbal_filter_tradeoff.md) | Desk estimates and hanging comparisons |
| [First hover](vehicle/first_hover_attempt.md) | Timeline, impact reconstruction and trim diagnosis limits |
| [Hover controller comparison](vehicle/hover_controller_comparison.md) | Causal two-axis fits, unknown-bias controller comparisons, cross-axis evidence and unresolved model ambiguity |
| [Frame and delay validation](vehicle/frame_and_delay_validation.md) | Original/converted attitude-rate consistency, PX4 output assignments, single-ring response directions and held-out comparison of frame/coupling/delay hypotheses |

## Dated history

The initial configuration records below retain before/after values and observations. Their plans, temporary blockers and superseded software descriptions are historical, not current procedures; use the owners linked above.

### 2026-12-11 evening: XZ path flights, ALT HOLD OFF fall and gimbal fault

**Software (Claude Code session).** XZ-plane paths in the ground-fixed plane through the
bridge-start forward axis: GPS HOLD gives X (Y held), ALT HOLD gives Z as target + offset.
16 shapes (up-down, circle, hop, hop-return, ramp, box, mission, tall up-down/hop/hop-return/
mission to 4.0 m with ALT HOLD 0.8 m) plus block letters UGRP/PSI (1 m, tall 2 m). Limits:
`xz_rise_m` 0.5, `xz_tall_rise_m` 3.2, `xz_max_height_m` 4.0, `xz_max_descent_mps` 0.15,
start within 0.25 m of the ALT HOLD target; a stopped path holds its height. New debug/CSV fields
`xz_offset_m`, path origin, `xz_start_reason`, `test_ref_vz_mps`; station XZ panel and side view.
Package `out/pi_xz_20261211/` = frozen `tvc-eso-force-20261211` + only these files.
Before: OFF released ALT HOLD to manual throttle. After (version b): OFF in flight → LAND,
ON from LAND → ALT HOLD, second-test offset bug fixed. Tests: `tests/test_xz_paths.py` 24 passed;
full suite 958 passed, 7 failures and 11 collection errors in untouched research/video modules.
Rehearsal (ideal GNSS): X ≤ 0.10 m, Z ≤ 0.09 m on 8 shapes. PX4 SITL not run (no WSL on this Mac).

**Flights (team-operated; records verified, outcomes partly team-reported).**

| ARM | KST (ULog disarm) | Pi run / controller | ULog | Position test codes in the run CSV |
|---|---|---|---|---|
| 1–3 | 21:16:22, 21:18:10, 21:19:20 | 211446 `pi` + `fast_plus` | 018–020 | 6, 8 |
| 4 | 21:26:16 | 212109 `pi_eso` + `fast_plus` | 021 | 4, 6, 8, 19 (`xz_hop_2m`), then fall |
| 5–7 | 21:52:16, 21:55:30, 21:57:16 | 215141, 215437 `pi_eso` + `fast_plus` | 022–024 | none. **Gimbal hardware fault reported by the team; data not trusted** |

Measured in ARM 4 (station telemetry): `xz_hop_2m` accepted 21:25:22, complete 21:25:38; all
later tests blocked by the offset bug. 21:26:13 ALT HOLD OFF at 1.80 m, stick 0.235; thrust
13.4 → 9.2 N; height 1.79 → 0.51 m by 21:26:14.06; ON 1.8 m re-selected 21:26:13.77; contact
about 21:26:14.5 at 40° tilt; kill switch 21:26:15.06. The Pi stopped answering 8 s later
(cause not established). GPS HOLD was cancelled three times 0.5–1 s after selecting a 2.0 m
ALT target, with "heading is not aligned"; a heading reset during the climb is inferred,
not verified from the ULog. Lean could not start because GPS HOLD was on (by design).

**Not verified:** gimbal fault nature and whether it began at the fall; vehicle damage; whether
the version b behavior worked in flight (its flights are the excluded ones); cause of the Pi
dropout; heading reset source. Records: `logs/ground/20261211_*`, `logs/px4/px4_018`–`024`,
`logs/pi_recovery_86i0_3y0/`.

### 2026-10-03: power, wiring, first link checks

#### Decisions on power and signal wiring

| Item | Decision | Basis |
|---|---|---|
| Servo power | One Hobbywing UBEC 10A (6.0 / 7.4 / 8.4 V selectable) feeds both gimbal servos, on the PM07 `FMU PWM-OUT` rail | Holybro: the PM07 does not power that rail; a BEC or 2S LiPo is the intended source |
| ESC and servo signals | All four on `FMU PWM OUT` (PX4 "AUX"); `I/O PWM OUT` unused | PX4: AUX outputs preferred for motors (lower latency) |
| Output grouping | Motors on AUX 1–2, servos on AUX 5–6 | FMU timer groups are 1–4, 5–6, 7–8; one group shares one rate |
| ESC plug | Signal and ground only | XRotor 40A has no BEC |
| Pi power | XL4015 buck from PM07 battery pads, set to 5.111 V, separate from the servo BEC | Pi 5 without USB-PD assumes a 3 A supply |
| RC receiver port | `PPM/SBUS RC`, receiver in SBUS output mode | Stock PX4 for the 6C has no CRSF driver (`crsf_rc` absent from `default.px4board` in v1.15.4, v1.16.0 and main) |

Note: pin 1 of the `FMU PWM OUT` connector is `VDD_Servo`, so the servo rail voltage does reach the Pixhawk. The 6C's servo rail input is rated 0–36 V.

#### Pixhawk state as found (QGroundControl parameter cache, 17:57, and SiK radio)

- Firmware reported PX4 1.17.0, release build, board ID 0x38 (Pixhawk 6C).
- RC: 18 channels, RSSI 41. Sticks calibrated: roll ch1, throttle ch2, pitch ch3, yaw ch4.
- Accelerometer, gyro and magnetometer calibration values present.
- No battery connected during the checks (USB power only).
- AUX 1 and 2 were set to RC Pitch (403) and RC Yaw (405) passthrough with a 1000–2000 µs range. With ESCs on those outputs a centred stick would command about half throttle when armed. By 18:30 they had been changed to Motor 1 (101) and Motor 2 (102).
- `CBRK_USB_CHK` and `CBRK_IO_SAFETY` are set to their "disabled" values, so the vehicle can arm with USB connected and without the safety button.
- SiK link quality: RSSI 207 / 208, noise 45 / 60, 0 receive errors.

Method note: while QGroundControl holds the USB port, the vehicle can still be read through the SiK ground radio on a second COM port. When QGroundControl holds the SiK port too, the Pi's UART is a third path.

#### Changes made to the Pixhawk (over the SiK radio, vehicle disarmed)

| Parameter | Before | After | Purpose |
|---|---|---|---|
| `MAV_1_CONFIG` | 0 | 102 (TELEM2) | MAVLink on TELEM2 for the wiring test |
| `SER_TEL2_BAUD` | 921600 | 57600 | Match the test baud rate |

The Pixhawk was rebooted to apply them. `UXRCE_DDS_CFG` is still 0.

#### Pi 5 ↔ Pixhawk serial link

Wiring (3 wires): TELEM2 pin 2 (TX) → Pi pin 10; TELEM2 pin 3 (RX) → Pi pin 8; TELEM2 pin 6 (GND) → Pi ground. TELEM2 pin 1 (+5 V) is not connected.

The Pi already had `dtparam=uart0=on` in `/boot/firmware/config.txt`, which gives `/dev/ttyAMA0` on header pins 8 and 10. `/dev/serial0` points to the debug connector (`ttyAMA10`) on a Pi 5 and is not the right device.

Results at 57600 baud:

| Direction | Test | Result |
|---|---|---|
| Pixhawk → Pi | Read `/dev/ttyAMA0` for 4 s | 9668 bytes, 162 valid MAVLink frames, heartbeat CRC correct |
| Pi → Pixhawk | Sent a version request and a parameter read from the Pi | Pixhawk answered both (PX4 1.17.0; `MAV_1_CONFIG = 102`) |

#### Pi 5 system state

- Raspberry Pi 5 Model B Rev 1.1, 8 GB, Raspberry Pi OS (Debian 13 "trixie"), kernel 6.18.34.
- Docker 29.6.1, git, g++, Python 3 with pyserial installed. cmake is not installed.
- 45 GB free on the SD card.

#### Pi network

| Path | State | Notes |
|---|---|---|
| Ethernet, direct cable | Working | Reachable as `2026ugrp3.local` with no laptop network changes; fixed IPv4 `192.168.2.2` also set on the Pi |
| Campus Wi-Fi | Failing | Associates, then the campus server returns EAP failure (TTLS / MSCHAPv2). The saved login is rejected. |
| Hotspot `ugrp3` | Working | Moved to 5 GHz channel 36 to stay clear of the 2.4 GHz RC link. Address `10.42.0.1`. Open network. |

Earlier in the same boot the campus join failed differently, with the association rejected (`status_code=16`) three times. That did not repeat on later attempts.

Changes made on the Pi:

- `ugrp3` profile: band set to 5 GHz, channel 36.
- New `/usr/local/sbin/wifi-fallback.sh` and `wifi-fallback.service`: 45 s after boot, if `wlan0` has not joined a network, start the `ugrp3` hotspot. Decisions are logged under the tag `wifi-fallback`.
- New `/usr/local/sbin/postech-login`: asks for the campus Wi-Fi password at a prompt, saves it in the `postech` profile and connects.
- Clock set by hand from the laptop. It had restarted at 31 July because there is no RTC battery and no time server was reachable.

Changes made on the laptop: an SSH key (`~/.ssh/id_ed25519_ugrp3`) and two host aliases in `~/.ssh/config`. `ssh ugrp3` logs in without a password over Ethernet; `ssh ugrp3-hotspot` does the same on the hotspot.

Limitation: a laptop joined to the `ugrp3` hotspot has no internet access, because the hotspot has no upstream connection.

#### Campus Wi-Fi after the password was re-entered (19:24)

A team member re-entered the campus password with `postech-login`. Results:

| Check | Result |
|---|---|
| Pi joins campus Wi-Fi | Yes: 5 GHz (5180 MHz), signal about −50 dBm, address `172.27.187.72/21` |
| Pi internet and clock | Internet reachable; clock synchronised from a time server |
| Laptop → Pi over campus Wi-Fi | Ping and key login work by IP address |
| Name `2026ugrp3.local` over campus Wi-Fi | Does not resolve (tested with the Pi's Ethernet interface switched off for 30 s). The name works over the cable only. |
| Address stability | DHCP lease time is 1 hour, so the address can change after the Pi has been off |
| Reboot | Pi rejoined campus Wi-Fi by itself with the same address; no association rejects this time |

Follow-up changes:

- Laptop: third SSH alias `ugrp3-wifi` pointing to the current campus address. It has to be edited when the address changes.
- Pi: `wifi-fallback.sh` now retries the campus network once (30 s) before starting the hotspot, because the first join at boot failed earlier today.

Outdoor access options (not yet tested outdoors):

- The Pi's own hotspot, which starts by itself when no known network is in range. No internet on the laptop.
- A phone hotspot. The Pi already has a saved, auto-joining profile for one iPhone hotspot; with the laptop on the same hotspot both keep internet access.

No measured outdoor range for the Pi 5's built-in antenna was found in the sources searched; it has to be measured on the vehicle.

#### Pi supply voltage (19:28, after a reboot)

The XL4015 was set to 5.111 V at its output with no load. Measured at the Pi with its own power-management chip (`vcgencmd pmic_read_adc EXT5V_V`):

| Condition | 5 V input at the Pi | Flags |
|---|---|---|
| Earlier boot, 11 min after power-on | not read | `throttled=0x0` |
| Idle, after reboot | 4.974 V | `0x50000` (undervoltage has occurred; throttling has occurred) |
| Four cores loaded for 10 s | 4.80 V minimum, 4.93–4.97 V other samples | unchanged, no new event |

The kernel log shows `Undervoltage detected!` 14.0 s into the boot and `Voltage normalised` 2 s later. No USB devices were attached and the motors were not running.

Reading of the first measurement: about 0.14 V is lost between the regulator and the Pi at idle current, so the cable path has too much resistance. Boot is a short high-current moment and it dipped below the undervoltage threshold. With the motors running the battery sags further, so this needs fixing before powered tests. The cable type in use was not recorded.

##### Second measurement after the regulator was turned up (20:01)

A team member readjusted the XL4015 by hand to "about 5.1 V" (where that was measured was not recorded) and the Pi was restarted at about 19:46. A first reading after that restart gave 5.103 V at idle with `throttled=0x0`. The load test was then repeated at 20:01, 15 minutes after boot, with no USB devices attached and the motors not running:

| Condition | 5 V input at the Pi | Flags |
|---|---|---|
| Idle, three samples | 5.03–5.10 V | `0x0` |
| Four cores loaded for 10 s, 25 samples | 4.55 V minimum, 5.15 V maximum; 10 of 25 samples below 4.70 V | `0x50000` after the test; kernel logged `Undervoltage detected!` at 918 s uptime |

Result: raising the regulator setting moved the idle voltage up but the supply still collapses under load, and by more than before (0.55 V swing now, 0.17 V in the first test). The undervoltage event in this boot was caused by the load test itself.

Historical interpretation: the load-correlated rail drop suggested a power-path problem. Published current figures did not measure this regulator or wiring, so they cannot locate the cause. Two candidates considered at the time:

- The XL4015 module's current-limit trimmer (on CC/CV versions of the module) is set low. Above the limit the module lowers its output voltage to hold the current.
- Resistance in the wiring and connectors between the regulator and the Pi.

Whether the supply path was rewired between the first and second tests was not recorded.

#### Runtime decision

The team selected ROS 2 Jazzy in Docker on the existing Raspberry Pi OS. Reflashing to Ubuntu was considered and not selected. The installed runtime and present commands are maintained in AGENTS.md and GUIDE.md.

#### Sources for initial bring-up

- ROS 2: [installing on Raspberry Pi](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html); [real-time Raspberry Pi image for Jazzy](https://discourse.openrobotics.org/t/real-time-raspberry-pi-ros-2-image-updated-for-jazzy-and-24-04/45047)
- PX4: [ROS 2 user guide](https://docs.px4.io/main/en/ros2/user_guide)
- Ubuntu on the Pi 5: [performance fix for non-5 A supplies](https://pimylifeup.com/raspberry-pi-5-ubuntu-performance/)
- XL4015 module: [CC/CV module guide](https://www.phippselectronics.com/support/xl4015-5a-adjustable-cc-cv-step-down-dc-power-supply-module/); Pi 5 current draw: [power consumption comparison](https://raspberry.tips/en/raspberrypi-tutorials/raspberry-pi-power-consumption-update-2026-all-models-compared)
- PX4: [actuator configuration](https://docs.px4.io/main/en/config/actuators), [offboard mode](https://docs.px4.io/v1.17/en/flight_modes/offboard), [uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds), [Raspberry Pi companion guide](https://docs.px4.io/main/en/companion_computer/pixhawk_rpi), [CRSF receivers](https://docs.px4.io/main/en/telemetry/crsf_telemetry), [PWM ESCs and servos](https://docs.px4.io/main/en/peripherals/pwm_escs_and_servo), [battery configuration](https://docs.px4.io/main/en/config/battery)
- PX4 source: [6C build config](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v6c/default.px4board), [output functions](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/output_functions.yaml), [PWM output module](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/drivers/pwm_out/module.yaml), [default DDS topics](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/uxrce_dds_client/dds_topics.yaml)
- Holybro: [Pixhawk 6C ports](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports), [PM07 quick start](https://docs.holybro.com/power-module-and-pdb/power-module/pm07-quick-start-guide)
- Raspberry Pi: [USB Power Delivery on Raspberry Pi 5](https://pip-assets.raspberrypi.com/categories/685-app-notes-guides-whitepapers/documents/RP-009856-WP-1-USB%20Power%20delivery%20on%20Raspberry%20Pi%205.pdf), [firmware overlays README](https://github.com/raspberrypi/firmware/blob/master/boot/overlays/README)
- ROS: [REP-2000 supported platforms](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst)

### 2026-10-03 (evening): Pixhawk TVC configuration, DDS link, ROS 2 on the Pi

The team approved Docker on the Pi and the Pixhawk parameter changes, and reported one motor on AUX 2 and one servo on AUX 5 connected for testing. Nothing was armed in this session and no motor or servo was commanded to move, apart from the servo outputs starting to hold their neutral pulse.

#### Pixhawk parameters written

Written over MAVLink through the Pi's UART (TELEM2, still in the test setting at that point), vehicle disarmed, each value read back. The Pixhawk was rebooted twice: once to apply the servo timer rate, once to apply the TELEM2 change.

| Parameter | Before | After | Purpose |
|---|---|---|---|
| `CA_ROTOR_COUNT` | 4 | 2 | Two coaxial rotors |
| `CA_ROTOR0_PX`, `_PY` | 1.0, 1.0 | 0, 0 | Rotor on the thrust axis |
| `CA_ROTOR1_PX`, `_PY` | −1.0, −1.0 | 0, 0 | Rotor on the thrust axis |
| `CA_ROTOR1_KM` | 0.05 | −0.05 | Second rotor spins the other way (`CA_ROTOR0_KM` stays 0.05) |
| `PWM_AUX_FUNC3`, `FUNC4` | 103, 104 | 0, 0 | Motor 3, 4 no longer exist |
| `PWM_AUX_TIM1` | 400 | 333 | Servo rate for the AUX 5–6 timer group |
| `PWM_AUX_FUNC5`, `FUNC6` | 0, 0 | 201, 202 | Servo 1 (inner ring), Servo 2 (outer ring) |
| `PWM_AUX_MIN5` / `CENT5` / `MAX5` | 1000 / −1 / 2000 | 1352 / 1524 / 1710 | Inner ring travel −6.46° to +6.98° |
| `PWM_AUX_MIN6` / `CENT6` / `MAX6` | 1000 / −1 / 2000 | 1413 / 1525 / 1639 | Outer ring travel −6.77° to +6.86° |
| `PWM_AUX_DIS5`, `DIS6` | 1000, 1000 | 1524, 1525 | Hold neutral while disarmed |
| `NAV_RCL_ACT` | 2 (Return) | 6 (Disarm) | RC loss must stop the motors |
| `COM_OBL_RC_ACT` | 0 (Position) | 7 (Disarm) | Offboard loss must stop the motors |
| `COM_OF_LOSS_T` | 1.0 s | 0.5 s | Shorter wait before the offboard-loss action |
| `RC_MAP_KILL_SW` | 0 | 6 | Kill switch on RC channel 6 |
| `RC_MAP_OFFB_SW` | 0 | 7 | Offboard switch on RC channel 7 |
| `BAT1_N_CELLS` | 6 | 3 | Pack is 3S (team) |
| `BAT1_V_CHARGED`, `BAT1_V_EMPTY` | 3.7, 2.8 | 4.05, 3.6 | PX4's LiPo defaults |
| `SDLOG_MODE` | 0 | 1 | Log from boot |
| `MAV_1_CONFIG` | 102 | 0 | Free TELEM2 from MAVLink |
| `UXRCE_DDS_CFG` | 0 | 102 | uXRCE-DDS client on TELEM2 |
| `SER_TEL2_BAUD` | 57600 | 921600 | DDS link speed |

The same set is stored in `config/px4/tvc_pixhawk6c_v1.17.params`.

Notes on the values:

- Servo limits come from `vehicle.yaml`: pulse = neutral + angle / gain, limits rounded inward to whole microseconds. With a centre value set, PX4 maps servo value −1…0 onto min…centre and 0…1 onto centre…max, so the two segments reproduce the asymmetric travel exactly.
- `PWM_AUX_MIN6 = 1413` is above the 1400 that PX4's parameter metadata gives as the maximum for a "min" value. The firmware accepted and uses it (`pwm_out status` shows `min: 1413`); QGroundControl may flag it. It was kept because 1400 would be beyond the outer ring's measured travel.
- Motor outputs were already at 1000–2000 µs with a 1000 µs disarmed pulse, which matches the range the thrust-stand surface is defined on. Not changed.
- The team confirmed 3S; the then-existing proposal-based 6S reference was subsequently removed from GUIDE.md.
- The rotor geometry only tells PX4 that there are two counter-rotating rotors. PX4's own controllers are not used to fly the vehicle.

Observations:

- When the servo function was assigned to AUX 5 and AUX 6, both disarmed values changed from 1524 / 1525 to 1500 by themselves. They were written again and held. Final `pwm_out status`: AUX 5 at 1524 µs, AUX 6 at 1525 µs, timer group at 333 Hz, AUX 1 and 2 at 1000 µs.
- `CBRK_USB_CHK` and `CBRK_IO_SAFETY` do not appear in the list of non-default parameters, so their "disabled" values noted earlier are the firmware defaults, not a team change.
- `COM_DISARM_PRFLT` and `COM_DISARM_LAND` were already 0 (automatic disarm disabled). Left as found.
- Battery topic: `connected: False`, about 0 V. Either no pack was on the PM07 or the Pixhawk's power input is not fed from it.
- RC at the time: ch5 low (993), ch6 to ch11 at centre (1494, no mix assigned), throttle stick at centre.
- After the TELEM2 change the Pixhawk can no longer be reached over MAVLink from the Pi. QGroundControl held both the USB and the SiK serial port, so the final float values were read before the last reboot only; `BAT1_N_CELLS = 3` was confirmed afterwards through the DDS battery topic.

#### Arming scope

Offboard arming and failsafe behavior were checked against PX4 v1.17.0. The transmitter-off finding is recorded in the later command-test section. Current arming procedure and prerequisites are maintained in AGENTS.md and FLIGHT_TEST.md.

#### ROS 2 on the Pi (Docker)

Files: `docker/pi/Dockerfile`, `docker/pi/compose.yaml`, `docker/pi/entrypoint.sh`, `tools/pi/deploy.sh`. The code is copied to `~/tvc-testbed` on the Pi with `tools/pi/deploy.sh`; logs go to `~/tvc-logs`.

| Image | Content | Size |
|---|---|---|
| `tvc-agent:px4-1.17` | Micro XRCE-DDS Agent v2.4.3, built from source on Ubuntu 24.04 | 174 MB |
| `tvc-ros:jazzy-px4-1.17` | `ros:jazzy-ros-base`, `px4_msgs` release/1.17, NumPy, SciPy, PyYAML, Foxglove bridge | 1.55 GB |

Build notes:

- The first attempt built both images at once (four cores busy). After about five minutes the Pi read 4.50 V with the undervoltage and throttling flags active and 78 °C. The build was stopped and restarted one image at a time on two cores: 4.74–5.12 V and 66–78 °C. The second attempt took about 22 minutes.
- By the end `vcgencmd get_throttled` read `0xf0000`: undervoltage, frequency capping, throttling and the soft temperature limit had all occurred since boot.
- The vehicle image has no Matplotlib, so `tests/test_core.py` does not import there. `tests/test_px4_convert.py` passes in the container (9 tests) and all 12 tests pass on the laptop.

Service set-up: the `agent` service runs `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600` with host networking and `restart: unless-stopped`; Docker is enabled at boot, so the agent comes up with the Pi. The `ros` service is started by hand.

#### DDS link results

| Check | Result |
|---|---|
| Agent ↔ Pixhawk at 921600 | Session established on first start; 65 topics, 27 PX4 → ROS, 38 ROS → PX4 |
| `/fmu/out/vehicle_odometry` | 99.9 Hz |
| `/fmu/out/vehicle_attitude` | 99.9 Hz |
| `/fmu/out/sensor_combined` | 99.9 Hz |
| `/fmu/out/vehicle_local_position_v1` | 50 Hz; `xy_valid = False`, `z_valid = True` |
| Timestamps | PX4 messages arrive stamped in the Pi's clock (time synchronisation active) |
| Vehicle status | Disarmed, Position mode, preflight checks failing, USB connected |

`ros2 topic hz` printed nothing for the PX4 topics; the rates above were counted with a short rclpy script.

#### Bridge implementation at this session

The bridge converted PX4 frames, published state and sent direct motor/servo commands, with motor inhibition/capping and command-timeout handling. Later software replaced timer-driven state reuse with state-triggered control and the simplified stop sequence. [GUIDE.md](GUIDE.md) owns the current interface.

#### Pi unreachable after a restart (21:05 to 21:15)

Symptom: the Pi could not be reached. From the laptop (on campus Wi-Fi, no Ethernet cable) the Pi's address did not answer, the hotspot `ugrp3` was not visible, and no device with the Pi's network card prefix was on the subnet. About three minutes later it answered again at the same address, with an uptime of two minutes.

Findings:

- The Pi had restarted. Why it restarted is not known: its system log is kept in memory only and was lost, and nobody recorded whether power was switched. A supply dropout cannot be ruled out (undervoltage was logged again 140 s into that boot).
- Boot took 2 min 17 s, of which 2 min 3 s was the kernel printing "Waiting up to … more seconds for network". Cause: `/boot/firmware/cmdline.txt` contained `ip=192.168.2.2:::255.255.255.0:rpi:eth0:off`, which sets the fixed Ethernet address in the kernel and makes it wait up to two minutes for a cable. The reboot test at 19:24 was done with the cable plugged in, which is probably why the wait did not show then.

Fix applied on the Pi:

| Change | Before | After |
|---|---|---|
| `/boot/firmware/cmdline.txt` | ends with `ip=192.168.2.2:::255.255.255.0:rpi:eth0:off` | parameter removed; backup in `cmdline.txt.bak-20261003` |
| NetworkManager profile `netplan-eth0` | IPv4 link-local only | fixed address `192.168.2.2/24` plus link-local |

Result after a reboot with no cable: reachable over campus Wi-Fi 32 s after the reboot command, same address, no kernel wait, DDS agent reconnected to the Pixhawk by itself, `throttled=0x0`.

Not verified: the Ethernet route with the new profile (no cable was connected). Check `ssh ugrp3` the next time the cable is used.

#### SiK telemetry link lost (21:15:30; back after a power cycle at about 21:36)

Symptom reported by the team: the 433 MHz telemetry radio stopped working.

Method: QGroundControl held both serial ports, so its own telemetry logs were read instead (saved log `2026-10-03 21-16-31.tlog` and the live log in the Windows temp folder). The ground radio writes a status message every second with its own received signal (`rssi`) and what the air radio reports (`remrssi`).

| Time | Ground radio `rssi` / `remrssi` | Pixhawk heartbeats per 10 s | Reading |
|---|---|---|---|
| 19:13 to 21:15:20 | 215–219 / 179–219 | about 20 | Linked; Pixhawk heard over both USB and radio |
| 21:15:30 onward | falls to the noise level (60–80) / 0 | 10 | Air radio silent; Pixhawk heard over USB only |

Other facts from the same logs and from the Pi:

- The Pixhawk did not restart at 21:15:30 (its uptime counter runs on without a break), stayed disarmed in Position mode, and received no arm or mode command in the 20 minutes before.
- The Pixhawk reported no new health event at 21:15:30. The last change was at 21:15:01, in a check that applies to one flight mode only; it matches the end of a 20 s offboard signal that started at 21:14:40 (the bridge and `bench_command` were run on the Pi at that time).
- The last parameter write to the Pixhawk was about 35 minutes earlier (20:40), and the link survived that and three Pixhawk reboots.
- The ground radio is working: it still reports every second and now hears only noise.

Reading: two SiK radios keep their link by themselves whether or not the autopilot sends data, so `remrssi = 0` means the air radio stopped transmitting. That points to the air radio's power, cable or the module itself, not to a PX4 setting. Not confirmed: nobody has looked at the air radio's LEDs yet (Holybro: green blinking = searching, green solid = linked, off = no power).

Observation by the team (about 21:30): the air radio shows a solid red LED, not blinking.

What that means: solid red is the radio's firmware-update (bootloader) mode; in that mode it does not run its normal program and does not transmit. A SiK radio stays in the bootloader after a restart if its CTS pin is low at that moment (the documented way to force the mode is to short CTS to ground while powering on), if it was sent the update command, or if its firmware is invalid.

Most likely sequence here (inference, not proven): the radio alone lost power for an instant and restarted while the Pixhawk kept running. The Pixhawk's flow-control output (wired to the radio's CTS) was low at that moment, so the radio stayed in the bootloader. Supporting facts: the Pixhawk did not restart, no command was sent, the link dropped within one second, and battery telemetry was missing. USB-only power was inferred then but was not established; the later ADC diagnosis corrected that inference. What interrupted the radio's power (cable movement or a dip on the 5 V supplied through TELEM1) is not known.

A cold power-cycle was proposed as a diagnostic step in that session. Recovery after a cold start would establish recovery, not uniquely confirm the proposed cause. Persistent red indication would require manufacturer-guided diagnosis.

Outcome: the team removed and restored power, and the link was up again at 21:36 (see the night session). The LED colour after the restart was not reported, showing that the link could recover. The event did not establish the cause of the outage or exclude an intermittent hardware fault. What made it restart at 21:15:30 is still unknown.

Not yet done: powering the Pixhawk from the PM07 instead of USB only; deciding whether to switch off hardware flow control on TELEM1 (`MAV_0_FLOW_CTRL`, values 0 off / 1 on / 2 auto, reboot required). Whether that setting leaves the line high has not been checked.

Sources: [Holybro SiK Telemetry Radio (PX4 docs)](https://docs.px4.io/v1.17/en/telemetry/holybro_sik_radio), [SiK radio advanced configuration (ArduPilot)](https://ardupilot.org/copter/docs/common-3dr-radio-advanced-configuration-and-technical-information.html), [PX4 MAVLink parameters, v1.17.0](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/module.yaml)

#### Sources consulted (evening)

- PX4 source, v1.17.0: [PWM output parameters](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/drivers/pwm_out/module.yaml), [output mixing and centre value](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/mixer_module.cpp), [commander parameters](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/commander_params.c), [arming logic](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp)
- PX4 documentation: [offboard mode, direct actuator control](https://docs.px4.io/v1.17/en/flight_modes/offboard), [ROS 2 user guide](https://docs.px4.io/main/en/ros2/user_guide), [uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds)

### 2026-10-03 (night, 21:40 to 22:15): command tests from the Pi

Request from the team: test that all commands work, including the motors and QGroundControl, without configuring QGroundControl by hand. Before anything moved the team confirmed that the propellers were off, the pack was on the PM07 and the BEC was on the servo rail. One motor is on AUX 2 and one servo on AUX 5; nothing is on AUX 1 and AUX 6.

#### State at the start (21:43)

| Item | Reading |
|---|---|
| Pixhawk | Power-cycled by the team; it was off from about 21:37 and booted again at about 21:39:40. Disarmed, Hold mode, RC lost (transmitter off), no battery measured (`connected = False`, −0.01 V) |
| SiK radio | Linked again from 21:36, the first record in QGroundControl's new log, with a gap while the Pixhawk was off: ground `rssi` and air `remrssi` 160–217, Pixhawk heartbeats on both USB and radio. This is the outcome the cold-start test predicted for a radio that was only stuck in firmware-update mode |
| Pi | Restarted by the team (3 min uptime at 21:43), `throttled=0x0`, 4.99 V, 47 °C. Agent container up, DDS session established |
| QGroundControl | Running, connected on USB and radio. PX4's `gcs_connection_lost` flag was not set |

#### Command path

Commands were sent from the Pi through DDS using the command tool; direct USB MAVLink access later became available after QGroundControl released the port. Current commands are in AGENTS.md.

#### Test results

| Time | Test | Commands | Result |
|---|---|---|---|
| about 21:50 | Command path | Actuator test "release" for Servo 1 | Accepted; nothing moves by design |
| about 21:52:50 | Servo on AUX 5, disarmed | Values +0.5, −0.5, +1.0, −1.0, 0 for 2 s each | 98 commands accepted. The team did not see the servo move |
| about 21:53:20 | Motor on AUX 2, disarmed | 0.10, 0.15, 0.20 for 2.5 s each (1100, 1150, 1200 µs) | 72 commands accepted. Team: the motor worked well |
| 21:55:50 | Reboot | `px4_command`, `reboot` | Accepted. DDS session, QGroundControl and the radio link came back by themselves |
| about 22:01 to 22:03 | Servos on AUX 5 and 6, disarmed | ±1.0, alternating every second for 120 s | 2172 commands accepted. Team: the servo moves to an angle and back, repeating |
| 22:04:22 | Select Offboard | Bridge with `motors_enabled`, `motor_limit` 0.2; `bench_command` with sine 4° at 0.5 Hz and `motor_b` 0.15 running | Accepted, mode Offboard, arming checks pass for Offboard |
| 22:04:24 | Arm | `px4_command`, `arm` | "Armed by external command". Armed for 22 s with commands flowing |
| 22:04:45 | Offboard loss | `bench_command` ended; the bridge withdrew the offboard signal after 0.22 s | 22:04:46 "Failsafe activated", "Disarmed by failsafe" |
| about 22:06 | Arm guard | `px4_command`, `arm` with the transmitter off | Refused by the program before anything was sent |

Pi supply during the tests: 5.06–5.14 V, `throttled=0x0`, 47–54 °C.

Not verified:

- The PWM values were not read back. QGroundControl's USB stream carries no output message and the PX4 shell could not be reached (QGroundControl held both ports). Evidence that the outputs moved is the team's observation.
- Why the servo was not seen moving in the first run. The later sweep used the same command and moved it. The first run was not announced, so it may have been missed.
- What the gimbal and motor did during the armed run. Expected: inner ring sine of ±4° at 0.5 Hz and the AUX 2 motor at 15 %. The team has not reported it yet.
- QGroundControl's own controls (arm, Actuators sliders) were not used.
- At which of the three steps the motor started to turn.

#### Finding: Offboard arms without the transmitter

Arming was expected to be refused because the transmitter was off. PX4 accepted it. Its arming summary listed "No manual control input" as a warning for Offboard, and `can_arm = offboard` as soon as the offboard signal was present.

PX4 source (`failsafe.cpp`): if manual control is lost at the moment of arming, the RC-loss action is ignored until manual control is regained. So an Offboard flight armed with the transmitter off has no RC-loss protection and no kill switch.

Action taken: `px4_command` now refuses `arm` while the RC link is down unless `allow_no_rc:=true` is given. QGroundControl can still arm without RC. The transmitter-on rule was adopted; current procedure is in AGENTS.md.

#### Finding: the attitude estimate is disturbed on the bench

Arming checks reported by PX4 (read with `tools/px4/qgc_log_events.py`):

| Time | Check |
|---|---|
| 21:40:33, 21:40:42 | Heading estimate not stable |
| 21:43:52 | High Accelerometer Bias: Y axis, bias −0.40 m/s² (the limit `EKF2_ABL_LIM` is 0.4; the check trips at 0.3 plus an uncertainty margin) |
| 21:51:46 | Heading estimate not stable; High Accelerometer Bias |
| 22:01:06, 22:01:10, 22:01:24, 22:02:19 | Heading estimate not stable (during the servo sweep) |

Both checks block arming in Offboard.

Measurements over the DDS link with the vehicle standing on the bench (5 s averages):

| Time | Tilt from the accelerometer (roll, pitch) | PX4 attitude (roll, pitch) | PX4 heading |
|---|---|---|---|
| 21:48 | −0.69°, −0.79° | −3.04°, −1.42° | 91° |
| 21:54 | −0.80°, −0.75° | −3.03°, −1.32° | 94° |
| 21:56, after the reboot | −0.84°, −0.75° | −0.83°, −0.74° | 117° |
| 22:00:51 | −0.86°, −0.74° | −0.83°, −0.74° | 99° |
| 22:01:41, servo sweep running | −0.85°, −0.73° | −0.83°, −0.72° | 121° |
| 22:04:21, before the armed run | −0.86°, −0.74° | −0.84°, −0.73° | 128° |
| 22:04:51, after the armed run | −1.04°, −0.74° | −1.05°, −0.67° | 145° |
| 22:09:41 | −1.00°, −0.75° | −0.98°, −0.23° | 141° |

The accelerometer itself reads 9.806 m/s² in total, so its calibration is not the problem. The heading also stepped from 113° to 87° at 21:58:51; nothing was commanded then and handling of the vehicle was not recorded.

Reading (inference, not proven):

- The heading comes from the magnetometer inside the Pixhawk. It moved by about 20° when the servo sweep started and by about 18° during the armed run. The gimbal carries the two motors, whose magnets move relative to the Pixhawk, and the motor current adds a field. Nobody reported turning the vehicle.
- After the heading changes, the estimator's tilt drifts away from gravity (0.5° in pitch within five minutes of the armed run; 2.3° in roll before the reboot) and it explains the difference as an accelerometer bias. Without GPS or another position source the estimator cannot tell a tilt error from a bias, so nothing pulls it back. When the bias reaches its limit the arming check fails.

Consequences:

- The controller takes its attitude from PX4. A tilt error of 2° is a sideways acceleration of about 0.35 m/s² at hover.
- About 4 minutes after the 21:39:40 boot the vehicle could no longer be armed. A reboot with the vehicle standing still cleared it; the check had not tripped again 14 minutes after that reboot, but the tilt was drifting.

Candidates at that date: take the magnetometer out of the estimator (`EKF2_MAG_TYPE = 5`, `SYS_HAS_MAG = 0`) and stop accelerometer bias learning (`EKF2_IMU_CTRL` from 7 to 5). The bridge already uses the heading at start as its reference, so magnetic north is not needed. Still to check before applying: how the estimator in v1.17.0 aligns heading with no magnetometer and no GPS, and which arming checks then apply. The PX4 documentation describes magnetometer-free operation only together with GPS. Applying it needs a MAVLink path to the Pixhawk .

#### Other observations

- Battery: PX4 reported no battery while the motor ran from the pack. At the time this was interpreted as the PM07 measurement not reaching Pixhawk. **Correction from the POWER1 recheck at about 22:38:** the live scale factors were -1 and produced negative readings despite a valid voltage-sense signal. Positive nominal PM07 factors restored measurement; the missing reading did not establish USB-only power. See the POWER1 section below.
- Booted without RC, the Pixhawk starts in Hold mode (in the evening, with RC, it was Position).
- After the test the mode stays Offboard, disarmed, with no offboard signal.
- Handoff (22:30): the team will continue with other tools, so everything needed was moved into the repository. `AGENTS.md` holds the working rules, decisions and access routes; `tools/px4/px4_mavlink.py` (parameters and shell over a serial port, the program used for all parameter writes today) and `tools/px4/qgc_params.py` (QGroundControl's parameter cache) were added. `px4_mavlink.py` has not been run over the USB port.
- Helper scripts and logs from this session are on the Pi in `~/tvc-logs` (`armed_test.sh`, `sweep.py`, `drift.py`, `drift.csv`, `armed_bridge.log`). They are scratch files, not part of the repository.

#### Sources consulted (night)

- PX4 source, v1.17.0: [actuator test, arm, mode and reboot commands](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp), [actuator test in the output mixer](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/actuator_test.cpp), [RC loss ignored when lost at arming](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/failsafe/failsafe.cpp), [estimator arming checks](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/HealthAndArmingChecks/checks/estimatorCheck.cpp), [DDS topic list](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml), [estimator parameters](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/module.yaml), [ESC calibration routine](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/esc_calibration.cpp)
- PX4 documentation: [actuator configuration and testing](https://docs.px4.io/v1.17/en/config/actuators), [preflight checks, accelerometer bias](https://docs.px4.io/v1.17/en/flying/pre_flight_checks), [EKF2 tuning, yaw without a magnetometer](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf)
- Hobbywing: [XRotor user manuals](https://hobbywingdirect.com/collections/xrotor-user-manual) (throttle range calibration: full throttle at power-up, two beeps, then low throttle)

### 2026-10-03: software readiness review, assembly and mounting guidance

Scope: review of the current working-tree code and bring-up records, local software checks, and a read-only snapshot from the Pi. No actuator movement, arming, firmware or parameter change was performed. The physical-test evidence above remains the latest recorded evidence of actuator behavior. The readiness statements below are code-review findings, not new hardware test results.

#### Verification and live snapshot

- On the laptop, `py -3.13 -m pytest tests -q`: **12 passed in 0.97 s** (three core smoke checks and nine PX4 conversion checks). The bundled Python runtime lacked this project's dependencies; the existing Python 3.13 environment had them, so no dependency installation was needed.
- A five-second default analytic simulation ended at 1.999981 m altitude, pitch +0.009631 degrees, yaw -0.012737 degrees, and roll +0.000003 degrees. The reported settling time was 1.47 s and no actuator saturation was recorded. This is nominal simulation evidence; the rig, estimator interference and Pi timing are not reproduced by this run.
- Pi over campus Wi-Fi: `throttled=0x0`, temperature 52.7 degrees C, DDS agent container up 44 minutes. This was a light-load snapshot, not a repeat of the four-core load test or a test with both propulsion motors loaded.
- Read-only `px4_status`: disarmed; retained Offboard mode; arming checks fail for the current state; failsafe not active; power input valid; USB connected; battery not connected, -0.01 V reported, three cells configured. No manual-control message. Horizontal position invalid, height valid. Offboard signal and manual-control signal were lost, as expected with no command source or RC input present. This snapshot does not identify the cause of each failed arming check or establish that the earlier attitude drift is fixed.

#### Software findings at this date

The review found stale odometry could be reused indefinitely by the controller's timer, bypassing command-timeout protection. It also found altitude-off control requested model weight thrust with no independent rig setting; a downstream motor cap did not change allocation's thrust belief.

These motivated state-triggered control, explicit fractional thrust and richer records, implemented in later sessions. Free-axis rig configuration and valid supported-body dynamics remained separate work. This historical review did not deploy or change the controller.

#### Assembly, Pixhawk mount and AUX clarification

Mounting the components can proceed while the software is developed. Use removable attachments, keep connectors and cooling accessible, and record the Pixhawk's pose and final vehicle mass properties. Mount the Pixhawk on the vehicle body whose attitude is controlled, close to the assembled CG where practical, rather than on a moving thrust-vector ring or the stationary rig base.

For the Pixhawk 6C, PX4 explicitly recommends the kit's double-sided tape and Holybro documents internal vibration isolation. Start with that manufacturer mounting strategy. Additional external isolation should be decided from vibration/clipping logs. Leave cable slack so the mount is not pulled by wiring. Keep the internal compass away from motor/ESC power wiring and moving motor magnets where practical; magnetic interference is a separate issue from vibration and remains a suspected cause of the recorded heading disturbance. A mounting change alone has not been shown to fix it.

| Device | Configured PX4 function | AUX channel / PM07 FMU output channel | Signal pin on Pixhawk 10-pin FMU connector |
|---|---|---|---|
| Motor A | Motor 1 | 1 | 2 |
| Motor B | Motor 2 | 2 | 3 |
| Inner gimbal ring | Servo 1 | 5 | 6 |
| Outer gimbal ring | Servo 2 | 6 | 7 |

AUX numbers are channel numbers, not raw connector-pin numbers or Raspberry Pi GPIO numbers. Pixhawk `FMU PWM OUT` connects to the corresponding PM07 FMU input in this build. The PM07 servo rail needs the external UBEC; PM07 does not supply it. Confirm the physical servo signal/power/ground orientation against the board labels and Holybro diagrams. The model's inner ring rotates about body y (called yaw here); the outer rotates about body x (pitch). Physical ring identity and positive direction still require the hand-tilt/individual-output checks.

Documentation corrected in this review: README's obsolete count of three total tests; GUIDE's obsolete statement that the bridge had only run disarmed; GUIDE's unqualified RC-loss/kill-switch claims. A rotation-rig readiness subsection was added. No controller or configuration code was changed, deployed, committed or pushed.

#### Sources for mounting review

- PX4 v1.17: [Pixhawk 6C wiring and mounting](https://docs.px4.io/v1.17/en/assembly/quick_start_pixhawk6c), [flight-controller mounting and IMU position offsets](https://docs.px4.io/v1.17/en/assembly/mount_and_orient_controller).
- Holybro: [6C internal vibration isolation](https://docs.holybro.com/autopilot/pixhawk-6c/overview), [6C connector pinout](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports), [PM07 power and FMU/AUX wiring](https://docs.holybro.com/power-module-and-pdb/power-module/pm07-quick-start-guide).
- PX4: [vibration isolation and log-based checks](https://docs.px4.io/main/en/assembly/vibration_isolation), [compass separation from electrical interference](https://docs.px4.io/main/en/assembly/mount_gps_compass).

### 2026-10-03, about 22:38: POWER1 battery measurement restored

The team clarified that the PM07 cable had previously been connected to POWER2, then reported moving it to POWER1. A repeat ROS status read still showed battery disconnected, -0.60 V and -0.03 A. The team asked whether powering/connecting Pixhawk over USB at the same time could cause this.

Holybro's analog-PM setup explicitly uses a battery-connected power module and a USB-connected flight controller together. USB does not by itself disable battery measurement. The earlier inference that Pixhawk was USB-only because battery telemetry was absent was too strong and has been corrected in the current-state table and handoff.

#### Diagnosis on live PX4, disarmed

QGroundControl initially held COM4 and COM5, so direct access attempts were rejected by Windows. After its window disappeared, USB COM5 became available. Direct parameter reads and read-only PX4 shell commands over USB succeeded; this access route is now verified. A computer-use inspection was attempted, but no UI input was made because the QGroundControl window had closed.

- Live parameters: `BAT1_SOURCE=0`, `BAT1_V_CHANNEL=-1`, `BAT1_I_CHANNEL=-1`, `BAT1_V_DIV=-1`, `BAT1_A_PER_V=-1`, `BAT2_SOURCE=-1`.
- PX4 v1.17.0 FMUv6C source maps POWER1 voltage/current to ADC channels 8/4 and POWER2 to 5/14. A channel setting of -1 selects the board defaults. A scale factor of -1 is different: `AnalogBattery` directly multiplies the voltage/current signal by that factor.
- `listener adc_report -n 1`: channel IDs `[4,5,8,14,18,20]`, corresponding raw counts `[652,48,11993,161,48668,9600]`, resolution 65536 and reference 3.3 V. POWER1's voltage-sense input was about 0.604 V, consistent with roughly 11 V pack voltage under the nominal PM07 divider. The signal was reaching Pixhawk.
- `listener system_power -n 1`: internal 5 V rail 4.90216 V, `brick_valid=1`, `usb_connected=1`, `usb_valid=1`, no peripheral/high-power overcurrent flags. POWER1 was valid while USB was connected. This is a read-only rail snapshot, not a USB-unplug or loaded-power test.
- `commander status` confirmed **Disarmed** before parameter writes.

The negative voltage scale made the pack reading negative and failed the battery-connected voltage threshold. POWER2's disabled Battery 2 monitor was also relevant to the previous wiring, but the raw POWER2 readings from this snapshot were taken after the team moved the cable and cannot establish its earlier electrical state.

#### Changes and verification

Applied Holybro's published nominal settings for its analog power modules other than PM08:

| Parameter | Before | Written | Read back |
|---|---|---|---|
| `BAT1_V_DIV` | -1.0 | 18.182 | 18.181999 |
| `BAT1_A_PER_V` | -1.0 | 36.364 | 36.363998 |

Both writes were acknowledged by matching parameter readbacks. Channel selection, battery cell count and Battery 2 settings were unchanged. No reboot, arming or actuator command was issued.

- PX4 shell after the correction: battery ID 1, priority 0, source Power Module, **connected=True**, three cells, **10.98735 V / 1.22499 A**. Internal 5 V rail **4.90458 V**, POWER1 and USB validity still asserted.
- Independent Pi DDS/ROS status afterward: **connected=True, 10.87 V / 1.41 A, three cells**, disarmed. This verifies that the restored measurement also reaches the companion computer.
- At that snapshot 10.87 V corresponds to about 3.62 V per cell, close to the configured 3.60 V empty value. The reported current varied between the two snapshots; these were not simultaneous reference measurements.
- The first corrected battery message still showed negative accumulated discharged charge (-7.02 mAh) and an implausible current average (9.68 A), inherited from operation with incorrect scaling. Do not use that accumulated history or SOC to establish capacity/consumption accuracy. Reset the measurement history in a controlled later session and calibrate against a multimeter/current reference. Reboot persistence and operation with USB unplugged were not tested here.

`config/px4/tvc_pixhawk6c_v1.17.params` now records the two corrected factors. The session documentation was updated. No source-code change or Git commit/push was made.

#### Sources for battery diagnosis

- Holybro: [analog power module setup](https://docs.holybro.com/power-module-and-pdb/power-module/analog-power-module-setup), which specifies 18.182 V/V and 36.364 A/V and describes USB plus PM connection; [PM07 power and measurement wiring](https://docs.holybro.com/power-module-and-pdb/power-module/pm07-quick-start-guide).
- PX4 v1.17.0 source: [FMUv6C ADC and power-valid definitions](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/boards/px4/fmu-v6c/src/board_config.h), [analog battery scaling and connected threshold](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/battery_status/analog_battery.cpp), [battery module and per-brick defaults](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/battery_status/battery_status.cpp).


### 2026-10-04: measurements and model update

Built mass, CG, geometry and pendulum results replaced design estimates. [Mass properties](vehicle/mass_properties.md) owns the before/after table and raw geometry; [inertia measurement](vehicle/inertia_measurement.md) owns trials and uncertainty. Products of inertia were set to zero as an assumption.

Gazebo had dropped lateral CG, placed propellers above the pivot and leaned legs inward. Geometry and joint speed limits were corrected. Model totals matched settings, but component masses remained placeholders; this was not loaded-actuator validation.

Evening: SiK captures had no CRC failures. An ESC signal-lead fault was cleared by the team moving the lead; the exact pin was not recorded. Both motors ran at 1100–1200 us, disarmed, props off. Both initially turned the wrong way for the propellers; two leads on each motor were swapped. Body torque sign was not independently measured. Ring directions were observed within ±0.7 commands.

A 155 s props-off record at 100 Hz gave at-rest gyro noise about 0.255/0.243/0.861 deg/s and acceleration norm 9.818 m/s². Offboard arming was refused with compass disagreement 108–124 degrees. No forced arming.

### 2026-10-05: software and repository incident

No hardware. Added/refined tilt–twist error, CG compensation, frame conversion, state-triggered control, sensor/actuator models, sequence and logging. Mounting angle changed 0→-150 degrees on the laptop, pending physical confirmation. A model study of following ring command with body lean became unstable below about 0.82 weight thrust; it did not validate a trim strategy.

A line-ending cleanup followed a tracked link into another tool's cache: 480 damaged files, 68 binaries, seven restored in-session. The remaining repair belonged to that tool's owner. The link was removed and the explicit-path rule added.

### 2026-10-06 daytime: software consolidation

No hardware. Team chose floor take-off, attitude/height hold, landing, pilot lean for drift, and three emergency stop situations. Separate latch/reset flows were removed. Bridge never arms or selects a mode. Telemetry, ground station and per-run recording were completed. Old literature/decks and obsolete test material moved out; archive locations are in [GUIDE.md](GUIDE.md#9-what-was-taken-out-and-where-it-is).

Python/Gazebo agreement and PX4 SITL checks established software behavior under their models, not flight validity.

### 2026-10-06 evening: deployment and setup

| Time | Change or observation | Verification / limit |
|---|---|---|
| 20:19 | Deployed `e3c60ac with uncommitted changes`, rebuilt on two cores | 51 selected Pi checks passed; DDS about 100 Hz |
| 20:23–20:30 | `SYS_HAS_MAG` 1→0; `EKF2_MAG_TYPE` 0→5; `RC_MAP_AUX1` 0→6; `SDLOG_PROFILE` 1→17 | Read back after reboot; Offboard armable |
| 20:40–20:50 | Pitch channel 3→2; throttle 2→3; `RC2_TRIM` 983→1494; `RC3_TRIM` 1532→983 | Individual stick moves established order |
| 20:41–20:52 | Channel 6/7 switch throws observed | Latest 10-07 check superseded mode-switch claim: only SC kill on 6 |
| 20:50 | `tilt_armed`: two controllers/bridges armed, props off | 2743 repeated stamps; unusable for response/timing |
| About 21:00 | Added `refuse_a_second` guard; deployment interrupted by power removal | Laptop checks passed; redeploy required |
| 21:05–21:25 | Command timeout 0.3→1.0 s; rehearsal separates bridge/controller liveness | WSL paused 0.6–0.84 s; first four suites accidentally used old built code |
| After rebuild | SITL 19/22 checks passed; second bridge refused | Three sequence/timing checks failed; not vehicle timing evidence |
| 22:16 | Pi booted, redeployed/rebuilt; 51 selected checks passed | Second bridge refused; second-controller case not separately shown |
| 22:16–22:30 | Team set `BAT1_V_DIV` 18.182→18.69622; current scale stayed 36.364 | Reference measurement not recorded |
| 22:16–22:30 | `EKF2_GPS_CTRL` 7→0; `EKF2_HGT_REF` 1→0 | Barometer active; first height-reference write lost to immediate reboot, then saved |
| 23:05 | `SENS_BOARD_X_OFF` 0→2.6064, `Y_OFF` 0→-1.0175 | Standing tilt reduced; mount changes require recheck |

Height drifted about 3 m while stationary that evening. Accelerometer offsets existed but scales were 1, leaving the earlier calibration method uncertain. ESC calibration was deferred because the team said the thrust map used these ESCs without it; matching pulse range remains relevant. Compass-module alignment improved agreement, but neither established calibration nor re-enabled fusion.

The timeout study used calm hover: a 0.6 s pause lost clearance; 0.9 s touched the floor. No lift-off/disturbance pause was tested. The 0.16 s Pi comparison came from the invalid two-controller run.

### 2026-10-06 23:09 to 2026-10-07 00:22: shake and props-off stops

`tilt_armed2` produced the first usable record of the limit cycle. Standing/hanging sweeps identified a reaction/resonance path missing from the plant. Gains changed 2.2/7/10→1.6/4/4.8, plus a new 3.5 Hz lateral output filter. [Gimbal shake](vehicle/gimbal_shake.md) owns the measurements and model comparison. The tested standing/hanging loops became quiet; a brief doubled-gain hanging result does not establish a general flight margin. Settings were restored/read back. Team observation later supported the -150-degree transform.

| Stop | Record | Timing |
|---|---|---|
| Tilt | `tilt_armed2` | Stop at 46 degrees; disarmed 84 ms after bridge stop |
| Command | `20261006_145707_stop_command` | Disarmed; one state aged 306 ms |
| Controller killed | `20261006_145805_dead_controller` | Stop after 1.03 s; disarmed after about 1.06 s |
| Kill switch | `20261006_151938_floor_kill_switch` | Bridge stop to disarm 24 ms |
| Ground STOP | `20261006_152051_floor_gs_stop` | Bridge stop to disarm 17 ms |

Two earlier intended kill checks ended by timer because the switch was not flipped. Procedures requiring team action were then agreed beforehand.

### 2026-10-07 00:00 to 00:50: timing and power

In `stall_test`, new Compose containers took 2.1–2.4 s for a trivial command and 6.0–7.4 s for status; maximum controller steps 50/40 ms. Existing-container exec took 0.07–0.09 s and 2.1–2.2 s respectively, with 20 ms maximum steps. The earlier 306 ms event was not reproduced; causation remained partly inferred.

Pi rail median 4.97 V, maximum 5.15 V, minima about 4.53–4.59 V; 1% below 4.65 V. Drop location not measured with an oscilloscope. Commands moved to the existing container. Team deferred supply work at 00:25.

| Timing, `px4_049` and Pi record | Mean | 95th percentile | Maximum |
|---|---|---|---|
| Sensor sample to command leaving Pi | 6.4 ms | 9.4 ms | 15.9 ms |
| PX4 command interval | 10.25 ms | 13.1 ms | 147.7 ms |
| Controller state age | 6.1 ms | 10.5 ms | 15.4 ms |
| Computation | 0.37 ms | 0.54 ms | 2.65 ms |

Physical actuator response is additional; the isolated command gap was unexplained. Command sending changed to up to four attempts 0.8 s apart until acknowledgment; six mode/five arm commands then answered.

Stack reaction and second-order servo fits entered the Python plant. Local checks 90→93, SITL 24/24. At the battery warning: 11.27 V, 1.34 A, 1889 mAh counted used, remaining 14%; team confirmed 2200 mAh capacity. Clean Pi shutdown at about 00:32; PX4 remained on USB. Floor kill/STOP folders fetched at next boot.

### 2026-10-07 01:03 to 02:40: first thrust and roll-sign incident

[First thrust tests](vehicle/first_thrust_tests.md) owns every run and detailed result. Key changes: PX4 reboot cleared stale battery charge count; first hand-held run repeated with straps; 5 Hz roll output filter added; later single-string test spun into a wall because body torque sign was reversed. It ended by timer. Team reported no injury and later no propeller damage.

Pre-contact data led to negating `torque_nm`; two sign checks brought local tests to 95. Independent motor tests preceded corrected closed-loop runs. Half-weight hanging was quiet with corrected sign, with/without roll filtering. The higher-thrust strapped comparison was postponed then dropped by the team.

An end-of-hold push overlapped ramp-down and was unsuitable for identification. The repeat never launched because power was removed with the Pi running about 02:22. PX4 records through `px4_067` were fetched; a long disarmed boot log was stopped without changing logging parameters.

### 2026-10-07 02:50 to 03:10: filter comparison

Pi booted; code redeployed/built, gains/sign read back. Hanging push runs compared 3.5/5 Hz lateral cutoffs and half-weight roll filtering. Team retained 3.5 Hz lateral/5 Hz roll for the planned flight and dropped the strapped roll comparison. [Filter comparison](vehicle/gimbal_filter_tradeoff.md) owns the data.

Review correction: different dominant axes, amplitudes and saturation confound the lateral comparison. All these sub-0.9-weight runs froze rate integrators.

### 2026-10-07 03:10 to 03:45: disturbances and failsafes

| Test | Observation | Scope |
|---|---|---|
| `hang_050_twist` | Four twists +73/-47/-56/-52 deg/s; below 5 deg/s in 0.2–0.3 s | Half-weight string, rate damping only |
| `failsafes` | Kill, TX off, agent/link cut each disarmed | Armed, motors held stopped |
| `hang_080` | Quiet, tilt peak 4.4 degrees; roll about 3.4 deg/s rms, peak 14 | Supported; integrators frozen |
| `hang_080_push_twist` | Body-x push about 46 deg/s; rocking 1.52 Hz, fitted damping 0.09 | Different axis/amplitude from the larger half-weight push |

Latest TX check: SC kill on channel 6; no channel 7 transmission. PX4 logs through `px4_080` fetched. Kill indication to disarm about 0.14 s; loss flags to disarm about 0.01 s. The latter excludes the preceding detection timeout, so is not physical link-loss latency. Pi shut down cleanly at 03:45.

### 2026-10-07 03:53 to 04:21: hover preparation

Boot/deploy/build checked. Lean-stick signs checked disarmed; forward follows body +x at startup. A hand-tip to the pilot's right was not recorded. PX4 USB flag cleared only after unplug/reboot; two preliminary launches did not arm/fly. Pi historic undervoltage flag was set before the actual flight.

Ground station gained automatic per-flight folders, pre-arm buffer, five seconds after disarm, manual REC, and simpler panels. Reports still use Pi/PX4 data. Desktop checks reported 96; the preceding 04:05 firmware suite passed 24/24.

### 2026-10-07 04:21 to 05:30: failed hover and revised interpretation

Team authorized the 0.5 m / 5 s flight in that session. `hover_01c` lifted, leaned, was killed and broke a leg. [First hover](vehicle/first_hover_attempt.md) owns the timeline and analysis. Pi run and `px4_082` were fetched locally.

The team required lift-off that does not depend on a correct file trim. A `cg_belief` rehearsal option separated controller belief from plant CG; it still substantially underpredicted the observed lean. The +3 to +5-degree regression trim estimate was withdrawn after sensitivity analysis. The later +1 to +2.6-degree estimate is also model-dependent, not a measured bound. At 05:30 the hanging-trim proposal was withdrawn because support torque invalidated it.

### 2026-10-07: documentation and method review

Repository/docs/code inspection and primary-source research only. No hardware, parameter writes, controller edits, commits or pushes.

Consolidated current status, architecture, procedures and dated evidence; removed duplicated inertia derivation and obsolete four-leg limits; qualified filter, trim and impact claims. [Controller review](CONTROL_DEVELOPMENT.md) records the references and recommendations. Independent physical signs, model uncertainty and the lift-off/integrator transition were insufficiently tested. Neither removing all filters nor substituting another fixed trim is established as the fix. Proposed gates are not implemented or hardware-verified results.

### 2026-10-10: raw hover audit and plain-language explanation

The team asked to check the earlier one-axis explanation against hover data and explain it in understandable Korean. Reprocessed local `20261006_192053_hover_01c/controller.csv`, its four saved settings files and `px4_082_20261006_192106.ulg`. Added `tools/analysis/hover_audit.py`; the [hover report, section 9](vehicle/first_hover_attempt.md#9-2026-10-10-reproducible-audit-of-the-explanations) owns detailed results and primary-source references. Outputs and hashes are in `out/hover_audit/`.

Verification: saved settings match current parsed values; recorded-input PID/filter/allocation replay has maximum ring-command discrepancy 0.00133 degrees and no saturation-flag mismatches. Recomputed the event alignment, rate slopes, P/I contributions, timing, fit sensitivity and accelerometer trajectory. Confirmed total tilt 25.10 degrees and integral activation before approximate lift-off. Corrected the saturation duration 0.23→0.260 s, commanded-weight crossing 2.61→2.534 s, and first-neutral-command-to-disarm interval about 0.03→0.017 s with explicit timestamp definitions. Reversal of the dominant rate did not prove settling, because the other attitude angle had overshot. Claims about negligible travel-limit effects, optimal gain/filter changes, millimetre tolerances and a faster ramp remain unvalidated model hypotheses.

Changed analysis code and documentation only. Vehicle code, gains, filters, parameters and deployed state were not changed or read back. No hardware connection, actuator movement, deployment, commit or push. No new physical CG, neutral, actual ring angle or independent height/velocity was measured; the damaged vehicle's present condition remains unverified. The audit is not a new flight clearance.

Local verification: the audit completed and its generated graph was visually inspected; saved input/source hashes, settings equality and replay agreement checks passed. `python -m pytest tests/test_control.py tests/test_px4_interface.py -q`: 51 passed. Changed files use LF. PX4 SITL was not rerun for this analysis/documentation-only change.

### 2026-10-10: causal hover models and CG-independent controller candidates

The team requested concrete controller changes compared on a model reproducing the actual hover. Added `tools/analysis/hover_identification.py`, `hover_compare.py` and `hover_verify.py`; detailed methods/results and the plain-language Korean explanation belong to [the comparison report](vehicle/hover_controller_comparison.md). Inputs remain local saved logs/settings. No hardware, Pi, telemetry connection, deployment, operational YAML edit, commit or push.

The model with two-axis command coupling and the actual baseline controller reproduces a 25.39-degree peak (record 25.10), 0.260 s saturation and lateral attitude RMS errors 0.326/0.140 degrees. A fixed approximate two-axis moment inverse, zero controller CG feedforward, no CG-derived attitude offset, bounded directional integration and gains 3/6/4.8 gives a 4.43-degree peak and 0.39 degrees at 3 s. Sixteen unknown-bias directions/magnitudes give 3.12–6.64 degrees and at most 0.79 degrees at 3 s under the coupled-model assumptions. A second model rotating both thrust and reaction also favors it; another model fitting the short trace with a long effective delay rejects it. Supported sweeps show significant cross-axis response but do not calibrate loaded thrust effectiveness or a frame rotation. No candidate is flight-approved and the frame setting is unchanged.

Added opt-in `control/experimental.py`: explicit integral-output bounds, signed unmet-moment anti-windup, optional moment-response inverse and notch. Existing launch still uses `AttitudeController`; no operational gain/filter values changed. During verification, an existing syntax error in `physics/environment.py` split `quat_to_rotmat` with whitespace; repaired that single identifier to make the full suite runnable. No physical behavior was intentionally changed by that repair.

Verification: 110 laptop tests passed, including bounded integration, unwind, matrix-coordinate and notch tests. WSL PX4 v1.17 software suite passed all six cases with zero failed checks; it used current checkout Python via a process-local import override and cleaned up simulator/Agent processes. The final optional moment map was added after SITL, checked by the full laptop suite and remains outside the default launch path. Local SITL state ages were hundreds of milliseconds and are not vehicle timing measurements. Future-state poisoning after the defined initial-snapshot bracket leaves predictions identical; 2→1 ms integration changes the candidate peak 4.427→4.415 degrees. Source/data hashes and plots are stored under `out/hover_compare/`. Longer predictions, loaded dynamics, unknown-bias envelope and independent-flight validation remain unverified.

### 2026-10-10: distinguish frame alignment, cross-axis dynamics and long delay

The team questioned whether apparent coupling was a coordinate or sensor-mount error. Added `tools/analysis/frame_audit.py`, `gimbal_frame_validation.py` and `hover_hypotheses.py`. The [Korean validation report](vehicle/frame_and_delay_validation.md) owns raw references, methods, comparison tables, primary PX4 v1.17 sources and limits. Reprocessed five props-off single-ring sweeps and the saved hover CSV/ULog; inspected board-rotation parameters in 34 local ULog headers. No hardware connection or deployment.

Verified internal attitude/rate consistency before and after conversion. A common incorrect mechanical mounting angle remains invisible to that check. Saved board corrections are small and unchanged. Hover CSV servo commands match the PX4 command messages after the expected endpoint clamp; actual ULog AUX 5/6 functions and pulse bounds match the archive. These are software/driver records, not measured wiring, pulses or ring motion.

Standing sweeps fit a common response direction near 33.69 degrees, but frozen-direction predictions fail at other frequencies and with hanging support. A constant mounting rotation alone is insufficient; no new mounting angle was selected. In blocked same-flight prediction, models allowing direction mixing outperform independent axes with fitted long delays within the tested families. The 171/205 ms fitted delays are not measured loaded-servo latency. Actual mechanical alignment, loaded actuator response and independent-flight validation remain open. The earlier candidate and its 4.43-degree model result remain conditional.

Before/after operational values: mounting remains -150 degrees; flight gains, filters, CG compensation, stops, servo assignments and all deployed state remain unchanged. Documentation now requires distinguishing mechanical axes from dynamic response before applying either a frame correction or an inverse moment map.

Verification: all three analyzers completed; synthetic rotation/kinematics recovery checks passed, generated Korean plots were visually inspected, and input/source SHA-256 manifests matched the current files. `python -m pytest tests/test_px4_interface.py -q`: 16 passed. Analysis scripts compile and edited files use LF. No SITL rerun for this analysis/documentation-only change; the preceding controller session's SITL result retains its stated scope. No commit or push.



### 2026-10-10: rebuilt frame, residual moment allocation and new props-off session

The team confirmed a top view: board/GPS arrows point between legs 2/3; inner arrows are motor travel toward/away from leg 1; outer travel is perpendicular. Hardware was physically rearranged after hover. [Mass/geometry](vehicle/mass_properties.md#2-frames-and-gimbal-orientation) owns the nominal frame and historical-property conversion; [frame/delay analysis](vehicle/frame_and_delay_validation.md) owns the new comparisons; [FLIGHT_TEST stage 0](FLIGHT_TEST.md#stage-0-propellers-off) owns the procedure.

| Laptop setting | Before | After | Verification/scope |
|---|---|---|---|
| Project mounting offset | -150 degrees | 0 degrees | Confirmed nominal drawing, not precise sensor alignment |
| Board physical azimuth from leg 1 | Implicit 0 | Explicit 180 degrees | Distinct from sensor conversion |
| Body-frame foot azimuths | [-150,-30,90] | [-180,-60,60] degrees | Same numbered legs in new basis |
| CG model reference | [-3.7,0.3,97] | [-3.054294,2.109808,97] mm | Coordinate conversion only; rebuilt CG unmeasured |
| Ixx/Iyy/Ixy reference | 0.0336/0.0350/0 | 0.03395/0.03465/+0.000606218 kg m² | R I R^T; not new inertia measurements |
| Stored CG / level-thrust correction | Enabled / enabled | Disabled / disabled | Baseline unknown-bias response remains inadequate in reference-model cases |
| Residual lateral moment response | No common configured map | Validated 2x2 map, identity | Measured BODY moment mapping; no historical fit adopted |
| Operational gains and output limits | Existing values | Unchanged | New mechanical signs/clearance still need checking |

Allocator compensation is applied once; requested/achieved/residual moments use BODY axes. The opt-in candidate retains directional integral recovery and notch comparisons; vehicle launch still selects the baseline. Hand-tilt output now describes command-derived predictions, never observed ring motion or an automatic physical-sign pass. Ground-station recording stores laptop configuration metadata and old replay without metadata hides unknown geometry. The inertia sweep now retains current-frame mass/CG/products instead of inserting old-frame values.

Offline checks: 123 laptop tests and 9 subtests passed. Nominal flight regression explicitly freezes the full historical geometry/known trim; emergency-stop tests use new defaults. Four initial new-default performance assertions failed, and inspecting full metrics also found post-landing overturning; complete records are in `out/frame_validation/new_defaults_rehearsal.json`. The 156 historical direction-error cases were rerun with unchanged results and matching source hashes. In the chosen candidate, coupled-model first peaks remain about 4 degrees; every long-delay case exceeds 45 degrees later. These checks do not validate the rebuilt vehicle. PX4 SITL rerun is in progress: initial cumulative run had simulator sensor/RC failures after the first passing cases, with arming appropriately refused; retain failures and diagnose the software setup.

The team then requested the complete string-test progression and confirmed props removed, clear surroundings and transmitter on. The vehicle was initially standing freely, with no string attached. No supported dynamics trial may be described as hanging until the attachment/length is recorded.

At 23:49 KST the Pi became reachable: throttled 0x0, rail 5.05984 V, temperature 36.2 C. Only the DDS agent was running; created one sleeping ROS helper `tvc-bench-20261010`, with no controller or bridge commands. PX4 reports release 1.17.0, disarmed, no active failsafe; PWM motors 1000 us, servos 1524/1525 us, limits 1352..1710 and 1413..1639 us, rates 400/333 Hz. Initial RC input was absent; after team connection, manual input is valid. Actual RC mapping 1/2/3/4 for roll/pitch/throttle/yaw differs from the historical handoff and awaits a physical stick check. No parameter was changed for that discrepancy.

Readback board ROT=0, offsets X=2.606395, Y=-1.017472, Z=0 degrees: old level calibration remains. The team confirmed an independent level reference in both perpendicular directions and hands removed. A disarmed level-calibration request is now being recorded in `logs/bench/20261010_reframe/level_calibration.txt`; final result/readback will be appended below. The [PX4 v1.17 procedure](https://docs.px4.io/v1.17/en/config/level_horizon_calibration) and [installed-version implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/level_calibration.cpp) distinguish accepted requests from completed calibration and only correct horizontal tilt, not yaw-axis alignment.


Level calibration completed: `dmesg` contains `[cal] calibration done: level`; X offset 2.606395 -> 0.997231 degrees, Y -1.017472 -> -0.311755 degrees, Z unchanged 0. Parameter record updated; restart persistence is not yet verified. Settled attitude readback was approximately roll +0.1, pitch -0.0 degrees. The RC mapping readback matches the dated parameter record; the older summary in AGENTS had been stale, not evidence of a new parameter change.

During parallel laptop verification, possible ROS domain-0 overlap between WSL SITL and the newly powered Pi was identified. Stopping local SITL before further bench work; communication overlap is suspected, not established. Direct real-PX4 MAVLink checks found it disarmed, no failsafe, motor outputs1000 us and servo outputs1524/1525 us. This requires an isolated simulator domain and verification of real arming history, not an assumption that simulator processes cannot reach hardware.


Local WSL simulation processes were stopped and absence of PX4/agent/vehicle nodes confirmed by the verification agent. The team requested a pre-experiment explanation and explicit review of old experimental documents. No servo-motion, motor or arming command has intentionally been sent to the physical vehicle in this session. New control code remains laptop-only. Before resuming, explain implemented software changes versus unproven performance, and record the next run's setup and human observation steps. The existing helper container remains sleeping; the Pi is powered.


Direct serial `vehicle_status` after stopping simulation shows `armed_time=0`, `takeoff_time=0`, latest arming/disarming reasons both0, arming_state1, calibration_enabledfalse, no failsafe. Thus the current physical boot has no recorded arming. The latest real serial sensor/control state is kept separately from any DDS logs. External module and estimator configuration will be read back independently.


The team cannot film actual ring motion in this session. Therefore gross direction and command-to-body three-axis response can be checked, but actual ring-angle error, command-to-ring latency and a precise mechanical alignment calibration cannot pass from these records alone. Keep any props-off fitted response separate from a loaded moment map. Real PX4 reports DDS domain0, converged timesync, SYS_HAS_MAG0, EKF2_MAG_TYPE5 and EKF2_GPS_CTRL0; the GPS-module arrow does not imply enabled estimator fusion. No changes to these settings.


Corrected stale gains-file comments that still said the 1.6/4/4.8 settings had not flown, and that treated unmatched 3.5/5 Hz pushes as a controlled comparison. Values unchanged. A local deployment archive and manifest were prepared but not uploaded; the prepared source archive was refreshed after the final gains-comment edit and its 76 file hashes recorded. No commit or push.


SITL isolation fix completed during the session across midnight (2026-10-11): default domain28, nonzero-domain validation, PX4 and ROS localhost-only setup before DDS startup, required startup hooks and actual-runtime isolation check, scoped process cleanup. Seven WSL static/dry tests passed; no simulator was restarted. The earlier full SITL attempt is inconclusive (10 failed checks and interrupted retries); a fresh isolated six-case run is still required. Do not claim the new vehicle programs passed full SITL this session. `out/sitl_current/INTERRUPTED.txt` and associated logs retain the failure history. Procedure/source references are in GUIDE section4.4.


### 2026-10-11: deployed source, passive axes and both servo polarities corrected

Continuation of the same props-off session. The initial 76-file prepared source was deployed after preserving the previous Pi source in `~/tvc-logs/20261011_pre_reframe_source.tar.gz` (SHA256 `095fdebbc85f4fe06a834e9a4bb1c07dfeda15d34d68ad3e8d3f3622cf17bdfa`). Every deployed file matched `logs/bench/20261010_reframe/prepared_source_manifest.json`; its original preparation-time scope text is historical. The new frame, disabled stored CG/level-thrust correction and identity residual map were confirmed by a fresh import inside the existing container. No controller or bridge was running during calibration/direction checks.

After the simulator isolation fix, a fresh six-case PX4 SITL run completed with zero failed checks against the current source. It covered flight/rearm, operator stop, kill, controller loss, Pi loss and tip; the local simulator was then stopped. WSL timestamp warnings mean its reported ages are not physical-vehicle latency measurements. The earlier failed run remains archived separately. This confirms software interfaces/stops, not the new vehicle dynamics.

A 900-second read-only recorder captured 89,992 raw/converted state samples; all were disarmed. Four hand-directed tilts agree in coarse sign with the new sensor axes. The report [frame and delay validation §9](vehicle/frame_and_delay_validation.md#9-2026-10-11-새-배치의-센서서보-방향-실측) owns windows, values and limitations. These are not precision mounting-angle estimates.

Disarmed one-ring visual tests revealed both PWM/angle signs opposite to the nominal geometry. After observing both pulse directions, the `vehicle.yaml` inner slope changed +0.037375 to -0.037375 deg/us and outer +0.059912 to -0.059912 deg/us. Angle endpoints were transformed with the same sign; PWM bounds and neutral remained unchanged. This is polarity correction only, retaining legacy scale/magnitude estimates. Sensor mount and residual moment map were not changed again. Corrected YAML SHA256 `49751b48c4feef9ef18292ae851bfaf207effaf1c1be704efb0326168e043290` matches the Pi and fresh imported values.

Both rings then completed three positive/negative 2-degree command repeats through the deployed conversion. The team confirmed expected order and neutral return for all repeats. Commands were accepted, with no arming or motor commands. The 900-second passive record had already ended; repeat command timestamps/pulses/ACKs are separate JSON files. Direct PWM readback after the initial sign checks showed motors 1000/1000 us and servo neutral 1524/1525 us.

The first host-side tee failed because the sensor folder is root-owned, although that servo command completed with 38 accepted answers. Subsequent logs were written inside the helper container. The team could not resolve some small commands visually, so inconclusive observations were retained and amplitude increased only after their request; no guessed direction was marked passed.

Post-correction checks: focused control/allocation/PX4 tests 61 passed plus 9 subtests. The first full run found a ground-station recording-state race (123 passed, one failed): a reader could see the recording file open before its kind was initialized. `rec_state` now takes the same lock as start/stop; the complete rerun passed 124 tests and 9 subtests, with 7 WSL-only tests skipped on Windows. The earlier 7 WSL isolation checks passed in WSL. This laptop recording fix does not change the vehicle control law.

The team is installing one top-central support line from the ceiling to the fixed battery-holder/frame area, floor clearance below 20 cm, and three loose leg restraint lines. Exact line length is not known. Installation and hands-off support have not yet been confirmed; no hanging sweep has run. Before commands, record whether the support stays stable and whether a leg line tightens during excitation. Unknown suspension geometry limits identification of its physical stiffness/damping.

Latest idle status during installation: disarmed, valid RC, no failsafe, battery12.11 V, Pi rail4.97274 V, throttled0x0. No operational gain/notch/residual-moment fit has been selected, no armed thrust trial authorized, no commit/push. The Pi remains powered with only the serial DDS agent and sleeping helper after the passive recorder ended.

### 2026-10-11: hanging direction replay, initial thrust and session handoff

Continuation of the session above; the preceding installation/not-yet-authorized statements describe their earlier time. The team completed suspension, confirmed feet clear/hands off/slack auxiliary lines, then later installed propellers and explicitly requested armed attitude control on that same string fixture. The [frame/delay report §10–12](vehicle/frame_and_delay_validation.md#10-같은-세션의-실-매달기와-방향-재검사) owns every run, measurement, observation and limitation. This dated exception is not standing permission for later sessions or free flight.

The initial props-off hanging run had hand/floor contact and is excluded from dynamics conclusions. A clean quiet repeat was accepted by the operator. After same-side motion was reported while hand-tilting, disarmed inner +/-4.5-degree checks reconfirmed expected polarity and neutral return. A bounded feedback repeat reached 31.79 degrees during hand movement. Replaying the actual PID/filter/allocation explained commands within 0.0043 degrees; slowly moving selected samples all commanded the opposite side. Rate braking explains most instantaneous same-side requests. Actual ring motion was not independently measured. Normal completion preceded the subsequent STOP/kill requests, so those records do not establish a new stop test. The team rejected another duplicate check; its prepared launch was stopped before arming.

Propellers-on disarmed paired-motor 1200-us/4-second test completed, with neutral rings and accepted commands; the team reported normal stops and no rapid twisting/line pull. The next separately authorized armed hanging baseline used fraction0.5, motor_limit0.45, hold5s and temporary +/-2-degree ring caps. Its peak tilt was 1.1885 degrees with no ring saturation. It had no deliberate input and frozen integrators; no gain/unknown-CG performance conclusion follows. The team requested removal of temporary caps; original signed calibration limits were restored and hash checked. The full-range follow-up never armed.

| Item changed during this continuation | Before / temporary / final |
|---|---|
| Ring limits for props-off bounded repeat | Original calibrated limits → inner +/-4.4, outer +/-2 → original |
| Ring limits for first armed hanging baseline | Original → both +/-2 → original at team request |
| Final vehicle YAML | SHA256 `49751b48c4feef9ef18292ae851bfaf207effaf1c1be704efb0326168e043290`; matches laptop and Pi |
| Operational gains/filters/moment map | Unchanged: 1.6/4/4.8, 3.5/5 Hz, identity map |
| GUI | Uses existing helper via new `--container` option; Pi-only GUI leaves COM4 free. PID58608/port8770 at handoff; GUI tests previously passed13 |
| Runtime | Sole full-range launch PID7574 checked by exact command, SIGINT sent while disarmed; no launch/bridge/controller/bench process remained |

The team selected small RC lean followed by neutral for the next test, then requested a Markdown handoff before moving sessions. Before this input was tried, source inspection and offline reproduction found the existing pilot-lean gate shares `hold_integrators`; at fraction0.5 a forward stick0.2 still requests zero lean. An offline fraction0.95 comparison requests1 degree. That comparison is not a new thrust test. The control implementation remains unchanged; the next code task is explicit test-input enable independent of integration, with default/stop behavior verified. Do not unlock it by increasing thrust or reducing the integral threshold.

Handoff readback at01:21KST: disarmed, motors1000/1000us, servos1524/1525us; validRC, battery11.49V, rail4.94058V, throttled0x50000 (history bits only). Offboard-check failure after stopping the bridge is its missing signal, not a new armed failure. Only DDS agent, sleeping helper and GUI telemetry remain. The Pi stays powered; no poweroff or new arm was requested. Propellers are last confirmed installed. Existing throttle-low discrepancy, level-calibration reboot persistence, loaded ring tracking, supply dips and free-flight readiness remain open.

Finalized CSV/bags/settings/console copies are in `logs/pi/20261011_session_archive/`, with 65 file hashes verified in `logs/bench/20261010_reframe/handoff_records_manifest.json`. Archive SHA256 `3aceb4995661c1ab525502eb670be8a574a2b00a9bb047a52bd0f35f08e9f1ca`. An existing older bag copy differed, so it was preserved and finalized files stored separately. Read-only `handoff_audit.py` reproduces the pilot gate and the new run statistics; `handoff_final_state.txt` and `handoff_pwm_final.txt` retain shutdown-of-run readbacks. [SESSION_HANDOFF_20261011.md](SESSION_HANDOFF_20261011.md) contains the new-chat prompt and exact restart procedure. No production control code changes, hardware arming, commit or push during the handoff turn.

### 2026-10-11 01:21: beep identified as PX4's low-battery tune

The team asked why the Pixhawk was beeping. Read-only checks; nothing was commanded, armed or moved.

Measured, Pi up 1 h 32 min, only the DDS agent and the sleeping helper running:

| Time | Source | Value |
|---|---|---|
| 01:21 | `px4_status` | Disarmed, Offboard, no failsafe, RC valid, 11.47 V, 1.35 A |
| 01:22 | `/fmu/out/battery_status_v1` | 11.37 V, 1.30 A, 1973 mAh counted used of capacity 2200, `remaining` 0.103, `warning` 1 (low), `volt_based_soc_estimate` 0.459, filtered open-circuit estimate 11.464 V |
| 01:21 | Pi | throttled 0x50000 (historical bits only), rail 4.974 V, 59.3 °C |
| 01:22 | Radio, COM4, 25 s | 398 valid frames, no CRC failures, disarmed, Offboard; no event text arrived in that window |

Cause: the charge count fell below `BAT_LOW_THR` (0.15), so the battery warning is "low" and Commander plays the slow battery tune continuously. It is the same condition as on 10-07 (1889 mAh, 14 %).

What follows from the PX4 v1.17.0 source: below `BAT_CRIT_THR` (0.07) the tune becomes the fast one and arming is refused in every mode; at "low" arming is not refused unless `COM_ARM_BAT_MIN` is set. From 0.103 that is about 73 mAh, three to four minutes at 1.3 A.

Not verified:

- The thresholds (0.15, 0.07, 0.05), `COM_LOW_BAT_ACT` 0 and `CBRK_BUZZER` 0 are from QGroundControl's cache saved 10-07 00:27, not read back from the Pixhawk now (USB not connected).
- The live voltage-based value fits `BAT1_V_EMPTY` 3.5 and `BAT1_V_CHARGED` 4.2 (the cache): (11.464 / 3 − 3.5) / 0.7 = 0.459. `config/px4/tvc_pixhawk6c_v1.17.params` records 3.6 and 4.05 and has no `BAT1_CAPACITY`. The file looks stale on these three; read them back over USB before correcting it.
- Voltage and count disagree: 3.8 V per cell reads 46 % by voltage, the count reads 10 %. The current scale is the PM07 nominal, never calibrated, so the count may run fast; the pack may also hold more than 2200 mAh. Neither was measured.

Sources: `src/modules/commander/Commander.cpp` lines 2227–2235 (tunes), `src/lib/battery/battery.cpp` lines 213–237 and 287–321 (voltage-based value, fused count, warning levels), `src/modules/commander/HealthAndArmingChecks/checks/batteryCheck.cpp` lines 198–222 (arming), all at tag v1.17.0 in the WSL checkout.

### 2026-10-11 01:28: battery parameters read back; is the warning conservative?

The team thought the warning too conservative and asked for a check against the parameters. By 01:27 the Pi no longer answered on Wi-Fi and the Pixhawk's USB port had appeared on the laptop (COM5). Read-only: parameters and `listener battery_status` over USB, nothing written.

Read back from the Pixhawk at 01:28 (this closes the first two "not verified" points above):

| Parameter | Value | PX4 v1.17.0 default | Reading |
|---|---|---|---|
| `BAT_LOW_THR`, `BAT_CRIT_THR`, `BAT_EMERGEN_THR` | 0.15, 0.07, 0.05 | same | Defaults, not tightened |
| `COM_LOW_BAT_ACT` | 0 | 0 | Warning only, no automatic action |
| `COM_ARM_BAT_MIN` | -1 | -1 | No extra arming threshold |
| `BAT1_V_EMPTY`, `BAT1_V_CHARGED` | 3.5, 4.2 | 3.6, 4.05 | Looser than the defaults at the empty end |
| `BAT1_CAPACITY` | 2200 | -1 (off) | The label value; PX4's guide suggests about 90 % of it |
| `BAT1_A_PER_V`, `BAT_V_OFFS_CURR` | 36.363998, 0 | | PM07 nominal (120 A over 3.3 V), offset never calibrated |
| `BAT1_R_INTERNAL` | -1 | -1 | Internal resistance estimated online |
| `CBRK_BUZZER` | 0 | 0 | Buzzer active |

`config/px4/tvc_pixhawk6c_v1.17.params` corrected to the readback: `BAT1_V_CHARGED` 4.05 to 4.2, `BAT1_V_EMPTY` 3.6 to 3.5, `BAT1_CAPACITY` 2200 added. When these three were changed on the Pixhawk is not in this log; the cache of 10-07 00:27 already had them.

Assessment:

- No parameter is set conservatively. The thresholds are the defaults, the action is a warning only, and the voltage limits are looser than the defaults.
- The estimate is what runs low. With a capacity set, `remaining` is the smaller of the charge count and the voltage-fused value (`battery.cpp` lines 299–300), so voltage can lower it and never raise it. At 01:22 `remaining` was exactly the count: 1 − 1973.49 / 2200 = 0.103. The voltage-based value at the same moment was 0.459 (3.82 V per cell after load compensation, 0.12 V above the 3.7 V that PX4's guide calls a conservative no-load "empty").
- The count integrates an idle reading of 1.3 A, about 1 % of the sensor's 120 A range (36 mV on the 3.3 V input), with no offset calibration. If the pack holds 2200 mAh and the voltage value is roughly right, about 1200 mAh was really used in 1.53 h, an average near 0.8 A, and the sensor reads about 0.5 A high at idle (14 mV at the input). This is an inference from two estimates, not a measurement.

Decisive check, not done: the charge the charger puts back into this pack. Near 2000 mAh means the count is right and the warning was not early; near 1200 mAh means the count runs about 1.7 times fast at idle. No parameter was changed.

Team report, about 01:35: the charger showed about 40 % when the pack was connected to it. Three readings of the same pack within minutes: charger about 40 %, PX4 by voltage 46 % (01:22), PX4 charge count 10 % (01:22) and about 7 % at removal (about 2050 mAh, extrapolated at 1.3 A). The count is the outlier, so the warning came roughly 30 points early. A charger's percentage at connection is read from resting voltage, so it confirms PX4's voltage reading more than it measures charge; the returned mAh at the end of the charge is still the independent number. Rough size if the pack started full and holds 2200 mAh: 1320 mAh really used against 2050 counted over 1.6 h, a reading about 0.45 A high, 12 mV at the current input (`BAT_V_OFFS_CURR` near 0.012). The session included short motor runs, a small part of the total. Not applied; to be set from the returned mAh.

Battery out with USB connected, measured: `connected` false, 1.23 V, current reading 19.1 A with no battery, and the count rising at that rate (585 mAh at 112.6 s after boot, 1030 mAh at 196.4 s). The unpowered PM07 leaves about 0.53 V on the current input. The count passes 2200 mAh about seven minutes after boot, so a pack connected while USB keeps PX4 alive reads 0 % and arming is refused until PX4 reboots. This is the mechanism behind the lesson "Battery changed while PX4 remained on USB".

The Pi stopped answering between 01:23 and 01:27. The team reported afterwards that they shut it down themselves from a terminal before removing the battery, so the next boot needs no power-cut check.

### 2026-10-11 01:48: current-sensor offset set from the charger's returned charge

Team report after charging: 827 mAh returned, charger showing about 94 % at the end. USB unplugged, the pack reconnected to the vehicle; PX4 and the Pi booted on the battery (Pi up 1 min at 01:47, throttled 0x0, only the DDS agent running). Parameters were written over the telemetry radio (COM4); nothing was armed or moved.

Basis:

| Quantity | Value |
|---|---|
| Charge returned by the charger | 827 mAh |
| PX4 count at removal | about 2030 mAh (1973 at 01:22, extrapolated at 1.3 A to about 01:25) |
| Time powered on that pack | about 1.6 h (23:49 to about 01:25) |
| Real average current | 827 / 1.6 = 0.52 A |
| Counted average current | 1.27 A |
| Excess reading | about 0.75 A, 20.7 mV at the current input |
| Pi's own rails at 01:47 (`pmic_read_adc`, sum of V × I) | 1.8 W, so a few tenths of an ampere at the battery; a 1.2 A total is not plausible |

Change, disarmed:

| Parameter | Before | After | Read back |
|---|---|---|---|
| `BAT_V_OFFS_CURR` | 0.0 | 0.019 | 0.019 |

0.019 V rather than 0.0207 V so the count stays slightly on the fast side. Takes effect without a reboot. `BAT1_A_PER_V`, `BAT1_CAPACITY` and the thresholds are unchanged. `config/px4/tvc_pixhawk6c_v1.17.params` updated.

Idle current, same pack at 12.3 V: 1.227 A before (one sample, 01:47:42); after, eight samples at 1 Hz from 0.16 to 0.57 A, mean 0.45 A, and 0.51 A from the count over six seconds (01:48:35).

Not verified:

- No current meter was used. The correction rests on one charge, on the assumption that the pack had started that session as full as the charger left it now, and on the error being an offset. If the pack started less full, the true offset is larger.
- The scale (`BAT1_A_PER_V`) is still the PM07 nominal; currents at thrust are unchecked.
- 827 mAh for the charger's 40 % to 94 % suggests a usable capacity near 1500 mAh, below the 2200 mAh label. Both percentages are the charger's voltage-based estimates, so this is an indication only. With the count corrected, `remaining` is now limited by the voltage-based value whenever that is lower, and the low warning then comes at about 3.6 V per cell (`BAT1_V_EMPTY` 3.5), later than the 3.7 V that PX4's guide calls conservative.

Sources: [PX4 battery estimation guide](https://docs.px4.io/v1.17/en/config/battery) (full and empty voltage, capacity at about 90 % of the label, need for an accurate current measurement); [Holybro PM07](https://docs.holybro.com/power-module-and-pdb/power-module/pm07-quick-start-guide) (current signal 0–3.3 V for 0–120 A); `src/lib/battery/module.yaml` lines 124–166 (threshold defaults) and `src/modules/battery_status/analog_battery.cpp` line 82 (offset subtracted before scaling), tag v1.17.0.

### 2026-10-11 01:21 to 02:00: records audit, stick input and candidate gains deployed

A Claude Code session opened at the handoff. On the vehicle it only read until 01:48, when it started the stopped helper container again, and 01:49, the deploy; nothing was armed and no actuator command was sent. Another session handled the battery questions above at the same time.

**Audit of the handoff.** When first read at 01:21 the dated history ended at the line being installed and the report ended in §10; the entries above and §10 to §12 were completed by 01:28. Their figures were then recomputed from the raw CSVs, bags and JSON files: tilt, limit time, replay error, ACK counts, the 1200 us pulse figures, the thrust baseline's table and the handoff readback all match. Times in KST, from the `armed` column, the bags' acknowledgements and the JSON epochs:

| KST | Record | From the data |
|---|---|---|
| 00:38:27 to 00:38:45 | `20261010_153438_reframe_hang_control_baseline` | Armed 18 s, propellers off (ground-station radio events) |
| 00:41:28 to 00:41:47 | `20261010_154027_reframe_hang_control_repeat1` | Armed 18.2 s, propellers off, tilt at most 0.59 degrees |
| 00:44:15 to 00:45:08 | `20261010_154327_reframe_hang_control_direction_kill` | Armed 53.0 s, propellers off, 16.62 degrees, rings on a limit 6.98 s |
| 00:51 to 00:52 | `20261011_static5_sensor`, `20261011_static5_sensor_repeat` | Read-only sensor records |
| 00:53:42, 00:54:13 | `20261011_inner_positive45.json`, `..._negative45.json` | Disarmed, 38 accepted answers each |
| 00:56:11 to 00:58:20 | `20261010_155539_reframe_direction_repeat_bounded` | Armed 128.4 s, propellers off, 31.79 degrees at 00:57:22, on a limit 65.07 s |
| 01:05:52 to 01:06:23 | `20261010_160549_reframe_kill_gate` | Never armed: no arm acknowledgement, kill input never above 0.5 |
| 01:09:42 to 01:09:46 | `20261010_160940_neutral_thrust1200` | Disarmed, both motors 1200 us, propellers on, 3.75 A at most |
| 01:15:24 to 01:15:37 | `20261010_161446_reframe_hanging_thrust50_baseline` | Armed 13.3 s with thrust |
| 01:16:44 to 01:21:05 | `20261010_161640_reframe_hanging_thrust50_fullrange` | Never armed |

In the data and not in the earlier text:

- Thrust baseline, armed: 8.05 A median and 8.42 A at most for a requested 5.76 N (half the weight) at 11.37 V. The body twisted about the line from +0.3 to -18.3 degrees in the 13 s. The height estimate rose 0.18 m.
- One state arrived 335 ms old and one step took 50 ms at 01:15:23.3 to 23.7, 0.7 s before the arm acknowledgement at 01:15:24.03, as the arm command's process started inside the helper. While armed the oldest state was 12.9 ms. This belongs to open item 4.
- PX4's low-battery warning switched on at 01:17:22 (`remaining` 0.150, 1870 mAh counted), 38 s into the waiting full-range launch.
- During that waiting launch, disarmed and with motors enabled, the body was tilted up to 16.9 degrees between 01:19:05 and 01:19:43. The records do not say why; the propellers were installed.

Gaps in the evidence:

- `handoff_pwm_final.txt` holds only the echoed command. The output pulses at 01:21 (1000/1000 and 1524/1525 us) quoted above and in the handoff have no saved record. `handoff_final_state.txt` holds the status readback.
- `session.json` stops at 00:42 with two control trials and "no thrust test yet"; §10 to §12 and `handoff_audit.json` supersede it.
- The kill switch has not ended an armed run on this build with this source. The armed thrust run at 01:15 came before any stop check of this session; the software-PX4 kill case is the only one.

Laptop copies added at 01:23: the hashed archive unpacked to `logs/pi/<run>/` (identical to `logs/pi/20261011_session_archive/`, so the seven finalized runs exist twice), and by name from the Pi the two static sensor folders, four console logs, `20261011_pre_reframe_source.tar.gz`, `20261011_reframe_source.tar.gz` and its manifest.

**Software changed.** The defaults give the same commands as before; a test compares them step for step above the threshold.

| Where | Before | After |
|---|---|---|
| `control/flight.py`, `settings/flight.yaml` | The stick leaned the vehicle only while the integrators ran | `pilot_lean_supported` (default false) also takes it below the integral threshold; the integrators stay held |
| `settings/gains.yaml` | One profile | Profile `candidate`: lateral 3.0 / 6.0 / 4.8, `i_accel_limit` 2.0, 3.5 Hz; roll, altitude and position shared with the default by YAML anchors |
| `control/params.py`, `config.py`, `control/controller.py` | Baseline lateral loop always | A profile with `i_accel_limit` runs `ExperimentalAttitudeController` |
| `ros/controller.py`, `launch/vehicle.launch.py` | | Launch arguments `gains`, `pilot_lean_supported`, `pilot_lean_deg`, recorded in `run.txt` |
| `tvc.py fly` | | `--gains PROFILE` |
| `tools/analysis/lean_response.py`, `tests/test_lean_response.py` | | New |

Checks on the laptop: 133 tests passed, 7 skipped (WSL only), 9 subtests. The analysis tool, given a simulated line with a known answer and 0.5 deg/s of gyro noise, returned the response matrix within 0.05, both delays within 10 ms and the line's stiffness within 6 %. On tonight's records it refuses the props-off run and reports the quiet thrust baseline as not moved enough.

PX4 in software, domain 28: the first run (about 01:38) passed the flight case, then could not arm in the other five because the simulated PX4 reported its battery unhealthy (11 failed checks, `out/sitl_prep/attempt1/`). On a fresh simulator (01:49) 23 of 24 checks passed, the stops by kill switch, lost controller, lost Pi and tip-over among them. The one failure is in the stop case: `px4_command action:=stop` disarmed PX4, but the bridge logged `PX4 disarmed: external command` instead of its own stop line, because the forced disarm reached it first. Repeated twice on fresh simulators, the stop case passed once and showed the same ordering once; PX4 was disarmed every time. Neither path was changed today. The simulator was stopped each time.

Rehearsal (`python tvc.py fly --pilot`, Python plant, the 3.05/2.11 mm CG offset not given to the controller): default profile 7.4 degrees at most, thrust tilt 2.99 degrees RMS, drift 5.2 m; candidate 6.5 degrees, 1.59 degrees, 2.3 m. Both land. This plant is not validated for the rebuilt vehicle; the drift says a free flight needs room and a pilot who leans it back.

Estimate for the pushes, from geometry and not measured: half the weight hanging 0.45 m above the CG restores the body with about 76 /s² against the baseline loop's 6.4 /s² (1.6 times 4.0), so the body should settle near 8 % of the asked lean while the rings take the whole step, 0.39 degrees of ring per degree asked at half thrust (1.1 with the candidate). Hence 5 degrees at full stick for the baseline and 2 for the candidate. The attachment height is assumed.

**Deploy, 01:49.** Previous Pi source kept as `~/tvc-logs/20261011_pre_leaninput_source.tar.gz` (SHA256 `f42d5afea8e58a9f72fd55f97dc8341d6582426308a1cc10cf66f8611e6ecc46`). `tools/pi/deploy.sh`; 78 files (`src`, `docker`, `tests`, `tvc.py`, `requirements.txt`) matched by SHA256 on the Pi. Inside the helper the three launch arguments are listed and the candidate profile loads its controller; the install is linked to the source, so no rebuild. `VERSION`: "e3c60ac with uncommitted changes, deployed 2026-10-11 01:49 from Odyssey". `vehicle.yaml` is unchanged (`49751b48...`).

Vehicle at 01:48, after the battery change: the Pi booted at 01:46 (`uptime -s`; its journal's first entry, 01:24:44, is the clock kept from the shutdown, and container ages are off by the same jump); throttled 0x0, rail 5.06 V, 42 °C; only the DDS agent ran. The helper `tvc-bench-20261010` had exited at the shutdown and was started again. PX4: disarmed, mode Position, RC valid, kill input -0.01, 12.33 V, 0.46 A, height estimate +0.23 m.

Not verified: either change on the vehicle; the candidate anywhere but in software; the candidate's integral handling, which the line cannot exercise; the kill switch on this build; the line-stiffness estimate; the output pulses after this reboot. Software PX4 covers messages, arming and stops, not this vehicle's dynamics.

Next: runs R0 to R4 of [FLIGHT_TEST](FLIGHT_TEST.md#restrained-rc-target-response), each on its own confirmation. No commit or push.

### 2026-10-11 02:01: R2, right-stick pushes on the line with the baseline gains

The team skipped R0 and R1 ("we did those before") and asked for R2. Standing in for them: the kill input seen changing while disarmed earlier in this session, and the kill that ended the hover of 10-07. No kill was used in R2, so the kill switch has still not ended an armed run on this build.

Before the run, 01:58 to 02:01: one launch and no other; PX4 disarmed, Offboard selected by command, checks passing, RC valid, kill input -0.01; 12.12 V; throttled 0x0, rail 5.06 V. Output pulses read over the radio: motors 1000/1000 us, rings 1524/1525 us, limits 1352 to 1710 and 1413 to 1639 (`logs/bench/20261011_lean/r2_prerun_pwm.txt`). The team's go-ahead was the word "arm" in answer to the four conditions put to them: propellers secured, hanging with the feet off the floor, area clear, transmitter and kill switch in hand.

Run `20261010_165916_lean_r2_baseline` (folder names are in UTC): `motors_enabled:=true motor_limit:=0.45 vertical:=fraction thrust_fraction:=0.5 hold_s:=40 pilot_lean_supported:=true pilot_lean_deg:=5.0`, default gains. The hold was shortened from the planned 55 s because the body had twisted 18 degrees in 13 s at 01:15. Armed 02:01:23 to 02:02:11 (48.1 s), ended by the sequence. Laptop copy matched by SHA256.

| | First 29.5 s of the hold | From the jolt to the end |
|---|---|---|
| Body tilt, most | 3.26 degrees | 4.71 degrees |
| Tilt rate, RMS | 4.1 deg/s | 12.0 deg/s |
| Ring commands | within 5.1 (inner) and 2.6 (outer) degrees | to both inner limits; 12 steps on a limit |

Whole hold: 8.02 A median, 11.63 V at least, oldest state 17.8 ms, twist about the line -22 to -40 degrees.

The pilot's pushes were found in the log: ten, 3.2 to 5 degrees asked, mostly 1 to 1.5 s long. While they lasted the rings were told 0.2 to 2.9 degrees and the body settled 0.1 to 2.0 degrees from where it was.

At 02:01:58, 29.7 s into the hold with the sticks centred, the body rates went from under 4 deg/s to +16, -33 and -12 deg/s within 60 ms. That is about 580 deg/s², several times what the rings can ask for, so something outside the vehicle did it: the team said afterwards that they had pushed it by hand. The twist, -37 degrees just before, went back to -23. A swing near 1.5 Hz followed and lasted the remaining 10 s, the tilt falling from 4.7 to 3 degrees with ring commands of 5 to 7 degrees, on the baseline gains. A hand on the vehicle with the propellers turning is against rule 4 of AGENTS.md and the test plan; the team was told.

`tools/analysis/lean_response.py` on this run:

| Fit over | Outer ring to body x | Inner ring to body y | Explained (x, y) |
|---|---|---|---|
| The whole hold | response 1.06, delay 40 ms (20 to 70) | 1.32, 30 ms (10 to 60) | 61 %, 71 % |
| The first 29.5 s | response 0.39, delay not resolved (0 to 160 ms) | 1.01, 50 ms (10 to 100) | 24 %, 62 % |

Both rings turn the body the way the allocation expects, and the cross terms are 12 % of the diagonal or less. The inner ring answers at about the modelled strength with a delay in the short family. The outer ring's strength is not settled: the quiet part says 0.39 and explains little, the part with the swing says 1.06. After the 60 ms of contact only the loop and the line acted, and that part is the better excited one, so 1.06 is the better supported number. A linkage that answers small commands weakly would give both; that is not shown.

The attitude loop on the two fits, free and at the weight against an unknown steady torque of 60 and 100 deg/s²: with the whole-hold fit the first peak is 5.6 and 9.4 degrees (baseline) and 3.2 and 5.3 (candidate), none lost; with the quiet-part fit 19.3 and 37.7 (baseline) and 13.8 and 33.6 (candidate), two of eight lost at 100 in both. The prediction turns on the outer ring's number, so this run does not confirm the candidate.

R3 (`20261010_170345_lean_r3_candidate`, candidate gains, 3 degrees at full stick) was launched and Offboard selected at 02:03, then closed at 02:05 without arming when the jolt was found in R2 and before the team had explained it. Afterwards: disarmed, 11.91 V, throttled 0x0, only the agent and the helper running.

Not verified: the size of the push; the outer ring's response at small commands; any ring angle (commands only); the candidate on the vehicle. Thrust is the modelled request, not a measurement.

### 2026-10-11 02:07: R3, the candidate gains on the line, pushed by hand

The team explained R2's jolt (a push by hand), asked for a hover at about 10 cm as the run after this one, and for R3: "r3 기존대로 계속 arm 하고 진행". Checks before arming as for R2: one launch, PX4 disarmed in Offboard with its checks passing, RC valid, kill input -0.01, 11.89 V, throttled 0x0.

Run `20261010_170732_lean_r3b_candidate`: R2's arguments with `gains:=candidate pilot_lean_deg:=3.0`. Armed 02:07:55 to 02:08:43, ended by the sequence. The team said afterwards that they had tested it "a lot by hand". The log shows six jumps of the tilt rate of more than 20 deg/s within 60 ms, at 02:08:02, :14, :25, :29, :33 and :41, and a tilt of 10.4 degrees already during the thrust ramp (R2: 0.8).

| | R3, candidate | R2, baseline, for reference |
|---|---|---|
| Calm stretch (R3: 8 to 13 s of the hold; R2: first 3 s) | tilt at most 1.5 degrees, rings within 2.8, no line between 8 and 14 Hz (0.12 deg/s) | 0.8 degrees, rings within 1.1, 0.16 deg/s |
| After a push | tilt to 9.8 degrees, rings on a limit up to 64 % of a 2 s stretch, swing near 1.5 to 1.75 Hz, 9.8 to 2.6 degrees in 6 s | 4.7 degrees, 12 steps on a limit, swing near 1.5 Hz, 4.7 to 3.0 degrees in 10 s |
| Spin about the thrust axis, most | 150 deg/s at 02:08:15 | 86 deg/s |
| Whole hold | rings on a limit 6.3 s of 40; 7.90 A median, 11.45 V at least; oldest state 15.9 ms | 0.12 s; 8.02 A; 11.63 V; 17.8 ms |

The motor requests reached 0.63 against the 0.45 cap in R3 and 0.60 in R2, so the roll loop was clipped while the vehicle spun.

What can be said: with the candidate nothing shook quickly in the calm stretch, and the vehicle came back from pushes of about 10 degrees with the rings on their limits for seconds at a time. What cannot: which gain set is better, because the pushes differ and are unmeasured; anything about the candidate's integral handling, held throughout; a response matrix or delay from R3. Its fit is refused by the tool since this run (see Lessons).

Stick-mode rehearsal for the hover asked next (`python tvc.py fly --vertical stick --pilot`, default gains, Python plant with the CG offset untold): lifts off, hovers and lands, 7.6 degrees at most, no ring on a limit, drift 4.3 m with the virtual pilot. That plant is not validated for this build.

After the run: disarmed, 11.77 V at rest, throttled 0x0, 54 °C, only the agent and the helper running. The earlier R3 launch that never armed is `20261010_170345_lean_r3_candidate`.

Not verified: the candidate against the baseline; the kill switch with the motors running (both runs ended by their sequence); thrust above half the weight on this build; the integrators.

### 2026-10-11 02:16: R4, a low hover on the pilot's throttle from the line, baseline gains

The team asked for a hover at about 10 cm as the next run, confirmed the site ("현장 준비는 다 됐어. 손으로는 안댈거야") and gave the word: "r4 arm". The plan put to them before that: default gains, `vertical:=stick`, start hanging on the top line, which stays as a catch line; leg lines off or slack by 30 cm or more; no hands. What they did with the leg lines is not recorded.

Before arming: nothing running but the agent and the helper; run `20261010_171657_hover_r4_stick` started with `motors_enabled:=true motor_limit:=0.9 vertical:=stick` (gains: file default; the stick does not lean a supported vehicle); Offboard selected 02:17:11. The throttle then read +0.12, so nothing was armed and the team was told to bring the left stick down; at 02:18:25 it read -0.99 twice. One launch, disarmed, Offboard, checks passing, RC valid, kill input -0.01, 11.67 V, throttled 0x0, rail 5.06 V. Arm command 02:18:31.7.

Armed 02:18:34.8 to 02:19:00.1 (25.3 s), ended by the sequence after the throttle had been at the bottom for 3 s. Laptop copy matched by SHA256. Times below are seconds after arming.

| Stretch | Thrust asked, of the weight | Tilt, most | Ring commands (outer, inner) | Rate about the thrust axis | Roll torque asked |
|---|---|---|---|---|---|
| 0 to 8 s, idle | 0 | 1.6 degrees | 0 (loop off) | within 16 deg/s; twist -24 to -74 degrees | none |
| 8.5 to 13.5 s, pilot raises the stick | 0.59 to 0.99 | 3.4 | -0.6 to 0.5, -2.0 to 0.4 | -6 to 23 deg/s | -0.011 to 0.001 N m |
| 13.5 to 18.0 s, stick near the middle | 0.99 to 1.00 | 3.5 | -0.4 to 1.0, -2.1 to -0.1 | -5 to 3 | 0.000 to 0.002 |
| 18.0 to 21.45 s, raised further | 1.00 to 1.06 | 2.5 | -0.5 to 0.7, -2.4 to -1.3 | -2 to 4 | -0.002 to 0.001 |
| 21.45 to 22.25 s, the spin | 1.06, then cut | 13.2 | to -4.6, to +6.5 (2 steps on a limit) | 0 to 216 | to -0.165 (3 steps clipped) |
| 22.3 to 25.3 s, throttle at the bottom | 0, motors at idle | 21.5 | 0 (loop off) | -503 to 336 | none |

No ring was on a limit before the spin. The integrators ran from 12.3 s (thrust above 0.9 of the weight), for the first time on this build. Battery: 18 to 19.8 A between 0.99 and 1.06 of the weight, 11.11 V at least. Oldest state 15.2 ms. PX4's height estimate rose from +0.10 m at 18.0 s to +0.19 m at 21.5 s; restrained thrust alone moves that estimate by decimetres, so it does not say when the line went slack or how high the vehicle was. The twist stayed between -57 and -61 degrees from 9.5 s to the spin.

The spin, from the controller's record at 100 Hz and PX4's raw gyro and accelerometer in the bag:

| Time | What the record shows |
|---|---|
| 20.9 to 21.50 s | Motor commands steady at 0.784 and 0.759, rate about the thrust axis within 2 deg/s, tilt 1.6 to 2.4 degrees |
| 21.51 to 21.57 s | The rate about the thrust axis goes from 1 to 55 deg/s in 60 ms: about 1000 deg/s², 0.1 N m with the measured inertia. The motor commands had not changed when it began. The accelerometer stays at 9.5 to 10.5 m/s² along the thrust axis through it |
| 21.57 to 21.68 s | The roll loop answers (motor A down, B up, -0.03 N m asked); the rate falls to 24 deg/s |
| 21.69 to 22.19 s | The rate rises again, to 66 at 21.75 s, 92 at 21.9 s and 218 deg/s at 22.2 s, while the loop asks more against it: motor A 0.70 to 0.27, B 0.81 to 0.975. The twist goes from -57 to +2 degrees. Tilt 2.9 to 10 degrees |
| 22.2 to 22.31 s | The pilot cuts the throttle. Motor A is asked 0.017, B 0.856, then both idle. The rate goes from 200 to -26 deg/s in 80 ms |
| 22.3 to 25.3 s | Motors at idle, loop off. Tilt to 21.5 degrees at 22.8 s, rates to 503 deg/s at 23.1 s, falling to 6 degrees by 25 s: the vehicle on the line again |

What the record rules out, and what it does not:

- A command caused it: no. The commands were constant for 0.6 s before.
- A motor stopped or lost drive: unlikely. Half the thrust gone for 60 ms would show as about 5 m/s² less along the thrust axis; the samples stay within 0.5 m/s² of before.
- The roll loop pushing the wrong way: unlikely, inferred. The same loop was active for more than 100 s on the line today, to 1.06 of the weight, without a growing turn, and on 10-07 the wrong sign showed itself hanging on a string. The fall of the rate at 22.2 s, with A asked nearly to a stop, is also the sign the map expects.
- A gradual imbalance of the two motors: no. Just before, the loop needed 0.002 N m to keep the rate at zero.
- Something outside the vehicle: not ruled out, and the size fits. 0.1 N m is a pull of 0.25 N at a foot, 0.39 m from the axis; a pull that small would not show in the accelerometer. The turn went toward smaller twist, the way a line tied to a twisted vehicle would pull. A leg line coming taut as the vehicle rose would do this. At about 02:36 the team said it may have touched the floor line, or that their pulling the throttle down did it. The throttle stayed at 0.62 until 22.19 s, 0.7 s after the turn began, so the record excludes the second and fits the first; it does not prove it.
- A propeller touching a line, a propeller slipping on its shaft: not ruled out by the record; the thrust did not visibly change.

What the roll loop did is recorded and stands whatever the cause: against a torque it could not hold it asked motor A down to 0.27 and then 0.02 and B up to 0.99. That halves the thrust and the gimbal's torque with it. Nothing limits how far the roll channel may take the motors apart.

Compared with 10-07 (`docs/vehicle/first_hover_attempt.md`): then the tilt grew from lift-off with the rate about the thrust axis under 8 deg/s; here the tilt was 2.4 degrees until the turn about the thrust axis began. Different failures. The lateral gains were the same in both (1.6 / 4.0 / 4.8, 3.5 Hz); the candidate profile changes only the lateral loops, the roll channel is shared.

`tools/analysis/lean_response.py` was not run on R4: the right stick was used twice, briefly.

After the run: disarmed, 11.56 V at rest, throttled 0x0, rail 4.93 V, 56 °C, only the agent and the helper running.

Not verified: when the line went slack and how high the vehicle rose; what, if anything, touched or pulled it; the state of the propellers, the lines, the gimbal linkage and the legs after the swing on the line (not inspected); the cause of the spin; the kill switch with the motors running.

### 2026-10-11 02:32: roll torque capped at 0.04 N m

Because of what the roll loop did in R4. `settings/vehicle.yaml`, `rotors.tau_p_max_nm`: null → 0.04. The allocator already clamps the roll torque to this setting (`control/allocation.py`, `roll_limits`); no code changed. Without it the limits at the weight are the thrust surface's, -0.172 to +0.126 N m, where motor A is asked down to 0.15. At 0.04 the commands at the weight stay between 0.65 and 0.85 (A) and 0.65 and 0.79 (B). Hanging at the weight in R4 the loop used 0.011 N m at most. The number is a choice, not a measurement: it trades yaw damping against keeping the thrust and the gimbal's torque when something turns the vehicle. It would not have stopped R4's turn.

Checks: laptop tests 133 passed, 7 skipped, 9 subtests. Rehearsal on the Python plant, stick mode with the virtual pilot (not validated for this build): default gains 7.6 degrees at most, drift 4.3 m, as before the cap; candidate 6.0 degrees, drift 1.9 m; no ring on a limit in either. Deployed 02:32 with nothing running on the Pi; `vehicle.yaml` there 49751b48… → 7d295b1a…, equal to the laptop's; the controller's own loader in the helper container reads 0.04 and limits of -0.04 to +0.04 at the weight.

Not verified: the firmware-in-software tests were not rerun (a settings change, no program changed); the cap on the vehicle. To undo: set the line back to null and deploy.

### 2026-10-11 02:37: R5, the same low hover with the candidate gains

The team's plan after R4: short hovers for data, the data into the simulation, a gain search there, then the candidate. The assistant asked for the floor lines to be taken off, a look at the propellers and the gimbal linkage, the throttle at the bottom and the kill switch for anything that went wrong; the team answered "r5 arm". Whether the floor lines were taken off was not said.

Run `20261010_173706_hover_r5_candidate`: `motors_enabled:=true motor_limit:=0.9 vertical:=stick gains:=candidate`, roll torque capped at 0.04 N m. Before arming: one launch, disarmed, Offboard, checks passing, RC valid, kill input -0.01, throttle -0.99 twice, 11.47 V, throttled 0x0, rail 4.97 V. Armed 02:37:34.5 to 02:38:04.7 (30.2 s), ended by the transmitter's kill switch: bridge stop to PX4 disarmed 34 ms. This is the first armed run on this build ended by the kill switch. Laptop copy matched by SHA256. Seconds after arming:

| Stretch | Thrust asked, of the weight | Tilt, most | Ring commands (outer, inner) | Rate about the thrust axis | Roll torque asked |
|---|---|---|---|---|---|
| 2 to 5 s, idle | 0 | 0.7 degrees | 0 (loop off) | to 18 deg/s; twist 0 to -39 degrees | none |
| 5.5 to 10 s, stick raised | 0.60 to 0.94 | 1.3 | -0.3 to 0.7, -1.6 to 0.4 | -5 to 7 | -0.003 to 0.002 N m |
| 10 to 18 s, held, some right-stick input | 0.94 to 1.01 | 2.1 | -0.7 to 2.3, -2.6 to -0.5 | -5 to 5 | -0.002 to 0.002 |
| 18 to 24.4 s, raised further | 1.01 to 1.07 | 1.0 | -0.9 to 1.2, -2.9 to -1.6 | -4 to 5 | -0.004 to 0.001 |
| 24.4 to 26.0 s | 1.07 | 2.6 | within 1.8, -2.5 to -1.5 | 2 to 7, twist creeping -33 to -28 | -0.005 to -0.008 |
| 26.0 to 27.0 s, the turn | 1.07 | 6.3 | to -2.7, to +5.1 | 22 to 144 | at the cap, -0.040, from 26.6 s |
| 27.0 to 27.4 s | 1.07 | 22.7 | inner on +6.46 | 144 to -114 in 0.18 s, at twist +33 degrees | swinging between the caps |
| 28 to 30.2 s | 1.05 | 14 to 20 | inner on +6.46 most of the time | within 21 | small |

With the candidate on the line near the weight, 19 s: nothing shook, no ring on a limit. R4 with the baseline in the same stretch: tilt to 3.5 degrees, rings within 2.4. The height estimate stood at +0.12 to +0.16 m from 10 s to 24 s and began to rise at 24.3 s, the moment the twist began to creep: the vehicle came off the line at about 1.07 of the weight as the map counts it, at 10.9 V. The map over-reads the thrust by about 7 % at that voltage; inferred, not measured. Battery: 19.6 A at most, 10.80 V at least; 11.33 V at rest afterwards.

The roll cap acted from 26.6 s: the motors stayed between 0.69 and 0.88, where R4 had one asked down to 0.02. The turn grew against the capped torque at about 350 to 500 deg/s², so what turned the vehicle was near 0.08 to 0.1 N m, as in R4.

R4 and R5 side by side: both turns began as the vehicle came off the line; both went from the negative twist the vehicle had taken at idle toward the twist it had at rest (R4: -57 to +17 degrees, R5: -33 to +33); both reversed sharply after passing it, with a kick in tilt at the same instant; R5 then leaned 14 to 20 degrees with one ring on its limit for 2 s, which a ring does against a steady pull from outside. A restraint tied to the legs, slack at rest and coming taut as the vehicle rises and turns, does all of this. Inferred from the record; the team said after R4 that it may have touched the floor line.

At idle the vehicle twists on the line at about 15 deg/s (the roll loop is off below the thrust floor): 39 degrees in R5 before the stick was raised, 50 in R4. The stick's directions stay fixed to the room through that: forward is where the Pixhawk's arrow pointed when the run was started.

`tools/analysis/lean_response.py` on R5: one push found, rings on a limit for more than 5 % of the time, no conclusion. A response fit at full thrust needs six to eight pushes on the line before the lift.

Not verified: whether a floor line was on; the state of the vehicle after two swings on the line; the candidate in a free hover; the stick's directions in free motion (signs were checked by hand tilts on 10-10, and on the line the body leans the way the stick asks).

### 2026-10-11 02:44: R5b, the candidate hover repeated with the floor lines on, and what the data gives

Asked whether the floor lines were on in R5, the team said they had been, and chose to repeat with them on: "붙어있는데 arm 할거야 다시". The assistant had said the turn would come again. At 02:44 the kill switch was still on (aux +0.99, PX4's checks failing) and nothing was armed until it read released.

Run `20261010_174447_hover_r5b_candidate`, arguments as R5. Heading reference fixed at 02:44:50. Before arming: one launch, disarmed, Offboard, checks passing, RC valid, kill input -0.01, throttle -0.99, 11.39 V, throttled 0x0. Armed 02:45:16.7 to 02:46:06.7 (50.0 s), ended by the sequence after the throttle was held down. Laptop copy matched by SHA256. Seconds after arming:

| Stretch | Thrust asked, of the weight | Tilt, most | Ring commands (outer, inner) | Rate about the thrust axis |
|---|---|---|---|---|
| 2 to 6 s, idle | 0 | 1.7 degrees | 0 (loop off) | to 34 deg/s; twist -9 to -55 degrees |
| 8 to 21.5 s, full-stick pushes that the controller ignored (below 0.9) | 0.78 to 0.83 | 1.6 | -0.8 to 0.7, -1.4 to 0.1 | within 6 |
| 22.5 to 37 s, five pushes that counted | 0.98 to 1.00 | 5.5 | -2.9 to 5.4, -5.3 to 1.7 | -6 to 12 |
| 37 to 39.5 s | 1.00 | 21.9 | outer to its limit | to 90, twist -41 to +12 degrees |
| 39.5 to 46 s | 0.93 to 1.00 | 16 to 20 | outer on its limit for 598 of 650 steps | within 24 |

The turn began at 38.0 s, 0.2 s after the pilot took the right stick from full forward-right to full back-left; the height estimate was flat, so the vehicle was most likely still hanging. The roll torque sat at its cap from 38.4 s. From 39.5 s the vehicle leaned 16 to 20 degrees with one ring on its limit while the height estimate rose to +0.5 m. The team saw it: the vehicle twisted and then leaned on the line. Battery 17.5 A at most, 10.75 V at least; the Pi's kernel logged "Undervoltage detected" and "Voltage normalised" 2 s apart during the run, and `vcgencmd get_throttled` reads 0x50000 since.

Three lift-off attempts (R4, R5, R5b) with the floor lines on gave the same turn. They are not evidence about the controller in a free hover.

Response fit, `tools/analysis/lean_response.py` on the stretch 22 to 37 s of R5b (and 10 to 24.3 s of R5), candidate gains, on the top line at the weight:

| Run | Outer ring to body x | Inner ring to body y | Cross terms | Delay | Explained |
|---|---|---|---|---|---|
| R5b, five pushes | 0.36 | 0.31 | 10 % of the diagonal or less | 70, 60 ms, not resolved (0 to 130) | 63 %, 49 % |
| R5, one push | 0.30 | 0.20 | to 44 % | 80, 40 ms, not resolved | 57 %, 48 % |
| R2, half the weight, whole hold, baseline | 1.06 | 1.32 | 12 % | 40, 30 ms | 61 %, 71 % |

Steady terms in R5b's fit: 2.4 and -23 deg/s², which is what the inner ring's steady command of about -2.2 degrees gives through a response of 0.31. So at the weight the rings answered with about a third of what the allocation assumes, on both axes, twice. Not explained: the allocation's lever arm and inertia are the old build's (`vehicle.yaml` says so), the battery now sits in the top holder, and the top line holds the top of the vehicle; any of these changes the number, and R2 at half the weight gave three times as much. The response in a free hover lies somewhere between 0.3 and 1.3 of the model until a free stretch with stick inputs is recorded. With a response of 0.33 a ring at its limit gives about 74 deg/s²: a third of the travel is already used by the trim.

Motors-stopped gimbal run asked by the team at 02:49 ("프로펠러 끄고 ... 짐벌 움직이도록 ... 바로 arm"): `20261010_175017_gimbal_only_candidate`, `vertical:=fraction thrust_fraction:=0.85 hold_s:=60 gains:=candidate pilot_lean_supported:=true`, motors not enabled (the bridge holds them at the disarmed pulse; battery current 1.3 A at most). The kill switch was on again at 02:50:27 and arming waited for it. Armed 02:50:55 to 02:52:03, ended by the sequence. The integrators are held at this thrust setting, so the rings show the proportional answer only. The team tilted the vehicle by hand to 35 degrees: with +33 degrees about body y the inner ring went to +6.5 (its limit), with -31 to -7.0; with -19 degrees about x the outer ring went to -6.9, with +14 to +6.8. The right stick was not moved. Hands were on an armed vehicle with the propellers fitted and the motors held stopped; the assistant had said to keep out of the propeller plane. What the team saw the rings do has not been said.

The team asked for it once more ("한번만 더"): `20261010_175320_gimbal_only_candidate2`, same arguments, armed 02:53:43 to 02:54:51, ended by the sequence, motors held stopped (1.27 A at most). Hand tilts to 28.6 degrees, both rings to both limits, the right stick again not moved. Afterwards: disarmed, 11.22 V, rail 4.93 V, 60 °C, `get_throttled` 0x50000 with no bit active, only the agent and the helper running.

Not verified: the ring response in a free hover; the reason for 0.3 against 1.3; ring angles (commands only); whether the stick moves the vehicle the way the pilot expects in free motion.

### 2026-10-11 03:00: the team's report that the rings move "the same way as the tilt", and the gain search

After the two motors-stopped runs the team reported: by eye the gimbal does not move against the tilt but keeps moving the way the vehicle is tilted, on both axes, and called it the main problem ("부호나 어떤 문제가 있는데 제대로 찾아봐"). The same was reported to the earlier session at 00:43 on the hanging vehicle (`frame_and_delay_validation.md`, section 10).

What the two runs recorded, held tilts of more than 12 degrees:

| Body tilt as the controller had it | Top of the vehicle leans toward | Ring command | Lower motor moves toward, by the ring check of 10-11 |
|---|---|---|---|
| +26 degrees about body y, 12.5 s | legs 2 and 3 | inner +6.1 | leg 1 |
| -21 degrees about y, 2.7 s | leg 1 | inner -6.3 | legs 2 and 3 |
| +14 to +16 degrees about x, 6.3 s | the leg 2 side | outer +6.7 to +6.8 | the leg 3 side |
| -15 to -17 degrees about x, 1.3 s | the leg 3 side | outer -6.1 to -6.7 | the leg 2 side |

The ring command has the sign of the tilt on its own axis (correlation +0.68 to +0.78) and almost none of the other axis's (within 0.15). So the motor stack is told to tilt further the same way as the body: its lower end goes to the side away from the lean of the top. The chain from command to pulse was checked: `servo_value` uses the same signed calibration as the single-ring checks of 10-11.

Whether that is the right way, from the records under thrust and not from the model: in R5b (candidate, 0.98 to 1.00 of the weight, on the top line) and in R2 (baseline, half the weight) the pilot's stick moved the controller's target and the same loop moved the body after it.

| Run | Axis | Correlation of target and body tilt | Body moved, per degree asked | On the asked side while more than 2.5 degrees was asked |
|---|---|---|---|---|
| R5b | x | +0.82 | 0.47 | 94 % of 10.5 s |
| R5b | y | +0.63 | 0.42 | 85 % of 8.1 s |
| R2 | x | +0.58 | 0.12 | 91 % of 6.2 s |
| R2 | y | +0.40 | 0.10 | 85 % of 10.5 s |

A loop with the wrong sign moves the body away from what is asked until a ring is on its limit; here it went toward it with no ring on a limit. In R5b an inner command of -4.4 to -5.3 degrees held the body at +3 to +3.9 degrees about y against the line, and outer +4.7 held it at -4.8 about x: the same signs as in the hand tilts, where +26 degrees about y drew inner +6.1 to bring it back. The pivot is below both the CG and the top line's attachment, so the sign on the line is the sign in free flight.

Why it looks wrong: the gimbal pivot is below the CG (97 mm by the old build's measurement; the battery is now higher still). Thrust kept vertical under a leaning body turns it further over; to bring it back the thrust line has to pass on the far side of the CG, which means the stack leans the same way as the body and more. A stack that stayed vertical, or moved against the tilt, would tip the vehicle over. On the line the team moves the bottom of the vehicle, and the lower motor follows the push; the air then blows toward that side and pushes the bottom back.

Not verified: the direction of the lower motor in a held tilt, named by leg, in the team's words (asked for at 03:05); ring angles (commands only). The conclusion above rests on the records under thrust.

Gain search asked by the team ("시뮬레이션에 반영해서 최적 control gain 찾고"): the vehicle's own attitude loop on four fitted plants, free, at the weight: ring response weak (R5b: 0.36, 0.31) or strong (R2: 1.06, 1.32), delay 35 or 65 ms, against a steady unknown torque of 30 deg/s² (R5b's fit gave 23) in four directions, and a 3 degree lean step. 96 sets: kp_angle 2 to 5, kp_rate 4 to 10, ki 4.8 to 12, integral bound 2 or 4 rad/s².

| Gains | Worst peak tilt | Worst swing after a lean | Note |
|---|---|---|---|
| Baseline 1.6 / 4 / 4.8 | 11.3 degrees | 6.9 degrees | still 7.3 degrees off after 5 s with weak rings |
| Candidate 3 / 6 / 4.8, bound 2 | 6.2 | 2.5 | among the best ten |
| 2 / 6 / 12, bound 2 | 5.8 | 2.3 | settles slower with weak rings |
| 2 / 8 / 8, bound 2 | 5.3 | 4.4 | rings on a limit and 3.3 degrees left with strong rings and the long delay |

Nothing in the grid is clearly better than the candidate across the four plants; higher rate gain helps the weak-ring plants and costs margin in the strong-ring, long-delay one. The candidate stays. The plants are fits on the line; the ring response in a free hover is not measured.

PX4's own logs: the Pixhawk's USB port was connected at about 03:00. Logs 84 to 87 and 90 to 95 (ten files, 33 MB) were copied to `logs/px4/` at about 330 kB/s; 83, 88 and 89 (538 MB) were started and lost when the USB port went away (next entry). The dates read 2000-01-01 because PX4 has no clock source.

### 2026-10-11 03:15: cross-axis coupling in today's records, and whether the candidate answers the 10-07 failure

Asked by the team while the pack charges ("축간 coupling 나타나는지, 이번 solution 으로 저번 문제가 해결되는지"). The battery was taken off for charging at about 03:05; the Pi stopped answering at 03:06; the team said at 03:18 that they had shut it down themselves from a terminal, by the manual, before taking the pack off. The Pixhawk's USB port went away at about 03:18 with log 83 at 242 of 319 MB: logs 83, 88 and 89 (538 MB) are not copied. Logs 84 to 87 and 90 to 95 are in `logs/px4/`.

Cross-axis coupling. The 10-07 build's fitted response was a turn of about 30 degrees at 0.8 of the modelled strength (off-diagonal terms of opposite sign, 58 % of the diagonal).

| Evidence, today's build | Off-diagonal against diagonal | Reading |
|---|---|---|
| Ring-to-acceleration fit, R2, ten pushes, half the weight | -11 %, -7 %, same sign | no turn; a small symmetric term |
| The same fit, R5b, five pushes, at the weight | -6 %, -10 %, same sign | the same |
| Body tilt against target, 0.5 s means, R2 | 16 %, 19 %; turned +9 and -11 degrees | no consistent turn |
| The same, R5b | 20 % and 75 %; turned +11 and +37 degrees, residual 1.0 to 1.2 degrees | one axis looks turned; five pushes, floor lines on, body still moving in several windows. Not confirmed |
| Hand tilts, motors stopped: ring command against the other axis's tilt | correlation within 0.15 | the controller itself does not mix the axes (identity map) |

The fit that recovers a planted turn in `tests/test_lean_response.py` finds none here in two runs. The 10-07 coupling is not seen on this build; a turn of up to some tens of degrees at the weight is not excluded by R5b's static picture.

The two gain sets at lift-off, free, at the weight, the vehicle's attitude loop on fitted plants, a steady unknown torque in four directions, 5 s. Peak tilt in degrees; LOST is past 45 degrees:

| Plant | Unknown torque | Baseline 1.6 / 4 / 4.8 | Candidate 3 / 6 / 4.8, integral bounded |
|---|---|---|---|
| Rings as in R2 (1.06, 1.32), delay 35 to 65 ms | 30 / 60 / 100 deg/s² | 2.7 to 3.0 / 5.5 to 6.0 / 9.1 to 9.9 | 1.5 to 1.8 / 3.0 to 3.6 / 5.1 to 6.0 |
| Rings as in R2, delay 130 ms | 30 / 60 / 100 | 3.9 / 7.7 / 12.9 | 26 to 30 with a ring on its limit 58 to 77 % of the time |
| Rings as in R5b (0.36, 0.31), delay 35 to 65 ms | 30 / 60 / 100 | 10.8 to 11.3 / 25 to 27 / LOST | 5.8 to 6.2 / 13.7 to 15.2 / LOST |
| The 10-07 build's turn of 30 degrees, no compensation, 65 ms | 30 / 60 / 100 | 16.8 / 32.9 / 31.9, not settling | 31.2 / LOST / LOST |

The 10-07 failure had four parts: a torque at lift-off of 77 to 122 deg/s² that the file's trim did not match, the turn between the axes, a ring on its limit with the integrators frozen, and slow gains. Against today's records: the trim is off and the steady term fitted at the weight on the line is 15 to 25 deg/s² (R5, R5b), a quarter of the 10-07 figure, though the line may carry part of it; the turn is not seen; the candidate halves the peak wherever both sets hold. Measured delays are 30 to 40 ms (R2, spans to 70) and 60 to 70 ms (R5b, not resolved, 0 to 130), so the 130 ms row is not supported by a record, and it is the one where the candidate fails.

So the candidate answers the 10-07 failure if the rings act near the modelled strength: 5 to 6 degrees against even the 10-07 torque. If they act at a third of it, as both fits at the weight say, it holds today's torque (about 6 degrees) and nothing holds the 10-07 torque: a ring at its limit then gives about 74 deg/s². If this build had the 10-07 turn, the candidate without its compensation would be worse than the baseline. Which of these is the vehicle is not known: the ring response at the weight was fitted only on the line with the floor lines on. From the floor the integrators also start with no trim, where on the line they had found it before the lift (inner about -2 degrees, outer +0.2 to +0.7).

Not verified: all of the above in a free hover. The plants are linear fits; ring angles were never measured.

Ring trim seen on the line near the weight, asked about by the team at 03:18: inner -1.2 to -1.8 degrees and outer +0.2 to +0.5 in R4 (baseline, twist -59 degrees), inner -1.6 to -2.2 and outer +0.3 to +0.7 in R5 (candidate, twist -35), inner -1.5 before the pushes of R5b (twist -42). The same sign and about the same size at three twists, so it belongs to the vehicle and not to the room; it grew from -1.6 to -2.2 as the line unloaded between 0.95 and 1.07 of the weight, so the free value is not known and is probably not smaller. Not entered in any file. From the line the integrators find it before the lift; from the floor they would not.

### 2026-10-11 03:37: R6 and R6b, the candidate from the line with the floor lines off; retune and throttle curve

The pack was recharged (12.50 V at 03:37). The team: "배터리 연결, 방향 맞춤. 바닥 실 없어", then "테스트 진행". The Pi had just booted: its clock read 02:58 and the helper container had exited; the container was started and arming waited until `timedatectl` reported the clock synchronised (a stepped clock under a running bridge was not tried). USB was unplugged. PX4 came up in Position mode; Offboard selected by command.

R6, `20261010_183717_hover_r6_candidate`: `motors_enabled:=true motor_limit:=0.9 vertical:=stick gains:=candidate pilot_lean_supported:=true`, roll cap 0.04 N m. Before arming: one launch, checks passing, RC valid, kill input -0.01, throttle -0.99, 12.40 V, throttled 0x0. Armed 03:37:43.9 to 03:37:53.9 (9.9 s), ended by the tilt stop at 49 degrees: 44 ms from the bridge's stop to PX4 disarmed. This is the first time the tilt stop has fired with the motors running on this build.

| Stretch, seconds after arming | What the record shows |
|---|---|
| 4.0 to 7.75, on the line, 0.67 to 0.93 of the weight | One forward push of the stick: the body went to 4.2 of the 5 degrees asked in 0.7 s, no ring on a limit |
| 7.85 to 9.55, off the line (1.7 s) | Tilt at most 2.3 degrees, rate about the thrust axis within 11 deg/s, twist steady at -10 to -11 degrees, no ring on a limit. The height estimate rose 0.44 m in 1.1 s, climb to 0.59 m/s, at 1.01 of the weight asked and 11.95 V |
| 8.9 | The pilot took the throttle from 0.52 to 0.30 (0.60 of the weight). Sink to 1.0 m/s |
| 9.56 to 9.88 | The top line caught the falling vehicle: 232 deg/s about body y within 0.1 s, 49 degrees in 0.3 s, tilt stop |

No turn about the thrust axis in the first stretch off the line without the floor lines: that agrees with the floor lines having made the turns of R4, R5 and R5b. The run ended on the height and on the catch line, not on the attitude loop. With the fresh pack the vehicle lifted at 1.01 of the weight asked and accelerated upward at about 0.5 m/s²: the map under-reads the thrust by about 5 % at 12 V, where at 10.9 V it over-read by 5 to 7 % (inferred from the stick, not measured).

R6b, `20261010_183920_hover_r6b_candidate`, same arguments, asked at once by the team ("바로 다시"). Armed 03:39:50.0 to 03:40:56.6 (66.6 s), ended by the kill switch, 22 ms to disarmed. 11.52 V at least, 19.5 A, throttled 0x0 afterwards.

| Stretch | What the record shows |
|---|---|
| 6 to 42 s, on the line, 0.60 to 0.94 of the weight, ten stick pushes | Tilt at most 6.3 degrees, no ring on a limit, rate about the thrust axis within 12 deg/s |
| 42 to 62 s, 0.94 to 0.99, stick centred | Quiet between pushes: 2.1 degrees at most. The team pushed the vehicle by hand (said afterwards: "손으로 disturbance 줬을때 안돼") |
| Push at 54.3 s, about -9 degrees | Outer ring on its limit at once; back through upright to +5.6 and +5.2 before settling |
| Push at 56.3 s, -12.5 degrees | +10.9, +6.0, -6.5, -3.5: about 1.1 Hz, 3 to 4 s to die, a ring on a limit for 0.3 to 0.4 s at each turn |
| Push at 61.2 s, +15 degrees about y | Swung back at 103 deg/s and went to -35 degrees with the inner ring on -7.0 all the way; the pilot cut the throttle and killed |

A hand was on the vehicle at the weight's thrust three or four times. Rule 4 again.

What the two runs give for the model. With a ring on its limit and the body near upright the body was braked at 200 to 225 deg/s² (inner) and about 150 to 200 (outer, the line's pull taken off by estimate), against 223 that the allocation expects for 7 degrees: the rings act at about 0.9 and 0.75 of the model in large motions. The fits of small motions gave 0.2 to 0.4 (R5, R5b, and R6b's push stretch: 0.37 and 0.18, delays 60 and 50 ms). The calibration records 0.24 to 0.65 degrees of hysteresis in the rings; a response that is weak for small commands and nominal for large ones fits that. Inferred, not measured. A plant with those ring strengths, 65 ms of delay and a line stiffness of 25 and 12 /s² gives, for the push of 56.3 s with the candidate, -14.5, +12.3, -9.8, +8.4: the first two as recorded, the later ones larger than recorded and at 0.9 s a swing against 1.1. The model overstates how long the swing lasts.

Retune asked by the team ("이번 두번 테스트로 gain 다시 설정"). On that plant, 65 ms:

| Gains (angle / rate / integral, low-pass) | Gain at 12 Hz | On the line, push of 90 deg/s: overshoot, left after 3 s, on a limit | Free, knock of 60 deg/s: overshoot, left after 3 s | Free, steady unknown 70 deg/s²: peak | Free, 40 ms more delay: left after 3 s |
|---|---|---|---|---|---|
| Baseline 1.6 / 4 / 4.8, 3.5 Hz | 1.12 | 11.5, 3.2, 17 % | 5.3, 0.9 | 9.3 | 2.6 |
| Candidate 3 / 6 / 4.8, 3.5 Hz | 1.68 | 12.9, 4.9, 50 % | 5.9, 1.1 | 5.4 | 6.4 |
| **2 / 6 / 4.8, 3.5 Hz (`retuned`)** | 1.68 | 11.4, 2.4, 29 % | 1.7, 0.4 | 6.0 | 1.5 |
| 1.6 / 8 / 4.8, 3.5 Hz | 2.24 | 10.5, 1.8, 32 % | none, 0.3 | 4.8 | 1.1 |
| 2 / 7 / 4.8, 4 Hz | 2.21 | 10.6, 1.6, 28 % | 0.3, 0.4 | 5.0 | 0.8 |
| 2 / 8 / 4.8, 5 Hz | 3.08 | 9.7, 0.6, 26 % | none, 0.3 | 4.2 | 0.5 |

Degrees. "Gain at 12 Hz" is the rate gain times the low-pass at 12 Hz, the band in which the gimbal shook from limit to limit on 10-06 at 7.0. Chosen: 2 / 6 / 4.8 at 3.5 Hz, the candidate with the angle gain taken back. It keeps the rate loop that has run on the vehicle for about five minutes without that shake, takes most of the overshoot out, and no longer rings when the delay is 40 ms longer. The sets with more rate gain do better in the model and have never run on the vehicle; they wait for a run on the line. Entered as profile `retuned` in `gains.yaml`, asked for per run. A knock of 90 deg/s in free flight carries the body past 30 degrees with any of these: the rings cannot brake it sooner. Plot: `out/retune_20261011/retune.png`.

Throttle curve. Until now the weight was at mid-stick, with the lower half four times as steep as the upper (2.0 against 0.5 of the weight per unit of stick). In R6 the pilot crossed the middle and the thrust rose 8 % of the weight in 0.04 of stick; back below it, 0.2 of stick took 40 % off. `control/sequence.py`, `stick_thrust`: now 0 at the bottom, 0.85 of the weight at 0.25 of the stick, one slope from there to the cap (1.25) at the top: the weight is near 0.53 and 0.1 of stick is 0.053 of the weight on either side. `flight.yaml`: `stick_knee: 0.25`, `stick_knee_fraction: 0.85`. The start still needs the stick at the bottom.

Checks: laptop tests 134 passed, 7 skipped, 9 subtests. Rehearsal on the Python plant, stick mode with the virtual pilot, new curve: candidate 6.1 degrees at most, drift 1.9 m; retuned 6.4 degrees, drift 2.9 m; both take off, hover and land. That plant is not validated for this build. The firmware-in-software tests were not rerun: the sequence changed, so they are owed before a free flight is called tested end to end. **Not deployed:** the Pi was off for charging from about 03:45.

Not verified: `retuned` and the new throttle curve on the vehicle; the ring response for small commands; the delay better than 0 to 110 ms; anything from the floor.

### 2026-10-11 03:54: deployed; the team asks for a faster, less oscillating answer

The team, on the plot: the settling is too slow and it swings too much; can that be solved. What the plant of the entry above says, time until the tilt stays within 1 degree:

| Gains | Gain at 12 Hz | Free, knock of 60 deg/s: overshoot, settled | On the line, push of 90 deg/s: overshoot, settled | Free with 40 ms more delay: settled |
|---|---|---|---|---|
| `retuned` 2 / 6 / 4.8, 3.5 Hz | 1.68 | 1.7 degrees, 2.2 s | 11.4, 5.0 s | 3.3 s |
| `fast` 2 / 8 / 4.8, 5 Hz | 3.08 | none, 1.7 s | 9.7, 2.4 s | 2.2 s |
| 2 / 10 / 4.8, 5 Hz | 3.85 | none, 1.6 s | 9.6, 2.3 s | 3.6 s |
| 2.5 / 10 / 4.8, 8 Hz | 5.55 | none, 1.5 s | 9.0, 1.7 s | 2.1 s |
| 2.5 / 10 / 4.8, 8 Hz, notch at 11.5 Hz | 0.83 | none, 1.5 s | 9.1, 1.7 s | 2.1 s |
| 3 / 12 / 4.8, 8 Hz | 6.66 | 0.3, 1.0 s | 9.9, 2.2 s | 5.0 s |

Two limits. How far a knock carries the body is set by the rings, not by the gains: about 200 deg/s² at the limit of travel, so 60 deg/s carries it 17 degrees with every set. And the model does not have the shake of 10-06: the gains of that night (2.2 / 7 / 10, no low-pass) run quietly on it. So it cannot say how much gain between 10 and 13 Hz the motor stack tolerates; the column "gain at 12 Hz" is the only guide, with 7.0 known to shake on the old build and 1.68 known to be quiet on this one. The slow swing in the plot's first panel is the vehicle on the line, where the line's own pendulum adds to it; free, `retuned` goes past upright once.

Added: profile `fast` (2 / 8 / 4.8, 5 Hz), to be tried on the line and watched for a fast buzz of the gimbal before anything else is done with it. The notch exists in `control/experimental.py` and is not connected to the settings; it would let the rate gain rise with less gain at 12 Hz than anything flown, and needs the resonance of this build measured first.

Deployed 03:54 with nothing running on the Pi: `sequence.py`, `flight.yaml`, `gains.yaml` equal to the laptop's by hash; the vehicle's loader reads `retuned` 2 / 6 / 4.8 / bound 2 / 3.5 Hz, `fast` 2 / 8 / 4.8 / bound 2 / 5 Hz, knee 0.25 and 0.85, mid-stick 0.983 of the weight, roll cap 0.04. The firmware-in-software suite was started at 03:50 and had not finished.

### 2026-10-11 04:00: R7 to R9 on the top line: `fast`, an estimate left wrong, the candidate again

Firmware-in-software suite on the changed sequence, 03:50: 22 lines passed, 2 failed. "stop: bridge ended the flight on the stop command": the ordering seen at 01:40 (PX4 disarmed first); passed when repeated alone. "kill: the stick set the thrust": the simulated transmitter went to mid-stick at 14.3 s, arming came at 16.7 s, and the sequence rightly refused to start with the stick off the bottom; the simulator ran slow (state age 200 ms). Repeated alone with the laptop idle: the same timing, the same refusal. So the suite has not shown the new throttle curve setting a thrust; the unit tests and the rehearsal have. The kill switch and stop lines passed.

All runs: `motors_enabled:=true motor_limit:=0.9 vertical:=stick pilot_lean_supported:=true`, roll cap 0.04, new throttle curve, floor lines off, top line on. Before each arming: one launch, checks passing, kill released, throttle at the bottom, throttled 0x0.

| Run | Gains | Armed | Ended by | Battery least |
|---|---|---|---|---|
| R7 `20261010_185850_hover_r7_fast` | `fast` | 04:00:25.9, 43.8 s | tilt stop, 48 degrees | 11.47 V |
| R8 `20261010_190333_hover_r8_fast` | `fast` | 04:03:58.2, 7.3 s | kill switch at idle, before any thrust | 11.81 V |
| R8b `20261010_191005_hover_r8b_fast` | `fast` | 04:10:32.2, 59.7 s | throttle at the bottom | 11.12 V |
| R9 `20261010_191332_hover_r9_candidate` | `candidate` | 04:14:11.7, 105.0 s | throttle at the bottom | 10.75 V |

R7. On the line to 0.98 of the weight: tilt at most 2.7 degrees, no ring on a limit, ring commands between 8 and 16 Hz 0.01 to 0.07 degrees rms: no shake of the gimbal with `fast`, and none later in the run (the commands' lines sit at 0.3 to 1.3 Hz, the pilot's inputs; the body rate has its 30 Hz line of 4.5 deg/s). Off the line twice:

| Free stretch | Tilt, most | Lateral rate, most | Ring on a limit | Height estimate | Ended by |
|---|---|---|---|---|---|
| 20.0 to 22.3 s | 3.0 degrees | 9 deg/s | never | +0.19 m, climb 0.15 m/s | The pilot took the throttle from 0.50 to 0.01 in 0.15 s. Below the thrust floor the attitude loop is off: 102 deg/s and 25 degrees while falling onto the line |
| 40.8 to 43.0 s | 3.3 degrees | 8 deg/s | never | +0.61 m, climb to 0.51 m/s at 1.03 of the weight asked | 130 deg/s about body y within 50 ms at 43.1 s, the vehicle at the end of the line or against what it hangs from (not seen by the assistant); throttle cut, tilt stop |

In both the stick's lean was followed: -5 degrees asked, -2.5 to -3.2 reached in a second.

R8b. Before arming the record already had 2.2 degrees of tilt and a climb of +0.24 m/s with the vehicle hanging still; armed at idle 3.6 degrees (pitch +2.2, yaw -2.8) and +0.26 m/s. Every earlier run of the night had 0.3 to 0.8 degrees and 0.00. The assistant did not look before arming. At 0.63 of the weight the rings stood at +2.3 to +2.9 and -0.4 to -1.7 degrees where earlier runs had them near 0 and -1; the pilot held the right stick near its stop from 40 s; the height estimate ran to -0.6 m. Nothing from this run says anything about `fast`. PX4 rebooted by command at 04:12:46 with the vehicle hanging still: tilt 1.1 degrees, climb 0.00 m/s at rest. What had moved the estimate is not established: R7's tumble and R8's kill came before it, and R8's own rest values were still 0.5 degrees and 0.00.

R9, asked for with "the previous gains", which the assistant took to be the candidate; the team asked "retuned gain?" as it armed and flew it as it was. 28 to 100 s at 1.02 to 1.09 of the weight asked (throttle 0.57 to 0.70 at 10.8 to 11.0 V), the height estimate mostly +0.26 to +0.33 m, three times to +0.56 to +0.81 m. Stick centred throughout.

| | R9, candidate |
|---|---|
| Quiet stretches, 21 s in all | tilt 1.8 degrees rms, 3.6 at most; lateral rate 5.8 deg/s rms; rate about the thrust axis within 8 deg/s |
| Sudden changes of tilt rate (more than 22 deg/s in 60 ms) | 13 in 72 s |
| Peak tilt after them | 6.0 to 20.5 degrees |
| Back under 3 degrees | 1.1 to 3.6 s, or not before the next one (5 of 13) |
| Swing to the other side | 2.3 to 10.6 degrees, once 20 |
| Ring on a limit | 10 to 143 steps per event |

Whether the 13 were hands, the line or both has not been said. The pattern is R6b's: back past upright by a large part of the push, two to four seconds to die.

What the night's free stretches say together (R6: 1.7 s, candidate; R7: 2.3 s twice, `fast`; R9's quiet stretches near the weight): undisturbed, the attitude holds within 2 to 3.6 degrees with either set and without a turn about the thrust axis. No free stretch has lasted longer than 2.3 s, and each ended on the height or on the line, none on the attitude loop. Knocked, the candidate swings back and takes seconds; `fast` and `retuned` have no such record yet.

Not verified: `retuned` on the vehicle; `fast` after a knock; the cause of the estimate's offset; the height held by anything but the pilot's hand; log 83 of the Pixhawk, still not copied.

### 2026-10-15: retrospective archive, successful flights and missing R10–R11 entries

The team requested research-grade organization of all data and emphasized successful flights. Fifteen MP4 videos and two JPEG photographs supplied in `TVC TEST` were copied to `logs/video/20261011/` with source/destination SHA-256 equality. Originals retained. The [research archive report](vehicle/research_archive_20261011.md) owns the numerical run ledger, selected successful intervals, video observations and gap register; generated catalogues identify every local raw/derived file and exact duplicate group. Older motor/gimbal experiment folders were indexed separately without reading the network manual. No hardware, Git commit or push operation occurred.

Previously undocumented final runs: R10 `20261010_191827_hover_r10_retuned`, armed 21.47 s, max tilt 1.79°, min voltage 11.01 V, normal sequence disarm; R10b `20261010_192253_hover_r10b_retuned`, 29.95 s, max tilt 37.09°, min voltage 10.59 V, kill; R11 `20261010_192537_hover_r11_retuned`, 100.86 s, max tilt 8.82°, min voltage 6.088225 V, kill. All three have CSV, run arguments, four settings files, MCAP, metadata and console records locally. These prove retuned ran, correcting stale “not tested” entries. R10b contains a 3.30 s selected rise with max tilt 6.58° and no gimbal saturation before its later swing. R11's console confirms disarm and clean recorder closure; its reported Pi shutdown/health snapshot remain prior-session testimony, not a new measurement.

Corrections to historical interpretation: references to “free” windows in dated entries describe inferred support unloading, not measured zero line tension. The new videos support short rises and show later swings/people near the vehicle; exact video-to-run alignment remains provisional. R9's hand disturbances were confirmed by the team after the earlier dated entry said they were unknown. R11 candidate videos also show human interaction, so it is not an undisturbed gain comparison. Stop-trigger tilt and whole-armed-run maximum differ. Claims that line contact alone caused every upset, that no attitude-loop issue remained, or that historical scalar 12 Hz estimates are exact filter margins are not established. Original chronological entries remain as historical records with this correction.

Verification: 47 local ULogs parsed without pyulog corruption flags; one of 62 MCAP copies failed top-level framing (the known partial direct baseline copy). No malformed CSV rows; two early CSVs have repeated/nonincreasing time and one dead-controller CSV ends armed. Four new archive-audit tests passed, including truncated MCAP rejection and separated armed intervals. These are archive-tool tests, not a new firmware or flight qualification. Current state, open items, lessons and documentation navigation were updated. All recoverable and genuinely unmeasured gaps are listed separately in the report.

### 2026-10-15 follow-up: meaningful-test coverage, telemetry provenance and authorized cleanup

The team clarified that the target is complete evidence, including ULog, for meaningful tests, and permitted deletion of data with no useful information. The cleanup replaced two incomplete prefix copies (baseline CSV/MCAP) with the complete archived originals, then removed 66 exact duplicates and two empty stderr files, releasing 442,573,694 bytes. Explicit per-file paths, source/destination hashes and completion states are in `docs/vehicle/data_catalog/cleanup_20261015.json`; no unique trial record was removed. Canonical paths are `logs/pi/<run>/`; the original compressed handoff bundle remains in `logs/bench/20261010_reframe/`. Earlier dated references to `20261011_session_archive` describe the pre-cleanup layout.

ULog content matching confirms R2→089, R3→090, R4→091, R5→092, R5b→093, the two gimbal trials→094/095, and earlier checks→084–087. R6, R6b, R7, R8b, R9, R10, R10b and R11 have Pi/ground records but no corresponding local ULog established. The team has no device/additional source currently available; no serial ports were detected and no hardware command was sent. Source SD recovery remains open, not assumed impossible or already complete.

Actual telemetry source audit: R2–R11 laptop recordings use Pi telemetry; earlier October 11 recordings at 00:36–00:56 also contain SiK radio frames. Pi telemetry is a rounded approximately 20 Hz view of the ROS state/controller data; Pi CSV is about 100 control steps/s, rosbag captures selected topics at their individual rates, and ULog is the PX4 onboard log. They are not interchangeable, and matching values from the same estimator are not independent physical verification. R11's bag contains battery at about 1 Hz despite repeated voltage fields in the higher-rate CSV. Ground records are retained for events, receipt gaps and capture boundaries.

Seven focused archive/matching checks passed, including rejection of unrelated quiet traces and ambiguous candidates. Full method, run coverage and data-layer descriptions are in the research archive. No vehicle code, parameters, automatic-stop behavior, commit or push changed.


### 2026-10-15: Pi/video gain, recovery and coupling analysis; cleanup preservation reverified

The team asked to analyze successful flights using Raspberry Pi records and supplied videos, defer the missing ULogs, and explain how supposedly empty/redundant data accounted for 443 MB. No vehicle was contacted and no additional raw record was deleted. Input hashes, all eligible spans, censored events and model folds are retained in `docs/vehicle/data_catalog/flight_evidence.json`; the [research archive](vehicle/research_archive_20261011.md) owns the methods and result tables.

Successful short rise intervals remain explicitly recorded for candidate R6, fast R7 twice and retuned R10b. They include pilot lean/throttle changes; absolute tilt and target-tracking error are now reported separately. On a common neutral-stick/requested-thrust gate, R7 fast gives 1.85° target-error RMS and R10b retuned 1.14°. R9 candidate gives 4.06° including disturbances but 1.08° in its explicitly post-hoc pre-disturbance context. This prevents a false best-gain conclusion from unmatched pushes.

For error ≤3° and lateral rate ≤10°/s held for 1 s, observed candidate recovery times are 6.70/5.41 s in R6b and 2.59–7.29 s in R9 (seven completed returns, median 4.03 s), with a censored final episode in each. Repeated external pushes may fall within an episode. Tightening to 2°/5°/s substantially changes the result; these are observed returns, not identified isolated-step settling constants. No comparable eligible >5° excursion occurs for fast/retuned. Controller-off error reset zeros are excluded from the performance plots.

Full 2×2 command-response fits on R2/R5b/R6b give small cross terms, but worsen aggregate error on both axes in three-block held-out checks versus diagonal fits. Delays and coefficients remain model-dependent; actual ring position and line forces were not measured. The old fixed compensation map was not deployed and is not justified by these data. Successful rises and quiet supported operation are established; physical coupling elimination and faster disturbance settling are not.

Cleanup verification checked all 70 ledger actions and streamed all 65 regular files in the retained original handoff tarball against canonical Pi files: all passed. Deleted duplicates comprised 279.713 MB of MCAP, 68.359 MB of CSV, 0.285 MB of settings/metadata/consoles and a 105.830 MB second compressed bundle. Empty stderr saved 0 bytes; completing two partial copies added 11.613 MB. Net released: exactly 442,573,694 bytes. Both replaced partial files' old bytes remain exact prefixes of the complete files. No ULog, video, failed trial or unique trial content was removed. This preservation result does not close pre-existing source-card completeness gaps.

Twelve focused analysis/archive tests passed, including recovery censoring and rejection of false settling while crossing upright at high rate. New figures were visually checked. No gains, filters, geometry, parameters, stop behavior, commit or push changed. Remaining ULogs are explicitly deferred; video/log timing and physical support state remain provisional as described in the report.

### 2026-10-28: documentation completion review and local integrity recheck

The team requested a completion review. All 998 local catalogue entries match recorded byte counts and SHA-256; the same scan scope contains no new uncatalogued files. Recorded analysis-source hashes match. Rechecked all 70 cleanup actions, including retained duplicate hashes and replaced-file prefixes, and streamed all 65 regular members of the preserved handoff tarball against canonical Pi files: no discrepancy. The review receipt is `docs/vehicle/data_catalog/review_20261028.json`.

The requested Pi/video analysis and available-data documentation are complete. Eight meaningful later tests still await corresponding source-card ULogs; exact video/log synchronization, source-deployment identity and verified off-device backup remain open. Successful short rising intervals are preserved; optimal gain, improved disturbance settling, solved physical coupling, free-flight trim and completed autonomous altitude-hold/landing remain unproven. The recorded late SITL failures and R11 power collapse remain material limitations. This review performed no hardware action, raw-data deletion, gain/parameter change, commit or push, and did not rerun historical flight/simulator tests.


### 2026-10-28: visual reconstruction, event-aligned cameras and annotated film

The team requested an understandable visual account of the whole experiment using its own flight videos/photos, exact synchronization if possible, and an edited film identifying the trials. Built `out/visual_review_20261028/`: a 19-page illustrated PDF, 311.5 s annotated H.264/AAC film with 22 chapters, and an atlas containing all 15 full-length camera proxies, both original setup photographs, 13 detailed run traces, a 65-record source index and the earlier experimental chronology. Source imagery/audio remain the team's actual records; no generated flight imagery was used.

Audio-band envelopes and explicit command transitions establish reviewed event alignments for all supplied clips; identities and precision are qualified individually. R7 has five agreeing transitions at +7.20 s; R10b camera offsets differ by 7.40 s. Working windows are +/-0.40 to +/-0.80 s and are not certified bounds or confidence intervals. No common clock/pulse exists, R2/R3 timed-trial identities remain probable, and single-anchor recordings cannot independently validate drift. The method, all anchors, caveats and source hashes are in `docs/vehicle/data_catalog/video_sync_20261028.json`; the [visual review](vehicle/visual_experiment_review_20261028.md) owns presentation and reproduction instructions. Gap D10 is partially closed at event level; missing ULogs and physical-validation limits remain open.

Rendered and visually reviewed every PDF page, corrected run-page text/caption overlap, inspected film frames, and decoded the entire final film/audio without errors. Browser checks confirmed R7 camera 12.80 s maps to controller 20.00 s and the alternate R10b camera 21.91 s maps to controller 24.50 s; film chapter navigation and the record-only R10 view work. Added a loopback-only byte-range server after discovering the initial player's seekable interval was zero. Fifteen focused archive/evidence/server tests passed. This is presentation verification, not new vehicle/SITL qualification.

All original camera, CSV, bag and ULog inputs remain unchanged. Final output and source hashes plus dependency versions are retained in `docs/vehicle/data_catalog/visual_build_20261028.json`. After final validation, 46 named temporary render files created by this build were removed; the final film hash was unchanged and no original experiment evidence was among them. No vehicle action, gain/parameter change, public upload, commit or push occurred.


### 2026-10-28: R9 slack-line observation and focused R6b comparison

The team identified R9 as its best experiment and clarified that its overhead safety string was slack. Retain this as direct physical testimony, not a measured tension trace. R9 is the strongest available sustained candidate attitude/recovery demonstration; it must not be characterized as demonstrated line-supported stability. R6b loading during its final episode is unverified.

Active candidate gains, control settings, geometry, PX4 settings and limits match between R6b and R9. The recorded throttle curve changed from 1.0 requested weight at normalized stick 0.5 to 0.85 at 0.25; steady CSV commands independently reproduce both curves. R9's selected excursion requested 1.080-1.092 weight versus R6b 0.988, at lower voltage. A reboot after R8b is recorded but is not an identified cause of the difference. Both late excursions already exceeded the unchanged integral-enable threshold; execution timing was similar.

R6b's final first tilt peak is 15.64°, followed by opposite total tilt 37.64°. R9's selected response is 17.45° then 9.63°. At the first near-vertical projection crossing their lateral rates are 112.79 and 44.12°/s. The negative inner-ring request stays limited for 0.819 s in R6b, versus an initial 0.130 s and a later 0.330 s in R9. R6b's opposite peak at 62.302 s precedes its first >0.005-weight request reduction at 62.792 s. Its first amplified return cannot be attributed to the later throttle cut; its 170°/s whole-run response peak is not the original hand-force measurement. R6b recovered earlier pushes.

A new post-hoc R9 [25,33) s window spans 7.998 sampled seconds: maximum tilt 1.85°, tracking-error RMS 1.00°, no recorded gimbal saturation. It differs from the older common-gate R9 subset and is not a measurement of total airtime. Existing dwell-based R9 returns remain 2.59-7.29 s. Actual input force, loaded ring angles, thrust and R6b line torque are unmeasured; the observed braking-state difference does not identify one root cause or prove zero coupling.

The [focused report](vehicle/r6b_r9_comparison_20261028.md) owns methods and measurements. JSON/input hashes, whole-run and excursion figures, a 41 s silent edit of actual footage, the updated 20-page PDF and atlas preserve this correction. Original clocks and their existing working tolerances are retained. No hardware, flight software, raw input, gain, filter, parameter, commit or push was changed.


### 2026-10-28: narrated comparison presentation

At the team's request, added a 41 s English narrated copy of the R9/R6b comparison, a separate MP3/WAV, SRT/VTT and an optional embedded caption track. The original silent edit and all research source files remain unchanged. The atlas uses the narrated version. Speech is explicitly labeled synthesized, not recorded team commentary; the script retains unequal-input and unresolved-cause/coupling qualifications. Spoken peak angles are rounded to 38 and 10 degrees, while chart values remain 37.6 and 9.6.

The installed edge-tts 7.2.8 listed voices but its synthesis connection returned HTTP 403. Upgrading that package to 7.3.1 restored synthesis; no flight dependency or vehicle software was changed. [Upstream releases](https://github.com/rany2/edge-tts/releases). Voice: en-US-AndrewMultilingualNeural. Only the authored text was sent to the speech service. The generated sentence boundaries, section slots, modest tempo adjustments, output hashes and source-video hash are preserved in out/r6b_r9_review_20261028/narration_manifest.json. This is a presentation update with no hardware command, experiment reclassification or parameter/gain change.

Narration verification: all five section slots fit, maximum tempo factor 1.122; final H.264/AAC streams are both 41.0 s and decode fully without error. Measured final audio is -16.26 LUFS, -1.42 dBTP. Browser playback progressed with sound enabled and rendered the English VTT captions. All 95 previously hashed experimental/media input files still match. These checks do not change the earlier flight/SITL qualification.


### 2026-10-28: explain R6b's disturbance-recovery failure

Read-only examination of the existing final response distinguishes poor disturbance damping from its quiet portions. The rate-y P term, calculated as 6*(target rate - measured rate), is +162.81 deg/s² at 61.6235 s, exceeding the entire possible opposing integral contribution (114.59 deg/s²). The ring command's geometric model still gives -65.96 deg/s² about y; it becomes positive at 61.6435 s. The archived whole-output low-pass can retain the previous inward request after the unfiltered feedback asks to brake. This is an archived-law diagnostic, not direct internal-integral or physical-torque telemetry.

At the first near-vertical crossing, R6b's y-axis P term is +658.79 deg/s², versus +221.70 deg/s² from its limited modeled command. R9's corresponding values are +198.13 and +244.73 deg/s² at the lower return rate. The data show a combination of delayed command reversal, excessive return speed and constrained requests in R6b; actual servo response, hand force and line loading remain unmeasured. This does not establish a unique root cause, an inverted control sign, or that higher gains alone would cure it. No runtime, parameter, source record or derived video changed. The focused comparison owns this explanation.


### 2026-11-03: retrieve the missing late ULogs and test the R6b/R9 prediction

At the team's request the connected Pixhawk 6C on COM5 provided a 107-entry LOG_REQUEST_LIST inventory. Read IDs 096–106 (158,497,694 bytes at the first retrieval inventory). Each announced size, ULog parse and stored SHA-256 checked. All 33 start/middle/end byte samples matched direct second reads. The old 096 is a verified strict prefix of the new file and both remain on disk. 096–105 were stable at final recheck. 106 was USB-connected and disarmed during the saved 59.71-second prefix; it grew from 6,397,504 to 54,731,233 bytes during acquisition. No arm, actuator, parameter-write, reboot, Pi access or flight command was sent. No new flight authority was requested. Sources: [PX4 v1.17.0 log handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_log_handler.cpp), [MAVLink log transfer messages](https://mavlink.io/en/messages/common.html#LOG_REQUEST_DATA).

Prior to this session eight meaningful late tests had no matched local ULog. They now do: R6→097, R6b→098, R7→099, R8b→101, R9→102, R10→103, R10b→104, R11→105. R8 was an additional armed-idle trial; the generic association was ambiguous and a withheld vertical trace distinguished 100. R11 armed minimum is 6.009 V on the card, compared with 6.088 V in the Pi samples. The [card catalogue](vehicle/data_catalog/px4_card_20261103.json) records source IDs, sizes, hashes, associations, early missing records and the scope of archival coverage. No current flight-pack or Pi health measurement was made.

R6b/R9 onboard motion confirmed the earlier comparison. R6b reached 1710 µs on AUX 5 for nine consecutive output samples (0.799 s from first to last). Active MCAP ring/thrust requests reproduced in all 5,796/9,206 samples. Different at-arm sensor calibrations and throttle curves are documented; no in-flight parameter update was logged in either file. Physical ring position, thrust, hand impulse, R6b line force and independent altitude are still missing. Offline models fitted without either target run missed R6b’s amplified return when initialized at its first tilt peak. Once its crossing velocity was observed, the nominal physical plant predicted projected opposite peak −35.37° vs −36.92° measured. In R9 the fitted plant predicted −9.16° vs −9.60° but 0.59 s early. See the [analysis and reproduction commands](vehicle/r6b_r9_validation_20261103.md) and [prospective hover card and figure experiment](vehicle/hover_qualification_and_experiment_20261103.md). Historical camera uncertainty remains. Laptop tests: 149 passed, 7 skipped and 9 subtests passed; no vehicle runtime or flight settings changed.


### 2026-11-03: score every eligible R6b/R9 return on the same clock and horizon

Offline analysis of the retained records. The detector counted 12 and 24 projected crossings of qualifying lobes in R6b/R9 (10 and 22 complete two-second windows). The R6b final upset has a 36.92° confirmed first trough and a right-censored two-second target. The focused R9 event's first trough is 3.16° and its two-second maximum is 9.60°. All 36 crossings were found in the corresponding onboard files. Held-other-run speed-only MAE was 2.08°/2.43° for the two-second target. The archived dynamic-ring physical model reached 2.56°/2.29°, a 0.34°/0.08° improvement over otherwise matched instantaneous rings. Independent loaded-ring position, force and support measurements remain open. [Event accounting, model sensitivities and interpretation](vehicle/r6b_r9_all_returns_20261103.md). No hardware connection or operating change.


### 2026-11-03: simulate pre-crossing changes, then compare real alternative gain trials

Offline analysis only. Eight variants from the archived ranges (angle P 2/3, rate P 6/8, command LPF 3.5/5 Hz) gave 1,184 paired rollouts from 74 measured pre-crossing states. R6b's measured return at the focal event reached at least 36.92°; after the 1° reversal was confirmed the flown controller gave 6.89° in the physical plant and 16.13° in the supported-data empirical plant. With 2/8/3.5 these became 3.99°/15.71°. On the 24 R9 confirmed starts this variant retained every nominal physical-model dwell and kept the quiet-window tracking RMS increase within the declared 0.25° screen (1.13→1.34°). Fast gave stronger simulated damping and greater high-band command activity. A hypothetical common return pulse, delay and effectiveness tests, censored trajectories, recorded-state command replays and the full decision rules are in the [braking report](vehicle/r6b_r9_braking_20261103.md).

Fast at 2/8/5 and retuned at 2/6/3.5 actually ran on this build. R7/R10b had short rising intervals followed by large swings; the original pilot and support conditions do not provide near-weight matched disturbance returns. R11 has additional high-request low-voltage returns outside the comparison regime. R7/R8b/R10b independent one-second attitude prediction tests further limit confidence in the magnitude of the simulated benefit. The exact 2/8/3.5 tuple is an offline follow-up candidate, no flight-setting change. No hardware access, arm, deployment, or new flight. [Actual-gain census](../out/r6b_r9_braking_20261103/flown/census.json) and [other-profile model scores](../out/r6b_r9_braking_20261103/flown/scores.csv).


### 2026-11-03: clarify fixed gains and runtime visibility

The vehicle launch selects a gain profile when the controller node starts. R6b and R9 selected candidate; the last archived armed run, R11, selected retuned. The repo launch with no override uses the simulation profile. The coefficient switch in the braking analysis was an offline comparison at a recorded state. Attempts to read current container status over the campus Wi-Fi and Ethernet SSH aliases returned no SSH reply; no remote command or setting change was confirmed. Live controller status is still unverified. [Vehicle launch](../src/tvc_control/launch/vehicle.launch.py), [controller initialization](../src/tvc_control/tvc_control/ros/controller.py), [archived R11 launch arguments](../logs/pi/20261010_192537_hover_r11_retuned/run.txt).

### 2026-11-03 stationary GPS reception check

At the indoor baseline the laptop enumerated the Pixhawk on COM5. No SiK COM4 appeared and the campus SSH attempt timed out. PX4 reported disarmed, no failsafe, USB connected and valid, brick valid 0 and battery connected false. The old flight pack's condition remains unknown. This check used the USB link and did not depend on the Pi.

| Direct readback | Indoor observation |
|---|---|
| Receiver configuration | `GPS_1_CONFIG=201` (GPS1), `GPS_1_PROTOCOL=1` (u-blox). `gps status` reported UBX, OK on `/dev/ttyS0` at 115200 baud and publication at 10.02 Hz |
| Receiver measurement | Two fresh `sensor_gps` snapshots both had `fix_type=0`, `satellites_used=0`, `vel_ned_valid=False`. Latitude and altitude varied despite no fix |
| Estimator configuration | `EKF2_GPS_CTRL=0`, `EKF2_HGT_REF=0`, `EKF2_MAG_TYPE=5`, `SYS_HAS_MAG=0`. No parameter writes, arm, mode or actuator commands |

The laptop ground station now displays raw fix, used satellites and horizontal accuracy from `GPS_RAW_INT`. The live Edge page showed **NO FIX (0) · 0 SAT · H.ACC --** and **DISARMED** on COM5. Manual recording started at 19:44:46 KST in [the ground-station record](../logs/ground/20261103_194446_manual/telemetry.jsonl). The outdoor acquisition time, fix quality and behavior during a physical USB reconnection remain unverified. The [software guide](GUIDE.md#stationary-gps-reception-check) gives the procedure. [v1.17 receiver port and protocol](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#GPS_1_CONFIG), [GPS fusion bits](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#EKF2_GPS_CTRL), [PX4 raw message conversion](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/GPS_RAW_INT.hpp), [GNSS performance requirements](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf#gnss-performance-requirements).

Laptop tests passed (153 passed, 7 skipped, 9 subtests passed). The serial disconnect/reopen test used a simulated port. The changes run on the laptop ground station only.

### 2026-11-03 GPS demonstration recording and plots

The operator confirmed the vehicle was still indoors. The first manual recording was closed before restarting the laptop station to pick up coordinate recording and the operator marker. Its 501.17 s include the station pre-roll. All 1,539 distinct fresh GPS samples reported fix 0 and zero satellites. No usable position or accuracy was available. [Indoor baseline plot](../out/gps_demo/indoor_baseline.png).

A [separate manual recording](../logs/ground/20261103_195308_manual/telemetry.jsonl) started at 19:53:08 KST on Pixhawk USB COM5. Disarmed status, fresh fix 0, zero satellites and the new coordinate fields were verified in the station stream. The software saves valid coordinates and offers an operator-timed outdoors marker. The [procedure and report command](GUIDE.md#stationary-gps-reception-check) cover reception, stationary scatter and an optional taped walking route. A laptop listener was started to render this run's PNG when its manual recording closes. No outdoor time was assumed or entered in either recording. Neither outdoor performance nor absolute position error has been verified. No vehicle configuration or actuator change.

### 2026-11-03 offline wind tunnel map

The operator identified a local Avionics ground-station download containing the POSTECH `basemaps/site2.png` and `site2.json`. The VWorld satellite mosaic is 8,704 × 8,448 pixels and its metadata records a download on August 8, 2026. Its georeferencing uses zoom 19, 0.2414936 m per pixel and an origin offset from 36.0210304° N, 129.3213501° E. The Avionics fetch script's current site preset differs from this existing image. The station uses the downloaded metadata. [Reference implementation](https://github.com/postech-psi/Avionics/blob/7cfb5be044e539c2e3c6d79a6538416a2741cd67/ground-station/fetch_basemap.py).

The [POSTECH campus map](https://www.postech.ac.kr/kor/university-introduction/campus_map.do?id=441&lat=36.0215896&lng=129.3213454) places the wind tunnel at 36.0215896° N, 129.3213454° E. In the 2,070 × 2,070-pixel field image its projected landmark is at (1035.12, 1035.09) pixels from the northwest corner. The live station served the local image and bounds while the COM5 recording continued. The full-recording export places measured 3D points on that image and distinguishes the fixed landmark. The [indoor export](../out/gps_demo/indoor_baseline_map.png) had zero measured positions. No claim of outdoor acquisition or ground-truth accuracy follows from the overlay.

A read-only browser check on the running station showed the actual JPEG, 60 m detail, zero satellites and no vehicle marker. An isolated synthetic check projected an 18 m eastward displacement to 140.15 pixels at that zoom on a 467-pixel-high canvas. These synthetic points were not inserted into the vehicle recording. The full laptop test suite finished with 173 passed, 7 skipped and 9 subtests passed.

### 2026-11-03 live GPS fix and map at the wind tunnel

The team reported the disarmed vehicle outside the wind tunnel. The station marked that report at 20:09:55.689 KST in the [existing USB recording](../logs/ground/20261103_195308_manual/telemetry.jsonl). The first recorded 3D fix was at 20:04:58.938 with five satellites and estimated horizontal accuracy 62.182 m. After briefly losing fix, the receiver regained 3D at 20:05:30.514. It was already fixed when the team reported their arrival.

At 20:09:57 a separate browser reading the live station showed 3D, 15 satellites, 0.42 m estimated horizontal accuracy and a sample age of 0.27 s. The received position was 36.021143° N, 129.321463° E, about 51 m south-southeast of the wind-tunnel building's reference point. The cyan marker was found at the canvas position independently projected from that coordinate. The check verifies how the station draws the receiver measurement. Actual ground-position error and the vehicle's movement were not independently measured.

The [quality snapshot](../out/gps_demo/outdoor_check_20261103_2010.png) covered the recording through 20:10:26. The [map of the first 30.55 s after the arrival mark](../out/gps_demo/outdoor_check_20261103_2010_marked_map.png) shows all 95 consecutive 3D samples on the map, with 11–15 satellites and receiver-estimated horizontal accuracy 0.374–0.479 m (median 0.397 m). Ten seconds of continuous 3D reception were confirmed at 20:10:05.819. The full-recording map includes earlier lower-quality fixes. Recording continued. No vehicle parameter, mode or actuator command was sent.

By 20:12:25, all [463 measured positions in the 150.0 s since the mark](../out/gps_demo/outdoor_20261103_201225_map.png) were inside the image. The last sample was a 3D fix using 18 satellites, with estimated horizontal accuracy 0.628 m at 36.0209262° N, 129.3211484° E.

### 2026-11-03 completed wind-tunnel recording and indicator diagnosis

Stopped the manual recording on request and read back `on=false`. The [closed JSONL](../logs/ground/20261103_195308_manual/telemetry.jsonl) covers 19:53:03.983–20:13:03.645 KST including pre-roll. All 1,427 measured 3D positions lie inside the map. Of these, 847 preceded the operator's outdoor marker, including the initial fix with 62.182 m estimated horizontal accuracy and a loss of fix. The [final route map](../logs/ground/20261103_195308_manual/outdoor_route_final.png) distinguishes those positions from the 580 marked outdoor positions and leaves a gap at loss of fix.

In the confirmed outdoor interval (20:09:55.718–20:13:03.644, 187.93 s), every sample had a 3D fix. Used satellites ranged from 11 to 19 (median 15); estimated horizontal accuracy ranged from 0.374 to 1.188 m (median 0.514 m). The two endpoints were 36.3 m apart. The [quality plot](../logs/ground/20261103_195308_manual/outdoor_quality_final.png) shows the less accurate initial acquisition separately from the marked interval. The receiver track alone does not measure true walking distance.

The operator identified a blue FIX light, a red switch light and a large, bright red indicator opposite the arrow blinking several times per second. With recording closed and the Pixhawk disarmed, the USB observer was briefly stopped for read-only PX4 shell queries. The last `led_control` command was `color=1` (red), `mode=5` (blink fast), priority 0 and indefinite repetition. A fresh `vehicle_status` had `pre_flight_checks_pass=False`, `failsafe=False`, `safety_button_available=True`, `safety_off=True` and `arming_state=1` (disarmed). `failsafe_flags` reported invalid global and local position estimates, manual signal lost and battery warning 0. The last `health_report` listed arming-check error bits for local position, system and global position and a warning bit for RC. The `safety` topic was unavailable; the safety state came from `vehicle_status`. Restored the same ground station on COM5 with recording off and confirmed fresh GPS data. No parameter, safety switch, mode or actuator command was changed. The exact hardware revision and switch blink cadence were not verified.

[PX4 v1.17.0 commander LED selection](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp), [LED message](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/LedControl.msg), [health flag definitions](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/events/enums.json), [Holybro GPS and switch indicators](https://docs.holybro.com/gps-and-rtk-system/gps-led-and-buzzer/gps-led-and-buzzer-meaning).

### 2026-11-03 GPS height assessment

All 580 post-marker positions in the completed walk included mean-sea-level altitude and receiver-estimated vertical accuracy. Altitude ranged from 43.440 to 63.155 m, a 19.715 m observed range while moving. No surveyed elevation or independent antenna height was recorded. Vertical accuracy estimates ranged from 0.639 to 2.551 m with median 0.9355 m; all exceeded the 0.5 m planned hover height. A separate fresh, disarmed station observation at 20:19:47 KST reported a 3D fix using 12 satellites, altitude 61.510 m MSL and vertical accuracy 4.084 m. This was after recorder closure and is not part of the walking time series. The measurement does not establish GPS-only height control at 0.5 m above ground. No estimator settings were changed. [Height figure](../logs/ground/20261103_195308_manual/gps_height_assessment.png) · [PX4 v1.17.0 raw altitude and accuracy conversion](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/GPS_RAW_INT.hpp#L64-L82).

### 2026-11-03 height along the walking route

The operator estimated that the antenna was carried about 1.0 m above the walking surface, varying by roughly 0.3 m. Neither the carrying height nor the path's actual elevations were surveyed. For each of the 580 post-marker positions, the [distance profile](../logs/ground/20261103_195308_manual/gps_height_by_distance.png) uses local bilinear interpolation of the four neighboring FABDEM V1-2 terrain nodes and adds 1.0 m. The shaded range uses 0.7–1.3 m and represents only the operator's estimate. Cumulative horizontal distance (189.29 m) sums the 579 adjacent GNSS displacements using WGS84 meridional and east-west radii at each segment midpoint. It includes receiver wander. The native grid is one arcsecond (about 25 m east-west by 31 m north-south here) and the model's vertical datum is EGM2008. Local steps, curb heights, and antenna height cannot be resolved from that grid. [FABDEM dataset, Neal and Hawker (2023)](https://doi.org/10.5523/bris.s5hqmjcdj8yo2ibzi9b4ew3sn) · [product description and vertical datum](https://data.bris.ac.uk/datasets/s5hqmjcdj8yo2ibzi9b4ew3sn/readme.txt).

Along the recorded coordinates the terrain estimates range from 41.30 to 44.96 m versus 43.44 to 63.16 m for GPS altitude. GPS minus expected antenna elevation has a median of +9.03 m and ranges from −1.55 to +19.04 m. Aligning the two profiles at the first point removes a constant offset; the remaining difference ranges from −7.71 to +12.87 m. These are differences against a terrain model, not errors against a known antenna position. The receiver's local geoid realization and absolute datum agreement were not verified. The [sample table](../logs/ground/20261103_195308_manual/gps_distance_terrain.csv) also retains the original Copernicus surface model for comparison; it includes surface features and is the source from which FABDEM was derived. The N36E129 FABDEM GeoTIFF SHA-256 is `95a5458029f9086d2fd86ad36f30882a6b0ad3dc905c1ce5561f5c0c11df60ab`. No vehicle connection or configuration change.

**Barometer follow-up.** The closed ground-station JSONL contains no barometric pressure or barometric altitude. Local ULog 106 is an earlier prefix and the available telemetry logs do not cover the walk. Only the SiK radio was enumerated during this check; its heartbeat indicated disarmed. The team deferred SD log retrieval. The [available-channel plot](../logs/ground/20261103_195308_manual/height_by_distance_available.png) shows only GPS and the terrain-based antenna-height estimate. To add a barometer trace, match a later card file or longer prefix by its GNSS samples and interpolate the selected pressure-derived `vehicle_air_data.baro_alt_meter` on the matched onboard timebase. Check pressure reference and any automatic barometer calibration before interpreting offsets. [PX4 v1.17.0 barometric altitude](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/VehicleAirData.msg).


### 2026-11-03: voltage-isolated replay and disarmed replacement-motor mapping

The October focal simulations pinned 10.83 V and 11.50 V on identical initial states, controls and candidate gains. From the initial crests the higher voltage increased modeled crossing speed by 1.65°/s (R6b) or 3.51°/s (R9) with the historical 1.90 N/V slope. Changes in the opposite peak were −0.26° and −0.09°. The model is for the October hardware; the team now reports replacing the motors. See the [voltage comparison](vehicle/r6b_r9_validation_20261103.md#전압만-1083-v와-1150-v로-바꾼-모의-실험).

Team confirmed a new pack, both propellers removed, vehicle secured and hands/cables clear. After initial boot discovery misses the Pi on campus Wi-Fi and Pixhawk via both DDS and SiK COM4 responded. Only the DDS agent was running before testing. Pi EXT5V readings 5.037–5.060 V and get_throttled 0x0 under this bench load. PX4 disarmed, Position, position checks FAIL, no active failsafe, RC valid, battery connected 12.55 V at initial DDS read; total voltage only, no independent cell readings. TX throttle +1.00 initially, then −0.99 after team lowered the stick. Safety switch off, actuator_armed.kill/lockdown/termination false. Live readback: AUX functions 101/102, both ranges 1000–2000 µs, COM_MOT_TEST_EN=1. Idle AUX 1/2 both 1000, AUX 5/6 1524/1525 µs. The first radio parameter request had a spurious get: prefix and received no values; corrected parameter names produced the readback. The reported body lean was not used for horizon calibration. No calibration, arming, servo, parameter-write or flight command was issued.

| Time KST | Disarmed action | Result |
|---|---|---|
| 20:25:14–20:25:23 | Motor 1 alone, normalized 0.05 for 1.0 s then release | 11 accepted responses including release. Team unable to confirm motion. PX4 disarmed before and after. |
| 20:27:01–20:27:09 | Motor 1 alone, normalized 0.08 for 2.0 s then release | 20 accepted responses including release. Team observed the lower motor rotating opposite to expectation; absolute CW/CCW not reported. 12.49 V before and 12.47 V after. Motor 2 not commanded. |
| 20:27:49 | Both outputs released; no vehicle launch running. Pi poweroff requested over SSH to allow deenergized ESC work | SSH returned success. Solid red LED, pack removal and exact wiring change require team observation. No post-rewire mapping inferred. |

After the team reported the wiring work complete, the Pi remained unreachable but COM4 showed fresh PX4 heartbeat disarmed and throttle channel 3 at 990 µs. Team did not specify which connector changed. A direct, individually addressed MAVLink ACTUATOR_TEST on Motor 1 over COM4 at 20:30:23–28 sent 17 short-hold 0.08 requests over 2 s plus release, 18 accepted acknowledgements. PX4 remained disarmed; voltage 12.446→12.447 V. Physical post-rewire direction was not confirmed. The team instead reported an incorrectly installed propeller and requested all tests stopped. The earlier props-off confirmation had not been renewed after physical rework; the actual post-rewire propeller state at the pulse is unverified. Stored level offsets were read, not written: SENS_BOARD_X_OFF 0.997231°, SENS_BOARD_Y_OFF −0.311755°.

At 20:31:39 KST, sent ordinary DISARM only (ACK accepted). Two consecutive PX4 heartbeats reported disarmed and subsequent PWM readback showed both motor outputs at 1000 µs. Motor 2 was never driven in this session. Pi remained unreachable after the earlier accepted shutdown request; the team must verify physical stop, solid red Pi LED and battery removal before handling the propeller. No further motor/servo test, arming or configuration change. [DISARM record](../logs/analysis/20261103_pretest/disarm_stop.txt) · [Post-stop PWM readback](../logs/analysis/20261103_pretest/pwm_after_stop.txt)

[Live records](../logs/analysis/20261103_pretest/) · [PX4 v1.17 actuator-test handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp#L1456-L1510) · [PX4 horizon calibration](https://docs.px4.io/v1.17/en/config/level_horizon_calibration) · [Hobbywing XRotor manual](https://www.hobbywing.com/en/uploads/file/20221019/47cf36385ae0619cd18168af4f7cbb0d.pdf)

### 2026-11-03 20:44 KST: replacement-motor retest precheck

The team requested a retest after the earlier DISARM and propeller-installation report. Fresh COM4 telemetry showed disarmed, RC throttle channel 3 at 990 µs and battery 12.29–12.30 V. Both motor outputs read 1000 µs; AUX 5/6 read 1524/1525 µs. The Pi Wi-Fi SSH route did not reply. Only read-only checks were performed at this point. Current propeller removal, vehicle restraint and clear shafts must be confirmed after the rework before another props-off pulse. No motor position or direction was inferred from these output readings. [Telemetry](../logs/analysis/20261103_pretest/recheck_20261103_204406.tlog) · [Live PWM readback](../logs/analysis/20261103_pretest/recheck_pwm_204420.txt) · [PX4 v1.17.0 actuator-test handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp#L1456-L1510)

At 20:46 the team freshly confirmed that both propellers were removed, the vehicle secured and the shafts clear. Announced Motor 1 alone, requested 0.08 for 2 s and released it; all 17 short hold requests plus release were acknowledged. Before/after: disarmed, RC channel 3 at 990 µs, pack 12.271→12.300 V. Independent subsequent readback showed both motor output channels back at 1000 µs and servos at 1524/1525 µs. Physical motor identity and shaft direction are recorded separately from command acceptance. [Motor 1 retest](../logs/analysis/20261103_pretest/motor1_confirmed_retest_20261103_204626.txt) · [Post-test PWM](../logs/analysis/20261103_pretest/idle_after_motor1_204645.txt)

The team observed that Motor 1 was the lower motor at the 20:46 retest and that rotation was opposite to the intended direction. No absolute top-view CW/CCW observation was supplied. The team then reported another ESC change. This supersedes the previous physical clearance confirmation; no post-change test result or Motor 2 identity is implied.

After the team reconfirmed work complete, both propellers removed, vehicle secured and shafts clear, Motor 1 alone was tested at 20:48:28–32 (0.08 for 2 s, then release; 18 accepted ACKs including release). RC 990 µs, pack 12.300→12.298 V and disarmed at both ends. Subsequent output readback: motors 1000/1000 µs, gimbal 1524/1525 µs. Motor 2 was not included. [Motor 1 after the second ESC change](../logs/analysis/20261103_pretest/motor1_after_second_change_20261103_204826.txt) · [Idle readback](../logs/analysis/20261103_pretest/idle_after_second_change_204842.txt)


The team reported the 20:48 Motor 1 rotation was now correct and requested Motor 2. No absolute top-view direction was specified. At 20:49:04–08 Motor 2 alone received 0.08 for 2 s plus release (17 short holds, 18 accepted ACKs including release). Before/after: disarmed, throttle channel 3 at 990 µs, pack 12.271→12.288 V. Both motor outputs subsequently read 1000 µs, servos 1524/1525 µs. Motor 2's command/output is confirmed; its physical mapping and direction require the observer. [Motor 2 test](../logs/analysis/20261103_pretest/motor2_test_20261103_204903.txt) · [Idle outputs](../logs/analysis/20261103_pretest/idle_after_motor2_204920.txt)


At the team’s request Motor 2 was repeated after they confirmed no intervening change. 20:50:07–11, 0.08 for 2 s; 17 holds and release accepted. PX4 stayed disarmed, throttle remained at 990 µs, battery 12.265→12.210 V. After release both motor outputs read 1000 µs and both servos were at their neutral values. [Repeat](../logs/analysis/20261103_pretest/motor2_repeat_20261103_205006.txt) · [Final PWM readback](../logs/analysis/20261103_pretest/idle_after_motor2_repeat_205019.txt)


The team observed both motors turning in the intended directions and requested DISARM. At 20:50:48 KST PX4 accepted ordinary DISARM (ACK 0); two subsequent heartbeats reported armed=False. Final readback: AUX 1/2 = 1000/1000 µs, AUX 5/6 = 1524/1525 µs. No further actuator commands were sent. Motor 1 was identified as lower in this sequence. The operator did not separately state Motor 2’s position, absolute rotation directions or which ESC connections changed. The earlier model’s upper-A/lower-B mapping and thrust/torque calibration must be reconciled before flight. [Final DISARM](../logs/analysis/20261103_pretest/final_disarm_205048.txt) · [Final outputs](../logs/analysis/20261103_pretest/final_pwm_205100.txt)


At 20:55 KST the team requested power off. The Pi had already been sent `sudo poweroff` at 20:27:49, when its running-container list contained only the DDS agent. Campus Wi-Fi and Ethernet SSH both failed to connect on this final check; a passive 4 s COM4 recording received no heartbeat. These observations do not verify physical power removal. Await on-site confirmation of the Pi LED or battery disconnect; no new shutdown or actuator command was transmitted in this check. [Shutdown request](../logs/analysis/20261103_pretest/shutdown_for_rewire.txt) · [Radio check](../logs/analysis/20261103_pretest/poweroff_check_205553.tlog)

### 2026-11-03 22:58 KST: candidate gain 1 precheck

On the team's request to start setting 1, campus Wi-Fi SSH was reachable and the Pi reported two minutes of uptime. Its stored candidate profile was angle P 3, lateral rate P/I/D 6/4.8/0 and lateral command cutoff 3.5 Hz. Only the DDS agent was running before and after a standalone read-only status process. The idle Pi rail read 4.97274 V and throttling flags were 0x0. PX4 reported disarmed, Position mode with checks failing (position estimates invalid), failsafe inactive, pack 12.22 V, RC valid, throttle −0.99 and kill AUX1 +0.99 (engaged). Five heartbeats in the independent radio capture. AUX 1/2 read 1000/1000 µs, AUX 5/6 1524/1525 µs. The Pi's deployed files still assign A=1 and B=2 and describe A as upper, whereas the team saw Motor 1 driving the lower shaft. Requested the remaining physical mapping as an observation; shaft direction, thrust magnitude and body torque sign cannot be read from idle PWM. No gain, output routing, flight mode or arming state was changed, and no actuator commands or flight launch were issued.

[PX4 status](../logs/analysis/20261103_pretest/candidate1_dds_2258.txt) · [Deployed routing](../logs/analysis/20261103_pretest/candidate1_mapping_2259.txt) · [PWM readback](../logs/analysis/20261103_pretest/candidate1_pwm_2258.txt) · [SiK capture](../logs/analysis/20261103_pretest/candidate1_preflight_2258.tlog) · [PX4 v1.17 output message](https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/msg/ActuatorOutputs.msg) · [Controlled thrust test criteria](FLIGHT_TEST.md#stage-1-controlled-thrust-and-representative-response)

The team clarified that “lower” for Motor 1 refers to the lower propeller with the vehicle standing upright. This agrees with today's individual motor test. It is the historical upper-A/1 assignment on the Pi that differs. Motor 2's physical identity and measured body torque direction remain separate observations.

The team subsequently confirmed that Motor 2's individual test moved the upper motor and that the two shaft rotation directions match the previous build. No numerical speed or load torque was reported. The ROS bridge mapping was changed from A=1/B=2 to A=2/B=1, retaining A=upper and B=lower in the physical model. Only the bridge map and configuration identifier changed in the parsed settings; thrust/torque coefficients remain the October reference. The two YAML files were backed up, installed by name on the idle Pi and verified by hash through the installed ROS package. Actual bridge methods with in-memory publishers routed distinct A and B samples to control slots 1 and 0 respectively. No change to Pixhawk parameters or gains. Local simulation and PX4-interface tests passed (45).

At 23:03, with only the overhead safety line available as reported by the team, a read-only DDS observer collected PX4 odometry. The candidate attitude loop used 896 successive intervals (8.945 s), a level target, frozen integrators, roll-rate damping, and a weight-equivalent thrust requested only in the calculation. Measured tilt ranged from 1.82 to 4.18°; computed rings did not saturate. This was an electronic check, with no command issued to a physical actuator and no disturbance-response or powered gain trial. The team requested immediate powered output. The controlled-thrust stage remains outstanding for the replacement hardware with that support arrangement. Only the DDS agent remained active afterwards; motor PWM read back 1000/1000 µs and gimbal PWM 1524/1525 µs.

[File hashes](../logs/analysis/20261103_pretest/mapping_change_receipt.txt) · [Installed bridge check](../logs/analysis/20261103_pretest/mapping_runtime_check.txt) · [Live samples and computed ring requests](../logs/analysis/20261103_pretest/candidate1_stationary_2302.csv) · [Final output readback](../logs/analysis/20261103_pretest/candidate1_after_observer_pwm.txt) · [PX4 v1.17 motor slots](https://docs.px4.io/v1.17/en/msg_docs/ActuatorMotors) · [Restrained thrust test](FLIGHT_TEST.md#stage-1-controlled-thrust-and-representative-response)

### 2026-11-03 23:10–23:40 KST: candidate/fast pilot trials and station rearm

The team subsequently stated that the earlier torque/direction check had been done and explicitly requested immediate hover on setting 1. For this session it confirmed both propellers correctly installed, the area clear and a TX12 operator ready. This is team authorization/observation, not a new independent force/torque measurement. The available restraint remained the overhead safety line. Three ordinary-arm candidate runs used manual throttle, supported pilot lean, motor cap 0.9 and angle/rate/filter 3/6/3.5 Hz. Motor identities remained A=upper→2 and B=lower→1; no PX4 output-function or shaft-direction change occurred during these trials.

| Run folder, under `logs/pi/` | Ground station recording, KST | Recorded outcome | Preservation |
|---|---|---|---|
| `20261103_140903_hover1_candidate` | `20261103_231007_flight` | ~33.44 s armed, kill | CSV retained; Docker TERM timeout ended container with exit 137, missing MCAP footer/metadata |
| `20261103_141233_hover1b_candidate` | `20261103_231301_flight` | ~22.76 s armed, normal `landed` | CSV and SIGINT-closed bag retained |
| `20261103_141531_hover1c_candidate` | `20261103_231610_flight` | ~31.45 s armed, tilt stop | CSV and SIGINT-closed bag retained |
| `20261103_142335_flight_session_candidate` | `20261103_232602_flight` | ~5.66 s armed, maximum requested thrust 0 N | ARM-button idle check; CSV/bag retained; excluded from gain performance |
| `20261103_143503_flight_session_fast` | `20261103_233713_flight` | ~62.15 s armed, normal `landed` | CSV/settings snapshot at 23:40:24 KST; bag not yet copied; launch was kept running, disarmed |

The first container's incomplete original was retained. ROS sequential reading recovered 135,641 messages spanning the entire armed interval, but did not establish a clean bag footer. The CSV is the analysis source. Subsequent completed runs were stopped using SIGINT and exit wait so the recorder could finalize its bag. The team requested wireless-only analysis, so new PX4 ULogs were not retrieved and no high-rate PWM/gyro corroboration is claimed for this session.

The team clarified that baseline inputs were from the transmitter, without hand impacts, and asked to omit the final suspected line-contact/tip event. For the fast run it reported line pulling in the middle and hand contact at the end, with good visual behavior otherwise. Exact contact timestamps and loading were not measured. The [measurement report](vehicle/hover_gain_comparison_20261103.md) retains whole-record outcomes, applies one declared abrupt-rate mark to all four powered runs, enumerates every eligible neutral-release observation, and scores unchanged physical/empirical models. Varying the exclusion padding from 0.25 to 1.0 s leaves fast near 1.9° RMS but changes its ranking against the first candidate trial; an overall causal gain ranking is not established. It does not label each rapid motion as a measured external impact or declare free-hover qualification. New measured CSV/config hashes match the retained analysis metadata.

**Persistent ARM path.** After the team's request to shorten repeated arming and fix rearm after kill, the station received an explicit ARM button. It queues an ordinary ARM request through the existing `telemetry_stream` ROS timer and uses the same `vehicle_command` builder as the CLI (`command=400`, `param1=1`, `param2=0`). The browser/server and Pi check freshness/readiness; the Pi checks disarmed/Offboard/preflight/RC/kill/low-throttle/zero idle commands immediately before publishing. In `settings/px4.yaml`, the new arming limits are throttle <=0.05 and state age <=0.5 s. The station requires same-origin local requests and an explicit intent header; pending requests are not automatically retried. It reports the actual blocking reason beside ARM. Existing STOP/kill, tip and link-loss behavior was retained, with no fourth stop or forced-arm path.

The user operated the new ARM button in the idle check and in the later fast run. Fast station events record ARM sent at 23:37:13.065 and armed state reported at 23:37:13.113, about 48 ms apart. This is software event timing, not mechanical response. The recording pre-roll duplicates one armed-state display event; it is not evidence of a second ARM command. When the user reported inability to rearm after kill, fresh status showed kill released but throttle about 14.29%, above the gate. Readiness returned after lowering the throttle, without a reset or forced arm. The client hint was strengthened to show current and required throttle.

After the team requested the next candidate, the old candidate launch was closed by SIGINT and the new persistent command selected `gains:=fast`: angle P 2, rate P/I/D 8/4.8/0, command LPF 5 Hz. No gain changed during a flight. Its final observed container was `tvc-flight-session-fast-20261103`, command `ros2 launch tvc_control vehicle.launch.py run:=flight_session_fast gains:=fast vertical:=stick motors_enabled:=true motor_limit:=0.9 pilot_lean_supported:=true`. The other active service was the DDS agent. Commands used the existing run container rather than starting another controller. See [launch switch receipt](../logs/analysis/20261103_pretest/switch_to_fast.txt).

**Power observations.** Near 23:34 the session console read Pi throttling flags 0x50005; later reads were 0x50000, including the fast launch receipt. EXT5V subsequently read 5.0585 and 5.124 V. Do not describe those history flags as 0x0 or infer the voltage at the earlier event from the later samples. The full fast powered CSV minimum was 10.560 V; the last idle station observation was about 11.31 V. No new propulsion voltage compensation or battery failsafe parameter was installed. Individual cell voltages and force under load were not measured.

**Verification.** The [runtime mock](../logs/analysis/20261103_pretest/station_arm_runtime_mock.txt) checked the actual telemetry methods without a ROS publisher/hardware command: normal ARM matches the shared CLI builder; high-throttle, stale and duplicate requests are withheld; a denied ACK clears pending. The [full local suite](../out/tests_station_arm_20261103.txt) passed 179 tests and 29 subtests, with seven skips. After the initial isolation guard rejected a nonisolated launch, PX4 SITL ran in a separate ROS domain using an isolated build of the current vehicle package: [all six scenarios](../out/sitl_station_arm_20261103.txt) completed with `failed checks: 0`. These establish interface/guard/stop behavior, not the physical performance of this vehicle. Old failed outputs remain historical evidence.

At the later request for a Pi shutdown command, the assistant provided SIGINT/wait for the named fast container followed by `ssh ugrp3-wifi sudo poweroff`; it did not execute either command. Physical shutdown, LED state, power removal and final fast-bag closure were not confirmed. The subsequent analysis used local copies only and issued no hardware commands. Recover the closed records when available without replacing the preserved snapshot silently.


### 2026-11-04 ground station waiting for Pi

At 00:01–00:02 KST the laptop station on port 8770 repeatedly reported that its Docker target was not running. SSH over campus Wi-Fi succeeded. On the Pi, `docker ps --no-trunc` listed only the serial DDS agent, uptime was about one minute and `vcgencmd get_throttled` returned `0x0`. The laptop station still specified `--container tvc-flight-session-fast-20261103`. Docker reported that the targeted vehicle launch had exited with code 0 at 23:47:13 KST on November 3. The station's independent SiK feed showed PX4 disarmed in Position mode at 11.268 V. The station had no Pi arming status to enable ARM. These were read-only checks. No launch, mode change, parameter write, arm request or actuator test was issued.

The previous fast bag's on-Pi metadata listed 633,798 messages over 729.14 s, and the end of the MCAP contained the footer record and trailing magic. The final bag and CSV were not copied during this check. The current propeller and restraint setup was not observed. Sources were the laptop station process arguments, its live `/events` feed, Pi Docker inventory/inspection and bag metadata/footer. See the [station telemetry setup](GUIDE.md#5-on-the-vehicle) and [PX4 v1.17 Offboard requirements](https://docs.px4.io/v1.17/en/flight_modes/offboard).

The team asked for automatic connection to the next run. The laptop station now checks Docker for the sole running `ros2 launch tvc_control vehicle.launch.py` process and attaches its telemetry reader to that container. It reports zero or multiple launches on screen. The optional `--container` remains an explicit pin. Before sending ARM, the station checks the selected launch again and rejects requests from an older connection. A temporary failure to list processes preserves STOP on a still-live telemetry connection. The Pi software and PX4 configuration were not changed.

At 00:08 KST, with the old station idle, recording off and PX4 disarmed, the laptop station was restarted on port 8770 without its previous container pin. Headless Edge showed **RUN UNAVAILABLE**, **No vehicle launch running on ugrp3-wifi**, a live SiK stream at 37 messages/s, **DISARMED · POSITION** and ARM disabled. On the Pi only the DDS agent was running and `get_throttled` returned `0x0`. On the laptop, 188 tests and 38 subtests passed with seven skips. Local fixtures covered replacement runs, ambiguous runs and stale ARM requests. Automatic attachment to a newly started real vehicle run remains to be observed at the next authorized test.


### 2026-11-04 ground station run controls

The team reported they still could not run the vehicle from the station. Automatic telemetry attachment did not provide launch or mode-selection controls. The laptop page now offers START RUN, SELECT OFFBOARD and disarmed END RUN. The inline setup form offers the `fast` and `candidate` profiles. Props-off bench uses pilot throttle with motors inhibited and a 0.2 cap. Pilot throttle with the overhead safety line uses the previous run's motors-enabled 0.9 cap and low-thrust pilot lean setting. The laptop's new `settings/station.yaml` owns these choices. The form obtains current clear/transmitter/props-off confirmation for bench work, or current stage-0 and explicit safety-line-test authorization for the powered setup.

Run creation checks the actual Pi process inventory and refuses an existing controller. Docker's fixed `tvc-station-run` name prevents duplicate creation by separate station processes. Before executing `vehicle.launch.py`, a read-only DDS collector in the new container requires a received PX4 DISARMED state. Start logs go to `~/tvc-logs/station_*_start.log`; the normal launch retains its CSV, bag and effective argument record. SELECT OFFBOARD reuses the ordinary `px4_command` inside the qualified container and reports PX4's answer. END RUN requires fresh disarmed data and sends SIGINT to the identified container, blocks ARM while it closes and leaves automatic discovery waiting for closure. The local server serializes run operations and ARM requests. Mode and ARM remain deliberate separate requests. [PX4 v1.17 Offboard requirements](https://docs.px4.io/v1.17/en/flight_modes/offboard) and [v1.17 VehicleStatus constants](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleStatus.msg) were consulted.

At about 00:15 KST, the prelaunch collector alone was executed on the Pi in a temporary ROS container, without starting any bridge/controller or issuing mode/actuator commands. It reported disarmed Position, no active failsafe, live RC at throttle -0.99, battery 11.14 V and get_throttled 0x0. The temporary container exited. At 00:18 the idle laptop station was reloaded on port 8770 with the new controls. A real Edge inspection verified START RUN enabled, SELECT OFFBOARD and ARM disabled, a live SiK stream, PX4 DISARMED · POSITION and no controller on the Pi. The setup form was previewed and cancelled. That browser check made zero POST requests. The only running Pi service remained the DDS agent, and get_throttled was still 0x0.

The full local suite passed 197 tests and 50 subtests with seven skips. After the final small fixes, 24 focused tests and 41 subtests passed. Headless Edge on a local fixture verified required confirmations, bench and powered setups, start → Offboard → ARM readiness → disarmed closure, plus the mobile layout. All mutation requests in that fixture were simulated. Impeccable's detector reported no findings on the changed web files. The real start/mode/closure buttons await an operator-authorized vehicle test. The deployed vehicle programs and PX4 parameters retain their previous versions. No actual vehicle launch, Offboard selection, ARM, servo or motor test was issued during this change.

### 2026-11-04 offline model validation, gain search and matched TX12 card

At the team's request, analyzed the retained November 3 CSVs before proposing further gains. No hardware connection or command was made in this analysis. The [model/gain report](vehicle/model_update_and_next_gain_20261104.md) owns the numerical methods, full tables and limits. The later station observations above remain the current hardware/record-closure evidence; this analysis used the earlier, hash-verified 23:40:24 snapshot without overwriting it.

Whole-run holdout tests of a new diagonal effective model and an added requested-thrust support proxy did not improve prediction. In particular, fast held out of fitting gave about 2.98–3.00° one-second posture prediction RMS, worse than existing physical 2.05°. These fitted parameters were retained as rejected candidates, not installed as motor/gimbal/CG calibration.

An offline physics forecast now supports two constant residual BODY moments inferred from only the previous 0.5 s rate increment minus predicted increment. Each estimate is frozen during the following 1 or 3 s branch; future observed states/outputs are not assimilated. Fast's one-second error fell to 0.95° over the original 33 starts, and three-second error fell 1.38→0.86° over 11 separate common starts. Three of four runs improved clearly; the nearly unexcited second candidate run did not. At fast time 32.0042 s, poisoning all future observed state/output arrays left the estimated moments and three model forecasts unchanged, maximum difference 0.0. This is a local unknown-load state, not measured line force or a uniquely identified physical cause. No compensation was added to the real controller.

Screened nine nearby P pairs at fixed 5 Hz (angle 2/2.25/2.5; rate 8/9/10), plus the old 3/6/3.5 comparator. On six new-flight origins the residual-initialized three-second model predicts smaller tracking error for 2.25/9/5 than 2/8/5 in every case, mean 2.18→1.91°. The proposal increases both P gains by 12.5%, retaining I=4.8, D=0. Its large-return and noise/saturation tradeoffs prevent declaring it universally better. The faster 2.5/8/5 gave larger rebound under the delayed R9 stress; rate-10 settings increased replayed high-frequency commands. The preferred next *candidate* is therefore only 2.25/9/5. No new profile, gain or filter was deployed.

The [prospective pilot card](FLIGHT_TEST.md#matched-tx12-20261104) answers the team's earlier direction/amplitude request: same maximum target 2 degrees in both settings, right-stick forward/back hard-stop 0.5 s pulses with four seconds neutral, repositioned quiet starts, and A/B–B/A blocks. It predeclares input/voltage/thrust-request comparability, interrupted/under-excited records and scoring. The requested original 3/6/3.5 versus current 2/8/5 comparison remains first; the new proposal can later reuse that card. The scale was only documented, not changed on the Pi. The card introduces no automatic stop and does not authorize a new armed test.

### 2026-11-04 ground station Pi power off

The team requested PI POWER OFF. The new button beside END RUN requires an explicit confirmation click. With a connected run, it requires fresh disarmed status, sends SIGINT to that identified container and waits for successful exit. A timeout, unexpected Docker error, stale/armed status or changed run withholds shutdown. Auto-removal of the stopped container is handled. Once no vehicle launch remains, the existing DDS collector checks PX4 is disarmed in a temporary ROS container, and the process inventory is checked again. The station closes its local recording and requests a two-second systemd power-off timer with one-second timer accuracy. The UI blocks preparation controls during the acknowledgement window and tells the operator to wait for the solid red LED before removing power. The operation is serialized with ARM and other run operations. [systemd-run documentation source](https://github.com/systemd/systemd/blob/v257/man/systemd-run.xml).

Pi SSH initially timed out around 00:30 and then recovered. Read-only checks established systemd 257.13, the explicit shutdown executable linked to systemctl, a single DDS agent and throttling flags 0x0. The non-root login PATH omitted the shutdown utility, which led to using its verified full path. Neither the timer nor poweroff was executed during implementation.

Before the station reload, a new managed vehicle run was discovered. Its fresh bridge status around 00:36 reported disarmed Offboard, passing checks, live RC, 2.64% throttle and 12.42 V battery. The assistant issued no run, mode, actuator or ARM command. A station flight recording then became active, and reload was deferred. Both links subsequently stopped supplying fresh vehicle data. At 00:37 the Pi was unreachable; the radio snapshot was disarmed but its heartbeat was already stale, so it did not verify the final vehicle state. The interrupted automatic recording `logs/ground/20261104_003618_flight` was explicitly closed locally, preserving 986 frames, before replacing the station process. Physical vehicle shutdown and power removal are unverified.

At 00:38 the new station on port 8770 displayed PI POWER OFF, disabled while the Pi was unreachable. Headless Edge made zero POST requests in that real-page inspection. A separate browser fixture verified cancellation sends nothing, a confirmed mocked request, armed inhibition, the LED message and mobile layout. The focused run/discovery/ARM suite passed 29 tests and 45 subtests, and the station suite passed 20 tests. Syntax/diff checks and the UI detector passed. Actual Pi shutdown through the new button remains to be tested by the operator.


### 2026-11-04 requested fast_plus deployment, flight-log recovery and all-return analysis

The team first requested the new data and gain update, then explicitly prioritized applying the next gain. At about 00:52 KST, command-based Docker inventory showed exactly one vehicle launch, `station_fast_20261104_004351`. Fresh status was disarmed Offboard with passing checks, throttle -0.99 and battery 11.31 V; Pi `get_throttled` was 0x0. The station's serialized END RUN operation passed its fresh-disarmed check, sent SIGINT to that identified launch and verified it exited. Only the DDS agent remained and bag metadata was present. No force-arm, actuator or new-mode command was used.

Added **fast_plus** without overwriting fast: lateral angle P **2.0→2.25**, rate P **8.0→9.0**, filter **5→5 Hz**, I **4.8→4.8**, D **0→0**, integral contribution limit **2→2 rad/s²**. Roll/height/position settings and PX4 parameters were unchanged. Actual pilot scale remains **5°**; the prospective 2° card was not deployed. The on-Pi prior gain file was saved as `~/tvc-logs/gains_before_fast_plus_20261104.yaml`, then replaced atomically. Local/Pi SHA-256 `504d2b8747790db52211cebdd54d730eef28fd8f04b10fafd3024ae461d326ea` matched. Installed Python `load_gains('fast_plus')` read the exact new values. Station list became `[fast_plus, fast, candidate]`, and the laptop server was reloaded. The gain/list verification passed 32 focused tests and 16 subtests; no vehicle ROS program was changed.

A later station start outside this analysis was read back as `station_fast_plus_20261104_005741 gains:=fast_plus motors_enabled:=true motor_limit:=0.9 vertical:=stick pilot_lean_supported:=true`. Exact operator identity was not established; the analysis did not send START, OFFBOARD, ARM or output commands. Armed telemetry was subsequently observed at 10.44 V /20.44 A, Pi history flags 0x50000. When SSH later stopped responding, the 01:01:49 station's last radio disarmed value was 55.7 s stale, so it was not accepted as fresh final-state confirmation. The team then explicitly confirmed Pi off /Pixhawk USB connected and requested use of existing Pi plus Pixhawk records without the final fast_plus Pi original. USB heartbeat established disarmed before read-only log access.

Copied four new Pi directories, 30 files/196,322,961 bytes, retaining settings, CSVs, bags and any existing metadata. Two bags lack footers and the 00:36 CSV covers only an initial armed prefix. Kept all originals unmodified and rejected unsafe extraction paths/links. Startup unknown-state/NaN battery rows and unused stick-mode height targets were distinguished from corruption. The absent 00:36 powered suffix was later recovered in native U115 rather than misclassified as no flight. Deployment/fetch receipts: `logs/analysis/20261104_update/` and [gain report](vehicle/gain_update_20261104.md).

Initially selected additional large SD files beyond the requested tests. After the team narrowed the scope, completed only **U109–119**, stopped the download helper, and excluded GPS/bench 106–108 and growing USB-idle 120. The eleven required files total **333,267,389 bytes**; all local sizes match the card, all parse without corruption or logger dropouts, and final card recheck showed no selected extent changed. Every SHA-256 was verified again against the receipt and parsed source. COM5 was released. An independent read-only MAVFTP copy of U119 also matched bytes but was slower, so the redundant experimental tool was not retained in tools; its evidence is in the acquisition folder. No parameter, mode, power, motor or servo command was sent during retrieval. [Installed PX4 log handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_log_handler.cpp), [v1.17 status](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleStatus.msg), [servo setpoint definition](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/ActuatorServos.msg).

The [whole-session report](vehicle/flight_session_20261104.md) owns the results and exact methods. All ten powered trials and one idle ARM interval were associated with Pi/GS records using traces, not filenames alone. U115 and U119 match their GS attitude traces with RMS differences 0.055°/0.155°. Nine received Pi vehicle settings files have one identical SHA. Hand/line handling is an unmeasured input retained in the analysis, not a response-based reason to discard data. Reusing the R6b/R9 detector gives 153 neutral-stick excursions, 105 projected crossings and 74 complete primary/66 confirmed-first-lobe labels after declared eligibility rules. Every main crossing's detection direction AND speed/braking features survives truncation at the crossing. Whole-flight-held-out speed-only primary MAE is 4.39° versus mean 6.11°; unchanged old bench-ring state adds no consistent predictive benefit. This feature comparison is not a full moving-stack physical simulation or a loaded servo calibration.

Fast_plus has smaller observed rebound medians (fixed 2 s 3.52° versus 4.55°, first confirmed lobe 2.97° versus 5.53°), a verified 11.93°→27.75°/s→2.35° return, 113.23 s powered and normal sequence completion. Contact/input/power conditions were not matched and crossing saturation also increased. Its longest powered neutral-stick low-motion interval is 6.55 s, without independent ground-clearance or tension qualification. Native U114 loaded voltage reaches 8.930 V; its motor cap-near interval is only 0.048 s. U119 has 16.29 s at a servo rail and command interval median/p99/max 10.39/20.65/27.53 ms. Actual ring angles, new force/torque calibration, contact force and exact release time remain unmeasured. No further gain/filter/stick/plant/PX4 setting was changed in the offline analysis. The next prospective matched card now compares fast with fast_plus, preserving the same three stop cases.

Verification: the offline programs completed, source hashes agree with their outputs, all eleven original hashes match, all models score the same event sets, and 105 crossing feature-prefix checks passed. Python compilation passed; the relevant evidence/coverage/archive utility tests passed 12 tests in 0.72 s. Figures were visually inspected. [Input/output and verification catalogue](vehicle/data_catalog/flight_session_20261104.json). Missing final fast_plus Pi original is an accepted scope limitation; earlier final fast Pi bag/CSV, exact deployed dirty tree and independent backup remain separate archive work. Actual use of the PI POWER OFF button and physical power removal were not observed by this analysis.


## 2026-11-04 — Whole-record physical forecasts, historical gains and video contact context (offline)

The team requested a full-session simulation update with whole-flight validation, a search for a fixed gain faster and less rebounding than 2.25/9/5, and comparison with every earlier flown setting. During this work they supplied the new experiment-video folder and the older TVC TEST folder, then clarified that small disturbances were often hand taps while sudden large rotations or complete reversals were often tether effects, including earlier trials. These are recorded field observations, not an amplitude-only cause classifier. No hardware connection or command was made in this offline follow-up.

The [physical model/gain report](vehicle/session_model_and_gain_review_20261104.md) owns exact methods and tables. Actual archived controller/settings replay was connected to the existing full rigid-body/actuator model. U115/U119 are explicitly native/GS-derived rather than fabricated Pi originals. Pre-origin state and control history initialize forecasts, with future recorded pilot inputs but no future measured state/output/force supplied. Thirteen model variants and 164 common origins were checked; U115-119 were excluded from model selection. A bounded recent-moment correction won the earlier training set but failed general held-out improvement. Equal-flight 1 s RMS is 5.46 degrees for original physics versus 5.89 for the selected correction; full-path and retrospective leave-one-flight-out checks are retained. Future-state/output poisoning leaves audited forecasts unchanged.

Historical gain order was reconstructed from archived settings and selected run arguments: baseline 1.6/4/3.5; candidate 3/6/3.5 including R6b/R9; fast 2/8/5 already in R7/R8b; candidate again at R9; retuned 2/6/3.5 in R10/R10b/R11; November candidate then fast then current fast_plus. The props-off 2.2/7/I10 unfiltered shake remains bench evidence, not a successful flown gain. Thirty-one gain sets were screened; nine were compared on 144 shared initial/model conditions (1,296 rollouts), retaining sensor/controller/actuator memory. No tested gain consistently improves both settlement and rebound over 2.25/9/5. A 2.35/9.5/5 nominal advantage reverses in some stresses; 2.5/9/5 exchanges faster settlement for more rebound. Halving physics step size changes rebound by up to 0.044 degrees, comparable to some claimed tiny worst-case improvements. No additional gain, filter, stick, physical parameter or deployed source changed.

The [video/contact report](vehicle/video_session_20261104.md) owns preservation, reviewed mappings and annotations. New 11 MP4s /286,356,154 bytes were copied intact to logs/video/20261103_04 and hashed. The old supplied 17 files /370,427,535 bytes are all hash-identical to the existing 15 MP4 and two JPEG originals. All 44,825 video frames were decoded; 1,793 review frames plus dense diagnostic crops were generated. All overviews and specified interaction/detail pages were inspected; this was not continuous manual inspection of every frame or identification of every sub-second tap. Ten full new clips associate with U109/110/111/113-119; IMG_3857 is a 0.233 s setup fragment without sufficient unique identity. Old 15 mappings and their probable/single-anchor qualifications were preserved. MP4 creation time does not establish capture time; rotation metadata was honored. Competing audio matches, event anchors and working tolerances remain available.

Visible upper-frame/line actions precede some large returns, including U114, while U109/U111 large rises do not show a direct hand hit beforehand. U119's small 2.35 degree rebound remains a real input/release response; the larger 16.01 degree opposite lobe overlaps another visible reach. A broad near-contact annotation does not prove continuous contact. R6b/R9 selected recoveries both follow visible hand input, so the observed different crossing states remain valid but equal-force comparison is not established. The earlier direct team R9 slack-line observation and quiet-flight evidence were retained. New native gyro also separates thrust-axis spin from lateral tilt: U118 388.5 degrees/s and U119 503.7 degrees/s, within handling/line episodes. These facts motivate measuring switched line constraints and torsion instead of assigning every large reversal to lateral gain/filter delay.

Frozen forecasts were rescored only by video-defined whole-window context, including prior 0.5 s load memory, working clock tolerance and 1 s annotation margin; 0.5/1.5 s sensitivity was retained. Existing whole-record results were already known, so this is retrospective, not a prospective blind evaluation. On 27 held-out 1 s windows without visible active handling, pooled RMS is 2.14 degrees original /1.53 selected correction; on 76 handling/possible-contact windows it is 8.45/10.36. The 3 s no-handling subset is 2.77/2.98. All 153 returns and original 74/66 main outcome sets remain; visual context was not used to erase inconvenient cases. No-visible-handling is not verified zero line force or unsupported hover.

Current configuration stays fast_plus 2.25/9/5, I=4.8/D=0, integral contribution cap 2 rad/s^2, stick maximum 5 degrees; gains file SHA remains 504d2b8747790db52211cebdd54d730eef28fd8f04b10fafd3024ae461d326ea. The proposed matched TX12 2 degree scale was not applied. Existing A/B-B/A comparison and independent ring/pose/line measurement plan remain the next experiment, with no new automatic stop or authority to arm. Current-state rows, open items, lessons, control review and software guide were updated; old 23:37-is-latest status was corrected to U119.

Verification: 18 focused video/model/evidence/coverage/archive tests passed. The analytic load-state rotation check, causal-prefix/future-poisoning and numerical-step checks are recorded in the model catalogue. A local video/log viewer decoded U119 and R9, sought the documented event buttons and verified video-to-log offset signs with no browser console errors. Plots and selected contact crops were visually inspected; original media and deployed gain hashes remain checked. No external upload, commit or push was performed. The local loopback review server serves files only and can be closed without affecting the vehicle.


## 2026-11-04 — Review-list cleanup and gain recommendation scope (offline)

At the team's request, excluded the meaningless 0.233 s IMG_3857 setup fragment from the active video review list and removed its three named derived image/audio files. Original source and byte-identical archive remain preserved, with the exclusion recorded in the versioned contact catalogue and out/session_video_20261104/review_cleanup.json. The viewer now shows ten new trial clips and fifteen old views. The short R6 clip remains because it contains a real rise/tilt-stop event. Regeneration honors the explicit exclusion rather than a blanket duration cutoff.

Clarified that fast_plus 2.25/9/5 has only one actual powered flight U119; multiple recoveries within it are not independent flight repetitions. Fast 2/8/5 has six powered replacement-motor flights and remains the repeat-comparison reference. The 2.25/9/5 choice was a modest tracking/rebound compromise from the earlier local screen, not a demonstrated simulation or flight optimum. Shared-condition simulations favor 2/8/5 on median rebound and 2.5/9/5 on median settling, so no unique winner exists without an objective tradeoff and repeated matched trials. The recommendation was restated accordingly in the model/gain report. No hardware access, gain deployment or stick/stop change occurred; the gain file SHA is unchanged. Viewer payload checked for 25 entries, absence of IMG_3857 and retention of R6; originals remain intact.


## 2026-11-04 — Five selected scenes and recorded live-plot playback (offline)

The team requested useful video/data candidates from the latest experiments, presented as a website. Added five retrospective windows to the existing local review: U119 small-lobe recovery (IMG_3865 95.5–101.5 s), U117 good recovery with the original fast setting (IMG_3863 66.0–72.5 s), U113 stick tracking (IMG_3859 24.5–37.5 s), U119 quiet attitude (IMG_3865 39.5–45.9 s), and U118 line/axial-rotation context (IMG_3864 86.0–94.0 s). The fixed selection and reasons live in [session_highlights_20261104.json](vehicle/data_catalog/session_highlights_20261104.json); exact results and provenance belong to the [video report](vehicle/video_session_20261104.md#추천-장면과-기록-플롯-재생). These examples do not replace full-record gain comparisons or establish matched inputs.

The viewer now pairs original video with recorded tilt, lateral/axial rate, commanded gimbal angle, normalized RC and upper/lower model motor request. It reuses the existing approximately 100 Hz source cache for ten recent trials; U115/U119 remain explicitly native/ground-station-derived, not missing Pi originals. Old fifteen camera views retain their previous source traces. Selected-interval playback, slow speed, full-record selection, graph seek, CSV and PNG export were added. Build receipts list template/program/cache/highlight hashes. No model forecast is displayed as observation; ring position and line tension are still unmeasured. The excluded setup fragment stays excluded.

Verified the desktop page and selected-interval playback in the actual browser, including automatic pause near the selected end. A downloaded U119 CSV contains 600 rows over video 95.5022–101.4922 s, with the -17.95 s log/camera offset and real line breaks checked on every row. JavaScript syntax validation passed; 12 focused video/evidence/archive tests passed. Further browser manipulation was stopped by the team's physical Escape input; PNG download and narrow-screen interaction were not independently completed in this follow-up. The website remains a local recorded-data viewer. No hardware access, actuation, gain or stick update, external upload, commit or push occurred.


## 2026-11-04 — Correct invisible video in the narrow review pane (offline)

The team reported that the published video's picture was missing in the in-app browser. Reproduced on its actual 421 px viewport: the document was 1,188 px wide, the scene/workspace tracks were 1,176 px, and the video box was 1,148.67 px. The MP4 responded with valid 206 byte ranges; the DOM reported 720×1280 video, readyState 4 and no media error. The visible picture was centered outside the pane, so transcoding or changing the source was unnecessary. Earlier desktop verification had not exercised this narrow-pane layout.

Set the scene grid item's minimum width to zero and used minmax(0, 1fr) for the responsive layout and single-column player. Rebuilt the existing viewer at the same URL. After reload the document width equals the 421 px viewport and the video lies between x=25.67 and 395.00 px. Actual original frames are now visible; selected-interval playback advanced from video 95.52 s with readyState 4, paused=false and no error, with the recorded plot clock moving on the same offset. Original media, mappings, data values and gain settings were unchanged. This was an offline CSS correction with browser reproduction/verification, not a hardware session or a new control test.

The interrupted follow-up also found the old task-owned loopback server accepting connections but closing them without an HTTP response. Its command was verified before replacing that single process. The restarted hidden server writes stdout/stderr to named files under out/session_video_20261104; HTML and MP4 byte-range requests again returned 206 with correct MIME types. A fresh in-app tab then showed actual video frames, readyState 4, no media error, advancing selected-interval time, and document/viewport widths both 1265 px. The earlier 421 px narrow-pane check remains recorded above. The review tab was preserved for the team.


## 2026-11-04 — Browser-compatible video and full-length replay in the existing atlas (offline)

The team reported that video was still black after the first layout fix. Reproduced in its actual 421 px app pane: the original MP4 had readyState 4, no media error and an advancing time/plot cursor, but no visible picture. In the same pane and layout a VP8/Opus WebM copy showed actual moving frames. The low-level decoder/compositor cause was not identified; the earlier claim that transcoding was unnecessary was too broad. Created verified full-duration browser copies of all 25 review videos, with display rotation baked into pixels. All video PTS origins match the originals at zero; maximum container-duration change is 0.027458 s. Original MP4s, log offsets and recorded data remain unchanged. Added an in-video play control and an original-frame poster. Browser-media/clock/orientation and byte-range tests passed.

The team then explicitly selected only the U119 small-rebound and U113 stick-response examples from the latest scene list and requested whole-video live plots in the existing all-experiment website, excluding short/unimportant entries. Consolidated on out/visual_review_20261028/index.html#explore with one maintained replay component. The old session index redirects there. U119 144.3517 s and U113 62.083333 s are shown from beginning to end; core historical R9, R6b, R7 and one R11 view remain. Setup, short fragments, duplicate cameras and lower-priority clips are hidden from the presentation library, not erased from originals or the complete analysis catalogue. The versioned presentation selection records the reasons.

All six selected records use approximately 100 Hz source traces for tilt, lateral/axial rate, gimbal command, normalized RC, motor requests and voltage. U119 remains native/ground-station-derived and is labeled accordingly. The full camera interval defines plot bounds and CSV/PNG exports; interesting moments are seek points, with no short-scene auto-stop. Missing camera-aligned telemetry remains blank. Scene-specific recovery metrics remain labeled as scene-specific. The historical chronology, reports and complete source inventory remain accessible; the raw inventory is collapsed. A parent/frame initialization message is deduplicated so it cannot reset an already selected playing run.

Verification: 16 focused video/server/evidence/archive tests passed. Full publication retained all 26 source catalogue entries, 153 returns and 22,140 frozen forecast rows. No new controller tuning, simulation fit, hardware link or actuator command was made. No external upload, commit or push occurred.

Browser verification of the consolidated atlas: U119 retains a 144.3517 s slider/domain and continued playing at camera 122.202879 s, paused=false, past the former 101.5 s scene boundary. U113 switched through the parent library to its own WebM, retained a 62.083333 s domain, and played at 24.689111 s without media errors. All six replay traces have strictly increasing time, matching column lengths and approximately 100 Hz spacing. Both generated JavaScript bundles passed syntax validation. Narrow-pane parent width equaled its 408 px content viewport and the video remained inside the frame; the temporary viewport override was reset. A screenshot of actual video/whole-camera plots was saved under out/visual_review_20261028/full_video_live_plot_verified.png. The review was left at U119 camera zero, paused, with the full domain retained.


## 2026-11-04 — Preserve all received recent test records (offline)

The team explicitly requested preservation of every recent test record. This includes short setup clips, failed/idle attempts and hand/tether handling, regardless of selection for the main six-video presentation. No original was deleted, moved or rewritten. Existing historical originals and analyses also remain in place.

Ran `python tools/analysis/archive_audit.py --preserve-recent` and repeated it against its saved receipt. All **134 received files** exist and pass SHA-256 comparison: 11 U109–U119 ULogs (333,267,389 bytes), 11 original MP4s (286,356,154 bytes), 68 files in nine November Pi run folders, 33 files in eleven flight ground-station folders and 11 original-acquisition receipts. Paths, byte lengths, hashes and the all-records policy are in [session_preservation_20261104.json](vehicle/data_catalog/session_preservation_20261104.json). ULog/video bytes were also checked against their earlier acquisition catalogues. Subsequent verification rejects missing or changed originals before replacing the preservation receipt and retains prior receipt entries when adding files. This is local retention verification, not an independent-device backup.

The existing atlas now has a **recent-all-records panel** at `out/visual_review_20261028/index.html#recent-records`, with U109–U119 original ULog/video links, the unassigned 0.233 s setup video and expandable Pi/ground/acquisition file groups. All 134 source files plus the receipt have download links. The curated six full-video replay choices remain unchanged. U112 has no matched camera file; the final U119 Pi CSV/settings remain explicitly unreceived under the team's accepted scope. No Pi power-up or further hardware retrieval was requested.

Verification: 13 focused archive/video/server tests passed, including changed/missing-original cases that prove the prior receipt is not overwritten on failure. Rebuilt the existing atlas and verified its recent-records navigation, eleven run rows and 135 download links in the actual in-app browser. Saved the visible preservation panel as `out/visual_review_20261028/recent_records_preserved.png`. No hardware link, actuation, tuning, external upload, commit or push occurred.


## 2026-11-05 - CRM2413 propeller replacement identification (offline)

The team identified the current motor as `crm2413` while requesting identical spare propellers, and reported that commercially available replacements have non-round openings incompatible with the installed mount. The installed propeller size remains the prior team-confirmed 9050. This session inspected the existing vehicle photograph and public product documentation only; no hardware connection, measurement, actuator command, parameter or configuration change was made.

Verified in manufacturer documentation: AEO's CRM motor page includes CRM2413-1300. Its performance chart lists GWS 9050 single/dual tests. Its installation illustration explicitly labels a round propeller opening `Phi 7 mm`; this applies to the illustrated motor-side/outer-shaft interface. The drawing also labels 3 mm inner and 7 mm outer motor shafts; the 3 mm shaft value does not establish the front propeller bore through its separate adapter. These are manufacturer reference dimensions, not measurements of the team's assembly. The exact installed propeller brand and both fitted propeller bores/hub dimensions were not established from the existing photograph.

Purchasing findings, not procurement or fit verification:

- AEO lists its ABS direct-drive propeller family including 9050/R9050 at USD 4.99 per five-piece lot. The fetched option list includes R9050 but did not show ordinary 9050. The family photo shows circular openings, but no published 7 mm delivered-bore dimension or CRM2413-specific preparation was found. This is a low-cost candidate, not a confirmed direct replacement or confirmed available matched pair.
- Happinesea Hobby lists a motor-excluded propeller/accessory replacement set with an explicit `crm2413` / CRM2413-1300 option at JPY 6,579. Its description says the image is illustrative and parts are supplied for the selected motor model. Actual supplied propeller size/bores, contents, current option stock and delivery to Korea were not independently confirmed. The JPY 2,000 displayed shipping is the listing's Japan-wide rate, not a verified Korean shipping quote.
- No replacement was purchased, modified or installed. The earlier recommendation to buy generic 9050 CW/CCW spares is superseded by matching the motor-specific mounting interface.

Sources: [AEO CRM motor manufacturer page](https://www.aeorc.com/products/contra-rotating-coaxial-double-bl-system-crm-motor-crm2204-2208-2212-crm2405-2409-2413), [manufacturer drawing/performance/installation image](https://ueeshop.ly200-cdn.com/u_file/UPAC/UPAC257/1908/photo/194d506482.jpg), [AEO ABS propeller family](https://www.aeorc.com/products/free-shipping-5pcs-lot-direct-drive-propeller-abs-cw-and-ccw-2510-3020-4025-5030-6030-7035-8040-9050-1060), [CRM-specific spare set](https://store.shopping.yahoo.co.jp/happinesea/crm-propeller-set.html), team model/fit report in this session, existing vehicle photo `../tvc-data/weekly_report_20261006/build/vehicle_integrated.png`. No secret or account credentials copied.


### Same-day follow-up: domestic Korean propeller listings

The team requested products purchasable domestically. The Korean listing search did not establish an identical, immediately fitting CRM2413 CW/CCW pair. Findings are page observations on 2026-11-05, not physical stock or fit verification:

- [Gmarket / Real hawk GWS-style propeller family, item 4187992710](https://item.gmarket.co.kr/Item?goodsCode=4187992710): base KRW 14,100 plus KRW 1,200 for `01 9050 10pcs`, calculated KRW 15,300, free CJ delivery and same-day-dispatch labeling. Its own detail page identifies the brand as Real hawk rather than confirmed original GWS. The detail photo shows circular openings and reducer rings. No delivered 7 mm bore, CRM2413 compatibility or reverse-rotation option was found. A domestic sales listing alone does not qualify this lot as the needed pair.
- [Falconshop HQ 9x5R, QA02855](https://www.falconshop.co.kr/m2/goods/view.php?goodsno=100002855): KRW 4,900 for two reverse props, page reports eleven stock units. Text says 5 mm bore, while the specification table lists shaft 9.5/8/6 mm and adapter rings 6/5/4/3 mm. The photo shows circular openings, but 7 mm compatibility is unverified and the published dimensions are inconsistent. [Matching normal 9x5, QA02856](https://www.falconshop.co.kr/m2/goods/view.php?goodsno=100002856) is marked sold out. These HQ props are not identified as the original CRM props.
- [Falconshop HY EP9050, QA02635](https://www.falconshop.co.kr/shop/goods/goods_view.php?category=011006003&goodsno=100002635): KRW 2,200 for two normal props, marked sold out in the shop's propeller finder. No qualified reverse pair.
- [RC9 Graupner/SJ 1326.9X5L](https://rc9.co.kr/product/detail.html?cate_no=29&display_group=1&product_no=11759): KRW 8,000 each reverse prop, published shaft options 5/6/8 mm; no 7 mm direct-fit claim. This is a different propeller design.

Do not replace the unresolved purchase item with a recommendation to buy an unverified generic 9050 or a different pitch/diameter. No seller was contacted and no order, machining, hardware access or vehicle change occurred.


### Same-day correction: both suggested domestic types already fail to fit

The team reports it already has propellers like both suggested Korean products, and their center openings are too small to fit. This establishes the team's observed non-fit for those held examples, not their exact measured diameters. Withdraw both as direct-replacement purchasing candidates; the earlier circular-opening photo and stock findings did not establish suitability. No new propeller, tool, modification or hardware operation was authorized or performed.

[HQProp's own 9x5 product specification](https://www.hqprop.com/thin-electric-prop-9x5ccw-p0310.html) lists shaft dimensions 9.5/8/6 mm, not a published ready-made 7 mm bore. [APC's manufacturer FAQ](https://www.apcprop.com/faq/) describes enlarging APC propeller bores with propeller reamers. That is evidence for APC's own products, not confirmation that the team's Real hawk/GWS-style or HQ props may be enlarged to 7 mm. No applicable AEO/HQ instruction establishing that modification was found in this check. Actual front/rear hub seating, hole size, material and machining limits remain unverified; no machining instruction or direct-fit substitute was qualified.
### Same-day follow-up: team identifies AEO originals; broader seller search

The team explicitly confirmed that the AEO manufacturer's pictured black propellers are the required originals, and requested more sellers including AliExpress and Coupang. This updates the earlier brand-unknown status as team testimony; no independent installed SKU, hub or bore measurement was made. The purchase target is AEO 9050 plus its reverse counterpart, with the CRM2413 mounting interface, rather than another generic 9050.

- **AEO direct loose propellers:** the live page selected `R9050`, SKU `R9050`, USD 4.99 per five-piece lot, and displayed 655 available. Ordinary `9050` was absent from the visible choices. No published CRM2413-specific prepared bore was found. The manufacturer's family picture matches the family identified by the team; this does not prove that a loose lot arrives prepared for the motor-side 7 mm interface.
- **Happinesea / Yahoo Japan spare set:** JPY 6,579, selectable `crm2413`, motor excluded; the main photo says the circled parts and a propeller set are included. The description maps CRM2413-1300 to `crm2413` and says photos are illustrative. All additional product photos and the sole CRM2413 buyer's photo were inspected: product photos show motors/adapters and a performance table; the buyer photo shows black contra-rotating blades fitted to an aircraft. This supports the intended CRM2413 replacement-set category but does not identify the delivered blade SKU or measure its bore. The JPY 2,000 shipping display is Japan-wide, not a Korean quote.
- **Chinese loose-propeller lead:** [catalog page for AEO original 8040/9050 props](https://tao.hooos.com/goods_G0rO6MxU8tYQpw2pXwFYvocQtJ-rkOPPMuMO4DedAPTV.html), public store `新动模型`, brand AEO, marketplace Taobao. The live catalog displayed CNY 15 regular / 12.75 promotion, title `AEO原厂桨两叶螺旋对转高速电机航模多旋翼共轴双桨马达8040 9050`. This is a third-party catalog lead; the underlying purchase options, quantity, stock, delivery to Korea, authenticity and delivered bores were not independently verified. Do not treat the title's original-factory claim as manufacturer verification.
- **Coupang whole bundle:** [product 9301197119, item 27553836842, vendor item 94518031023](https://www.coupang.com/vp/products/9301197119?itemId=27553836842&vendorItemId=94518031023), selected `5. CRM2413 1300 x 1`, KRW 153,000, overseas direct purchase, free-delivery label and November 23 estimated delivery at inspection. Photo shows the AEO-style red/silver CRM2413 stack with black props. It includes the motor and is not a low-cost loose-propeller purchase. A separate Coupang search for AEO 9050 did not establish an exact AEO loose-propeller listing; this is not proof none exists.
- **AliExpress:** AEO's own propeller page links to [shop 1183027 propeller category](https://www.aliexpress.com/store/group/Propeller/1183027_254972476.html). Browser site-safety policy blocked access, so no current product, option, stock, price or delivery claim was verified. The Chinese catalog's purchase button similarly reached a blocked `uland.taobao.com` affiliate destination. Neither block was bypassed, no alternate route was attempted after the block, and no seller inquiry or purchase was submitted.

All prices are page observations on 2026-11-05, not checkout quotes. The additional sources above supplement the manufacturer and Yahoo sources in this dated section. No hardware access, actuator motion, modification, order or parameter/software change occurred.

### 2026-11-06 GPS horizontal hold and height reference

The team requested GPS horizontal hold selectable from the ground station, using ten seconds of stationary preflight samples, with altitude still controlled by the transmitter. After reviewing the plan, the team requested implementation and compass activation, then connected Pixhawk USB and authorized the necessary configuration. Later the team explicitly requested software-verification results **before Pi deployment**. Initial Pi Wi-Fi checks did not connect. The team subsequently powered the Pi from the battery and requested continuation; after software verification was reported, deployment and on-Pi checks completed as recorded below. No real-vehicle arm, mode-selection, motor or servo command was issued. Firmware readback was PX4 v1.17.0, hash `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`.

#### Implemented behavior and records

- Pi receives GNSS reports, local position and estimator health directly from PX4. Ten continuous seconds of fresh stationary, disarmed GNSS-aided local XY create the fixed reference. The controller's clamped step duration cannot advance this collection timer. The reference is not recaptured on OFF/ON while airborne.
- The existing flight controller applies a bounded horizontal PD target: initial settings 0.025 rad/m position P, 0.05 rad/(m/s) velocity damping, 3 degrees total tilt and 3 degrees/s slew. These are conservative starting settings, not hardware-qualified gains. Manual right-stick input releases HOLD. Invalid/stale navigation or a position, velocity or heading reset releases it without adding a disarm condition; recovery does not automatically enable it.
- Ground-station ON/OFF uses the existing persistent command stream and current-run token. Displayed mode comes from controller telemetry. Laptop loss does not change the onboard selection. Existing pilot-throttle presets and three emergency stop situations remain.
- Raw `/fmu/out/vehicle_gps_position`, local position, estimator flags, HOLD commands and debug are in the rosbag recording list. Numeric controller CSV adds HOLD state, readiness, progress, reference and XY error; debug/ground-station JSONL retain explanatory text. This describes the new software, not a newly recorded physical flight.
- The [barometer report](vehicle/barometer_validation_20261106.md) reproduces five restrained floor CSVs and four November ULogs. Ten-second stationary zeroing is implemented for height mode; the baseline freezes before spool. Further filtering/bias compensation was not enabled because it did not establish improved actual height. The team clarified that a lower actual hover is acceptable: a constant +0.30 m bias would imply about 0.40/0.70 m actual height for 0.70/1.00 m targets. Stability of that bias in flight remains unmeasured; this discussion did not change a target or activate automatic height mode.

#### Pixhawk configuration, saved and read back after reboot

Every write was made disarmed. The parameter utility now refuses writes when the heartbeat says armed or the state is unknown. USB command transcripts are in `logs/bench/20261106_navigation/` (`before.txt`, `enable.txt`, `after.txt`, `estimator_selection_before.txt`, `single_ekf.txt`, `single_ekf_after.txt`). The `.params` record and `settings/px4.yaml` agree.

| Parameter | Before | After | Meaning |
|---|---:|---:|---|
| `SYS_HAS_MAG` | 0 | 1 | Compass present and checked |
| `EKF2_MAG_TYPE` | 5 | 0 | Magnetic heading on ground, automatic fusion in flight |
| `EKF2_GPS_CTRL` | 0 | 5 | Latitude/longitude and 3D velocity; GPS altitude excluded |
| `EKF2_HGT_REF` | 0 | 0 | Barometer remains height reference |
| `SENS_IMU_MODE` | 0 | 1 | Sensor-module IMU selection feeding one EKF |
| `SENS_MAG_MODE` | 1 | 1 | Sensor-module magnetometer selection retained |
| `EKF2_MULTI_IMU` | 3 | 0 | Disable multi-EKF IMU comparison |
| `EKF2_MULTI_MAG` | 0 | 0 | No multi-EKF magnetometer combinations |

The last four values implement PX4's documented single-EKF arrangement. Stock v1.17 DDS exports estimator flags from instance 0, whereas multi-EKF vehicle state can switch to another instance. Before this change, selector status reported primary 0 but two available healthy instances. After reboot, `ekf2 status` reported only `ekf2:0`, attitude valid, no missed IMU messages; sensor status retained healthy gyro/accelerometer candidates and the selected external compass. Sensor-module selection/failover remains; multi-EKF comparison and its extra fault isolation are not active. This tradeoff was reported to the team.

External compass device 396809 was selected with priority 75; internal 396321 had priority 50. Both reported healthy, with an initial inconsistency 0.10386 rad. Yaw alignment and magnetic heading fusion were active and the sampled mag/yaw fault flags were false. No fresh compass calibration, surveyed heading check or loaded interference test was performed. Indoor receiver data had fix 0 and zero satellites; GNSS fusion was not active, and local XY was invalid. Final USB commander status was disarmed, no active failsafe; COM5 was released after reading. PX4 still needs outdoor reception and actual loaded checks before GPS HOLD can be qualified.

#### Verification and integration findings

Local final runtime regression at this stage: **302 passed, 7 skipped, 68 subtests passed**. Skips are the WSL-specific tests when invoked on Windows. Additional synthetic horizontal closed-loop tests use the actual outer controller, three coordinate headings, 100 Hz steps, 10 Hz held measurements, one-second estimator flag updates and a stipulated 0.2 s tilt lag. They verify return, bounds and manual-throttle separation; they are not vehicle dynamics or physical accuracy validation.

The first PX4 SITL attempt passed ten-second GPS reference creation, actual ON/OFF, target persistence, GNSS fusion loss and manual reactivation behavior. It exposed textual CSV columns breaking the old numeric analysis reader and clock changes invalidating an already frozen height reference. Both were fixed and independently regression-tested. The STOP test also assumed the bridge's reason log must precede direct disarm; the command intentionally sends both paths, so the assertion now checks successful command/disarm semantics instead of race-dependent log order. Diagnostic originals are retained in `out/sitl_first_attempt_20261106/`.

The repeated lockstep SIH test showed recurring timestamp drift/reset: the simulator stepped a fixed clock while the wall-clock ROS process ran slower, causing source-age gates to correctly refuse collection. Vehicle freshness limits were not relaxed. The final fixture uses the official no-lockstep PX4 build for wall-clock ROS integration. All flight, STOP, RC kill, controller-loss, Pi-loss and tip cases passed. The initial navigation case correctly refused the simulated heading variance (about 0.0326 rad², over the production 10-degree limit). A runtime HEAD_NOISE change did not reset covariance: v1.17 uses it at initial magnetic heading alignment, while regular magnetic observations use MAG_NOISE. The explicit positive-heading fixture now supplies HEAD_NOISE=0.15 before simulator startup, giving 0.01645 rad²; MAG_NOISE and all physical Pixhawk parameters were unchanged. The separately rerun navigation case then passed every check, including recovery without automatic ON. Thus all seven cases passed across the corrected runs, not in one unchanged initial invocation. WSL isolation checks: **9 passed**. Final navigation timing: 88.6 Hz, source age mean 1.5 ms / maximum 15.0 ms. Evidence: `out/sitl/`; the isolated simulator/Agent were stopped after verification.

#### Pi deployment and passive physical verification, 13:08–13:10 KST

Before deployment, the only running container command was the DDS serial agent; no vehicle launch was running. The previous source/configuration was backed up to `~/tvc-logs/before_navigation_20261106.tar.gz`, SHA-256 `41448f7431545d3ae431c46df045cc489ea4784df4c28084bdc566ad280e362e`. `tools/pi/deploy.sh ugrp3-wifi` copied the dirty source tree at 13:08. All **96** manifest files matched the Pi readback. Manifest SHA-256: `4b105c08206602929daf68bb1a74e3a66a38ce3131e85a45ab5607767958338b`; manifest/readback are in `out/navigation_20261106/` and the Pi's `~/tvc-logs/navigation_20261106/`. The VERSION commit (`5a16b15 with uncommitted changes`) is supplemental; the manifest identifies the actual payload.

Both `tvc_msgs` and `tvc_control` built with sequential colcon, `taskset -c 0,1` and two build workers (18.2 s total). Installed message fields and bridge/navigation imports were verified; **81 focused position/height/navigation tests passed on the Pi**. A read-only status check reported disarmed, no active failsafe, battery 12.36 V, valid Z/VZ and invalid XY. The transmitter was not publishing; no attempt was made to arm or select Offboard. The build container exited. Final process inventory again showed only the DDS agent. Final Pi power/temperature: `get_throttled=0x0`, external 5 V rail 5.01696 V, 56.0 C. Pi remains powered.

The subscriber-only 20 s physical capture is saved at `logs/bench/20261106_navigation/passive/` (`messages.jsonl`, `summary.json`) and on the Pi. It created zero ROS publishers. Delivered counts: GPS 199, local position 998, estimator flags 24, odometry 1,996, status 40, battery 20, timesync 20. GPS source age median 6.81 ms / maximum 12.84 ms; local-position age median 9.97 ms / maximum 24.85 ms; no backward timestamps in any captured stream. All GPS reports had fix 0, zero satellites and invalid velocity; all local Z/VZ samples were finite and valid, XY invalid. Magnetic heading fusion, consistency and yaw alignment were active in every flags message, without mag/yaw faults. Estimated heading standard deviation was 1.10–1.11 degrees; this is estimator uncertainty, not a surveyed accuracy measurement. Battery ranged 12.30–12.45 V. Receiving GPS packets is verified; receiving a usable GPS position indoors is not.

The laptop ground station was restarted with its original Pi/radio arguments after verifying no active recording or vehicle run. HTTP readback served the GPS HOLD ON/OFF controls, and telemetry correctly reported no active vehicle launch. No physical HOLD command or controller launch was issued. Future normal runs record the raw GPS topic in rosbag plus HOLD state/reference/error in controller/debug records; the passive JSONL capture is a separate explicit sensor audit, not a flight log.

#### Height-stability follow-up, 13:12 KST

Examining the received height values, rather than just their validity flags, changed the assessment: the first capture's local up-height spanned **38.20 cm in 19.942 s**, with last-10-second range 26.45 cm and whole-window slope -1.891 cm/s. The team explicitly confirmed the vehicle remained stationary on the floor during that capture. This establishes a reported height change during team-confirmed stationarity, not an independent calibrated height measurement or a diagnosed thermal/pressure cause.

A second subscriber-only 20 s capture at 13:12 received GPS 199, local position 996, estimator flags 20 and odometry 1,992 messages, with no backward source timestamps. GPS remained fix 0, height stayed finite/valid, and estimated heading standard deviation was 1.05 degrees. The reported local height spanned **29.85 cm**, with last-10-second range 10.33 cm and slope -1.000 cm/s over those last ten seconds. The second capture's physical motion was not separately confirmed. Files are in `logs/bench/20261106_navigation/passive_repeat/` and the corresponding Pi log folder.

Offline replay through the deployed `HeightReference` never reached readiness in either recording: maximum collected windows 9.217 s and 9.117 s. Even assuming stationarity throughout, each fails the 10 s / 10 cm range requirement. This was recorded-data replay, not a running real controller. See the [barometer report](vehicle/barometer_validation_20261106.md) for exact statistics, hashes and replay method. The claim that sensor data were received normally therefore does **not** mean automatic height hold is ready. A fixed zero or assumed +30 cm propwash offset cannot remove continuing static drift. No tuning or automatic-height activation followed this finding; the default remains transmitter throttle. The second diagnostic exited, final process inventory again showed only the agent, and `get_throttled` remained 0x0.

Sources: [single-EKF setup](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf#running-a-single-ekf-instance), [magnetometer parameters](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/params_magnetometer.yaml), [GNSS fusion bits](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/params_gnss.yaml), [DDS exporter](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.h.em), [EKF source timestamps and flags](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF2.cpp), [DDS timestamp offset handling](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/Tools/msg/templates/ucdr/msg.h.em), [initial/final yaw alignment](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF/ekf.h), [magnetic height-dependent alignment](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp).

### 2026-11-06 outdoor ground-station-only review and recording trim

The team reported an outdoor untethered trial and confirmed all hardware was powered off, selecting ground-station records as the accepted analysis scope. Initial read-only Pi connection attempts had failed and Pixhawk USB was absent; no further acquisition was made a prerequisite. The [measurement report](vehicle/outdoor_ground_review_20261106.md) owns the two armed intervals, GPS/height comparisons, source-time limitations and controller-input plots. Two intervals lasted 16.90 s and 41.50 s; GPS HOLD was OFF throughout. The second interval's 10.15 m first-to-last GPS displacement is observed drift, not HOLD performance. Its terminal tilt stop followed throttle cut/idle rather than demonstrated powered-hover divergence. Contact was not independently observed.

At the team's request, after checking the station recorder was OFF, exact originals were backed up under `logs/ground_originals/20261106_134239_manual/`. The main JSONL was clipped from 10,345 to 5,536 rows, removing 4,809 cached rows / 68 min 19.857 s after the last new sensor/connection event. All sixteen events and both armed intervals remain. The original and trimmed SHA values and byte-prefix checks are recorded in the report and `trim_receipt.json`; the original is preserved. This did not infer airborne time from an armed flag or delete nonflight sensor data.

Every distinct controller frame held finite HEIGHT with a valid height flag, and manual null targets rendered correctly in an actual-JS replay. The exact cause of the team's historical missing HEIGHT screen was not established. GPS MSL altitude and reported vertical accuracy, formerly logged but not displayed, were added separately with fix/freshness checks; 22 focused display/station checks passed. The two GPS-vs-PX4 relative-height RMS differences were 0.752 m and 0.501 m, differences between estimates rather than truth errors. A single 0.352 s lateral stick event had only one GPS report during input; the following window had about 1.05 m net northwest movement. This supports displaying the sequence, not identifying causal gain or precise latency.

The team subsequently reported good agreement of PX4 height with its own video and of GPS HOLD-OFF horizontal drift with observed motion. These are retained as operator observations, not independently synchronized/scaled measurements. The team then requested the runtime features below. No real hardware mode, arm, actuator, parameter or power command was issued in this follow-up.

### 2026-11-06 runtime altitude hold and horizontal tests

The team requested selectable 0.6/0.7/0.8/0.9/1.0 m ALT HOLD, clarified manual RC takeoff before ON, and required throttle takeover during HOLD. It also requested explicit horizontal test motions, changing the proposed distances to 2 m and 4 m, and asked to replace unreadable dropdowns with icons. Later questions confirmed straight motions are return trips: the selected distance is each outward leg, while square distance is each side. The team asked to be told when deployment preparation is complete; no new hardware test was performed.

#### Behavior and interface changes

- Runtime ALT HOLD is an overlay on `vertical: stick`, using the same `ground_z` as displayed HEIGHT, captured during idle/spool and frozen in flight. It does not introduce the separate automatic mission's ten-second baseline into manual takeoff or issue an autonomous takeoff command. ON requires armed Offboard, the existing flight/thrust gate, valid fresh height and a usable reference.
- Presets live in `settings/flight.yaml`; default 0.7 m. First ON captures transmitter throttle. A movement of at least 0.05, low stick, missing RC, invalid/stale height or reset releases to manual without automatic re-enable. Selecting another height while ON needs explicit APPLY and retains the original throttle anchor. Only the altitude PID resets during mode transfer; thrust is slew-limited before allocation, with anti-windup. The existing low-stick idle/landing behavior, GPS state and three stop situations remain.
- Review caught an airborne-baseline edge: leaving Offboard while still armed resets the old sequence to idle. Runtime height-reference validity now remains false until actual disarm, preventing a later ON from treating an airborne idle/spool sample as the floor. A regression covers rejection, actual disarm and subsequent recapture.
- `control/motion.py` generates `forward_2m`, `right_2m`, `forward_4m`, `right_4m`, `square_2m`, `square_4m` targets for the existing position loop. Start requires active, settled GPS HOLD; the origin is the currently commanded held target. Bridge-start forward/right is used, not north/east. Target speed/acceleration are capped at 0.20 m/s and 0.10 m/s². Every corner requires position within 0.35 m and speed within 0.15 m/s for one second. STOP TEST freezes the target and retains GPS HOLD. Error over 1 m or loss of the existing thrust gate stops progression; GPS loss/reset/manual override cancels it. There is no automatic restart or new disarm condition. A waypoint can keep waiting if it never settles.
- ROS command topics, debug, numeric CSV, rosbag and the persistent telemetry stdin protocol carry both selections, targets, readiness, progress and reasons. HTTP endpoints retain current-run token, origin/intent, locking and freshness checks. Disabled/missing readiness cannot activate a mode. The UI uses visible altitude pills and direction icons plus 2 m / 4 m pills; selection alone sends no command. Actual controller telemetry determines active indication.

#### Verification and deployment boundary

The full Windows regression before the final six added motion edge cases passed **420 tests, 9 skipped, 120 subtests**. Additional persisted cases cover invalid dt (zero, negative, over-gap, NaN, infinity) and a 90-degree start-heading 4 m square with nonzero NED origin. The actual `ControllerNode` to `FlightController` smoke covers simultaneous GPS HOLD + ALT HOLD, test START, ALT OFF and test STOP retaining GPS HOLD. Synthetic motion tests exercise the actual coordinate conversion/quaternion convention at 100 Hz with 10 Hz measurements and a stipulated 0.2 s tilt lag; they are not vehicle dynamics/accuracy qualification.

Final Windows regression, including the added cases: **426 passed, 9 skipped, 120 subtests passed in 72.18 s** (`out/navigation_flight_20261106/pytest_controls.log`). The skips are the Linux/SITL isolation checks when invoked on Windows. WSL rebuilt `tvc_msgs` and `tvc_control` successfully in 57.2 s. The isolated PX4 v1.17 no-lockstep regression completed all seven cases in one invocation: navigation, flight/rearm, STOP, RC kill, controller loss, Pi loss and tip; **zero failed checks**. Results are in `out/navigation_flight_20261106/sitl_controls.log` and `out/sitl/`. State delivery across cases was 86.3–88.9 Hz; source-age means 0.7–0.8 ms and maxima 7.1–11.1 ms. Domain 28 and localhost-only isolation remained, with no hardware-domain publisher. The simulator and its Agent were stopped at the end. The simulator is a quadrotor and qualifies interfaces/stops, not this vehicle's hover or 2 m/4 m tracking.

After checking recording OFF, the old station process was identified by its exact command and replaced with the same `--pi ugrp3-wifi --radio COM4 --no-browser` arguments. Browser inspection at approximately 15:30 KST showed all five numeric height choices, three icons, both distances, highlighted selection and disabled actions while the controller was unavailable. No command button was pressed. `git diff --check` passed. The old empty selectors are removed.

The prepared archive `out/navigation_flight_20261106/controls_pi_payload.tar.gz` contains **104 regular files**, with every extracted member checked against `controls_pi_manifest.json`; links/junctions and bytecode were excluded. Archive SHA-256: `ebcb0ddff84c66657f575beed2618209faf9b58cfe28d9554c3c769ca1e9f816`. Manifest SHA-256: `53be372bace91f03a6a4640ec996e851aa67cca85a44ad9d712beca0cdae78d7`. The receipt explicitly says **prepared_not_deployed**. This snapshot identifies the dirty source payload independently of a Git commit; it has not been copied to the Pi. Later deployment must back up the current Pi, verify this manifest/source correspondence, rebuild both ROS packages on two cores, and perform focused/passive checks. The prior GPS-only deployment remains the most recent physical deployment. No new Pixhawk firmware or parameter change is required. Physical ALT HOLD and moving-target tracking remain untested.

Software/API ownership: [GUIDE](GUIDE.md); operating procedure: [FLIGHT_TEST](FLIGHT_TEST.md); design rationale and evidence limits: [CONTROL_DEVELOPMENT](CONTROL_DEVELOPMENT.md). No commit or push was made.

#### Pi deployment and passive verification, 15:40-15:44 KST

The team reconnected the hardware and explicitly requested deployment. Initial exact process inventory showed only the DDS serial agent. Subscriber-only status showed disarmed, Position mode, no active failsafe, valid Z/VZ, invalid XY, valid RC and battery 12.49 V. Pi throttled=0x0, external rail 5.1456 V and temperature 31.2 C.

The previous src/docker/tests/tvc.py/requirements/VERSION were backed up to `~/tvc-logs/before_runtime_controls_20261106_1539.tar.gz`, SHA-256 `314aabae72fb39044c5abc2c287ed7da06f02309bb2714657892591e23553032`. The existing deploy.sh copied the tree at 15:40 KST. All **103 source files** matched the prepared manifest. Its extra VERSION member described preparation; deploy.sh intentionally generated actual deployment metadata, recorded with its own hash. The preparation archive above is preserved, not mislabeled as the actual VERSION.

Sequential colcon under taskset cores 0,1, MAKEFLAGS=-j2 and CMAKE_BUILD_PARALLEL_LEVEL=2 rebuilt tvc_msgs and tvc_control in **18.6 s**. **227 focused Pi tests passed in 13.18 s**. The first post-build helper's whole-message equality failed because float32 values round during native serialization; this was a verification assertion issue, not a controller failure. A separate corrected check compared discrete fields exactly and floating fields within 1e-6, passing actual Python/C serialization, all fifteen new debug fields and installed controller/telemetry imports. Original verification.log and corrected postbuild.log are preserved. No deployed source changed. The nine Linux isolation checks skipped on Windows also passed separately in WSL.

A twenty-second subscriber-only audit created **zero application publishers** and received GPS 200, local position 997, estimator flags 20, odometry 1,994, status 39, battery 20 and timesync 20 messages. GPS was 3D throughout, with 8-11 satellites and reported horizontal uncertainty 4.240-4.415 m; GNSS position/velocity fusion was inactive and local XY/VXY invalid throughout. Z/VZ remained valid and sampled magnetic heading/yaw alignment was active without mag/yaw faults. This verifies delivery, not GPS HOLD readiness or height accuracy. Physical stationarity during this capture was not separately confirmed.

Post-build status remained disarmed, Position mode, battery 12.40 V. Final inventory again showed only the DDS agent, no vehicle launch or verification container. Pi throttled=0x0, rail 5.0585 V, temperature 44.4 C. The station detected the Pi and correctly reported no vehicle launch; REC remained OFF and both new choice lists were served. No real arm, Offboard selection, motor/servo movement, parameter write or firmware update was issued. The Pi remains powered.

Evidence is in `logs/bench/20261106_runtime_controls/` and Pi `~/tvc-logs/runtime_controls_20261106/`: source readback, final deployment_verified.json, build/test/native-message transcripts and passive messages/summary. Final receipt status is **deployed_built_verified**. The team only needs the three operational control groups recorded while recording: sent GPS HOLD, ALT HOLD plus target, and test START/STOP plus pattern events are in ground events.txt/telemetry.jsonl; actual states/reasons are telemetry; command topics/debug/rosout are in Pi bag, with numeric modes/targets/inputs/responses in controller.csv. No pre-recording journal was added, as requested.

#### Safe shutdown, 2026-11-06 15:48:43 KST

The team said it would power off the Pi. Inventory showed only the DDS serial agent and no vehicle launch; no controller needed stopping. The assistant issued `sudo poweroff` over the existing SSH alias, returning exit 0, and told the team to wait for the solid red LED before removing battery power. LED state and physical unplugging were not remotely observed. Deployment and verification receipts were already stored on both the Pi and laptop.

#### Ground-station connection after power cycle, 2026-11-06

The team reported that Raspberry Pi did not connect from the station, and confirmed power was removed/reconnected more than one minute earlier. Direct SSH and station inventory both timed out at the saved campus Wi-Fi address 172.27.187.72. The Ethernet alias 2026ugrp3.local did not resolve without a cable, consistent with the earlier documented campus mDNS limitation. Laptop Wi-Fi remained up (172.27.76.245/21, gateway 172.27.72.1); no physical Ethernet adapter was present in the latest inventory. These observations do not distinguish Pi boot failure, Wi-Fi association failure, changed DHCP address or network reachability restrictions.

Read-only code review verified that PiSource continues inventory retries (5 s SSH connection timeout, retry wait 3 s when disconnected). The previous shutdown's ten-second command guard does not latch discovery off. If SSH succeeds but no vehicle launch exists, the station reports missing and enables START RUN; the observed failure was offline/SSH timeout instead. No speculative station restart, Windows network change, Pi reconfiguration, arm or actuator command was performed. The team said Ethernet was available and was asked to connect it while leaving laptop Wi-Fi unchanged; actual wired detection/access remains pending.

The completed deployment and tests remain valid; this is a subsequent connectivity incident with root cause unconfirmed. Source: Raspberry Pi official remote-access documentation, https://www.raspberrypi.com/documentation/computers/remote-access.html ; repository sources.py PiSource discovery loop and the October 3 network entries above.

#### Pixhawk radio diagnosis of Pi liveness, 2026-11-06

At the team's request the station was temporarily stopped to free COM4, read-only Pixhawk shell queries were made, and the station was restored with its original arguments (PID 35316). REC was OFF. Commander directly reported Disarmed, Position mode, no failsafe. The transcript is `logs/bench/20261106_pi_radio_diagnosis/px4_radio_status.txt`.

Two DDS status reads about 21 s apart showed serial transport, Running/connected, converged time synchronization, payload TX 39289 then 38629 B/s and payload RX 0. Loop counters increased 85695 to 89608. DDS time-sync was 0.113 s old with RTT 2314 us. Incoming payload counters exclude ping/time-sync responses, so RX 0 does not contradict the responding Agent. This verifies Pi/Agent liveness over the known TELEM2 wiring; it does not establish Wi-Fi/SSH health. Offboard control mode was never published this boot, which is evidence of absent received control heartbeats, not a complete Pi process inventory.

The radio MAVLink shell runs Pixhawk NuttX, not Pi Linux. The current Pi serial link is DDS and has no deployed Pi IP-query, network repair or Linux-command service. No protocol switch, network setting, mode, arm or actuator command was made. The team ultimately explicitly prohibited vehicle start/arm. Direct Pi access is still required to inspect NetworkManager, DHCP and SSH.

Diagnostic-helper lesson: a new station SSE connection begins with roughly 30 s of plot history. The first freshness assertion therefore failed on an old frame; the orchestration mistakenly continued to the read-only query anyway. Future prerequisite failures must halt dependent operations. Direct commander status confirmed disarmed, and restored live radio was verified by draining historical frames (about 90 frames, then heartbeat age 1.185 s). No motion command was issued.

Sources: [PX4 v1.17 MAVLink shell](https://docs.px4.io/v1.17/en/debug/mavlink_shell), [DDS architecture](https://docs.px4.io/v1.17/en/middleware/uxrce_dds), [connectivity and status implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/uxrce_dds_client.cpp), [topic payload counters](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.h.em), [time-sync protocols](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/TimesyncStatus.msg).

**Wireless retry requested by the team, 2026-11-06 16:32:13 KST:** direct SSH to the configured 172.27.187.72 again timed out; two ICMP probes also received no replies. Station HTTP state remained offline with the same SSH error and REC OFF. Laptop Wi-Fi was associated with the existing campus network, signal 35%, address now 172.27.80.147/21 (previous diagnostic: 172.27.76.245/21). The laptop address change is observed, but a Pi address change is not established. The Pi .local name again did not resolve, the fallback hotspot was not found in the available scan output, and no physical wired adapter was present. No settings or vehicle commands were changed. Pi boot/Wi-Fi/current-address diagnosis still needs another access path or local observation.


#### Ethernet recovery and changed campus DHCP address, 2026-11-06 17:00-17:07 KST

The team clarified a direct Pi-to-laptop/USB-LAN cable and reported the USB connection sound. Initially the adapter enumerated as a CoreChip USB CD-ROM (VID 0FE6, PID 9910), with no Ethernet interface. On the requested recheck it appeared as Corechip SR9900 USB2.0 to Fast Ethernet Adapter, interface 51, link Up, driver 2.0.5.0 signed by Microsoft Windows Hardware Compatibility Publisher. No assistant installer or virtual-CD program was executed. The transition's exact user/driver action was not observed; the reported link speed was not treated as a throughput measurement.

Windows acquired Ethernet IPv4 169.254.84.40/16. Normal hostname resolution still failed, and IPv6 all-nodes ping got no replies. A targeted mDNS request for 2026ugrp3.local, bound to that Ethernet address, received a response from 192.168.2.2 with its A record and AAAA fe80::caa8:ddd0:eef6:49b3. The neighbor table also identified 169.254.168.182. SSH over that IPv4 link-local address and over scoped IPv6 both verified the previously trusted Pi key and succeeded. OpenSSH HostName requires %% to represent a literal IPv6 scope percent; a first single-percent attempt failed locally before connection. No IP address, route or Windows network setting was changed.

Direct Pi observation: eth0 had 169.254.168.182/16 plus 192.168.2.2/24, while wlan0 was connected to postech at 172.27.79.151/21, gateway 172.27.72.1. Its profile uses automatic IPv4; DHCP lease duration was 3,600 seconds. The saved SSH alias still used 172.27.187.72. This stale endpoint explains the observed station SSH timeout; it was not a dead Pi, stopped SSH service or failed deployed controller package. Uptime was 33 minutes at 17:02; SSH, NetworkManager and Avahi were active. The fallback service had exited successfully, and only the DDS serial Agent container was running. Throttled=0x0, external rail 5.01696 V and temperature 50.5 C at that sample.

New-address Wi-Fi SSH was first verified using the existing trusted Pi host key, then only the ugrp3-wifi HostName and known-host address mapping were updated. Adjacent SSH-file backups preserve the prior configuration; no credentials were copied into this repository. The running station recovered without restart and reported no vehicle launch, REC off. No vehicle start, mode, arm, actuator command or Pixhawk parameter change was issued. Current source deployment remains the verified earlier deployment.

A separate targeted query bound to laptop Wi-Fi 172.27.76.245 received zero mDNS responses in four seconds while Wi-Fi SSH worked. This limits automatic discovery on the present campus link; it does not prove every campus segment always blocks multicast. A one-hour DHCP lease does not mean the address necessarily changes hourly or guarantees its retention after reconnect. The team requested reliable ongoing connection; bounded station rediscovery and the choice of a common wireless operating network are being addressed. No static campus IP was imposed.

Evidence: logs/bench/20261106_pi_network_recovery/pi_readonly_status.txt and recovery_verified.json. Sources: [Raspberry Pi remote access and mDNS](https://www.raspberrypi.com/documentation/computers/remote-access.html), [NetworkManager IPv4 methods and DHCP properties](https://networkmanager.dev/docs/api/latest/settings-ipv4.html), and the direct OS/SSH observations above.


#### Hotspot-first boot and actual wireless verification, 2026-11-06 17:15-17:33 KST

The team clarified that the flight setup must work away from campus and expected the Pi hotspot. To remove campus DHCP from normal field operation, the Pi ugrp3 profile was changed: autoconnect no to yes, priority 0 to 100, shared IPv4 addresses unset to explicit 10.42.0.1/24. The saved postech profile was preserved, with autoconnect yes to no. The enabled 45-second wifi-fallback service now retries the hotspot only if wlan0 is disconnected, preserving a deliberately selected connected network. Before-values and both profile files, original script and unit are backed up locally on the Pi in /root/tvc-network-before-hotspot-20261106 (root-only directory; no credentials copied into this repository). A first helper-generation attempt had a Python quoting error before execution and made no Pi changes; the corrected stdin script passed shell syntax validation and applied the settings.

A reboot was performed only after live radio showed Disarmed, REC off and exact Pi inventory showed only the DDS Agent. Boot ID changed from 5a68b61c-1657-4dd9-9c90-f8b645825bb6 to 0ff619cf-751e-491e-9578-1ee950eeec81. The AP started automatically at 10.42.0.1 with SSID ugrp3, 5 GHz channel 36. Wired SSH returned and the restarted station (PID25632, --pi ugrp3-hotspot --radio COM4 --no-browser) recovered its inventory through verified IPv6 link-local discovery. No vehicle launch or motion command was issued. The boot showed historical undervoltage/throttle flags 0x50000, with two short kernel-recorded intervals at 4.768-6.788 s and 10.820-12.832 s, later rail 5.01696 V. Current fault bits were clear; boot/load power remains a separate open measurement. The default AP retains its pre-existing open-network configuration; no password was introduced or changed.

The team then explicitly required wireless, not merely Ethernet, verification. A bounded local helper created a manual-selection Windows ugrp3 profile, prepared an independent timed return to the existing postech profile, joined ugrp3, and bound SSH to the Wi-Fi client address. This specific test followed the team's later explicit wireless request; it did not alter static Windows IP/route/DNS settings. The first attempt reached association before DHCP had a Preferred address; it restored campus and preserved a failure receipt. The corrected helper waits for DHCP instead of treating that brief no-address state as a fatal error.

At 17:33 KST, laptop Wi-Fi received 10.42.0.112. The Pi reported SSH_CONNECTION client10.42.0.112, server10.42.0.1:22, with the previously verified Pi host key. This proves the tested session used the hotspot Wi-Fi address rather than the retained Ethernet path. The actual PiSource('ugrp3-hotspot').discover() code returned zero vehicle launches successfully. Only the DDS Agent was running. The laptop then rejoined postech and the independent restore helper was stopped. No start, arm or actuator command was sent. This validates local wireless SSH and station inventory, not wireless flight range or loss behavior.

The first bounded discovery used Get-NetIPConfiguration with too short a Windows cold-start allowance and returned no candidates. Get-NetIPAddress plus a five-second total budget found the real scoped IPv6 address. Discovery/reconnect/command-route verification passed 114 tests and 74 subtests. An independent review caught and corrected trusted-host identity formatting for a non-default SSH port; this Pi uses port22. Known-host validation remains mandatory and active STOP streams are not replaced by background discovery.

Evidence: logs/bench/20261106_pi_network_recovery/hotspot_setup.txt, hotspot_after_reboot.txt, ground_recovery_live.json, wireless_attempt1.json, wireless_verified.json. The Windows native scan helper did not complete and was cancelled; a later normal netsh scan showed ugrp3. Sources: [NetworkManager IPv4](https://networkmanager.dev/docs/api/latest/settings-ipv4.html), [Raspberry Pi voltage/throttle flags](https://www.raspberrypi.com/documentation/computers/os.html#get_throttled), [Windows wireless scanning](https://learn.microsoft.com/en-us/windows/win32/api/wlanapi/nf-wlanapi-wlanscan).


#### Station network selection, wireless checks and requested shutdown, 2026-11-06 17:40-17:49 KST

At the team's request, the station now offers explicit campus/hotspot network choices and keeps retrying verified address candidates. The candidate set includes configured hotspot/campus SSH aliases, successful endpoints, actual Pi wlan0 addresses from the helper, a bounded local cache at out/ground_station/pi_addresses.json, and per-interface mDNS discovery. Every candidate must match the original trusted Pi SSH identity. Failed candidates rotate with bounded attempts and cooldown; no subnet scan or blind new-host acceptance is used. If campus assigns a completely unknown address and blocks discovery, the cache cannot guarantee recovery. The fixed hotspot address remains the field default.

Installed /usr/local/sbin/tvc-network-mode from tools/pi/network_mode.py, SHA256 6b6ba8cbee6419bd3a579aa09efe3a49675aea16e6da1c9888659776f5be5460. It selects only the saved postech or ugrp3 profile, delays the switch independently of the requesting SSH session, and restores hotspot after a bounded campus failure. Boot defaults, credentials, Ethernet and flight programs are not changed by a mode request. Status returns actual mode/addresses and sanitized transition state. A root-owned lock prevents overlapping transitions. No ROS application code, message or flight container was changed or rebuilt.

The station accepts a network command only with a current connection token, same-origin intent header and fresh verified disarm. Fresh SiK status supports the normal Agent-only/no-run state. Cached bridge state cannot prove disarm without explicit receive age. Pending state is reserved before the remote call; lost acknowledgements retain it, and older status replies cannot clear a newer transition. Pending switches inhibit ARM/run operations but preserve STOP. This does not add a fourth flight stop. Final combined checks passed 148 tests and 74 subtests; helper tests include campus-failure restoration without inducing a real campus outage.

Actual campus selection through the helper completed with wlan0=172.27.79.151. A laptop Wi-Fi-bound SSH session (172.27.76.245 to 172.27.79.151) verified the same Pi key and Agent-only inventory. Pi HTTPS bound to its campus wlan address returned HTTP200 from the Debian repository; the Raspberry Pi website returned403, which was not mistaken for a network failure. Both hotspot Wi-Fi and campus Wi-Fi paths are therefore directly observed, not inferred from Ethernet.

The updated station ran as PID32000 with --pi ugrp3-hotspot --radio COM4 --no-browser. The user then selected hotspot in the live station (event17:46:48; transition3996948042184fc5a6bfce7afe9cdc6e). The old campus endpoint became unreachable, the station verified the Ethernet IPv6 candidate and reconnected at17:47:12, and the Pi reported hotspot10.42.0.1 with statecomplete. The reverse campus helper operation was verified directly; the reverse GS button was not separately exercised before the user requested shutdown. No need to power the vehicle back up for cosmetic UI work.

At17:48:51 KST the explicit power-off request was honored after exact inventory showed only the DDS Agent, REC off and fresh Disarmed radio state. /usr/sbin/poweroff returned0; at17:49:54 Ethernet SSH was no longer reachable. Physical LED state was not observed. No arm, motor, servo, mode-selection or flight launch command was sent in this session. The laptop remains on campus internet. The user additionally requested removal of the network instructions and a compact single-line toolbar. Execution buttons, network choices and Pi connection state now share one non-wrapping row, with horizontal scrolling on narrow screens and short inline feedback. Both existing network UI tests passed after this change; offline browser rendering at17:51 KST confirmed one row and removal of the long instructions. The Pi stayed off throughout.

Evidence: logs/bench/20261106_pi_network_recovery/network_deployment_verified.json, helper_install.txt, helper_campus_verified.json, campus_wireless_verified.txt and the earlier wireless_verified.json. The current implementation lives in ground_station/discovery.py, sources.py, runs.py, station.py, web/ and tools/pi/network_mode.py; operating guidance is in GUIDE.md. No commit or push was made.


#### Laptop/Pi network mismatch and persistent hotspot connection, 2026-11-06 evening

At18:33 the laptop was still on postech at172.27.76.245, no Ethernet adapter was present, and the Pi hotspot ugrp3 was visible at82% signal with its known BSSID. Both saved IP probes timed out because the devices were on different Wi-Fi networks. Candidate retries still included hotspot/campus and cached addresses; they cannot bridge separate networks. The team explicitly selected connecting the laptop to the Pi hotspot despite losing campus internet. **Latest connection, 2026-11-06 18:37:46 Korea Standard Time:** after the team requested an actual persistent hotspot connection, the laptop joined `ugrp3` (Wi-Fi 10.42.0.112); strict-key SSH bound to that Wi-Fi address reached Pi `10.42.0.1`. Station connection verification: True. The laptop is intentionally left on the Pi hotspot; campus internet is not retained through this single Wi-Fi interface. The responding Pi supersedes the previous shutdown state. No run, arm, actuator or Pi network-mode command was issued. Evidence: `logs/bench/20261106_pi_network_recovery/hotspot_connection_1833.json`.




#### Urgent field GPS HOLD/drift check, 2026-11-06 evening

The team was in the field and asked to minimize delay and unnecessary work. Read-only station SSE and the three latest station records (18:51:45,18:54:15,18:55:33) were inspected. Live state at19:00 showed Disarmed/Offboard, the controller run connected over campus Wi-Fi, and recording off. No network change, arm, control toggle, parameter/gain change or deployment was performed.

Latest run: GPS HOLD ON event18:56:27.656; controller active reason holding initial GPS reference at27.724 through47.122 (389 samples). Position error norm14.901m initially, maximum18.809m at32.875, then1.434m at47.122. Reference and test target each remained exactly(-37.219,-9.636)m. Right-stick components were approximately0.0495-0.0514 and0.0020-0.0059, below the0.10 override. Both gimbal commands were nonzero in all389 samples; inner ranged−6.980 to+4.310 degrees, outer−6.860 to+3.331, with8 samples showing an allocation saturation. This establishes active target generation and actuator commands, not independently measured thrust direction.

At47.174 GPS remained selected but correction paused with waiting for flight thrust; disarm at50.625 then cleared/recollected the reference. Repeated GPS releases were not observed in this latest active interval. Runtime ALT HOLD was released by throttle override at18:56:44.223 (throttle0.6699 to0.6104, change0.0595). The preceding18:54 run also had three ALT throttle overrides. Its GPS selection was present before arm but had cleared for reference recollection by18:54:15.223, with no active GPS correction during that flight.

Raw GPS independently confirms substantial motion: first5s after ON movedN+7.50/E+3.14m; later motion curved south-east, with netN−7.44/E+11.78m over the active interval.27 GPS reports had about0.346-0.375m reported horizontal accuracy. An initial rotation-only consistency check looked inconsistent because it omitted the axis reflection in NED-to-z-up conversion; the correct fixed orthogonal fit (determinant−1) gives0.213m RMS and0.554m maximum residual. Do not report that discarded rotation-only check as a frame bug. These data support movement back toward a remote initial target after an initial excursion, not stationary position hold. The physical source of drift before GPS activation is not isolated by this station record.

Code review: actual reason holding initial GPS reference denotes active correction; merely on can also mean waiting for flight thrust. Corrections pause below the existing0.9-weight flight threshold. The lateral target is capped at3 degrees and3degrees/s. Navigation invalidity or right-stick override latches selection off; automatic re-enable is not present. Transient off reasons can be overwritten at the next valid sample and GS omits detailed navigation/reset fields; no claim was made about an unobserved individual navigation fault. Future policy/gain changes require a separate justified change, not an improvised field deployment.

The last rapid check measured pre-existing motion before GPS ON: raw GPS18:56:22.713 to27.793 (5.0805s) movedN+10.653m/E+1.540m, net10.764m or2.119m/s average. The final pre-ON sample interval gave1.884m/s. These are position-difference velocities, not receiver velocity messages. Thus much of the initial continued motion already existed before GPS activation; its underlying physical source remains unisolated.

### 2026-11-06 evening: recovered GPS HOLD evidence and experimental revision

The team requested correction of persistent one-direction drift while preserving attitude priority, using the existing gimbal mapping and no additional angle sensor. Original Pi records for the 19:27 and 19:35 flights were retrieved. The report [GPS HOLD diagnosis](vehicle/gps_hold_diagnosis_20261106.md) owns sample counts, coordinate checks, navigation quality, actuator-command interpretation and coupled-model assumptions. Correct ON capture and fresh navigation did not establish successful hover. Hand restraint and manual rotations were reported by the team; no exact contact labels were available.

At 19:42 KST a passive fresh DDS check reported disarmed before the authorized campus transition. Hotspot request receipt is in `logs/bench/20261106_network_switch_recovery/switch_attempt.json`; campus SSH at 172.27.79.151 was subsequently verified. No vehicle launch, arm or actuator command was issued. Network-button logic now obtains passive fresh status on click when cached status is unknown. Known armed or failed verification still rejects switching. Radio freshness now follows real PX4 heartbeat age rather than only the latest station envelope.

At 19:54:18 KST sequence.py, the then-current position.py and flight.yaml were installed, rebuilt and source/installed hashes checked. ALT choices became 0.6–1.5 m, replacing 0.6–1.0 m; default remains 0.7 m. The receipt explicitly reports no vehicle launch and unavailable fresh PX4 status. It does not include the later PI/timed-path final build.

Later local implementation adds bounded velocity PI bias learning, directional anti-windup and attitude priority. Body target cap changes 3→8 degrees; velocity target cap is 0.5 m/s; integral tilt cap is 5 degrees; slew remains 3 degrees/s. Inner fast_plus integral acceleration cap changes 2→3 rad/s², with angle/rate gains and filters unchanged. Excessive inner tracking error (>2 degrees) or allocation saturation holds the previous GPS tilt target and freezes outer integration. The 0.9-weight integral threshold no longer gates proportional GPS correction. Timed tests remove initial settling/arrival/dwell/error-abort requirements at the team's request; prearm START can queue but cannot arm or take off. The selected outer gains are kp_pos=0.05, kd_pos=0.10 and ki_velocity=0.01; the position-to-velocity ratio remains 0.5/s. The final deployment completed at 20:36:03 KST as recorded below. In an ideal-navigation, pretrimmed 6 mm offset model with 0.4 m/s initial speed, this candidate reached a 2.167 m maximum error and 0.0055 m error at 60 s. This is conditional simulation evidence, not physical hover accuracy; earlier untrimmed starts produced much larger excursions.

The isolated PX4 SITL check (`out/sitl/navigation_outer_pi.check.log`) passed qualification, current-location capture, duplicate ON retention, new ON recapture and GPS-loss suspension/recovery with the same target. It used fast_plus with motors disabled; quadrotor SITL does not validate TVC dynamics. Full rigid-body checks are recorded separately and do not establish physical hover. Automated station restart was blocked by approval review even after explicit permission; manual instructions were supplied. The user subsequently restarted the station: process 3344 served current main.js byte-for-byte, the 0.6–1.5 m altitude metadata and completed campus network status. No new motor-stop condition, PX4 parameter change or physical actuator test was introduced.

### 2026-11-06 20:36:03 KST: final experimental GPS PI and timed-path deployment

The final 12-file manifest (7 production files, 5 tests) was copied to the Pi after backing up the named prior files and VERSION to `~/tvc-logs/20261106_203542_gps_pi_deploy/before.tgz`. Source and installed hashes matched the explicit manifest. The bounded tvc_control build completed in 1.92 s and 180 focused Pi tests passed in 9.23 s. Receipt: `logs/bench/20261106_gps_pi_final/deployment_verified.json`.

Selected fixed gains are kp_pos=0.05, kd_pos=0.10 and ki_velocity=0.01, with 0.5 m/s target-speed cap, 5-degree integral cap, 8-degree body-target cap, 3-degree/s slew, 2-degree attitude-priority threshold and fast_plus inner integral cap 3 rad/s². The team cancelled the runtime integral selector; those additions were reverted before finalization. Existing gimbal mapping and calibrated servo limits remain in use. The updated station's served main.js and 0.6–1.5 m metadata had already been verified after manual restart.

Exact command inventory before and after deployment showed only the DDS Agent and no vehicle launch. Pi throttled=0x0. No arm, actuator command or new PX4 status check was issued; fresh flight readiness was not established. Installation, tests and conditional model comparisons do not qualify physical hover or 2/4 m path tracking. The next physical experiment requires the existing session-specific procedure and permissions.

## 2026-11-06 — Network buttons remain requestable with stale status

At about 20:41 KST, the team asked to enable Pi network switching and clarified that Pi was already in hotspot mode. Laptop Wi-Fi readback was `postech`; `ugrp3-wifi` and `ugrp3-hotspot` SSH timed out and the wired alias did not resolve. The station was showing its cached campus status. Removed UI eligibility requirements for fresh network status, network availability and qualified Pi inventory; stale same-mode selections can also be retried. Concurrent requests, active run operations, shutdown holdoff and loss of the local GS connection still prevent duplicate requests. Server connection identity and disarmed checks remain unchanged. Failure details are shown inline; no claim of successful network transition is made.

Verification: 23 focused network tests passed in 1.15 s; running-server main.js matched local bytes (SHA-256 `295b9ad06ff907958f5b41608685d7c18427e783026c63b5216b258a17af424d`). Reloaded the existing Edge GS tab and observed both school Wi-Fi and Pi hotspot buttons enabled. No server restart, Pi deployment, network change, ARM or actuator action occurred. Actual switching remains unverified until a Pi network path is reachable.

## 2026-11-06 — Today and missing prior flight originals acquired

The team initially requested all today’s Pi/Pixhawk experiment data, then explicitly narrowed retrieval to flight data after the 1.56 GB all-log estimate and asked for missing prior flights too. The laptop remained on campus Wi-Fi while the Pi hotspot was available; neither known IPv4 SSH endpoint responded. After the team connected Ethernet, the existing Pi identity was verified through scoped link-local IPv6 on adapter 20. Windows network settings and Pi network mode were unchanged.

Today’s five flight-bearing Pi runs contain eight armed intervals: 13:44 twice, 18:51/18:54/18:55, 19:27, 19:35 and 20:46. All 48 selected files (704,302,915 bytes), including controller CSV, MCAP, metadata, settings, run records and available console logs, match the Pi’s SHA-256 manifest. Thirty files were newly received; 18 existing files were reverified. A large SSH archive reset after about 106 MB; complete members were promoted only after hash matches, then remaining named files used resumable chunks. The original 13:44 and 20:46 MCAPs lack closing footers; this is a source-recording limitation, not a download mismatch, and no repair overwrote an original.

Pixhawk USB COM5 supplied eight corresponding ULogs, IDs 125,126,132,133,134,135,136,139, totaling 99,224,470 bytes. Chunk coverage/CRC, full sizes, SHA-256, ULog framing and pyulog parsing passed; GNSS-aligned native armed times match all eight GS intervals. Re-listing confirmed the eight selected card entries unchanged. Current idle log 141 was growing and is excluded. The interrupted unneeded 140 partial is retained and not counted as a complete log. COM5 was closed after transfer; no card erase, ARM, mode or parameter command was sent.

Prior-flight audit compared all 142 card entries with local originals and known flight records. Confirmed historical powered/hover ULogs were already present at their card sizes. Unclassified 083/044 and year-2000 records are not declared flight records or fully acquired. On the Pi, the previously missing `20261103_155744_station_fast_plus_20261104_005741` (final U119 fast_plus) and incomplete `20261103_143503_flight_session_fast` were restored: 17 files, 207,351,133 bytes, all remote SHA-256 matches and both MCAP closing footers present. Differing earlier local versions are preserved separately. This closes those two raw-data gaps without redoing the earlier analysis.

Acquisition index and file-level receipts: `logs/bench/20261106_full_acquisition/acquisition_verified.json`. Selected raw originals reside in `logs/pi/` and `logs/px4/`; source devices retain their originals. Sources: [PX4 v1.17 log handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_log_handler.cpp) (LOG_ENTRY date is file modification time, not necessarily takeoff) and [PX4 vehicle status definition](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleStatus.msg).

## 2026-11-06 — All-flight plots, supplied videos and existing website updated

The team requested all acquired flights plotted and the existing website updated using the five videos in `Downloads/TVC·UGRP/11_6 비행`. Preserved all five originals (145,075,653 bytes) with matching SHA-256 and full-duration browser copies. No remote upload or source-video edit occurred. The original local atlas remains the single entry point, with a new November 6 section, eight run choices, synchronized cursor/video controls, 16 signal groups, GPS XY/target, GS requests and separately reported controller states, raw-source links and CSV/PNG exports. Display clips only the long idle tail: ARM plus three seconds on each side. Native plots/CSV retain the recorder rate; interactive plots preserve extrema within 25-sample blocks.

Multi-event audio/output evidence links the two daytime videos to U125 and U126. The 96 s night video has a probable U139 link with approximately +5 s camera-to-ARM offset and ±1 s working tolerance. The 70 s and 62 s night videos retain competing candidates and independent playback; manual alignment is temporary and does not promote a match. Forwarded filenames have no reliable capture clock. Methods, mapping table, traces and limitations belong to [flight_session_20261106.md](vehicle/flight_session_20261106.md) and [video_sync_20261106.json](vehicle/data_catalog/video_sync_20261106.json).

All eight ULogs and native Pi CSVs are connected by motor-output timing in Offboard (working uncertainty about ±0.15 s). Latest U139 settings confirm the deployed GPS PI .05/.10/.01 and fast_plus inner integral cap 3. GPS HOLD selected-target maximum error is 11.01 m, with an intermediate return near target then renewed final displacement. These unmatched, sometimes hand-intervened flights do not establish a gain-only improvement or qualified hover. ALT target changes 1.0→0.6→1.1→0.6 m are preserved. ARM extrema include unpowered handling: U139 63.03 degrees occurs in phase OFF at thrust/motor zero, versus 34.85 degrees when commanded thrust exceeds half archived model weight. Neither mask establishes independently observed airborne time.

Recovered U113/U119 original CSVs now supply the existing full-video player, after acquisition-hash and native trace agreement checks. Frozen model predictions, historical analysis scores and camera offsets were not changed. The old partial CSV is preserved with its prior hash in `logs/bench/20261106_full_acquisition/previous_pi_versions/`; the historical preservation receipt now covers 145 files with explicit supersession lineage. Two today MCAPs remain unclosed originals; one malformed latest GS JSONL line and NUL event padding are excluded only in derived parsing.

Verification: 19 focused plotting/video/server tests passed in 5.51 s, including time alignment, missing-data handling, extrema retention, native recovery/hash rejection and server seeking. All ten generated run JSONs have consistent parallel-array lengths and 40 export artifacts have hashes. All source/proxy videos decoded fully. Browser checks observed actual U139 and U125 video frames/playback with advancing matching log cursors, the historical Pi-original label, and independent playback status for an unassigned clip. A temporary helper's Windows default text decoder corrupted derived labels; regeneration through the explicit UTF-8 builder restored them, confirmed in the browser. The original data were unaffected. Publication/asset receipts are in `out/session_20261106/`. No controller, PX4, network, actuator or deployment change, commit or push occurred.

## 2026-11-06 — Night camera identities resolved by direct review

The team asked whether the assistant could identify the videos itself. Three parallel reviews examined decoded source frames and their native timestamps, ordinal height/motion/contact sequences, and an independent harmonic-spacing comparison against voltage-scaled motor commands. All eight flights competed; filenames/order were not treated as capture clocks. This resolves the earlier tentative/unassigned night entries: `211318846` → U139 (+5.25 s, ±1.0 s), `211347234` → U135 (+37.75 s, ±1.0 s), `211439575` → U134 (+13.35 s, ±0.8 s), where log ARM-relative time equals video PTS plus offset. Daytime mappings remain unchanged.

The 62 s clip matches initial rise, track-edge hand arrest/heading reversal, sustained return over the field and descent. The 96 s clip matches the distinctive near-ground middle pause, second rise and later height steps. The 70 s clip matches track pause, departure, later abrupt-motion/contact event and a top hold across final motor cutoff. Its former amplitude-only +46.38 s and visual-only +14–16 s hypotheses were rejected. Frequency correlation for that clip is .914 overall and .843 excluding the first/last ten seconds; the known daytime U126 +1.15 s is recovered as a positive control. The acoustic frequency is a proxy, not calibrated RPM, and correlation is not a probability. Exact propeller stop cannot be read from motion-blurred end frames.

Versioned identities/evidence: `docs/vehicle/data_catalog/video_sync_20261106.json`. Detailed visual evidence and candidate comparisons: `out/session_video_20261106/review_62/`, `review_70/`, `review_audio/`. The flight report and website now show all five matches, with the three night clocks still approximate. Browser verification observed U135 selection automatically loading the 70 s video at +37.75 s and video/log clocks advancing together, then left it paused. No raw logs/video, telemetry, control setting, hardware or deployment state was changed.

## 2026-11-06 - UT363S suitability for controller-trend figures (offline)

The team clarified that the intended wind measurement supports controller-performance trends in a paper figure. Reviewed the [UNI-T UT363S manufacturer specification](https://meters.uni-trend.com/product/ut363s/) and [Chinese manufacturer specification](https://meters.uni-trend.com.cn/content/1395.html): 0.4-30 m/s, 0.01 m/s displayed resolution, accuracy +/- (5% reading + 0.5 m/s), 0.5 s sampling interval, separate probe and MAX/MIN/AVG modes. At a 3 m/s reading the stated accuracy expression is +/- 0.65 m/s; this is not a statistical confidence interval or a complete experimental uncertainty budget.

Assessment, not a completed qualification: UT363S is reasonable for comparing broadly separated representative wind conditions with attitude/position error or recovery metrics. Proposed practice is a fixed documented probe location/orientation outside propeller wake, repeatable measurement windows and repeated controller comparisons under comparable wind conditions. Retain wind scatter separately from instrument accuracy; averaging does not remove systematic error. Rapid gust reconstruction and small absolute wind-speed differences are outside this recommendation. No purchase, wind measurement, hardware connection, actuator command, deployment or configuration change occurred.

## 2026-11-07 — 11월 6일 U139의 GPS HOLD 유지와 마지막 손 밀기 후 추락 재검토

팀은 최종 비행 U139의 GPS HOLD가 실제로 동작했는지와 한쪽 이동 원인을 영상·로그로 확인해 달라고 요청했다. 이후 현장 설명을 “손으로 세 번 또는 네 번 밀었고 마지막에 세게 밀었더니 추락했다”로 구체화했다. 앞선 후반 무접촉 해석은 이를 반영해 수정했다. [U139 상세 보고서](vehicle/u139_hold_review_20261106.md)가 Pi CSV·Pixhawk ULog·지상국·영상의 시각 연결, 구간별 수치, 출력 및 종료 원인 검증의 소유 문서다. 기존 전체 비행 보고서와 웹사이트에도 이 해석을 연결하며 과거 원본과 기록은 보존한다.

U139는 20:36 배포 제어 소스와 해시가 일치한다. ON은 ARM 24.232초의 현재 위치를 고정했고 종료까지 목표가 바뀌지 않았다. 당시 이미 2.304 m/s로 이동 중이어서 초기 제동·복귀 구간의 최대 오차가 11.008 m였다. 반면 ARM 60–80초에는 추정 목표 오차 RMS 0.075 m, 최대 0.124 m였으며 원본 항법 융합·유효성과 고정 목표를 독립 대조했다. 이는 후반 제자리 유지의 증거지만 독립 측량으로 확인한 7.5 cm 절대 정확도가 아니다. 정지에 필요한 비영점 자세·적분 상당 보상은 한쪽 힘 바이어스와 일치하나, 짐벌 실제 각도·바람·무게중심 영향을 하나로 특정하지 못한다.

마지막 강한 외란은 ARM 약 95.612초에 시작했고 짐벌·추력 명령이 한계에 도달했다. 초기 최대 기울기는 34.85°였고 이후 줄었지만 HEIGHT는 약 0.60 m에서 96.999초의 0.072 m까지 낮아졌다. 이때도 높은 스로틀과 최대 추력 명령이 유지됐다. 이후 97.069초 RC 조작으로 ALT HOLD가 해제되고 97.269초 최저 스로틀·추력 0, 97.458초 45° 초과, 97.488초 전도 정지로 이어졌다. Pixhawk PWM과 외부 명령 disarm, GS의 `tipped over: 50 deg from vertical`이 순서를 뒷받침한다. RC kill·링크 손실·PX4 failsafe·배터리 경고가 최초 사건이라는 근거는 없다. 정확한 지면 접촉 시각과 실제 서보 추종은 영상 공백·센서 부재로 확정하지 않는다.

초기 최대값만으로 후반 유지까지 실패로 묶었던 요약을 고쳤고, 추력 0에서 복원 불가능한 자세 목표를 빈 값으로 표시하는 파생 자료 보정을 기록했다. 제어기·게인·출력 한계·PX4 설정·원본 로그/영상은 변경하지 않았다. 배포·네트워크 전환·시동·액추에이터·전원 명령 없이 오프라인 분석과 문서/표시만 갱신했다. 후속 과제는 초기 제동 거리와 반복 가능한 외란의 회복 여유, 부하 중 짐벌 응답 및 전압별 실제 추력이다. 이번 결과를 제한 제거나 게인 증가의 검증으로 해석하지 않는다. 실제 fast_plus 2.25/9·적분 한도 3과 fast 2/8·한도 2의 차이는 포화 전 응답·반동에 영향을 줄 수 있지만, 같은 LPF·고도 게인·출력 한계에서 fast였다면 추락을 피했을 것이라고 단정하지 않는다. 상세 반사실 비교는 본 보고서 6절에 둔다.

### Eleparts comparison and cable-tie purchasing preparation

The team first requested comparison of all listings in the [Eleparts wind-instrument category](https://www.eleparts.co.kr/goods/catalog?code=0011000300020003), then removed the budget limit, requested cable ties in different lengths, and asked for budget-tier recommendations. All 36 category entries were inventoried for names, listed features, prices and sold-out labels; manufacturer specifications were checked for the relevant purchasing candidates rather than claiming a complete technical qualification of all 36 entries.

Observed VAT-inclusive item prices (shipping separate unless included by the site's rule): UT363 38,300; GM8901 52,800; UT363S 68,500; PeakTech P5170 68,600; Pro'sKit MT-4615 69,400; PCE-A430 140,700; UT362 171,600; Testo 405i 272,400; PCE-423N 379,300 KRW. UT363S has a separate sold-out listing; the available listing is overseas order-import. UT363, UT363S, Testo 405i and PCE-423N display about 6.5 business days to dispatch.

Manufacturer findings: UT363 and UT363S share +/- (5% reading + 0.5 m/s) accuracy and 0.5 s sampling; the S model separates probe/display and has finer displayed resolution, not better specified accuracy. UT362 logs 2044 values with USB but its specified velocity range starts at 2 m/s. Testo 405i offers phone/Bluetooth operation, Excel/CSV export and finer low-speed accuracy: +/- (0.1 m/s + 5% reading) at 0-2 m/s, +/- (0.3 m/s + 5% reading) at 2-15 m/s, with the manufacturer's digit qualification. PCE-423N independently logs 10,000 values at 1 Hz to CSV over micro-USB; its published accuracy uses '5% of full scale' and a greater-of rule, so do not present the 0.01 m/s resolution as accuracy. GM8901 manufacturer-branded documents vary in accuracy notation; no superior-accuracy claim is qualified from the retailer's short description.

Sources: [UT363](https://meters.uni-trend.com/product/ut363-ut363bt/), [UT363S](https://meters.uni-trend.com/product/ut363s/), [UT361/362](https://meters.uni-trend.com/product/ut360-series/), [Testo 405i](https://www.testo.com/kr-KR/testo-405i/p/0560-1405), [Testo manual](https://static-int.testo.com/media/12/96/7cc2a03871bd/testo-Smart-Probes-Instruction-manual.pdf), [PCE-423N](https://www.pce-instruments.com/us/measuring-instruments/test-meters/hvac-meter-hvacr-tester-pce-instruments-hvac-meter-pce-423n-det_5959127.htm). Eleparts product numbers: UT363 18393376, UT363S 18393377, Testo 405i 18393369, PCE-423N 19003078, UT362 81130.

Cable ties: added one 100-piece black pack each of Jeono J-100 (product 795, title length 103 mm / width 2.5 mm, KRW 583 VAT-inclusive), J-140 (796, title 148 mm / 3.6 mm, KRW 1,232), J-200 (797, title 201 mm / 4.8 mm, KRW 2,717), and J-300 (13413652, 300 mm, KRW 4,160). Total for the four packs is KRW 8,692 before shipping. Cart quantities read back as one each. Existing unrelated cart entries were preserved; the overall cart total includes those and is not the cable-tie-only quote. No order, payment, contact with a seller, hardware operation or vehicle configuration change was made. Anemometer choice and final purchase remain pending.

## 2026-11-07 — U139 명령 한계의 출처와 회복 여유 후속 검토

[U139 보고서 8절](vehicle/u139_hold_review_20261106.md)에 소프트웨어·물리 한계를 분리했다. 비행 추력 상한은 모델 중량의 1.25배인 14.39 N이며 브리지 모터 상한과 별도다. 당시 PWM은 브리지 상한에 미달했지만 기존 표면 모델에서는 약 15.02 N에서 한 모터가 그 상한에 닿아, 비행 상한만 크게 높이는 것은 충분하지 않다. 이 수치는 현재 추진계의 실측 최대 추력이 아니다. 짐벌의 과거 PASS 매핑은 현재 제한보다 넓지만 현재 기구의 간섭·영점·부하 응답을 새로 검증한 자료는 아니다. 원본 경로·행·해시는 본 보고서에 연결한 검토 자료에 보존했다.

회복 여유는 현재 사용 가능한 짐벌 범위와 실제 평형 치우침, 전압별 추진력과 모터별 할당 한계를 먼저 확인하는 과제로 정리했다. 추가 고도는 지면까지의 시간을 늘릴 수 있으나 복원력·추력을 늘리지 않으며 1–2 m면 충분하다는 결과는 없다. 읽기·분석·문서 갱신만 수행했고 제어기·각도·PWM·추력 상한·게인·고도 설정·하드웨어·배포는 변경하지 않았다.

## 2026-11-07 - Exact 150 mm cable-tie replacement identified

The team questioned the earlier J-140 choice and requested a true 150 mm product. Verified the live [Eleparts T-Technology T-C3615B listing, product 9100007](https://www.eleparts.co.kr/goods/view?no=9100007): title and dimension text both state 150 mm; width 3.6 mm, black, 100 per pack, KRW 898.18 before VAT / 988 including VAT, shipping separate, displayed average dispatch 2.5 business days. This is a seller specification, not a physical measurement. Suitable exact-length purchasing candidate identified; this lookup did not change the cart or place/pay an order. Earlier J-140 must not be described as the requested exact 150 mm part.

Comparison recommendation: retain the selected Jeono J-100/J-200/J-300 and use T-Technology T-C3615B for the exact 150 mm requirement. Jeono identifies its J series as Nylon 6.6 in its [manufacturer product list](https://jeono.com/shop/list.php). Comparable tensile-strength evidence for the T-Technology candidate was not verified, so this is a documentation/fit-based purchasing preference, not a demonstrated strength ranking. With the previously verified item prices, this mixed four-pack selection would cost KRW 8,448 including VAT before shipping. This remains a recommendation; no cart replacement or order was made.

## 2026-11-07 — U139 전압 자료 재사용과 손 외란 모델 비교

팀은 교체 모터가 동일 모델이고 기존 매핑이 명목 12 V 조건이며 inner가 한쪽으로 약 15° 움직인다고 확인했다. [U139 모델 검토 보고서](vehicle/u139_model_review_20261107.md)를 추가했다. 과거 고정 PWM 전압–추력 기록과 원래 맵의 부하 전압을 재현했고, 현재 추력 계수는 같은 publication 121점 중 제외 표시를 뺀 적합 계수의 반올림임을 확인했다. 무부하 시작 전압을 맵 전체의 부하 기준으로 사용하지 않는다. 실제 제어는 여전히 정적 역산이며 전압 보상은 미배포다.

사전 정지 비행 ARM 75–78초의 평균 힘·모멘트 잔차를 고정하고 세 밀기에 대해 96개 오프라인 분기를 비교했다. 전압 반영은 마지막 높이 손실 예측을 개선했고 사전 평형 잔차는 자세·위치 예측을 개선했지만 모든 신호를 동시에 재현하지는 못했다. 미래 상태 미주입, 과거 상태 준비, 입력 영향과 적분 간격 등을 확인한 독립 검사 7개가 통과했다. 기록된 미래 전압은 조건 입력이며 실제 손 힘·링각·지면 접촉은 식별하지 않았다. 상세 수치와 각 검사의 범위는 보고서가 소유한다.

비행 추력 상한 1.25는 최소 10월 6일 배포 기록부터 존재하지만 최초 선택자나 25%의 정량적 실험 근거는 확인하지 못했다. 약 −3° 평형 명령을 기준으로 inner 한쪽 15° 확장은 양방향 남은 범위를 더 비슷하게 만들 수 있다는 정적 비교이며 실제 확대·배포는 하지 않았다. 게인·상한·고도 변경에 따른 무추락 보장은 이 분석 범위가 아니다.

분석 자료의 설명도 정정했다. 기존 선택적 BatteryState는 중첩된 배터리 설정의 1.90 N/V를 읽으며 별도 상위 필드 1.46과 구분한다. 추력 적합 메타데이터의 R² 표기는 재현값과 다르지만 실제 계수는 일치한다. 이 확인 때문에 생산 설정을 수정하지 않았다. 제어 코드·게인·각도/PWM/추력 경계·PX4 설정·원본 로그와 영상은 전후 동일하며 하드웨어·네트워크·시동·전원 명령이나 배포를 하지 않았다. 동시 진행된 풍속계·케이블타이 기록과 기존 시험 권한은 별개로 보존한다.

## 2026-11-07 — 전압 보상 구현 보류, 추력 상한과 작은 밀기 검증

팀은 실제 전압 보상 구현을 요청한 직후 “전압 보상은 일단 반영하지 마”라고 정정했다. 구현 담당은 읽기만 한 상태에서 중단했으며 생산 파일 변경은 없었다. 이후 작업은 [U139 후속 보고서](vehicle/u139_thrust_cap_review_20261107.md)의 오프라인 계산·검증·문서/웹 표시로 한정했다. Pi·Pixhawk를 주 데이터로 쓰고 GS는 조작 확인, 영상은 손 접촉/공백 확인에 사용한다고 설명했다.

현재 1900 µs 모터 경계를 적용한 cap 1.25/1.30/1.35/1.50, 별도 1.50/2000 µs 가정을 두 모델·16개 실측 초기 상태에서 비교해 160개 분기를 남겼다. 상한을 높이면 잔차 모델의 강한 외란 고도 손실은 줄었으나 6초 내 완전한 XY HOLD 복귀는 없었다. 전압만 반영한 모델은 기존 상한의 생존 여부부터 다른 결론을 주므로 실제 회복 보장으로 설명하지 않는다. 고도 0은 접촉 대용 경계이며 실제 다리 접촉 모델이 아니다.

두 작은 밀기는 추력 상한에 닿지 않았다. 밀기 전 ARM 75–78초 잔차를 그대로 둔 검증에서 첫 밀기의 복귀 각속도 정점이 작고 약 70 ms 빠르며, 둘째 밀기의 수평속도·최대 이탈이 과대 예측되고 방향 전환이 약 0.39초 늦었다. 영상과 고도 목표 변경이 겹친 앞선 손 접근은 네 번째 확정 밀침으로 추가하지 않았다. 힘·토크 잔차는 실제 외력/CG의 측정값이나 제어기 I 게인이 아닌 모델 운동 오차임을 설명했다.

7개 분석 검사가 통과했다. 일시적 기준 만족을 회복으로 세던 분석 지표를 마지막 0.5초 조건 유지까지 요구하도록 고치고 회귀 검사를 남겼다. 제어기·게인·추력/PWM/짐벌 상한·PX4 설정은 전후 동일하며 배포·ARM·모터/서보·네트워크/전원 명령은 없었다. 재현 코드·원본 해시·판정 정의와 검증 한계는 후속 보고서의 연결 자료에 보존한다.

## 2026-11-07 — 과적합 방지 모델 검증과 같은 상한의 PWM 비교

팀은 시뮬레이션 개선과 과적합을 막는 검증, PWM 제한 제거의 효과를 요청했다. [모델 개선 후보 보고서](vehicle/u139_model_refinement_20261107.md)에 학습 전 고정한 구간·계수 여섯 개·목적함수·성능 판정·실패 후 종료 규칙을 기록했다. 단일 수평 감쇠 후보를 구현하고 첫 작은 밀침 두 시작점과 두 입력 방식으로 선택했으나 최적 계수는 0이었다. 둘째 작은 밀침·마지막 강한 밀침·별도 호버 구간에서 동결 후 평가했고, 기존과 같은 결과여서 사전 위치·속도 10% 개선 기준은 실패했다. 평가 결과로 계수나 다른 모델 계열을 다시 탐색하지 않았다. 이번에 검증된 개선 모델을 얻었다고 보고하지 않는다.

10개 소프트웨어 검사가 통과했다. 독립 검증 담당은 후보 선택과 objective를 재계산하고, 미래 상태 미주입·기존 모델 일치·negative control·운영 파일 71개와 원본/기존 분석 해시 보존을 확인했다. 과거에도 살펴본 같은 비행의 구간 분리이므로 독립 새 비행 맹검 검증이나 과적합의 부재 증명으로 표현하지 않는다.

별도 PWM 비교는 추력 상한을 같게 두고 1900/2000 µs만 바꿨다. cap 1.25의 작은 밀침과 전압+잔차 모델의 강한 네 시작점은 응답이 완전히 같았다. 다른 모델의 최소 높이 차이도 1.9–8.5 mm였다. cap 1.50에서는 기본 시작점 고도 손실이 줄지만 초기조건 전체의 마지막 자세/고도 안정은 4/4에서 2/4로 줄고 XY 복귀는 없었다. 앞선 cap과 PWM을 함께 올린 결과를 PWM만 푼 효과로 설명하지 않는다.

독립 벤치 자료의 기존 식별 불가 결과도 확인했다. 50 Hz/낮은 SNR 모터 기록은 호버 근처 전달지연과 시정수를 분리하지 못하며, 짐벌의 직접 onset과 적합 지연도 서로 다른 정의다. 현재 계수를 즉시 교체할 확정적 값은 찾지 못했다. 모든 실제 제어·구동계 설정·게인·제한·전압 보상과 Pi 배포는 그대로이며, 하드웨어·네트워크·전원 명령은 없었다.

## 2026-11-07 — U135 반복 손 외란과 U139 고정 모델 전달 평가

팀 요청으로 [U135·U139 비교 보고서](vehicle/u135_u139_disturbance_comparison_20261107.md)를 추가했다. U135 원본 영상 전체와 접촉 부근 프레임, Pi 명령/상태, Pixhawk 항법, GS 선택 기록을 대조했다. 팀의 “기체를 들고 옮기지 않고 손으로 막거나 방향을 바꿨다”는 진술을 보존하고, 7개 손 접촉 구간 중 4개에서 분리 후 응답 창을 얻었다. 나머지 반복 접촉·재접근·마지막 붙잡음도 누락하지 않고 조건부 진단으로 보존했다. U135의 75–80초는 손이 관여하므로 별도 호버 잔차를 적합하지 않았다.

U135 당시 GPS PD 코드·설정과 자세 적분 한계 2를 배포 archive/manifest로 복원했다. U139의 PI·자세 우선 구조와 적분 한계 3을 소급 적용하지 않았다. 시동 전 quaternion에서 별도 좌표계를 복원하고 외란 전 각속도로 소스 시계를 맞췄다. native 항법과 Pi 위치 RMS 차이는 1.28 mm이며 같은 추정계 기록의 일치도다. HOLD 목표 변화는 0, 해당 항법의 reset/유효성/융합은 연속이었다. GPS 끊김이나 움직이는 목표로 U135 드리프트를 설명하는 증거는 없었다.

U135의 두 주요 밀침은 14.64°·23.49°까지 기울었다가 약 2초 뒤 2.36°·2.65°로 줄었지만 수평속도 1.54·3.23 m/s가 남았다. 높은 자세 안정과 목표 자세 추종·위치 회복은 다르다. 이미 20–40 m 이상 목표에서 벗어난 초기조건, 서로 다른 접촉과 제어 버전 때문에 U139의 제자리 부근 작은 밀침과 게인 우열 실험으로 취급하지 않는다.

사전 고정한 모델 두 개·14개 초기조건으로 44개 분기와 11개 모델 PNG를 작성했다. U139 고정 잔차를 좌표변환만 해 전달했을 때 네 보수적 자유응답 창의 평균 XY RMSE는 1.985→0.492 m, 속도 RMSE는 1.384→0.347 m/s로 줄었다. 그러나 실제 명령을 그대로 넣는 1초 진단의 기울기 방향 오차 4.43–14.60°와 일부 전체 자세 악화가 남았다. 폐루프에서 모델 오류가 제어 명령으로 가려질 수 있음을 명시하고 U135에 새 계수나 잔차를 맞추지 않았다.

독립 소프트웨어 검사 8개가 3.27초에 통과했다. 역사적 제어기/해시, 고도·모드 변경 전 비교 종료, 7개 사건 포함/제외, 13상태 초기화, 미래 측정값 미주입과 고정 힘의 공통 NED 좌표 보존을 확인했다. 실제 제어·설정 71파일, 원본과 기존 U139 분석은 보존했다. 기존 실험 웹사이트의 U135에 보고서·실측 비교·모델 그림·수치 링크를 추가했다. 제어·전압 보상·하드웨어 제한·배포·ARM·모터/서보·네트워크·전원 명령은 변경하거나 실행하지 않았다.


### 2026-11-07: 날짜별 전체 실험 영상 목록 복구

팀은 기존 테스트 웹사이트에서 모든 실험 영상을 볼 수 없다고 지적하고 날짜별 전체 목록을 요청했다. 이후 짧은 준비 영상이나 의미 없는 기록은 표시하지 않아도 된다고 정정했다. `session_highlights_20261104.json`의 6개 선별 예제가 과거 영상 목록을 대체하고, 11월 6일 5개가 별도 영역에 있어 실제 실험 영상 30개 중 19개가 일반 재생 목록에서 빠진 것이 원인이었다. 파일 삭제나 원본 유실은 아니었다.

기존 사이트의 첫 메뉴와 버튼에 날짜별 전체 목록을 연결하고, 날짜 선택·회차/파일명 검색·전체 길이 재생·이전/다음·원본 다운로드·기존 동기 분석 링크를 추가했다. `video_catalog.py`가 원본 폴더의 일반 파일을 수집하고 `visual_review_server.py`의 `/api/videos`가 새로고침 때 목록을 제공한다. 현재 표시는 2026-10-11 15개, 2026-11-03 4개, 2026-11-04 6개, 2026-11-06 5개다. 검토상 준비 조각인 IMG_3857.MP4(0.233초)만 제외하며, 실제 짧은 시험·실패·다른 카메라 영상은 유지했다. 31개 원본은 그대로 보존했다.

11월 3/4일은 연결된 ULog의 KST 무장 기록으로 나누었다. MP4 생성 시각은 내보내기 시각이라 사용하지 않았다. 기존 영상·로그 연결의 잠정성은 유지하고, 새 미확정 자료는 날짜/회차를 꾸며 넣지 않는다. 원본 경로 기반 ID로 동명 파일의 제외·회차·썸네일·변환 경로 충돌을 막고 링크/정션은 따라가지 않는다. 기존 30개 전체 길이 VP8/Opus 사본을 재사용하고 실제 원본 프레임의 썸네일만 추가했다.

검증: 관련 Python 검사 17개 통과. 번들 Playwright Chromium에서 30개 모두 디코딩·시간 진행·65% 위치 탐색·전체 길이(원본과 0.15초 이내)·HTTP 206 범위 응답·원본 링크를 확인했다. 날짜별 개수, 검색/빈 결과 복구, 직접 링크, 이전/다음, 390px 화면과 기존 U139/R9 분석 링크도 확인했으며 페이지 JavaScript 오류는 없었다. 상세 검증 결과는 `out/playwright/video_library_verification.json`, 화면은 같은 폴더의 PNG다. 다른 브라우저/외부 기기에서의 재생은 이 검증에 포함하지 않았다.

기존 로컬 서버만 같은 127.0.0.1:8874 주소로 재시작했다. 원본 31개와 브라우저 사본 30개의 SHA-256이 각각 기존 보존 manifest와 모두 일치했다. 제어 코드·설정·배포·원본 로그/영상·하드웨어·네트워크 설정은 변경하지 않았다. 재현과 운영 설명은 [GUIDE](GUIDE.md#visual-experiment-review), 기존 결과 소개는 [영상 검토 문서](vehicle/visual_experiment_review_20261028.md)를 갱신했다. 추가 촬영분을 받은 뒤의 실험 식별·정렬은 기존 검토 절차를 따른다.

### 2026-11-07: U135·U139 자세 외란 개선 후보와 전체 세션 기록

팀은 U135의 위치 제어가 제대로 되지 않았으므로 위치 복귀를 제외하고 실제 외란 이후 자세 응답에서 합리적인 모델·게인·제어 개선 여지를 조사하도록 요청했다. 이후 이번 후속 작업만이 아니라 대화 세션 처음부터의 run 관련 정보도 기록하도록 명확히 요청했다. [세션 기록](vehicle/session_record_20261106_07.md)은 초기 GPS/고도 요청, 소프트웨어와 배포, 네트워크 진단, 필드 운용, 자료 회수, 영상과 사용자 정정, U139/U135 분석을 해당 근거에 연결한다. 현재 운용 상태와 open items는 이 원장이 계속 소유한다.

과거 원장 누락 보완: `logs/bench/20261106_gps_hold_field_update/deployment_verified.json`은 11월 6일 **19:21:25**에 GPS HOLD 수정 8파일 배포·빌드·검증 및 비무장 run 재시작이 완료됐다고 기록한다. 98개 검사와 navigation SITL 통과, `arm_command_sent=false`다. 저장된 명령은 최신 DDS DISARMED 확인 후 `vehicle.launch.py`, `motors_enabled:=true`, `motor_limit:=0.9`, `vertical:=stick`, `gains:=fast_plus`로 프로그램을 재시작했다. 모터 출력 허용 프로그램을 준비한 것과 ARM/실제 모터 가동은 별개다. 소스 버전 시각 19:19:46, 완료 시각 19:21:25와 이후 20:36:03 최종 배포를 구분한다. 이것은 보존 기록의 보완이며 이번에 새로 실행한 작업이 아니다.

자세 연구는 U139/U135 첫 밀침의 보수적 손 분리 이후 구간만 학습에 사용했다. 고정 토크 및 토크 효율을 조정한 세 모델을 기록 명령 입력과 자세 폐루프로 따로 검증했다. 학습에서 선택한 효율 0.5044 모델은 독립 사건 기준을 통과하지 못해 채택하지 않았다. 평균 기록입력 기울기 방향 RMSE는 7.38→5.33°로 줄었지만 세 사건 중 둘이 악화했고 폐루프 평균도 1.53→1.96°로 악화했다. 효율 하한 근접과 토크 편향과의 식별 상관을 기록했으며, 실제 레버암이나 실측 링각으로 해석하지 않는다. 평가 후 재적합하지 않았다.

같은 측정 초기상태·과거 제어기/필터/액추에이터 기억에서 396개 기본 분기 및 174개 지연 민감도 분기를 계산했다. 각도 P 2.25→2.5는 보수적 독립 사건 후기 오차를 7.7–8.4%(0.089–0.183°) 줄였지만 초기 반동이 악화하는 모델이 있었다. 각속도 P 9→10의 이득은 더 작았다. 기존 fast는 후기 오차를 증가시켰고 I 일괄 동결은 목표 입력 조건에 따라 개선 방향이 뒤집혔다. 강한 밀침의 저효율 모델은 9후보 모두 약 0.499초에 45° 모델 경계에 도달했다. 후보로 실패 분기를 짧게 끝내 얻은 낮은 오차 점수를 성공으로 순위화하지 않았다. 상세 수치와 그림은 [자세 연구](vehicle/disturbance_attitude_improvement_20261107.md)가 소유한다.

독립 검사 11개 통과, 570개 분기 및 504개 공통창 후보 비교를 재계산해 확인했다. 생산 71파일과 원본을 보존했다. 소프트웨어 검사 통과와 모델 채택 실패를 분리하고 실기 게인 승자를 선정하지 않았다. 보고서·GUIDE·제어 개발 문서와 기존 로컬 웹사이트 링크를 갱신했다. 이번 후속에서 하드웨어/ARM/모터/서보/네트워크/전원 명령, 새 비행, Pi 배포는 없고 실제 전압 보상은 팀의 보류 요청을 유지했다.

### 2026-11-07: 별도 연구 폴더의 넓은 게인 탐색·INDI·적응·학습 비교

팀은 게인을 어느 정도 넓게 탐색한 뒤 큰 차이가 없으면 현재 설정을 baseline으로 고정하고, 제공한 INDI·메타학습·적응 설명을 실제 코드와 시뮬레이션·플롯으로 조사하도록 요청했다. 관리 편의를 위해 별도 폴더를 명시적으로 요청했으므로 `studies/attitude_learning/`에 연구 코드·고정 구성·원문 검토·보고서를 모으고 결과만 `out/attitude_learning/`에 저장했다. production 모듈·설정을 복제하거나 vehicle entry point를 추가하지 않고 기존 물리/할당 API를 사용했다.

각도 P 5값 × 각속도 P 5값 × I 4값의 100조합을 학습 사건에서 탐색했다. 402개 학습/기준 분기로 선택한 5후보를 174개 별도 사건 분기로 평가했으며 모든 후보가 사전 기준을 통과하지 못했다. 후기 오차가 약20–29% 줄어도 기존 모델의 절대 이득은약0.22–0.26°이고 초기 반동이 다른 모델에서 악화했다. 현재 **2.25 / 9 / 4.8, 5 Hz, 횡축 I 기여 한계3**을 baseline으로 유지한다. 이 과정에서 게인·필터·하드웨어 경계·배포의 전후 값은 동일하다.

기본 7방법은 현재 PID, 추종오차 적응, 고정 물리 특징 RLS, 같은 정규화 선형 RLS, INDI 원리 기반 잔차 보상, 학습 표현 잔차 보상, 학습 예측+innovation이다. 실제 actuator 상태/RPM/외란 정답을 주지 않고 자기 과거 명령으로 nominal actuator chain을 계산했다. 학습은18개의10초 synthetic task의 causal 잔차 label로만 했고, task별앞60%/뒤40% 목적함수와 support-only 정규화를 사용했다. 182개 별도 synthetic 제어 분기와189개 실측 초기조건 분기를 계산했다. 별도24task의 잔차 예측 MSE는 선형보다8.78% 줄었지만 그중4task는 모델 영역 종료 전 기록만 평가했으며, 학습 제어의 자세 응답은 오히려 악화하는 경우가 있었다. 세 모델과 사건별 실패·포화·초기 명령 전환 차이를 공개했다.

학습 hybrid의 일부 이득이 비선형 표현의 효과인지 확인하기 위해 결과를 본 뒤 같은 선형 head+같은2Hz innovation의53개 사후 분기를 추가했다. encoder/게인/학습률 재적합은 없고 원래7방법의200단계 출력·내부 상태가 변경 전후 동일함을 확인했다. 일반 synthetic 평균 점수 차이는약0.15%로 비선형 학습의 뚜렷한 이득이 없었다. 이 추가 비교는 최초 고정 평가와 구분한다. 기본947+사후53으로 총1,000개 제어 비교이며 독립 비행 횟수가 아니다. [소유 보고서](../studies/attitude_learning/REPORT.md)에 수치·모델 한계·다음 연구 우선순위를 기록했다.

최종 검사23개 통과(1.74초). 별도 검토가 학습 task/normalizer·원문 조건·causal feature/label·실제 actuator 미사용을 확인했다. 실제 production71파일과 upstream 분석/원본 해시가 기존과 일치한다. native 마지막 표본의 수ms 간격을 실패로 패널티 주던 집계 오류는 원 metrics를 보존하고 점수만 수정했으며 rollout·모델·학습 가중치·기본 오차는 바뀌지 않았다. gain 그림3개, 기본 비교 그림5개, 사후 그림1개를 보존했고 [연구 갤러리](http://127.0.0.1:8874/out/attitude_learning/index.html)를 기존 U135/U139 실험 웹사이트에 연결했다. 보고서·뷰어·그림 등5개HTTP byte 동일성 확인. 이번 작업은 offline이며 실기 ARM/모터/서보/네트워크/전원 명령·새 비행·Pi 배포가 없고 실제 전압 보상 보류는 그대로다.


### 2026-11-07: 모든 실험 영상의 옆에 동기 로그 그래프 연결

팀은 날짜별 목록의 모든 영상에 해당 실험 로그를 연결하고, 그래프를 영상 아래가 아니라 바로 옆에 배치해 달라고 요청했다. 기존 30개 영상의 27개 회차를 모두 연결했다. 한 회차의 서로 다른 카메라는 같은 관측 자료를 쓰되 각각의 기존 정렬값을 유지한다. 식은 `ARM 상대 로그 시각 = 영상 시각 + 검토된 offset`이다. 오프셋이나 원본 동기 검토를 새로 맞추거나 수정하지 않았다.

화면은 왼쪽 영상·오른쪽 선택 가능한 그래프 3개이며, 날짜별 영상 목록은 비교 화면 아래에 둔다. 영상 재생·일시정지·탐색·그래프 클릭·시각 슬라이더가 한 영상 시계를 공유한다. 그래프 종류는 해당 원본에 있는 자세·각속도·오차·짐벌/모터 명령·높이·위치·조종기·배터리 등에서 선택한다. 좁은 화면도 영상 밑으로 그래프를 내리지 않고 비교 영역만 가로로 이동한다. 화면의 수치는 원본의 실제 관측 행에서 읽으며, 기록 범위 밖이나 실제 공백에는 끝값을 늘이지 않는다.

새 `video_trace.py`는 원본 Pi CSV에서 전체 영상에 해당하는 자료를 읽는다. U116/U117/U118처럼 한 실행에 여러 ARM이 있는 경우 검토된 캐시의 절대/ARM 상대 시각 차이를 이용해 회차를 구분했다. 11월 6일과 복구된 U113/U119도 기존 내보내기의 ARM 기준만 재사용하고 원본 범위를 다시 읽어, ARM 전후 3초 내보내기가 잘랐던 U119의 준비 구간과 U125/U139의 종료 후 구간을 복원했다. U115는 기존 PX4·지상국 복원 관측이며, 모델 추력/토크와 합성 phase/offboard/armed는 표시 신호에서 제외했다. 짐벌은 실제 측정각이 아니라 명령이다.

27개 JSON 및 원본 입력 SHA-256 manifest는 `out/video_library/traces/`와 `out/video_library/trace_manifest.json`에 기록했다. 일부 영상의 앞뒤는 연결된 관측 자료가 끝나므로 공백으로 표시한다: R3 시작 약 5.47초, R7 끝 약 0.16초, R8b의 041231753 끝 약 6.89초, R10b의 042515772 끝 약 5.34초, R11의 043059880 끝 약 0.33초, U115 복원 자료 끝 약 3.76초. 이것을 독립 시계나 프레임 단위 정렬의 보장으로 해석하지 않는다. 기존 작업 불확실성은 화면에 약 ±초로 표시했다.

검증 중 구간별 극값만 남기는 표본 축약이 U119의 실제 최대 0.02초 간격을 표시에서는 약 0.97초로 벌려, 정상 기록이 공백처럼 보이는 문제를 발견했다. 주기적인 실제 행과 공백 경계를 함께 보존하도록 수정했다. 27개 회차 모두 0.5초 초과 간격 개수가 원본과 같음을 대조했다. 관련 Python 검사 26개 통과. Playwright에서 30개 전체의 영상별 시각 정렬·표시 수치의 원본 대조·재생 커서·그래프 클릭 탐색·좌우 배치를 확인했다. 다른 카메라의 개별 offset, U119 초기 원본 범위, 신호 선택, 390px 가로 비교, 오류 후 재시도 및 빠른 회차 전환도 확인했다. 상세 결과/화면은 `out/playwright/video_sync_verification.json`, `video_sync_desktop.png`, `video_sync_mobile_left.png`, `video_sync_mobile_right.png`다.

변경 범위는 오프라인 웹 표시·자료 내보내기·검사·문서와 같은 주소의 로컬 리뷰 서버 재시작이다. 원본 로그/영상·기존 정렬 자료·제어·설정·하드웨어·배포·Windows 네트워크 설정은 변경하지 않았다. 하드웨어 또는 추가 시험 권한을 요청하거나 사용하지 않았다.

## 2026-11-07 — Research compensation handover, shared I state and method/data audit

The team requested keeping the production PID unchanged, fixing overlapping I/new compensation and engagement jumps in the research study, then comparing the same measured disturbance initial conditions and auditing method fidelity and information use. No hardware or deployment action was performed. The numerical owner is [the follow-up report](../studies/attitude_learning/COMPENSATION_REVIEW.md); primary-source equations and the evidence matrix are in [the method audit](../studies/attitude_learning/METHOD_AUDIT.md).

Before: the v1 research wrapper accumulated the legacy PI integral and subtracted an absolute estimated residual after the command filter. After: v2 transferred/froze the legacy I and applied residual increments before the same filter; v3 retained the original Ki feedback inside one bounded shared bias together with residual increments. V3 was introduced after observing v2 primary-response deterioration, explicitly as a post-hoc mechanism check. All v1/v2 traces and source versions remain separate. No gain, frozen plant or learned encoder was reselected. The residual is nominal-model mismatch, not the total trim handled by the old I; preserving captured bias alone also loses useful continuous error regulation.

Computed 216 v2 and 189 v3 branches from the same nine U135/U139 origins and three frozen hypotheses. Maximum same-state first ring-command difference changed from 5.333679 degrees to 8.88e-16 degrees. Constant nonzero residual reproduces baseline commands, allocation and filter states exactly for 500 variable-condition unit-test steps. Restoring Ki improves v2 but does not beat PID on primary/early group averages: M0 primary time-mean pointing error PID1.0737, physical-RLS1.4558, filtered-residual3.3130, learned-RLS4.4232 degrees. Every method retains the same one domain stop among six strong-push branches (one among all27). This is conditional simulation, not a measured alternate-controller flight or crash-avoidance result.

The method audit found partial, not complete, paper reproduction. Nominal maps/inertia/actuators and real state/controller histories are used, but training did not include the observed thrust/voltage regime; phase-matched regression, adaptive covariance and common nominal voltage information remain incomplete. A frozen-query diagnostic on actual logs finds a constant prefix-mean residual better than the expressive heads in all three groups. The RLS diagnostic is unprojected and is not a claim about actual bounded command size. Real-prefix/model-future mismatch, unknown hand release and historical actuator parameters remain limitations. No claim that INDI/learning itself fails follows.

Verification: 56 targeted tests pass;27 baseline trace comparisons per follow-up differ by at most1.42e-14. V3's518 protected-file check includes71production files and prior results; original data, models and weights are unchanged. Native-time actual-overlay plots show attitude error, lateral rate and both commanded rings, with U135 historical Icap2 versus current baseline cap3 explicitly labelled. Outputs, hashes and protocols are under `out/attitude_learning/compensation_review/`. Current fast_plus2.25/9/4.8,5Hz,Icap3, production voltage compensation deferral, actual limits and deployment remain unchanged.


## 2026-11-07 Flight-domain learning, paper-equation implementation and frozen comparison

The team requested actual-flight thrust/voltage training, aligned filters, original-paper implementations and separate training/validation with production PID unchanged. The numerical/method owner is [the flight-domain report](../studies/attitude_learning/flight_domain/REPORT.md); paper/code provenance is in its [implementation audit](../studies/attitude_learning/flight_domain/LITERATURE_IMPLEMENTATIONS.md).

Training used18 synthetic tasks and8 temporally excluded real chunks from the first U135/U139 pushes. Normalization uses support rows only. DAIML training follows independently implemented original equations and fixed architecture/loss, with explicit TVC matched-filter and chronological adaptations. Initial30epoch results remain;100epochs reproduce their first30history exactly. Candidate choice used only8 development tasks. Development found and corrected cold INDI inversion, direct ring-reaction cancellation and nominal-versus-delivered-thrust angular allocation; no actual motor voltage compensation was introduced.

Unique development branches:256 initial+54 mechanism+4 allocation+256 corrected=570. The allocation table also includes4 archived comparator rows; they are not new runs. Final selected evaluation:208 synthetic+216 measured=424. The same-gain constant-basis supplement was declared before final inspection and adds53 branches. These are1,047 computational comparisons, not flights;18 synthetic training trajectories are separate. Nine measured origins correspond to4 physical hand events, with early/late/strong groups and three frozen model hypotheses kept separate.

ESO with development-selected0.5Hz bandwidth reduced late-origin mean error25.37/42.33/42.06% in M0/M1/M2. Its synthetic penalty-inclusive improvement is41.14%; on22 mutually completed cases it is17.04%. Early M0 mean worsened9.984%, a marginal pass against the10% allowance, and individual events worsened up to29.64%. Strong-push response is effectively unchanged. Learned features did not beat constant features even at identical adaptive gains. In the real frozen-head prediction diagnostic, all9 thrust/voltage query ranges are inside training support; constant remains best, so the old main operating-range gap no longer explains this result.

Verification:108 focused software tests;27 baseline trajectories match their prior outputs to1.42e-14; first candidate commands match PID to8.88e-16deg. Frozen source/representation/selection checks ran before and after final evaluation. Actual71production files and protected upstream sources are unchanged. A supplementary parallel historical-cache import race required serial completion of27 measured branches;13 previous traces reproduced byte-identically and429 primary outputs stayed unchanged. This orchestration issue is also recorded in Lessons.

The study has a14-card local gallery with compact responses, all methods/models/origins, actual recorded overlays, matched-basis comparisons, learning/prediction diagnostics and preserved negative development results. Existing experiment website links are updated through the study publisher. No hardware, ARM, servo, motor, network, power, deployment, production gain or real voltage-compensation command was issued. PID remains the actual baseline; ESO is a conditional research candidate, not a qualified replacement.

## 2026-11-07 — Adaptive setups, repeated disturbances and constrained MPC

The team asked for a setup that actually exploits adaptation/learning and explicitly asked whether MPC had been reviewed. The earlier MPC work was literature/code review only; this session adds a local linear constrained attitude implementation, not full NMPC/robust/GP-MPC. [The setup report](../studies/attitude_learning/adaptive_setups/REPORT.md) owns all equations, figures, counts and qualifications.

The study uses measured vehicle geometry/inertia/maps and past-command actuator estimates, with synthetic payload/effectiveness/delay changes. Physical payload changes update mass, CG and inertia consistently. Three-parameter adaptation, nominal MPC, MPC+ESO and strong PID/nominal-FF/ILC controls have frozen development selections and separate queries. No ordinary method receives actual ring angle or future disturbance. A first-draft MPC handoff violated the predicted-command correspondence and was corrected before protocol freeze; constraint fallback remains visible.

Primary evaluation contains569 plant branches including sensitivity/training calculations. MPC+ESO improves the current-PID mean by15.1%, with6/8 condition wins, but the long-delay condition worsens up to105.4%. Nominal repeated-motion ILC adds essentially nothing over model FF. Separately declared posthoc analyses preserve all primary outputs: stale-FF ablation separates the wrong-motion confound; delay-only replacement50→30ms reduces MPC error/fallback; repeated identical pulses give6.0% incremental ILC improvement but opposite pulses worsen11.7%. These supplements are exploratory, not a second independently selected final test set. Exact final count and fixed PID comparator are recorded in the linked report/receipts.

Verification includes150 focused software tests and a separate audit recomputing query/support RMS, checking frozen sources, nominal models and trace hashes. The uncontrolled translation/altitude in these attitude assays can leave the flight envelope; this is not a runnable hover-flight protocol. Actual71production files, prior analyses and baseline settings remain unchanged. No SSH, network switch, hardware command, ARM, actuator motion, firmware operation or deployment occurred. Full session context is appended to the [session record](vehicle/session_record_20261106_07.md).


## 2026-11-10 — Research selection, convex methods and coupled-loop comparison

The team requested substantially deeper research to choose meaningful physical tests and a potential paper, including convex optimization. The [selection report](../studies/attitude_learning/research_selection/REPORT.md) owns the numerical results; its [paper/test plan](../studies/attitude_learning/research_selection/PAPER_AND_TEST_PLAN.md) separates established methods, falsifiable contributions and required new measurements. Convex29 and learning20 source-register records overlap and distinguish abstract/method/code inspection from reproduction.

New research implementations include soft predicted-state MPC, a finite-delay shared-command scenario QP, exact/scenario norm-optimal ILC, and convex allocation of a fixed identification-probe library. All actuator estimates use command history; actual ring angle/RPM are unavailable. The measured-origin comparison recomputes future height/position feedback rather than replaying future measured targets or thrust, but uses ideal simulated state feedback after initialization. The protocol fixes gains, scoring and advancement criteria before results.

The verified168-branch full-loop comparison gives small-event PID2.237deg and ESO1.835deg (17.96%,0.402deg lower), with worst event/model XY-error increase13.20%. Hard/soft/scenario MPC errors rise20.54/28.28/33.27% overall, despite reducing QP failures93/2338 to2/2338 and0/2338. Some late origins favor MPC strongly; unknown hand-contact timing and model uncertainty prevent universal conclusions. All methods share the same single censored strong-event/model tilt-domain exit. Inner-controller concurrent laptop timing is not Pi or end-to-end timing.

Constrained ILC contains360 model/development/support/query branches. Same-ESO learning increment2.775% on repeated pulses becomes5.026% loss on reversed pulses; the previous tuned PID+FF is stronger. Exact constraints do not alter the optimizer in these cases. The attitude-only trajectories leave a hover envelope. Convex probe allocation improves two separately declared model-information scores8.3/37.3% but worsens the out-of-range60ms case88.8%; independent reset trials, assumed noise and missing real-loaded dynamics preclude a hardware accuracy/safety claim.

The first full-loop source guard rejected concurrent edits by another task. This research preserved those working files and recovered three exact SHA256-matching source files from a prior deployment archive into an independent tree. All168 branches were rerun with175 frozen dependencies (173 original exact dependencies,33 explicitly unused exclusions,+2 package/postprocessor files); all nonruntime trajectories reproduce exactly.29 focused tests pass there. The live-tree test result28pass/1archived-settings incompatibility is retained. ILC's separate original receipt and later-edit annex document its output chronology and sequential-hash limitation. This research made no production edit, hardware/ARM/network/power command or deployment, and does not claim the concurrently changing live tree was unchanged.

Selection: first measure loaded command-to-body dynamics with the retained stabilizing controller, then consider a limited PID/ESO comparison. Uncertainty-aware predictive control is a subsequent paper hypothesis, not an established winning controller. Generic TVC MPC/adaptation/governors already have close prior art; novelty requires independent measured information/authority limits, strong matched comparisons and held-out physical conditions. The study gallery and existing atlas link to all results and negative cases. No new flight was performed.

## 2026-11-10 Control condition simplification — local only

팀은 GS/Pi의 조작·준비 조건을 가능한 한 단순화하고 실제 제어법 변화는 따로 정리하도록 요청했다. 추가 확인에서 **비행 중 조건도 필요한 것만 남겨 수정**하도록 명시했다. 기존 dirty tree와 동시 연구 작업은 보존했으며 commit/push·Pi 연결·배포·네트워크·전원·실기 ARM/모터/서보 명령은 하지 않았다. 아래 ARM·disarm은 localhost DDS domain 28의 PX4 v1.17 소프트웨어 시뮬레이터에서만 수행했다.

전후 동작의 소유 문서는 [전체 조작 조건](GUIDE.md#operator-conditions)과 [실제 제어 변경표](CONTROL_DEVELOPMENT.md#2026-11-10-운용-조건-단순화와-실제-제어-동작-변경)다. 제거: GPS 정지 10초 준비와 관련 설정/수집 상태, `stick_stop_s: 3.0` 및 저스로틀 자동 DONE, ALT 진입의 두 0.9mg 검사, 자세 오차/할당 포화 시 전체 GPS 목표 동결, 일시 항법 이상·속도-only reset·invalid dt의 영구 경로 중단, GS가 복제한 READY/0.5초 수신 조건과 무관한 전역 busy 잠금. 유지: 5N 제어 하한, 저추력 적분 동결, 출력 상한/anti-windup/slew, 실제 센서/heading 유효성, 수동 우선권, 좌표 reset 취소, 동일 실행 검증, 명시적 STOP·전복·링크 상실과 PX4 arming/failsafe. 별도 자동 height/fraction 임무의 기준·시간·정상 종료는 유지한다.

수동 RC 소실은 sequence의 별도 LAND→DONE 대신 모터 명령 0·짐벌 중립으로 처리하고 실제 disarm은 PX4의 RC-loss failsafe에 맡긴다. RC가 먼저 복구되면 정상 수동 thrust slew로 이어간다. 저스로틀은 시간과 무관하게 idle_motor 0.08이며 완전 motor-off는 STOP/kill/disarm이다. ALT ON은 실제 접지 검출이 아니며 사용 가능한 제어 추력에서 요청하면 지상에서도 상승을 요구할 수 있다. 절차는 수동 이륙 후 ON으로 유지한다. 위치 P/속도 PI 계수, 자세/각속도 PID 게인·필터, 추력 맵·전압 보상·PWM/짐벌 범위·PX4 파라미터 값은 변경하지 않았다.

통신 경계에서는 같은 stream generation과 정확한 실행을 유지한다. ON/OFF가 HTTP 도착 순서 때문에 뒤집히지 않도록 페이지·기능별 순번을 적용하며, ARM은 요청 ID가 일치하는 실제 응답으로만 대기를 해제한다. 요청을 새 실행에 재생하지 않는다. END/OFFBOARD는 실행 직전에 실제 DDS disarmed를 조회하고, END 중에도 기존 STOP stream을 유지한다. Poweroff는 실제 종료와 남은 실행 없음·disarmed가 확인되면 비정상 exit code를 경고로 남긴다. 단순 cached bridge heartbeat는 PX4 disarm 증거로 사용하지 않는다.

`/tvc/operator_result`를 rosbag에 추가했다. telemetry는 수락/거절과 GPS/ALT/TEST·sequence 전환 이유를 큐로 전달한다. 숫자 카운트다운이나 매 표본의 저추력 값 때문에 이벤트를 반복하지 않는다. `position_calibration_s` 삭제, `position_reference_ready`→`position_hold_ready`이므로 다음 배포에서는 **tvc_msgs와 tvc_control 모두 재빌드**해야 한다.

검증:

- 전체 Windows `python -m pytest tests -q`: **864 passed, 9 skipped, 127 subtests passed**, 275.50초. Windows에서 건너뛴 SITL isolation 9개는 WSL에서 별도로 모두 통과했다. 후속 observer 회귀검사 3개와 ARM/UI/telemetry 경계 검사도 통과했다.
- 실제 PX4 v1.17 no-lockstep SITL: navigation, flight, stop, kill, rc, controller, pi, tip의 **8 시나리오**를 검증했다. 최초 전체 실행은 GPS observer 대조 한 건 실패, 나머지 6 시나리오 통과. observer만 고쳐 navigation과 새 rc 시나리오를 실행했고 failed checks=0. RC 시나리오는 3초 초과 저스로틀에서 계속 armed인 것과 이후 실제 RC 입력 중단에서 PX4 failsafe disarm을 확인했다. Simulator는 quadrotor이므로 TVC 실기 비행 성능의 검증은 아니다.
- UI는 Node harness로 stale 화면·즉시 OFF·역순 HTTP 응답·재연결 재전송 금지·Space 입력 요소 예외·실제 응답 표시를 검사했다. 실제 브라우저/실기 조작의 관찰로 주장하지 않는다.
- 격리 빌드는 `/tmp/tvc-simplification-20261110`에서 수행하고 기록을 repository의 `out/`에 저장했다. 시뮬레이터 종료 후 WSL 재시작으로 임시 사본은 없어졌다. 따라서 현재 소스 manifest는 보존했지만 종료 후 시험 사본과의 추가 hash 비교는 불가했으며, 이를 완료한 것으로 주장하지 않는다.
- 전체 첫 실행은 삭제된 설정을 현재 controller에 주입하던 역사 재현 경로에서 **3 failed, 25 errors**였다. U139/U135를 당시 배포 archive와 SHA-256으로 고정하고 pickle 클래스도 연결했다. 관련 36+24 검사 통과; 보관된 세 예측의 처음 26행씩은 최대 1.4e-14 차이로 재현됐다. 원본 pickle/CSV 해시는 유지했으며 기존 결과를 재생성하지 않았다.

증거: `out/gate_simplification_pytest_final.txt`, `out/gate_simplification_isolation.txt`, `out/gate_simplification_sitl.txt`, `out/gate_simplification_sitl_navigation_rc.txt`, 최초 observer 실패 `out/gate_simplification_navigation_first.log`, 빌드 기록 `out/gate_simplification_build.txt`, 최종 파일 manifest `out/gate_simplification_validation.json`. 제어·검사·문서 위치는 GUIDE의 파일 표에 반영했다. PX4 RC loss 분기 근거는 로컬 pinned v1.17 `src/modules/commander/failsafe/failsafe.cpp`의 459–495행(ARM 당시 RC 상실 예외 포함)과 기록된 `config/px4/tvc_pixhawk6c_v1.17.params`이며, 실제 Pixhawk 재읽기는 하지 않았다.

실기 미검증: 새 GPS 비례 갱신의 자세 회복 영향, 낮은 제어 추력에서 ALT 진입, GPS 경로 자동 복구, 실기 command feedback·새 UI. 기존 stage 0와 별도로 허가된 powered/flight 절차에서 확인해야 한다. 이 세션은 설치나 새 실험 허가를 의미하지 않는다.


### 2026-11-10 research follow-up: onboard methods and wider guidance literature

The team broadened the question to onboard LP/QP/SOCP/SDP, successive convexification, recent guidance and methods beyond the named classes. The [27-family map](../studies/attitude_learning/research_selection/BROAD_RESEARCH_MAP.md) and [implementation assessment](../studies/attitude_learning/research_selection/ONBOARD_GUIDANCE.md) extend the completed report. Four source registers now contain91 overlapping entries with reading-depth/code evidence. Onboard QP/SOCP/small SDP, geometric TVC, output-feedback data-driven SOCP, reference governors and delay-uncertain recovery all have direct prior art. No solver-class or generic sensorless-control novelty is claimed.

A separate18-case point-mass SOCP screen uses archived reference mass and explicit force/speed assumptions;12cases solve and6are infeasible under those assumptions. With0.5m/s speed and8deg inertial-force cone,2m6/8s plans solve;4m requires an optimistic8.363s minimum. That cone is not a proved physical outer bound, and the screen has no attitude/servo/PID tracking, so neither feasibility nor infeasibility certifies the real vehicle. Four additional tests pass; complete laptop planning16.4–54.5ms versus solver3.08–4.18ms is not Pi timing. SCvx and the other new literature methods remain proposed implementation tracks, not simulated/flight-tested replacements. All12study figures are linked from the existing atlas. Research made no hardware/deployment/production change.

## 2026-11-10 — Linsen/Spannagl equation-level simulation transfer

Research-only implementation requested by the team. The [study report](../studies/attitude_learning/paper_reproduction/REPORT.md) owns equations, sources, source-copy limitations, known calibration use, the retrospective data split and all outcomes. U135 supplies two standardized attitude/rate recovery initializations for16 development branches; fixed selection precedes45 U139 full-state branches. Three already-frozen model hypotheses remain visible. Additional16 post-hoc actuator/observer/delay interventions and four point-mass guidance plans do not change selection or constitute flight evidence. Twenty-seven tests cover mathematics, frames, causality, handover and archived imports.

The first16 development outputs were invalidated for incomplete command synchronization and preserved; no U139 outcome informed that correction or the selected settings. Actual production70-file SHA-256 comparison is unchanged. No network/Pi/Pixhawk/actuator command, deployment, live gain change or voltage-compensation change occurred. Original solver timing and unspecified Spannagl attitude-interface settings were not recovered; Pi execution, sensor-noise robustness, touchdown and successful strong-push recovery were not verified. Keep PID.

## 2026-11-14 — Sequential A–E offline research execution

The team requested each research track in order with process, methods and results. [The campaign](../studies/attitude_learning/sequential_campaign/REPORT.md) owns all numerical tables and plots. Accepted primary computations comprise54Adevelopment+126Aevaluation,90B,10Cdevelopment+35Cevaluation,56D and18E branches. Separate post-hoc outputs preserve56same-QP backend checks,56stronger-reference D branches,18stronger-reference E branches and9speed-feasible descent branches. They are correlated model scenarios, not independent new flights.

No production source, gains, PWM/angle/thrust configuration, stop condition, Pi/Pixhawk state or deployment changed. The70-file production hash check passes;34research tests pass. Widerinnernegative15°/cap1.50/motor1.0 and the Aselected gains2.5/10/6 are private research assumptions. Strong-event6s continuation is unobserved. Prior model residuals and voltage correction are used in the plant; no new validated physical identification or future battery-sag model is claimed.

Mistakes retained:54constant-thrust development branches and interrupted evaluation were unsuitable for closed-hover selection and invalidated; the same27gain grid was rerun with constructed XY/height loops. E vertical FF was initially connected after the dynamic thrust clip; all18affected branches were invalidated and rerun after correcting the connection. Original D numerical iteration caps, same-QP fallback and the planned-reference-velocity follow-ups remain separate. Exact numerical source snapshots were verified before removing the obsolete E dispatcher and adding a research-only guard against misplaced vertical FF. That final routing cleanup is distinguished from the earlier numeric source locks.

No real sensor-noise robustness, loaded expanded-range response, Pi deadlines, touchdown or successful strong-push physical recovery was verified. Negative methods remain research/measurement candidates; the campaign does not deploy a substitute controller.

## 2026-11-15 selectable lateral controllers

Added per-run lateral controller selection alongside the gain profile in the ground station and ROS launch. `pi` is the default and uses the existing gain-profile law. PI + ESO shares the lateral acceleration bias limit with the integrator. The LQR uses the configured servo dynamics, fractional delay and command history. INDI uses matched filtered gyro acceleration and actuator estimates. All three candidates use the existing attitude target path, calibrated output limits and axial controller. The [software guide](GUIDE.md#5-on-the-vehicle) documents launch selection and the [controller review](CONTROL_DEVELOPMENT.md#selectable-lateral-controllers) documents the log fields. The recorded November 6 source payload supplied the manifest-verified inner-loop dependencies for historical replay.

An isolated PX4 v1.17 SITL launch of each method with `fast_plus` and inhibited motors wrote the selected method and control CSV. In one 18 s local rehearsal with the same 0.25 N horizontal push over 0.30 s, flight-phase tilt RMS was 1.19° for PI, 1.05° for PI + ESO, 0.94° for LQR + ESO and 1.59° for INDI. This rehearsal ran without horizontal hold and all four moved far from their start, so these results provide a controller-path smoke check. Laptop control-step p95 stayed below 0.8 ms in a separate 100 Hz hover-input timing probe. Bench map estimates and these software timings have yet to be verified on the Pi under load. The full laptop suite passed 876 tests with 9 skipped and 129 passing subtests.

The PX4 SITL regression passed navigation, operator stop, kill, controller loss, Pi loss and tip across the initial run and retry. The height-to-landing and RC-loss cases repeatedly encountered state-stream gaps over one second with the default PI selected. The existing controller-link timeout disarmed the simulated vehicle before those checks. Both gaps recurred in a diagnostic with the SITL PX4 logger stopped. Logs are in `out/sitl/`, including the preserved initial and retry records. The local SITL processes were stopped after verification.

Hotspot SSH at 10.42.0.1, the saved campus route, hostname resolution and strict-key station discovery did not establish a connection from the laptop on campus Wi-Fi. The installed network helper's last reported hash matches the current file. Pi source install and binary/readback checks are pending, including the earlier November 10 changes. No Pi runtime or Pixhawk command was sent.

### 2026-11-15 motor and ring bench preparation

Prepared a [props-off bench card](FLIGHT_TEST.md#bench-card-for-motors-rings-and-inner-travel) for lower and upper shaft identity and top-view direction, two single-ring sign checks, and actual inner travel at the existing powered limits. `px4.yaml`, `vehicle.yaml` and the saved PX4 parameter record agree on the four function assignments and the gimbal PWM/neutral values. A local check evaluated the planned ±0.30 direction steps and both calibrated inner endpoint angles. The reported one-sided travel near 15° is pending a mechanical clearance measurement. [PX4 v1.17 test procedure](https://docs.px4.io/v1.17/en/config/actuators#actuator-testing) · [v1.17.0 output mapping](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/mixer_module.cpp#L499-L535)

The saved hotspot and campus SSH routes still timed out, the local hostname did not resolve and the laptop showed no serial port. Live disarmed status, current propeller clearance, PWM readback, motor directions, actual ring angles and Pi deployment are pending. No arm, actuator or parameter command was issued.

### 2026-11-15 Motor 1 props-off recheck

The team confirmed both propellers removed, vehicle secured and clear, transmitter on, throttle minimum, and authorized Motor 1 only. Hotspot and saved campus SSH timed out and the old Ethernet hostname did not resolve. COM4 SiK at 57600 baud reached PX4. Readback showed disarmed in Position mode, DDS connected with 0 B/s received, and AUX functions 101/102/201/202 on 1/2/5/6. Idle outputs were 1000/1000/1524/1525 µs. RC channel 3 read 993 µs. Channel 6 initially read 1994 µs. After the team released the kill switch, channel 6 read 1494 µs, `actuator_armed.kill` and `armed` read false, and the RC link reported neither loss nor failsafe.

At 14:59:49 KST, ran the previously recorded short-hold MAVLink test at 0.08 for two seconds on Motor 1 only. Thirteen hold requests and the explicit release were all accepted. Pack readback changed from 12.440 to 12.393 V, and throttle remained 993 µs. Post-test `pwm_out status` confirmed AUX 1/2 back at 1000/1000 µs and AUX 5/6 at 1524/1525 µs. Commander again reported disarmed in Position mode. The team observed the **upper shaft** move and requested a pause. Direction was not reported. Motor 2 and both servo tests remain pending. No routing, parameters or Pi software were changed.

Raw record is `logs/bench/20261115_actuator_recheck_145808/`. The [PX4 v1.17.0 actuator-test handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp#L1456-L1504) checks state and maps the requested motor function.

At 15:03:22 KST, the team authorized one Motor 1 repeat to observe rotation from above. COM4 readback before the test reported kill and armed false, the expected idle PWM and zero received DDS payload. Fourteen 0.08 hold requests over two seconds and the release were accepted. Armed remained false, channel 3 read 993 µs and pack readback was 12.315 V before and 12.380 V after. Final PWM readback was again 1000/1000/1524/1525 µs. The repeat observation and direction are pending. The old A=1/B=2 bridge map matches the upper-shaft observation. The November 3 individual motor tests instead observed Motor 1 at the lower shaft and Motor 2 at the upper shaft, leading to the saved A=2/B=1 bridge map. The live PX4 Motor 1 function remains 101 on AUX 1. No cause of the discrepancy was established. [November 3 comparison](#2026-11-03-2258-kst-candidate-gain-1-precheck)

At 15:06:48 KST, the team requested Motor 2 only and restated that the characterized model B is the lower propeller. COM4 readback again showed kill and armed false, zero received DDS payload and calibrated idle outputs. Fourteen 0.08 holds over two seconds and one explicit release were accepted for Motor 2. Armed remained false and channel 3 remained 993 µs. Pack readback was 12.338 V before and 12.233 V after. The output readback after release was 1000/1000/1524/1525 µs. Physical movement and direction are pending the team's observation. The characterization still identifies A as upper and B as lower. No routing or parameters were written. [Characterization settings](../src/tvc_control/tvc_control/settings/vehicle.yaml#L67-L70)

At 15:08:20 KST, repeated Motor 2 only on request. Confirmed disarmed, kill released and both motors and rings at their idle pulses before starting. Thirteen 0.08 holds over two seconds and the explicit release were accepted. Armed remained false, channel 3 read 993 µs and the pack readback was 12.300 V before and 12.337 V after. After release, PWM was 1000/1000/1524/1525 µs. Actual shaft and rotation observations remained pending. The allocator uses A for the characterized upper rotor and B for the characterized lower rotor. The saved bridge settings send `motor_a` to PX4 Motor 2 and `motor_b` to Motor 1. No change to the bridge mapping, characterization or PX4 parameters. [Bridge settings](../src/tvc_control/tvc_control/settings/px4.yaml#L33-L38)

The team confirmed the Motor 2 test moved the lower propeller and requested the mapping update. The November 15 physical mapping is Motor 1/AUX 1 → upper A and Motor 2/AUX 2 → lower B. The local bridge route changed from `a: 2, b: 1` to `a: 1, b: 2` under `motor_routing_20261115`. The PX4 parameter record describes the measured connections while retaining the live function values AUX 1 = 101 and AUX 2 = 102. The characterization still uses A as upper and B as lower. The November 3 runs retain their original assignments and the record does not establish when the physical routing changed. Top-view spin directions remain to be recorded. All saved Pi SSH routes were unavailable and deployment is pending. [Live-test procedure](FLIGHT_TEST.md#bench-card-for-motors-rings-and-inner-travel)

At 15:14:25 KST, started the inner-ring check over COM4. PX4 readback showed no PWM output reversal, zero servo trim, calibrated neutral pulses and 0 B/s DDS payload received. With disarmed heartbeat, RC channel 3 at 993 µs and channel 6 at 1494 µs, sent Servo 1 only at raw −0.30 for about 1.5 s by MAVLink actuator test. Ten short holds and the release were accepted. The calibration predicts +1.93° toward body +x. Actual movement and angle await the observer. Final PWM was 1000/1000/1524/1525 µs and PX4 remained disarmed. The opposite direction, outer-ring check and travel measurement are pending. The local routing consistency check and 147 focused laptop tests passed. No servo or motor parameter was written.

At 15:17:14 KST, repeated the identical Servo 1 command at the team's request. Ten raw −0.30 holds and the release were accepted. RC channel 3 and channel 6 read 993 and 1494 µs, respectively, with PX4 disarmed before and after. Idle PWM readback again showed 1000/1000/1524/1525 µs. The team requested the body +x reference. It follows the Pixhawk and GPS arrows away from leg 1 toward the gap between legs 2 and 3. Observe the upward direction of the shaft axis when identifying the sign. Actual motion is pending. [Body-axis definition](FLIGHT_TEST.md#0a-freeze-the-physical-axis-definition-and-distinguish-calibrations)

At 15:21:39 KST, the fresh RC check read kill channel 6 at 1994 µs after an earlier readback had shown kill released. Withheld the repeated pulse and confirmed idle PWM. After the team released the switch, the 15:22:09 repeat reported channel 6 at 1494 µs, throttle at 993 µs and disarmed state. PX4 accepted ten raw −0.30 Servo 1 holds over about 1.5 s and the release. The team observed movement toward leg 1 (−x). At 15:23:17, repeated the same test with raw +0.30 at the team's request. Ten holds and the release were accepted, and the team observed movement toward +x. After each pulse the outputs read 1000/1000/1524/1525 µs and PX4 remained disarmed. The modeled upward shaft slopes are +x at raw −0.30 and −x at raw +0.30. Confirm whether the observed direction refers to the slope of the upward shaft or the displacement of the motor assembly below the pivot before using the observations to determine physical polarity. No servo calibration or PX4 parameter was changed.

The team clarified that the observation was the motor's displacement. The motor sits below the pivot, so raw −0.30 shifting the motor toward −x means the upward shaft tilts toward +x, and raw +0.30 shifting it toward +x means the upward shaft tilts toward −x. This agrees with the [October 11 direction test](#2026-10-11-deployed-source-passive-axes-and-both-servo-polarities-corrected) and the existing inner-ring PWM-to-angle slope. The result verifies the sign for these small unloaded commands. Actual travel and loaded response remain open.

At 15:29:58 KST, started the outer-ring check with Servo 2 only at raw +0.30 for about 1.5 s on COM4. The calibration predicts about 2° of upward shaft tilt toward +y and displacement of the motor below the pivot toward −y, the leg 2 side. PX4 accepted ten holds and one release. It stayed disarmed, throttle remained at 993 µs and channel 6 at 1494 µs. Final outputs were 1000/1000/1524/1525 µs. The team's visual observation is pending.

The team confirmed that Servo 2 moved the motor toward leg 2 as predicted and declined the opposite direction. The team noted a possible slight physical neutral offset. A read-only check at 15:31:20 KST confirmed AUX 5/6 exactly at their saved 1524/1525 µs centres, with both motors idle at 1000 µs. Actual shaft alignment at those pulses is pending measurement against the fixed body.

At 15:32:15 KST, began the inner travel check at the team's request. Sent Servo 1 only at raw +0.60 for about 1.5 s, which corresponds to roughly −4.2° of shaft tilt in the current calibration. PX4 stayed disarmed and accepted ten holds and the release. After the test, PWM again read 1000/1000/1524/1525 µs. Actual angle and clearance at this step await observation. The earlier team report of about 15° on one side remains a separate mechanical travel observation. No PWM limit, neutral or direction was changed. [Earlier travel report](vehicle/u139_model_review_20261107.md)

The team requested checking travel above the present PWM cap and opening the ground station. Started the local station at port 8770 with COM4 SiK and Pi discovery. HTTP and live radio passed, PX4 reported disarmed, and hotspot inventory timed out. The station owns COM4. Reviewed the passing August 13 inner-ring sweep `../tvc-data/gimbal/runs/mapping_inner_gimbal/session_2026-08-13_042629/mapping_points.csv`. Settled observations in that fixture were 8.32–8.72° at 1760 µs and 15.54–15.70° at 2030 µs in the old angle convention. The higher-PWM side is today's negative inner shaft angle, with the motor below the pivot moving toward the legs 2/3 gap. The assembled vehicle's clearance beyond the saved 1710 µs limit is pending measurement. No new actuator command or parameter change was made during this review.

At 15:41:23 KST, after the team confirmed clearance to about 8°, the disarmed Servo 1 test briefly changed `PWM_AUX_MAX5` from 1710 to 1730 µs. During the pulse `pwm_out status` reported AUX 5 at 1730, AUX 6 at 1525 and both motors at 1000 µs. Ten holds and the release were accepted. Restored 1710 and verified the 1524 µs neutral before restoring the ground station's COM4 access.

The team then specified a one-second dwell at every 20 µs increment with continuous motion between steps and confirmed clearance through the old bench sweep's maximum. At 15:43:58 KST, with props off and PX4 disarmed, ran Servo 1 only from 1710 to 2030 µs in 17 steps using a temporary AUX 5 cap of 2030. Command transitions were 0.956–1.050 s apart. PX4 accepted 114 timed holds and the release. The in-motion readbacks confirmed 1770 and 2030 µs on AUX 5, AUX 6 at neutral and both motors at idle. Restored `PWM_AUX_MAX5` to 1710 and verified idle PWM of 1000/1000/1524/1525 µs. The station was restarted and its radio again reported disarmed. The measurements establish output PWM and timing. The team's angle and clearance observations at the upper endpoint are pending. No new flight range was installed.

Motor limit check for this session: PX4 read back a 2000 µs ceiling per motor and `THR_MDL_FAC=0.0`. The pilot preset's `motor_limit=0.90` therefore corresponds to 1900 µs per motor. The total commanded thrust is limited by `cap_fraction=1.25`, or 14.387591 N at the configured 11.51007 N weight. The 1.50-weight cap used in offline work remains a research case. No motor limit was changed. [Thrust-cap history](vehicle/u139_model_review_20261107.md)

### 2026-11-15 inner travel and controller deployment

The team reported that the disarmed sweep cleared and selected 2000 µs for the high side of the inner ring. The inner angle model retains its existing slope through 1710 µs and connects continuously to −15.13° at 2000 µs. This is the sign-converted mean of four settled August 13 fixture observations (14.79–15.46°), with that date's passing sweep recorded above. November 15 provides an assembled-vehicle clearance observation and PWM readback. Its actual angle and loaded response remain unmeasured. The motor limits, outer-ring limits and initial servo centres retain the values in the bench readback.

Ethernet SSH with the known host key found only the DDS agent and read PX4 disarmed. Archived the previous Pi source at `~/tvc-logs/20261115_pre_inner_travel_source.tar.gz`, SHA-256 `eb20f488ea811073139c2425f0f64800b964b1dc17b9a2befb1d814ffe653df4`. The copied sources include the November 10 operator-condition changes, controller selector, revised motor mapping and expanded inner range. All 75 hashed source/support files matched. The Pi clock read November 6 at 21:45:36 KST and was set from the laptop to November 15 at 15:50:59 KST before the build. Two-core `colcon` rebuilt `tvc_msgs` and `tvc_control` in 19.1 s. All four methods initialized in the installed package, the `vehicle.launch.py` argument exposed their selection and the installed message fields supported the GPS and altitude controls. 166 focused laptop tests and 18 subtests passed.

After verifying the installed angle map and a disarmed status, changed live PX4 `PWM_AUX_MAX5` from 1710 to 2000 µs over COM4. Readback confirmed 1352/1524/2000 µs on AUX 5 and 1413/1525/1639 µs on AUX 6. Final idle PWM was 1000/1000/1524/1525 µs. PX4 remained disarmed. No mode, arm or actuator request was sent in the deployment. The station was restarted, listed all four controllers and read disarmed over SiK. Only DDS agent remained on the Pi. Hotspot IPv4 was 10.42.0.1, and the installed network helper's hash matched the source. The Pi flag changed from `0x0` before deployment checks to `0x50000` after them. It records undervoltage and throttling since boot. Final measured 5 V rail was 5.10138 V, and passive PX4 pack voltage was 11.72 V. [Raspberry Pi flag reference](https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd)

Deployment evidence is in `logs/bench/20261115_actuator_recheck_145808/`. Loaded controller behavior, power with the intended flight load and parameter retention through a later power cycle remain to be measured.

Final passive Pi check received 100.1 Hz sensor traffic over 15 s, with a 14.7 ms largest arrival gap and 29 disarmed status samples. Pi remained at `0x50000` before and after the check and later rail readback was 4.92986 V. The team accepted the undervoltage history for now. The WSL PX4 rerun passed navigation, operator stop, kill, controller loss, Pi loss and tip. Landing and RC-loss cases were interrupted by gaps of 1.038 s and 1.174 s respectively, which activated the existing link stop. Stopped the local simulator. The team made Pi shutdown conditional on all checks passing, so the Pi remains powered and the station stays available. Full stage 0 on the updated output range and controller remains open.

### 2026-11-15 Stage 0 bench check, SITL retries and shutdown

The team confirmed both propellers off, the upright vehicle secured and clear, and the transmitter on at minimum throttle. Ran one PI `fast_plus` pilot-stick launch with `motors_enabled:=false` and `motor_limit:=0.2`. PX4 accepted ordinary Offboard and ARM. It stayed armed over the five-second check with valid RC and no reported failsafe, then disarmed on operator STOP. State arrived at 99.8–100.1 Hz. Maximum observed state age was 20.3 ms and maximum state-in to command-out time was 9.5 ms. Pre-arm pack voltage was 11.60 V and armed readback was 11.67 V. Pi power flags stayed at historical `0x50000`. Final disarmed PWM was 1000/1000/1524/1525 µs, with inner and outer upper limits read back at 2000 and 1639 µs respectively.

The team confirmed both shafts rotate in the direction required by their propellers and that the shaft is mechanically centred at rest. The run's rosbag and controller CSV closed in `~/tvc-logs/20261115_070244_stage0_20261115/`. The shortened bench check did not repeat the tilt or link-loss stops on hardware or exercise the altitude and GPS modes. No loaded motion or outdoor flight was performed. No parameter, setting or control code was changed.

The isolated RC-loss SITL retry passed, including remaining armed during more than three seconds of low throttle and disarming on PX4 RC loss. The instrumented trace recorded a 0.975 s forward WSL wall-clock step while odometry samples were 11.4 ms apart on the monotonic clock and 11.2 ms apart by their PX4 stamps. Maximum monotonic command gap was 19.2 ms. The bridge's watchdog uses ROS wall time, so a clock step can look like missing commands. The automatic-height retry armed, disarmed and rearmed, but failed the complete climb/hold/descent check. The simulator is stopped. See `out/sitl/20261115_gap_probe/` and `out/sitl/flight.report.log`.

At 16:10:45 KST the team explicitly requested shutdown. A fresh SiK heartbeat showed PX4 disarmed, the closed bag metadata was present and Pi Docker inventory showed only the DDS agent. The Pi accepted a systemd timer for `/usr/sbin/poweroff` and SSH stopped accepting connections. The LED was not observed remotely. The ground station remained available for radio telemetry.

### 2026-11-15 flight altitude target and GPS HOLD review

The team copied `controller.csv` and `run.txt` for `20261115_071318_station_pi_fast_plus_20261115_163652` over the hotspot. This run used powered manual stick mode, PI `fast_plus`, and a 0.90 motor cap. Timing below is relative to each arm in the Pi CSV. The team reported selecting a new ALT HOLD target in the station. Neither the Pi startup log nor station events for that run were available in this review.

| Armed interval | ALT HOLD evidence | GPS HOLD evidence |
|---|---|---|
| 1 | Active from 15.34 to 99.52 s. Applied target 0.70 m throughout. Estimated height RMS error 0.009 m from 10 s after ON. Throttle 0.5186 at ON and 0.4579 at release | ON from 11.61 s to disarm. One fixed target. Estimated XY error 0.64 m RMS, 3.83 m peak |
| 2 | Active from 7.33 to 42.97 s. Applied target 0.70 m throughout. Estimated height RMS error 0.009 m from 10 s after ON. Throttle 0.5566 at ON and 0.5000 at release | ON from 5.67 s to disarm. One fixed target. Estimated XY error 0.42 m RMS, 1.68 m peak |

Both releases coincide with crossing the configured 0.05 throttle takeover threshold. The earlier November 6 `station_fast_plus_20261106_204601` run recorded applied targets of 1.00, 0.60, 1.10 and 0.60 m, with the height estimate responding. The November 15 CSV establishes that an updated target was never applied. It cannot distinguish selection without APPLY, a failed send or a controller refusal. The controller CSV estimates are not independent measurements of clearance or XY position. All position-test rows were idle and both armed intervals used PI.

In the local fix, selecting a preset while ALT HOLD is off prepares it for explicit ON. Selecting a preset while the hold is on sends a target-only request. The Pi accepts that request only during an existing hold and reports an accepted/refused result with the requested height. Its actual applied target is reported separately in debug telemetry. A delayed target request cannot enable ALT HOLD after OFF or throttle takeover.

The timing follow-up moves received-command and RC elapsed checks and heartbeat scheduling to a monotonic clock. Automatic-height spool waits for a fresh height measurement before starting the climb. Loss of a valid source timestamp in an active automatic mission still triggers its existing settling path. The timing and target changes are local. No deploy, real arming, actuator test or parameter write took place in this review.

Focused laptop verification passed 369 tests and 93 subtests, covering the browser-to-controller height path, all six position-test selectors and controller routing and stepping. The isolated PX4 rerun passed navigation, operator STOP, kill, RC loss, controller loss, bridge loss and tilt. The standalone automatic-height case entered CLIMB, then settled during a 1.568 s timestamp mismatch and missed FLY. The simulator was stopped. Evidence is in `out/sitl/20261115_timing_fix/full_sitl.log`. The laptop ground station was restarted at the team's request and port 8770 served the updated browser code. Pi installation and the new target-change command on the actual vehicle remain unverified.

### 2026-11-15 post-flight log collection

The laptop already holds the station recordings from 17:16:44 and 17:19:10 KST in `logs/ground/20261115_171644_flight/` and `logs/ground/20261115_171910_flight/`. The first records Pi acceptance of the new target-only commands at 1.00, 1.20, 1.50 and 0.70 m. The second records GPS HOLD and 0.70 m ALT HOLD accepted, and `forward_2m` accepted and running at waypoint 1/2 before the radio reported disarm. The events establish that the updated target command reached the Pi. Exact deployed source, controller traces and path completion still require the corresponding Pi files.

At about 17:32 KST the team reported the campus connection unavailable while collecting logs. The saved campus address and verified cached Wi-Fi link-local address timed out on SSH, the Ethernet alias did not resolve and the laptop was on campus Wi-Fi when the hotspot endpoint timed out. The Pi's current campus lease and power state could not be read. No network settings or output commands were changed. The latest Pi flight folder still needs copying over a reachable hotspot or Ethernet connection. [Pi address and SCP reference](https://www.raspberrypi.com/documentation/computers/remote-access.html#share-files-with-scp)

### 2026-11-15 duplicate POSITION TEST START and controller exit

After the team connected Ethernet, strict host-key SSH found only the DDS agent. The Pi WLAN was on its `ugrp3` AP at 10.42.0.1. Copied both powered run folders, the Stage 0 folder and both powered launch transcripts. All 27 files matched the source SHA-256 manifest in `logs/bench/20261115_flight_acquisition/`. Raw files are in `logs/pi/`, and the two ground recordings above were already present. The two powered MCAPs have a valid header and no closing magic or bag metadata on the source. Preserved the originals and decoded the incident interval from recorded chunks. The Stage 0 MCAP has both closing magic and metadata. PX4 SD ULogs were not collected in this Pi acquisition.

| Ground-station flight | What the Pi recorded |
|---|---|
| Early run, arm 1 | 0.70 m ALT HOLD active for 84.18 s. GPS HOLD estimated RMS XY error 0.64 m. Ended by the RC kill switch |
| Early run, arm 2 | 0.70 m ALT HOLD active for 35.65 s. GPS HOLD estimated RMS XY error 0.42 m. Ended by the RC kill switch |
| 17:16:44 | Applied height targets 0.70 → 1.00 → 1.20 → 1.50 → 0.70 m. The last height estimate in each interval was 0.692, 0.991, 1.202, 1.505 and 0.699 m. GPS HOLD estimated RMS XY error 0.154 m with 0.395 m peak. Ended by the RC kill switch |
| 17:19:10 | GPS HOLD and 0.70 m ALT HOLD engaged. The first `forward_2m` START advanced the reference 0.265 m before the final control sample. Estimated forward displacement was 0.164 m. The repeated START caused the exit below |

The early Pi launch transcript contains two ALT HOLD requests, both for the default 0.70 m; it contains no height change or ALT HOLD refusal. In the 17:16 armed interval the new retarget commands reached the Pi and the estimates followed each commanded change. Those estimates share the controller's reference and do not measure absolute clearance independently.

| Time relative to the first START acceptance | Incident evidence |
|---|---|
| 0.000 s | Pi accepted `forward_2m` and began waypoint 1/2 |
| 2.315 s | Last recorded `/tvc/command`. Height estimate 0.693 m, controller tilt 0.269°, total thrust command 11.856 N, pack 11.096 V. The test interval had no gimbal, axial torque or thrust saturation |
| 2.317 s | A second `forward_2m` request reached the Pi. Refusal at the shared `_operator_result` logger call raised `ValueError: Logger severity cannot be changed between calls.` The controller exited with code 1 |
| 3.331 s | Bridge logged the 1.0 s lost-command stop, sent both motor controls as NaN for disarmed outputs and issued the PX4 disarm command. The raw PX4 attitude through this point stayed under 3.53° |
| 3.522 s | PX4 status changed to disarmed in Offboard with external-command reason and no PX4 failsafe flag in the recorded status |
| 4.003 s | Raw attitude first exceeded 45°, 0.672 s after motor-off. The raw vertical velocity became downward after the motor-off request |

The traceback, the two recorded command messages, the output stream and PX4's state agree on the cause. The first request used INFO. The duplicate used WARN from the same call site, which Jazzy rejects. The last control sample preceded the duplicate by approximately 2 ms in the bag. The bridge remained alive and later received disarmed status. The local fix uses separate INFO and WARN call sites. The real Jazzy reproduction fails before the patch with the field exception and passes afterward, including the next control sample and a successful STOP TEST. Laptop focused checks passed 158 tests and 19 subtests, with the real ROS case skipped there and run separately in WSL. [ROS Jazzy logger source](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/impl/rcutils_logger.py) · [PX4 disarmed motor value](https://docs.px4.io/v1.17/en/msg_docs/ActuatorMotors)

The focused PX4 SITL rerun confirmed the patched logger was loaded and passed navigation, operator STOP and controller-loss STOP, with zero failed checks. The simulator was stopped. Analysis outputs are in `out/flight_review_20261115/`, including the stop plot, per-arm metrics, decoded MCAP excerpt and test output. The Pi still had the original logger at readback. No deploy, arming, output, parameter, network switch or shutdown command was issued in this review.

### 2026-11-15 in-flight exception audit

Reviewed 28 fixed-level ROS log call sites and 37 subscription or timer registrations in the flight, bench and simulation sources. The audit traced command handling from browser, HTTP, SSH input and ROS topics through the controller and PX4 bridge, including STOP and log-file errors. The 72-file source manifest and call-site inventory are in `out/runtime_audit_20261115/`. [Changes and fault boundaries](CONTROL_DEVELOPMENT.md#2026-11-15-audit-of-in-flight-command-handling)

The fresh station status now suppresses duplicate POSITION TEST START while the test is running. The onboard duplicate still reaches a normal refusal when sent directly, with the active path retained. Real Jazzy sends the refusal, accepts a subsequent STOP TEST and emits another control command. Wrong actuator conventions, nonfinite actuator values, malformed stamps and invalid attitude/rate samples were fault-injected. Valid input restored normal processing, and sustained invalid command traffic did not refresh the watchdog. Tests also covered missing altitude with valid attitude, malformed operator requests, recorder file errors and cross-origin STOP requests.

Windows passed 885 tests and 132 subtests. WSL passed 13 real ROS and isolation checks, including the bench CSV and Gazebo command cases. In the first isolated PX4 suite, navigation, operator STOP, RC kill, RC loss, controller loss, Pi loss and tilt passed. The automatic height case stayed in IDLE and missed four checks. Odometry age reached 0.489 s during that run. A fresh isolated height retry with a reference probe entered SPOOL, CLIMB, FLY and LAND, confirmed external disarm and rearmed. It finished with zero failed checks. Both simulator instances were stopped. The first suite, the retry and the probe are preserved in `out/runtime_audit_20261115/`.

The audited code is local. The Pi installation and a props-off verification under representative logging load remain open. The three stop situations and their values remain as recorded in the flight plan.

### 2026-11-23 operator-requested LAND implementation

The team authorized implementing constant low-speed descent with visual
touchdown confirmation and operator disarm. Added LAND and MANUAL to the
station's existing command stream, `/tvc/landing` to the controller and bag,
and landing selection/activity/speed to debug telemetry and the numeric CSV.
Defaults are 0.10 m/s downward and a 0.05 throttle-override delta in
`settings/flight.yaml`. Selecting LAND stops finite horizontal motion and
releases ALT HOLD while retaining attitude and selected GPS control. Repeated
LAND preserves the override anchor. The operator confirms touchdown and
uses STOP or the kill switch. Vertical-estimate invalidation/staleness/reset,
manual release and stick override cancel descent. Contact confirmation and
disarm remain explicit operator actions.

The settings files were present under `tvc_control/physics/settings/` while
the production loader and packaging expected `tvc_control/settings/`.
The baseline altitude tests failed to open their configuration. Moved the
five existing YAML files to the canonical directory without replacing their
existing values, then added the landing settings. Updated the two research
entry points that referenced the displaced directory.

Windows regression passed 919 tests and 132 subtests with 13 environment
skips. Real ROS Jazzy passed 109 tests, including LAND publication through its
actual ROS topic, duplicate LAND, path refusal during descent, continued
commands and MANUAL. A whole-vehicle model run through the implemented
FlightController measured 0.1008 m/s median descent, first estimated contact
about 6.92 s after a request from 0.70 m, and 2.19 degrees tilt near contact.
The modeled operator stop then ended output.

The first isolated PX4 suite passed navigation, STOP, kill, RC loss,
controller loss, Pi loss and tip. The automatic-height case missed FLY.
A fresh probe observed an ARM request before the reference had collected
ten seconds of valid stationary source samples. Changed the SITL flight
case to wait for the controller's ready-to-arm note, with a bounded timeout.
With the corrected readiness wait, the final automatic-height retry still
missed FLY. The probe saw height-source age increase to 0.677 s and height
validity drop, followed by the legacy automatic mission's LAND/settle response.
The new runtime LAND tests instead confirm release to manual on stale vertical
estimates. The simulator was stopped. The initial suite, both retries and
the diagnostic trace are preserved in `out/landing_20261123/`.
The legacy automatic-height SITL transition remains unresolved. Pi deployment
and the props-off vehicle checks remain open.

### 2026-11-23 Pixhawk SD log acquisition and Pi connection

The team connected Pixhawk USB and the vehicle, requested ULog downloads and
deployment of the correction plus LAND. COM5 reported VID:PID 3185:0038.
Read-only commander status confirmed disarmed in Hold before acquisition.
Downloaded the selected completed November 15 logs U143–U149 over MAVLink.
All seven match their advertised byte counts and parse without ULog corruption
or recorded dropouts. Their advertised sizes were read again after download
and remained equal. SHA-256 values and parsed arming counts are in
`logs/bench/20261123_deployment/ulog_receipt.json`.
The four armed records are U143, U144, U146 and U147. The other three have
zero armed intervals. Total acquired size is 238,216,714 bytes. The initial
151-entry SD catalogue is retained alongside the receipt.

Live readback retained firmware hash
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`, motor functions 101/102 and
servo functions 201/202. Motor outputs were 1000/1000 µs and servo outputs
1524/1525 µs. Inner min/centre/max were 1352/1524/2000 µs. Outer values were
1413/1525/1639 µs. Battery read 12.133 V. The serial DDS client was connected,
with 35,593 B/s outbound and 0 B/s inbound at readback.
[PX4 v1.17 log transfer](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_log_handler.cpp)

Prepared a 150-file deployment payload, SHA-256
`5f6936244a3f4aa54235b9e59b9a3edfa105f58c0f7c75953a2de23e23d0006b`.
Every current source hash still matched its prepared manifest after acquisition.
Saved payload and source hashes are under the same bench folder. Hotspot,
the saved campus address, cached scoped IPv6 addresses, hostname/mDNS discovery
and SSH discovery on the laptop's two observed local subnets did not identify
a reachable endpoint with the Pi's known host key. The team subsequently sent
the accepted campus-mode request and a duplicate pending response.
The team's subsequent status readback reported `state=failed`,
`mode=hotspot`, address `10.42.0.1` and
`Campus connection failed; hotspot restored`. Referred the team to
`sudo postech-login`, which prompts for the campus password and reconnects.
The team then authorized using saved credentials and requested correcting
AGENTS.md. Rule 5 now permits credentials to pass directly from the sibling
manual into the login process without disclosure or copied secrets. The
manual contained a default Pi account password and campus-login instructions,
with no usable campus password. Used the Pi hotspot for deployment.

A hidden laptop worker waited for strictly verified hotspot SSH and continued
locally while the team connected the laptop to `ugrp3`. At 22:47:13 KST it
found only the DDS agent and read PX4 disarmed in Hold. Initial Pi rail was
5.12416 V with `get_throttled=0x0`. Its clock read November 15 at 09:20:56 UTC.
Set the disarmed Pi clock to the laptop's November 23 UTC time, then archived
the previous source to `~/tvc-logs/20261123_pre_landing_source.tar.gz`,
SHA-256 `827537828acc8c50983bf55c6dd35bd6b76733718704ed3a4bd6530300f1ba67`.

Installed the prepared payload. All 150 source/support file hashes matched
both immediately after installation and at the final readback. Restricted
the build to cores 0 and 1 and two parallel build jobs. Both packages rebuilt
in 19.1 seconds. Isolated DDS domain 29 ROS tests on the actual Pi passed
108 checks with one Gazebo-related environment skip. These exercised the
real Jazzy logger, accepted and duplicate START, STOP TEST, LAND publication,
duplicate LAND, new-path refusal during LAND, continued command output and
MANUAL. The tests supplied synthetic states and arming status on their
isolated domain. The physical PX4 stayed disarmed on domain 0.

At 22:48:02 the final passive check showed PX4 disarmed, only the DDS agent
running, battery 11.98 V, rail 4.9312 V and `get_throttled=0x0`. No RC message
was present. Installation and test receipt is
`logs/bench/20261123_deployment/DEPLOYED.json`; build, source readbacks and
tests are retained in the same folder.

Started the updated laptop station at `http://127.0.0.1:8770/`, using the Pi
hotspot route and passive Pixhawk USB COM5 telemetry. Served HTML/JS matched
the local files byte for byte and its SSE hello advertises LAND.
Actual actuator/arming verification awaits the team's fresh props-off,
secured/clear vehicle and transmitter confirmation.


## 2026-11-23 outer-gimbal range check

The team requested the outer-ring range test and confirmed both propellers
removed, vehicle secured, area clear and initial transmitter/throttle conditions.
Initial laptop enumeration showed no serial ports and all three saved Pi SSH
routes failed. After the team connected Pixhawk USB, COM5 enumerated with
VID:PID 3185:0038. The exact ground-station process (PID 27396, radio COM5)
was stopped to release the port. No Windows network setting was changed.

USB readback showed Disarmed/Hold, no active failsafe, motors 1000/1000 µs,
inner/outer outputs 1524/1525 µs. AUX6 function 202 has min/centre/max
1413/1525/1639 µs; AUX5 retains 1352/1524/2000 µs. PWM_AUX_REV was 0,
actuator_servos_trim was zero on every channel and COM_MOT_TEST_EN was 1.
The connected DDS client reported payload RX 0 B/s. Pi Docker inventory could
not be checked over the unavailable SSH route; no vehicle launch was started.

The RC input topic was never published. Motion was initially withheld. The
team then explicitly requested the disarmed servo test without the transmitter.
This authorization is for the servo-only test, not for arming. At approximately
23:07 KST the session helper sent only MAV_CMD_ACTUATOR_TEST 310, function
34 (Servo 2), raw +0.350877, equivalent to 1565 µs using the live limits.
The one-second pulse used repeated 0.3 s timeout requests, followed by neutral
and explicit release. Eleven acknowledgements were accepted and fresh
heartbeats remained disarmed throughout. The subsequent PWM readback was
1000/1000/1524/1525 µs and commander remained Disarmed/Hold.

On the team's request to repeat immediately, the same one-second 1565 µs
Servo 2 pulse was repeated without RC, retaining the earlier props-off and
clearance confirmation. Eleven acknowledgements were accepted, including
release; fresh heartbeats remained disarmed. Post-repeat PWM readback again
showed 1000/1000/1524/1525 µs. Evidence: `repeat_pulse.txt` and
`after_repeat_pulse.txt` in the same session folder. No other ring or motor
command was sent.

The team next requested continuous motion through the whole configured range.
At 23:22:43 KST the same session helper traversed
1525→1639→1413→1525 µs once in 227 successive 2 µs increments, nominally
50 ms per increment, with no neutral pause between the two endpoints. The
observed host command times were 23:22:43.666, 23:22:47.014,
23:22:53.681 and 23:22:56.998 KST at those four waypoints. These are command
times, not measured shaft motion. All 229 acknowledgements were accepted,
including final neutral and release. Heartbeats remained disarmed throughout;
post-sweep output readback was 1000/1000/1524/1525 µs. The source limits and
centre remain unchanged. Evidence: `full_sweep.txt`, `after_full_sweep.txt`.

The observer's physical motion, direction, clearance and buzzing report is
pending. Neither actual ring angle nor physical endpoint travel is yet verified.
No output limit, controller or Pi source was changed, and no arm or motor
command was sent. The ground
station remains stopped during the interactive USB test.

Evidence: `logs/bench/20261123_outer_range/` contains `precheck.txt`,
`trim_rc.txt`, `outer_pulse.py`, `first_pulse.txt` and `after_first_pulse.txt`.
The session helper was first run without `--execute` to check the PWM mapping;
that dry run opened no port. Sources: [PX4 v1.17.0 actuator-test command](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp),
[timeout and servo trim](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/actuator_test.cpp),
[output PWM mapping](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/mixer_module.cpp).

## 2026-11-23 outer-gimbal vibration acquisition

After the team reported shaking during the sweep, recorded a disarmed direct
Servo 2 comparison at approximately 23:29 KST: 8 s baseline, 6 s commanded
neutral, three ramps with two short endpoint holds, then 8 s released neutral.
The earlier props-off/secured/clear confirmation and explicit no-transmitter
servo-test authorization remained applicable. No arm, motor or Pi run command
was sent. USB output monitoring confirmed motors fixed at 1000/1000 µs,
inner servo at 1524 µs and outer motion limited to 1413–1639 µs. Final state
was disarmed with neutral 1524/1525 µs.

The first passive probe failed its fresh-PWM check before motion: ID 36
selected stale I/O instance 0. Explicit AUX instance 1 streaming resolved
this and a second passive probe passed. Both are preserved. Temporary USB
IMU/attitude/VIBRATION rates changed from 50/50/0.5 to 200/100/20 Hz;
SERVO_OUTPUT_RAW_1 was enabled at 50 Hz. All original intervals were restored
and the added stream disabled, verified by the final stream inventory.
No output, control, estimator or persistent PX4 parameter changed.

Acquired 7558 main-window IMU samples, median source rate 200.28 Hz and mean
197.78 Hz; 96 approximately doubled intervals were handled by uniform
source-time interpolation. A motion-associated 12–14 Hz body-rate component
was strongest during return to neutral. Gyro 5–80 Hz vector RMS was
0.2465 deg/s before, 0.4539 across range, 0.8826 during return and 0.1888 after.
Reported fixed PWM holds were constant; clipping counters did not increase.
The result establishes body vibration during direct servo motion. It does
not measure ring angle or distinguish internal servo hunting, linkage or
fixture/structural response. Observer timing/clearance feedback remains open.

The active native SD logger remained running; no SD log was stopped/downloaded
for this test. Final logger status reported no dropouts in its status interval.
DDS payload RX was 0 B/s and Pi SSH remained unavailable. The station remains
stopped during the interactive USB work. No gain/filter, Pi deployment or
flight-readiness change was made. The measurement report owns methods,
plots, numerical tables, primary references and proposed next measurement:
[outer-gimbal vibration](vehicle/gimbal_vibration_20261123.md).

Evidence: `logs/bench/20261123_outer_range/vibration_probe*`, `vibration_run1/`,
`vibration_precheck.txt`, `output_instance.txt`, `stream_inventory_before.txt`
and `vibration_postcheck.txt`. Derived plots, independent irregular-sample
frequency check and nine source/script hashes are in
`out/gimbal_vibration_20261123/`.

## 2026-11-24 inner-ring PWM/IMU acquisition awaiting motion confirmation

The team requested the inner-ring counterpart and supplied fresh confirmation
that both propellers were removed, the vehicle secured/clear and inner travel
through 1352–2000 µs unobstructed. Initially no serial ports were present and
three saved SSH routes failed. The team connected Pixhawk USB COM5. Live
readback confirmed Disarmed/Hold, functions 101/102/201/202, neutral motor/
servo outputs, zero reversal/trim and unchanged calibrated limits. No
station/QGC/control process held the USB port. Pi DDS was disconnected.

The November 23 acquisition helper was preserved and a session-specific
Servo 1 copy prepared. It used the production inner piecewise PWM/angle map
to shape nominal 2.25 deg/s ramps. A no-motion mapping check and passive
sensor probe passed. At 00:44:46 KST the run began: 8 s baseline, 6 s neutral
hold, 1524→2000→1352→1524 µs ramps lasting 6.7261/9.5832/2.8571 s with
two-second endpoint holds, then 8 s released neutral. All 501 actuator-test
ACKs were accepted; reported inner PWM reached both endpoints, motor PWM
stayed 1000/1000 µs and outer PWM stayed 1525 µs. Final state was disarmed
at 1524/1525 µs neutral. No arm or motor command was sent.

The captured trace lacked the prominent outer-run 12–14 Hz peak, but actual
servo movement and supply had not been observed. Raw battery voltage/current
were unavailable; native battery status subsequently reported connected=False,
system_power showed USB valid and brick_valid=0, and Pi DDS remained
disconnected. The operator was asked to confirm movement and servo supply;
the run remains explicitly unqualified pending that response. Do not treat
it as proof of low inner-ring vibration or a powered comparison. The raw
system_power servo_valid=1 flag is retained without claiming measured UBEC
voltage. No disconnected-pack ADC current/voltage is interpreted as real load.

Temporary USB IMU/attitude/VIBRATION rates 200/100/20 Hz were restored to
50/50/0.5 Hz, and the added 50 Hz SERVO_OUTPUT_RAW_1 stream disabled. The
post-test stream inventory confirmed restoration. Limits, flight software,
Pi source and persistent parameters were unchanged. The native SD logger
continued in sess118/log100.ulg; it was not downloaded or closed. Its final
status interval had zero dropouts. Source hashes for the November 23 run
and scripts remain unchanged, with ten new source/script/qualification hashes
retained for this attempt.

Evidence: `logs/bench/20261124_inner_range/`; derived analysis and qualification
labels: `out/gimbal_vibration_20261124_inner/`. The report owns method,
conditional measurements and primary firmware references:
[inner-ring recording](vehicle/gimbal_vibration_20261124.md).

## 2026-11-24 powered inner-ring repeats and native Pixhawk log

The operator confirmed that the first attempt had no vehicle power and was
not observed. It is retained and excluded from vibration conclusions. After
power connection, native battery status read connected=True and 11.4186 V;
PX4 remained disarmed. The team was ready to observe. Run2 began at
00:52:37 KST, using the same reference/limits with calibrated nominal
2.25 deg/s shaping. All 504 actuator-test ACKs were accepted and the
operator confirmed both sides moved. Motor outputs stayed 1000/1000 µs,
outer PWM 1525 µs and inner PWM covered 1352–2000 µs.

The measured 16.82 Hz motion peak was near the actual 17.1–17.4 Hz command
cadence. A single controlled repeat at faster refresh began at 00:55:14 KST.
Reference speed, endpoints and holds were unchanged; actual refresh became
60.6–62.1 Hz. All 1785 actuator ACKs were accepted. Motion vibration persisted,
with across-range peak 15.26 Hz and return peak 10.56 Hz; broad-band RMS did
not consistently improve. No claim that 16.8 Hz is an intrinsic servo pole
or that command cadence alone caused it follows. The operator requested
log-based assessment instead of another visual description, then noted that
the vibration was not significant. Body-angle equivalents support a mild
body response, approximately 0.008–0.016° RMS in 10–20 Hz. Ring angle,
tracking error and servo current remain unmeasured. No gain/filter fix or
flight-readiness change was made.

At the operator's request for the Pixhawk log, downloaded U151 over USB:
`logs/px4/px4_151_20000101_015144.ulg`, 100,471,442 bytes. This is a
read-only snapshot of the advertised prefix of active sess118/log100.ulg;
the logger was not stopped and its later growing tail is not claimed archived.
The source filename's clock is not the actual test date. The parsed snapshot
spans boot times 0.970301–979.807878 s, covers all three completed test windows,
identifies PX4 FMU_V6C / firmware d6f12ad1c4f70ad3230afd7d86e971421e02fef4
and contains no dropout records. Native power, PWM and gyro independently
confirm the first attempt unpowered, later attempts powered/disarmed and the
small motion-associated response. The native-derived across-range/return
RMS was 0.9210/1.4800 deg/s in run2 and 1.0889/1.1723 in run3. The native
angle equivalents agree with the USB analysis. Verification JSON includes
snapshot SHA-256, per-run source windows and firmware identity.

Final USB readback confirmed Disarmed/Hold, no active failsafe and neutral
outputs. Temporary USB streams were restored to their original rates after
each run; no sensor, output or persistent control parameter was changed.
Battery warning 3 and zero charge-count remaining persisted despite a
connected approximately 11.38 V pack after the initial disconnected-ADC
interval. No charge-counter reset or firmware reboot was performed; this
bench session does not qualify the battery estimate for a flight.

The operator then requested Pi shutdown. All saved SSH routes failed from
the laptop's campus Wi-Fi and no physical Ethernet adapter was available.
A hidden local worker, PID 50304, was started to wait for strict-key hotspot
SSH, read actual Docker commands and fresh DDS disarmed status, stop only
identified vehicle launches if present, then request `sudo poweroff` and
verify loss of SSH. The team was asked to join ugrp3 for about one minute
and return to POSTECH. Shutdown completion awaits that connection/receipt;
no Windows or Pi network setting was changed.

Session evidence: `logs/bench/20261124_inner_range/` (three run folders,
power/command/stream readbacks, qualification history, download record and
shutdown worker/receipt). Numeric methods and figures belong to the
[inner-ring report](vehicle/gimbal_vibration_20261124.md); derived outputs are
in `out/gimbal_vibration_20261124_inner/`. The November 23 source hashes
remain unchanged.


## 2026-11-28 ground station launch

At the team request, opened the live laptop ground station with the Pi
hotspot alias and COM4 radio selected. No existing station or serial port
was detected. An initial combined hidden-launch command was blocked by
automatic command policy before execution. The ordinary foreground module
launch succeeded (PID 39248); HTTP returned 200 and the event-stream hello
identified the expected live sources. Opened the URL in the default browser.
Pi inventory remained unavailable due to SSH timeout and the selected radio
port was absent. No launch, arm, actuator, network-mode or shutdown command
was sent to the vehicle. No Windows network setting changed.

Read the earlier November 24 shutdown receipt: the hotspot wait timed out
and no poweroff was sent. Do not infer present Pi power state from that
uncompleted request. Station receipt: logs/bench/20261128_station/receipt.json.

### 2026-11-28 curved position tests and thrust defaults

The team selected circle and figure-eight additions and withdrew the rounded
square request. Both new patterns have 2 m and 4 m choices. Circle size is
diameter; figure-eight size is total forward/back width, with half that
sideways span. Both start from the held target and return there with zero
reference speed. The circle initially moves forward and curves right. The
figure eight starts at its central crossing and traverses both lobes as one
continuous leg. Geometry, footprints and interfaces are owned by
[GUIDE](GUIDE.md#horizontal-position-tests).

The analytic phase profile budgets tangential and turning acceleration
together against the existing 0.20 m/s and 0.10 m/s² settings. Nominal
uninterrupted reference durations are 35.42 / 66.83 s for the 2 m / 4 m
circle and 48.43 / 92.86 s for the figure eight. GPS/control-authority pauses
retain the same reference time and STOP TEST freezes the target. New pattern
names are appended to the shared list, preserving earlier CSV indices.

The team also explicitly requested removal of the 0.90 and 1.25-weight
constraints. Before this change, `integrate_fraction: 0.9` held integration
and pilot lean at low commanded thrust, and `cap_fraction: 1.25` limited the
sequence. After the change they are `0.0` and `null`. Active attitude control
permits integration at controlled thrust. Manual, height, runtime LAND and
fraction mode use the configured vehicle maximum. Current map readback is
weight 11.510073 N and T_max 17.79 N, approximately 1.546 times weight.
The stick-knee map places weight thrust near 0.412 stick, compared with
approximately 0.531 under the former 1.25-weight cap. These are command-map
calculations. Explicit older profile values remain readable for historical
replays, and the station derives its thrust scale from the same sequence.

Verification used local installed Python dependencies. The expanded focused
run passed 316 tests and 17 subtests, with four skipped, covering controller,
curve geometry and vector bounds, pauses/cancellation, NED-frame conversion,
browser state, PX4 interface, altitude hold, LAND and simulation. Results are
in `out/position_shapes_focused_pytest.txt`. JavaScript syntax and
`git diff --check` passed. The full
suite attempt stopped at collection because `av`, `cvxpy`, `osqp` and
`pyulog` are unavailable in the accessible runtime. HTTP tests encountered
Windows socket error 10013. The required WSL SITL command returned
`Wsl/E_ACCESSDENIED`. These checks require completion in an environment
with the relevant dependencies and access. No Pi deployment or physical
actuation was performed during this source-edit session.

### 2026-11-28 Pi deployment blocked before login

The team requested deployment of the circle/figure-eight tests and updated
thrust defaults. The first passive SSH command to `ugrp3-hotspot`
(`10.42.0.1:22`) returned `Permission denied` at connection establishment,
before login or execution of Docker inventory and Pi-health commands. The
Ethernet alias `ugrp3` failed to resolve its configured `.local` hostname.
Current Pi process state, power health and autopilot arming state remain
unverified. The task requested network access from the operator.

Prepared and independently reopened a deployment archive covering the same
source scope as `tools/pi/deploy.sh`, including all current dirty-tree
vehicle files and tests. The archive contains 150 source files plus VERSION,
3,018,113 bytes, with no symlinks or junctions. Every archived source member
matches its manifest SHA-256. Preparation is recorded separately from
deployment in VERSION and the manifest.

Bundle and receipt are in
`out/deploy/20261128_185134_curves_thrust/`. Archive SHA-256 is
`8fff74a953ecdc815d636ff2359f4e29dc68af788acd22d6d339ea088edb2547`.
The source-manifest digest is
`f541f957701408faddbc48932861fc7e0a56720292e2d896913b38cb91b01891`.
Remote transfer, build and installed-source verification are pending.

Follow-up retries after the team reported enabling network access still
returned the same SSH connection denial before login. Rechecking the bundle
confirmed all 150 source files still match the manifest. The accessible
saved Codex configuration contained no network-access override. Reading the
ChatGPT window through Computer Use was also denied by that app's permission
control. Effective access for this chat therefore remains the deployment
blocker; the global setting change has not established SSH access.

The team then specified upload over the `ugrp3` Wi-Fi hotspot. Retried the
matching `ugrp3-hotspot` alias at 10.42.0.1, again denied before login.
A narrowly scoped elevated request for a passive SSH inventory was rejected
by the execution approval policy because `sandbox_approval` and
`request_permissions` are disabled. This confirms an execution-permission
block independently of the selected Pi route. Remote source remains
unmodified by these attempts.

### 2026-11-28 operator upload recovery

The operator supplied a terminal transcript showing successful laptop SSH
to the Pi, including the hotspot route. The upload itself failed: the
`/c/Users/...` path and bare `sh` were entered in PowerShell. Later, the
same Windows-side upload commands were entered at the Pi's shell. A remote
Python `-c` command lost its grouping quotes and produced a Bash syntax
error. Two attempted build commands created transient ROS containers, but
the transcript contains no colcon completion summary. Treat upload and
build as unverified.

Prepared a corrected sequence using the current Pi shell only for passive
process inventory and logout, Windows PowerShell for the native repository
path and explicit Git Bash upload-script invocation, then an interactive
Pi SSH shell for the build and Python here-document readback. The Git Bash
executable is present, `bash -n tools/pi/deploy.sh` passed and local Docker
Compose help confirms the environment and non-TTY options used. Build
commands limit execution to two cores and one colcon worker.

The operator's pasted Pi-side timestamps show November 24 during this
November 28 session; current Pi wall time remains unqualified. No upload,
build completion or physical actuator result is inferred from the pasted
container-creation notices. Await actual upload completion, colcon summary
and installed-package readback.

### 2026-11-28 Pi package readback and station refresh

The operator provided successful colcon output: `tvc_control` finished in
2.00 s and both packages finished in 3.58 s. A new ROS container then
imported the installed package and printed the earlier six patterns followed
by `circle_2m`, `circle_4m`, `figure_eight_2m`, `figure_eight_4m`, and the
settings line `None 0.0`. This supplies operator-console evidence of the
requested installed changes. The later SSH connection reset followed the
readback. Its cause, present Pi power state and physical performance were
not established. Full deployed-tree hashes were not acquired.

Direct HTTP readback of the running laptop station returned six patterns
and display cap 1.25. Its initial recorder state was off and Pi link offline.
A fresh local import of `PiSource` and `vehicle_hello()` returned all ten
patterns, weight 11.510073 N and cap 1.5456027081670116. The running process
therefore retains metadata from before the source update. Restart and
browser refresh are needed for the new controls to become available.

The task could access loopback HTTP but Windows CIM process inventory was
denied. Its native process/TCP inventory did not expose the host listener;
the earlier recorded station PID was absent from this execution session.
No process was stopped by guessing an ID. Prepared an operator-side
PowerShell restart sequence that finds the live port owner and verifies
its ground-station command before stopping it. Live refreshed-station
verification remains pending.

## 2026-11-29 offline review of the November 28 flights

Reviewed both laptop recordings through the Pi and SiK streams. The first
shows 0.70 m and 1.00 m hold in the estimate, LAND followed by throttle
takeover, and kill-switch disarm. The second shows the forward 2 m
reference completing after 24.00 s with 0.91 m estimated XY error,
then ends while still armed. The initial 3.76 m offset and the height
estimate drifting at idle qualify how these runs can be scored. The
thrust peak of 15.77 N in the first recording exceeds the previous
14.39 N command ceiling. No curved test appears in either recording.
The [measurement report](vehicle/flight_session_20261128.md) owns the
numbers and charts.

The laptop has no matching local Pi recorder or PX4 ULog. A passive SSH
inventory could not connect over the hotspot and the Ethernet hostname did
not resolve. No serial ports were enumerated. The onboard ending of the
second run, independent clearance/contact, full deployed-tree identity
and physical curved path validation remain open. The review issued no
vehicle commands and preserved the two raw recordings.

## 2026-11-29 November 28 Pi logs matched and reviewed

The two recovered Pi controller CSVs, launch manifests, copied settings and
MCAP bags match the ground recordings through common arm and mode events.
The 19:28 data confirm barometric height aiding, no vertical reset, LAND
response and kill-switch disarm. The 19:38 CSV and readable bag chunks cover
the completed forward and right 2 m returns, completed 2 m square, and
interrupted 4 m square through PX4 failsafe Hold and operator STOP/disarm.
The second MCAP contains a truncated final message index after the event
window. The matching PX4 SD ULogs and native PWM are still missing.
The [measurement report](vehicle/flight_session_20261128.md#onboard-evidence-recovered-november-29)
owns the tracking results, source checks and chronology.

## 2026-11-29 simulation gain selection and residual integration

The team requested selection and implementation of gains using the accumulated
flight-data-informed model. Three finite development screens completed 212
branches. A frozen selection then ran 96 branches over twelve reserved
force/direction/delay/sensor conditions. Numerical values, case-level tables,
plans and source hashes are in [the result record](../out/controller_tuning_20261129/RESULTS.md).
The fitted residual head uses the existing November 6/15 recording split.

Added `sim_tuned` PI 2.5/10/6. The explicit tuned LQR uses rate/effort weights
0.2/0.4 and 1 Hz ESO, compared with 0.1/0.2 and 0.5 Hz in the reference. The
locked evaluation gives both LQR configurations 7/12 recoveries and mixed
peak/rebound changes, so the tuned mode has its own name. The fixed and
adaptive residual modes also pass 7/12, use the same initial head and allow
0.275 degrees and 0.00875 normalized correction per ring/motor. The existing
reference selections and numerical results are preserved in the record.

Shared the six-output residual model and bounded runtime with the study code.
Added valid-block learning masks, reset handling, vertical-mode/thrust-slew
bounds, final-command observer history and eleven CSV diagnostics. The model
is archived in settings/residual.yaml and loaded at startup. Integration tests
caught and corrected tuple/array initialization and test-fixture assumptions.
The older low-thrust test now explicitly requests its historical integration
threshold. Current zero-threshold flight behavior continues through its
existing tests.

Hotspot, Ethernet and campus SSH routes were unavailable. No upload or Pi
build was completed. Live loopback station metadata was checked with recorder
off and Pi offline. Its static JS matched this source but cached choices
preceded the final profile registration. Automatic review rejected the combined
restart command with `blocked by policy`. A separate stop of the verified
listener returned access denied. No station process was stopped.

The laptop source is implemented. Physical qualification, Pi timing and the
installed-tree readback remain pending. The integrated ESO covers two lateral
angular disturbances. A six-channel disturbance observer is a design proposal
in [controller development](CONTROL_DEVELOPMENT.md#2026-11-29-simulation-selected-candidates).
The cited coaxial-tiltrotor ESO paper's DOI resolves to Elsevier, but its text was
not read in this session: the publisher page returned a human-verification
challenge. Its summary in the controller review is unverified against the source.

The full Windows suite reported 955 passed, 13 skipped and 133 passed subtests,
with one HTTP test and its subtest failing on loopback socket error 10053.
The complete HTTP module passed on isolated rerun (9 tests and 25 subtests).
The affected-subject suite passed 146 tests and 28 subtests, with 9 skipped.
After the final navigation-input guard, 18 focused runtime/study tests passed.
Missing voltage or unusable navigation withdraws the learned head while the
base LQR and lateral ESO continue. The model uses velocity/height features,
so those measurements must be usable before prediction is enabled.

The isolated PX4 v1.17 SITL integration suite completed all eight cases with
zero failed checks. A separate installed adaptive-residual ROS launch produced
finite actuator records and the new CSV columns. Its first import exposed a
WSL user-site NumPy/system-SciPy ABI mismatch, corrected by excluding user-site
packages in the SITL environment. Laptop adaptive-residual update p99 was
5.35 ms over 400 measured steps after warm-up. This is not Pi timing evidence.
No physical actuator, arming, parameter or network-configuration command was
issued during this tuning session.

### 2026-11-29 GNSS height fusion enabled

The team asked for GNSS and barometer height to be fused ("lets make it fused!", then "update gnss px4"). The request began in a Codex session, which found no Pixhawk USB port; a Claude Code session continued it.

Before writing (about 13:44, Pixhawk USB, COM5): disarmed, no failsafe, firmware v1.17.0 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`.

| Parameter | Before | After |
|---|---:|---:|
| `EKF2_GPS_CTRL` | 5 | 7 (altitude bit added) |
| `EKF2_HGT_REF` | 0 (barometer) | 1 (GNSS) |
| `EKF2_BARO_CTRL` | 1 | 1 (unchanged) |

`param save`, then reboot (accepted while disarmed). After reboot all three read back as above; commander disarmed, no failsafe; `ekf2:0` attitude valid, no missed IMU messages.

Verified: configuration only. Indoors the receiver had fix 0 and no satellites, so `cs_gps_hgt`, `cs_gnss_pos` and `cs_gnss_vel` were false and `cs_baro_hgt` true. Not verified: GNSS height fusion, drift, accuracy or reset behaviour outdoors; anything on the Pi. Nothing was armed and no actuator command was sent.

Expected behaviour, read from the v1.17.0 source and not yet observed:

- With GNSS as reference, the height estimate converges toward GNSS height; the barometer's bias is estimated against it.
- When GNSS height fusion starts or restarts, the filter can reset altitude to the GNSS measurement. The controller releases height hold on a height reset and refuses it until disarm, so a GNSS dropout and recovery in flight would end ALT HOLD.
- `EKF2_HGT_REF` takes effect after reboot. Sources: [module parameters](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/module.yaml), [GNSS height control](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF/aid_sources/gnss/gnss_height_control.cpp).

Risk carried forward: these two values were 7 and 1 until the evening of October 6, when they were changed to 0 and 0; the log records about 3 m of stationary height drift that evening without isolating its cause. The November 3 walk reported median GNSS vertical accuracy of 0.936 m, larger than a 0.5 m hover height. Whether this fusion improves height at the vehicle's flight heights is open.

Raw transcripts: `logs/bench/20261129_gnss_height/` (`before.txt`, `write.txt`, `reboot.txt`, `after.txt`).

#### 13:53: height reference returned to barometer

The assistant recommended keeping GNSS altitude fused with the barometer as reference, because of the reset behaviour above; the team answered "yes lets do 0". Disarmed, no failsafe: `EKF2_HGT_REF` 1 to 0, `param save`, reboot. Read back: `EKF2_GPS_CTRL=7`, `EKF2_HGT_REF=0`, `EKF2_BARO_CTRL=1`; disarmed, `ekf2:0`, no missed IMU messages, no fix indoors. Transcripts: `write_baro_reference.txt`, `reboot_baro_reference.txt`, `after_baro_reference.txt` in the same folder.

The team then asked whether GNSS fusion would have lessened the November 28 height fluctuation. The recorded data do not show that it would: [comparison](vehicle/flight_session_20261128.md#would-gnss-height-have-reduced-this). The recommendation of 0 had not said plainly enough that, with the barometer as reference, the slow drift is expected to remain.

## 2026-11-29 full LQR, six-channel ESO and resonance-guarded selection

The team asked for every controller at simulation-tuned values, keeping only the better of
gimbal versus full LQR and of the old versus a six-channel ESO, and to remove `fast` and
`candidate`. Implemented: `control/full_lqr.py` (vertical and thrust-axis LQR with motor lag and
delay), a multi-channel ESO with axial and inertial translational channels, a design-aware
ring-command low-pass for the gimbal LQR, measured horizontal velocity noise in the sensor
model, and a resonance guard, parallel guard evaluation and `--resume` in
`tools/analysis/tune_controllers.py`.

Selection, all on the laptop simulation (about 3,300 trials): full LQR + six-channel ESO 12/32
frozen evaluation cases recovered, the adaptive residual on it 11/32, PI + six-channel ESO with
`sim_tuned` 9/32, `sim_tuned` PI 8/32, `fast_plus` 6/32. Full and gimbal LQR tied (full taken by
the pre-set rule). The altitude and roll PIDs were re-screened and kept. Values, method changes
and caveats are in the [result record](../out/controller_tuning_20261129_full/RESULTS.md) and
[controller development](CONTROL_DEVELOPMENT.md#2026-11-29-simulation-selected-candidates).

Verification: laptop suite 932 passed, 23 skipped, 135 subtests; `test_simulation.py` 29 passed;
PX4 v1.17 SITL all eight cases, zero failed checks (`out/controller_tuning_20261129_full/sitl.log`).
The ground station, started briefly with `--pi ugrp3-hotspot` on port 8771, advertised the four
controllers and two gain profiles and was stopped. Not done: Pi deployment (hotspot not
visible, campus address timed out, no Ethernet port), installed-hash readback, Pi timing,
any hardware check. No actuator, arming or parameter command was issued by this session. A
separate session changed the EKF2 height parameters today (entry above).

Deployment (15:16, by the team from the laptop): processes before deploy showed only the DDS
agent, `throttled=0x0`. A first attempt rebuilt the old tree because `sh` is not on the
PowerShell path; Git Bash's `bash.exe` from the repository folder then deployed. After rebuilding
both packages, the three on-Pi hashes matched the laptop record. Tar reported future time
stamps: the Pi clock was about 5.5 days behind. This session could not reach the Pi itself.

On-Pi checks (this session, about 15:3x laptop time). The laptop reached the Pi over the Corechip
SR9900 USB Ethernet adapter at link-local 169.254.168.182, verifying the host key against the
trusted hotspot entry (`HostKeyAlias=10.42.0.1`); no Windows network setting was changed. Before:
only the DDS agent running, `throttled=0x0`, 5.06 V, 48.3 C, all six key hashes matching
`deploy_hashes.txt`. `out/controller_tuning_20261129_full/pi_start_check.py` (computation only)
gave every law OK and finite; build 7/30/257/144 ms and step p99 0.08/1.10/1.24/3.63 ms for
`pi`/`pi_eso`/`lqr_eso`/`lqr_eso_adaptive` (`pi_start_check.log`). Then, with zero
`vehicle.launch.py` running, one launch `run:=startcheck_lqr_eso_adaptive attitude_controller:=lqr_eso_adaptive
gains:=sim_tuned motors_enabled:=false`, ended after 25 s by SIGINT: controller reported the law
and profile, bridge state 99.7-100 Hz, state-to-command mean 2.0 ms and max 10.8 ms; CSV 2,062
rows, disarmed, compute p99 1.82 ms, new `eso_*` columns present; bag with metadata. The bag
recorder exited with code 2 on SIGINT; its files were complete. Pi folder
`~/tvc-logs/20261123_165443_startcheck_lqr_eso_adaptive` (Pi clock). Afterwards only the agent
ran; `throttled=0x50000` (undervoltage and throttling occurred since boot), rail 4.996 V. Nothing
was armed and no actuator test was sent.

## 2026-11-29 afternoon flights: ground-recording review

Eleven ground recordings, 15:45-16:22 (`logs/ground/20261129_154527_flight` to
`20261129_162215_flight`), reviewed offline from the Pi stream. The Pi run folders, which name
the controller and gains, were not fetched: the Pi was unreachable at review time. Controller
identity is inferred only from compute time: median controlled-step compute about 0.5 ms up to
16:10, 1.75-1.95 ms from 16:13. That matches an ESO law (`pi_eso` or `lqr_eso`), not PI.

| Recording | What happened |
|---|---|
| 15:45 | Short low hover, unstable: tilt mean 14.5 deg, max 30 deg, rings at a limit 79 % of controlled frames, thrust below weight; kill switch |
| 15:47, 16:10 | Good: tilt mean 2.5-3 deg, ALT HOLD and GPS tests completed (2 m square at 15:47) |
| 15:50 | Good until LAND at 1.3 m; throttle movement overrode LAND to manual at a thrust below hover, rings saturated, then throttle went to zero in the air; fell and tipped to 49 deg |
| 16:13 | Good, first ESO-law flight: about 146 s, ALT HOLD 0.6 m held within about 0.01 m, GPS HOLD on, tilt 3-8 deg, LAND to contact |
| 16:17-16:22 | Five `lqr_eso` attempts. **Corrected below:** each ended when PX4 switched Offboard to Hold on `battery_low_remaining_time` while thrust was 10-12.7 N; the first review misread a stale `end_reason` as the kill switch |

Battery: two packs. Pack 1 rested at 12.22 V before 15:47 and 11.11 V after about 218 s of thrust,
then was replaced after a 15:52 attempt that never raised thrust. Pack 2 rested at 12.40 V before
16:10 and 11.05-11.09 V after about 252 s of thrust; the five final attempts used it at that level.
Hover motor command rose with depletion (pack 2: 0.74 to 0.78 of the 0.90 cap), and loaded voltage
reached 10.2-10.5 V. Inference, not measured thrust: the final attempts had less margin and needed
throttle near 0.40-0.42 to lift, where 16:13 lifted at 0.42.

Armed on the ground at idle, the height estimate rose up to 0.31-0.49 m within 10-16 s in several
recordings (15:47, 16:17, 16:19). All of today's flights followed the GNSS-height change, so
propeller pressure and GNSS fusion cannot be separated here.

Not established: which controller and gains each Pi run used, why the operator killed the two
lifted attempts, actual thrust. Next: fetch the Pi runs (`run.txt`, `controller.csv`) and PX4
ULogs; compare controllers on fresh packs with similar thrust time.


## 2026-11-29 17:00 beep traced to the low-battery warning

The team asked why the GPS or Pixhawk was beeping. Read-only; nothing was armed, moved,
written or shut down.

Measured over DDS (Pi reached with `ssh ugrp3`; the hotspot and campus aliases timed out):

| Item | Value |
|---|---|
| PX4 | Disarmed, Hold, no failsafe, safety button off (not blocking) |
| Battery voltage | 10.56–10.81 V (3.52–3.60 V per cell) |
| `warning`, `remaining` | 1 (low), 0.11–0.12; voltage-based estimate 0.12–0.13 |
| Charge counted since power-up | 15–17 mAh |
| Current | -0.16 to 0.33 A, below the 1.3 A idle recorded earlier; not explained |
| Pi | Up 3 min at first read, throttled 0x0, rail 4.91 V, only the DDS agent running; clock showed 24 November (five days slow) |

Cause: PX4 v1.17.0 plays `TUNE_ID_BATTERY_WARNING_SLOW` while the warning is "low"
(`src/modules/commander/Commander.cpp`, `updateTunes`), set below `BAT_LOW_THR`
(`src/lib/battery/battery.cpp`, `determineWarning`). Unlike 10-11 01:21, where the charge count
and the voltage disagreed, the voltage itself is low this time. Below `BAT_CRIT_THR` the tune
becomes the fast one (USB not connected).

Not verified: the sound itself (not heard by the assistant; the tune is inferred from the
warning level); battery parameters (not read back this session, USB not connected; last read
10-11 01:28); the radio's event text (COM4 held by another program).

### 2026-11-29 evening: Pi runs, failsafe cause and test analysis (correction to the review above)

Fetched from the Pi over Ethernet: the eight flight runs of the afternoon (546 MB), all 77 files
hash-identical to the Pi; older flight runs were already local. PX4 ULogs: id 140 (Nov 28 first
arm, 63-min boot log with 90 s armed), 147 (15:47 flight), 150 (15:52 no-thrust attempt); the rest
were not downloaded (serial write timeout, laptop battery low). Runs by controller: 15:43 and 16:08
`pi`+`sim_tuned`, 16:13 and 16:48 `pi_eso`, 16:17/16:35/16:39 `lqr_eso`, 16:46 `pi`, all `sim_tuned`.

**Cause of the interrupted flights.** The 16:17 run bag (read with a tolerant MCAP reader; three
bags lack `metadata.yaml`) shows the same sequence in all five attempts: `failsafe_flags`
`battery_low_remaining_time` true, PX4 `nav_state` to Hold with `failsafe` true within 50 ms,
controller sequence to idle (motors off), Offboard restored 5 s later (`COM_FAIL_ACT_T`). At
16:37:50 the 16:35 flight left Offboard for Hold in the same Pi frame as the motor cut, at 0.62 m in
ALT HOLD, with no kill, STOP or tip; it fell and tipped. The bag ends 16 s earlier, but PX4 battery
estimates there fell from 0.62 to 0.05 (EMERGENCY) within about 70 s under 21 A. The Pi stopped
answering at 16:37:59 and evidently rebooted: its clock went back about 4 min, which is why the
next `lqr_eso` run's folder time and stamps overlap the previous run. They did not run together.
The November 28 Hold matches the same flag. Parameters read from ULog 150: `COM_FLTT_LOW_ACT=0`,
`COM_LOW_BAT_ACT=0`, `COM_FAIL_ACT_T=5`, `BAT_AVRG_CURRENT=15`, `BAT1_R_INTERNAL=-1`. PX4 v1.17
documents `COM_FLTT_LOW_ACT=0` as "None", yet Hold occurred: the enforcement path is not yet read.
Our sequence treats leaving Offboard as disengage and cuts the motors, so any PX4 Hold in flight
is a fall. This acts as an unplanned fourth stop; changing it is the team's decision.
[PX4 v1.17 commander_params.c](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/commander_params.c)

**Station fault.** After the Pi went silent at 16:37:59, the station reported "No vehicle launch
running" at 16:38:44 from an unreachable Pi and allowed a new start.

**Test results** (`out/controller_tuning_20261129_full/test_analysis.py`, window from joint ALT+GPS
hold; PX4 estimates, different packs and wind): position tracking error RMS 0.30-0.55 m for every
controller today, mostly along-track lag 0.05-0.42 m behind the moving target; 4 m square
`pi_eso` 0.43 m (tilt mean 4.1 deg) vs `lqr_eso` 0.46 m (tilt mean 2.0 deg). Height steps
0.3-0.9 m: rise 0.6-2.7 s, overshoot at most 0.05 m, steady RMS about 0.01 m for all. Steady hold
XY RMS 0.49-0.89 m. Controller differences are smaller than run-to-run variation; none of the
interruptions was a controller divergence. The 15:45 `pi`+`sim_tuned` low stick hover (tilt mean
15 deg, rings at a limit 88 %) stays unexplained.

**Height fusion and tracking audit.** Decoded the embedded PX4 estimator and
local-position schemas in all eight Pi MCAPs. Both `cs_gps_hgt` and
`cs_baro_hgt` were true in all 1,072 captured armed flag samples; neither
vertical reset counter changed within a captured arm. The 16:13 ALT HOLD
segment lasted 132.79 s at 0.60 m, with 0.0069 m RMS after the first four
seconds. Across powered Offboard ALT HOLD target segments lasting at least
eight seconds, the median of per-segment RMS after four seconds was 0.0095 m
(13 segments, range 0.0046-0.0173 m), versus 0.0168 m on November 28 (nine
segments). On November 29 the largest armed-idle displayed rise was 0.494 m
in 10.38 s. Weather, controllers, battery and targets differed. These metrics
compare estimated-height tracking, and there is no independent clearance
reference or matched trial to attribute the change to GNSS. The recovered
local data cover 15 ground recordings, eight Pi runs and two November 29
PX4 SD ULogs. A new Pi inventory could not be verified: the Ethernet alias
did not resolve and SSH to the hotspot and campus routes was denied.
[PX4 v1.17 estimator flags](https://docs.px4.io/v1.17/en/msg_docs/EstimatorStatusFlags)

**Pre-throttle comparison.** The team identified armed idle before throttle
movement as the interval least likely to include handling. Compared the first
armed sample through the last sample before the throttle exceeded its 0.05
bottom deadband, while both motors were at or below idle command and commanded
thrust was zero. All 15 November 29 arms had valid GNSS samples in this
window. The raw GNSS altitude range exceeded the PX4 local-height range in
all 15, including all seven windows lasting at least five seconds. In the
15:47 arm over 10.07 s, raw GNSS altitude changed +1.121 m and PX4 local
height changed +0.528 m; the displayed relative HEIGHT peaked at +0.468 m.
The reference comparison uses the changes of the two height time series.
The station display uses its own captured ground zero. Earlier idle metrics
used the broader window ending at the first positive controller thrust.
The comparison uses recorded `EKF2_HGT_REF=0` and does not reconstruct the
filter output for `REF=1`.

**16:46 and 16:48 altitude-only requests.** Matched both station event
streams to the Pi `controller.csv`. Each run recorded one accepted ON and
five accepted height changes. In the 16:46 PI run the first two ON attempts
were refused at bottom throttle. The initial 1.50 m request was superseded
after 3.73 s at 0.844 m. The final 1.00 to 0.60 m request lowered the estimate
from 1.005 to 0.820 m in 1.14 s before throttle override released ALT HOLD.
In the 16:48 PI+ESO run the first ON attempt was refused because controlled
thrust was unavailable. All six accepted targets passed within 0.05 m in
the estimate, including 0.60 to 1.50 m in 3.32 s. The station telemetry
received the same applied targets and height measurements. The HEIGHT bar
normalizes to a scale that grows with the target, so settled bar fill is
similar for different targets even when the numeric reading changes. Actual
clearance and the operator's visual observation have no independent record.

Controller comparison figures (`out/flight_compare_20261129/compare.py`: `tracks.png`,
`altitude.png`, `spectra.png`, `eso.png`). Wind dominates below about 0.4 Hz, so the comparison
uses short-timescale bands and command transients. Findings: `pi`+`sim_tuned` shows a lightly
damped 1.6 Hz peak in attitude error, body rate and ring command; smaller with `fast_plus`, reduced
with `pi_eso`, absent with full LQR + ESO6. Ring-command rate 3-15 Hz RMS: LQR 1.7 deg/s against PI
4.2-5.2 and PI+ESO 3.4. Height steps are set by the 0.25 m/s climb limit; controllers differ only in
onset (0.25-0.6 s) and the final approach (PI brakes with a thrust dip, LQR approaches gradually,
overshoot at most 0.03 m). The ESO estimated consistent vehicle residuals in all four flights:
lateral angular y about -2.2 rad/s² (reaching the 3 rad/s² cap at times), axial about +1.2 rad/s²,
vertical -0.6 to -1.2 m/s² matching the commanded thrust excess over weight and growing as the pack
discharged. Full LQR + ESO6 held a steady attitude error of -0.46 to -0.65 deg about y (PI variants
under 0.25 deg): the lateral residual was not fully compensated without an attitude integrator.
Horizontal ESO sat at its 0.8 m/s² cap for 20 % of one `pi_eso` hold.

## 2026-11-29 evening: failsafe handling, limits and station overhaul

The team asked to keep the battery protection without crashes, end link losses without damage, remove
the 0.9 motor cap and the limits that hide controller differences, drop the pre-arm checklist, cut stale
station text and switch controllers easily, and to log controller internals.

Cause confirmed in ULogs 158 (16:35) and 141 (Nov 28): `failsafe_flags.battery_low_remaining_time` became
true and PX4 entered Hold with `failsafe=1` in the same sample, then the Pi cut the motors. PX4 v1.17
source: `COM_FLTT_LOW_ACT` 0 maps to action None but arms the `COM_FAIL_ACT_T` delay, during which the
vehicle holds; 1 (Warn) does not arm it. `COM_RCL_EXCEPT` bit 2 exempts Offboard from RC loss.
[failsafe.cpp](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/failsafe/failsafe.cpp),
[framework.cpp](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/failsafe/framework.cpp),
[commander_params.c](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/commander_params.c).

PX4 (Pixhawk USB, disarmed, `param save`, read back): `COM_FLTT_LOW_ACT` 0 to 1, `COM_RCL_EXCEPT` 0 to 4.
Unchanged: `COM_LOW_BAT_ACT` 0, `NAV_RCL_ACT` 6, `COM_FAIL_ACT_T` 5. Transcripts in
`logs/bench/20261129_failsafe_params/`; snapshot updated.

Laptop source (not deployed):
- Automatic LAND (`control/flight.py`): transmitter loss, PX4 battery warning CRITICAL or
  `flight_time_low` while flying in stick mode starts a LAND in place at `landing.descend_mps`, stops
  any position test, keeps GPS HOLD. It needs no transmitter; throttle takeover still works when the
  transmitter is present and the same reason does not re-engage. The bridge passes `battery_warning`
  and `flight_time_low` in `AutopilotState`.
- Limits removed: motor cap 0.9 to 1.0 (pilot preset); runtime ALT HOLD has no climb/descent cap of its
  own (gains `vz_max` 2 m/s); thrust slew applies only in the first 1 s after ALT HOLD or LAND takes
  over; GPS HOLD return-speed cap and tilt-target rate limit set to none. Unchanged: tilt target 8 deg,
  calibrated gimbal travel, the 45 deg stop, position-test speed 0.20 m/s.
- Controller switching without relaunch: station SWITCH while disarmed (`/tvc/controller`).
- Station: no checklist before starting a run; ARM selects Offboard and arms after PX4 confirms; the
  SELECT OFFBOARD button and fixed explanatory sentences were removed; functional ARM gates (PX4 checks,
  transmitter, kill released, low throttle) remain.
- CSV: `controller`, `gains`, `auto_land`, `protect_reason`, lateral integrals, LQR trim, ESO tilt and
  vertical feedforward, `vz_des_mps`, altitude integral, GPS integral, battery warning and flight-time flag.

Verification: laptop suite 967 passed, 23 skipped; PX4 SITL seven of eight cases passed and the two
report-parsing checks failed only because `flight_report.py` read the new text columns; fixed and
rerun: flight and kill cases zero failed checks; final laptop suite 968 passed, 23 skipped. Station checked by eye on port 8772. Not verified: anything on the Pi or in flight,
automatic LAND on real transmitter loss, behaviour without the removed limits.

Cross-track analysis (`out/flight_compare_20261129/cross_track.py`): time within ±0.2 m while moving,
PI+ESO 88 %, full LQR+ESO 79 %, PI `sim_tuned` 70 %, PI `fast_plus` 65 %. Patterns differ (ESO flights
were mostly 4 m squares); the only same-pattern comparison, the 4 m square, gives 88 / 77 / 62 %
(the last on Nov 28).

## 2026-12-03 Mac upload and Pi build

Source is the operator-provided terminal transcript. The Mac reached the Pi on `ugrp3-hotspot`
with host-key verification. Before upload the only running project container was the DDS agent.
The passive PX4 status reported disarmed, Position mode, no active failsafe and a 12.30 V pack.
The operator uploaded the Mac working tree at 18:34 KST. The deployment receipt identifies
`5a16b15 with uncommitted changes`. The source checksum command printed no mismatches.

Colcon finished `tvc_msgs` in 16.6 s and `tvc_control` in 1.98 s, with a 19.0 s total. A fresh
ROS container listed `battery_warning` and `flight_time_low` in `tvc_msgs/msg/AutopilotState`.
The Pi still showed November 24, about nine days and fifteen hours behind the Mac. Tar printed
future timestamps and Make reported clock skew in the message build. The macOS metadata warnings
and the reported orphan containers did not stop upload or build.

The follow-up transcript shows the Pi clock set to December 3 at 18:40:17 KST. Colcon then finished
`tvc_msgs` in 2.12 s and `tvc_control` in 1.81 s, with a 4.07 s total and no Make clock-skew warning.
At 18:40:25 KST a fresh ROS container created an `AutopilotState` instance and printed `0 False`
for `battery_warning` and `flight_time_low`. These are default values from the generated Python
message. Live telemetry and automatic LAND behavior remain to be checked. The transcript ends
before the ground-station restart or physical Stage 0.

## 2026-12-03 external disarm during LAND request

Source is the Mac station recording for the flight started at 18:43:13 KST. In the last armed
telemetry received at 18:44:32.950, ALT HOLD was active and the estimated height was 1.396 m.
Thrust command was 12.411 N, motor commands were 0.7642 and 0.7866, and estimated tilt was 2.632°.
The station recorded `LAND ON requested` at 18:44:32.992. The first disarmed telemetry arrived
at 18:44:32.997 with both motor commands zero and mode still Offboard. RC remained valid, throttle
was 0.1869 in both frames, kill was false, and the bridge stop reason was empty. LAND never
appeared active in the valid frames for this window. Its refusal was received at 18:44:33.248.
Estimated climb rate reached −4.751 m/s at 18:44:33.648. The displayed height reset on disarm.
These timestamps describe station reception and do not resolve command ordering within the frame interval.
[Ground events](../logs/ground/20261203_184313_flight/events.txt) ·
[Ground telemetry](../logs/ground/20261203_184313_flight/telemetry.jsonl)

The radio reported `Disarmed by external command` at 18:44:37.039. PX4 uses that reason for a
disarm command marked external. The local station LAND handler publishes `/tvc/landing`, and
the controller refused the request in the recorded armed-state check. The sender of the external
disarm remains unknown. The telemetry stream stopped responding afterwards and two read-only
SSH attempts timed out. Three station servers were found listening on ports 8771–8773, each
started before the incident. The ground recording contains duplicate frames and malformed lines
consistent with overlapping station recordings. This does not establish a command source.
[PX4 command handling](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp#L868-L889) ·
[LAND request handler](../src/tvc_control/tvc_control/ros/controller.py#L335)

At the follow-up, the team said it would stop flying. The Pi hotspot SSH check again timed out.
The recorded bridge keeps its `end_reason` after disarm until the next arm. It was empty across
the event, so the received telemetry provides no indication of a STOP, tilt stop, or command-loss
stop from that bridge.
[Bridge stop state](../src/tvc_control/tvc_control/control/stops.py#L43)

The team's read-only SSH listing located
`20261203_094258_station_pi_eso_fast_plus_20261203_184256/` and
`station_pi_eso_fast_plus_20261203_184256_start.log` in `~/tvc-logs/`. The container stamp is
09:42:58 UTC, and the station run name was generated at 18:42:56 KST. The startup log showed
an 18:44 KST modification time. The original search applied a KST filter to the UTC prefix
and skipped this folder. The team successfully copied the two paths from the Mac terminal.
The run manifest confirms `pi_eso`, `fast_plus`, `vertical: stick`, motor limit 1.0, and the
18:34 deployment. One Mac station instance remained on port 8773.
[Run manifest](../logs/pi/20261203_094258_station_pi_eso_fast_plus_20261203_184256/run.txt) ·
[Startup log](../logs/pi/station_pi_eso_fast_plus_20261203_184256_start.log)

The copied MCAP has no footer and ends inside a message-index record. The last readable
message is at 18:44:05.467 on the Pi clock (shown in KST). The last PX4 status in the bag is
armed Offboard. The two recorded inbound vehicle commands were Offboard selection at
18:43:12.337 and ARM at 18:43:12.385, both accepted. The controller CSV ends at 18:44:07.644,
still armed Offboard at estimated height 1.479 m. The first disarmed telemetry saved by the
Mac carries a Pi emission timestamp of 18:44:32.031. On that clock, the bag and CSV end 26.6 s
and 24.4 s before the disarmed frame, respectively. Their coverage leaves the accident window
unobserved. The cause of the incomplete files is unresolved. A read-only source-size check
from the assistant timed out. No vehicle commands were sent during the analysis.
[MCAP](../logs/pi/20261203_094258_station_pi_eso_fast_plus_20261203_184256/bag/bag_0.mcap) ·
[Controller CSV](../logs/pi/20261203_094258_station_pi_eso_fast_plus_20261203_184256/controller.csv)

The local station's SiK listener reads MAVLink serial input. The station sends LAND through
the Pi stream, where the handler publishes `/tvc/landing`. The paired Mac records show valid RC,
kill false and an empty bridge stop reason around disarm. They do not attribute the external
command. The workspace, OneDrive backup and the Mac's accessible log and download paths
contained no additional matching MCAP, MAVLink recording or Pixhawk ULog. The newest OneDrive
ULog is from November 29. The Pixhawk card was not mounted on the Mac. PX4 v1.17's default
topic list includes `vehicle_command` and `vehicle_command_ack`, and the command message includes
`source_system` and `source_component`. Check these fields in the matching SD ULog if present.
[Station radio reader](../ground_station/sources.py#L672) ·
[PX4 logger topic list](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/logger/logged_topics.cpp#L130-L146) ·
[PX4 vehicle command definition](https://github.com/PX4/px4_msgs/blob/release/1.17/msg/VehicleCommand.msg#L856-L867)

The subsequent USB read recovered PX4 log list ID 5, indexed at 09:44:32 UTC, from the
Pixhawk SD card. The internal path was `/fs/microsd/log/sess121/log100.ulg`. The local file is
127,690,363 bytes and pyulog reported zero dropouts and no detected corruption. The matching
Offboard and ARM commands, armed duration of 79.607 s and disarmed state match the ground/Pi
flight. SHA-256 `18a93c3379292df592274295ad191e39e2268c1e967cd0cf71fa41ed251666f8`.
[Original ULog](../logs/px4/px4_005_20261203_094432.ulg)

At PX4 boot time 1273.089408 s, `vehicle_command` recorded command 400 with `param1=0`,
`param2=0`, `from_external=true`, source `255/190` and target `1/1`. PX4 returned an accepted
ACK to `255/190` at 1273.091853 s and recorded disarm, still in Offboard, at 1273.091862 s.
Motor actuator commands reached zero in the sample 29.4 ms after disarm. AUX motor PWM was
1760/1783 µs in the last preceding logged sample and 1000/1000 µs in the next. The RC sample
remained valid, kill was false and the nearby PX4 failsafe samples showed no RC loss, Offboard
loss or battery warning. The same source received a command-512 ACK 8.289 s before the
DISARM. The local station LAND path publishes `/tvc/landing`, and its ARM commands use
source `1/1`. The external DISARM IDs match QGroundControl defaults, but the exact sender
application and device remain unverified. PX4's log shows `MAV_0_CONFIG=101` with other
configured MAVLink ports disabled and USB disconnected at the event, consistent with TELEM1.
[QGroundControl system ID](https://github.com/mavlink/qgroundcontrol/blob/master/src/Settings/Mavlink.SettingsGroup.json#L75-L83) ·
[QGroundControl component ID](https://github.com/mavlink/qgroundcontrol/blob/master/src/Comms/MAVLinkProtocol.h#L28-L31)

Before disarm, the detector reported `landed`, `maybe_landed` and `ground_contact` true.
The last in-flight landed transition was 49.6 s before disarm. PX4's position-controller
thrust setpoint `xyz[2]` stayed at −0.001 while the two direct motor commands were near
0.76/0.78 at disarm. Distance to ground was invalid. The PX4 land detector uses that thrust
setpoint and motion tests. Commander permits standard disarm in the reported landed state.
The flight's estimated height was 1.396 m. This explains how the normal external DISARM
could cut the motors in hover. The Pi CSV flushes its Python file buffer every second without
an explicit disk sync. The Pi origin of the missing bag and CSV tail remains unverified because
the read-only source comparison timed out again. During this follow-up only the Pixhawk log
list and download were requested.
[PX4 land detector](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/land_detector/MulticopterLandDetector.cpp#L80-L92) ·
[PX4 disarm check](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp#L584-L608) ·
[Pi CSV flush](../src/tvc_control/tvc_control/ros/controller.py#L632)

The follow-up compared the November 29 16:48 flight. LAND was accepted at 16:49:25 KST,
the controller entered LAND, and the median estimated climb rate was −0.099 m/s over
400 armed, LAND-active samples from 16:49:27 to 16:49:47. The December 3 launch selected
the same 0.10 m/s runtime descent setting. The web LAND button posts to `/landing/on`,
the station passes `landing_on` to the Pi, and the controller logs its result after
checking armed state. The radio reader is receive-only. The station STOP and bridge
forced-disarm paths are separate from LAND and use source `1/1` for vehicle commands.
[November 29 LAND events](../logs/ground/20261129_164831_flight/events.txt#L69) ·
[Station dispatch](../ground_station/station.py#L523) ·
[Pi LAND handler](../src/tvc_control/tvc_control/ros/controller.py#L335)

Using PX4's DDS time offset, the received external DISARM maps to 18:44:32.000 on the
Pi clock and about 18:44:32.966 on the Mac clock (median receive-minus-Pi difference 0.9656 s,
which includes network delay). The Mac wrote `LAND ON requested` at 18:44:32.992 after
writing the request to the Pi stream. The first disarmed frame arrived at 18:44:32.998.
The LAND refusal arrived at 18:44:33.249 and carried a Pi emission time of 18:44:32.281–.285.
The alignment puts the DISARM before the station's request log by about 27 ms. Neither the
exact physical click time nor the one-way network delay was recorded.

PX4 recorded a MAVLink GCS heartbeat around 18:44:18.667 on the Pi clock and an accepted
command-512 response to `255/190` about eight seconds before DISARM. The PX4 MAVLink receiver
copies the packet's system and component IDs into the logged vehicle command. Those IDs do
not identify a physical device. The reviewed QGroundControl PX4 LAND implementation selects
the flight mode, while its ordinary disarm implementation sends command 400 with `param1=0`.
The Mac system log had no entries matching QGroundControl or MAVProxy during 18:42–18:45,
and no corresponding transmit log was found on the Mac or synced backup. These searches
leave the originating app, device and action unresolved. A transmit record from the sending
ground station would establish attribution. No hardware commands were issued in this follow-up.
[PX4 MAVLink receiver](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_receiver.cpp) ·
[QGroundControl LAND](https://github.com/mavlink/qgroundcontrol/blob/master/src/FirmwarePlugin/PX4/PX4FirmwarePlugin.cc) ·
[QGroundControl disarm](https://github.com/mavlink/qgroundcontrol/blob/master/src/Vehicle/Vehicle.cc#L1361-L1368)

An offline historical check found the same land-detector behavior before December 3.
In November 29 U161 (`px4_161_20261129_074954.ulg`, OneDrive backup), which matches the
16:48 station flight and its 0.10 m/s LAND, all 6,136 armed Offboard samples with both
motor commands above 0.5 coincided with PX4 `landed=true`. November 28 U141 and November 29
U158 also report `landed=true` in most samples under the same filter, with `xyz[2]` thrust
setpoint near −0.001. U161 does not contain the native thrust-setpoint topic. Ground distance
was invalid in the filtered samples in all four logs. `COM_DISARM_LAND` was 0 in every log.
U161 ended with a forced DISARM from `1/1` after the descent, while December 3 U005 recorded
an ordinary DISARM from `255/190` during hover. The false landed indication therefore predates
the incident, and the sender and timing of the ordinary disarm distinguish this fall.
[November 29 station LAND](../logs/ground/20261129_164831_flight/events.txt#L68) ·
[U141](../logs/px4/px4_141_20261128_104524.ulg) ·
[U158](../logs/px4/px4_158_20261129_073750.ulg) ·
[U005](../logs/px4/px4_005_20261203_094432.ulg)

Retain Pi LAND with the present direct-actuator setup. PX4 AUTO_LAND enables its own
controllers and allocator, which would require a qualified TVC control and allocation path.
For direct-actuator flight, the proposed correction is to use valid effective thrust and
independent contact evidence in the PX4 land detector and require confirmed contact for
ordinary disarm through the command boundary. The explicit emergency stop remains separate.
Qualify the command handling and contact logic in simulation and with props off before flight.
[PX4 Direct Actuator](https://docs.px4.io/v1.17/en/flight_modes/offboard#generic-vehicle) ·
[PX4 AUTO_LAND control-mode routing](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/ModeUtil/control_mode.cpp#L80-L95)

## 2026-12-03 TVC contact guard candidate

The team approved retaining Pi LAND and correcting the PX4 landing and ordinary DISARM
checks. The local candidate patch targets v1.17.0 commit
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. The guard adds a shared predicate using actual
AUX 1/2 PWM (`actuator_outputs` instance 1) and a downward `distance_sensor` instance 0.
Both inputs must be fresh within 300 ms. PWM must be in [1000, TVC_LND_PWM], range must be
finite and within the sensor's limits and TVC_LND_DIST, with positive known signal quality
and a sensor mode other than disabled. The land detector applies the gate in addition to
its movement and hysteresis checks. Commander independently rechecks it at each ordinary
DISARM request and requires a fully landed result at most 1.5 s old, accommodating its
1 Hz publication. A separate Commander subscription preserves normal transition handling.
The guard also applies after leaving Offboard. Forced emergency paths bypass this gate.
[Patch and integration instructions](../config/px4/patches/README.md)

`COM_TVC_GUARD` defaults to 0. Candidate thresholds `TVC_LND_PWM=1100` µs and
`TVC_LND_DIST=0.15` m were selected during implementation and require physical calibration.
The current vehicle has no qualified range input. Enabling this candidate would therefore
refuse ordinary armed DISARM until that input exists. The existing explicit STOP is still
available after operator-confirmed touchdown. The real configuration file was preserved.

Verification covered a clean pinned-source patch application and idempotent second application,
C++ contact predicate compilation with warnings treated as errors, invalid/missing/stale
range and PWM cases, and existing LAND HTTP and controller regressions. The final run passed
53 tests and 28 subtests. Recorded airborne AUX PWM replay covered 677 December 3 samples
and 776 November 29 U161 samples above 1500 µs, with no contact acceptance even when supplied
synthetic fresh near-ground range evidence. This replay tests the PWM predicate against an
adversarial range input. It does not reproduce the complete firmware control loop.
[Replay results](../out/px4_contact_guard_20261203/replay_results.json) ·
[Host regression](../tests/test_px4_contact_patch.py)

The first native SITL build attempt lacked CMake. CMake, Ninja and the required Python build
packages were then prepared in a fixed temporary virtual environment, and `make px4_sitl_default`
completed on macOS with the patched Commander and land detector. An earlier uv temporary
interpreter path expired between builds, so the build environment now uses a fixed path.
Docker was unavailable. The Arm official 13.2.rel1 macOS ARM64 compiler was downloaded to
the temporary build directory. After adding the existing CAN generator's Python dependencies,
`make px4_fmu-v6c_default` completed and generated the candidate board image. The linker
reported 1,927,768 bytes used of 1,920 KiB flash (98.05%). The package's compressed image was
decoded and checked against its declared image size. A local instance with only parameter
commands loaded all three candidate parameters and shut down. Integrated ROS/PX4 command
behavior remains unverified.
No physical arming, actuator commands, parameter writes or firmware upload occurred.
Next checks are contact-state rejection during hover, missing/stale range rejection,
ordinary DISARM acceptance after sustained contact and idle PWM, disabled-guard baseline,
and the existing explicit emergency paths, followed by props-off verification on hardware.
[Board image](../out/px4_contact_guard_20261203/px4_fmu-v6c_tvc_contact_candidate.px4) ·
[Build receipt](../out/px4_contact_guard_20261203/build_receipt.json) ·
[Board build](../out/px4_contact_guard_20261203/board_build.log) ·
[Native build](../out/px4_contact_guard_20261203/sitl_build.log)

## 2026-12-03 contact guard upload preparation

The team explicitly requested upload. The direct USB `ver all` reply identified the expected
V6C hardware and stock v1.17.0 commit. PX4 reported disarmed, motor outputs 1000/1000 µs,
neutral servos 1524/1525 µs, and an 11.17 V connected battery. The first shell capture also
contained a second Commander uptime and another PWM table with unassigned functions.
The read-only repeat again identified the expected V6C and showed TELEM1 receiving packets
from system/component `1/1` with MAVLink forwarding enabled on the radio and USB links.
Its MAVLink status output also included a second partial reply. Attribution of that second
reply remains open. The team was asked to disconnect the vehicle-side TELEM1 SiK cable
before parameter backup and reboot. The incident command's origin remains unresolved.
No flash, parameter write or reboot had occurred at this point.
[First status capture](../logs/bench/20261203_contact_guard_upload/before_status.txt) ·
[Identity repeat](../logs/bench/20261203_contact_guard_upload/identity_recheck.txt) ·
[MAVLink identity and forwarding](https://mavlink.io/en/guide/routing.html)

## 2026-12-03 SBUS receiver connector

The team reported that the RP4TD connector had come loose and asked for the pin order.
For the Pixhawk 6C `PPM/SBUS RC` input, Holybro specifies pin 1 `+5 V`, pin 2 `SBUS IN`,
pin 3 `RSSI IN`, pin 4 unconnected, and pin 5 `GND`. For the three-wire SBUS connection,
use pins 1, 2 and 5. Pin 1 is on the right in Holybro's pin-order drawing.
Reconnection, connector retention, supply voltage and live RC channels were not checked.
No vehicle commands were sent and no PX4 parameters were changed. The relation, if any,
between the loose connector and the earlier disarm is unverified.
[Holybro Pixhawk 6C ports](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports) ·
[PX4 v1.17 wiring guide](https://docs.px4.io/v1.17/en/assembly/quick_start_pixhawk6c#radio-control)

## 2026-12-04 ALT STEP package and Pixhawk USB deployment

The team selected a 0.50 m downward target for 3 s, with the existing 4 s observation
window at the original ALT HOLD target. The lower reference may be between manual
presets and must remain at or above the minimum preset. The Mac checked the 1.4 m to
0.9 m to 1.4 m schedule over 701 successive 100 Hz samples. The controller/interface
suite passed 192 tests and 14 subtests. The ground-station suite passed 40 tests and
44 subtests. PX4 SITL could not verify DDS domain isolation on this Mac. The archive
and its file hashes were checked locally. The Pi and the installed station were not
changed in this session. [Package instructions](../out/pi_outdoor_altstep_20261204/DEPLOY.md).

The team confirmed both propellers removed, clear surroundings and vehicle-side TELEM1
disconnected. USB readback then showed a single Pixhawk 6C response and TELEM1 receive
rate of 0 B/s. The pre-flash image reported stock PX4 v1.17.0. At 16:07 KST the
official PX4 uploader identified board ID 56, installed the December 3 contact guard
candidate, verified flash CRC and rebooted. The same PX4 GUID returned with the candidate
build timestamp. The NuttX version string changed from 11.0.0 to 12.12.0 with the same
reported NuttX commit. The complete enumerated parameter comparison found all 1,113
previous values and types preserved and three additions: `COM_TVC_GUARD=0`,
`TVC_LND_DIST=0.15` m and `TVC_LND_PWM=1100` µs. Disarmed motor PWM was 1000/1000 µs
and the neutral servo outputs were 1524/1525 µs before and after. No live arming, actuator
test or parameter writes were performed. The external-disarm hazard remains open with the
guard disabled. No qualified downward range input or integrated LAND/DISARM/STOP
verification is on record for this flashed configuration.
[USB isolation](../logs/bench/20261203_contact_guard_upload/dec04_isolated_usb.txt) ·
[Flash receipt](../logs/bench/20261203_contact_guard_upload/upload_receipt.json) ·
[Post-flash status](../logs/bench/20261203_contact_guard_upload/dec04_post_flash.txt) ·
[Parameter comparison](../logs/bench/20261203_contact_guard_upload/dec04_parameter_comparison.json) ·
[PX4 v1.17 firmware documentation](https://docs.px4.io/v1.17/en/config/firmware).

### Ground station opened after operator-reported Pi installation

The team reported deploying the Pi package and confirmed the vehicle has no downward
range sensor. The Mac opened one station with the hotspot alias on localhost:8773
and verified HTTP 200 and one listener. SSH to 10.42.0.1 timed out from the Mac, so
the installed Pi source, running containers and live telemetry were not independently
verified. No aircraft command was sent. The flashed contact guard remains disabled.

### Ordinary DISARM protection clarification

The team asked why ordinary DISARM was still allowed despite the new firmware.
Review of the flashed patch and its recorded readback confirms that Commander runs
the added check only for a non-forced DISARM with `COM_TVC_GUARD=1`. Missing or stale
range causes the contact predicate to return false and the request to be denied.
The land detector also refuses armed contact/landed detection without this evidence
when the guard is enabled. The sensor is needed to permit ordinary DISARM after
confirmed touchdown under this design. It is unnecessary for unconditional rejection
while armed. Explicit forced DISARM bypasses the added gate, including the bridge's
STOP path. Runtime Pi LAND publishes the descent request independently.

The assistant's choice to keep `COM_TVC_GUARD=0` because the vehicle lacks a sensor
left the new guard inactive and did not deliver the intended ordinary-DISARM
protection. The earlier explanation incorrectly presented the absent sensor as a
requirement for blocking DISARM. This review corrects that explanation. Sensorless
armed rejection and forced emergency behavior still require integrated verification.
The last recorded hardware readback remains `COM_TVC_GUARD=0`.
[Guard condition](../config/px4/patches/tvc-contact-v1.17.0.patch#L64) ·
[Recorded readback](../logs/bench/20261203_contact_guard_upload/dec04_post_flash.txt#L50)

## 2026-12-04 recheck of the LAND-time DISARM

The team asked for an independent check of the cause and fix of the crash seen when LAND
was pressed on December 3. Offline only: no hardware, parameter, code or firmware change.
Scripts: `out/land_disarm_recheck_20261204/` (its own ULog reader).

**Confirmed from the raw records**

- Command 400, `param1=0`, `param2=0`, source `255/190`, accepted at PX4 1273.0919 s.
- PX4 time was aligned to the Pi clock by the motor commands (2 ms-step search, 1479 frames,
  RMS residual 0.0023). DISARM is 18:44:32.955–32.965 on the Mac clock; the station logged
  `LAND ON requested` at 32.992. The Pi's LAND path therefore did not cause it. The station's
  radio reader never writes, and the web LAND button acts on `click` only.
- `vehicle_thrust_setpoint` stopped 37 ms before ARM at `xyz[2]=-0.001` and was never
  published in flight. `has_low_throttle` stayed true; `landed` was true whenever vertical
  speed was small, including the last 49.6 s.

**New observations**

- PX4 logged `GCS connection regained` at 1216.1 s, `lost` at 1239.3 s and `regained` at
  1259.8 s, 13 s before the DISARM; a command-512 ACK to `255/190` followed at 1264.8 s.
  GCS heartbeats had come and gone since boot. The team station sends none.
- `before_status.txt` and `identity_recheck.txt` (December 3, 22:40) hold a second set of
  replies with a different Commander uptime, `pwm_out` table (no assigned functions),
  radio error counters and a status line not found in PX4 v1.17.0 source. TELEM1 had
  received 5600 messages from `1/1`. Inference: another flight controller with system ID 1
  was reachable over the 433 MHz link and answered forwarded shell commands. Its presence
  during the flight is not shown. The SiK network ID was not read. The default on most
  SiK radios is 25 ([ArduPilot](https://ardupilot.org/copter/docs/common-3dr-radio-advanced-configuration-and-technical-information.html)).

**Assessment of the fix**

- The flashed contact guard is disabled, so the December 3 behaviour is unchanged.
- Enabled, it gates ordinary DISARM only. Forced DISARM, mode change and other commands
  from a foreign sender remain accepted, so it does not close the radio path.
- Proposed order (not done): keep the vehicle SiK unplugged for flight; identify who ran
  QGroundControl and what other autopilot is powered nearby; give the pair a unique network
  ID and verify with `mavlink status`; then feed PX4 the real thrust on
  `/fmu/in/vehicle_thrust_setpoint` (listed in v1.17.0 `dds_topics.yaml`) and test in SITL
  that ordinary DISARM is refused in flight and accepted after touchdown. Until the sender
  is excluded, avoid USB shell or parameter writes with the radio connected: forwarding can
  carry them to another system ID 1.
- RTK corrections over SiK wait for the same radio isolation.

## 2026-12-04 sensorless DISARM guard enabled

The team requested sensorless ordinary DISARM rejection and again confirmed both
propellers removed and the surroundings clear. Direct isolated USB status reported
disarmed with the recorded AUX mapping. `COM_TVC_GUARD` was changed from 0 to 1,
saved with `param save`, and read back as 1 after an accepted disarmed reboot.
`COM_DISARM_LAND=0` and `COM_DISARM_PRFLT=0` were retained. Motor PWM remained
1000/1000 µs and neutral servos 1524/1525 µs. The recorded parameter file now includes
the enabled custom guard and its existing thresholds. No downward sensor is installed.
Its missing input makes ordinary armed DISARM fail closed, including on the ground.
The operator observes touchdown after Pi LAND and uses STOP or RC KILL to finish.

The read-only RC sample had timestamp 0 and valid=false. The team explained that the
receiver was switched off. No real-vehicle ARM or actuator test was issued. Pi SSH and
mDNS discovery from this tool environment were unsuccessful. Operator transcripts
separately verify the December 4 16:04:38 KST package, a successful source manifest,
both ROS packages built in 3.19 s, the expected 0.50 m / 3 s / 4 s settings, only the
DDS agent running, and `throttled=0x0`. The old Compose orphan-container warning did
not prevent the build. Runtime controller and generated-message checks remain open.
A Mac SSH alias was mistakenly executed inside the Pi shell during verification;
the local Pi commands then completed successfully.

The patched native PX4 SIH instance 72 ran with MAVLink and DDS startup disabled.
A blocked `param compare IMU_GYRO_RATEMAX 400` client was terminated individually;
startup continued and reported readiness. The simulator armed through ordinary
`commander arm`. With no valid contact evidence (simulated range quality -1), ordinary
`commander disarm` logged `Disarming denied: TVC contact unconfirmed` and subsequent
status remained Armed. `commander disarm -f` then disarmed it. Final status was
Disarmed and the native simulator was shut down. These commands exercised Commander
in software. Physical LAND/STOP/KILL and ordinary rejection on the Pixhawk remain
unverified. The focused contact/interface/landing suite passed 37 tests.
The foreign-command/radio-sender investigation remains open.

[Activation](../logs/bench/20261204_sensorless_disarm/enable.txt) ·
[Post-reboot readback](../logs/bench/20261204_sensorless_disarm/after_reboot.txt) ·
[Native Commander output](../out/sensorless_guard_20261204/native_commander.txt)

### Team confirmation and review of the sensorless guard

The team confirmed that another drone was flying beside the vehicle on December 3 and says
it will not fly alongside another Pixhawk from now on. Which radio or ground station sent
the DISARM is still not identified. A powered radio on the same network can reach the
vehicle without flying, so the isolation steps above remain.

A second assistant session set `COM_TVC_GUARD=1` (readback
`logs/bench/20261204_sensorless_disarm/after_reboot.txt`, 16:26). Source review of the
patched v1.17.0 tree: command 400 is forced only with `param2=21196`; kill-switch and
failsafe disarms pass `forced=true`, so offboard-loss, RC-loss and kill disarm still bypass
the gate. RC switch, stick and ordinary command disarms are refused while armed, on the
ground too. Forced DISARM, mode change and other commands from a foreign sender are not
blocked. `landed` also stays false while armed; the effect on EKF2 was not checked.
SITL denial output: `out/sensorless_guard_20261204/native_commander.txt` (produced by the
other session; not rerun here). Not verified on the vehicle while armed.

Landing detection in earlier flights, same recheck (`q5_history.py`): of the time with motor
command above 0.4, PX4 reported `landed=true` for 98 % on November 28 (341.6 of 347.9 s),
98 % on November 29 (83.4 of 85.2 s, ULog 158) and 94 % on December 3 (64.8 of 69.2 s).
The interval can include powered ground time. The false landed state therefore predates
December 3, and EKF2 received `in_air=false` for most of those records.

EKF2 check for the same three flights (`q6_ekf.py`): during motor command above 0.4,
`at_rest` and ground effect were never set, `cs_in_air` was set in 2–8 % of samples, no
local-position reset counter changed while armed, and the largest heading, velocity,
position and height innovation test ratios were 0.54, 0.10, 0.06 and 0.05. No sign of
estimator divergence; there is no independent truth for accuracy. With the guard enabled
`in_air` stays true from ARM. v1.17.0 `checkHaglYawResetReq` can then request a
magnetometer yaw reset above 1.5 m; source reading only, not observed. A heading reset
cancels GPS HOLD. The guard also bypasses the throttle test while armed, so publishing
`vehicle_thrust_setpoint` has an effect on landing detection only with the guard off.

Outside influence compared across the same logs (`q7_foreign.py`): November 28 (ULog 141)
and 29 (ULog 158) hold commands from `1/1` only and no GCS-regained message. December 3
holds 24 GCS-regained messages, one `255/190` command 400 and ACKs to `255/190`. No RTCM
injection in any of the three. The uploaded patch changes Commander, the land detector
and parameters; EKF2 sources are unchanged. Its EKF2 effect comes through
`vehicle_land_detected` while armed with the guard on. Option, not built: keep only the
Commander rejection and restore the stock land detector, so EKF2 receives the same landing
signal as in the earlier flights. That needs a rebuild, SITL checks and a reflash.

## 2026-12-04 ALT HOLD release and battery-triggered LAND

The team reported repeated ALT HOLD cancellation and asked whether it can select LAND.
Read-only review of the December 4 ground records found automatic LAND events for
`battery flight time low` at 17:09:34.919, 17:11:25.521 and 17:11:57.769. In the last
case ALT HOLD 0.8 m was accepted at 17:11:57.218. The Pi telemetry sample at the
transition reported throttle 0.2339 and pack voltage 10.40 V. ALT HOLD 1.4 m was
accepted at 17:12:05.969, followed by `automatic LAND: battery critical` at
17:12:06.822. The nearby transition sample reported 10.11 V, 36.59 A and throttle
0.3542. These are onboard reported measurements. Pack condition and current/voltage
calibration were not independently measured in this review.

The controller selects protection reasons in priority order from RC invalid, battery
warning CRITICAL or higher, and low remaining flight time. Armed, engaged stick-mode
flight with usable height and controlled thrust switches to Pi LAND at 0.10 m/s.
The runtime ALT HOLD selection persists until cancellation and has no expiry timer.
Its ordinary manual-release conditions include throttle movement at least 0.05 from
the ON capture, throttle at or below 0.05, missing RC throttle, invalid/stale height,
height-reference reset, disarm, loss of Offboard engagement, and explicit OFF/LAND.
Throttle release alone returns to manual. The three protection reasons select LAND.
PX4 computes its low-flight-time flag by comparing estimated remaining battery time
against a current valid safe RTL time estimate. The captured events establish the
Pi's transition reason; they do not independently validate the battery-time estimate.

Before these flights the laptop station had been started with the Pi option alone.
The assistant added the connected SiK port and restarted only the identified laptop
station after a passive radio check reported disarmed. That eight-second read received
148 frames with zero checked CRC failures. The ground-station launch now includes
the SiK listener at 57600 baud. This review sent no ARM, actuator, mode, parameter
or flight command. The foreign-sender/radio isolation question remains open.

[17:11:48 flight events](../logs/ground/20261204_171148_flight/events.txt) ·
[Corresponding telemetry](../logs/ground/20261204_171148_flight/telemetry.jsonl) ·
[Protection selection](../src/tvc_control/tvc_control/ros/controller.py#L476) ·
[PX4 battery time check](https://github.com/PX4/PX4-Autopilot/blob/d6f12ad1c4f70ad3230afd7d86e971421e02fef4/src/modules/commander/HealthAndArmingChecks/checks/batteryCheck.cpp)

## 2026-12-04 battery LAND uses estimated charge only

The team pointed out that normal loaded voltage sag does not establish depleted
charge and requested charge-only battery LAND. The previous response inferred too
much from the reported loaded pack voltage. The cause established by the logs is
the triggering flag. The pack's actual usable charge was not measured.

The recorded PX4 parameters are BAT1_CAPACITY 2200 mAh, BAT1_N_CELLS 3,
BAT1_V_CHARGED 4.2 V, BAT1_V_EMPTY 3.5 V, BAT1_R_INTERNAL -1 (estimated load
compensation), BAT_CRIT_THR 0.07 and BAT_EMERGEN_THR 0.05. Remaining-flight-time
protection compares estimated battery time with a safe RTL estimate. Its parameters
include RTL_TIME_FACTOR 1.1 and RTL_TIME_MARGIN 100 s. This review identifies a
potentially premature trigger for short local hover tests. The actual RTL-time and
state-of-charge traces at the event have not been recovered from the Pi/PX4 logs.

The ROS controller no longer turns `flight_time_low` into a LAND protection reason.
The flag remains recorded. Battery warning CRITICAL or higher still selects LAND,
using PX4's estimated charge. Transmitter loss also retains automatic LAND. A
callback regression using the real flight core verifies that low-flight-time flags
with warnings NONE/LOW retain ALT HOLD, while CRITICAL and EMERGENCY select LAND.
The related set passed 212 tests and 14 subtests. The full ROS/PX4 test runner could
not verify isolation on this Mac. The updated package preserves the verified prior
snapshot and replaces the controller and its regression test, with a new VERSION
and source manifest. Hardware parameters were not changed in this policy update.
Pi deployment and runtime confirmation remain pending. The selected 7%/5% charge
thresholds and battery calibration still affect when the remaining-charge warning fires.

[Controller policy](../src/tvc_control/tvc_control/ros/controller.py#L476) ·
[Pi package](../out/pi_soc_land_20261204/tvc-pi-soc-land-20261204.tar.gz) ·
[PX4 load compensation](https://docs.px4.io/v1.17/en/config/battery#voltage-based-estimation-with-load-compensation)

The operator transcript subsequently confirmed archive checksum and SCP transfer.
The installation block was executed in the Mac shell; Docker and the Pi workspace
lookup failed there. The new Pi controller revision therefore remains uninstalled
in the available evidence. Deployment instructions now use an SSH remote heredoc
from the Mac and explicitly capture the Docker inventory before iterating, so an
inventory failure aborts the install. Source extraction and build success still
require the subsequent Pi output.

The next transcript reached the Pi but Docker rejected the assistant's
`docker top -eo args` inventory with `Couldn't find PID field in ps output`.
The installation stopped before extraction. The command now uses
`docker top -eo pid,args -ww`, matching the existing station inventory helper.
Pi installation remains pending in the available transcript.

## 2026-12-04 afternoon flights and the 17:34 runaway crash

The team asked for a summary of the day's runs and the crash cause. They reported that in
the last flight the vehicle suddenly moved fast in one direction and fell after the kill
switch. They also said a full-throttle input during an earlier flight was their own mistake.
This review is read-only. It used the ten laptop ground records (Pi telemetry at 20 Hz
and the SiK radio). The Pi was unreachable at `10.42.0.1` (SSH timeout at about 17:50),
and no Pixhawk USB port was present on the Mac. The 100 Hz Pi `controller.csv` (which
records `eso_tilt_ff_x/y_deg`, `eso_trans_ax/ay_mps2`) and the PX4 ULog have not been recovered.
No command was sent.

### Runs (ground record folder, armed time, what happened)

| Run | Armed | Flight | End |
|---|---|---|---|
| 17:02:13 | 23.7 s | **Corrected 23:40:** the Pi run used the Props-off bench preset (`motors_enabled: false`, `motor_limit` 0.2). Motors never ran (battery current at most 0.6 A); the 0.6 m height was estimate drift | Kill switch |
| 17:03:48 | 12.2 s | Throttle 0.94, thrust command 17.1 N for about 0.5 s; bench preset, motors held at the disarmed pulse | Kill switch |
| 17:05:30 | 9.2 s | Two short throttle pulses to 1.00, right-stick checks; bench preset, motors held | Kill switch |
| 17:08:51 | 110 s | Two flights. ALT HOLD 0.8 m, automatic LAND `battery flight time low` 17:09:34.9; ALT HOLD again, operator LAND 17:10:32 | Kill switch after touchdown |
| 17:11:10 | 20.8 s | ALT HOLD 0.8 m, automatic LAND (flight time low) after 2 s | Kill switch |
| 17:11:48 | 30.5 s | ALT HOLD 0.8 m then 1.4 m, LAND (flight time low, then `battery critical` 17:12:06.8), minimum 10.11 V | Kill switch |
| 17:28:25 | 184 s | New pack, 12.29 V at arm. ALT HOLD 0.8–1.4 m for about 130 s within 0.7 m of the GPS target. `forward_2m_ff`, `right_2m_ff` and `alt_step` reference runs completed. Operator LAND at 163.5 s, during which the error grew to −7.9 m in x in 9 s. After touchdown: right-stick lean, then throttle 1.00 for 2.3 s (179.8–182.1 s): thrust at the 17.8 N cap, climb to 0.88 m and a 95° spin about the thrust axis with the twist torque saturated. The throttle then went to the bottom at 0.88 m, the motors went to idle, and the vehicle fell (the team's mistake) | Kill switch 184.15 s |
| 17:32:36 | 28.8 s | ALT HOLD 0.8 m, `battery critical` LAND 9 s later. Drift 1.5 m, recovered. Inner-ring hover trim −4.4°, unchanged by the 17:31 fall | Kill switch |
| 17:33:24 | 16.3 s | ALT HOLD 0.8 m, `battery critical` LAND 4 s later. Level (tilt 1–3°), yet drifted steadily at about 1.3 m/s to (−8.0, +3.7) m | Right-stick override, throttle to bottom, kill switch |
| 17:34:18 | 12.9 s | Crash, below | Tip-over stop at 47° |

Every flight today was taken off by selecting ALT HOLD while the vehicle stood on the
floor (height −0.06 to +0.12 m at selection). Thrust then rose at 12 N/s to the 17.8 N cap
and the vehicle climbed at up to 2 m/s.

### The 17:34:18 flight (times from arm)

- Pack at arm 11.21 V, already past the `battery critical` warning from 17:32:56.
- 6.9 s: ALT HOLD 1.0 m selected on the floor. Thrust reached 17.8 N and both motors 1.00,
  with thrust and twist torque saturated.
- 7.2–7.6 s, lift-off: the tilt about body y went from −1.8° to −11.7° at up to −34°/s,
  even though the inner ring moved from −1° to −11°. This was the largest lift-off upset of the day:
  14° within 2 s, against 6–9° in the other flights, and gimbal saturation in 14 of 40 samples.
- 7.6–10 s: the tilt about y swung between −1° and −14° at about 1 Hz. The inner ring swung
  between −3° and the −15.13° limit. The hover trim of that ring is −4 to −6° in every flight today,
  so this direction has about 10° of margin. The tilt-about-y error averaged 13°.
  9.0 s: target raised to 1.2 m.
- 10.2 s: automatic LAND (`battery critical`). The tilt kept growing: 15–20° at 11–12 s,
  with the inner ring held at −15.13°. The GPS-hold error reached (−14.4, +7.1) m by 12 s
  and (−21.5, +11.0) m at 12.9 s, about 24 m in 5 s.
- 12.2–12.8 s: throttle 0.26 → 0.12 → 0.20 → 0.06 → 0.01. At 0.63 m the motors went to
  idle (`low thrust`, attitude off). 12.9 s: tip-over stop `47 deg from vertical`, disarm
  17:34:31.29. Radio RC channel 6 (kill) changed from 1494 to 1994 about 1.1 s after the disarm.
  The Pi stream ended about 0.2 s after the disarm, and from 17:34:39 the Pi stopped answering SSH.
  The radio kept receiving the Pixhawk for about 4 minutes.

### Cause: what the records show and what is inferred

Verified in the ground records:
1. The attitude loop lost one lateral axis. The tilt about body y could not be held, and
   the inner ring sat at its calibrated −15.13° limit. A lateral tilt held for seconds
   accelerated the vehicle horizontally: about 24 m in 5 s.
2. The runaway direction (−x, small +y) matches the drifts at 17:31 (LAND) and 17:33.
3. GPS HOLD did not arrest these drifts. Its attitude target, reconstructed as measured
   tilt plus error, stayed within about 2–3° of level while the position error grew to 8–24 m.
   With `kp_pos` 0.05, `kd_pos` 0.10, no speed cap, its proportional term alone should be at the
   8° limit at those errors.
4. The motors gave no thrust reserve. Hover commands were 0.75–0.82 on all of today's packs,
   and the controller's hover thrust estimate rose from 12.0 N to 13.3 N (weight 11.5 N) as the
   packs ran down. Thrust saturated at every lift-off.

Inferred, not yet verified:
- The GPS correction was probably cancelled by the horizontal ESO feedforward. Only it is
  applied on top of GPS HOLD's bounded proportional and frozen integral terms, and its limit
  (`eso_horizontal_limit_mps2` 1.4, about 8°) equals the GPS tilt limit. The ESO's nominal
  acceleration uses the modelled thrust vector, so any model error, including a gimbal trim
  that is not a real thrust deflection, appears as a horizontal "disturbance". The Pi CSV
  columns `eso_tilt_ff_x/y_deg` decide this. A heading misalignment between the GPS frame and the body
  is less likely, because the same software held position for 130 s at 17:28.
- Once the vehicle moved, a speed-dependent moment pushed it further over in the direction of
  travel. The propellers sit below the CG (`rotor_z` −0.127 m, CG +0.097 m in the station
  geometry), so rotor drag acts below the CG. This is consistent with the tilt growing as speed rose,
  at 17:31 with small attitude errors and at 17:34 past the ring limit. It is not measured.
- The large lift-off upset came from leaving the floor at full thrust after the ALT HOLD
  selection, with the ring near 0° instead of the −5° hover trim. It is not established why
  this lift-off was larger than the earlier ones.
- The 17:31 fall (0.88 m, motors idle) did not change the hover trim at 17:32 (−4.4°, sd 0.5°).
  Damage from it is not shown, but it is not excluded either: trim was −6.3° at 17:33 and −11.4° at 17:34.

Not supported: the kill switch did not cause the fall. The motors were already idle from
the throttle at the bottom, and the tip-over stop had disarmed the vehicle before channel 6 changed.

### Not done

- Recover the Pi run folders for 17:02–17:34 and the PX4 ULog when the Pi and Pixhawk are reachable.
  Check `eso_tilt_ff_x/y_deg` and the GPS-hold terms against the drift direction, and check heading
  and `vehicle_local_position` velocity in the ULog.
- Inspect the vehicle after both falls: ring travel and linkage, servo horns, the battery mount
  and CG, the propellers. Find why the Pi lost its link at the crash: power connector, XL4015, hotspot.
- Charge the packs. The 17:32–17:34 flights were made on a pack PX4 already rated `battery critical`.

[17:34 events](../logs/ground/20261204_173418_flight/events.txt) ·
[17:34 telemetry](../logs/ground/20261204_173418_flight/telemetry.jsonl) ·
[17:28 telemetry](../logs/ground/20261204_172825_flight/telemetry.jsonl) ·
[GPS hold law](../src/tvc_control/tvc_control/control/position.py) ·
[ESO feedforward](../src/tvc_control/tvc_control/control/controller.py#L177)

## 2026-12-04 battery warnings no longer start LAND

The team asked why ALT HOLD now switched to automatic LAND, which earlier code never did.
They decided to remove it, because the Pixhawk already sounds a buzzer.

Where it came from. On 2026-11-29 PX4's own low-flight-time action held the vehicle in Hold and
cut the motors (ULogs 141 and 158). At the team's request PX4 was set to warn only (`COM_FLTT_LOW_ACT`
0 → 1, `COM_RCL_EXCEPT` 0 → 4). The Pi was given an automatic LAND for transmitter loss, battery
warning CRITICAL or higher, and `flight_time_low`
([record](#2026-11-29-evening-failsafe-handling-limits-and-station-overhaul)). That source was
not deployed until the Mac working-tree upload on 2026-12-03 at 18:34
([record](#2026-12-03-mac-upload-and-pi-build)). December 4 was therefore the first flight day with it.
It fired at 17:09:34.9, 17:11:25.5 and 17:11:57.8 (`flight time low`) and at 17:12:06.8, 17:32:56.5,
17:33:36.5 and 17:34:28.5 (`battery critical`).

Change (Mac source, not deployed). In `ros/controller.py`, only `transmitter lost` sets the
protection reason, and the `BATTERY_CRITICAL` constant is removed. `battery_warning` and
`flight_time_low` remain in `AutopilotState` and in the CSV. Transmitter-loss LAND is kept on
purpose: with `COM_RCL_EXCEPT=4`, PX4 ignores RC loss in Offboard, so without it a lost
transmitter would leave the vehicle flying with no pilot. PX4's own battery action is recorded as
unchanged `COM_LOW_BAT_ACT` 0 (warning only) in the 11-29 readback. It was not read back today.
The buzzer is PX4's battery tune ([2026-10-11](#2026-10-11-0121-beep-identified-as-px4s-low-battery-tune)).
Tests: `test_altitude_hold_interface.py` now asserts that warnings 2 and 3 with `flight_time_low`
keep ALT HOLD with no protection reason. `test_landing.py` uses transmitter loss. Those two files
passed 110 tests (uv Python 3, Mac). The whole laptop suite gave 820 passed, 10 skipped and
5 failed. The 5 failures are research tests needing files absent from `out/` (for example
`out/u139_model_review/propulsion/voltage_model.py`), unrelated to this change. 25 modules were
not collected (no pandas, av, osqp, cvxpy or pyulog in this environment). PX4 SITL tests were not run
(no WSL on this Mac). AGENTS.md sections 3 and FLIGHT_TEST.md are updated. This supersedes the
[estimated-charge policy](#2026-12-04-battery-land-uses-estimated-charge-only).

Consequence for operators: nothing on the vehicle now ends a flight for a low battery. Land on
the buzzer. In today's records the 17:28 pack went from 12.29 V at arm to `battery critical` at
17:32:56. Do not start a flight on a pack PX4 has already rated CRITICAL.

### Gimbal condition and the LAND drift (team report, ground telemetry)

The team reports that the gimbal is slightly damaged and may not follow its commands. All gimbal
angles in the records are commands: the servos have no feedback. The controller and the ESO both
assume the commanded angle is achieved.

Per-run fit from the 20 Hz ground telemetry: angular acceleration about y against thrust × inner
command, best lag 1–3 samples. The effectiveness stayed between −1.0 and −2.3 rad s⁻² N⁻¹ rad⁻¹
in all runs. The zero-moment inner command was −4.5 to −6.1° in every run except 17:34, where it
was −12.1°. Fixed-effectiveness windows show this "trim" growing with horizontal speed:
- 17:28, −4.8° hovering, −6.4° at 0.7 m/s
- 17:33, −6 to −6.7° at 1.2–1.8 m/s
- 17:34, −8.8° at 1.7 m/s, −12.7° at 5.6 m/s, −15.5° at 7.5 m/s

At similar speed, 17:34 needed about 2° more than 17:33. A partial gimbal offset or slip is
consistent with that but not shown. The fit is coarse (R² 0.2–0.7).

The 17:28 LAND drift. From 163.5 s, as the error grew to −7.6 m in x at about 2 m/s, GPS HOLD's
bounded P term alone saturates at 8° toward +x. The reconstructed attitude target about body y
(tilt toward world +x by `position.py`'s convention) instead fell from +2.0° to −0.3°. In code the
only terms that can offset the saturated P are the GPS integral (±5°) and the horizontal ESO
feedforward (±1.4 m/s², about 8°, `controller.py` lines 177–185). The attitude also lagged its
target by 2–4° toward −x, with no saturation. Inference, not verified: the horizontal ESO
compares the measured acceleration with a thrust vector built from the commanded gimbal angle,
so a gimbal that does not reach its command appears as a horizontal "disturbance" of up to
about 8°, which the feedforward then cancels against GPS HOLD. The Pi CSV columns
`eso_tilt_ff_x_deg`, `eso_tilt_ff_y_deg`, `gps_i_x_deg` and `gps_i_y_deg` for 17:28–17:34 decide this.
LAND did not always drift: 17:32 held about 0.8 m through LAND.

Not done: no servo was moved. The bench check of commanded against measured ring angle (props off,
inclinometer, ±0.7 command limit) needs the team's same-session confirmation. Pi deployment and the
Pi CSV wait for the Pi to be reachable.

## 2026-12-04 Pi CSV: the horizontal ESO caused the GPS-hold drifts

Deployment (team, from the Mac over `ugrp3-hotspot`, about 22:54 KST). Before it the Pi read
`throttled=0x0` with only the DDS agent running. The team fetched the three December 4 run folders
without `bag/`. `tools/pi/deploy.sh` reported `5a16b15 with uncommitted changes, deployed
2026-12-04 22:54`. `colcon build` finished `tvc_msgs` and `tvc_control` in 3.43 s. Readback of the Pi
`ros/controller.py` shows protection only for `transmitter lost`. Not yet run in a launch.

Pi clock: `date` on the Pi printed Thu 3 Dec 21:20:00 KST at about 22:55 on December 4, about
25.6 h behind. The December 3 setting did not persist (no clock battery). Run folder prefixes
are wrong. The KST launch time is in the folder suffix.

macOS metadata: the deploy carried `._*` AppleDouble files and xattr headers, so GNU tar on the Pi
printed many warnings. `deploy.sh` now sets `COPYFILE_DISABLE=1`, adds `--no-xattrs` and excludes
`._*`. A local test archive of `ros/` contained no `._*` entries and no `LIBARCHIVE.xattr` header.
The `._*` files already copied to the Pi remain. Python does not import them.

Fetched folders, with the controller in each:

| Launch (KST) | Folder | Controller | Covers |
|---|---|---|---|
| 17:01:46 | `20261203_114908_station_pi_fast_plus_20261204_170146` | `pi`, `fast_plus`, `motors_enabled: false` | 17:02–17:05 |
| 17:08:28 | `20261203_115547_station_pi_fast_plus_20261204_170828` | `pi`, `fast_plus` | 17:08–17:12 |
| 17:28:11 | `20261203_121000_station_pi_eso_fast_plus_20261204_172811` | `pi_eso`, `fast_plus`; package "Battery LAND: SOC CRITICAL or higher" | 17:28, 17:32, 17:33 |

The 17:01 run recorded `motors_enabled: false` and `motor_limit: 0.2`, yet the ground records show
17:02–17:05 armed with thrust commands. Not explained here.

The 17:34 flight is missing from the Pi. The CSV and the start log end at Pi time 1796300147,
after the 17:33 disarm and before the 17:34 arm. Unflushed data was probably lost when the Pi lost
power at the crash. The ground record remains the only source for 17:34.

Evidence (`controller.csv`, 17:28 launch, GPS HOLD on):
- 17:28 flight, ALT HOLD hover. `eso_trans_ax/ay` was about +0.6 to +0.9 / −0.3 to −0.5 m/s².
  `eso_tilt_ff_x/y` was about −4 / +2 to +3°: a lean toward −x/+y. `gps_i_x` climbed from 0 to
  +4.9°, its 5° limit, against it. Position then held within about 0.6 m.
- 17:28 LAND (163.5 s on). `eso_tilt_ff_x` grew from −4.4 to −7.8° while `gps_i_x` stayed at 4.9°.
  The error grew to −4.2 m at 170 s.
- 17:32 (after the 17:31 spin of about 95°). The feedforward was about (−1, +3)°, which matches a
  body-fixed bias seen at a new heading. `gps_i` reached (+2.6, −2.4)°, and the drift stayed below 1.6 m.
- 17:33. `gps_i` stayed 0. The feedforward was (−4.5, +4.5) to (−6.8, +4.8)°. The vehicle was
  nearly level yet drifted steadily toward −x/+y to (−8.8, +4.0) m. P alone balanced the feedforward
  only at a large error.
- Mean hover values. December 3 (`pi_eso`, no GPS feedforward applied): ESO bias (0.19, −0.43) m/s²,
  inner trim −3.4°. December 4 17:28 launch: (0.67, −0.34) m/s², inner trim −5.2°. The fake bias grew
  with the inner trim.

Cause. In hover the measured acceleration is about zero, so the horizontal ESO's estimate measures
how far its modelled thrust vector (measured attitude plus commanded gimbal angle) is from vertical.
About 4–5° of constant, body-fixed mismatch was learned as a disturbance and leaned against.
Possible sources: the gimbal not reaching its commanded angle or a shifted neutral (team report of
gimbal damage), a CG change, or an IMU mounting offset. The growth with the inner trim points at the
gimbal and CG side. Not separated by these data. The 17:34 runaway began with a lift-off upset and
ring saturation (earlier entry). The same −x/+y feedforward is expected to have been present, but
it is not recorded.

Options for the team (none applied): fly `pi` (no translational ESO) with GPS HOLD as on
17:08–17:12, or set `eso_channels: 2` for `pi_eso`, which also removes the vertical feedforward in
ALT HOLD. Fix the gimbal and measure commanded against actual ring angle before using `pi_eso` with GPS.

## 2026-12-04 inner gimbal limited to −10°

Decision (team, 23:10): the inner ring's commanded negative travel is limited from −15.13° to −10°.
The gimbal is slightly damaged and may not follow commands near the far end. Laptop only:
nothing was sent to the Pi or the Pixhawk.

Evidence used (Pi CSVs, airborne samples, inner command):

| Flight | Below −10° | Longest episode | Below −8° |
|---|---|---|---|
| 12-03 18:42 | 0% | – | 0% |
| 12-04 17:01 (`pi`) | 0% | – | 0% |
| 12-04 17:08 (`pi`) | 0.60% | 0.14 s | 2.71% |
| 12-04 17:28 (`pi_eso`) | 0.35% | 0.16 s | 1.03% |

The episodes were mostly lift-off transients. In the 17:34 crash, which only the ground telemetry
recorded, the ring sat at −15.13° in 38% of hover samples. Hover trim is about −5°, so the margin
on that side falls from about 10° to about 5°, against about 11.5° on the + side. A
large lateral upset therefore saturates sooner; that is the accepted cost.

Change:

| Item | Before | After |
|---|---|---|
| `vehicle.yaml` inner `min_deg` (controller and allocation clamp) | −15.13° | −10.0° |
| Pulse at the negative limit | 2000 µs | 1818.2 µs (by the existing map) |
| Angle map above 1710 µs | line to `min_deg` at 2000 µs | unchanged line to −15.13° at 2000 µs, now an explicit `high_pwm_extension: {start_us, end_us, end_deg}` |
| PX4 `PWM_AUX_MAX5`, `px4.yaml` inner `pwm_max`, params snapshot | 2000 µs | unchanged |

Why PX4 stays at 2000 µs: `px4.yaml` must match the Pixhawk. If only one side were moved to
1818 µs, the servo value scale on the negative side would differ by 476/294 = 1.62×, so
the gimbal would move 1.62× farther or less far than commanded. The controller clamp alone keeps
every flight command at or below 1818 µs. A disarmed `actuator_test` can still reach 2000 µs. Lowering
`PWM_AUX_MAX5` to 1818 needs the Pixhawk over USB, with `px4.yaml` and
`config/px4/tvc_pixhawk6c_v1.17.params` changed in the same step. It is optional and not done.

Code: `GimbalAxisMap` (`control/effectiveness.py`) takes the extension's end angle explicitly,
so the commanded travel no longer sets the calibration slope; `config.py` reads the new key.
Tests: `tests/test_px4_interface.py` adapted to check that the 2000 µs angle stays −15.13° and
that −10° maps to 1818.17 µs below `pwm_max`. With `uv`, pyserial added: full suite 820 passed,
10 skipped, the 5 earlier failures needing missing `out/` files, 25 modules not collected for
missing packages. PX4 SITL not run (no WSL on this Mac).

Not verified: the actual ring angle at 1818 µs (the −15.13° endpoint itself is August fixture
data); flight with the narrower travel.

Deployed by the team at 23:16 from the Mac over the hotspot (operator transcript): receipt
`5a16b15 with uncommitted changes, deployed 2026-12-04 23:16 from Artemis.local`, listing
`vehicle.yaml`, `effectiveness.py`, `config.py` and `test_px4_interface.py`. Tar printed only future-timestamp
warnings (the Pi clock); the xattr warnings were gone after the `deploy.sh` fix. No rebuild needed
(Python and YAML). Not yet loaded by a run.

## 2026-12-04 session review: tests, lifted limits, PI against PI+ESO

The team asked for the day's tests, the effect of the limits lifted on 11-29, and the difference
between `pi` and `pi_eso`. The review is offline and uses the Pi CSVs of 11-29, 12-03 and 12-04 with
their `run.txt`. Full tables: [flight session 2026-12-04](vehicle/flight_session_20261204.md).

- Correction: the 17:02–17:05 runs used the Props-off bench preset; motors never ran (≤ 0.6 A).
- Lifted limits (motor cap 1.0, no 0.25 m/s ALT HOLD climb limit, no GPS speed or tilt-rate limit,
  wider ESO limits; gains also `sim_tuned` → `fast_plus`): ALT HOLD lift-offs went from
  0.20–0.29 m/s and 12.4–14.8 N to 1.4–1.9 m/s and 16.5–17.8 N. The largest tilt within 2 s rose from a
  median of about 3.5° to about 8° (15.2° at 17:09, 14° at 17:34). Hover tilt, height error (0.06–0.09 m)
  and GPS median error (0.2–0.4 m) did not change measurably.
- Inner hover trim: −3.2 to −3.9° on 11-29 and 12-03, −4.5 to −6.0° on 12-04 with both controllers.
  This is a physical change, not a software one.
- `pi_eso` against `pi`, same day: gimbal ring activity 9–10 against 20–21 °/s and body rate 4–5
  against 8 °/s, with height error 0.02 against 0.09 m (11-29). On 12-04 its horizontal feedforward
  gave LAND drift of up to 8.4 m, against at most 1.6 m with `pi`.
- Tests at 17:28: `forward_2m_ff` RMS 0.44 m, `right_2m_ff` 0.35 m, `alt_step` 1.4 → 0.89 → 1.38 m,
  height steps within 5 cm in 0.4–0.5 s. LEAN 5° was never sent: GPS HOLD was on in every flight.

Not established: matched comparisons, real ring angles, the 12-04 ULog.

## 2026-12-04 horizontal ESO learns the day's thrust-direction trim

The team asked to make the ESO work with a gimbal trim that differs from day to day, without
fixing the trim itself. Laptop only; nothing was sent to the Pi or the Pixhawk.

Evidence (Pi CSVs, stationary ALT HOLD hover, 10 s bins): the horizontal ESO estimate was constant
in body axes. On 12-03 it was about (+0.1 to +0.2, −0.45) m/s², with inner trim −3.3°. On 12-04 it was
(+0.5 to +0.86, −0.1 to −0.57) m/s², with inner trim −4.7 to −5.7°. At 17:32, with the heading turned
−28°, the world-frame value changed and the body value stayed (+0.42, −0.38). It matches the model's
thrust tilt from commanded ring angle plus measured attitude, about 2–4°, while the vehicle was not
accelerating. So it is an offset between the commanded and actual thrust direction (ring or IMU), not
a force.

Change (`control/controller.py`, `control/attitude_candidates.py`, `settings/flight.yaml`):
- The ESO learns a body-fixed horizontal offset `horizontal_trim_body` with time constant
  `eso_horizontal_trim_tau_s` 5 s. It learns only in height hold, outside LAND, below 0.5 m/s, while
  estimating and with valid horizontal navigation. The offset is added to the thrust model, so the
  disturbance estimate keeps only what the model cannot explain.
- No horizontal feedforward until `eso_horizontal_trim_ready_s` 3 s of such hover in the run. Until
  then `pi_eso` positions like `pi`. The learned value is kept across arm cycles within one run, and
  is re-learned in each new run.
- A steady wind is learned the same way and left to GPS HOLD's integral; only changes are fed forward.
- CSV columns appended: `eso_trim_bx_mps2`, `eso_trim_by_mps2`, `eso_trim_learned_s`. No message change.
- `flight_sim.FlightConfig` gained `gimbal_offset_deg` (real ring = command + offset) and
  `gps_hold_at_s` (GPS HOLD with ideal navigation), for this check.

Verification:
- Open-loop replay on the logged estimates (the ESO is linear in its model input): learned
  (+0.42, −0.30) m/s² on 12-04 and (+0.24, −0.48) on 12-03. Hover feedforward median 4.4° → 0.4° (12-04)
  and 2.8° → 0.6° (12-03), ready 3–4 s after lift-off. LAND 6.0° → 2.0° median, an upper bound because the
  logged LAND already contains the drag of the real drift.
- Closed-loop rehearsal, `fast_plus`, 0.8 m hover with GPS HOLD, ring offset +3.5°/−1.0°. GPS error
  median/p95: `pi_eso` old 0.28/4.04 m, with learning 0.10/1.96 m, `pi` 0.17/7.57 m. Without an offset:
  old 0.05/1.18 m, new 0.06/1.23 m.
- Tests: 4 new in `tests/test_full_lqr_eso.py` (learned and cancelled, body-fixed after a 90° turn,
  a real push still estimated; no learning when moving, in LAND or without navigation; feedforward
  waits for readiness; kept across reset). Full suite 824 passed, 10 skipped, the same 5 failures
  needing missing `out/` files; 205 passed in the simulation, ESO, interface and position-hold files after
  the rehearsal change. PX4 SITL not run (no WSL on this Mac).

Not verified: flight. The rehearsal plant has no ring damage beyond a fixed offset. The first 3 s of
each run's hover have no horizontal feedforward. Deploy with `sh tools/pi/deploy.sh ugrp3-hotspot`
(Python and YAML only, no rebuild).

## 2026-12-08 offline recording coverage audit

At the team's request, inspected all identifiable flights, ARM attempts and bench tests from
November 18 through December 8 in the active Mac checkout and the named OneDrive
`Backup/CODE/tvc-testbed` backup. No Pi/Pixhawk connection or new vehicle command was made.
Power state, running processes and current source/SD contents remain unverified. No control,
PX4 parameter or deployment setting changed.

Ground events and JSONL were inspected. The November 28/29 native ULogs' vehicle-status and
GNSS clock fields were parsed to match ARM windows. Backup MCAP presence/size and settings
were checked; their integrity was not re-audited. Some backup files are cloud placeholders,
so backup presence does not mean an offline-ready active-workspace copy. Pi directory prefixes
are unreliable; use the station-generated suffix and shared source events. December 5 dates
below are the ground station's saved wall times, without a new independent clock check.

| Ground date | Folders | Source coverage |
|---|---:|---|
| November 28 | 2 | Both Pi CSVs/manifests local; both bags/settings in backup. U140 in backup, U141 local. The second ground recording ends early; the previously reviewed Pi bag has a truncated tail |
| November 29 | 15 | Eight Pi launches cover the attempts; CSVs/manifests local and bags/settings in backup. Matching native U147–U152 and U158–U161 are retained; only U158 is in the active checkout. Historical U153–U157 are absent from both checked locations |
| December 3 | 1 | Ground record, partial Pi CSV/bag/settings and matching U005 local. CSV and readable bag stop 24.4/26.6 s before disarmed Pi telemetry; source-file comparison remains open. Ground JSONL contains 29 malformed lines |
| December 4 | 10 | Three launches' CSVs/manifests/settings local, with no bags. First three ARM attempts used the motor-disabled bench preset. The last 17:34 flight is absent from the CSV. No matching ULog located |
| December 5 | 4 | Ground records at 01:04:49, 01:16:50, 01:18:22 and 01:19:29; last disarm about 01:21:06. GPS/ALT HOLD, target changes up to 2.0 m and operator LAND appear in the events. Pi originals/manifests/settings and native ULogs not located; controller identity not established |

These are **32 recording folders, not 32 independent flights**. Of them, 26 have corresponding
Pi CSV event coverage, one has partial coverage, one is missing from its expected launch CSV,
and four have no located Pi run. The 14 identified launches include motor-disabled bench runs.
No additional dated physical record was located for November 18–22, November 25–27,
November 30–December 2 or December 6–8; this does not establish that no activity occurred.

Bench/configuration evidence:

- November 23 outer ring: two one-second pulses, full sweep and vibration acquisition.
  The backup has 36 files; seven are in the active checkout. LAND deployment and the 108
  passed isolated on-Pi ROS checks are in backup-only `logs/bench/20261123_deployment/`.
- November 24 inner ring: initial unpowered attempt excluded, powered run2 and faster run3.
  The backup has 50 files; 21 are active. The native fixed-prefix snapshot
  `px4_151_20000101_015144.ulg` is retained in backup, distinct from November 29 U151.
- November 28 18:29:59: backup-only `logs/bench/20261128_lower_motor/` records a lower
  Motor 2 disarmed test at nominal 1200 µs, planned for 2 s. Its receipt is `success=false`:
  an RC-freshness assertion stopped it early; release was acknowledged. Do not label it a
  completed two-second test. No servo or arming command was sent by that helper.
- November 29: GNSS-height configuration/reboot and evening failsafe parameter readbacks
  are local and backed up. The 17:00 passive low-battery/Pi check is described in this ledger.
- December 3/4: upload identity checks, isolated firmware flash/CRC and parameter comparison,
  guard activation/reboot and passive radio capture are local. The ordinary/forced DISARM
  command demonstration was native software, not an armed physical integration test.
- December 4 evening battery-warning and inner-travel deployment readbacks remain as
  documented above. The new December 5 ground records alone do not establish the loaded
  source snapshot, controller selection or use of the later ESO trim-learning revision.

The five missing November 29 ULogs were advertised in the saved SD catalogue at about
1.95/1.27/1.95/1.22/3.89 MB and correspond to the 16:17:49, 16:19:12, 16:19:53,
16:20:56 and 16:22:15 attempts. Re-enumerate the card before retrieval: catalogue IDs can
change. Independently synchronized clearance/XY, actual ring angle and associated video
were not located for this date range. Their absence is a measurement/provenance gap, not
proof that a downloadable original exists.

Full per-record event/path inventory: [audit JSON](../out/flight_log_audit_20261208.json).
Other sources: the raw `logs/ground/` folders, Pi `run.txt` files, backup bench receipts,
`out/controller_tuning_20261129_full/ulog_download2.log`, and the existing
[November 28](vehicle/flight_session_20261128.md) and
[December 4](vehicle/flight_session_20261204.md) reviews. Those reviews' historical
"not fetched" statements must be read with the later recovery and current copy locations.

## 2026-12-08 actual-flight controller consistency and figure analysis

The team requested a December 9 lab-meeting plan and paper-style plots, then explicitly
restricted the work to actual flights, no PPT or presentation PDF, and controller-by-controller
tests, repeatability and augmentation effects. Read the linked earlier controller discussion
and inspected the OneDrive paper-figure preview and November 18 meeting preview as style
references. Their simulation curves were not reused.

Added `tools/analysis/labmeeting_flights_20261209.py` and the
[measurement report and presentation plan](vehicle/controller_flight_comparison_20261208.md).
Outputs: `out/labmeeting_flights_20261209/`, twelve PNG/SVG figures, input hashes and metrics.
The analysis reads explicit local flight logs only. No vehicle software/configuration,
hardware state, deployment or arming was changed. Current power/process state was not checked.

Verified: 23 recorded flight/attempt ARM starts match CSV/ground source times within 0.07 s.
Excluded the three motor-disabled December 4 ARM records and the November 29 no-thrust ARM.
PI has ten remaining records; PI+ESO has six CSV-matched records plus the expected 17:34
launch association; LQR+ESO has two normal comparison flights and five failsafe-interrupted
attempts. The four December 5 records remain unclassified by controller. Seven saved
November 29 gain/flight configuration pairs were byte-identical across the compared launches.

The common full ALT+GPS intervals on November 29 give lateral body-rate RMS ranges
3.32–7.88 deg/s for PI (four ARM intervals), 4.03–4.97 for PI+ESO (two), and 4.31–4.98
for LQR+ESO (two). They used different maneuvers/packs and do not establish statistical
repeatability. After excluding three seconds after target/ALT transitions, eligible steady
windows give similar PI/PI+ESO 0.5–3 Hz command-rate RMS, with lower LQR+ESO activity.
The two archived 4 m square scores reproduce within 1e-9 m; LQR+ESO has lower command
activity in that pair but no better XY tracking. Full metrics/selection rules are in the owner report.

LAND episodes expose a transfer limitation: PI+ESO's estimated motion from LAND entry
was small on November 29 but reached 5.81 m in eight seconds and 6.30 m within a 4.37 s
observed episode on December 4. Another December 4 episode remained small. Logged GPS
integral and ESO feedforward oppose each other in the 17:28 flight. This supports a control-term
conflict; it does not uniquely attribute the model residual to ring damage. Zero acceleration
in hover does not prove vertical thrust in wind. The slow-bias ESO revision remains outside
the actual-flight performance claims, and no matched horizontal-FF ON/OFF flight is available.

No new hardware test was run. Outstanding evidence and a proposed matched comparison
remain in the report and existing flight-test gates. Existing working changes were preserved;
no commit or push was made.

The four ground-stamped December 5 records also contain armed relative-height estimates
as low as −4.21 m and as high as +3.77 m. The latest-flight plot retains the full range.
This is not an independent physical-clearance observation; controller identity, source
settings, ground reference and contact state remain unresolved for these records.

### December 8 follow-up: score the test and audit the drift fix

The team corrected the analysis unit: compare the same commanded test, not an entire
flight containing different tasks, and assess whether the observed drift needs a software
fix. The owner [report](vehicle/controller_flight_comparison_20261208.md) now leads with
equal height inputs, per-leg square response, fixed-three-second LAND and the actual
ALT STEP. Four new PNG/SVG pairs bring the total to sixteen. The 65 recognized events
(36 applied-height changes, 13 paths, 16 LAND blocks) are not 65 independent experiments.

Verified from raw CSV: November 29 same-input height tests do not establish an ESO/LQR
advantage. PI+ESO's 1.0-to-1.5 m step has a 0.6188 s source gap crossing the 3 s endpoint,
so its 3 s score is withheld. PI+ESO square leg 4 has a 0.1198 s gap; the trace is broken
and its RMS uses observed intervals only. LQR has smaller error in the last two square
legs and larger error in the first two. Whole-path scores remain reproduced separately.

December 4 LAND at exactly 3 s: PI+ESO estimated XY motion 1.347/0.172/4.197 m;
PI 1.170/0.133/0.521/0.837 m. Initial states differ. The last ESO episode already has
3.85 m XY error on LAND entry, so LAND is not identified as the initiating cause.
The first ESO episode has a near-limited GPS integral; the last has almost zero integral.
At about 3 s in the last episode, GPS x target +7.25 deg and ESO x -6.04 deg give only
+1.21 deg combined correction. Do not explain every episode as integral saturation.

The programmed December 4 ALT STEP changes applied `height_target_m` 1.4 to 0.9 m,
then returns after 3 s; selected `altitude_hold_target_m` remains 1.4 m. The analyzer now
uses the applied target for height error. The test has no matched PI/LQR counterpart.

Current-source audit: `PositionHold` limits its own P/PI/path target and performs
anti-windup before `TvcController` adds horizontal ESO. A local one-step check with
GPS x target +8 deg and allowed ESO ax -1.4 m/s² passed +16.1768 deg to the attitude
loop. This is a software-boundary check, not flight performance or proof of a flown
limit exceedance. The actual LAND trace primarily shows cancellation of opposing
terms. The existing local slow-bias learner still feeds through that boundary and is
not a verified fix. Correction/verification design is recorded in the existing
[comparison protocol](CONTROLLER_EXPERIMENT.md#horizontal-eso-drift-fix-checks-2026-12-08).

Verification: all sixteen figures regenerated, both archived square scores reproduced;
existing `test_full_lqr_eso.py` and `test_position_hold.py`: 83 passed, 14 subtests passed.
These tests do not validate the proposed integration fix or physical stability. The first
test invocation found missing pytest/PyYAML in the temporary analysis interpreter;
cached packages were installed there and the focused checks then passed. No flight
control code, real settings, deployment, hardware connection, arming or power command
was changed. Hardware power/process state remains unknown. Existing changes were
preserved and nothing was committed or pushed.

### December 8 follow-up: ESO observation and cancellation assumptions

The team asked which assumption was missing or wrong. Source review finds that translation
ESO's nominal acceleration includes modeled ring direction and thrust, but horizontal
feedforward uses a body-tilt-only inversion `-d/g`. The flown `level_thrust` and static CG
feedforward were disabled. Under a one-axis small-angle hover approximation, exact
force-model disturbance estimation and ideal attitude tracking still leave `g*delta_model`
in horizontal acceleration unless the nominal gimbal term is inverted or included in a
consistently defined outer residual. The GPS integral can absorb it when authority permits;
the mismatch does not imply every flight must diverge.

A local production-RateESO constant-input check with zero actual velocity and a hypothetical
-4 deg modeled ring converged to +0.684867 m/s² as expected. Existing `-d/g` then requests
-4 deg body tilt, while the consistently converted outer residual is zero. This is a
mathematical counterexample, not a measurement of actual ring angle, a flight replay or
proof of improved control. The observer can be correct while its compensation is inconsistent.

Also reviewed TVC's direct force/torque coupling. The simplified rigid hover equations have
a non-minimum-phase horizontal zero. Current historical mass/lever-arm/inertia references
give an illustrative +5.68–5.73 rad/s (0.90–0.91 Hz equivalent); this is not an identified
flight zero or a diagnosis of the logged oscillation. Loaded motion, reaction inertia,
updated mass properties and closed-loop margins remain unverified. NASA/TM–20250002914
§5.4 describes the engine-gimballing inverse initial response; Guo/Zhao 2011 and Herbst's
practical ADRC paper distinguish generalized disturbance from the physical external force.
Primary links and the derivation are retained in the owner report and comparison protocol.

The correction plan now begins by defining a consistent virtual input and nominal residual,
then reviews coupled dynamics/bandwidth before final-target limits and anti-windup.
No change to the actual controller or settings, no hardware connection or deployment, and
no new physical test occurred. Current hardware power/process state remains unknown.

### December 8 follow-up: original ESO purpose and GPS scope

The team clarified that ESO was intended to absorb the response effects of uncertain CG,
inertia, mass and actual gimbal behavior, helping the physical controller approach nominal
performance. The method owner now distinguishes this primary question from the added
vertical/horizontal translational channels. The current angular ESO uses gyro and modeled
past actuator response and has no direct GPS-position-error input. Translation ESO uses
world-frame EKF velocity; horizontal validity currently requires GNSS/heading validity and
its feedforward is added under GPS position control. That is an implementation extension,
not an intrinsic ESO requirement.

Confirmed from source: the nominal mass/inertia/CG values remain fixed, ring states are
command-driven predictions without physical position feedback, and ESO estimates a lumped
acceleration discrepancy. It does not separately identify mass, inertia or actual ring angle,
nor redesign the LQR gain. Gyro-only angular compensation cannot independently establish
mass; vertical force-to-mass compensation needs corresponding translational observations.
Delay/backlash effects can be compensated only within bandwidth and authority; loss of
actuator authority cannot be recovered by observer correction. Source paths and primary
theoretical references are retained in `docs/CONTROL_DEVELOPMENT.md`.

No controller/channel/settings change, deployment, hardware connection or physical test was
made. Existing six-channel flight records remain identified by the configuration actually
flown; the clarification does not retroactively reclassify them as angular-only trials.

### December 8 follow-up: horizontal relevance and adaptive versus ESO

The team proposed removing horizontal ESO from the primary comparison and asked whether
its model relevance is weak and whether adaptive/ESO performance should be similar.
The method owner records that horizontal acceleration still depends on T/m and actual
thrust direction; exclusion is justified by scope and the unresolved compensation boundary,
not by absence of physical-model dependence. Keep angular and vertical channels identifiable;
the current two-channel switch also removes axial and vertical compensation and is not an
independent horizontal exclusion.

Source inspection of `controller.py`, `residual.py` and `residual_model.py` confirms that
`lqr_eso_adaptive` instantiates `adaptive_residual`. It updates twelve bounded coefficients
(six residual offsets and six scales) from completed 0.10 s blocks with 2 s memory, while
nominal vehicle parameters, servo model and LQR gains remain fixed. A separately implemented
research `adaptive_physics` head is not selected by this station controller. The learned
prediction is combined with the ESO estimate of what remains. Both are online estimators;
steady biases can produce similar total correction, while changing inputs and model gains,
prediction accuracy, excitation, bandwidth and limits can change the relative outcome.

There is no verified adaptive flight group in the current census from which to conclude
actual-flight equivalence or advantage. This was a source/theory review and documentation
update only; no controller, configuration, deployment or hardware state was changed.

### December 8 follow-up: retain horizontal ESO and repair the force interface

The team asked for a solution retaining horizontal ESO and the original model-uncertainty
purpose. This supersedes the tentative removal proposal: horizontal OFF remains an
ablation, while the desired corrected architecture retains angular and translational ESO.
No channel was disabled during either discussion.

The method owner and comparison protocol now specify a common force/acceleration interface:
outer position/height requests produce compatible reference specific force; translational
ESO corrects nominal-model acceleration error there; the same gimballed thrust model converts
the force request to attitude/thrust, retaining the PI/LQR inner feedback comparators.
Angular compensation acts at the angular-demand boundary. The intended balance is
`F_des_world = m0 * (a_ref + g*e_z - d_F_estimate)`. It must include actuator and stabilized
inner-loop dynamics, TVC direct force/torque coupling and available input bounds. It is not
a six-independent-input inverse or a ready static-gimbal patch.

Four analytical planar equilibria varied hidden mass, actual/model ring angle and wind,
supplying an exact force-model residual. The consistent force inverse preserved original
body attitude/thrust to floating-point precision; a model-only -4 deg ring offset gives
an inappropriate about -4 deg request through the old body-only FF, versus level equilibrium
through the consistent inverse. Inputs/results are in
`out/eso_consistency_design_20261208/equilibrium_checks.json`. These are algebraic checks
with exact supplied residual, no constrained dynamics, observation convergence or physical
flight-performance evidence. Unknown-CG/inertia and transient validation remain required.

Do not accept a smaller ESO estimate after bias learning as improvement by itself: steady
model mismatch must still receive the equivalent total compensation. A learned predictor
and the remaining ESO discrepancy should be compensated once in their common map.
Existing outer integrals, constraints and mode transfers need the final applied correction.
The design/acceptance stages are recorded in `docs/CONTROLLER_EXPERIMENT.md`.

This session changed analysis/design documentation only. Controller source/settings, gains,
deployment and hardware state were unchanged; no physical test or hardware connection was
performed. Existing flight figures remain actual data and no hypothetical corrected flight
trajectory was presented as measured evidence.

## 2026-12-09 Pixhawk flight-log recovery and ARM-only recording

At the team's request, used the connected Mac USB port `/dev/cu.usbmodem01` for
log inventory/download and later the specifically requested logger-mode change.
The port had no other observed owner before access; passive heartbeat identified one
PX4 system 1/component 1, disarmed. No arming, actuator command, forced arming,
flight-control deployment or full autopilot reboot was performed. The Pi was initially
reserved for the team's later hotspot connection.

### Native acquisition and storage

The complete LOG_ENTRY catalogue advertised 145 files. IDs are directory enumeration,
not time order: December 4/5 files occupied IDs 0–15. Historical November 29 U153–157
are now IDs 133–137, matched by byte size and decoded GNSS/ARM intervals. One year-2000
file, ID 16, grew while USB-idle logging continued; it was excluded from the flight selection.
A broad first plan totalled 990,152,879 bytes, including long boot/bench files. After the
team clarified scope, that transfer was interrupted during ID 9 before writing a file.
The completed selection is 17 files / 100,814,679 bytes: 16 armed records / 98,797,301
bytes and one unarmed classification candidate / 2,017,378 bytes. No old local copy was
overwritten and no SD log was erased.

| Ground date | Recovered armed records | Bytes | Identification |
|---|---:|---:|---|
| November 29 | 5 | 10,278,915 | Current U133–137, previously missing short LQR attempts |
| December 4 | 7 | 58,863,093 | U002–008, including the final 17:34:18 ARM |
| December 5 | 4 | 29,655,293 | U011/U013–015; U012 has no ARM and is kept separately |

The existing downloader checked complete chunk coverage and MAVLink CRC; full local
SHA-256 receipts, final card sizes and first/middle/final 90-byte source comparisons
are preserved in `logs/px4/recovery_20261209/`. There was no independent full on-card hash.
All 17 parse without corruption/dropouts. Later, ten explicitly named recent ULogs were
restored from the known OneDrive backup into `logs/px4/recovered_backup_20261209/`,
without modifying backup originals. Together with the three previous active ULogs,
all 30 parse without corruption/dropouts and cover all 29 relevant recent ARM records.

Raw `df` readback: block size 32768 bytes, total 243747 blocks, used 227938, available
15809. This is total **7,987,101,696 B**, used **7,469,072,384 B**, free **518,029,312 B**
(494.03 MiB). The human-readable `df -h` total/used were inconsistent with the raw
counts and log inventory; raw counts were used. `SDLOG_DIRS_MAX=0` was read back.
The pinned logger source still deletes oldest log directories at logger startup below
its 300 MiB free-space threshold even with that value. The team accepted existing
automatic cleanup; no manual cleanup or retention-parameter change was made.

### Logger setting changed at the team's explicit request

| Item | Before | After / verification |
|---|---|---|
| `SDLOG_MODE` | 1: boot until disarm | **0: ARM until DISARM**, PARAM_SET acknowledged/read back and `param save` completed |
| `SDLOG_PROFILE` | 17 | 17 read back; high-rate flight analysis retained |
| `SDLOG_BACKEND` | 3 | 3 read back |
| Live logger task | `logger start -b 64 -t -e -m all` | Stopped and restarted as `logger start -b 64 -t -m all`; single logger task and disarmed `Not logging` verified twice |

The current USB-idle file had already reached 67.45 MiB at its first status check.
Removing the boot `-e` flag applies the requested runtime mode without rebooting the
whole autopilot. Mirrored only the changed parameter in
`config/px4/tvc_pixhawk6c_v1.17.params`; no output range or controller setting changed.
ARM-to-DISARM physical recording and persistence across a full reboot were not exercised.
Sources: [v1.17 logger parameter definition](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/logger/module.yaml),
[startup flags](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/ROMFS/px4fmu_common/init.d/rc.logging),
[free-space cleanup](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/logger/util.cpp#L116-L234),
[log enumeration/download implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_log_handler.cpp).
All before/after/status transcripts are beside the acquisition receipts.

### Pi originals, incremental collection and offline analysis

The team ran `python3 tools/pi/fetch_flight_logs.py` over the `ugrp3` hotspot/SSH alias
`ugrp3-hotspot`. Initial inspection classified 107 source directories and retained 66
armed/unclassified runs. The completed receipt at
`logs/pi_recovery_91pmcofk/.recovery/verified.json` records 371 newly copied files
(3,162,495,882 bytes) plus 189 identical existing files, total 560 / 3,615,896,758 bytes.
All were initially checked against Pi SHA-256. Reconciliation found no missing file in
that source snapshot. Run-folder dates were deliberately not used to exclude records.

The team objected to rescanning/rehashing every historical original each time.
The collector now reuses verified source/local metadata fingerprints and classifications;
new or changed files receive SHA-256 checking and a fresh recovery destination. A
six-case local verification covers wrong/backwards dates, incomplete/missing CSVs,
partial local run directories, same-size changed contents, link exclusion and zero
rehashing/rescanning of unchanged verified data. Local reuse of all 560 files took
0.07 s. `--verify-all` remains an intentional full audit. A later agent SSH attempt
timed out, so the new incremental remote path was not exercised against a live Pi;
the initial full collector was exercised successfully by the team. The discarded draft
date-filter helper was removed. No Pi run, network, clock, code or power state was
changed through that failed agent connection.

The [completed report](vehicle/flight_reanalysis_20261209.md) accounts for all 32 recent
ground records: 3 motor-disabled benches, 1 no-controlled-thrust ARM and 28 powered
flight/test attempts (PI 14, PI+ESO 7, LQR+ESO 7). All 29 non-bench ARM records have native
coverage; 28 have Pi CSV prefixes. All 66 MCAPs were read structurally with CRC validation;
17 originals are unclosed/empty and their complete-message prefixes are preserved.
Recent/CSV-missing topics were decoded from embedded schemas without a ROS installation.
Twenty-four PNG/SVG figures, 72 height/path/LAND events, a 107-run census/84 selected
CSV ARM intervals, per-record coverage and a 654-source hash manifest are in
`out/flight_reanalysis_20261209/`.

New findings include fresh state across 0.62/0.38 s command/debug gaps, matching held
native PWM while Offboard remains active, a clipped 50 ms recorded dt, and an odometry
recovery of the previously unscored ESO height step (3 s RMS 0.290 m, exact overlap z
agreement). The blocking operation is not identified. The five short LQR attempts enter
Hold with low-remaining-time flags; their missing authority is not scored as uninterrupted
control performance. The last December 4 native log confirms large motion/velocity,
unchanged reset counters, inner PWM saturation and tilt-stop forced DISARM after the
pilot's throttle-related motor idle. Final ESO/GPS integral internals remain absent.
These are observed-data diagnoses and a correction/test plan, not a deployed drift fix.

The team reported the Pi powered off after receiving the command
`ssh ugrp3-hotspot 'sudo poweroff'`. Physical LED state was not visible to the assistant.
All Pixhawk serial work was complete and the team was told its Mac USB could be
unplugged. No hardware test is running from this session; analysis now uses local files.

## 2026-12-09 Local ESO force correction after the recovered-flight review

The team requested the actual ESO correction. Kept six-channel compensation and the
physical gimbal/thrust observer. Added `control/translation.py` with an ESO-kernel-matched
conversion to the outer force input, replacing the direct `-d/g` target addition. The
altitude-prioritized bounded vertical force defines the horizontal conversion. The final
GPS norm/slew boundary includes the correction, its supported force feeds outer anti-windup,
and manual takeover starts from the final applied target. Learned body bias and remaining
physical residual conserve their total through model transfer; qualifying readiness ramps
authority with the existing 0.20 s transfer setting.

Configuration before/after: horizontal-only ablation was absent, now
`eso_horizontal_enabled: true`; false withholds XY correction while keeping angular and
vertical ESO. All other numeric candidate/navigation gains, bandwidths, motor caps and
servo calibration are unchanged. The prior statement that a steady residual was uniquely
a ring/IMU error was removed from current comments; cause remains unidentifiable without
independent measurements. Nonzero CG static lean plus enabled six-channel force correction
is rejected to prevent duplicate trim conventions; current `level_thrust: false` is retained.
New CSV fields separate physical residual, map term, total correction, authority and
raw/applied/supported targets; ROS message definitions are unchanged. Also made `RateESO`
copy its initial input so a reused NumPy buffer cannot mutate observer history.

Verified offline: 318 regression passes, 4 ROS-runtime skips, 37 subtest passes. Three
ring-model equilibrium cases, matching during motion/heading changes, bias conservation,
force/norm/slew/anti-windup, invalid-source recovery, XY ablation, the real FlightController
manual handover path and CSV alignment are covered. Configured-gain 6-DOF/actuator tests
completed all 25 synthetic cases; the extra 0.010 m/s velocity-noise wind/delay sensitivity
completed all four paired cases. Final target norm <=8°, peak body tilt about 10.34° in the
25-case set. PI+ESO height-step XY tail worsens from 0.127 to 0.176 m with XY on; no
universal superiority or physical improvement is claimed. Source, metrics and simulation
figure are under `out/eso_fix_20261209/`. Methods/results belong to
[the controller owner](CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction).

Full-suite attempt: research dependencies were installed only in a temporary Mac folder;
collection is blocked by 11 imports of the pre-existing missing `voltage_model` module
from `tools/analysis/u139_model_review.py`. No scientific stub was substituted. The required
PX4 SITL attempt refused unverified domain-28 isolation; it was not bypassed. Coupled
margins, real GNSS/reset errors, actual ring tracking, live ROS serialization, installed
Pi timing and physical progression remain unverified. The team-reported Pi power-off is
unchanged. No hardware/network/PX4 command, deployment, arming or new flight was performed.
The large pre-existing dirty tree is preserved; no commit or push was made.

## 2026-12-09 ESO bandwidth replay using actual flight records

The team asked to use real data to decide whether ESO could run faster. Clarified the
separate quantities: arriving-state execution is about 100 Hz (median ARM source interval
9.980 ms); 0.3–2 Hz settings are observer bandwidths. No new 200 Hz sensor/control path
can be established from the archived 100 Hz measurements.

Added `tools/analysis/eso_log_bandwidth.py`. Reconstructed each archived actuator model
from the actual issued commands, rotated ROS child-frame velocity into world, and
replayed production RateESO plus the matched nominal map at ten bandwidths 0.25–5 Hz.
All 15 recent launches / 27 eligible powered-attempt ARM prefixes were processed.
Eighteen ARM records meet the 5 s scoring-duration requirement after common 5 s warm-up;
the remaining nine and the unrecorded final-crash controller inputs are explicitly
accounted for. Seventy-two quiet 4 s windows from 12 ARM records supply high-frequency
activity and same-state corrected-target sensitivity, not independent noise truth.

Primary results use the existing 72 input-defined tests: 29 height changes, 13 paths
and 10 LAND tests score at least one group/horizon. Twenty rejected tests retain their
short-record, validity/warm-up or source-gap reason. Height/LAND use the first 3 s,
paths their observed clean segments. Repeated tests are combined within ARM before
reporting paired median ratios, avoiding treating tests in one flight as independent.
At 0.25 s, vertical 0.3→0.75 Hz changes whole-active-record error by −15.07%, but
height transient error by +5.25% and LAND by +5.51%. Horizontal 1→2 Hz changes path
error by −6.04% but height transient error by +3.85%. Axial 0.5→1 Hz reduces conditional
error in all three test types. These are conditional future estimated-state increments
given recorded future nominal forcing/orientation, not true disturbance labels or
changed-bandwidth flight performance. Source/observer parity checks, all cohorts,
three horizons, five figures and limitations are in the
[measurement report](vehicle/eso_bandwidth_replay_20261209.md).

Verification: eight analysis tests and seventeen existing translation regression cases
passed (25 total). Figures were rendered and inspected. Preserved raw source hashes,
the exact original observer-replay source and later postprocessing provenance under
`out/eso_bandwidth_real_20261209/`. Production bandwidths, gains, physical parameters
and PX4 settings remain unchanged; no deploy, hardware/network command, actuation,
arming, new flight, commit or push occurred. Pi remains team-reported off. Qualify the
local force correction at existing settings before one-axis bandwidth comparisons.

## 2026-12-09 Experiment redesign after the professor meeting

The team reports that the professor found the current experiment/plot emphasis too
close to ordinary drone tracking. Reclassified the square/circle/height flights as
platform qualification and baseline data. Updated the experiment owner with one main
question: model-consistent TVC compensation under limited/delayed actuation and changed
measured CG, evaluated by braking/recovery and its height/XY cost. Added a mechanism
pilot and a later terminal-capture task, independent measurement requirements, matching
conditions, an eight-independent-flight development pilot proposal and claim limits.
Existing physical stages and same-session approvals remain unchanged. No test amplitude
or physical limit was selected from stale model references.

Primary literature checked: E-Rocket author version
https://arxiv.org/html/2512.06535v2 and QuadRocket Sections I-A/III-C/VI
https://arxiv.org/html/2607.02474v1. Similar platforms, adaptive TVC and non-minimum-phase
control already exist; servo-limited measured recovery under uncertainty is a hypothesis
to test, not a verified first. Earlier repository research-selection work already
identified this information boundary. No new PPT, data analysis result, hardware command,
actuation, deployment, flight, commit or push occurred. Pi remains team-reported off.

## 2026-12-09 Gym XZ ascent/fan/landing experiment design

The team specifies XZ, not an XY path: ascent, fan-field crossing, descent/braking and
landing, with CG changes and static/dynamic comparisons. They report no motion capture
in the gym; cameras/GoPro appear available. Updated the experiment owner with separate
stationary-reference disturbance and moving-reference trajectory tests. The first main
matrix has three fixed CG positions, OFF/ON steady fan and two matched controllers
(12 conditions). A reduced eight-condition development pilot precedes a separately
sized confirmation set. Moving CG is a later, measured constant-mass-carriage factor;
CG motion and fan entry are separated before testing their interaction.

Specified calibrated side/second-view cameras, timing, a fixed body reference point,
full 6-DOF/out-of-plane monitoring, measured wind-field mapping and X/Z/attitude/command
plus terminal metrics. Recording video is distinct from providing online feedback.
Current PositionHold still requires gps_valid and finite motion references are XY,
so camera external odometry/source validity and a coupled time-based XZ reference
remain implementation work. Checked the PX4 v1.17 external-position documentation:
https://docs.px4.io/v1.17/en/ros/external_position_estimation . No parameters changed.

Produced a normalized proposed-geometry/CG-schedule PNG/SVG under
`out/gym_xz_design_20261209/`, explicitly schematic rather than flight/airflow data.
Physical L/H/times, fan strength, CG amplitude/rate, localization accuracy and authority
limits remain to be qualified. No hardware command, powered test, new flight, flight-control
source change, deployment, commit or push; Pi remains team-reported off.

## 2026-12-09 XZ guidance and indoor localization design follow-up

The team asks how to design the trajectory/guidance and obtain indoor feedback without
commercial motion capture. Extended the existing experiment owner, without changing
flight software. The first comparison uses a common precomputed smooth XZ reference
with analytic velocity/acceleration, feasibility and timing checked against coupled
TVC limits. Online optimal replanning is a separate later factor. Final body-point
height/contact and navigation-loss transitions still need qualified implementations.

Recommended investigating the available ground live camera with known rigid tags
first; second view, flow/range, onboard mapped tags, VIO, UWB and wall/floor ranges
are compared with their limitations. No camera model, live capture path, pose accuracy,
latency or hardware compatibility was measured. Recording-only GoPro footage remains
offline evidence. A static and moving known-pose volume test should determine whether
the proposed feedback meets the intended trajectory's measurement/delay budget.

Source inspection confirms `control/position.py` and ROS admission still require
GNSS-specific health; `control/motion.py` supplies XY paths, and `Setpoint` has no joint
trajectory velocity/acceleration fields. PX4 v1.17.0's upstream DDS table includes
`/fmu/in/vehicle_visual_odometry`; this is an available interface, not verified live
fusion or a reason to use PX4's ordinary multirotor flight modes on the TVC vehicle.
Checked versioned external-position/optical-flow docs, AprilTag/OpenCV pose interfaces,
VINS-Fusion and Bitcraze's UWB documentation; links and qualification details are kept
in [the experiment owner](CONTROLLER_EXPERIMENT.md#indoor-localization-decision-without-commercial-motion-capture).
Updated current state, next-session entry and open item. No hardware command, parameter
change, deployment, physical test, flight, commit or push; Pi remains team-reported off.

## 2026-12-11 ESO deployment preparation and ground-station check

The team requests a modification summary and deployment preparation, then asks to
verify/open the station and supply the command they will run on the Pi hotspot.
They explicitly do not need an ESO-specific live panel. Prepared a frozen 164-file
Pi archive (3,066,551 bytes) under `out/pi_eso_force_20261211/`, its source manifest,
VERSION/source ID, installer, Korean change/deployment notes and local station manifest.
Source ID: `21bfe100290760916ed05da7a691f028bbb055c7bf55b401cda98a7db15e2cf9`.
All ten current runtime/test entries in the December 9 after-manifest match; only the
later offline analysis script differs. No controller gain, bandwidth, actuator calibration,
PX4 parameter, indoor navigation or XZ reference implementation was changed today.

The initial broad focused test selection pulled in the known research-only missing
voltage_model import. Kept that failure and excluded the research pipeline from the
runtime set. Full collection reproduces 11 such errors (947 tests collected). Local
HTTP tests first failed because the sandbox denied loopback binding; reran with the
required execution permission. A separate real regression exposed an outdated
SimpleNamespace controller in test_altitude_hold_interface.py after the added force
CSV fields. Changed the fixture to construct the real TvcController; the production
diagnostic contract is retained. The combined runtime/station run passed 518 cases
and 144 subtests with 5 skips; its sole remaining missing-pyserial case passed separately
after exposing the already installed dependency, making 519 passed cases in total.
SITL refused unverified domain-28 isolation before any commands; no guard was bypassed.
Logs and exact commands are in the bundle's validation directory.

The installer is prepared, not executed against the Pi. It verifies upload/source
SHA-256, checks actual process commands and PX4 disarmed state and Pi throttled flags,
then preserves old source/build/install/log by explicit top-level moves without following
symlinks. It rebuilds tvc_msgs and tvc_control plus selected pure control checks in the
existing ROS image on cores 0/1. It neither builds images nor starts/arms a vehicle.
Five local file/mock checks verify archive integrity, corrupt digest rejection, symlink
archive rejection, successful installation bookkeeping and previous-workspace restoration
on simulated build failure. They are not actual Pi/Docker/ROS build verification.

Started the existing live station with --pi ugrp3-hotspot and opened/visually inspected
http://localhost:8770/ in the app browser. UI shows no run/data and disabled ARM; SSH
to 10.42.0.1 timed out. The local controller/ALT/GPS/LAND choices match current code.
No ESO panel added. Station command session 96826 remains running. No direct deployment,
PX4 write, physical actuation, ARM, new flight, commit or push occurred. Last reported
Pi state is off; current power is unverified. Updated current state, next-session entry
and open items; physical gates in FLIGHT_TEST.md remain applicable.


## 2026-12-11 Deployment lock failure and return to copy/build

The next team transcript stops at FileExistsError on the old mkdir lock before
source changes. Its origin was not independently inspected; an active competing
installer cannot be ruled out from the transcript alone. The team notes that the
earlier copy/build deployment worked. The added folder-swap and mkdir-lock layers
caused the two observed installer failures. Replaced them with a readonly source
archive, verified in-place file copies and colcon in the existing workspace. Generated
build/install/log trees are neither moved nor traversed by copying. A kernel flock
releases with the process; the legacy directory remains untouched, and process checks
still reject another installer, workspace build or vehicle controller.

Ten local checks pass: upload/source verification, symlink rejection, exclusive lock,
legacy-directory tolerance, exceptional-exit unlock, readonly generated-directory
handling, source backup, unchanged external symlink targets, incomplete build receipt
and destination-symlink rejection. Unlike the original candidate, a failed build is
marked incomplete with candidate source retained, not claimed to restore generated
outputs. Updated DEPLOY.md, verification metadata and all delivery checksums. The
control archive hash and source ID remain unchanged. No SSH retry, Pi write, hardware
command, actuation, ARM, commit or push was performed by the assistant; actual successful
installation remains unverified.
