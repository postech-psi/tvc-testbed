# Vehicle status and bring-up log

This is the current-status record and dated session ledger. Read [AGENTS.md](../AGENTS.md) for team rules and hardware access, [CONTROL_DEVELOPMENT.md](CONTROL_DEVELOPMENT.md) for the controller review, and [FLIGHT_TEST.md](FLIGHT_TEST.md) for test gates and the run card. Detailed measurements belong to the reports below; this ledger records decisions, configuration changes and their verification.

Times are local unless a record name is quoted. Many Pi folders use UTC, nine hours behind local time; later boots also had clock offsets. Historical settings and permission apply to the stated session only.

## Current state

Updated 2026-10-11 about 04:20 KST. The session that began at 23:49 on 10-10 went from props-off checks to explicitly authorized hanging thrust tests and a handoff at 01:21. Since then the pack was recharged and reconnected, PX4 and the Pi booted on it (12.33 V at 01:48), and the stick-input change with a selectable candidate gain profile was deployed (78 files matched by hash). PX4 is disarmed with Offboard selected by command; no controller or bridge runs; one sleeping helper. Last armed run: R2 on the line, 02:01:23 to 02:02:11, ended by its sequence; then R3 with the candidate gains, 02:07:55 to 02:08:43, also ended by its sequence. The team pushed the vehicle by hand in both, so neither compares the two gain sets. R4, a low hover on the pilot's throttle with the baseline gains, 02:18:35 to 02:19:00: quiet on the line up to the weight, then at 02:18:56, as the pilot raised it off the line, it began to turn about the thrust axis, reached 212 deg/s in 0.7 s and, after the pilot cut the throttle, 21.5 degrees of tilt; the line caught it. The team says it may have touched a floor line; the record fits a small pull at a foot and does not prove it. The vehicle has not been inspected since. Team's plan at 02:36: short hovers for data, fit them into the simulation, search the gains there, then fly the candidate. R5, the same hover with the candidate gains and the roll cap, 02:37:35 to 02:38:05, ended by the kill switch: quiet on the line for 19 s near the weight, then the same turn about the thrust axis as it came off the line, 22.7 degrees of tilt. Both turns went toward the twist the vehicle had at rest and reversed sharply past it, as something tied below the vehicle would do; the team then said the floor lines were on in R5, and kept them on for a repeat (R5b, 02:45:17 to 02:46:07), which turned the same way and then leaned 16 to 20 degrees on a line for 7 s; the team saw it twist and lean on the line. The Pi logged an undervoltage during R5b (battery 10.75 V under load): recharge before the next thrust run. A motors-stopped gimbal run followed at 02:50. After a recharge the floor lines came off: R6 (03:37:44, 9.9 s) flew 1.7 s off the line within 2.3 degrees and without a turn, climbed fast on the fresh pack, fell onto the top line when the throttle was cut and was stopped by the tilt stop at 49 degrees; R6b (03:39:50, 66.6 s) hovered quietly near the weight and swung back past upright after hand pushes, ended by the kill switch. A retuned gain profile and a gentler throttle curve were deployed at 03:54 (profiles `retuned` and `fast`, `stick_knee`), read back on the Pi; the throttle curve and `fast` have run since (R7 to R8b), `retuned` has not. R7 (`fast`, 04:00) flew free twice for 2.3 s within 3.3 degrees and without gimbal shake; both stretches ended on the height: the throttle taken to the bottom, which switches the attitude loop off in the air, and a climb of 0.6 m into the end of the line (tilt stop at 48 degrees). R8b (04:10) ran on an estimate that read 3.6 degrees of tilt and a climb of 0.25 m/s at rest; PX4 was rebooted at 04:12 and read 1.1 degrees and 0.00. R9 (candidate, 04:14, 105 s) hovered at the weight for 72 s. At 04:16: disarmed, 11.18 V at rest, 10.75 V under load: recharge before another run. Propellers were last confirmed installed and the vehicle on its line. Latest free flight remains 2026-10-07 at 04:21. Historical permission does not authorize another session.

| Subject | Latest supported state | Remaining limit |
|---|---|---|
| Flight readiness | First hover reached 25 degrees of tilt; pilot killed it; one leg broke. 10-11 R4, a low hover raised from the line: a spin about the thrust axis at lift-off, 21.5 degrees of tilt, caught by the line | No repeat before repair/inspection and demonstrated rejection of unknown bias through lift-off. Not inspected since R4; the cause of its spin is open |
| Configuration | New physical build `post_hover_20261010`: Pixhawk/GPS arrows between legs 2/3; body x/y at 180/270 degrees; mount 0 degrees. Source deployed with 76 hashes checked; subsequent servo-polarity YAML change read back by hash and fresh Python import | Both corrected rings passed three visually confirmed +/- repeats; old logs retain mount -150 degrees and original calibration |
| Lateral control | Coupled empirical model with current controller reproduces 25.39 degrees and 0.260 s saturation; opt-in CG-free cross-axis compensation candidate added for comparison. Since 10-11 that candidate is selectable for one run as gain profile `candidate` (3.0/6.0/4.8, integral contribution bounded to 2 rad/s², identity moment map) | Candidate reaches 4.43 degrees in the coupled model but fails an alternative long-delay model; no new operational gains or frame correction selected. The candidate ran on the line at half the weight (R3) and at 0.94 to 1.07 of it for 19 s (R5: tilt at most 2.1 degrees, ring commands within 2.9, none on a limit, integrators running). R5b: five full-stick pushes at 0.98 to 1.00 of the weight on the line, the body followed 2.8 to 6.2 of the 5 degrees asked, no ring on a limit. Fitted there, the rings turn the body with about a third of the modelled strength (0.36 and 0.31; R5: 0.30 and 0.20), delay 60 to 70 ms and not resolved (0 to 130). At half the weight R2 gave 1.06 and 1.32. No free hover long enough to judge: every lift-off so far ended on the floor lines |
| Frames and coupling | Four hand-tilt directions agree in coarse sign; both signed servo slopes corrected. Inner +/-4.5-degree directions reconfirmed. PID/filter replay matches bounded-run commands within 0.0043 degrees; slowly moving selected samples command the opposite side | Moving-body same-side commands mainly reflect rate braking. Actual ring tracking/loaded two-axis response remain unmeasured; no further sign flip or fitted moment map |
| Roll | Torque sign corrected and independently verified; corrected loop quiet in later tests. On the line on 10-11 it was quiet up to 1.06 of the weight (R4: rate about the thrust axis within 23 deg/s, torque asked at most 0.011 N m) | Filter necessity and margins at higher thrust remain unresolved. R4, 02:18:56: about 1000 deg/s² about the thrust axis (0.1 N m) appeared within 20 ms with the motor commands unchanged, and the loop did not hold what followed: 212 deg/s in 0.7 s with motor A asked down to 0.02 and B up to 0.99. Cause not identified. Without a cap the loop can ask one motor nearly to a stop; since 02:32 the roll torque is capped at 0.04 N m (`vehicle.yaml`, `rotors.tau_p_max_nm`), which keeps both motors within about 0.10 of their hover commands. The cap has not acted on the vehicle |
| Trim | Deployed rebuilt defaults disable CG feedforward and level-thrust offset; PI feedback remains. Old CG/tensor re-expressed in new basis only as model references | Removing trim alone fails historical-reference flight-performance checks, including post-landing overturning; not flight-ready |
| Pilot/switches | Valid RC; kill input visibly changes between about +0.99 and -0.01. Recorded mapping roll/pitch/throttle/yaw 1/2/3/4, aux1 channel 6 | 10-11 02:18: the throttle is the left stick, up and down (R2: the right stick moved both lean axes to full while the throttle stayed at 0.69); it reads -0.99 at the bottom, and R4 was flown on it. At 02:17 it read +0.12 after the team had reported ready, so the arming script now waits for the reading. The kill switch ended R5 with the motors at 1.05 of the weight: 34 ms from the bridge's stop to PX4 disarmed. R2 and R3 ended by their sequence, R4 by the throttle. Latest planned armed kill check ended by normal sequence timeout before the switch, so it did not pass |
| Next input test | Team chose small RC lean then stick-neutral return. `pilot_lean_supported` now takes the stick below the integral threshold and leaves the integrators held: tested, checked against PX4 in software and deployed 10-11. Run sequence R0 to R4 is in FLIGHT_TEST | Not yet run on the vehicle. On the line the body should follow a small part of the asked lean (estimate: the line is about ten times stiffer than the loop), so a push is in effect a ring step; `tools/analysis/lean_response.py` fits the response and the delay from it |
| Hanging thrust | Disarmed paired 1200-us/4-s test and one short armed 0.5-thrust baseline completed. Armed peak tilt 1.19 degrees, no ring saturation; motor limit 0.45. R4 on 10-11, baseline gains, motor limit 0.9: 0.59 to 1.06 of the weight for 13 s before it came free, integrators running above 0.9, tilt at most 3.5 degrees, ring commands within 2.4 degrees, none on a limit | No imposed input or gain comparison. Full-range follow-up was never armed and has been stopped. Temporary limits restored to calibrated ranges |
| Stops | 10-11 with the motors at thrust: kill switch (R5, R6b: 34 and 22 ms to disarmed) and tilt stop (R6: 49 degrees, 44 ms). Operator, tilt and controller-loss stops observed armed; RC/Pi-link failsafes also disarmed with motors held stopped | Does not verify every failure with running motors; spin below the tilt limit has no automatic stop |
| Height | Restrained thrust caused about 0.3 m apparent rise on the floor | Airborne error lacks independent height truth; no horizontal position hold |
| Power/timing | After the recharge, 01:48: 12.33 V, rail 5.06 V, throttled 0x0, 42 °C. R4, 02:18: 18 to 19.8 A between 0.99 and 1.06 of the weight, 11.11 V at least; after it 11.56 V at rest, rail 4.93 V, throttled 0x0, 56 °C. R5b, 02:45: 10.75 V at least under 17.4 A, and the Pi's kernel logged "Undervoltage detected" for 2 s; `get_throttled` 0x50000 since (no bit active). 11.24 V at rest at 02:52. Handoff readback: battery 11.49 V, rail 4.94058 V, throttled 0x50000 (historical bits, no active bits at snapshot). Loaded baseline battery minimum 11.2915 V | Historical supply dip unresolved. Read again before running; one existing helper for telemetry/commands, no controller left running. One state arrived 335 ms old 0.7 s before the 01:15 arming, as the arm command's process started; armed, the oldest was 12.9 ms |
| Records | Historical analyses plus new direction replay and finalized session runs archived. Finalized bags/settings/CSV under `logs/pi/20261011_session_archive/`; SHA manifest under `logs/bench/20261010_reframe/`. The same finalized runs are also directly under `logs/pi/<run>/` since 01:23, with the records that were only on the Pi (static sensor folders, console logs, source archives) | Original hover deployed source snapshot still absent; same-flight fits are not independent validation. Some earlier run copies were taken before close; prefer finalized archive. `logs/pi/20261010_153438_reframe_hang_control_baseline` is still the earlier partial copy. `session.json` stops at 00:42; `handoff_pwm_final.txt` holds no output |
| Battery | Team reported 3S 2200 mAh; current scale nominal, offset 0.019 V since 10-11. 10-11 01:22: low-battery tune at 1973 mAh counted, 11.37 V | Bench thrust/battery fit used another pack; read state each session. Charger returned 827 mAh against about 2030 counted: `BAT_V_OFFS_CURR` 0 → 0.019 at 01:48, idle now reads about 0.5 A. No current meter used; scale unchecked at thrust; usable capacity may be near 1500 mAh, not confirmed |

## Start here next session

Use [SESSION_HANDOFF_20261011.md](SESSION_HANDOFF_20261011.md), including its copyable prompt, read-only startup commands and the newly found pilot-input gate. The next intended test is RC target tracking on the current string fixture after that gate is corrected and verified. Do not restart axis checks or old servo sweeps without a changed assumption. Establish actual hardware state, processes and same-session thrust-test confirmation before motion, then complete the [run card](FLIGHT_TEST.md#4-run-card). Free-flight readiness and the unknown-bias lift-off requirement remain unresolved. The handoff's first code task, the stick input below the integral threshold, is done and deployed: begin with the run sequence in [FLIGHT_TEST](FLIGHT_TEST.md#restrained-rc-target-response). Since R4 (10-11 02:18) one thing comes first: inspect the vehicle and find what turned it about the thrust axis as it came off the line (the 02:16 entry lists what the record rules out). No lift-off before that.

## Open items

| Priority | Work | Closure evidence |
|---|---|---|
| 1 | Find the cause of R4's spin about the thrust axis at lift-off (inspection, what the team saw touch or pull the vehicle, the leg lines, the roll loop's reach) before another lift-off. Then: run the right-stick pushes on the line (the input enable is done), fit response and delay, repeat with the candidate gains and the baseline again | Run folders R1 to R4 and `lean_response.py` output for each; the kill switch seen ending R1; a second run repeating the matrix before it is entered. Existing coarse direction checks retained; precision angle/loaded actuator tracking still open |
| 2 | Bias rejection through lift-off with uncertain CG/neutral | Confirm mechanical versus sensor axes, then separate loaded ring latency from remaining cross-axis dynamics; candidate must pass independent loaded-response and lift-off records, not only the fitted hover |
| 3 | Re-evaluate filters and gains together | Candidate comparison is archived; narrow uncertainty with matched two-axis response tests before selecting operational values |
| 4 | Resolve Pi supply dips and timing | Representative-load rail/flags and delay tails; held-command effects during lift-off/disturbance |
| 5 | Design representative rig and measurements | Support torque/friction characterized; actual actuator or independent motion reference as needed |
| 6 | Validate height/thrust at intended conditions | Independent reference, voltage and uncertainty recorded |
| 7 | Recheck affected signs, stops and transitions after repair | Completed stage 0/1 run cards, with motors-stopped versus thrusting scope explicit |
| 8 | Reproducible records | Source snapshot/hash, settings, firmware, arguments, clocks and analysis inputs |

Longer-term: moving-stack mass properties, tighter CG/holder measurements, cross-coupling uncertainty, outdoor compass/GPS, and the planned custom PX4 port. Measurement limitations live in their reports.

The team deferred Pi power at 00:25 on 10-07. Resolving it before renewed flight is this review's recommendation, not a claim of a new team decision. Automatic stop policy remains the three agreed situations.

## Lessons

| Event | Problem | Practice since / required correction |
|---|---|---|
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
| An earlier fetched bag differed from its closed version, 10-11 | Final archive found different bytes in an existing run copy; cause of that earlier copy's timing not established | Preserve both, prefer finalized `20261011_session_archive`, hash its exact files; folder existence alone does not prove a complete fetch |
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
| Status copied across docs | Old “not armed/not deployed” claims survived later tests | One current table; dated evidence and links elsewhere |

## Evidence index

| Report | Owns |
|---|---|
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
