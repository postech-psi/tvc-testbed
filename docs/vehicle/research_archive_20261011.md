# October 11 flight experiments and research archive

**2026-11-03 addendum.** The [SD-card follow-up](r6b_r9_validation_20261103.md) supersedes the late-ULog availability assessment below. The tables in this report retain the evidence available at the original audit.

Prepared 2026-10-15 KST from preserved records, the dated field ledger, the team's account and the supplied **TVC TEST** media. Experiment dates are October 6–11; this audit date is not a new hardware session. No hardware commands, parameter changes or new flights were performed during this audit.

**Reviewed 2026-10-28 KST:** all 998 catalogued local files still match their recorded sizes and SHA-256 hashes; no additional uncatalogued file was found in the same `logs/`/`out/` scan scope. Recorded analysis-source hashes also match. All 70 cleanup actions and 65 regular members of the retained handoff archive were rechecked with no discrepancy. See [review receipt](data_catalog/review_20261028.json). This was a local integrity/document review; the missing source-card ULogs, video synchronization, deployed-source provenance and physical-validation gaps below remain open. The analysis/documentation is complete for the presently available evidence; experimental qualification and global archive completeness are not established.

**Visual reconstruction added later on October 28:** start with [The experiment, in view](visual_experiment_review_20261028.md) for the 20-page illustrated report, 5 min 12 s annotated film and interactive full-clip atlas. All fifteen supplied videos now have reviewed run associations and bounded event-alignment estimates; early identities and single-anchor alignments remain qualified. The [clock manifest](data_catalog/video_sync_20261028.json) supersedes the earlier unaligned camera register as the current association record. No frame-exact synchronization is claimed. The earlier 998-file review refers to the pre-visual-build snapshot, before the new derived outputs were added.

**R9 follow-up, October 28:** the team confirms its overhead safety string was slack. The [focused comparison](r6b_r9_comparison_20261028.md), new actual-footage edit and updated visual report now give R9 prominence as the strongest available sustained candidate attitude/recovery demonstration. R6b shares the same active controller but amplifies its final return; the review separates this observation from unmeasured disturbance and support forces.

## 1. Result and scope

The team reports successful flights. The supplied videos show powered rises and short intervals of approximately upright motion, followed in some cases by large swings. The controller logs independently record short intervals of low estimated tilt and no gimbal-command saturation. These are successful **short attitude-control flight demonstrations with an overhead safety line present**. They must be retained as positive results, even when the remainder of a run ended in a swing or a stop.

R9 adds sustained quiet tracking and repeated disturbance recovery under the team-confirmed slack-line condition. Its newly selected [25,33) s quiet window has maximum tilt 1.85° and target-error RMS 1.00°, with no recorded gimbal saturation. This physical testimony strengthens the flight interpretation; it is not a numerical tension trace.

This evidence does not yet establish a completed untethered takeoff–height-hold–landing mission, a measured zero-tension interval, or a statistically validated best gain set. Those are different claims. The last runs used pilot throttle (`vertical: stick`), not automatic altitude hold. Physical separation from the floor alone does not distinguish a hanging vehicle from thrust-supported flight; upward movement relative to the initial hang position is useful additional visual evidence.

The archive covers all regular files presently accessible in repository `logs/` and `out/`, plus explicitly named experimental folders in sibling `tvc-data`. It includes unsuccessful, unarmed and partial records. Videos and photos supplied on October 15 were copied byte-for-byte to `logs/video/20261011/`; originals in `Downloads/TVC TEST` were retained. Fifteen videos and two photographs passed source-versus-copy SHA-256 comparison. After the team authorized removal of uninformative data, the follow-up audit consolidated final run files into `logs/pi/<run>/`, removed 66 byte-identical duplicate files and two empty stderr files, and replaced two incomplete prefix copies with their complete originals. No unique experiment content was discarded. The [cleanup ledger](data_catalog/cleanup_20261015.json) preserves before/after hashes and retained-file locations.

**Pi/video analysis completed without the late ULogs:** the near-weight neutral-stick portions of R7 (`fast`) and R10b (`retuned`) have target-tilt-error RMS 1.85° and 1.14°. Candidate R9's pre-disturbance portion is also quiet, 1.08°; its whole eligible portion is 4.06° because it includes repeated external disturbances. Candidate recovery remains slow by the explicit dwell criterion below. Fast/retuned have no comparable neutral-stick disturbance recovery in this selection. A cross-axis model does not improve blocked validation consistently over the diagonal model in the three selected input trials. The data support short controlled rises, sustained R9 slack-line attitude stabilization and quiet operation, but **do not establish an optimal gain or elimination of coupling**. Missing ULogs remain a later addition, not a prerequisite for these Pi-derived results.

## 2. Finding the data

| Need | Authoritative location |
|---|---|
| Every local file, byte count and SHA-256 | [files.csv](data_catalog/files.csv); `logs/` is hardware evidence, `out/` is derived analysis/software-test output |
| Every discovered controller record, settings selection, armed intervals and quality flags | [runs.csv](data_catalog/runs.csv) |
| Ground-station candidates and console end-event evidence | [run_links.csv](data_catalog/run_links.csv); associations use a 2 s folder/start-time tolerance, not a validated clock transform |
| MCAP framing/footer checks | [bags.csv](data_catalog/bags.csv) |
| Exact duplicate groups, including partial-versus-final copy distinction by hash | [duplicates.json](data_catalog/duplicates.json) |
| PX4 ULog parser results | [ulog.json](data_catalog/ulog.json) |
| Run-to-ULog trace matching | [ulog_coverage.json](data_catalog/ulog_coverage.json) |
| Actual ground telemetry sources and receipt rates | [telemetry_sources.csv](data_catalog/telemetry_sources.csv) |
| Authorized duplicate/empty-file cleanup | [cleanup_20261015.json](data_catalog/cleanup_20261015.json) |
| Reverification of every cleanup action and retained archive member | [cleanup_verification.json](data_catalog/cleanup_verification.json) |
| Media duration, resolution, frame rate, hashes and contact-sheet locations | [media.json](data_catalog/media.json) |
| Explicitly selected successful-window calculations | [windows.json](data_catalog/windows.json) |
| Gain, threshold-recovery and blocked coupling calculations, with input hashes | [flight_evidence.json](data_catalog/flight_evidence.json) |
| Motor/gimbal calibration and earlier report assets outside this repository | [external_files.csv](data_catalog/external_files.csv) |
| Machine-readable audit totals and errors | [summary.json](data_catalog/summary.json) |
| Recovered historical analysis scripts and normalization provenance | [recovered_analysis.json](data_catalog/recovered_analysis.json) |
| Current hardware status and unresolved work | [Bring-up ledger](../bringup_log.md#current-state) |

All catalogue paths are relative to the repository root. These small catalogues are versionable; large raw records remain ignored by Git. A Git commit of the documents alone is **not** a backup of the experiment. No second-device backup has been verified in this audit. Source-camera originals, the Pixhawk SD card and the powered-off Pi were not inspected.

Inventory before cleanup: 1,065 local files, 3,282,430,149 bytes. **Immediately after cleanup: 997 local files, 2,839,856,455 bytes**, plus 684 external files, 300,100,239 bytes. There are 65 controller CSVs with distinct contents, 55 MCAP files and 47 ULogs. Cleanup released **442,573,694 bytes** (442.6 MB / 422.1 MiB). Later derived analysis outputs can increase the current file count; they do not change this before/after cleanup total. Identical per-run settings are retained because each belongs to its own experiment package. Current counts and remaining content duplicates are in the generated catalogues.

### Why the cleanup saved 443 MB

Empty files contributed **zero bytes**. The space came from redundant copies of large recorded datasets, not from declaring experiments uninformative.

| Action | Files | Bytes saved | Decimal MB |
|---|---:|---:|---:|
| Remove duplicate extracted rosbag MCAPs | 7 | 279,713,047 | 279.713 |
| Remove duplicate extracted CSVs | 8 | 68,358,943 | 68.359 |
| Remove duplicate settings/metadata/console copies | 50 | 285,057 | 0.285 |
| Remove second copy of compressed handoff bundle | 1 | 105,829,683 | 105.830 |
| Remove empty stderr files | 2 | 0 | 0 |
| Replace two incomplete prefixes with complete originals | 2 | **−11,613,036** | **−11.613** |
| Net | 70 actions | **442,573,694** | **442.574** |

`verify_cleanup.py` rechecked all **70 ledger actions**. All 66 retained duplicate counterparts match the deletion ledger's byte counts and SHA-256; both old partial files are byte-identical prefixes of their retained complete versions. It also streamed, without extraction, all **65 regular members** of the preserved `logs/bench/20261010_reframe/20261011_handoff_records.tar.gz`: every member matches its canonical `logs/pi/` file. All checks passed. The two empty files had zero recorded bytes. No ULog, video or unique trial was among the removals, including failed or unarmed trials. This establishes preservation of the content affected by this cleanup; it cannot establish whether a source-card log was never fetched. No further raw data were deleted during the gain analysis.

### Telemetry, Raspberry Pi records and ULog are different recording layers

| Recording | Origin / recorded content | Clock and sampling | Research use / limitations |
|---|---|---|---|
| Pi `controller.csv` | One controller step: received state, targets, requested ring/motor commands, saturation, phase, RC and cached power status | About 100 steps/s; `stamp_s` is state time on the Pi clock after DDS conversion, `t_s` relative to first logged state | Reconstruct what the controller calculated. Battery/RC values can repeat because their source updates more slowly; commanded ring angle is not actual measured ring position |
| Pi `bag/*.mcap` | Selected ROS/DDS topics, including PX4 attitude, sensor_combined, state/commands, manual input, battery, failsafe flags, commands/acks and ROS console | Topic-specific rates; bag log time and message timestamps must be distinguished | Richer than the CSV and useful for replay/clock/event analysis. Only selected published topics; not the whole PX4 internal log |
| Ground `telemetry.jsonl`, `src: pi` | Pi `telemetry_stream` collects latest ROS state/debug/command, rounds fields, sends via SSH to laptop | Default 20 Hz; observed median receipt rates 19.92–20.06 Hz over local recordings. `t_vehicle` is Pi emission time; `t` is laptop receipt time | Operator view and link/observability history. Downsampled/rounded view of the Pi/PX4 chain, not independent sensor evidence; latest fields need not be sampled simultaneously |
| Ground telemetry `src: radio` / saved MAVLink `.tlog` | Pixhawk MAVLink through SiK independently of the Pi/Wi-Fi transport | Message-specific update rates; JSON aggregates latest radio state; laptop receipt clock | Separate transport evidence, but often the same onboard estimator/sensors. Not equivalent to a ULog; GUI refresh frequency is not sensor frequency |
| Pixhawk `.ulg` | Onboard logger's selected internal sensor/estimator/status/actuator topics and parameters | PX4 boot-time microseconds, configured topic rates and logger dropouts | Onboard events/output timing and internal state that DDS/telemetry may omit. Log-profile dependent; still does not measure physical servo angle unless an actual feedback sensor was logged |
| Video | Independent camera view of physical motion, people and fixture | Frame presentation time; capture-to-Pi clock mapping not established | Physical observation, with occlusion/perspective and unknown line tension; cannot substitute for high-rate sensor/command logs |

Source implementation: [Pi telemetry stream](../../src/tvc_control/tvc_control/ros/telemetry_stream.py), [ground sources](../../ground_station/sources.py), [controller CSV writer](../../src/tvc_control/tvc_control/ros/controller.py), and [bag topic selection](../../src/tvc_control/launch/vehicle.launch.py).

The actual October 11 ground files contain 22 Pi-source recordings; only the five early recordings at 00:36–00:56 also contain radio frames. **R2–R11 ground telemetry is Pi-source**, not a separate SiK flight measurement. Station event rows are not sensor rows. Ground records are retained: receipt gaps, operator events and independent capture boundaries carry information even when displayed values duplicate onboard values.

For example, R11 bag metadata records 29,229 attitude messages (99.83/s averaged over the bag), 28,687 debug/command messages (97.98/s), but only 292 battery messages (1.00/s). A 100 Hz CSV containing repeated voltage values is not a 100 Hz voltage measurement. The bag records zero `/tvc/stop` messages in R11 while the console records the kill stop: the RC kill path need not publish the separate stop-command topic. Absence on that topic does not mean no stop occurred.

### ULog coverage for meaningful tests

Availability is evaluated per physical test and signal, not by insisting every unused/never-armed folder has every format. An idle or refused-arm attempt may document a gate; it is not another flight. An early failed flight, stop test or disturbance record remains meaningful and is retained.

Reprocessing the 47 local ULogs associates runs using actual armed duration, tilt shape, lateral rate and pack voltage. No filename date is used. [ulog_coverage.py](../../tools/analysis/ulog_coverage.py) searches a small offset around armed time; its conservative acceptance requires duration difference under 0.1 s, offset under 0.1 s, tilt RMSE under 0.12°, lateral-rate RMSE under 5°/s, voltage RMSE under 0.15 V, tilt correlation above 0.98, and separation from the runner-up candidate. These are record-matching screening thresholds, not flight success limits. Similar quiet traces can coincide, so rejected/ambiguous candidates stay unresolved. Older tests with differing clocks/sampling may require the manual alignment already documented in their individual reports.

| Meaningful October 11 test | Locally supported ULog association | Pi CSV/bag and ground data |
|---|---|---|
| Rebuild repeat1 / direction-kill / bounded-direction | IDs 084 / 085 / 086, respectively | Present |
| Initial hanging half-weight baseline at 01:15 | ID 087 | Present |
| R2 | ID 089; tilt correlation 0.998544, RMSE 0.03407° | Present |
| R3 (armed repeat) | ID 090; correlation 0.999275, RMSE 0.06022° | Present |
| R4 | ID 091; correlation 0.999891, RMSE 0.05226° | Present |
| R5 | ID 092; correlation 0.999981, RMSE 0.02433° | Present |
| R5b | ID 093; correlation 0.999983, RMSE 0.02786° | Present |
| Two gimbal-only trials | IDs 094 / 095 | Present; meaningful sign/response evidence, not powered flights |
| R6, R6b, R7, R8b, R9, R10, R10b, R11 | **No corresponding ULog established in audited local files** | Present; videos indexed separately |

R8 is an armed-idle attempt, outside the powered-flight completeness target. IDs 088 and 096 have no armed interval in their local status records; their filenames or long duration do not make them the missing later flights. They are retained for calibration/startup context. The original October 7 hover uses ULog 082 in its detailed replay report; this new generic screening does not supersede that established manual alignment.

The follow-up search found no additional `.ulg` files in the supplied Downloads area, named TVC experiment/archive directories, or the inspected TVC identification ZIP. No serial ports were connected, and the team said no device/additional log source was currently available. Therefore **the archive is not yet complete at the ULog layer for the eight meaningful late tests listed above**. This is an acquisition gap, not a claim that their ULogs were never recorded or have been lost. Keep their Pi/ground/video evidence and request the SD-card files when available.

### Earlier experiments remain part of the research record

| Period / experiment | Evidence owner and source |
|---|---|
| Mass, CG, geometry and inertia | [Mass properties](mass_properties.md), [inertia measurement](inertia_measurement.md), [landing geometry](landing_gear_sizing.md); external report assets indexed separately |
| Motor thrust/torque and battery modelling | `../tvc-data/motor/`, `motor_grid_stats.csv`; calibration-pack results are not measurements of the later 2200 mAh flight pack |
| Gimbal calibration and system identification | `../tvc-data/gimbal/`; [gimbal shake](gimbal_shake.md) and [frame/delay validation](frame_and_delay_validation.md) |
| October 6–7 restrained thrust and filter trials | [First thrust tests](first_thrust_tests.md), [filter tradeoff](gimbal_filter_tradeoff.md); Pi CSV/bags and PX4 logs in the catalogues |
| October 7 initial hover | [First hover attempt](first_hover_attempt.md), [controller comparison](hover_controller_comparison.md); do not apply the rebuilt configuration retrospectively |
| October 10–11 rebuild, sign verification and first thrust | [Frame/delay validation](frame_and_delay_validation.md), dated bring-up entries and `logs/bench/20261010_reframe/` |
| October 11 R2–R11 and supplied videos | This report, original run settings, console logs and media index below |

The older `tvc-testbed-archive-20261005/README.txt` identifies archived literature/presentation material and superseded procedures. That archive and `tvc-testbed-cleanup-20260920` are not exhaustively hashed here; their older content must not be silently described as a current flight record. Credentials in the sibling network manual were neither read nor copied.

## 3. Definitions, clocks and measurement method

**Evidence classes:** measured = numeric record from the stated sensor/software channel; observed = visible in supplied frames or stated by the team, with the source named; inferred = an interpretation requiring assumptions; modelled = a simulation or fitted prediction. An estimator output is a measured software output, not independent ground truth.

The run identifier is the complete folder name, not just R6 or a timestamp. Pi names often use UTC; displayed times below convert recorded `stamp_s` to KST (UTC+9). Pi cold-boot clock changes and PX4 logs named with year 2000 prevent general matching by filename alone. `t_s` is used within a continuous controller run; time zero for the selected windows is its first `armed == 1` sample. Ground-station folder times provide supporting associations; their geometry metadata explicitly says the deployed configuration is not verified.

The audit reads each `controller.csv` without comment lines, identifies every contiguous armed segment, and sums last-minus-first sampled times per segment. It does not include a disarmed gap between segments. Duration is therefore observed sampled duration, not a contact-time or exact actuator-on measurement. RMS is sample RMS, saturation is the fraction of finite armed samples with the recorded flag; neither is an independently measured servo limit. Nonfinite values are excluded per metric, missing quantities stay blank. No gain-ranking significance test is justified by these nonmatched runs. Reported precision is arithmetic precision; calibration uncertainty is not available at that precision.

All-run statistics include startup, transitions and the final disturbance. Selected-window statistics use the explicit half-open windows below and retain the complete plots alongside them. They must not be relabelled as whole-flight performance. Position columns lack a validated horizontal position reference. Height is the PX4 estimate affected by propwash and estimator state; do not infer centimetre-level altitude accuracy from it.

MCAP inspection checks leading/trailing magic and top-level record lengths/footer against the [MCAP specification](https://mcap.dev/spec). It does not validate compressed-chunk CRC, deserialize every ROS message, or prove that every expected topic was recorded. The 47 local ULogs parsed with `pyulog` without its corruption flag; parser success is not proof that the source SD card contains no additional logs. The [PX4 v1.17 ULog format](https://docs.px4.io/v1.17/en/dev_log/ulog_file_format) defines the binary records and dropout information.

## 4. October 11 run ledger

Below, times are KST, duration is armed-sample duration, tilt and voltage extrema cover **all armed samples**. Folder suffixes begin after `logs/pi/20261010_`. Complete paths, hashes and settings are in `runs.csv`. These rows are different records, not equal-condition replicates.

| Run / folder suffix | Profile | Armed duration (s) | Maximum tilt (deg) | Minimum pack V | Interpretation / end evidence |
|---|---|---:|---:|---:|---|
| R2 `165916_lean_r2_baseline` | simulation | 48.09 | 4.71 | 11.63 | Half-weight line test; stick inputs plus team-reported hand push; timed sequence |
| R3 attempt `170345_lean_r3_candidate` | candidate | 0 | — | — | Never armed; retain as an attempted run |
| R3 `170732_lean_r3b_candidate` | candidate | 48.04 | 10.43 | 11.45 | Half-weight line test with hand disturbances; timed sequence |
| R4 `171657_hover_r4_stick` | simulation | 25.33 | 21.50 | 11.11 | Pilot-throttle trial with floor lines; large axial spin; throttle completion |
| R5 `173706_hover_r5_candidate` | candidate | 30.20 | 22.68 | 10.80 | Roll cap added; floor lines present; kill |
| R5b `174447_hover_r5b_candidate` | candidate | 50.04 | 21.92 | 10.75 | Floor lines retained by team; supported lean; kill |
| R6 `183717_hover_r6_candidate` | candidate | 9.91 | 52.02 | 11.95 | Floor lines removed; short low-tilt rise then large swing; tilt stop |
| R6b `183920_hover_r6b_candidate` | candidate | 66.61 | 37.64 | 11.52 | Hand-disturbance trial; support loading in final event unverified; earlier recoveries then amplified return; kill |
| R7 `185850_hover_r7_fast` | fast | 43.78 | 53.52 | 11.47 | Two short low-tilt rising intervals; later swing; tilt stop |
| R8 `190333_hover_r8_fast` | fast | 7.26 | 0.61 | 11.81 | Armed idle only, not a flight; kill |
| R8b `191005_hover_r8b_fast` | fast | 59.73 | 36.15 | 11.12 | Rest estimate offset recorded; later reboot; throttle completion |
| R9 `191332_hover_r9_candidate` | candidate | 104.98 | 20.51 | 10.75 | Repeated recoveries; team confirms overhead string slack; same candidate gains as R6b; throttle completion |
| R10 `191827_hover_r10_retuned` | retuned | 21.47 | 1.79 | 11.01 | Low-thrust supported trial; console says `landed: disarming`, not independent touchdown detection |
| R10b `192253_hover_r10b_retuned` | retuned | 29.95 | 37.09 | 10.59 | Successful short rising interval followed by large swing; kill |
| R11 `192537_hover_r11_retuned` | retuned | 100.86 | 8.82 | 6.09 | Severe pack-voltage collapse; kill; not a valid nominal-voltage gain comparison |

Other gimbal-only, sensor, pre-arm and rebuild runs remain listed in `runs.csv` or the file inventory even when not part of this thrust table. R2/R3 actually used 40 s hold; R3 used 3 degrees pilot lean. The original planned R4 baseline-repeat experiment was replaced by pilot-throttle flight trials; the matched baseline/candidate/baseline comparison was not completed.

### Successful intervals retained explicitly

| Interval | Seconds after arm | Window duration (s) | Maximum / RMS tilt (deg) | Gimbal saturation | Evidence interpretation |
|---|---|---:|---|---:|---|
| R6 | [7.85, 9.55) | 1.70 | 2.27 / 1.33 | 0% | Ledger-selected short rise; probable matching video `034118235` shows rise then swing |
| R7 first | [20.0, 22.3) | 2.30 | 3.04 / 1.38 | 0% | First short controlled rising interval |
| R7 second | [40.8, 43.0) | 2.20 | 3.31 / 1.84 | 0% | Second rising interval; probable video `040245478` shows two rises |
| R10b rise | [24.5, 27.8) | 3.30 | 6.58 / 2.96 | 0% | Rise before later swing; probable close-view video `042515772` at approximately 30–33 s |

A separate video-led selection added October 28 highlights R9 [25,33) s: 7.998 sampled seconds, max tilt 1.85°, tracking-error RMS 1.00°, no gimbal saturation. The team confirms its overhead line slack. This is additional to the original table and differs from the common-gate subset in §6.1; see [the focused report](r6b_r9_comparison_20261028.md).

These windows preserve the achievement without asserting a force-free boundary condition. The earlier phrase “latest free flight remains October 7” omitted the later demonstrations and has been removed from current status. Conversely, earlier categorical statements that every later upset was caused by a line, or that the attitude loop could not have contributed, exceed the available evidence. Video shows motion and nearby people/lines; it does not measure forces.

![Whole-run tilt and voltage, with selected successful intervals](../figures/session_20261011.png)

The selected intervals are short and chosen retrospectively. No settling-time confidence interval, reliable failure probability or stable-flight envelope follows from them. Whole-run peaks for R6/R7 exceed their earlier quoted stop-trigger angles because motion continued before disarm; trigger angle and maximum sampled angle are different quantities.

Adding the recorded target error shows why these successes should not be described as neutral-stick settling tests:

| Selected interval | Target tilt error RMS / max (deg) | Lateral rate RMS (deg/s) | Requested thrust / weight range | Pack voltage range (V) |
|---|---:|---:|---|---|
| R6 | 1.17 / 1.94 | 7.45 | 0.597–1.009 | 11.951–11.968 |
| R7 first | 2.12 / 4.20 | 3.38 | 0.970–0.985 | 11.579–11.682 |
| R7 second | 2.07 / 3.17 | 3.40 | 1.013–1.029 | 11.470–11.606 |
| R10b rise | 3.49 / 6.54 | 9.79 | 1.121 | 10.595–10.742 |

R6 includes a reduction in requested thrust. Both R7 windows and R10b include appreciable lean-stick input; the second R7 window reaches nearly full input in both axes. Absolute tilt measures closeness to vertical; target error measures tracking of the commanded lean. Both are useful and are not interchangeable. The source samples are cached/estimated values, so the decimal voltage precision is not a claim of sensor accuracy.

![Successful-window tracking error, rate and pilot input with surrounding transitions](../figures/flight_evidence_20261011.png)

The plotted target error is omitted when the attitude loop is off: its reset value of zero would otherwise falsely look like perfect tracking during a fall. R7's first large swing follows the pilot reducing thrust to zero; its second large excursion begins before the final zero-thrust interval. R10b's late excursion occurs while substantial thrust remains commanded. These records distinguish transitions; none alone identifies line force, actual thrust or the exclusive cause of an upset.

## 5. Video and photograph register

All filenames below have prefix `KakaoTalk_20261011_`. The MP4 containers provide no `creation_time`; filename time is therefore **not accepted as capture time**. The table preserves the initial October 15 sampled-frame register. The October 28 [event-aligned manifest](data_catalog/video_sync_20261028.json) now owns the reviewed associations and clock estimates; no shared hardware-clock or frame-exact calibration is established. Contact sheets use actual decoded frame presentation times, not assumed frame numbers. All 15 contact sheets were visually reviewed, with denser frame samples for the R6/R7/R10b candidates. This is not a frame-by-frame certification of tension or contact.

| File suffix | Duration s | Visible sampled evidence | Candidate association |
|---|---:|---|---|
| `023358597.mp4` | 57.20 | Upright hanging configuration; person approaches/reaches near vehicle later | Early test; R2/R3/R4 assignment unresolved |
| `023407004.mp4` | 76.43 | Repeated reaching/contact near upper vehicle | Early disturbed test; exact run unresolved |
| `023408035.mp4` | 33.13 | Person near start; later lateral movement | Early test; possible R4, unconfirmed |
| `023845855.mp4` | 39.40 | Change in position and attitude late in clip | R5 candidate |
| `024642658.mp4` | 48.10 | Supported upright motion, later lean/displacement | R5b candidate |
| `034118235.mp4` | 13.37 | At 3–4 s vehicle rises; at 5–6 s pronounced swing | R6 candidate |
| `034129245.mp4` | 64.37 | Extended disturbed trial; R6b line loading unverified; person reaches near vehicle at about 44–50 s | R6b candidate |
| `040245478.mp4` | 41.33 | Rise near 14–15 s then swing; another rise late in clip | R7 candidate |
| `041231753.mp4` | 68.83 | Side view; pilot visible, vehicle swings late | R8b candidate |
| `041239057.mp4` | 51.93 | Alternate view, substantial pilot occlusion | R8b candidate, shared timing unresolved |
| `041645072.mp4` | 93.03 | Repeated people reaching toward vehicle, separated by upright periods | R9 candidate; repeated recovery; team confirms slack overhead line |
| `042515772.mp4` | 43.73 | At 30–33 s rises approximately upright; at 35 s swings; people approach | R10b candidate, close view |
| `042518796.mp4` | 28.53 | Distant view, late rise/swing | R10b candidate, alternate view |
| `043059880.mp4` | 104.37 | Later repeated person/line/vehicle interaction, relatively little height change in sampled frames | R11 candidate; do not describe as untouched gain test |
| `043109806.mp4` | 96.63 | Similar sequence from distant view | R11 candidate, alternate view |
| `023419962.jpg`, `023419962_01.jpg` | — | Preserved still photographs; not used for calibrated geometry or timing | Setup evidence, capture time unverified |

Use [media.json](data_catalog/media.json) for exact paths and hashes, and `out/video_audit/` for contact sheets. A displayed screenshot is a derived illustration; the MP4 remains the primary visual record. Do not count two cameras filming one run as two successful flights. Do not count an interval obscured by a person as confirmed uninterrupted hover.

## 6. Configuration and interpretation of the proposed solution

The rebuilt vehicle's nominal mounting offset is 0 degrees, with corrected signed servo slopes; earlier hover data used the previous build/mount. Run-local `settings/*.yaml` and `run.txt` take precedence over today's defaults. The source version recorded in later runs includes uncommitted changes, so a Git ID alone is insufficient to reproduce the deployment.

| Profile | Lateral angle P | Rate P / I | Output low-pass Hz | Integral contribution bound |
|---|---:|---|---:|---|
| simulation / baseline | 1.6 | 4 / 4.8 | 3.5 | Original controller implementation |
| candidate | 3 | 6 / 4.8 | 3.5 | 2 rad/s², directional recovery |
| retuned | 2 | 6 / 4.8 | 3.5 | 2 rad/s², directional recovery |
| fast | 2 | 8 / 4.8 | 5 | 2 rad/s², directional recovery |

The candidate is **not** the entire old-model compensation solution: the rebuilt vehicle retained an identity lateral moment map, disabled stored-CG feedforward and level-thrust offset, and did not deploy the optional notch. R5 onward used an axial-torque cap of 0.04 N m. R7 onward used the revised throttle curve (0.85 requested weight at normalized stick 0.25, requested weight near 0.53125). R10–R11 establish that `retuned` actually ran; the old “not yet run” text is superseded.

What is supported: successful short low-tilt intervals occurred with candidate, fast and retuned settings; R9 additionally demonstrates sustained candidate stabilization with a team-confirmed slack safety line; supported neutral portions could be quiet; hand disturbances produced overshoot and saturation. What is not established: a causal gain ranking, a fixed measured cross-axis correction, exact loaded ring delay, or a solved free-flight bias/trim problem. Changes in voltage, fixture, pilot input, disturbance force and estimator state confound comparisons. A nonzero off-diagonal fit is not by itself a mounting measurement; a small fitted off-diagonal on a tether is not proof coupling has disappeared.

The repeatable inner-ring bias observed while hanging is an **operating command under that support condition**, not a measured free-flight trim. Actual loaded ring angles, line forces and the new-build CG were not measured together. No trim value should be promoted to a physical calibration from this archive alone.

The dated gain-search tables contain predictions, including “gain at 12 Hz.” The implemented output filter is second order; those historical simplified scalar estimates have not been reproduced here as its exact discrete response. Do not cite them as measured stability margins. Retrospective matching of the same disturbance used to fit a plant is not independent validation.

### 6.1 Gain comparison using one declared data gate

`flight_evidence.py` uses armed samples in the fly phase, requested thrust between 0.9 and 1.15 times the recorded model weight, both stick axes within ±0.1, and continuous eligible spans lasting at least 1 s. Gaps over 0.1 s split a span. It **does not filter by the resulting tilt or saturation**, so poor responses remain in the comparison. Time is relative to the first armed CSV sample; weight is recorded mass × 9.81 m/s². Figures are sample-weighted; duration is the sum of last-minus-first times in each span. No pooled per-gain confidence interval is appropriate.

| Run / profile | Eligible time (s) | Target error RMS (deg) | Lateral rate RMS (deg/s) | Gimbal saturation | Context |
|---|---:|---:|---:|---:|---|
| R4 / baseline | 8.76 | 1.74 | 2.97 | 0% | Floor lines; before roll-torque cap |
| R5 / candidate | 13.86 | 6.84 | 13.21 | 12.1% | Floor lines and late upset |
| R6b / candidate | 21.51 | 7.23 | 30.88 | 18.5% | Confirmed hand disturbances |
| R7 / fast | 9.80 | 1.85 | 3.08 | 0% | Neutral portions; separate pilot-driven rises |
| R8b / fast | 7.02 | 2.10 | 2.92 | 0% | Estimator offset noted in ledger |
| R9 / candidate | 76.24 | 4.06 | 18.01 | 8.2% | Repeated external disturbances |
| R10b / retuned | 9.98 | 1.14 | 2.66 | 0% | Mainly supported before commanded rise |

R2/R3 are half-weight tests, R10 stays below this gate, and R5b/R6 have no qualifying continuous span. Blank eligibility is not a failed flight or a zero performance score. R11 is computed in the JSON for transparency but excluded from gain conclusions because of its power collapse.

For a sensitivity check, R9's eligible samples **before 32 s**, preceding the documented late disturbance sequence, give 7.15 s at **1.08° error RMS, 2.75°/s rate RMS and 0% saturation**. This post-hoc subset demonstrates the confound: candidate can be as quiet as retuned before it is pushed. The 4.06° whole-eligible value cannot be used to claim retuned improved accuracy by 72%. Retuned's quieter R10b record makes it a useful comparison reference; it does not prove fastest recovery or optimal gains. Actual thrust, support stiffness, input and voltage differ between runs.

### 6.2 Measured return times, rather than model-predicted settling

An excursion begins when target-tilt-error magnitude first exceeds 5° inside the gate above. Return requires **both axes together**: error magnitude ≤3° and lateral-rate magnitude ≤10°/s continuously for 1 s. Recovery time is onset to the **start** of that quiet second; confirmation occurs another second later. A requested-thrust change greater than 0.05 weight, departure from the gate, missing-state gap or record end censors the observation. A segment beginning above 5° has unknown onset and cannot supply a recovery duration. Repeated oscillations are one episode until a complete quiet second occurs.

| Run / profile | Fully observed returns | Recovery durations (s) | Unresolved tail |
|---|---:|---|---|
| R6b / candidate | 2 | **6.70, 5.41** | Excursion at 61.28 s does not meet the criterion before gate exit |
| R9 / candidate | 7 | **5.58, 2.59, 4.03, 3.17, 7.29, 6.21, 3.41**; median 4.03 | Excursion at 91.36 s is censored by throttle change |
| R7, R8b / fast | 0 eligible >5° excursions | **Not estimable** | Quiet neutral segments are not disturbance-recovery tests |
| R10b / retuned | 0 eligible >5° excursions | **Not estimable** | Larger deviations overlap lean commands or later transition |

With the stricter **2° / 5°/s / 1 s** definition, R6b has no completed return before the late cutoff. R9 has one return taking 14.15 s, then a censored episode. Several hand/line disturbances may occur within one interval, so these are observed recovery opportunities, **not isolated-impulse settling constants**. The earlier field estimate of “3–4 s to die” and model tables used different criteria and cannot substitute for these calculations. The user's observation of slow, oscillatory recovery is supported; the available fast/retuned records do not show a matched correction of that behavior.

![Candidate disturbance intervals and completed one-second quiet bands](../figures/recovery_20261011.png)

### 6.3 Does the new-build evidence require a cross-axis correction?

Three explicit, unsaturated excitation intervals were reprocessed: R2 [5,29.5), R5b [20,35), R6b [10,42) seconds after arm. The R2/R6b endpoints precede their documented late hand-disturbance sequences; these choices cannot certify absence of every external force. Using recorded ring **commands**, requested thrust, body tilt and gyro rates, the diagnostic model is

```text
angular_acceleration = G * nominal_command_acceleration(t - delay)
                       - K * own_axis_tilt - D * own_axis_rate + bias
```

The nominal acceleration uses run-local allocation geometry with identity response and no CG trim. All signals receive zero-phase Gaussian smoothing (sigma 0.05 s), rates are differentiated, 0.5 s edges are excluded and rows are sampled about every 0.05 s. Each output has its own K, D and bias. Both model families scan one common delay from 0 to 0.30 s in 0.01 s steps; this common delay and own-axis tether model are deliberate simplifications. A diagonal G is compared with a freely fitted 2×2 G. For validation, each contiguous third is held out in turn; the training data exclude an additional 0.55 s buffer on both sides, covering smoothing and maximum command delay. Delay and coefficients are selected only on training samples. The reported validation percentage is `(diagonal SSE - full SSE) / diagonal SSE`; negative means the cross-axis model predicts worse.

| Interval | Full-data G, rows = response x/y, columns = nominal x/y | Fitted common delay | Full model's held-out error reduction, x / y |
|---|---|---:|---:|
| R2 | `[[0.1835, -0.0022], [0.0343, 0.3003]]` | 80 ms | **−0.4% / −12.3%** |
| R5b | `[[0.3645, -0.0029], [-0.0426, 0.3115]]` | 70 ms | **−6.0% / −29.9%** |
| R6b | `[[0.3667, 0.0003], [0.0003, 0.1708]]` | 60 ms | **−0.1% / −12.4%** |

All three fitting windows have 0% recorded gimbal saturation. The added cross terms improve the full-data fit slightly, but **none improves aggregate held-out error on either axis**. Their signs also vary across training folds; some held-out R² values are negative. Thus the small cross terms are not a repeatably validated physical calibration, and the complete model itself is imperfect. The fitted 60–80 ms is not a measured servo latency; the unequal diagonal coefficients are not direct measurements of actual motor thrust or ring efficiency.

The old build's large, fixed cross-axis mixing is **not robustly reproduced by these low-frequency, powered new-build intervals**. This supports leaving the old 30°/0.8 map unselected. It does not prove physical coupling is zero: high-frequency moving-stack reaction, a cross-axis tether force, changing actual thrust, saturation, actuator hysteresis and support release are not identified by this model. Two-axis motion during a push is likewise not by itself proof of actuator coupling. The unchanged identity allocation map also means the old matrix-compensation solution was never tested as such. The bounded-integral/gain changes demonstrably ran and produced short successful rises, while their causal contribution is unseparated from the rebuilt geometry and other changes.

**Research conclusion:** partial practical improvement and successful demonstrations are established; a solved coupling/settling problem is not. Missing ULogs can later strengthen timing, estimator and output checks. They cannot retrospectively supply unmeasured line tension or actual ring angles, nor turn these unmatched trials into a controlled gain comparison. No new gain, trim, map or filter was installed by this analysis.

### 6.4 R9 and R6b: the same gains can produce different returns

The [focused follow-up](r6b_r9_comparison_20261028.md) compares the active run settings, actual videos, and world-frame tilt projection. The candidate profile, control settings, vehicle and PX4 settings match. The recorded change is a gentler throttle curve, with a higher sustained nominal thrust request in R9; its voltage is lower. A reboot after R8b is documented without causal attribution.

R6b recovered earlier disturbances but its final selected response grows from 15.64° to 37.64° on the opposite side; R9's similar-size response decreases from 17.45° to 9.63°. Near vertical, lateral rates are 112.79 versus 44.12°/s and R6b has a continuous 0.819 s inner-request limit span. The R6b opposite peak precedes the throttle reduction, so the initial amplification was not caused by cutting thrust. Later response peaks cannot be read as initial push strengths. R9 line slack is team-confirmed; R6b's final support loading is unverified. These are positive recovery observations and a measured braking-state difference, not equal-input system identification or proof of zero coupling.

## 7. R10–R11 completion and power event

These final three runs were absent from the old ledger. Their CSVs, run arguments, four YAML files, bag metadata, MCAP and console logs are present. R10's console reports `landed: disarming`; R10b and R11 explicitly report the kill switch. R11 console records STOP at Unix 1791660625.286097448 and PX4 disarmed at 1791660625.334944468: approximately 48.85 ms between these **bridge log events**, not a measured propeller stopping time. The recorder subsequently reports clean closure.

R11's minimum finite armed pack-voltage sample is **6.088225 V**. At approximately 0, 32, 36, 44, 60, 90 and 100 s after the first armed CSV sample, voltage is respectively 11.087, 10.190, 9.690, 8.310, 6.971, 6.271 and 6.094 V. These replace approximate numbers from the prior conversation; they use one explicit clock and sample definition. Individual cell voltages and a post-event battery inspection are absent.

The previous session account reports Pi undervoltage flags during this run, post-disarm pack voltage around 7.2 V, then `sudo poweroff` after records were fetched. Those details are retained as **session-reported**, not newly read hardware state. This audit verifies the voltage collapse and recorded disarm directly; it does not independently verify completed Pi shutdown or battery disposition. No battery recovery or new hardware operation was attempted.

The control allocation uses a fixed thrust map; logging pack voltage is not voltage compensation. R11 must be excluded from nominal-voltage performance fitting unless the changing supply is explicitly modelled. Operator voltage monitoring did not lead to an early stop in the preceding session; this is a documented process failure, separate from the successful earlier short flights. The existing three automatic-stop situations have not been changed by this documentation work.

## 8. Missing data and integrity register

“Missing” means absent in the audited scope, not proven destroyed. Each gap has a specific closure action.

| ID | Finding | Consequence | Closure / disposition |
|---|---|---|---|
| D01 — closed | Direct baseline bag and CSV were incomplete prefixes | Replaced with complete finalized originals | Canonical files now in `logs/pi/20261010_153438_reframe_hang_control_baseline/`; replacement hashes and strict-prefix checks in cleanup ledger |
| D02 — closed for duplicated run archive | Initial audit: 72 controller copies / 66 distinct contents; now 65 / 65 | Redundant archive extracted copies removed after canonical-file verification | Preserve run-local settings even when identical; retained compressed source bundle is `logs/bench/20261010_reframe/20261011_handoff_records.tar.gz` |
| D03 | Ten controller directories lack one or more standard run/settings/bag files | Complete configuration cannot be reconstructed uniformly | See each explicit missing filename in `runs.csv`; recover original Pi/archived settings if available, never substitute current YAML silently |
| D04 | Two older controller records have nonincreasing `t_s`: `112650_gui_check` (2,834 transitions), `115033_tilt_armed` (1,867) | Duration/derivative metrics may be invalid across resets | Segment by resets and cross-check clocks before quantitative reuse |
| D05 | `20261006_145805_dead_controller` ends while its last CSV sample is armed | CSV cannot prove disarm after controller termination | Expected evidence boundary for that failure test; use bridge/PX4 records, not interpolation |
| D06 | PX4 ID 83 absent locally; ID 68 also absent within the local numeric series | Logging coverage not complete by ID | ID 83 was reported as an interrupted transfer; query source-card directory later. ID 68's existence/relevance is unknown; gaps alone do not prove a lost flight |
| D07 | ULog trace matching confirms R2–R5b and earlier/gimbal trials; eight meaningful late tests lack a local association | Pi/ground/video evidence retained; ULog completeness remains open | Recover SD-card logs when available; team currently has no source connected. Use the coverage table above, not filenames alone |
| D08 | `session.json` stops at 00:42; `handoff_pwm_final.txt` contains only a command | Handoff is not a complete evidence ledger/PWM readback | Retain as incomplete; later readback exists at `logs/bench/20261011_lean/r2_prerun_pwm.txt` |
| D09 | Exact original-hover deployed dirty source snapshot absent; later full deployment identity incomplete | Commit ID cannot reproduce all runtime code | Retain existing source tarballs/manifests and settings; identify file-by-file source against those archives before causal replay |
| D10 — partially closed | Fifteen reviewed event-aligned camera mappings now published; no shared clock/MP4 capture time | Bounded replay available, but exact timing, single-anchor drift and some identities remain unverified | [Visual review](visual_experiment_review_20261028.md) and clock manifest own offsets/anchors/working windows; R2/R3 probable, single-anchor clips provisional; no frame-exact flight duration claim |
| D11 | No synchronized line tension, loaded actual ring angles, independent altitude or calibrated hand force | Trim, coupling, settling and support state remain partially unidentifiable | Report command/estimate quantities explicitly; these measurements cannot be reconstructed from absent sensors |
| D12 | R11 cell voltages, battery inspection/disposition and independently verified shutdown absent | Battery condition after the event remains unknown | Add team inspection evidence when available; do not infer cell balance from pack average |
| D13 | Latest recorded SITL suite has failures | End-to-end pass cannot be claimed | `out/sitl_prep/run3_stick_curve/suite.log`: 22 PASS / 2 FAIL; `run4_kill/suite.log`: 7 PASS / 1 FAIL. Preserve failures; verify exact source/build and fix test timing before a new pass claim |
| D14 | Seven temporary analysis scripts recovered to `logs/analysis/20261011_recovered/` with machine-specific paths normalized | Algorithms now preserved, but historical model tables have not been rerun/validated | `recovered_analysis.json` records original and archived hashes; scripts were not executed. Use the current report's reproducible metrics, and label older predictions historical |
| D15 | Source Pi/SD and off-device backup not audited | Local catalogue cannot certify global completeness | Later read-only source inventory and hash comparison; no need to power hardware for this document audit |

The initial file audit found one top-level MCAP framing failure out of 62 copies and no malformed CSV rows. After canonicalization, all 55 retained MCAP files pass this framing/footer check; the incomplete prefix was replaced, not repaired by inventing data. File-size/hash equality proves equality to the compared copy only. The retained handoff tarball's 65 regular members were streamed and matched to canonical files; other tarballs are indexed but not exhaustively validated internally. A clean bag footer is not proof of no message drops.

## 9. Reproduction and future archiving

From the repository root, with dependencies installed:

```bash
python tools/analysis/video_catalog.py
python tools/analysis/session_20261011.py
python tools/analysis/flight_evidence.py
python tools/analysis/verify_cleanup.py
python tools/analysis/ulog_coverage.py
python tools/analysis/archive_audit.py
python -m pytest tests/test_archive_audit.py tests/test_ulog_coverage.py tests/test_flight_evidence.py -q
```

`video_catalog.py` requires PyAV and Pillow; session plotting requires NumPy/Matplotlib; `flight_evidence.py` additionally uses SciPy and PyYAML; the archive tool uses NumPy, PyYAML and pyulog. Tools read preserved inputs and overwrite only named derived outputs. They do not contact the vehicle. The twelve focused evidence/archive tests passed on 2026-10-15, including protection against false settling at an upright crossing, short recording tail, throttle change and unknown onset. Run the file inventory last so it hashes the finished derived outputs. The archive tool skips symlinks/junctions and cache/build dependency trees; it never rewrites raw records.

Future run packages should retain: complete run ID; actual configuration/firmware and source file manifest; launch arguments; fixture and battery identity; observer notes; expected versus collected topics; startup/arm/stop events; original CSV/bag/ULog/video hashes; clock mapping with uncertainty; predeclared success windows and abort criteria; all excluded intervals and reasons. Declare successful flight intervals and whole-run outcomes separately. Reserve independent, matched runs before comparing gains. These are research-record requirements, not new automatic flight-stop logic.
