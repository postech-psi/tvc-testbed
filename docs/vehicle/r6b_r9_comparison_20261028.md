# R9 and R6b: same controller, different recovery

**November 3 follow-up.** The onboard logs that were missing at the time of this review have since been recovered. See the [matched PX4 results, replay and predictive tests](r6b_r9_validation_20261103.md) for the later evidence.

Reviewed 2026-10-28 from the preserved Pi records, actual team videos and the team's direct clarification: **“The overhead safety string was slack” in R9.** This is a reported physical observation, not a numerical force measurement. R6b's line loading during its final upset remains unknown. No vehicle settings or raw records were changed in this review.

**2026-11-04 follow-up:** the newly supplied older folder is byte-identical to the existing 15 videos/two photos. The [video/contact audit](video_session_20261104.md) reviews hand input preceding both selected returns and retains the team's clarification that sudden large rotations/reversals in the old tests often involved tether forces. This does not revoke the specific earlier R9 slack-line observation or its quiet-flight evidence, and does not establish equal disturbance force or measured event-specific tension. The recorded crossing-speed/rebound difference below remains valid.

R9 deserves greater prominence as the **strongest available sustained candidate attitude-and-recovery demonstration**. It contains quiet tracking and repeated returns following disturbances with a team-confirmed slack safety line. It should not be described as merely a line-supported pendulum. R6b is a useful comparison because it used the same attitude controller, and it also recovered earlier disturbances. Its last return amplified instead of damping.

- [Narrated comparison](../../out/r6b_r9_review_20261028/R9_and_R6b_review_narrated.mp4), [audio only](../../out/r6b_r9_review_20261028/R9_and_R6b_narration.mp3) and [captions](../../out/r6b_r9_review_20261028/R9_and_R6b_narration.srt): synthesized English narration timed to the same 41-second edit. Spoken peaks are rounded to 38 and 10 degrees; the figures retain exact values.
- [41-second comparison edit](../../out/r6b_r9_review_20261028/R9_and_R6b_review.mp4): actual footage, an eight-second quiet R9 interval, two separate disturbances at half speed, and the measured return. This edit is silent; source sound remains in the full clips.
- [Interactive review](http://127.0.0.1:8874/out/visual_review_20261028/index.html#r9-followup), with full clips and independent camera/controller clocks.
- [Reproducible measurements and input hashes](data_catalog/r6b_r9_review_20261028.json).

## What changed between the runs

The archived launch arguments select `candidate`, `vertical:=stick`, `motor_limit:=0.9` and `pilot_lean_supported:=true` in both runs. Deep comparison of the active YAML sections finds:

| Item | R6b | R9 | Interpretation |
|---|---|---|---|
| Lateral angle P; rate P / I / D | 3; 6 / 4.8 / 0 | Same | No attitude PID retune between these runs |
| Command low-pass; integral contribution bound | 3.5 Hz; 2 rad/s² | Same | Same bounded-integral profile |
| Roll settings, geometry, PX4 settings, `flight.yaml/control` | Archived values | Same | No recorded change in these settings; axial torque cap remains 0.04 N m |
| Residual moment map; old trim feedforward | Identity; disabled | Same | The old fitted cross-axis inverse was not flown |
| Normalized throttle knee and requested weight there | 0.50 → 1.00 W | 0.25 → 0.85 W | Gentler command adjustment around hover, especially below the old knee |
| Requested thrust in the selected late excursion | 0.988 W | 1.080–1.092 W | Different operating point; these are requests, not measured force |
| Median pack voltage in that excursion | 11.526 V | 10.815 V | Actual thrust cannot be compared using requests alone |
| Controller step median / maximum in active fly phase | 9.98 / 19.97 ms | 9.98 / 19.97 ms | No recorded long computation stall explaining the different returns |

`W` means the archived reference weight, 11.510073 N. CSV fits to steady requested thrust versus normalized throttle reproduce the curves: R6b `F/W = 2q` below its knee; R9 `F/W = 0.716667 + 0.533333q` above its knee. Thus the gentler curve actually appears in the records, rather than only in a settings snapshot. It reduces the below-old-knee slope by 3.75 times; above the old knee the slopes are already similar. Both runs retain the same 0.9 W integral-enable threshold, and both selected late excursions are above it.

Both run versions report the same base commit with uncommitted changes, from different deployment times. Equal active settings and the dated deployment ledger support the comparison; they do not establish byte-identical complete runtimes. Exact dirty deployment provenance remains an archive gap.

The ledger also records a PX4 reboot at about 04:12:46 KST after R8b, before R9, to address R8b's estimator offset. R6b already had quiet level portions. There is no controlled evidence that this reboot caused the R6b/R9 recovery difference. Additional `fast` and `retuned` profiles exist in R9's gains file, but R9 selected neither.

## What the video and Pi records establish

The R9 video shows prolonged upright portions separated by people reaching toward the vehicle and later visible excursions. The team confirms its overhead line was slack. A newly selected quiet window, **[25,33) seconds after arm**, spans 7.998 sampled seconds: maximum tilt **1.85°**, target-error RMS **1.00°**, lateral-rate maximum **10.34°/s**, and **no recorded gimbal-command saturation**. It corresponds approximately to camera [15.09,23.09) s, with the published ±0.80 s working alignment window.

This is a post-hoc, video-led selection. It differs from the older neutral-stick/thrust-gated R9 subset (7.15 eligible seconds, 1.08° error RMS). Neither duration is independently measured total airtime. The full R9 record has about 92.06 sampled seconds of armed, positive-request fly phase and includes repeated disturbances; that number must not be renamed 92 seconds of unsupported hover.

The key comparison is the return through vertical, rather than initial tilt alone:

| Selected response measurement | R6b final upset | R9 late response |
|---|---:|---:|
| Analysis window, seconds after arm | [61.20,62.75) | [93.40,96.65) |
| First total-tilt peak | 15.64° at 61.524 s | 17.45° at 93.865 s |
| Opposite-side total tilt | **37.64°** at 62.302 s | **9.63°** at 95.223 s |
| Signed rebound / initial projection | 2.36 | 0.55 |
| Lateral rate at the first near-vertical projection crossing | **112.79°/s** | **44.12°/s** |
| Actual total tilt at that crossing | 1.52° | 0.92° |
| First continuous negative inner-ring request-limit span | 0.819 s | 0.130 s; another 0.330 s later |
| Recorded gimbal-saturated samples in selected window | 85.2% | 25.3% |

![R6b and R9 excursion, rate, ring request and thrust comparison](../../out/r6b_r9_review_20261028/excursion_comparison.png)

The signed angle projects the world-frame body-axis tilt vector onto the initial excursion direction. It avoids mistaking a change in heading for an opposite-axis recovery. Opposite total tilt and signed projection are different quantities: R6b's opposite projection is −36.92°, with total tilt 37.64°; R9's is −9.60°, with total tilt 9.63°. The two inputs are unmeasured and unequal. Their selected initial peaks are similar in angle, not matched in force, direction or angular momentum.

R6b's large opposite peak occurs at 62.302 s, **before** its first requested-thrust reduction exceeding 0.005 W at 62.792 s and before it drops below 0.9 W at 62.812 s. The initial amplified return therefore cannot be blamed on the pilot cutting thrust. Later thrust reduction can affect the continuing motion. R6b's whole active-run peak of 170°/s is a subsequent response peak, **not a measurement of the original hand push**.

## Why R6b could fail where R9 recovered

The directly observed difference is much more angular speed on the return, while ring requests are constrained. Passing upright at 113°/s leaves substantially more motion to brake than passing it at 44°/s. A controller can recover one 16–17° excursion and overshoot another of similar angle when its return velocity, external torque and actuator response differ. The records demonstrate this state difference; they do not identify a unique source of it.

A further October 28 check resolves part of the command path. For body y, calculate the unfiltered proportional acceleration term as `6 * (rate_target_y_dps - rate_y_dps)`. The archived candidate bounds the integral contribution to ±114.59°/s² (2 rad/s²), with derivative gain zero. At 61.6235 s, P is +162.81°/s², so even the most opposing permitted integral cannot make the unfiltered demand negative. Yet the bounded ring command's geometric model still produces −65.96°/s² about y. The modeled command becomes positive at 61.6435 s. This is consistent with the whole-output low-pass retaining its earlier inward command as braking demand develops. It is a calculation from the archived law, limits and recorded states/requests, not a direct measurement of the runtime's internal integral or physical torque.

At the near-vertical crossing (61.7732 s), the y-axis P term is +658.79°/s², while the ring request is limited and its geometric model yields only +221.70°/s². Even the maximum opposing integral leaves more demand than that modeled command can supply. Thus the controller is already asking for more braking; simply increasing the gain cannot enlarge the permitted ring travel at that instant. Actual braking can additionally differ because loaded ring position, delivered force and external torque were not measured. R9's corresponding P term is +198.13°/s² and its modeled y-command +244.73°/s² at a much lower measured return rate. These are instantaneous modeled command values, not measured maximum actuator capabilities or a causal matched-input comparison.

For scale only, a constant hypothetical braking acceleration of 200°/s² would require `rate²/(2*acceleration)`, about **31.8° versus 4.9°** of travel from those speeds. This is a kinematic illustration, not a measured braking capability or a prediction for this vehicle. Request saturation and the common command filter limit how quickly corrective requests can change; measured loaded ring positions and delivered thrust are absent.

Several causes remain plausible, without being isolated:

- R9 operated at a higher nominal requested thrust. The changed throttle curve made sustained adjustment easier. Its lower voltage and the fixed thrust map prevent treating that command difference as a measured increase in control authority.
- If R6b's line became loaded, an additional restoring torque could accelerate the return or alter the coupled motion. That is conditional: R6b's tension was not measured or confirmed. R9's confirmed slack line must not be used as an explanation based on line support.
- Hand contact direction, duration, angular impulse and any translation were not recorded. Similar initial peak angles do not establish identical disturbances. Actual loaded servo response and moving-stack dynamics also remain unresolved.

The comparison does **not** establish that the candidate gains alone fixed the earlier issue, that a reboot fixed it, or that R6b necessarily received a stronger initial push. It does establish that R9's same candidate controller can stabilize this build in the observed slack-line condition, with better damping of the selected return than R6b's final event.

## Settling and cross-axis coupling

R9's success and the earlier observation of slow settling coexist. Under the previously declared target-error ≤3°, lateral-rate ≤10°/s and one-second confirmation dwell, seven R9 returns take **2.59–7.29 s, median 4.03 s**; R6b has two completed returns, 6.70 and 5.41 s. The last combined episodes are censored by subsequent inputs or throttle/gate exit. Repeated pushes may occur within an episode. A smaller opposite peak is evidence of damping, not a new isolated-impulse settling-time estimate.

R9 demonstrates workable two-axis closed-loop stabilization with an identity residual map and no old cross-axis inverse. This weakens a claim that the old large fixed mixing must always be compensated for the rebuilt vehicle to stabilize. It does **not** establish zero physical coupling or identify which part of the rebuild/controller change removed the old failure mode. The earlier blocked comparisons on R2/R5b/R6b still do not justify adding the fitted cross terms. Ring requests are not measured ring angles, and residual motion can contain gyroscopic, moving-stack, support and external-input effects. See [the quantitative coupling review](research_archive_20261011.md#63-does-the-new-build-evidence-require-a-cross-axis-correction).

## Sources, synchronization and reproduction

| Run | Preserved Pi folder | Original video | Published clock relation |
|---|---|---|---|
| R6b | `logs/pi/20261010_183920_hover_r6b_candidate/` | `logs/video/20261011/KakaoTalk_20261011_034129245.mp4` | log = camera +3.99 s; working window ±0.75 s |
| R9 | `logs/pi/20261010_191332_hover_r9_candidate/` | `logs/video/20261011/KakaoTalk_20261011_041645072.mp4` | log = camera +9.91 s; working window ±0.80 s |

These remain event estimates, not frame-exact synchronization; R9 has only one retained clear audio anchor. Do not locate physical hand release at a single controller sample. The focused edit shows each original camera clock independently, not a common simultaneous trial. Another hand approach occurs near the end of the selected R9 video excerpt; do not treat the entire excerpt as one isolated free decay.

Run `python tools/analysis/r6b_r9_review.py`, then `python tools/analysis/visual_review.py prepare`, followed by `python tools/analysis/r6b_r9_movie.py` and `python tools/analysis/visual_report_pdf.py`. The first command reproduces the JSON and two comparison figures; the latter commands update derived presentation assets. The active settings, CSV SHA-256 values and direct team observation are retained in the JSON. Missing R6b/R9 ULogs remain deferred; no new hardware test is needed to preserve these conclusions.
