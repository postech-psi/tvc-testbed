# The experiment, in view

Prepared October 28, 2026. This is the visual entry point to the [research evidence dossier](research_archive_20261011.md), using the team's actual camera files and preserved controller records. The [bring-up log](../bringup_log.md#current-state) remains the current-state owner.

## Start watching

- [Narrated R9/R6b presentation](../../out/r6b_r9_review_20261028/R9_and_R6b_review_narrated.mp4): the 41-second comparison with synthesized English voice-over, optional English captions and [separate MP3](../../out/r6b_r9_review_20261028/R9_and_R6b_narration.mp3).
- [R9/R6b focused comparison](r6b_r9_comparison_20261028.md) and [41-second evidence edit](../../out/r6b_r9_review_20261028/R9_and_R6b_review.mp4): R9 quiet flight with a team-confirmed slack safety string, and the different return in R6b using the same candidate controller. The edit is silent; full clips retain source audio.
- [Annotated experiment film](../../out/visual_review_20261028/TVC_experiment_film.mp4): 5 min 12 s, 1280 x 720, H.264 video with AAC source sound and 22 chapters. It follows the earlier shake/hover investigations, R2-R11 progression, successful rises, disturbed recovery and the final power event.
- [Illustrated report](../../out/visual_review_20261028/TVC_visual_report.pdf): 20 landscape pages, with both actual setup photographs, selected source frames, complete-run traces, a worked synchronization example, camera register and evidence limits.
- [Interactive atlas](http://127.0.0.1:8874/out/visual_review_20261028/index.html#all-videos): updated November 7 with a date-grouped library of all 30 received experiment clips (October 11, November 3, 4 and 6), search and full-duration playback. The reviewed 0.233-second setup fragment stays preserved but is omitted from this list at the team's request. Six selected historical examples retain their synchronized plots, and the November 6 section retains its eight-flight analysis. The original 15-camera reconstruction remains documented below; selected analysis examples are owned by the [video follow-up](video_session_20261104.md). If the local server is not running, use [START_REVIEW.cmd](../../out/visual_review_20261028/START_REVIEW.cmd). [Library operation and date provenance](../GUIDE.md#visual-experiment-review).

The date-grouped library also synchronizes every experiment clip with its recorded log plots immediately to the right of the video. It uses 27 shared run traces and each of the 30 cameras' reviewed offsets. Selecting a plot point seeks the video; the video clock drives the cursor and displayed values. Missing original coverage remains blank, and U115's PX4/ground reconstruction is identified. [Source and operation details](../GUIDE.md#visual-experiment-review).

The film and PDF are standalone deliverables. The atlas needs its neighboring `assets/`, `video/`, `data.js` and `film_chapters.js`; the date library additionally uses the local server and generated `out/video_library/traces/`. Original-source links require the surrounding repository. All large outputs live in ignored `out/`; original MP4/JPEG and flight records remain in `logs/`. Neither Git nor the documents alone backs up these assets.

## What the presentation changes

The narrative starts with the actual fixture, explains the observation/estimate/command distinction, then shows the decisions in chronological order. Source footage is not replaced with generated flight imagery. Crops are labeled and the film retains full-frame context beside the portrait detail views. Original camera presentation time and estimated controller time are always separate fields. Original source sound is retained in footage segments; chapter cards use silence. Explicit cuts, including R11 time jumps, are recorded in [film_chapters.json](../../out/visual_review_20261028/film_chapters.json).

R6, both R7 selected intervals and R10b receive an on-screen low-tilt-window banner when the estimated cursor enters the previously declared log window. The full run's later swing is retained. This labels selected data, not measured zero line tension or unsupported airtime. Archival plots represent earlier experiments for which the supplied camera set contains no matching footage; they are explicitly labeled.

## Synchronization and experiment identity

The [reviewed manifest](data_catalog/video_sync_20261028.json) owns all 15 run associations, source MP4 SHA-256 hashes, offsets, individual anchors, residuals, working tolerances and caveats. The equation is:

```text
controller seconds after first armed sample = video presentation seconds + offset
```

The AAC audio is decoded using presentation timestamps and 50 ms frequency-band energy bins. Motor-request/audio-envelope level and derivative comparisons generate competing candidates; these are retained in `out/visual_review_20261028/audio_candidates.json`. Camera footage and background-stabilized central-ROI image-change energy provide corroboration, not calibrated attitude or a force measurement. Human occlusion, translation and line motion contaminate that visual signal.

Five command/audio transitions support R7's +7.20 s offset. Their largest retained residual is 0.050 s, while the published working window is deliberately wider at +/-0.40 s. The late louder transient at 37.275 s is rejected as the final stop anchor; the matching reduction is 36.075 s. The two R10b cameras' offsets differ by 7.40 s, consistent with their camera-to-camera audio lag. R8b's pair differs by 8.75 s.

This is **bounded event alignment, not certified frame-exact synchronization**. There is no shared hardware clock or recorded sync pulse. Command-to-sound delay, camera audio processing, source-topic timing and envelope selection are not eliminated by a small residual. Working windows span +/-0.40 to +/-0.80 s; they are neither statistical confidence intervals nor proven bounds outside the anchors. Unit time scale is assumed; no drift correction is fitted. R2/R3 identities remain probable because their timed motor profiles resemble one another. R6, R9 and the far R11 camera have only one clear retained audio anchor and remain provisional in alignment.

All of these distinctions appear in the viewer and film. The October 28 direct team observation that R9's overhead safety string was slack is recorded separately in the [focused comparison](r6b_r9_comparison_20261028.md); it improves support classification without becoming a numerical force measurement. Adding a camera overlay alone does not upgrade estimator accuracy, gain ranking, trim or coupling conclusions. The missing eight late ULog associations remain deferred.

## Reproduce

From the repository root:

```bash
python tools/analysis/video_sync.py
python tools/analysis/finalize_video_sync.py
python tools/analysis/r6b_r9_review.py
python tools/analysis/visual_review.py prepare
python tools/analysis/visual_review.py proxies
python tools/analysis/r6b_r9_movie.py
python tools/analysis/narrate_review.py
python tools/analysis/visual_report_pdf.py
python tools/analysis/visual_movie.py
python tools/analysis/visual_review_server.py --open
python -m pytest tests/test_visual_review_server.py tests/test_flight_evidence.py tests/test_archive_audit.py tests/test_ulog_coverage.py -q
```

The finalizer's explicit reviewed anchors are part of the research input, not an automatically inferred truth. `video_sync.motion_features(path)` reproduces the image-change feature arrays if required. Browser-compatible proxies are derived from the original camera files, with source audio. The original files are never overwritten. PDF/film builders write only named derived outputs and use local fonts. Dependencies: Python, NumPy, SciPy, PyYAML, PyAV, Pillow, Matplotlib, OpenCV, ReportLab and imageio-ffmpeg; the latter supplies FFmpeg. PyMuPDF was used for PDF rendering QA. No ROS/PX4/hardware runtime is involved.

Validation on October 28: the original 19-page PDF and the revised 20-page PDF were rendered and reviewed, run-page text/caption overlap corrected; the entire final video/audio decoded with FFmpeg with exit code 0. The browser decoded camera and film media, sought R7 camera 12.80 s to controller 20.00 s, switched R10b cameras and sought camera 21.91 s to controller 24.50 s, handled R10's record-only state and navigated film chapters. HTTP byte-range support was added after browser inspection found the initial server's seekable range was zero. Fifteen focused evidence/archive/server tests passed. These are presentation/archive checks, not a new flight or SITL qualification.

The revised PDF adds a dedicated R9 page and a measured R6b/R9 comparison. The atlas defaults to R9 and links its newly selected quiet window. The original 311.5 s full film retains its initial narration; the separate 41 s follow-up carries the R9 correction and should accompany it.

Narration reproduction additionally uses `edge-tts` 7.3.1 and the Microsoft online English neural voice `en-US-AndrewMultilingualNeural`. Only the authored narration text is sent to that speech service; footage and experimental logs stay local. The [script](../../out/r6b_r9_review_20261028/narration_script.md) and [timing/voice receipt](../../out/r6b_r9_review_20261028/narration_manifest.json) record the voice, per-section timing, tempo adjustments and output hashes. Sentence timing comes from the speech service, adjusted for endpoint trimming and tempo; VTT serves browser captions and SRT/mov_text accompany the downloadable file. The silent comparison and original source sound remain available.

The [visual build manifest](data_catalog/visual_build_20261028.json) records final output/source hashes, dependencies and checks. Temporary segment encodes are reproducible intermediates; their removal does not remove original or final research evidence. No raw input deletion, hardware command, parameter change, public upload, commit or push was performed.
