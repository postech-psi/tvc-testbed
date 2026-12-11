# Figure and poster style

The team's preferences for the paper figures and the conference poster, as given up to 2026-11-10. They apply to anyone, human or AI, who makes or edits a figure. Figure citation is in `AGENTS.md`, section 4. The decks and posters themselves stay outside the repository.

## All figures

- Check every new or edited figure against these rules, and against the other figures, before showing it.
- Render several variants and compare them before choosing. Keep iterating toward a finished piece; "good enough" is not the stop.
- Leave the team's own on-slide Korean notes untouched.
- Photo sequences show clearly different states. Choose frames by comparing candidate sets (time, logged error, sharpness).
- Evidence of recovery is a real flight record synced to video, with hand contact stated. No illustrative data.

## Paper figure deck

Files: `Downloads/TVC·UGRP/논문 피규어` on the team's laptop; rebuild scripts in `revision_20261104/build`. The group guide there is `1_RG_FG.pptx`.

| Item | Rule |
|---|---|
| Text | Arial 7 pt bold labels and tick labels, 8 pt bold panel letters, **all text black**, few words |
| Lines | Ticks in, 0.75 pt keylines ending in a round dot, 1.5 pt scale bars |
| Colour | Inner gimbal blue, outer gimbal orange, thrust, power and "this work" crimson. No vermillion power lines |
| Diagrams | Zone the blocks (as in LEO, Science Robotics). Cut every word that is not a part or signal name. No kill switch or stop logic. Power boxes stacked vertically. Future motion capture and RTK GNSS dashed |
| Hardware panels | Show how the mechanism moves: hinge axes, rotation arrows, links (as in the bike-robot and RAVEN papers) |

## Conference poster (KSAS)

Files: `Downloads/TVC·UGRP/ksas_poster_kit` on the team's laptop, with its own handoff in its `CLAUDE.md`. Its colours differ from the paper deck's.

### Before editing

The team edits the `.pptx` by hand between requests. Find the newest saved file in `output/` and Downloads, compare it with the last build, and build on the team's file. Keep their wording; fix only spacing and Korean particles unless asked, and list each change.

### Pictures of the vehicle

- Only real photographs (video frames, multi-exposure composites of registered frames). Never the CAD model drawn at logged states.
- Run `camera_motion.py` first to find windows where the hand-held phone was steady, and composite only those. Show other moments as same-scale frame strips linked to the log.
- Attitude outline: a 2.8 pt white line with a soft dark edge and a 15 % white fill; the reference vertical a 1.4 pt white dash with a dark edge, extended 10 % past the box. No white halos around coloured lines, no dimming of the photo.
- Face mosaics no heavier than needed: block `max(11, w/9)`, checked by eye.

### Layout and colour

- One style for all figures (`pfig_v17.py`): measured traces and thrust map crimson `#B0124A` (header crimson `#A70346`), pushes and comparisons cobalt `#2F7DC4`, other data light grey. No navy, no viridis.
- Ring colours follow Fig. 1c: inner cobalt, outer crimson.
- Light grey is for context lines only; grey dashed for references and limits; tolerance and target bands light crimson. The featured push in Fig. 5 stays crimson.
- No grey text, no empty plot space, the same photo-number markers everywhere.
- A black 1.0 pt frame on every figure, content inset 3 mm (Fig. 2 also 3.2 mm top and bottom). Panel bottoms aligned.
- Tick labels: one precision per axis, zero as "0", a true minus sign.
- Name signals as in the code (motor commands `u_A`, `u_B`).
- No safety-stop or mode-name boxes. Control diagrams follow the paper's Fig. 1F loop style.
- Characterisation uses colour maps of measured data.
- Fig. 1c gimbal: keep the tilted-ring drawing and improve it in place only. Name the rings directly, draw the motors, short travel arrows at the motors (inner toward x_B, outer toward y_B). x_B points lower left and y_B lower right, as in panel b; the outer ring is pinned on x_B, the inner on y; the inner ring is blue like the CAD cylinder. Mark both pushrods on the gimbal CAD and keep the CAD large.
- Render through PowerPoint and confirm every box ends at 835 mm.

### Content and wording

- Real, best results. No summary band, number tiles or research-question box, no "1 of 4" tallies, no "same/other flight" phrasing.
- Say "position control" and "altitude control", not "hold". Say "free flight", not "tether-free".
- Report only properties that define the control problem, labelled precisely: "−3 dB bench bandwidth", not "servo delay" taken from a model fit.
- Introduction: indoor safety-line tests to free flight, with the framing of the mid-term report. Next steps come from the signed mid-term report.
- The through-line: the same control problem as a landing rocket, then the measured model, free flight, and the next fair comparisons.
- Each paragraph opens with its point, gives concrete numbers and links to the next. Captions say what to notice. Avoid generic AI prose and chains of "~하고자 한다", "다양한", "기반", "확인하였다".
- Use professional top-lab posters as references, not undergraduate ones.
