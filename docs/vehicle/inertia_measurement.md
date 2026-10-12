# Inertia measurement: method, video processing, calculation and results

Measured 2026-10-04, before the hover impact. This report owns the pendulum setup, every trial, video processing, calculations and uncertainty. Geometry/raw leg loads are in [mass_properties.md](mass_properties.md). Current software architecture is in [GUIDE.md](../GUIDE.md); current readiness is in the [bring-up log](../bringup_log.md#current-state).

The status words are those of `mass_properties.md`: **Measured**, **Assumed**, **Derived**, **Pending**.

## 0. Summary

| Quantity (about the vehicle's own CG) | Value | Status |
|---|---|---|
| **Izz**, thrust axis | **6.09e-3 kg m^2**, +/- 1.3 % | Derived from 10 video trials (T = 1.1077 s). The superseded design value was 1.957e-3, so the built vehicle is 3.1 times larger |
| **Ixx** | **0.0336 kg m^2**, likely range 0.0312 to 0.0360 | Derived, +/- 7 %. The pivot offset above the vehicle top (30 mm) was confirmed by the team on 2026-10-04 (5.3). The design value is 0.0226 |
| **Iyy** | **0.0350 kg m^2**, likely range 0.0326 to 0.0373 | Derived, +/- 7 %, same basis. The design value is 0.0226 |
| Ixy, Ixz, Iyz | | Not measured |

Four things to know before using these numbers:

1. **The periods are precise; the inertias are less so.** The sets have a spread between trials of 0.01 to 0.12 % (4.2). The lateral inertias carry 7 % because they depend on distances measured to a few millimetres (5.2.4).
2. **The pivot offset is confirmed; the vehicle CG height is now the weak input.** The team confirmed on 2026-10-04 that the pivot is 30 mm above the top of the vehicle (a rough reading of one video frame had suggested more, 5.3; the team's measurement is used). Each millimetre in that offset or in the 449 mm from the vehicle top to the CG still moves Ixx and Iyy by about 0.0005 kg m^2 (1.4 %), and the 449 mm is known to only +/-4 mm. That is where the 7 % comes from.
3. **The design inertias were too low on all three axes** (Izz by a factor of 3.1, the lateral ones by about 1.5). That is consistent between axes, but a common error in the CG heights would shift both lateral values together.
4. **Use these as pre-impact estimates with uncertainty.** Products of inertia were set to zero by team decision. Gross frame directions were checked later, but this does not validate CG-to-thrust geometry. Repair changes may require new measurements.

## 1. What is measured, and about which point

Two different pendulums were used. Neither measures the inertia about the vehicle CG directly; both need a correction, which is the point of sections 5.1 and 5.2.

| Test | Axis | What swings | What the period gives | Step to the vehicle CG |
|---|---|---|---|---|
| Bifilar twist | vertical, through the vehicle CG (the thrust axis) | the vehicle alone, hung on two strings | Izz about the string axis | none, if the strings are centred on the CG (checked in 5.1) |
| Physical pendulum, "Ixx" runs | horizontal, through the pivot above the vehicle | vehicle plus top holder | inertia of vehicle plus holder **about the pivot** | pivot to combined CG, then remove the holder, then combined CG to vehicle CG (5.2) |
| Physical pendulum, "Iyy" runs | same, with the vehicle turned 90 degrees about the vertical | same | same | same |

The body axes are those of `mass_properties.md` section 2 (project body frame). That the "Ixx" and "Iyy" runs swing about body x and y is the team's labelling; it was not independently checked.

## 2. Test setups

### 2.1 Izz: bifilar

Vehicle without the holder, thrust axis vertical, hung on two strings, twisted by hand and released (team).

| Quantity | Value | Status |
|---|---|---|
| Mass | 1173.325 g | Measured (4 weighings, `mass_properties.md` 3.1) |
| String length L | 224 mm | Measured |
| String spacing at the vehicle | 121 mm | Measured |
| String spacing at the rig | 126 mm | Measured |

The strings are slightly non-parallel (121 against 126 mm). The team's decision is to treat the geometry as ideal. Whether anything else hung with the vehicle (clips, hooks) was not recorded.

### 2.2 Ixx and Iyy: physical pendulum with the top holder

The vehicle hangs under the **top holder** from a pivot on the rig. What the video frames show (Iyy and Ixx runs, and the holder clips):

- A bracket fixed to the rig carries a pivot hole whose axis is horizontal and **points at the camera**, so the swing is in the image plane.
- Below the bracket hangs a flat cylinder (the "disk"), 135 mm in diameter and about 13 to 15 mm thick (read from the frame). Two small cylindrical pegs of 6 g each hang from it near the left and right edge, 16 mm inside the rim (team description; 177 px apart in the frame, which is 101 to 104 mm depending on the pixel scale, against 103 mm from that description).
- In the Iyy runs the vehicle's two posts attach to the two pegs, one at each side of the image. In the Ixx runs the vehicle is turned 90 degrees, so the two posts line up front to back and one rod shows. This is an inference from the frames, not stated by the team.

Geometry, all as heights above the **vehicle's own CG**, the origin of the chain in 5.2:

```
pivot            479.0 mm   = 449 (vehicle top above CG) + 30 (pivot above vehicle top)
holder CG        463.0 mm   = 449 + 14 (team estimate: 14 mm above the vehicle top)
vehicle top      449.0 mm
combined CG       26.5 mm   (CG rise with the holder on)
vehicle CG          0
```

| Input | Value | Source |
|---|---|---|
| Vehicle mass m_v | 1.173325 kg | `mass_properties.md` 3.1 |
| Holder mass m_h | 0.073 kg, includes everything above the vehicle top (pivot hardware, bolts) | Team, 2026-10-04 (confirmed) |
| Vehicle top above the vehicle CG | 449 mm | Measured, `mass_properties.md` 3.2 (known error: 2 mm against the overall height) |
| Pivot above the vehicle top | 30 mm | Team, 2026-10-04. **Not re-measured; see 5.3** |
| Holder CG above the vehicle top | 14 mm | Team estimate, 2026-10-04 |
| CG rise with the holder (z_c) | 26.5 mm | Measured, hand-held string balance, resolution not stated |
| Holder disk | diameter 135 mm, remaining mass 73 - 12 = 61 g | Team description |
| Two pegs | 6 g each, 16 mm inside the rim (centres 51.5 mm from the axis) | Team description |
| g | 9.81 m/s^2 | `vehicle.yaml` |

### 2.3 The videos

Phone video, **no marker on the vehicle**. Whether a tripod was used is not stated. 19 KakaoTalk photos in the same folder were not reviewed for this document.

| Set | Files | Format | Frames per video | Length |
|---|---|---|---|---|
| Ixx | `Ixx 1` to `Ixx 5` | 1080 x 1920, 29.99 fps average (variable) | 971 to 1278 | 32.4 to 42.6 s |
| Iyy | `Iyy 1` to `Iyy 5` | 1080 x 1920, 29.99 fps average (variable) | 1096 to 1296 | 36.5 to 43.2 s |
| Izz | `Izz 1` to `Izz 5` | 1920 x 1080, 30.000 fps | 785 to 934 | 26.2 to 31.1 s |
| Izz, second camera view | `Izz 1 (2)` to `Izz 5 (2)` | 1080 x 1920, 30.000 fps (30.015 on `Izz 5 (2)`) | 838 to 950 | 27.9 to 31.7 s |
| Not usable | `Ixx holder`, `Iyy holder`, `Iyy holder (temp)`, `KakaoTalk_20261004_041528125` | | | 22 to 30 s |

The Izz sets are two camera positions for the same five twists, or at least two sets of five; which it was is not recorded. The unusable clips are explained in 4.4.

The frame rate is variable in the Ixx and Iyy files (29.993 fps average). The processing uses each frame's own timestamp, never `frame / fps`.

## 3. From video to period

The method needs no marker, no region of interest and no calibration: the whole frame is the signal.

### 3.1 Idea

While the body swings steadily, the dominant change between frames is the swing itself, so the first principal component (PC1) of the frame stack oscillates at the swing frequency. A person's hands, the release, and the hand that stops the swing at the end are other changes, but they are irregular, so a stretch of regular oscillation can be found automatically and the rest dropped.

### 3.2 Pipeline (`tools/measure/pendulum_period.py`, exact parameters)

1. **Decode** with PyAV. Convert every frame to grey and resize so the long side is 240 px (135 x 240 portrait, 240 x 136 landscape). Frame time is the stream timestamp times the time base.
2. **Gram matrix.** Stack the frames as rows of X (frames by pixels) and form G = X Xᵀ once.
3. **Find the swing.** Slide a window of **8.0 s** in steps of **1.0 s**. For each window, centre its block of G (C G C with C = I - 11ᵀ/n) and take the leading eigenvector scaled by the square root of its eigenvalue; that is PC1 for the window. Take its spectrum (Hann window, zero-padded 8 times). Find the peak frequency f0 between 0.25 and 3 Hz. The **score** is the power within +/-0.1 Hz of f0 divided by the power between 0.05 and 4 Hz. The window with the highest score is the starting window.
4. **Swing signal.** From that window take the spatial pattern of PC1 and project **every** frame onto it, giving one number per frame, s(t), for the whole video.
5. **Grow the window.** Find the upward zero crossings of s(t) minus its mean in the window, by linear interpolation between frames. Take the median interval as the period. Extend the window to the right and then to the left, one crossing at a time, while the next interval is within **+/-10 %** of the median and the amplitude in it exceeds **20 %** of the window's 95th-percentile amplitude. The hand release and the hand catch stop the growth.
6. **Drop the start.** Discard the first **3 cycles** of the window (`--skip 3`, the default). The effect of this choice is in 4.3.
7. **Two period estimates** over what is left, with n cycles = number of upward crossings minus 1:
   - **Zero-crossing regression.** Least-squares fit of `t_k = t_0 + k * T` to the upward crossing times; the slope is T.
   - **Decaying periodic fit.** Fit `s(t) = exp(-r t) * sum over h = 1 to 3 of (a_h cos(h w t) + b_h sin(h w t)) + c`, with w = 2 pi / T. Only T and the decay rate r are searched (nonlinear least squares); the amplitudes are solved linearly at each step. The harmonics are there because the waveform is flat-topped (3.3).
8. **Trial value** = the mean of the two estimates. The tool also fits the first and the second half of the window separately and reports how much they differ.
9. **Group value** = the mean of the trial values of a set; the spread is the sample standard deviation (n - 1) between trials.

Software on 2026-10-04: Python 3.13.14, PyAV 18.1.0, NumPy 2.4.3, SciPy 1.17.1, Matplotlib 3.10.8. The tool writes one PNG per video (swing signal with the chosen window, data with the fit, crossing residuals, spectrum) and `results.csv`. The PNGs of this run are in `pendulum_out_skip3` next to the videos, not in the repository.

### 3.3 Shape of the signal

PC1 is a pixel-intensity signal, not a position. It saturates when the vehicle moves further than the width of its own edges, so the waveform is flat-topped and its spectrum has a third harmonic (about 2.0 Hz for the 0.68 Hz swing of the Ixx runs). That is harmless for the zero crossings, which sit where the vehicle is fastest, and is why the fit carries harmonics. The harmonics changed the fitted period of Ixx 1 by only 0.0003 s (1.4724 to 1.4721 s, no cycles dropped), so the saturation is not what causes the 0.2 to 0.4 % disagreement of the estimators on the shortest trials (4.4).

### 3.4 What was checked

| Check | Result |
|---|---|
| The oscillation is the vehicle moving | Full-resolution frames at the left and right stops of the Ixx 1 swing show the vehicle displaced by about 57 px of 1080 peak to peak. Between two frames 0.17 s apart the rod at the pivot moved about 1 px and the lower vehicle about 14 px: a swing about the top pivot. The Iyy 3 swing is also horizontal in the image (about 64 px peak to peak, no vertical motion) |
| An independent signal gives the same period | For Ixx 1 the horizontal position of the vehicle was measured in every frame by cross-correlating the column profile of rows 1500 to 1900 against a reference frame (sub-pixel parabolic peak). Twelve maxima between 21.17 and 37.34 s are 1.470 s apart on average, against 1.469 s (zero crossings) and 1.472 s (fit) from the pixel signal over the same stretch with no cycles dropped. This was an ad-hoc script and is not in the repository |
| The two estimators agree | 18 of 20 trials within 0.13 %; the two exceptions are Ixx 1 (0.29 %) and Izz 1 (2) (0.39 %), both short trials (4.4) |
| The period does not depend on amplitude | First and second half of each window differ by 0.01 to 0.04 % for the Ixx and Iyy runs with 10 or more cycles; for the 10 Izz trials the second half is shorter by 0.10 % on average (range -0.47 to +0.56 %, the extremes on the 6-cycle trials) |
| Damping does not matter | In the Ixx 1 position trace the peak-to-peak swing fell from about 60 to 51 px over 11 cycles (read from the plot), a logarithmic decrement of about 0.015 per cycle and a damping ratio of about 0.002; the period correction `1 / sqrt(1 - zeta^2)` is about 3e-6. Dry friction does not change the period at all |
| Frame timing | Timestamps used, not `frame / fps` |

## 4. Period results

### 4.1 Every trial (first 3 cycles dropped)

| Video | Window [s] | Cycles | T zero-crossing [s] | T fit [s] | T used [s] | Methods differ | Halves differ |
|---|---|---|---|---|---|---|---|
| Ixx 1 | 26.0 to 37.8 | 6 | 1.4688 | 1.4731 | 1.4709 | +0.29 % | +0.51 % |
| Ixx 2 | 16.8 to 41.8 | 15 | 1.4724 | 1.4718 | 1.4721 | -0.04 % | +0.02 % |
| Ixx 3 | 13.5 to 31.1 | 10 | 1.4724 | 1.4721 | 1.4722 | -0.02 % | -0.02 % |
| Ixx 4 | 15.1 to 38.6 | 15 | 1.4716 | 1.4724 | 1.4720 | +0.05 % | -0.04 % |
| Ixx 5 | 14.6 to 33.8 | 11 | 1.4724 | 1.4725 | 1.4725 | +0.00 % | +0.03 % |
| Iyy 1 | 27.8 to 41.1 | 7 | 1.4757 | 1.4751 | 1.4754 | -0.04 % | +0.04 % |
| Iyy 2 | 15.6 to 36.2 | 12 | 1.4760 | 1.4751 | 1.4756 | -0.06 % | +0.03 % |
| Iyy 3 | 14.3 to 42.3 | 17 | 1.4753 | 1.4752 | 1.4753 | -0.01 % | +0.02 % |
| Iyy 4 | 14.0 to 40.5 | 16 | 1.4751 | 1.4752 | 1.4751 | +0.00 % | -0.02 % |
| Iyy 5 | 15.6 to 42.1 | 16 | 1.4754 | 1.4753 | 1.4754 | -0.00 % | -0.01 % |
| Izz 1 | 14.5 to 23.2 | 6 | 1.1058 | 1.1071 | 1.1065 | +0.11 % | +0.56 % |
| Izz 2 | 9.5 to 29.4 | 16 | 1.1068 | 1.1073 | 1.1070 | +0.04 % | -0.03 % |
| Izz 3 | 9.0 to 27.8 | 15 | 1.1059 | 1.1059 | 1.1059 | +0.00 % | -0.08 % |
| Izz 4 | 12.1 to 30.9 | 16 | 1.1094 | 1.1081 | 1.1087 | -0.12 % | -0.05 % |
| Izz 5 | 9.8 to 29.7 | 16 | 1.1073 | 1.1078 | 1.1076 | +0.04 % | -0.16 % |
| Izz 1 (2) | 15.9 to 24.7 | 6 | 1.1041 | 1.1084 | 1.1063 | +0.39 % | -0.47 % |
| Izz 2 (2) | 9.6 to 30.6 | 17 | 1.1084 | 1.1081 | 1.1083 | -0.03 % | -0.27 % |
| Izz 3 (2) | 9.5 to 27.1 | 14 | 1.1074 | 1.1080 | 1.1077 | +0.05 % | -0.16 % |
| Izz 4 (2) | 11.4 to 31.3 | 16 | 1.1089 | 1.1101 | 1.1095 | +0.12 % | -0.10 % |
| Izz 5 (2) | 11.1 to 31.0 | 16 | 1.1092 | 1.1092 | 1.1092 | -0.00 % | -0.23 % |

"Methods differ" is the fit against the zero-crossing value. "Halves differ" is the second half's fit period against the first half's.

### 4.2 Group values

| Set | Trials | T [s] | Spread between trials |
|---|---|---|---|
| Ixx | 5 | **1.47195** | 0.00059 s (0.04 %) |
| Iyy | 5 | **1.47534** | 0.00017 s (0.01 %) |
| Izz, landscape videos | 5 | 1.1071 | 0.0011 s (0.10 %) |
| Izz, second view | 5 | 1.1082 | 0.0013 s (0.12 %) |
| **Izz, all 10** | 10 | **1.10767** | 0.00126 s (0.11 %) |

The two Izz camera sets differ by 0.095 %, within their spreads. The `mass_properties.md` target is a trial-to-trial spread under 0.3 %; all sets meet it.

### 4.3 Effect of dropping the first cycles

| Set | No drop | First 3 dropped (used) | First 5 dropped |
|---|---|---|---|
| Ixx | 1.4718 (0.05 %) | 1.4720 (0.04 %) | 1.4724 (0.04 %) |
| Iyy | 1.4753 (0.01 %) | 1.4753 (0.01 %) | 1.4753 (0.01 %) |
| Izz, all 10 | 1.1081 (0.10 %) | 1.1077 (0.11 %) | 1.1074 (0.23 %) |

Dropping the start changes any period by at most 0.04 %, about 0.08 % on inertia, which is small against the other uncertainties. Dropping 5 cycles leaves the shortest trials with too few cycles and raises the Izz spread, so 3 is used.

### 4.4 Limits and unusable clips

- **Four trials have only 6 or 7 usable cycles** (Ixx 1, Iyy 1, Izz 1, Izz 1 (2)), because the swing was filmed for less time. The Ixx 1 and Izz 1 (2) estimators differ by 0.29 % and 0.39 %, above the 0.2 % acceptance of `mass_properties.md` 5.4. They were kept; they move the group means by less than their spreads.
- **Izz shows a second oscillation** besides the twist. In the 8 Izz trials with 14 or more cycles the spectrum has a second peak between 1.10 and 1.13 Hz (the twist is at 0.90 Hz) with 10 to 18 % of the twist amplitude; the 6-cycle trials cannot resolve it. The zero-crossing residuals of the Izz trials span +/-0.02 to +/-0.054 s, up to 1.6 frames. The Ixx and Iyy trials have no such peak (at most 2 %) and residuals of at most 0.012 s. Section 5.4 of the other document says to re-hang the vehicle when the signal beats. It could not be repeated. A simple pendulum of the 224 mm string length would swing at 1.05 Hz (0.949 s), close to but not equal to the observed 1.10 to 1.13 Hz, so the cause is **not identified**. The two camera sets and ten trials agree to 0.1 %, so the effect on the mean period is probably below that; this is an inference, not a measurement.
- **The holder clips cannot be analysed.** In `Iyy holder` and `Iyy holder (temp)` a person tilts the holder disk with a thin stick; the disk sits level in most frames and never swings freely. In `Ixx holder` the vehicle stands on the floor while a person works at the top. The tool found only 1 to 2 cycles, also with a region of interest around the holder, and failed on one clip. The holder's own inertia is therefore **modelled** (5.2.3), not measured. `KakaoTalk_20261004_041528125` is a whiteboard of notes, not a swing.
- **Amplitude and angle were not measured.** The swing was small; the halves test shows no amplitude dependence above 0.1 %.
- **Filming was at 30 fps, handheld or tripod unknown.** `mass_properties.md` 5.4 recommends at least 60 fps on a tripod. The regression over 6 to 17 cycles makes up for the frame rate: the zero-crossing residuals are at most 0.012 s (0.4 frame) for Ixx and Iyy, but up to 0.054 s (1.6 frames) for Izz because of the second oscillation.

## 5. From period to inertia

All lengths in metres in the formulas below. The numbers can be reproduced with `tools/measure/inertia_from_periods.py` (section 7).

### 5.1 Izz about the thrust axis

**Formula.** For a twist theta the vehicle rises by `a*b*theta^2 / (2h)`, where a and b are half the string spacing at the vehicle and at the rig and `h = sqrt(L^2 - (a - b)^2)`. The energy gives a restoring-torque constant `m g a b / h`, so

```
Izz = m * g * a * b * T^2 / (4 * pi^2 * h)
```

For equal spacing D = 2a = 2b this is `m g D^2 T^2 / (16 pi^2 h)`.

**Checked against a reference (2026-10-04).** The Iowa State MicroCART page on measuring a quadcopter's moment of inertia gives `J = m g D^2 / (4 h w_n^2)`, with D the distance between the wires and w_n = 2 pi / T the angular frequency: the same expression with D the full spacing. A web-search summary quoted the formula with `4 pi^2` and a "d" described as the string separation; its sources were not opened. The derivation above puts `4 pi^2` with the **half**-spacing, so such a form is consistent only if its d is the half-spacing. The factor was checked because a factor 4 here would have changed Izz by a factor 4.

**Numbers.**

```
a = 0.0605 m, b = 0.0630 m, L = 0.224 m, h = sqrt(0.224^2 - 0.0025^2) = 0.22399 m
m = 1.173325 kg, g = 9.81 m/s^2, T = 1.10767 s, T^2 = 1.22693 s^2
Izz = 1.173325 x 9.81 x 0.0605 x 0.0630 x 1.22693 / (39.4784 x 0.2240)
    = 4.9614e-3 x T^2 = 6.087e-3 kg m^2
```

**Uncertainty** (first order, `dI/I = sqrt((2 dT/T)^2 + (da/a)^2 + (db/b)^2 + (dL/L)^2 + (dm/m)^2)`):

| Source | Size | Share of Izz |
|---|---|---|
| Period, spread of the 10 trials | 0.114 % | 0.23 % |
| a, +/-0.5 mm of 60.5 mm | | 0.83 % |
| b, +/-0.5 mm of 63 mm | | 0.79 % |
| String length, +/-1 mm of 224 mm | | 0.45 % |
| Mass, +/-1 g | | 0.09 % |
| **Total (quadrature)** | | **1.3 %**, so 6.09e-3 +/- 0.08e-3 kg m^2 |

The +/-0.5 and +/-1 mm are working figures carried from `mass_properties.md` 5.2; the team's resolution was not stated. Not included: the strings' real tilt, anything else that hung with the vehicle, and g. If the string axis were 3.7 mm off the CG (the CG offset from the foot-triangle centre) the measured value would be too large by `m d^2 = 1.6e-5 kg m^2`, 0.26 %; no correction is applied because the strings were centred on the vehicle by the team's decision.

**Result: Izz = 6.09e-3 kg m^2.**

### 5.2 Ixx and Iyy about the vehicle CG

#### 5.2.1 Physical pendulum

A rigid body of mass M pivoted at a point a distance d from its centre of mass has gravitational torque `M g d sin(theta)` about the pivot, so for small angles `I_pivot * theta'' = -M g d * theta` and

```
T = 2 pi sqrt(I_pivot / (M g d))      so      I_pivot = M g d T^2 / (4 pi^2)
```

The parallel-axis theorem moves it to the centre of mass: `I_cm = I_pivot - M d^2`. Here M and d are those of vehicle plus holder together.

#### 5.2.2 The chain, with the numbers

Inputs as in 2.2. Periods 1.47195 s (Ixx) and 1.47534 s (Iyy). Heights above the vehicle CG.

| # | Step | Formula | Ixx | Iyy |
|---|---|---|---|---|
| 1 | Pivot above the vehicle CG | P = 449 + 30 mm | 0.4790 m | 0.4790 m |
| 2 | Pivot to the combined CG | d = P - z_c = 479.0 - 26.5 mm | 0.4525 m | 0.4525 m |
| 3 | Inertia about the pivot | I_pivot = M g d T^2 / (4 pi^2), with M g d / (4 pi^2) = 12.22645 x 0.4525 / 39.4784 = 0.140139 | 0.140139 x 2.16665 = 0.30363 | 0.140139 x 2.17664 = 0.30503 |
| 4 | Move to the combined CG | subtract M d^2 = 1.246325 x 0.204756 = 0.25519 | 0.04844 | 0.04984 |
| 5a | Holder offset from the combined CG | m_h (z_h - z_c)^2 = 0.073 x (0.4630 - 0.0265)^2 | 0.01391 | 0.01391 |
| 5b | Holder's own inertia | I_h (5.2.3) | 0.00008 | 0.00011 |
| 5c | Vehicle offset from the combined CG | m_v z_c^2 = 1.173325 x 0.0265^2 | 0.00082 | 0.00082 |
| 6 | **Vehicle inertia about its CG** | step 4 - 5a - 5b - 5c | **0.0336 kg m^2** | **0.0350 kg m^2** |

All inertias in kg m^2. Step 5a is the largest correction, and the reason the holder's CG height matters.

A second route skips the combined CG: subtract the holder about the pivot, `I_h + m_h (P - z_h)^2`, and the vehicle's `m_v P^2 = 0.26921` from step 3. The two routes give identical results only when z_c equals the moment-balance value `m_h z_h / M` (27.12 mm, below), where both give 0.03391 and 0.03527. With the measured z_c = 26.5 mm the second route gives 0.0343 (Ixx) and 0.0357 (Iyy), 2.1 % and 2.0 % above the primary. That spread is the inconsistency between the measured 26.5 mm and the estimated holder CG; it is inside the stated range.

**Cross-check of the combined CG.** The moment balance `m_h z_h = M z_c` gives `z_c = 0.073 x 0.463 / 1.246325 = 27.12 mm`, against 26.5 mm measured with the string balance. They differ by 0.6 mm. Using 27.12 mm instead raises the results by 0.8 % (Ixx 0.0339, Iyy 0.0353). The measured value is used as the primary.

The holder CG itself was an **estimate** (14 mm above the vehicle top, between the top and the 30 mm pivot). The earlier figure, 452 mm above the vehicle CG derived from `M x 26.5 / m_h`, was dropped: that formula multiplies an error in the 26.5 mm by 17, so 4 mm of error moves it by 68 mm (the holder-CG sensitivity described here). With the measured z_c kept, moving the holder CG anywhere between the vehicle top and the pivot changes Ixx between 0.0345 (CG at the vehicle top) and 0.0326 (at the pivot), 6.4e-5 kg m^2 per millimetre, so the estimate costs about +/-3 % at most.

#### 5.2.3 Holder's own inertia

Modelled from the team's description, about a horizontal axis through the holder's CG. The 61 g that is not a peg is treated as a uniform disk of 135 mm diameter; hardware near the axis would lower it slightly.

| Part | Formula | Value |
|---|---|---|
| Disk, 61 g, radius 67.5 mm | m r^2 / 4 | 6.95e-5 kg m^2 |
| Two pegs, axis **across** the peg line (Iyy runs) | 2 x 0.006 x 0.0515^2 | 3.18e-5 |
| Two pegs, axis **along** the peg line (Ixx runs) | about 0 | 0 |
| Vertical offsets of disk and pegs from the holder CG | rough lump | 1e-5 |
| **I_h for the Ixx runs** | | **7.9e-5** |
| **I_h for the Iyy runs** | | **1.11e-4** |

The disk thickness (about 15 mm) adds about 1e-6. An uncertainty of +/-3e-5 is carried. Even a disk with all its mass at the rim (twice the disk term) would change the vehicle result by 0.2 %, so the model does not limit the answer. Which runs had the pegs across the swing axis comes from the frames (2.2).

#### 5.2.4 Uncertainty and sensitivity

Conditional 16th-to-84th-percentile range under the stated assumed input distributions, from 300 000 random draws with independent errors: vehicle top to CG +/-4 mm (the working figure of `mass_properties.md` 4.1), pivot offset +/-2 mm (assumed), holder CG +/-8 mm (uniform over the 30 mm between the vehicle top and the pivot), CG shift +/-1.2 mm (justified by the cross-check above), masses +/-0.5 g, I_h +/-3e-5, and the period spread.

| | Ixx | Iyy |
|---|---|---|
| Median | 0.0336 | 0.0350 |
| Likely range | 0.0312 to 0.0360 (+/-7 %) | 0.0326 to 0.0373 (+/-7 %) |
| If the vehicle top to CG and the pivot offset were each known to +/-1 mm | 0.0326 to 0.0347 (+/-3 %) | 0.0340 to 0.0360 (+/-3 %) |
| If the 26.5 mm shift is taken at the string balance's +/-4 mm | +/-9 % | +/-8 % |

Sensitivity of Ixx to one input at a time:

| Input | Change | Effect on Ixx |
|---|---|---|
| Pivot above the vehicle top | +1 mm | -0.00046 kg m^2 (-1.4 %) |
| Vehicle top above the vehicle CG (the holder moves with it) | +1 mm | -0.00052 |
| Holder CG above the vehicle top | +1 mm | -0.00006 |
| CG shift z_c (holder CG held) | +1 mm | +0.00046 |
| Period | +1 ms | +0.00041 |
| Holder's own inertia | 0 to 2e-4 (model: 7.9e-5) | +0.00008 to -0.00012 |

The distances dominate: the period is known to 0.04 % while a 4 mm error in the CG height is 6 %.

### 5.3 The pivot offset

The pivot is **30 mm above the top of the vehicle**. This is the team's measurement; the team confirmed it on 2026-10-04 after the rough frame check below, and it is the value used in 5.2. One assumption remains: that "the top of the vehicle" is the same surface as the 449 mm of `mass_properties.md` 3.2.

**A rough check from one video frame, not used for the result.** Reading one frame (`Iyy holder`, 11 s) with the 135 mm disk as the scale, the vertical distances from the **centre of the pivot hole** (picture row about 948) are about:

| To | Distance |
|---|---|
| top surface of the disk | 18 mm |
| underside of the disk | 38 mm |
| bottom of the pegs | 50 mm |

**How good these readings are.** The pixel positions are good to about 2 px. The scale is 0.570 mm per pixel from the disk read by eye (237 px), 0.587 from the disk by a darkness threshold (230 px), and 0.582 from the 177 px between the peg centres if those are 103 mm apart; use 0.58 +/- 0.01. The camera also looks up at the disk by roughly 6 degrees, which can shift a point in the picture by several millimetres depending on its depth. Treat each distance as **+/-5 mm**. On that tolerance the team's 30 mm could be the distance to the underside of the disk (38 +/- 5 mm at the high end), but not to the bottom of the pegs (50 +/- 5 mm). The reading is too rough to overrule the team's measurement, so the 30 mm stands. For reference, the effect of a different offset:

| Pivot above the vehicle top | Ixx | Iyy |
|---|---|---|
| 30 mm (team) | 0.0336 | 0.0350 |
| 38 mm | 0.0299 | 0.0313 |
| 50 mm | 0.0240 | 0.0254 |

The offset enters the result at 0.00046 kg m^2 per millimetre. An uncertainty of +/-2 mm on the confirmed 30 mm is assumed in the range of 5.2.4; the team did not state one.

### 5.4 Reading the numbers

| | Izz | Ixx | Iyy |
|---|---|---|---|
| Derived [kg m^2] | 6.09e-3 | 0.0336 | 0.0350 |
| Superseded design value [kg m^2] | 1.957e-3 | 0.022616 | 0.022581 |
| Ratio | 3.11 | 1.49 | 1.55 |
| Radius of gyration, `sqrt(I / m_v)` | 72 mm | 169 mm | 173 mm |

A radius of gyration of 72 mm about the thrust axis and about 170 mm about a horizontal axis is not implausible for a vehicle 819 mm tall on a 674 mm foot triangle; this is a plausibility remark, not a check. The measured values are larger than the design values on all three axes.

### 5.5 Use in modelling

Applied on 2026-10-04: Ixx 0.0336, Iyy 0.0350, Izz 0.00609 kg m², products zero. These are free-vehicle estimates, not the inertia of a supported test rig. Use the uncertainty ranges above and re-evaluate after physical changes.

Historical smoke tests varied the lateral diagonals over their stated ranges and toggled the old design products. In the nominal scenario the reported settling time remained about 1.38 s, with the inner ring reaching 6.46 degrees and saturating for roughly 2.2–2.6% of the run. This was sensitivity of that shared-model scenario, not independent flight validation. The subsequent moving-stack and hover failures show why that distinction matters.

The current software no longer ignores lateral CG in the Python plant. The old implementation descriptions and readiness table have been removed; [GUIDE.md](../GUIDE.md) owns current architecture and model limitations. Geometry changes are recorded once in [mass_properties.md](mass_properties.md#6-applied-geometry-and-its-implications).

### 5.6 Products of inertia without measuring them

The products Ixy, Ixz and Iyz were not measured and will not be. The superseded nonzero design values came from another build whose diagonals differed by factors of 1.5–3. The applied values are zero by team decision, with the unknown products treated as uncertainty. The approach here is to **bound** the products and **test whether the bound matters**, not to guess a value.

**1. Hard limits, from the measured diagonals only.** For any real mass distribution `|Ixz| <= sqrt(sum(m x^2) * sum(m z^2))`, and the same for the other two pairs (Cauchy-Schwarz). The sums follow from the diagonal inertias: `sum(m x^2) = (Iyy + Izz - Ixx) / 2 = 0.00375`, `sum(m y^2) = (Ixx + Izz - Iyy) / 2 = 0.00235`, `sum(m z^2) = (Ixx + Iyy - Izz) / 2 = 0.03126` kg m^2 (with Ixx 0.0336, Iyy 0.0350, Izz 0.00609). So

```
|Ixy| <= 0.00296      |Ixz| <= 0.01082      |Iyz| <= 0.00856     kg m^2
```

The design products (-0.000022, -0.000301, -0.000535) are 0.7 %, 2.8 % and 6.2 % of these limits.

**2. A natural scale, a heuristic and not a limit.** The measured lateral CG offset is 3.7 mm, a first moment of 1.173325 x 0.0037 = 4.3e-3 kg m. Times a lever of 0.1 to 0.3 m between the offset mass and the CG, that is about 4e-4 to 1.3e-3 kg m^2, roughly 10 % of the hard limits. Two masses that cancel in the CG offset but sit at different heights would exceed it, so it is a guide only.

**3. Historical stress test (2026-10-04 controller/model)** (`tools/sim/products_sweep.py`; default gains, built mass and CG, Ixx 0.0336, Iyy 0.0350, Izz 0.00609; six random sign combinations per level; two scenarios):

| Products | Settling, nominal [s] | Outer gimbal peak, nominal [deg] | Settling, with 10 deg initial roll [s] | Outer gimbal peak, with roll [deg] |
|---|---|---|---|---|
| zero | 1.38 | 4.89 | 1.37 | 6.06 |
| design values | 1.38 | 4.93 | 1.37 | 5.55 |
| 10 % of the limits | 1.38 to 1.39 | 4.86 to 5.13 | 1.36 to 1.37 | 4.82 to 6.86 |
| 25 % of the limits | 1.36 to 1.39 | 4.80 to 5.55 | 1.35 to 1.39 | 4.70 to 6.86 |
| 50 % of the limits | 1.34 to 1.39 | 4.77 to 6.13 | 1.40 to **3.16** | 6.58 to 6.86 |

The inner gimbal peaks at 6.46 deg (its lower limit) in every case up to 25 % and between 6.46 and 6.98 deg at 50 %. The final pitch, yaw and roll errors stay at or below 0.017 deg except at 50 % with roll (up to 0.080 deg). The outer ring's upper travel limit is 6.86 deg.

**4. What it shows.** Up to 25 % of the limits (|Ixz| 2.7e-3, |Iyz| 2.1e-3, |Ixy| 7.4e-4, about nine times the design Ixz) the settling time and the final error do not move in either scenario, so the vehicle still recovers. What the products change is how much **outer-gimbal travel** a roll disturbance costs: with 10 deg of initial roll the peak ranges from 4.7 to 6.9 deg, up to the stop at 6.86 deg, depending on the unknown signs. At 50 % of the limits the worst of the six samples takes 3.16 s instead of 1.4 s. This is not exhaustive: default gains, two scenarios, six samples per level.

**5. How to cope (adopted by the team on 2026-10-04: zero applied to `vehicle.yaml`).**

- Put **zero** in `ixy`, `ixz`, `iyz` and label it as assumed. Zero is a modelling choice, not a statistically established expectation; these scenarios did not distinguish it from the design values. Do not combine the design products with the built diagonals.
- Treat the products as an **uncertainty to be tested**: re-run `tools/sim/products_sweep.py` after changing the gains or the inertias. The natural scale (about 10 % of the limits) sits well inside the region where recovery is unaffected, but the roll channel's gimbal use is uncertain by 1 to 2 deg.
- **Estimate them later from data that is recorded anyway.** Rig runs with the extended log of the bring-up log (commanded gimbal angles, thrust and measured rates) show the cross-axis response, for example pitch rate excited by a yaw-ring command. A least-squares fit of `I * omega_dot = tau - omega x (I omega)` to those runs gives a cross-coupling estimate. It would also absorb gimbal misalignment and the CG offset, so it is a combined cross-coupling term, not the pure products. Not done.
- Optional cross-check only: a CAD model whose component masses are adjusted until it reproduces the measured mass, CG and the three diagonals gives a constrained estimate of the products. There are seven constraints against many unknown masses, so it cannot be trusted alone.
- **The vehicle is not perfectly symmetric about the thrust axis, so zero is an assumption and not an expectation.** Iyy exceeds Ixx by 0.0014 kg m^2 (4 %). That difference comes almost directly from the two periods (0.23 % apart, about 12 standard errors), so it is much better determined than either value; the holder-peg model contributes only 3e-5 of it.

## 6. Assumptions and open points

| # | Item | Status | If it is wrong |
|---|---|---|---|
| 1 | Pivot is 30 mm above the vehicle top, and "vehicle top" is the surface the 449 mm refers to | Team measurement, confirmed 2026-10-04 (5.3); the same-surface point is implied, not stated | Ixx and Iyy move by 1.4 % per millimetre |
| 2 | Holder CG is 14 mm above the vehicle top | Team estimate | About +/-3 % over its whole possible range (0 to 30 mm) |
| 3 | The 73 g holder includes all hardware above the vehicle top | Team, confirmed | The mass and CG corrections change |
| 4 | Holder is a uniform 135 mm disk of 61 g plus two 6 g pegs; pegs along the axis for Ixx and across for Iyy | Team description; orientation inferred from frames | 0.1 to 0.3 % |
| 5 | The "Ixx" and "Iyy" runs swing about body x and y | Team labelling | The lateral values would belong to other axes |
| 6 | Vehicle top to CG is 449 mm to +/-4 mm; the CG shift is 26.5 mm | Measured, string balance | Largest error source (5.2.4) |
| 7 | Izz strings treated as parallel and centred on the CG, nothing else hanging | Team decision; hung hardware not recorded | About 1 % |
| 8 | Gimbal rings were at neutral and nothing moved during the swings | Not recorded | Inertia of the gimbaled parts about the pivot would differ |
| 9 | Small-angle swings | Amplitude not measured; halves test shows no dependence above 0.1 % | |
| 10 | g = 9.81 m/s^2 | `vehicle.yaml` | 0.1 % |

Open items, in order of value:

1. Re-measure the vehicle CG height relative to the pivot to about 1 mm (a cheap re-balance, no new swing), which cuts the lateral uncertainty from about 7 % to about 3 %.
2. Measure the holder's CG height (knife-edge or two scales) and its dimensions, or read them from CAD, to replace the estimate and the model of 5.2.3.
3. Products of inertia Ixy, Ixz, Iyz were not measured and will not be; handling in 5.6 .
4. Find the cause of the second oscillation in the Izz videos.

## 7. How to reproduce

```bash
python tools/measure/pendulum_period.py "C:/path/to/Inertia videos" --out pendulum_out
python tools/measure/inertia_from_periods.py --results pendulum_out/results.csv
```

The first command takes a few minutes for the 24 videos of the folder and writes the plots and `results.csv`; `--skip 3` is the default. The folder also holds the clips of 4.4, which give meaningless rows; the second command picks only the trials named `Ixx n`, `Iyy n` and `Izz n`. Change any input with the options of the second command (`--pivot-above-top 38`, `--holder-cg-above-top 20` and so on; `--help` lists them), and `--tx --ty --tz` take periods directly. A trial that failed shows on screen and is left out of the CSV.

## 8. Sources

- Physical-pendulum equations and parallel-axis relation: [MIT OCW, Chapter 24: Physical Pendulum](https://ocw.mit.edu/courses/8-01sc-classical-mechanics-fall-2016/mit8_01scs22_chapter24.pdf), checked in the 2026-10-07 review. The derivation used here is in section 5.2.1.
- Bifilar relation: derived by the small-angle energy calculation in section 5.1. The 2026-10-04 analysis compared it with [Iowa State MicroCART's pinned measurement note](https://git.ece.iastate.edu/danc/MicroCART/-/raw/b08fdbc769db8f7c83c22ec9d303eb242af0bb17/controls/parameterIdentification/MeasuringMomentOfInertia.md); that external page was unavailable during this review.
- Inputs: team notes and holder/pivot statements of 2026-10-04; videos in the team's “Inertia 측정 영상” folder. Processing: `tools/measure/pendulum_period.py` and `tools/measure/inertia_from_periods.py`.
