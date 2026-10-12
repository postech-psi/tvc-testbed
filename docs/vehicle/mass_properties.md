# Built vehicle: mass, geometry and CG

Measured 2026-10-04, before the 2026-10-07 impact. This file owns raw mass/geometry data, coordinate transforms and geometric assumptions. [Inertia measurement](inertia_measurement.md) owns all pendulum methods/trials. Applied software values are in [vehicle.yaml](../../src/tvc_control/tvc_control/settings/vehicle.yaml); repairs require checking the affected measurements.

**Measured** means a team observation; **derived** means calculated from those inputs; **assumed** means not independently measured. Unless stated otherwise: lengths mm, masses g, angles degrees, inertia kg m².

## 1. Main results and scope

Total measured mass without the holder was 1173.325 g (stored as 1.1733 kg). The floor-referenced CG/pivot heights give a 97 mm lever arm. Foot loads imply a 3.73 mm CG offset from the foot-triangle center. **Equating that center to the gimbal/thrust axis is an assumption**, so this is not a measured thrust-line offset or flight trim.

The older design had a 211.1 mm lever arm and smaller inertias. Correcting them reduced predicted lateral control authority substantially. The later hover showed that the geometric compensation was not validated; the [controller review](../CONTROL_DEVELOPMENT.md#3-separate-four-meanings-of-trim) explains how feedback must tolerate that uncertainty.

## 2. Frames and gimbal orientation

### 2.1 Current build: confirmed top view, 2026-10-10

The team physically changed the layout after the hover. This is a new configuration, `post_hover_20261010`. In the drawing, leg 1 is above, leg 2 below-left and leg 3 below-right. Angles are counter-clockwise from leg 1, seen from above. The Pixhawk and GPS-module arrows both point toward the gap between legs 2/3. Their arrows do not establish that GPS or compass fusion is enabled.

![Confirmed new top view and nominal axes](../figures/gimbal_axes_20261010.svg)

| Reference | Direction in the drawing | Azimuth from leg 1 |
|---|---|---|
| Leg reference +x | Toward leg 1 | 0 degrees |
| Project body +x; nominal Pixhawk forward | Down, between legs 2/3 | 180 degrees |
| Project body +y | Right | 270 degrees |
| Project body +z | Up along the vehicle, out of the drawing | Not a horizontal azimuth |
| Inner motor travel line | Up/down | 0/180 degrees |
| Inner hinge line | Left/right; nominal +body y | 90/270 degrees |
| Outer motor travel line | Left/right | 90/270 degrees |
| Outer hinge line | Up/down; nominal +body x | 0/180 degrees |

The ring arrows describe **motor travel**, not hinge axes; each hinge is perpendicular to its travel line. The project sensor conversion is now `forward_to_body_x_deg: 0.0`, with physical board reference `forward_azimuth_from_leg1_deg: 180.0`. PX4's FRD convention still needs the conversion in `px4_convert.py`: zero horizontal mounting offset does not make PX4 and project y/z axes identical.

The double arrows do **not** establish the sign of a positive servo command. The ideal code predicts positive inner angle tilts thrust toward body +x, while the bottom of the stack moves toward leg 1; positive outer tilts thrust toward body -y, while the bottom moves image-right. Verify actual positive/negative movement, pulse limits and neutral under [stage 0](../FLIGHT_TEST.md#stage-0-propellers-off) before accepting the inherited servo calibration.

Small remaining nonorthogonality and unequal strength can be represented by `allocation.lateral_moment_response`, a 2x2 moment map. It is identity until measured on this build. Sensor orientation, linkage geometry and frequency-dependent response are different quantities: see [the frame analysis](frame_and_delay_validation.md).

### 2.2 Historical frame: measurements and hover through 2026-10-07

The historical recorded convention had the Pixhawk arrow along leg 1, project body +x at 150 degrees (outer hinge), +y at 240 degrees (inner hinge), +z up, and project mounting offset -150 degrees. The team's earlier description said outer thrust travel toward 60 degrees and inner toward 150 degrees. These are the conventions used in the archived settings and raw measurements below, not the rebuilt layout.

![Historical frame used for the earlier measurements](../figures/gimbal_axes_top_view.svg)

The old convention was supported by gross hand-lean/stack direction observations, but exact sensor and mechanical alignment remained unmeasured. Keep historical runs with their archived frame; a fitted response direction is not an independent mounting-angle measurement.

### 2.3 Historical mass properties expressed in the new basis

Old body +x at 150 degrees to new +x at 180 degrees requires `Rz(-30 degrees)` on vector components and `R I R^T` on the inertia tensor. Applied to the old rounded CG and diagonal tensor, this gives:

| Quantity | Historical frame | Same reference in new frame |
|---|---|---|
| CG [mm] | [-3.7, 0.3, 97] | [-3.054294, 2.109808, 97] |
| Ixx / Iyy [kg m²] | 0.0336 / 0.0350 | 0.03395 / 0.03465 |
| Ixy [kg m²], tensor off-diagonal convention | 0 (assumed) | +0.000606218 (coordinate transform) |
| Izz / Ixz / Iyz [kg m²] | 0.00609 / 0 / 0 | Unchanged |

These are **model references**, not measurements of the rebuilt vehicle: moved hardware can change mass, CG and inertia. Remeasure affected properties. CG feedforward and the CG-derived attitude offset are both disabled in the new defaults. This removes reliance on an unverified stored correction; it does not establish sufficient feedback response for flight.

## 3. Measurements

### 3.1 Leg loads and mass

Loads in grams under each foot, with every component fitted and without the holder (team, confirmed).

| Try | 1: front leg | 2: rear left leg | 3: rear right leg |
|---|---|---|---|
| try #1 | 398 | 385 | 390 |
| try2 | 397 | 384.6 | 392 |
| try3 | 397 | 384.7 | 392 |
| try4 | 397 | 383 | 393 |

The scale resolves 1 g at best. The vehicle mass is the sum of the three legs.

| Try | Sum [g] |
|---|---|
| 1 | 1173 |
| 2 | 1173.6 |
| 3 | 1173.7 |
| 4 | 1173 |
| **Mean** | **1173.3** (1173.325) |
| Sample standard deviation | 0.4 |
| Range | 1173 to 1173.7 |

| Leg | Mean [g] | Sample SD [g] | Range [g] | Share of weight |
|---|---|---|---|---|
| 1 front | 397.25 | 0.5 | 397 to 398 | 33.86 % |
| 2 rear left | 384.33 | 0.9 | 383 to 385 | 32.76 % |
| 3 rear right | 391.75 | 1.3 | 390 to 393 | 33.39 % |

Weight: 1.173325 kg x 9.81 m/s^2 = **11.51 N**.

The total repeats to under 1 g. Individual legs scatter by up to 3 g, more than the scale resolution, which is typical of a vehicle settling on its feet. Use the mean.

### 3.2 Vertical dimensions

Measured:

| Quantity | Value |
|---|---|
| Overall height | about 819 mm (remeasured; the first measurement was 813 mm) |
| Floor to CG | 368 mm |
| Vehicle top to CG | 449 mm |
| Floor to gimbal pivot | 271 mm |
| Floor to motor bottom | 125 mm |
| Motor bottom to lowest propeller | 11 mm (propeller above the motor bottom) |
| Lower propeller top to upper propeller top | 16.5 mm |

Derived:

| Quantity | Value | How |
|---|---|---|
| **CG above the gimbal pivot (L)** | **97 mm** | 368 - 271 |
| Lowest propeller above the floor | 136 mm | 125 + 11 |
| Upper propeller top above the floor | 152.5 mm | 136 + 16.5, **if** the 136 mm is the top of the lower propeller (surface not stated) |
| Lowest propeller below the pivot | 135 mm | 271 - 136 |
| Upper propeller top below the pivot | 118.5 mm | 271 - 152.5, same assumption |
| Propeller mid-level below the pivot | about 127 mm | 271 - (136 + 16.5 / 2) |
| Pivot above the motor bottom | 146 mm | 271 - 125 |
| CG above the motor bottom | 243 mm | 368 - 125 |
| CG above the lowest propeller | 232 mm | 368 - 136 |

**Known error.** Floor to CG (368) plus CG to top (449) is 817 mm, but the overall height is about 819 mm: 2 mm short (it was 4 mm over with the first height of 813 mm). The team treats the mismatch as measurement error. Every derived value uses only the floor-referenced numbers (368, 271, 125), not the top-referenced one. L is the difference of 368 and 271, so a 4 mm error in either is 4 % of L.

### 3.3 Foot triangle and legs

| Quantity | Value | Basis |
|---|---|---|
| Side of the triangle formed by the feet on the floor | 674 mm | Measured (first given as 666 mm); **equilateral assumed** |
| Centre to each foot | 389.1 mm | Derived: 674 / sqrt(3) |
| Centre to each side (shortest tipping distance) | 194.6 mm | Derived: 674 / (2 sqrt(3)) |
| Leg length | 420 mm | Measured; taken as hinge-pin centre to foot tip, the hinge-to-contact definition (assumed) |
| Leg splay from the vehicle axis | 45 degrees | Measured (team); legs assumed straight |

In the leg frame, foot 1 is at (389.1, 0) mm, foot 2 at (-194.6, +337.0) mm and foot 3 at (-194.6, -337.0) mm.

**Check of the legs against the stance.** For a straight leg of length l at splay a, the foot sits at a radius `r_hinge + l * sin(a)` from the axis, and the hinge pin is `l * cos(a)` above the floor (foot on the floor). With the stance and the legs above, the hinge pins should be:

| Quantity | Expected | How |
|---|---|---|
| Horizontal reach of a leg | 297.0 mm | 420 x sin 45 degrees |
| **Hinge-pin radius from the vehicle axis** | **92.1 mm** | 389.1 - 297.0 |
| **Hinge-pin height above the floor** | **297.0 mm** | 420 x cos 45 degrees |
| Hinge pin to motor bottom, along the axis | 172.0 mm | 297.0 - 125 (earlier design used 170 mm) |
| Hinge pin above the gimbal pivot | 26 mm | 297.0 - 271 |

The hinge radius and height were not independently measured. If they match, the stance, the leg length and the 45 degree splay agree with each other. If not, the sensitivities are: 1 degree of splay moves the foot radius by 5.2 mm, 5 mm of leg length by 3.5 mm; and for a measured hinge radius r the leg length follows from `l = (389.1 - r) / sin 45 degrees` (for example r = 80 mm gives 437 mm). The 674 mm is assumed to be between foot contact points; a foot-pad offset is not included.

### 3.4 Propellers

| Quantity | Value | Basis |
|---|---|---|
| Designation | 9050 | Measured (team) |
| Diameter, radius | 228.6 mm, 114.3 mm | Derived: 9.0 in x 25.4 |
| Pitch | 127 mm | Derived: 5.0 in x 25.4 |

The reading of 9050 as 9.0 in by 5.0 in comes from the nominal size convention used in the team's notes, not from a standard. Confirm it by measuring the tip-to-tip span, which should be about 229 mm. The team reconfirmed on 2026-10-04 that the propellers are 9050, when the updated CAD turned out to model 8038. Blade count and propeller mass are not recorded.

## 4. Centre of mass

### 4.1 Vertical

The CG height of 368 mm was found by hanging the vehicle from a string held by hand and finding the balance (team). The resolution was not stated. The height mismatch in 3.2 is 2 mm, so +/-4 mm is carried as a conservative working uncertainty until the resolution is stated. The 26.5 mm shift with the holder (5.1) was measured the same way.

Relative to the gimbal pivot (one height for both ring axes, team): **L = 368 - 271 = 97 mm**, the CG above the pivot. The earlier 97 +/-4 mm range did not account for uncertainty in both heights. If each independently has a 4 mm standard uncertainty, the difference has about 5.7 mm; if each is only bounded by +/-4 mm, the worst-case difference is +/-8 mm. The measurements do not establish a statistical confidence interval.

### 4.2 Horizontal

```
x_cg = sum(w_i * x_i) / sum(w_i)        y_cg = sum(w_i * y_i) / sum(w_i)        (w_i = leg loads, x_i, y_i = foot coordinates)
```

With the mean loads (3.1) and the feet of 3.3, relative to the centre of the foot triangle:

| Frame | x [mm] | y [mm] | Magnitude [mm] |
|---|---|---|---|
| Leg frame (X forward through leg 1, Y left) | +3.06 | -2.13 | 3.73 |
| Project body frame (+x at 150 degrees, +y at 240 degrees), historical frame of section 2.2 | -3.71 | +0.32 | 3.73 |

The body-frame values come from `x_b = X cos(t) + Y sin(t)`, `y_b = -X sin(t) + Y cos(t)` with t = 150 degrees, the direction of body +x. The derived offset lies almost entirely along the body x line, which is parallel to side 1-2.

Spread over the four tries: leg-frame x from +2.87 to +3.48 mm and y from -2.87 to -1.44 mm; body-frame x (t = 150 degrees) from -4.02 to -3.53 mm and y from -0.50 to +1.00 mm. The 1 g scale resolution (+/-0.5 g on each leg) moves the result by under 0.4 mm.

**Assumption:** these are offsets from the centre of the foot triangle. They equal the CG offset from the thrust axis only if the gimbal pivot is over that centre. The team's decision is to assume it is. A pivot offset of 1 mm changes the trim angle in the geometric estimate below by about 0.6 degrees.

## 5. Inertia and holder

The measured diagonal inertias and all holder corrections, video periods and uncertainty calculations are in [inertia_measurement.md](inertia_measurement.md). Products of inertia are unmeasured and set to zero as a modelling assumption. A rig needs its own support/pivot and rotating inertia model.

This file previously repeated the pendulum derivation, trial summaries and video-processing guide. They are consolidated in that report.

## 6. Applied geometry and its implications

### 6.1 Changes applied on 2026-10-04

| Field | Design value before | Applied / derived | Basis and condition |
|---|---|---|---|
| `mass_kg` | 1.3280 (1328.0 g) | 1.1733 (1173.3 g) | Measured |
| `cg_mm` x, y | -1.7, -1.0 | -3.7, +0.3 | Derived from foot loads, assuming pivot above triangle center; not validated free-flight trim |
| `cg_mm` z | 211.1 | 97 | Difference of two measured heights; uncertainty discussed in section 4 |
| `lever_arm_mode` | `pivot` | `pivot` retained | Thrust line assumed through gimbal pivot |
| `rotor_z_mm` | 45.0 | about -127 | propeller mid-level 127 mm below the pivot, in the sign convention of `config.py` (up positive); only used in `rotor_plane` mode |
| `aero.rotor_radius_m` | 0.12 | 0.1143 | propeller 9050; only the optional aero model uses it, and it is disabled by default |

### 6.2 Geometric estimates, not measured flight limits

At weight thrust and a 7-degree ring angle, the ideal moment `T*L*sin(delta)` is about 0.136 N m with L = 97 mm, versus 0.335 N m for the old geometry. An offset of 3.7 mm would require about 2.2 degrees of geometric compensation and consume part of the available travel. Each 1 mm of pivot/offset error changes that estimate by about 0.59 degrees. Neither the sign nor the equilibrium angle can be established from the foot loads alone.

Keep `pivot` lever-arm mode if the thrust line passes through the pivot. Using propeller-plane-to-CG distance would give about 224 mm and overstate the ideal lever arm by 2.3 times. Actual force alignment still needs measurement.

[Landing geometry](landing_gear_sizing.md) owns the three-leg tipping estimate and its limits. Ground-effect and aerodynamic calculations remain model assumptions; the coaxial installation has not been validated against those simple formulas.

### 6.3 Measurement limitations

| Quantity | Limitation / useful next measurement |
|---|---|
| Foot triangle and CG | Equilateral contact geometry and centered pivot assumed; measure foot coordinates and pivot offset together |
| CG height | Hand/string balance resolution unstated; measure relative to pivot with a defined fixture |
| Ring neutral and thrust axis | Gross signs checked; exact physical angle and thrust alignment unmeasured |
| Moving stack | Overall inertia includes it, but component masses/CGs and loaded response need separate identification |
| Holder and products of inertia | Uncertainty treatment in the inertia report; no duplicate estimate here |
| Rig | Attachment, support torque/friction and rotating inertia must be recorded for each setup |
| Propellers/legs | Verify actual diameter, masses and hinge/contact geometry, particularly after repair |
| Pixhawk position | Sensor offset from CG not recorded; needed when interpreting acceleration |
| Aerodynamics | Reference area/drag and floor effects are assumptions |

## 7. CAD comparison

The team provided an updated CAD, `TVC Final.step` (2026-10-04). It was read directly from the STEP file (assembly placements and part geometry; the boxes are from vertices and B-spline control points, good to about 3 mm; the script is ad hoc and not in the repository). It does not match the measured built vehicle everywhere, so it is not used for any value in `vehicle.yaml`:

| Quantity | Team, built vehicle | Updated CAD `TVC Final.step` (parsed from the file) |
|---|---|---|
| Propellers | **9050**, confirmed by the team 2026-10-04 | 8038, 204.4 mm tip to tip (8.05 in) |
| Overall height | about 819 mm | 843.8 mm, to the bottom of the foot pads |
| Foot triangle side | 674 mm | about 631 to 633 mm (pad centres, leg tips) |
| Legs | 420 mm, 45 degrees | 424.6 mm hinge to tip, 45.0 degrees |
| Hinge pin radius from the axis | 92.1 mm (expected from the stance; not measured) | about 65 mm |
| Vertical posts | | two 500 mm rods about 99 mm apart |

The CAD has no mass data in the file. Its origin is not the gimbal pivot (the pivot would be near CAD z = +80 mm if the measured 271 mm above the floor holds), so the picture mesh `tvc_vehicle.stl` is from an older CAD and is appearance only. Converting the new STEP to a mesh needs a CAD library or an export from Fusion; it has not been done.

## 8. Corrections to the original measurements

All corrections below were reported by the team on 2026-10-04; final raw values appear in section 3.

| Item | Earlier entry | Corrected entry |
|---|---|---|
| Gimbal pivot height | 337 mm, then 273 mm | 271 mm above floor; both ring axes cross there |
| Triangle side | 666 mm | 674 mm |
| Overall height | 813 mm | About 819 mm |
| Ring orientation wording | Ring-plane/hinge descriptions were ambiguous | Frame convention in section 2 |
| Propeller in updated CAD | 8038 | Built vehicle reported as 9050 |
| Holder geometry | Inferred CG amplified uncertain balance-shift measurement | Team estimate and full correction retained in the inertia report |

## 9. Provenance

Raw observations: team notes of 2026-10-04. Calculations use the formulas shown. Frame signs were checked against `control/mathx.py` and `ros/px4_convert.py`; physical confirmation is recorded in the [bring-up log](../bringup_log.md). The 9050 size remains a nominal interpretation pending direct dimensional measurement, not a manufacturer-identified part specification.

These numbers describe the pre-impact build. They are not a substitute for post-repair measurement or an independent thrust-line calibration.
