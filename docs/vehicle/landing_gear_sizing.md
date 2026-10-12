# Landing geometry and limits

Updated 2026-10-07 using the measured three-leg build of 2026-10-04. This replaces the earlier four-leg, 5 kg design calculation as the active reference. Raw geometry belongs in [mass_properties.md](mass_properties.md); the first impact is documented in [first_hover_attempt.md](first_hover_attempt.md).

## 1. Built geometry

| Input | Value | Basis |
|---|---|---|
| Legs | Three, 420 mm long, 45 degrees from the body axis | Team measurement |
| Foot triangle | 674 mm per side | Measured; equilateral contact geometry assumed |
| CG height | 368 mm above floor | Hand/string balance; uncertainty discussed in mass report |
| Mass | 1.1733 kg | Foot-load sum |
| Center-to-foot radius R | 389.1 mm | 674 / sqrt(3) |
| Minimum center-to-edge distance b | 194.6 mm | R / 2 |
| Expected hinge radius / height | 92.1 / 297.0 mm | Straight-leg geometry; not independent measurements |

These are pre-impact values. Repaired legs, foot pads or battery placement may change them.

## 2. Static tipping and an ideal energy comparison

For a centered CG above a flat equilateral support triangle, the weakest direction is toward an edge. The geometric tipping angle is `atan(b/h)`, about **27.9 degrees**, with b = 0.1946 m and h = 0.368 m. A lateral CG shift or uneven contacts changes it.

The CG must rise by `sqrt(h²+b²)-h`, about **0.0483 m**, to pass directly over that edge in a rigid quasi-static model. Equating this potential-energy rise to translational kinetic energy gives:

```text
0.5*m*v² = m*g*(sqrt(h²+b²)-h)
v = sqrt(2*g*(sqrt(h²+b²)-h)) ≈ 0.973 m/s
```

**This is an ideal energy comparison, not an allowable landing speed.** It assumes a particular contact/pivot path and ignores impact energy loss, angular momentum transfer, vertical speed, sliding, structural flexibility and fracture. A real leg can fail below this number or behave differently above it. The former 1.14 m/s value belonged to different four-leg geometry and must not be used for this build.

## 3. Ground clearance

The measured motor bottom is 125 mm above the floor; the lowest propeller is nominally 136 mm above it. The reported 9050 propeller designation corresponds to a nominal 114.3 mm radius, pending direct measurement. Upright clearance alone does not establish clearance during tilt, landing, flexure or leg failure.

A simple rotor/ground-effect estimate is not validated for this coaxial installation. Do not infer altitude accuracy, thrust margin or a safe ceiling limit from it.

## 4. What remains to establish

The failed hover included substantial estimated sideways motion and one broken leg. The fracture location and material/contact condition were not recorded, so neither this calculation nor that incident determines a structural rating.

After repair, record actual contact coordinates, hinge geometry, material/joint condition and mass/CG. Define acceptable touchdown vertical speed, lateral speed and attitude, then design an appropriate mechanical verification before claiming the gear tolerates them. The [test plan](../FLIGHT_TEST.md) owns the flight acceptance process.

## 5. Provenance

Geometry: team's 2026-10-04 measurements. Equations: elementary rigid-body geometry and energy balance shown above. No structural simulation, material test, drop test or repaired-gear verification was performed in this documentation review.
