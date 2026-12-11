# Research review and repository roadmap

Prepared **19 October 2026 (Asia/Seoul)**. Repository inspected after a successful `git pull --ff-only`: `main`, base commit `ce3d48d4fd19d7680ef4b1d92f2fab7bff186c31`; origin `postech-psi/tvc-testbed`. The pull reported already up to date.

The user reports successful basic PID hover. The checked-in code demonstrates simulated hover; this review does not reinterpret the user's statement as proof of a particular physical flight experiment. No flight logs, current hardware bill of materials, measured final inertia, team availability, application deadline, or accessible project memory file was found in the active checkout. `docs/GUIDE.md` supplies the Pi 5/Pixhawk 6C plan and calibration caveats. The local Codex memories directory was empty. Those unknowns remain explicit rather than being filled with invented resources or deadlines.

## Recommendation

Build the thesis around **prediction and control of the available actuation authority**, beginning from the successful PID baseline. A defensible working title is:

> **Authority-Aware Predictive Control of a Bandwidth-Limited Coaxial Thrust-Vectoring Vehicle**

The question is whether a controller that predicts coupled motor thrust/torque, gimbal delay, rate limits, and uncertain actuator state can track feasible references better than a strong baseline while correctly detecting when the requested motion is unavailable. Add low-dimensional adaptation if fixed identified models fail under repeatable shifts. Add a neural residual only if it improves held-out closed-loop results beyond parameter adaptation. Formal safety is a separate, conditional contribution.

The original strategy has a sensible motivation—use hardware to answer a general control question—but an oversized implementation plan. Identification, constrained MPC, online neural learning, certification, fault isolation, and aggressive flight are each substantial. Plan one strong experimental paper first; a second paper is an option after evidence, not a scheduled entitlement.

## Read the review

| Document | What it resolves |
|---|---|
| [FEASIBILITY.md](FEASIBILITY.md) | Physical limits, implementation gaps, viable scientific claims, experiment design, and reasons to narrow scope |
| [PAPERS.md](PAPERS.md) | Audit of all 34 distinct named works in the pasted survey, omitted direct prior art, and detailed transfer/limitation analysis |
| [LABS.md](LABS.md) | Evidence-based reassessment of the original ten groups plus five relevant additions, current affiliations, and conditional research fit |
| [ROADMAP.md](ROADMAP.md) | Dependency-ordered work packages tied to exact repository files, acceptance criteria, first month, and conditional longer-term schedule |
| [model_audit.py](model_audit.py) / [model_audit.json](model_audit.json) | Reproducible numerical inspection of the configured vehicle; these are model calculations, not new hardware measurements |

## The corrections that matter most

1. **Direct platform prior art was missing.** Chen et al., *Design, Modeling, and Control of a Coaxial Drone*, T-RO 2024, already includes a two-servo/coaxial system and physical validation. Bicego et al., JIRS 2020, already combines realistic actuator limits and NMPC. Hardware configuration plus actuator-aware MPC is insufficient as a broad novelty claim. [Chen paper](https://faculty.sustech.edu.cn/wp-content/uploads/2024/05/2024050116133964.pdf), [Bicego paper](https://arxiv.org/abs/1911.08183).
2. **Learning on the Fly is real, but the deployment assumptions differ.** The real experiments use motion capture and an offboard workstation; all experiments use an RTX 4090/14900KF. The policy commands collective thrust and body rates. A five-second learning headline is not a guaranteed five-second recovery or a Pi 5 result. [Full paper, Sections III–IV](https://arxiv.org/html/2508.21065v2).
3. **ContractionPPO is a quadruped result.** Its contraction analysis does not supply TVC obstacle/input safety or a certificate that automatically survives arbitrary online updates. Caltech lists it as RA-L, to appear, 2026. [Project](https://contractionppo.github.io/), [Caltech record](https://aerospacerobotics.caltech.edu/publications).
4. **Two bibliographic errors change the reading narrative.** *Control-oriented meta-learning* is IJRR **2023**, not 2024; *Data Lifecycle Management…* is associated with IEEE Aerospace **2023**, not CDC 2024. [Publisher](https://journals.sagepub.com/doi/10.1177/02783649231165085), [ASL research page](https://stanfordasl.github.io/research/).
5. **A four-input coaxial TVC is not a six-axis independently actuated aircraft.** Its force and moment are coupled. More gimbal authority does not imply arbitrary body wrench, and a lost vector axis cannot generally be compensated by allocation alone. See the derivation and numerical rank check in FEASIBILITY.
6. **The current model has little reserve for large combined shifts.** Configured thrust-to-weight is 1.366; +20% mass with −10% thrust leaves only 1.024 before tilt, torque balance, or reserve. Maximum zero-axial-torque thrust from the fitted map is approximately 17.03 N. These calculations depend on legacy estimates and must be remeasured on the final assembly.
7. **Lab fit should be conditional.** TUM Ryll and Franchi's Twente/Sapienza work are unusually direct matches for actuator/geometry research. Caltech, UZH, Stanford, GT, and MIT remain sensible methodological matches, but publications do not establish openings or admission probabilities. Kovač's current primary route is EPFL/Empa, with an honorary Imperial appointment. [Ryll](https://www.asg.ed.tum.de/en/aas/startseite/), [Franchi](https://people.utwente.nl/a.franchi), [Kovač](https://people.epfl.ch/mirko.kovac?lang=en).

![Static coupled motor authority calculated from the configured polynomial](authority.png)

The shaded grid is the fitted command-to-thrust/torque image, not a confidence region. The green segment is the existing allocator's hover interval. The orange point is a locally optimized zero-Q maximum candidate; it is not a globally certified hardware limit. Recreate the figure with `python docs/research/model_audit.py --figure docs/research/authority.png`.

## Validation performed

- The repository's three existing unit checks passed with Python 3.12 and the four declared requirements installed into a temporary directory. The system Python lacked dependencies; no project dependency file was changed.
- Re-ran the default five-second analytic hover: final altitude about 1.999981 m, lateral attitude errors about +0.00963°/−0.01274°, and no reported allocator saturation. This is the existing perfect-estimator simulation, not hardware validation.
- Reproduced the static wrench rank, hover headroom, delay phase loss, and command/forward-map discrepancy in `model_audit.json`.
- No Gazebo/ROS or Pixhawk hardware run was performed on this macOS host. The documentation roadmap leaves those checks to their appropriate environment.

## How to use the evidence

PAPERS distinguishes bibliographic verification, full-method inspection, and author-abstract inspection. A verified title is not an independently reproduced result. Percentages reported by authors stay attached to their task, baseline, hardware, and evaluation window. All proposed improvements, implementation choices, lab-fit judgments, and schedule estimates are recommendations made in this review, not claims established by the cited papers.

No controller behavior was changed for this review. The analysis script lives under documentation and imports the existing model. The roadmap is a concrete implementation specification; its proposed modules are not claimed to exist yet.
