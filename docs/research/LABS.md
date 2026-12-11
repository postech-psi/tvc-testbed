# Lab fit: research questions, evidence, and current routes

Checked **19 October 2026**. This is an assessment of research alignment, not an admissions ranking, a prediction of acceptance, or a claim that a lab will adopt this vehicle. Use [PAPERS](PAPERS.md) for paper verification and [FEASIBILITY](FEASIBILITY.md) for the plant's actual limitations.

## 1. Replace the original single league table

A lab can be an excellent methodological match and a poor immediate match to the current demonstrator. A single ordered list hides that distinction. The important variables are the **claim you can support**, the lab's actual line of work, a prospective supervisor's current interests, and its application mechanism.

| Your strongest completed result | First groups to investigate | Why these rise |
|---|---|---|
| Identified dynamic actuation limits + constrained TVC control | TUM Autonomous Aerial Systems/Ryll; Twente/Sapienza/Franchi; NTU Intelligent Cybernetics/Feroskhan | Direct actuation geometry, allocation, unusual aerial platforms, and relevant modeling/control work |
| Adaptation with a convincing low-dimensional structure and analysis | Caltech ARCL/Chung; TUM LSY/Schoellig; Stanford ASL/Pavone; MIT ACL/How | Learned models, adaptation, uncertainty, and control-oriented validation |
| Agile tracking and rapid adaptation with strong flight evidence | UZH RPG/Scaramuzza; TUM Ryll; TU Delft MAVLab | High-performance flight experimentation and learned/optimal control |
| Formally justified safety under actuator uncertainty | MIT REALM/Fan; GT DCSL/Tsiotras; Caltech ARCL; TUM LSY | Certification, robust filtering, uncertainty, and analysis |
| A genuine advance in sampling-based control | GT ACDS/Theodorou; GT DCSL for safety-focused sampling | Algorithmic MPPI/stochastic-control alignment |
| Planning using a correctly characterized feasible maneuver set | Penn Kumar/GRASP; Stanford ASL; MIT ACL | Strong planning/control connection, conditional on low-level reliability |
| New morphology or interaction capability | EPFL/Empa LSR/Kovač; Franchi; TUM Ryll | Mechanism/control co-design and physical interaction |
| A general adaptive learning-control method across dynamic robots | Berkeley Hybrid Robotics/Sreenath | Strong learning/nonlinear-control transfer, with a broader embodiment story |

These are judgments inferred from the primary sources linked below. The original Caltech ≈ UZH > Stanford > … order cannot be verified as a factual property. It also underweights directly related researchers and conflates affiliation with current recruiting priority.

## 2. Reassessment of the original ten groups

### Caltech — Autonomous Robotics and Control Lab, Soon-Jo Chung

**Verified anchor:** the [official publication list](https://aerospacerobotics.caltech.edu/publications) includes Neural-Fly, minimally sensed fault-tolerant flight, the 2024 meta-MPC paper, and ContractionPPO listed RA-L to appear in 2026. This supports nonlinear/adaptive learning-control alignment. It does not make all of these experiments aerial or all papers hardware-validated.

**Best scientific intersection:** how actuator uncertainty changes an adaptive controller's stability and tracking bounds. A compact actuator-state model with quantified model error is more compelling than a list of learning algorithms.

**Question worth bringing:** can a projected adaptation law preserve a local tracking bound when delay and control authority vary inside an explicitly identified set?

**Evidence to prepare:** identified dynamics with uncertainty, a stability or practical-boundedness argument for a reduced problem, and repeated disturbance trials. If only empirical performance exists, describe it that way.

**Assessment:** retain as a strong methodological target, conditional on mathematical depth. Recruiting and individual project availability were not established by the publications page.

### UZH — Robotics and Perception Group, Davide Scaramuzza

**Verified anchors:** [aggressive-flight research](https://rpg.ifi.uzh.ch/aggressive_flight.html), [Learning on the Fly](https://rpg.ifi.uzh.ch/lotf/), and [open positions](https://rpg.ifi.uzh.ch/positions.html). The literature connection is strong for learned control, real-time optimization, and flight experiments. See PAPERS P05 for deployment qualifications.

**Question worth bringing:** do methods effective with a reliable body-rate interface retain their performance when vectoring dynamics dominate and the actuation envelope is strongly coupled?

**Evidence to prepare:** feasible tracking trajectories, target-device or explicitly offboard timing, a reproducible shift experiment, and error traces including the adaptation transient. Near-limit flight should be defined relative to this plant's measured authority, not a quadrotor speed benchmark.

**Current application distinction:** the inspected positions page lists vision/world-model-oriented projects and an **October 27, 2026** deadline, with screening continuing until filled. It directs candidates to an application form and states emailed applications are not considered. Its advertised skills include a master's/PhD degree. Check eligibility and project relevance; this is not a verified opening specifically for low-level TVC control.

**Assessment:** strong flight/learning fit, but the original generic professor-email strategy conflicts with the lab's stated application route.

### Stanford — Autonomous Systems Lab, Marco Pavone

**Verified anchors:** [current research description](https://stanfordasl.github.io/research/), [COML publisher record](https://journals.sagepub.com/doi/10.1177/02783649231165085), and [L4CasADi proceedings](https://proceedings.mlr.press/v242/salzmann24a.html). The lab now describes six broad thrusts, including foundation models, embodied agents, physical AI safety, data improvement, and high-performance control. Two older coauthored flight/model papers should not stand in for the entire current program.

**Best intersection:** control-oriented model selection or adaptation with results that generalize beyond the specific vehicle. Compare predictive fit with actual closed-loop consequences under limited computation.

**Question worth bringing:** what actuator-model structure gives the largest improvement in constrained control per parameter, datum, and millisecond?

**Evidence to prepare:** a model-complexity/performance/timing curve, held-out configurations, an informative counterexample where better one-step fit worsens control, or a transferable learning objective.

**Assessment:** retain, but qualify the fit as methodological and broad. No specific funded TVC opening was verified.

### Georgia Tech — ACDS Laboratory, Evangelos Theodorou

**Verified anchors:** [lab description](https://sites.gatech.edu/acds/), [low-frequency MPPI](https://arxiv.org/abs/2404.03094), and [MPPI-Generic](https://arxiv.org/abs/2409.07563). The lab's focus on stochastic optimal control, learning, and computation is directly relevant to a sampling-based thesis.

**Question worth bringing:** how should a proposal distribution depend on estimated actuator state and uncertain coupled motor authority, while respecting equal real-time computation budgets?

**Evidence to prepare:** white-noise versus equal-bandwidth shaped-noise baselines, achieved-wrench rather than command smoothness, sample efficiency, latency tails, and an ablation showing why existing colored-noise methods are insufficient.

**Assessment:** strong if sampling/control computation is the contribution. If the final work is CPU NMPC plus system identification, fit remains plausible but less distinctive. Running an existing CUDA library on desktop does not by itself create a new MPPI result or prove Pi deployment.

### Georgia Tech — Dynamics and Control Systems Laboratory, Panagiotis Tsiotras

**Verified anchors:** [current lab](https://dcsl.gatech.edu/), [publication list](https://dcsl.gatech.edu/publications/), [RPCBF paper](https://arxiv.org/html/2410.11157v3), and [data-driven covariance control](https://proceedings.mlr.press/v242/pilipovsky24a.html). The uncertainty/safety/control alignment is well supported.

**Question worth bringing:** can actuator identification reduce uncertainty conservatism without losing feasibility when available authority changes?

**Evidence to prepare:** uncertainty sets or distributions justified by independent data, an estimator with an excitation analysis, and a clear distinction between robust bounds and empirical confidence intervals. Do not add covariance steering merely because it appears in the lab's publications; use it only when distribution shaping is actually the problem.

**Assessment:** retain as a strong target for a mathematically explicit uncertainty/safety thesis. Theory-only linear results need a careful bridge to this nonlinear plant.

### MIT — Aerospace Controls Laboratory, Jonathan P. How

**Verified anchors:** [ACL's current site](https://acl.mit.edu/), [adaptive policy distillation](https://arxiv.org/abs/2303.15688), [adaptive USV/reachability](https://arxiv.org/abs/2410.01038), and [recent insect-scale aerobatic control](https://www.nemohsiao.net/research/learning-aerobatics). The last is useful current evidence that unusual aerial hardware plus learning/control remains relevant.

**Question worth bringing:** can an authority-aware predictive teacher be distilled into a fast adaptive controller while preserving specified performance and quantifying constraint failures?

**Evidence to prepare:** teacher/student comparison on held-out shifts, full timing, a failure/coverage analysis, and explicit sensing/compute deployment conditions. A distilled network does not automatically inherit the teacher's guarantees.

**Assessment:** stronger than the original “planning is broader, so rank lower” rationale suggests. Keep ACL distinct from MIT REALM below; the relevant PI depends on whether adaptation/optimal control or verification is central.

### University of Pennsylvania — Kumar Lab / GRASP, Vijay Kumar

**Verified anchors:** [lab](https://www.kumarrobotics.org/), [motion-planner study](https://arxiv.org/abs/2309.13720), [safe interval planning](https://arxiv.org/abs/2409.10647), and [vision-based avoidance](https://arxiv.org/abs/2405.10391). These support a planning/autonomy link, not a special preference for coaxial TVC.

**Question worth bringing:** can planning with a time-dependent attainable actuation model increase feasible task completion at a matched tracking budget?

**Evidence to prepare:** a feasible maneuver model, planner/controller comparison, and robust tracking under realistic estimation. The static four-input wrench map does not justify claiming independent six-axis force/attitude control.

**Assessment:** conditional, strongest after a reliable low-level controller exists. Do not expand into vision to fit a lab before finishing the current scientific question. Exact supervisory availability was not investigated through private contacts.

### UC Berkeley — Hybrid Robotics, Koushil Sreenath

**Verified anchors:** [research mission](https://hybrid-robotics.berkeley.edu/), [publications](https://hybrid-robotics.berkeley.edu/publications/), [people](https://hybrid-robotics.berkeley.edu/people/), and P25–P28. The lab explicitly includes underactuated/aerial systems; describing it as exclusively legged would be wrong. The selected recent learning papers nevertheless predominantly concern locomotion.

**Question worth bringing:** can a history-based adaptive controller distinguish plant variation from actuator lag while respecting physical input bandwidth?

**Evidence to prepare:** method transfer across at least distinct plant configurations or another dynamical benchmark, matched observation histories, and physically enforced constraints rather than only smoothness rewards.

**Assessment:** credible general-controls target, less direct for a vehicle-specific identification project. Raise its priority if a reusable learning/control result emerges; do not invent a broader result for application branding.

### TU Delft — Micro Air Vehicle Lab, Guido de Croon / Christophe De Wagter and collaborators

**Verified anchors:** [current lab](https://mavlab.tudelft.nl/), [optimal network control](https://repository.tudelft.nl/record/uuid%3A16169a19-bf6b-4681-8ecc-18a9f2bd5e0f), [neuromorphic paper](https://arxiv.org/abs/2303.08778), and [optic-flow observability](https://www.nature.com/articles/s41586-022-05182-2). The current lab also lists nonstandard tiltrotor work; embedded efficiency is not its only relevant thread.

**Question worth bringing:** how much performance is lost when an authority-aware optimal controller is compressed for limited onboard computation, and can structured moment/actuator estimation recover it?

**Evidence to prepare:** measured latency/performance tradeoff, onboard tests, honest sensing assumptions, and feasible maneuver tests.

**Assessment:** retain. The optimal-control/adaptation paper is more immediately relevant than launching a specialized neuromorphic hardware or minimal-sensing project.

### Kovač ecosystem — EPFL/Empa Laboratory of Sustainability Robotics

**Current affiliation correction:** [EPFL's profile](https://people.epfl.ch/mirko.kovac?lang=en) describes Mirko Kovač as director of the joint EPFL/Empa LSR and an honorary professor at Imperial, where he previously founded ARL. An “Imperial/Kovač PhD” cannot be assumed to be the current default route.

**Verified anchors:** the profile, [2025 aerial-manufacturing review](https://discovery.ucl.ac.uk/id/eprint/10208790/), and [perching work](https://arxiv.org/abs/2403.01890).

**Question worth bringing:** does a particular vectoring mechanism enable a useful interaction or deployment mode whose benefits can be measured under realistic actuation and energy limits?

**Evidence to prepare:** an actual new capability and task-level benefit. The current four-input platform cannot simply claim arbitrary interaction-wrench control, and a construction/perching review is not evidence of that capability.

**Assessment:** conditional hardware/application fit; lower priority if the thesis remains free-flight predictive tracking. Verify the specific EPFL/Empa position and doctoral affiliation when applying.

## 3. Five additions the original survey missed

### TUM — Autonomous Aerial Systems, Markus Ryll

[Official group](https://www.asg.ed.tum.de/en/aas/startseite/) describes real-time control, state estimation, aerial manipulation and design. Ryll coauthors both P07/P10, and the group's tiltrotor/design lineage is documented in [TUM's profile](https://tum-asia.edu.sg/cn/faculty/markus-ryll/). A [2026 dynamic-inversion preprint](https://arxiv.org/abs/2605.12071) also provides a useful model-based versus sensor-based comparator to screen.

**Why add:** this connects the original survey's neural-MPC references directly to a faculty member whose platform/control interests are particularly close. Bring a command-to-wrench model, actuator-state estimation, and a constrained-control comparison. Ask which identifiable actuator structure should enter the optimizer and which should remain inside low-level feedback. **High priority for the narrowed thesis.** Specific opening availability not verified.

### University of Twente / Sapienza — Antonio Franchi

[Current official profile](https://people.utwente.nl/a.franchi) states joint full-professor appointments at Twente and Sapienza. It describes aerial robotics control and physical interaction. [Bicego et al.](https://arxiv.org/abs/1911.08183) is a particularly close actuator-aware NMPC anchor.

**Why add:** actual actuator geometry, multidirectional thrust, allocation and physical constraints are central here, not just transferable from a generic quadrotor. Bring an honest static/dynamic authority characterization and explain why four-input TVC differs from overactuated platforms. The strong question is whether uncertain dynamic reachability improves task selection and control. **High priority for identification/authority-aware control.** Match the specific project to the correct appointment and doctoral route.

### MIT — Reliable Autonomous Systems Lab, Chuchu Fan (REALM)

[MIT's faculty profile](https://aeroastro.mit.edu/people/chuchu-fan/) identifies Fan's focus on formal methods, learning and safe control. P15 and P16 are direct jointly authored safety references. The name is **REALM**, not an inferred subteam of ACL.

**Why add:** if safety filtering becomes the actual contribution, this is at least as direct a methodological target as a generic MIT ACL pitch. Bring a precise avoid set, bounded uncertainty and actuator-delay formulation, a feasible fallback, and a reduced problem with a conditional guarantee. **High priority only when the safety claim has substance.** A simple clipping supervisor alone is not that evidence.

### TUM — Safety, Performance and Reliability for Learning Systems, Angela Schoellig

[Current TUM profile](https://www.ce.cit.tum.de/lsy/prof-angela-schoellig/) lists a TUM professorship and Toronto association and emphasizes learning for safe/reliable robotic control. [safe-control-gym](https://www.dynsyslab.org/wp-content/papercite-data/pdf/yuan-ral22.pdf) is a direct reproducibility and evaluation anchor.

**Why add:** this project needs fair comparisons of control, adaptation, constraints, and data efficiency. Bring a reproducible control-oriented learning experiment with explicit uncertainty and measurement limits. **Strong methodological fit** for an experimentally disciplined safe-learning thesis. Do not treat historical Toronto association as proof of the current location of a particular opening; use the linked current hiring route.

### NTU Singapore — Intelligent Cybernetics Group, Mir Feroskhan

[Official group](https://www.ntu.edu.sg/rrc/robotics-research-centre-groups/intelligent-cybernetics-group) describes intelligent flight control, navigation, implementable AI, and aerial morphologies. Feroskhan is a corresponding author of the directly relevant T-RO coaxial paper N01.

**Why add:** this is a concrete platform/control connection absent from the prestige-heavy original list. Bring a technical comparison to N01, especially coupled actuation, actuator dynamics and uncertainty. Ask what experimental limitation of the earlier coaxial design most constrains more demanding flight. **High platform-specific fit**; a clean distinction from the group's existing work is essential. No current funded opening was verified.

## 4. What to prepare before outreach

Use one evolving research package rather than fifteen inconsistent descriptions of an unbuilt method:

1. **One-page problem statement:** actual geometry, four input coordinates, measured/unmeasured quantities, one hypothesis, and the closest two papers.
2. **One evidence figure:** requested versus achieved wrench or trajectory tracking under a feasible shift, with repeated runs and clear baselines.
3. **One reproducible command:** a fixed benchmark/configuration that recreates the figure from versioned data.
4. **One specific question:** an assumption or technical limitation that overlaps the faculty member's expertise.

Tailor emphasis, not results. If the method is not certified, do not pitch it as certified to one professor. If control runs offboard, retain that fact in the video and memo. Cite joint work accurately rather than attributing it solely to the most prestigious coauthor's lab.

Follow each group's public application instructions first. A research discussion email is not a substitute for a formal application and should not be described as one. The UZH instructions are an explicit example where the original generic email template should not be used as an application. This review has sent no messages or applications.

## 5. A practical shortlist to update at each milestone

For the currently recommended **actuator/authority** project, investigate **Ryll, Franchi, Feroskhan, Chung, and Schoellig** first for detailed technical alignment; retain **Scaramuzza, Pavone, How, and Tsiotras** as strong conditional methodological targets. Add **Fan** if a real safety result develops and **Theodorou** if sampling itself becomes central. Penn, Berkeley, Delft and Kovač's group remain relevant under the branches described above.

This prioritizes reading and preparing a relevant research package. It does not mean these researchers are more likely to admit the user, currently have funding, or would support the same project. Recheck positions and faculty interests before an actual application; no private recruiting information was accessed.
