# Linsen / Spannagl transfer study

Start with [REPORT.md](REPORT.md) and the [completed gallery](../../../out/attitude_learning/paper_reproduction/index.html). This folder owns the independent research implementations. There is no ROS entry point, deployment command or production import.

| File | Purpose |
|---|---|
| `linsen.py`, `LINSEN_FIDELITY.md` | Direct nonlinear MPC, augmented EKF, CGL free-time guidance; exact/adapted/unavailable source correspondence |
| `spannagl.py`, `SPANNAGL_FIDELITY.md` | Nonlinear outer MPC, offset filter, free-time guidance; common archived inner PID |
| `common.py`, `bootstrap.py` | Shared coordinate/math and measured configuration; hash-verified archived plant imports |
| `runner.py`, `PROTOCOL.md` | U135-only development, frozen selection, U139 measured-origin validation |
| `diagnostics.py` | Explicitly post-hoc actuator/observer/delay interventions; no retuning |
| `guidance_demo.py` | Two free-time point-mass guidance examples, separate from the HOLD recovery test |
| `test_linsen.py`, `test_spannagl.py`, `test_audit.py` | Numerical, frame, causality, handover and source-isolation checks |
| `publish.py` | Completed-output plots, report and gallery; no flight/simulator imports |

Dependencies: Python scientific stack already used by the repository, plus CasADi3.8.2 (IPOPT included in the tested wheel). These are research dependencies, not additions to the Pi image. The frozen model source remains under `out/attitude_learning/research_selection/isolated_full_loop`; `bootstrap.py` verifies its complete original source/data manifest before import. Do not substitute current live navigation/control modules.

```text
python -m pytest studies/attitude_learning/paper_reproduction -q
python -m studies.attitude_learning.paper_reproduction.publish
```

For a new deliberately separate numerical reproduction, the stage order is `runner development`, `runner validation`, then `diagnostics` and `guidance_demo`. Existing selection and validation receipts intentionally reject silent replacement: preserve a completed experiment before creating another version, and change the output root explicitly. No candidate may be selected by inspecting its U139 validation outcome. Results already present can be inspected and republished without running the numerical study again.

The16 invalid first-development branches are retained under `invalid_prefix_sync/`, with the reason and unchanged candidate grid recorded. They are excluded from all final tables/plots. The accepted run comprises16 development branches,45 primary/sensitivity/censored validation branches,16 post-hoc diagnostic branches and4 guidance plans. Twenty-seven checks passed before the final selection/validation. Every result is a conditional simulation, not a flown alternative-controller response.

Current evidence supports retaining PID. The nominal Spannagl XY improvement motivates an actuator/uncertainty-aware research extension, but poorer shifted-model behavior, height/tilt tradeoffs, an undocumented attitude interface and compute delay prevent an overall replacement claim. Neither publication is mislabelled as a convex SOCP/QP controller.
