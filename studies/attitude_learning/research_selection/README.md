# Research selection: physical tests and paper potential

2026-11-10. Research-only expansion of the [earlier setup study](../adaptive_setups/README.md). Start with [REPORT.md](REPORT.md), then the [physical-test and paper plan](PAPER_AND_TEST_PLAN.md). Generated figures and receipts are under `out/attitude_learning/research_selection/`.

| File | Owns |
|---|---|
| `REPORT.md` | Ranked conclusions and numerical evidence across separate assays |
| `CONVEX_METHODS.md`, `convex_sources.json` | Convex formulations, assumptions, source depth and author-code revisions |
| `LEARNING_METHODS.md`, `learning_sources.json` | Learning/data-driven methods, original-paper advantages and transfer limits |
| `PAPER_AND_TEST_PLAN.md` | Falsifiable paper routes, strong comparisons and prospective physical evidence |
| `SELECTION_PROTOCOL.md`, `VALIDATION_DESIGN.md` | Pre-result criteria and real-origin full-loop information boundary |
| `predictive.py`, `controllers.py` | New soft-state and finite-delay scenario QPs; fixed research comparators |
| `full_loop.py`, `evaluate_full_loop.py` | Past-only U139 initialization and 168 coupled-loop forecasts |
| `isolate_full_loop.py`, `compare_full_loop.py` | Exact archived-source recovery and descriptive paired comparisons |
| `robust_ilc.py`, `robust_ilc_study.py`, `robust_ilc_plots.py` | Exact/scenario constrained ILC, development/final split, standalone output audit |
| `experiment_design.py`, `EXPERIMENT_DESIGN.md` | Convex probe allocation and conditional information scores |
| `AUDIT.md` | Independent mathematics, causality, constraints and source audit |
| `publish.py` | Read-only-output plots/gallery; imports no vehicle or simulator module |
| `BROAD_RESEARCH_MAP.md` | Broad27-family selection beyond solver names, primary-source search scope and coherent projects |
| `ONBOARD_GUIDANCE.md`, `ONBOARD_PRIOR_ART.md`, `onboard_sources.json` | Actual onboard precedent, recent SCvx/guidance code, formulation choices and proposed test sequence |
| `ONBOARD_LEARNING_NOTE.md`, `onboard_learning_sources.json` | Geometric, observer, adaptive, nonlinear predictive and data-driven alternatives; novelty boundaries and source depth |
| `guidance_screen.py`, `test_guidance_screen.py` | Optimistic18-case point-mass SOCP feasibility screen and four tests; no attitude/servo/PID/SCvx implementation |

## Completed-artifact inspection

`python -m studies.attitude_learning.research_selection.publish` reads the completed research outputs and writes the local gallery. It does not rerun numerical simulations or touch hardware. The full-loop publisher requires the verified isolated rerun, not the original run whose final guard rejected concurrent edits. `python -m studies.attitude_learning.research_selection.robust_ilc_plots` independently checks the ILC outputs without importing production code.

## Numerical reproduction and source versions

The live working tree was changed concurrently by another task after this study had frozen its sources. Its updated navigation dataclass no longer accepts an argument in archived U139 settings. Do not run an old-data assay against that new tree and call it the frozen comparison. Preserve the external changes.

The full-loop recovery script copies only explicitly named, hash-checked files into `out/attitude_learning/research_selection/isolated_full_loop/`. Three required production files come from a deployment archive whose bytes match the original protocol; other retained dependencies are copied only if their hashes match. No symlink/junction or archive-path extraction is followed. The isolated protocol links to the original protocol, retains identical cases/methods/parameters and lists unused live modules excluded from its dependency set.

Run `python -m studies.attitude_learning.research_selection.evaluate_full_loop run --workers 2` **from that isolated repository root**, with its sources on the Python path. Its completed manifest prevents silently mixing protocols. The original rejected run remains available for comparison; it is not overwritten. See the recovery receipt and verified publication for exact source and output hashes.

The original numerical entry points, for a matching separately preserved source version, are:

```text
python -m studies.attitude_learning.research_selection.evaluate_full_loop prepare
python -m studies.attitude_learning.research_selection.evaluate_full_loop run --workers 2
python -m studies.attitude_learning.research_selection.robust_ilc_study --stage prepare
python -m studies.attitude_learning.research_selection.robust_ilc_study --stage development --workers 2
python -m studies.attitude_learning.research_selection.robust_ilc_study --stage final --workers 2
python -m studies.attitude_learning.research_selection.experiment_design
```

These commands are intentionally guarded: existing protocol/selection/receipt artifacts cannot be casually overwritten. The ILC final hashes, support/query histories and the later concurrent-edit annex are separate records. Its query computations finished before the observed production modifications; the postprocessor does not claim the current workspace still matches the earlier lock. Older studies are retained with their original version requirements.

Dependencies are the existing scientific stack plus OSQP and CVXPY/Clarabel for research optimizers. The new research has no ROS entry point, hardware command, deployment command or learned weight consumed by the production controller.
