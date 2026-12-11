# Flight-domain controller study

Research code for the 2026-11-07 follow-up: use the actual TVC operating domain,
align filtered learning regressors with residual labels, and implement explicit
original-paper equations before comparing controller families. All vehicle
programs, deployed settings and original log files remain unchanged.

The PID baseline remains `fast_plus` with angle P 2.25, rate P 9, rate I 4.8,
lateral I contribution limit 3 rad/s² and command low-pass 5 Hz. Historical U135
used an I limit of 2 rad/s²; its recorded curve is consequently distinct from
the current PID simulation.

## Files and ownership

| File | Purpose |
|---|---|
| `controllers.py` | Frozen initial implementation: mapped actuator observer, nominal dynamics, discrete rate ESO, actuator-space INDI and composite adaptation |
| `learning.py` | Shared Butterworth filtering, chronological support/query fitting and original-equation composite adaptive head |
| `daiml.py` | Domain-adversarial representation learning, with original-source references and declared TVC adaptations |
| `train.py` | Reproducible fixed30/100epoch training commands, immutable artifacts and first30history comparison |
| `data.py` | Explicit real training intervals and training-only operating-domain statistics |
| `experiment.py` | Initial fixed training/development/final protocol; development selection and immutable receipts |
| `refinement.py` | Separate frozen integration protocol and development selection, followed by final synthetic/measured evaluation |
| `actuator_integration.py` | Separate integration corrections: common PID startup and individually selectable reaction/reference feedforward terms |
| `effective_allocation.py` | Private angular allocation using estimated delivered thrust; prescribed total thrust and the motor map remain unchanged |
| `development_mechanism.py` | Development-only diagnosis of cold INDI initialization and a two-factor feedforward ablation |
| `development_allocation.py` | Four development-only branches isolating angular effectiveness scheduling |
| `prediction_audit.py` | Prefix-only frozen-head prediction and training-support feature coverage after final selection |
| `plots.py` | Read-only publication plots and local HTML gallery |
| `matched_basis.py` | Predeclared supplementary constant-versus-learned basis comparison with identical adaptation settings |
| `resume_matched.py` | Serialized completion of the recorded historical-cache import failure; preserves partial outputs and checks primary-result hashes |
| `summarize.py`, `final_audit.py` | Event-weighted scores, fixed evaluation gates and independent checks of artifacts and source hashes |
| `LITERATURE_IMPLEMENTATIONS.md` | Original-paper equations, implementation boundaries and information-use audit |
| `REPORT.md` | Final interpretation, numerical findings and remaining limitations |

Generated protocols, model artifacts, traces, plots and receipts belong in
`out/attitude_learning/flight_domain/`, outside Git. Initial development results
are preserved when a subsequent integration protocol is introduced. Do not
overwrite them to make a later result appear to have been selected in advance.

## Interpretation

- Representation fitting uses declared training data; controller parameters use
  whole development tasks. Final tasks cannot change a selected candidate.
- The real flights were previously inspected. Temporal exclusion prevents new
  fitting leakage, but does not make this a blind flight trial.
- Measured-state forecasts prescribe recorded attitude reference, thrust and
  voltage. Subsequent measured attitude/rate is never fed into simulated feedback.
- Estimated ring motion comes from past commands and the actuator model. It is
  not an encoder measurement. Residual labels include model error and unknown
  hand/contact forces; they are not independent torque measurements.
- M0/M1/M2 are plant hypotheses, not confidence bounds. Ground-contact and crash
  dynamics are outside these attitude-response comparisons.
- An observer bench-voltage model is an offline hypothesis. Production voltage
  compensation remains unchanged.

The initial INDI implementation has a documented cold-start problem: filtering
starts with zero thrust, making the initial effectiveness inversion undefined.
The integration adapter uses a predetermined common PID prefix to obtain past
actuator history before simulated engagement. This adds no flight stop or
navigation quality condition. Measured forecasts already have a recorded prefix.

The follow-up integration also keeps the modeled ring-inertia reaction inside
the observer and plant while excluding it from direct feedforward cancellation.
It is input-dependent actuator dynamics, not an independent external bias.
Angular allocation can use estimated delivered thrust to schedule its private
lever coefficient; this does not introduce motor voltage compensation.

## Reproduction

Use the repository's existing Python environment from its root. Training and
selection commands refuse to overwrite incompatible frozen artifacts. Follow
the final report's protocol/version when reproducing published comparisons.

```text
python -m studies.attitude_learning.flight_domain.experiment --stage protocol
python -m studies.attitude_learning.flight_domain.experiment --stage training --workers 4
python -m studies.attitude_learning.flight_domain.train --epochs 30
python -m studies.attitude_learning.flight_domain.experiment --stage development --workers 4
python -m studies.attitude_learning.flight_domain.development_mechanism --workers 4
python -m studies.attitude_learning.flight_domain.development_allocation
python -m studies.attitude_learning.flight_domain.train --epochs 100
python -m studies.attitude_learning.flight_domain.refinement --stage protocol
python -m studies.attitude_learning.flight_domain.refinement --stage development --workers 4
python -m studies.attitude_learning.flight_domain.matched_basis --stage declare
python -m studies.attitude_learning.flight_domain.refinement --stage final --workers 1
python -m studies.attitude_learning.flight_domain.matched_basis --stage run --workers 1
python -m studies.attitude_learning.flight_domain.prediction_audit --selection out/attitude_learning/flight_domain/refinement/selection.json --representation out/attitude_learning/flight_domain/learning/representation_100.json
python -m studies.attitude_learning.flight_domain.summarize
python -m studies.attitude_learning.flight_domain.final_audit --write-receipt
python -m studies.attitude_learning.flight_domain.plots
python -m pytest tests/test_flight_domain_controllers.py tests/test_flight_domain_learning.py tests/test_flight_domain_mechanism.py tests/test_flight_domain_prediction.py tests/test_flight_domain_training_cli.py -q
```

The commands above describe reproduction from a clean output tree. This
workspace already contains frozen training artifacts, so the training command
will refuse to replace their model, recipe or receipt. To reproduce just the
training independently, give a fresh directory inside `out/`:

```text
python -m studies.attitude_learning.flight_domain.train --epochs 30 --output-dir out/attitude_learning/flight_domain/reproduction_learning
python -m studies.attitude_learning.flight_domain.train --epochs 100 --output-dir out/attitude_learning/flight_domain/reproduction_learning
```

Both commands use the existing `training/tasks.json`, seed20261107 and fixed
DAIML defaults. The100epoch run starts from epoch1, preserving the Adam,
discriminator and random-number sequence; it checks its first30history against
the30epoch artifact when present. `--reference30` can name another existing
30epoch artifact explicitly. These commands never retrain against final labels.
The recorded refinement runner consumes its canonical, hash-pinned artifacts;
an independent reproduction directory does not silently change that selection.

Final evaluation uses a frozen protocol and development selection. Plotting
requires its completed final receipt. Development failures must be understood
before selecting the final protocol.
The output gallery is a local artifact and does not publish or deploy code to
the Raspberry Pi or Pixhawk.

The recorded supplementary run hit a concurrent import race: the historical
U135 loader rewrites its derived Python cache, so parallel workers can import
a partly written file. `resume_matched` completed only the measured part
serially, preserving thirteen prior traces byte-for-byte and checking all429
primary output files. The26 synthetic supplementary branches were not rerun.
For fresh reproductions, `--workers 1` avoids this historical-loader race;
the original source and frozen protocols remain preserved. This was an
orchestration failure, not a changed controller, dataset split or candidate.
