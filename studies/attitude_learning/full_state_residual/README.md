# Full-state residual learning for TVC hover

This study extends the [two-axis hover study](../adaptive_residual/README.md). It learns six body-frame acceleration residuals and compares lateral correction with a bounded correction on both rings and both motors. The entry points are research scripts. They read archived logs and run the local simulator.

## Recordings and prediction

`replay.py` joins Pi `controller.csv` commands, loaded voltage and height to acquisition stamps in the matching ROS bag. `/tvc/state` supplies attitude, gyro and velocity. `/tvc/autopilot` supplies the navigation-valid flags and reset counters used to qualify the velocity labels. Each recording uses its archived vehicle parameters and the recorded axis convention. The nominal actuator state comes from earlier PWM and ring commands, the bench thrust and reaction-torque surface, and the shared delay and actuator dynamics.

Use four 6 November recordings to fit, the U139 recording from that day for model selection, and two 15 November recordings for evaluation. The [recording list and eligibility](../adaptive_residual/settings.yaml) give the exact split. At each sample, predict the increment from current state and earlier commands. Average increments over complete 100 ms windows for scoring. An adaptive variant uses the error from a completed block only for later predictions. Give each armed interval equal weight when fitting and scoring on each axis.

The lateral comparator fits two angular outputs with 12 features. The full residual fits all six outputs with 29 features and compares linear and Gaussian-basis ridge models. The structured model fits 22 bounded effective coefficients covering collective and voltage response, reaction torque, lever arm, CG, inertia, servo effectiveness and reaction, lag, drag, near-ground thrust and constant offsets. The online variants update six biases, six biases plus six output scales, or the bounded physical coefficients. The model file records validation selections and the singular values of the column-normalized physical fit. The optional feature audit refits with each group of inputs removed and selects each model on U139 before scoring the November 15 data. Removing direct ring or motor signals can leave information about them in the nominal acceleration inputs.

The nominal acceleration is a prior. GNSS-aided velocity and height are estimator signals, and the IMU supplies body rates. Actual servo travel, motor RPM, thrust and hand-contact forces are unavailable in the flight records. The physical coefficients describe effective corrections in the sampled envelope. Multiple coefficients can explain the same observations.

Fixed learned features with online coefficient estimation were motivated by [Neural-Fly](https://arxiv.org/html/2205.06908v2). Command-based actuator reconstruction uses the same motivation as [Eschmann et al.](https://arxiv.org/abs/2404.07837). The fitted bases and online law are the ones defined here.

## Closed-loop comparison

Keep the existing horizontal and height loops, motor map, command delay and actuator bounds. On the LQR candidate, filter the learned lateral angular acceleration at the ESO bandwidth and account for the learned term in the ESO prediction. The secondary allocation uses the two remaining local input directions while preserving commanded lateral angular acceleration to the configured tolerance. It uses a washout on the residual so that the existing height and horizontal integrators still set steady trim. Recheck the nonlinear thrust and reaction-torque map and ring limits before accepting the correction.

Run nine methods on each of 20 common cases. The four existing families vary force, direction, ring delay/authority and CG. Four additional cases combine payload and weaker actuators, or lateral force, downward force and axial torque. The plant variations and disturbances are modeled. The navigation and height estimates in this comparison are simulated with delay and without GNSS or barometer wander. The paired allocation checks repeat the same cases with lateral compensation and secondary allocation applied individually. The score requires a settled pre-load interval, no more than 1 m horizontal excursion and 0.20 m height loss, and re-entry to the existing [joint recovery band](../../../docs/CONTROLLER_EXPERIMENT.md) for 0.5 s. Those thresholds score the simulation.

The artifacts include coverage, models, per-arm prediction errors, traces, all-attempt pass counts, paired metrics and a run protocol with source fingerprints. Plot responses use solid curves and dotted references. The 183 mm figures export as PNG and vector artwork. [Nature figure guide](https://research-figure-guide.nature.com/figures/preparing-figures-our-specifications/)

## Run from the repository root

The scripts use the existing research dependencies, plus the MCAP ROS 2 decoder. The additional decoder can be installed in the study output directory.

```powershell
python -m pip install mcap-ros2-support==0.6.0 --target out/attitude_learning/full_state_20261118/deps
python -m studies.attitude_learning.full_state_residual.replay --workers 3
python -m studies.attitude_learning.full_state_residual.learning
python -m studies.attitude_learning.full_state_residual.learning --feature-audit
python -m studies.attitude_learning.full_state_residual.simulation --workers 8
python -m studies.attitude_learning.full_state_residual.simulation --allocation-ablation --workers 8
python -m studies.attitude_learning.full_state_residual.plots
python -m pytest tests/test_full_state_residual_study.py -q
```

Results go to `out/attitude_learning/full_state_20261118/`. Use `simulation --quick --out <directory>` for one matched case. Use `simulation --case <case-id> --step 0.001 --out <directory>` to check integration sensitivity for one condition without overwriting the default run.
