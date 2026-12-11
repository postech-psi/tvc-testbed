"""Read-only excitation audit of the frozen first-push training windows.

Only the explicitly listed training rows enter statistics. No model fitting,
control change, hardware access or heldout response evaluation occurs here.
"""
from __future__ import annotations

import numpy as np
from studies.attitude_learning.benchmark import ROOT, dump, model_api, sha
from studies.attitude_learning.flight_domain.data import TRAINING_WINDOWS, build_domain_record


def stats(values):
    a = np.asarray(values, dtype=float)
    return dict(min=float(a.min()), max=float(a.max()), mean=float(a.mean()),
                std=float(a.std()), p05=float(np.quantile(a, .05)),
                p95=float(np.quantile(a, .95)))


def excitation(context, start, end):
    d = context['d']
    rows = d.loc[(d.arm_s >= start) & (d.arm_s < end)]
    a = rows[['thrust_N', 'battery_V', 'gimbal_inner_deg', 'gimbal_outer_deg']].to_numpy()
    # Dimensionless but deliberately NOT centered/scaled to unit variance:
    # otherwise near-constant thrust would falsely appear well excited.
    regressors = np.column_stack((np.ones(len(a)), a[:, 0] / a[:, 0].mean()))
    singular = np.linalg.svd(regressors, compute_uv=False)
    result = dict(samples=len(rows), start_s=start, end_exclusive_s=end,
                  channels={k: stats(a[:, i]) for i, k in enumerate(
                      ('mapped_thrust_N', 'battery_V', 'inner_command_deg', 'outer_command_deg'))},
                  thrust_coefficient_of_variation=float(a[:, 0].std() / a[:, 0].mean()),
                  constant_vs_thrust_regressor_condition=float(singular[0] / singular[-1]),
                  correlation_channel_order=['mapped_thrust_N', 'battery_V', 'inner_command_deg', 'outer_command_deg'],
                  correlation=np.corrcoef(a, rowvar=False).tolist())
    result['ring_limit_fraction'] = dict(
        inner=float(np.mean((a[:, 2] <= -6.98 + .01) | (a[:, 2] >= 6.46 - .01))),
        outer=float(np.mean((a[:, 3] <= -6.86 + .01) | (a[:, 3] >= 6.77 - .01))))
    return result


def build_record():
    contexts = {run: model_api.load_run(run) for run in ('U135', 'U139')}
    domain = build_domain_record(contexts)
    evidence = []
    for window in TRAINING_WINDOWS:
        for role, start, end in (
            ('pre_first_push', window['prefix_start'], window['push_start']),
            ('first_push_response', window['push_start'], window['end']),
        ):
            evidence.append(dict(run=window['run'], role=role,
                                 **excitation(contexts[window['run']], start, end)))
    mass, lever, thrust = 1.1733, .097, 13.
    payload = []
    for added in (.010, .020, .030):
        offset = added * .05 / (mass + added)
        payload.append(dict(added_mass_kg=added, assumed_radial_position_m=.05,
                            cg_shift_mm=1000 * offset, torque_at_13N_Nm=thrust * offset,
                            small_angle_trim_deg=float(np.degrees(offset / lever)),
                            added_inertia_about_combined_CG_kg_m2=mass * added / (mass + added) * .05**2))
    sources = [ROOT/'src/tvc_control/tvc_control/settings/vehicle.yaml',
               ROOT/'docs/vehicle/mass_properties.md', ROOT/'docs/vehicle/gimbal_shake.md',
               ROOT/'out/u139_model_review/propulsion/voltage_model.py',
               ROOT/'out/u139_model_review/propulsion/voltage_grid.json',
               ROOT/'studies/attitude_learning/flight_domain/data.py',
               ROOT/'studies/attitude_learning/adaptive_setups/data_evidence.py']
    return dict(scope='Training-only retrospective excitation audit; no new system identification.',
                training_domain=domain, segment_excitation=evidence,
                identifiability='Commands and body motion identify aggregate response only; no measured servo angle/RPM/hand torque.',
                historical_bench=dict(servo_hysteresis_max_deg={'inner': .43, 'outer': .65},
                    servo_hysteresis_equivalent_torque_at_13N_Nm={
                        'inner': float(thrust * lever * np.sin(np.radians(.43))),
                        'outer': float(thrust * lever * np.sin(np.radians(.65)))},
                    voltage_slope_N_per_V=1.8983554222046366,
                    voltage_slope_condition='Measured only at PWM_A=PWM_B=1850 us; replacement and other commands extrapolated.',
                    validity='Historical servo travel/dynamics and pre-replacement motor maps; not current in-flight measurements.'),
                hypothetical_payload_screen=payload,
                hypothetical_payload_status='Assumed 50 mm mounting radius at current CG height, NOT a measured available fixture or authorized flight setup.',
                source_sha256={str(p.relative_to(ROOT)): sha(p) for p in sources})


def main():
    destination = ROOT/'out/attitude_learning/adaptive_setups/data_evidence.json'
    if destination.exists():
        raise FileExistsError('Preserve evidence; choose a new explicit output instead of overwriting.')
    record = build_record()
    dump(destination, record)
    print(destination)
    for segment in record['segment_excitation']:
        print(segment['run'], segment['role'], 'CV(T)=', round(segment['thrust_coefficient_of_variation'], 4),
              'cond[1,T/mean(T)]=', round(segment['constant_vs_thrust_regressor_condition'], 1),
              'ring_limit_fraction=', segment['ring_limit_fraction'])


if __name__ == '__main__':
    main()
