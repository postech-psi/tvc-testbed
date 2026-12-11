"""Compare the existing lateral controllers and predictive trackers on common paths."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pandas as pd

from . import benchmark as bench
from .controllers import Cascaded, Predictive
from .guidance import CommonReference
from studies.attitude_learning.adaptive_setups.mpc import make_controller as make_linear_mpc
from tvc_control.control.attitude_candidates import CandidateAttitudeController, CandidateSettings


METHODS = ('PI fast_plus', 'PI + FF', 'PI+ESO', 'LQR+ESO', 'LQR+ESO + FF', 'INDI',
           'Linear MPC+ESO', 'Linsen', 'Spannagl')
NATIVE = {'PI+ESO': 'pi_eso', 'LQR+ESO': 'lqr_eso', 'LQR+ESO + FF': 'lqr_eso', 'INDI': 'indi'}
HOVER_S = 30.


class PredictiveWithHover(Predictive):
    """Reveal the planned motion after the common hover interval."""

    def __init__(self, *args, hover_s):
        self.hover_s = hover_s
        super().__init__(*args)

    def step(self, state, previous, goal, dt, sample):
        if state.stamp_s < self.hover_s:
            hover = goal
            sample = lambda _: hover
        return super().step(state, previous, goal, dt, sample)


class LateralFlight(Cascaded):
    def __init__(self, name, params, gains, flight, spec, previous):
        candidate_settings = CandidateSettings(**flight['attitude_candidates'])
        inner = None
        if name in NATIVE:
            inner = CandidateAttitudeController(params, gains, NATIVE[name], candidate_settings,
                                                spec['motor_max'], True)
        super().__init__(params, gains, flight, previous, inner, feedforward=name.endswith(' + FF'))
        if name == 'Linear MPC+ESO':
            linear = make_linear_mpc(self.flight.controller.attitude, 'mpc_offset',
                                     {'effort_weight': .2, 'voltage_model': False}, warmup_s=0.)
            linear.observer.motor_limit = spec['motor_max']
            self.flight.controller.attitude = linear
        self.linear = name == 'Linear MPC+ESO'
        self.samples = []

    def step(self, state, previous, goal, dt):
        u = super().step(state, previous, goal, dt)
        inner = self.flight.controller.attitude
        attempted, solve_ms, failures = False, 0., 0
        if self.linear:
            diag = inner.diagnostics
            attempted = diag['mpc_solve_attempted']
            solve_ms = diag['mpc_solve_ms']
            failures = inner.failures
        self.samples.append((getattr(inner, 'authority', 1.), attempted, solve_ms, failures))
        return u


def run_case(method, task_id, condition_id, hover_s, trace_folder):
    cfg = bench.settings()
    task = cfg['tasks'][task_id]
    simulation = deepcopy(task)
    simulation['lead_s'] += hover_s
    if 'push' in simulation:
        simulation['push']['start_s'] += hover_s
    initialized = []

    def factory(name, params, gains, flight, spec, state, previous):
        if name in ('Linsen', 'Spannagl'):
            law = PredictiveWithHover(name, params, gains, spec, cfg['controllers'][name],
                                      state, previous, hover_s=hover_s)
        else:
            law = LateralFlight(name, params, gains, flight, spec, previous)
        initialized.append(law)
        return law

    with patch.object(bench, 'controller', factory):
        full, result = bench.simulate(method, simulation, cfg['conditions'][condition_id],
                                      CommonReference(simulation))
    law = initialized[0]
    if isinstance(law, LateralFlight):
        samples = pd.DataFrame(law.samples, columns=('authority', 'attempted', 'solve_ms', 'failures'))
        full['candidate_authority'] = np.r_[samples.authority, np.nan]
        if law.linear:
            full['solve_attempted'] = np.r_[samples.attempted, False]
            full['solve_ms'] = np.r_[samples.solve_ms, 0.]
            full['solver_failures'] = np.r_[samples.failures, samples.failures.iloc[-1]]
            full.loc[full.solve_attempted, 'deadline_ms'] = 1000.*law.flight.controller.attitude.config['solve_period_s']
    after = full[full.t_s >= hover_s-1e-9].copy()
    started = len(after) > 0
    if not started:
        # Charge the full scored interval as missing if the vehicle exits during hover.
        after = full.iloc[[-1]].copy()
    after['t_s'] = np.maximum(0., after.t_s-hover_s)
    after['solver_failures'] -= full.loc[full.t_s < hover_s, 'solver_failures'].max() if hover_s else 0
    score = bench.score(after, task, CommonReference(task).duration, result['stop'], cfg)
    for name, value in score.items():
        if isinstance(value, float) and not np.isfinite(value):
            score[name] = None
    prefix = 'hover30' if hover_s else 'cold'
    filename = f"{prefix}_{task_id}_{condition_id}_{method.replace(' ', '_')}.csv"
    with (trace_folder/filename).open('x', encoding='utf-8', newline='\n') as file:
        full.to_csv(file, index=False, lineterminator='\n')
    return dict(score, method=method, task=task_id, condition=condition_id, hover_s=hover_s,
                started=started, start_xy_m=float(after.xy_error_m.iloc[0]) if started else None,
                authority_mean=(float(after.candidate_authority.iloc[:-1].mean())
                                if started and method in NATIVE else None), trace=filename)


def report(rows, out):
    tasks = {'hover_push': '외란 후 호버', 'transfer_2m': '2 m 이동', 'approach': '이동 하강'}
    text = [
        '# 기존 자세 제어기와 MPC의 공통 경로 비교',
        '',
        '2026-11-18. 같은 6-DOF 기체와 짐벌·추력 한계, 같은 기준 경로와 종점 기준을 사용했다. '
        '호버를 먼저 한 경우 각 제어기의 적분·관측기·액추에이터 상태를 이어서 평가했다. '
        '30초가 지난 시점까지는 정지 위치만 공급하고, 과제 시간의 성능을 집계했다.',
        '',
        '| 제어기 | 시작 직후 XY RMS (m) | 30초 후 XY RMS (m) | 30초 후 높이 RMS (m) | 30초 후 최대 기울기 | 종점 통과 직후 → 30초 후 |',
        '|---|---:|---:|---:|---:|---:|',
    ]
    for method in METHODS:
        group = rows[rows.method==method]
        cold, warm = group[group.hover_s==0.], group[group.hover_s==HOVER_S]
        if cold.empty or warm.empty:
            continue
        text.append(f"| {method} | {cold.xy_rms_m.mean():.3f} | {warm.xy_rms_m.mean():.3f} | "
                    f"{warm.z_rms_m.mean():.3f} | {warm.peak_tilt_deg.max():.1f}° | "
                    f"{cold.terminal_pass.sum()}/{len(cold)} → {warm.terminal_pass.sum()}/{len(warm)} |")
    text.extend(['', '## 30초 호버 후 과제별 수평 RMS', '',
                 '| 제어기 | 외란 호버 정상 / 복합 | 2 m 이동 정상 / 복합 | 이동 하강 정상 / 복합 |',
                 '|---|---:|---:|---:|'])
    for method in METHODS:
        method_rows = rows[(rows.method==method) & (rows.hover_s==HOVER_S)]
        if method_rows.empty:
            continue
        values = []
        for task in tasks:
            group = method_rows[method_rows.task==task].set_index('condition')
            values.append(' / '.join(f'{group.xy_rms_m.get(k, np.nan):.3f}' for k in
                                      ('nominal', 'low_thrust_delay_noise')))
        text.append(f"| {method} | {' | '.join(values)} |")
    text.extend(['', '## 계산 시간', '',
                 '| 제어기 | 30초 호버 후 제어 업데이트 p99 범위 | 최적화 주기 초과 / 호출 |',
                 '|---|---:|---:|'])
    for method in METHODS:
        group = rows[(rows.method==method) & (rows.hover_s==HOVER_S)]
        if group.empty:
            continue
        timing = f'{group.updates_p99_ms.min():.2f}–{group.updates_p99_ms.max():.2f} ms'
        missed = f'{group.solver_deadline_misses.sum()}/{group.solves.sum()}' if group.solves.sum() else '—'
        text.append(f'| {method} | {timing} | {missed} |')
    text.extend([
        '',
        'PI+ESO, LQR+ESO와 INDI는 현재 비행 코드의 후보 설정을 사용했다. 선형 MPC+ESO는 기존 OSQP 연구 제어기의 '
        '0.60초 지평, 20 ms 최적화 주기, effort weight 0.2를 사용하고, 관측기의 명령 상한을 공통 기체에 맞췄다. '
        '이 네 후보의 GPS·고도는 우리 PI와 같다. + FF 행은 계획 속도와 가속도를 같은 제한 안에서 공급한다.',
        '',
        '시간은 데스크톱 병렬 계산에서 쟀고, 이 표는 계산 결과를 해당 틱에 적용한 경우다. '
        '고정 추가 지연의 민감도는 [이전 공통 경로 보고서](../gnc_comparison_20261118_flight_pi/REPORT.md)에 있다.',
        '',
        '[분기별 수치](metrics.csv) · [입력 기록](manifest.json)',
    ])
    (out/'REPORT.md').write_text('\n'.join(text)+'\n', encoding='utf-8', newline='\n')


def main():
    cfg = bench.settings()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='gnc_candidate_comparison_20261118')
    parser.add_argument('--workers', type=int, default=6)
    parser.add_argument('--method', action='append', choices=METHODS)
    parser.add_argument('--task', action='append', choices=cfg['tasks'])
    parser.add_argument('--condition', action='append', choices=cfg['conditions'])
    parser.add_argument('--cold-only', action='store_true')
    args = parser.parse_args()
    if Path(args.output).name != args.output or args.output in ('.', '..'):
        parser.error('Use a new folder name under out/')
    out = bench.ROOT/'out'/args.output
    if not out.resolve().is_relative_to(out.parent) or out.parent.is_symlink():
        parser.error('Output must be under the repository out directory')
    out.mkdir(exist_ok=False)
    traces = out/'traces'
    traces.mkdir()
    sources = bench.inputs()
    study = Path(__file__).resolve()
    for source in (study, study.parent.parent/'adaptive_setups/mpc.py',
                   study.parent.parent/'flight_domain/controllers.py',
                   study.parent.parent/'flight_domain/actuator_integration.py'):
        sources[source.relative_to(bench.ROOT).as_posix()] = bench.sha(source)
    methods = args.method or METHODS
    tasks = args.task or list(cfg['tasks'])
    conditions = args.condition or list(cfg['conditions'])
    delay = (0.,) if args.cold_only else (0., HOVER_S)
    cases = [(m, t, c, d, traces) for d in delay for m in methods for t in tasks for c in conditions]
    if not args.cold_only:
        # Start the longest cases early so worker completion does not serialize the solvers.
        estimated_cost = {'Spannagl': 6., 'Linsen': 2.5, 'Linear MPC+ESO': 1.3}
        cases.sort(key=lambda k: (12.+k[3])*estimated_cost.get(k[0], .3), reverse=True)
    bench.dump(out/'manifest.json', dict(options=vars(args), settings=cfg, expected_cases=len(cases),
                                        hover_s=HOVER_S, source_hashes=sources))
    results = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(run_case, *job) for job in cases]
        for future in as_completed(futures):
            row = future.result()
            results.append(row)
            print(f"{len(results)}/{len(cases)} {row['trace']} {row['stop']}", flush=True)
    if any(bench.sha(bench.ROOT/key) != digest for key, digest in sources.items()):
        raise RuntimeError('Input sources changed while running the comparison')
    results.sort(key=lambda r: (r['hover_s'], r['task'], r['condition'], METHODS.index(r['method'])))
    table = pd.DataFrame(results)
    table.to_csv(out/'metrics.csv', index=False, lineterminator='\n')
    report(table, out)
    print(out, flush=True)


if __name__ == '__main__':
    main()
