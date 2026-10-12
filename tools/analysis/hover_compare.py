"""Causal, attitude-only comparison of unknown-trim controller candidates.

python tools/analysis/hover_compare.py

Recorded thrust is a common input. Before release the recorded supported-body
motion initializes each controller; afterwards only simulated lateral states
feed back. This is an empirical two-axis surrogate, not a validated flight sim.
The controller never receives the fitted plant bias or effectiveness matrix.
"""
import argparse
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd
from scipy.signal import cont2discrete
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.attitude import AttitudeController
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.mathx import euler_to_quat, tilt_angle
from hover_identification import Axis, load, fit_rotation, safe_output

RUN = ROOT / 'logs/pi/20261006_192053_hover_01c'
DT = .002
RELEASE = 2.60
STOP = 3.70


def identify(data):
    """Fit recorded-command responses; no candidate performance in objective."""
    result = []
    for kind, end in [('coupled', 3.70), ('coupled', 3.40), ('coupled', 3.20),
                      ('direct40', 3.70), ('longdelay', 3.70)]:
        fits = []
        for axis in 'xy':
            a = Axis(data, axis)
            fits.append(a.fit_cross(end, .04) if kind == 'coupled'
                        else a.fit(end, .04 if kind == 'direct40' else None))
        pars = np.array([f['pars'] for f in fits])
        matrix = np.diag(pars[:, 1])
        if kind == 'coupled':
            matrix[0, 1], matrix[1, 0] = pars[:, 2]
        result.append(dict(name=f'{kind}_{end:.2f}', bias=pars[:, 0].tolist(),
                           matrix=matrix.tolist(), damping=pars[:, -1].tolist(),
                           delay=[f['delay'] for f in fits], fits=fits))
    rotation = fit_rotation(data)
    result.append(dict(name='rotation_3.70', bias=rotation['bias'], matrix=rotation['matrix'],
                       reaction_matrix=rotation['reaction_matrix'], damping=[0.,0.],
                       delay=[.04,.04],fits=[dict(end=3.70)],identification=rotation))
    return result


def candidates(gains):
    def case(name, label, ka=None, kr=None, ki=None, lp=None, notch=0., cg=0.,
             level=False, experimental=True, response=None):
        updates = {k: v for k, v in dict(kp_angle=ka, kp_rate=kr, ki_rate=ki,
                                        command_lowpass_hz=lp).items() if v is not None}
        return dict(name=name, label=label, gains=replace(gains, **updates),
                    cg=cg, level=level, experimental=experimental, notch=notch, response=response)
    return [case('baseline', '기존 코드', cg=1., level=True, experimental=False),
            case('no_trim', '고정 보정·기울기 목표 제거', experimental=False),
            case('bounded', '보정 제거 + 적분 제한·포화 처리'),
            case('ki10', '적분만 강화', ki=10.),
            case('p36', '자세 3 / 속도 6', ka=3., kr=6.),
            case('notch36', '자세 3 / 속도 6 + 노치', ka=3., kr=6., lp=5., notch=11.3),
            case('notch48', '자세 4 / 속도 8 + 노치', ka=4., kr=8., lp=5., notch=11.3),
            case('mix36', '축간 영향 보상 + 자세 3 / 속도 6', ka=3., kr=6.,
                 response=[[.8*math.cos(math.pi/6), .4],[-.4,.8*math.cos(math.pi/6)]]),
            case('mix36notch', '축간 영향 보상 + 3 / 6 + 노치', ka=3., kr=6.,lp=5.,notch=11.3,
                 response=[[.8*math.cos(math.pi/6), .4],[-.4,.8*math.cos(math.pi/6)]]),
            case('mix36ki1', '축간 영향 보상 + 3 / 6 + 적분 1', ka=3.,kr=6.,ki=1.,lp=5.,notch=11.3,
                 response=[[.8*math.cos(math.pi/6), .4],[-.4,.8*math.cos(math.pi/6)]])]


class ServoPair:
    """Same measured second-order linear servo as identification, x/y order.

    Actual physical stops are a separate stress case: the linear fitted model
    slightly overshoots a command at the stop. No extra sensor delay is added to
    the fitted command-to-response delay. Reaction uses the actual step change
    in servo speed, avoiding noncausal centred differences in feedback runs.
    """
    def __init__(self, p, delay, frequency_scale=1., damping_scale=1., hard_limits=False):
        self.delay = np.rint(np.asarray(delay) / DT).astype(int)
        self.hard_limits = hard_limits
        self.history = []
        self.state = np.zeros((2, 2))
        self.lo, self.hi = np.degrees(p.delta_min)[::-1], np.degrees(p.delta_max)[::-1]
        self.speed = np.degrees(p.delta_rate_max)[::-1]
        self.ad, self.bd = [], []
        for f, z in zip(p.delta_natural_hz[::-1], p.delta_damping[::-1]):
            wn = 2 * np.pi * f * frequency_scale
            ad, bd, _, _, _ = cont2discrete((np.array([[0., 1.], [-wn*wn, -2*z*damping_scale*wn]]),
                                            np.array([[0.], [wn*wn]]), np.eye(2), np.zeros((2, 1))), DT)
            self.ad.append(ad)
            self.bd.append(bd[:, 0])

    def step(self, command):
        self.history.append(np.asarray(command).copy())
        u = np.array([self.history[max(0, len(self.history)-1-self.delay[k])][k]
                      for k in range(2)])
        old = self.state.copy()
        for k in range(2):
            self.state[k] = self.ad[k] @ old[k] + self.bd[k] * u[k]
        if self.hard_limits:
            lo, hi, speed = self.lo, self.hi, self.speed
            self.state[:, 0] = np.clip(self.state[:, 0], old[:, 0]-speed*DT, old[:, 0]+speed*DT)
            self.state[:, 0] = np.clip(self.state[:, 0], lo, hi)
            limited = (self.state[:, 0] <= lo) | (self.state[:, 0] >= hi)
            self.state[limited, 1] = 0.
            self.state[:, 1] = np.clip(self.state[:, 1], -speed, speed)
        return old[:, 0], (self.state[:, 1]-old[:, 1]) / DT


def perturb_directions(matrix, reaction_matrix, inertia, bias, damping,
                       frame_error_deg=0., ring_error_xy_deg=(0.,0.)):
    """Unknown residual directions, independently from the controller belief.

    This stress applies in observed angular-acceleration coordinates AFTER
    inertia. Each ring's thrust and reaction columns may rotate independently;
    a common frame error rotates those columns, the bias and damping together.
    These are conditional historical-model perturbations, not surveyed angles
    or a model of the later rebuilt layout.
    """
    def rotation(degrees):
        angle=math.radians(degrees)
        return np.array([[math.cos(angle),math.sin(angle)],
                         [-math.sin(angle),math.cos(angle)]])
    frame=rotation(frame_error_deg)
    inertia=np.asarray(inertia)
    maps=[]
    for original in [matrix,reaction_matrix]:
        acceleration=np.asarray(original)/inertia[:,None]
        changed=np.column_stack([frame@rotation(ring_error_xy_deg[k])@acceleration[:,k]
                                 for k in range(2)])
        maps.append(inertia[:,None]*changed)
    damping=np.asarray(damping)
    if damping.ndim==1:
        damping=np.diag(damping)
    return maps[0],maps[1],frame@bias,frame@damping@frame.T


def simulate(data, p, candidate, model, duration=8., stress=None, recorded_command=False):
    stress = stress or {}
    cp = replace(p, cg_trim_x=p.cg_trim_x*candidate['cg'], cg_trim_y=p.cg_trim_y*candidate['cg'])
    if candidate['experimental']:
        ctrl = ExperimentalAttitudeController(cp, candidate['gains'], integral_limit_rad_s2=2.,
                                             notch_hz=candidate['notch'], notch_q=1.2, notch_depth=.1,
                                             moment_response=candidate.get('response') or ((1.,0.),(0.,1.)))
    else:
        ctrl = AttitudeController(cp, candidate['gains'])
    # Hold observed motion only while supported, then release the same initial
    # state for every candidate. The 2.60 s release is an analysis assumption.
    # Its offline initial snapshot interpolates the two bracketing sensor rows
    # (last at 2.604265 s); subsequent measured lateral states are never used.
    begin = 1.80
    t = np.arange(begin, RELEASE+duration+DT/2, DT)
    columns = ['pitch_deg','yaw_deg','roll_deg','rate_x_dps','rate_y_dps','rate_z_dps',
               'thrust_N','stick_right','stick_forward','gimbal_outer_deg','gimbal_inner_deg']
    values = np.column_stack([np.interp(np.minimum(t, STOP), data.t, data[c]) for c in columns])
    prior = np.clip(np.searchsorted(data.t, np.minimum(t, STOP), side='right')-1, 0, len(data)-1)
    # Actuator and pilot commands are held until the next received sample.
    for k in range(6, 11):
        values[:, k] = data[columns[k]].to_numpy()[prior]
    values[t > STOP, 6] = p.m*p.g
    servo = ServoPair(p, np.asarray(model['delay']) + stress.get('extra_delay', 0.),
                      stress.get('frequency_scale', 1.), stress.get('damping_scale', 1.),
                      stress.get('hard_limits', False))
    matrix = np.asarray(model['matrix']) * stress.get('gain_scale', 1.)
    bias = np.asarray(model['bias']) + np.asarray(stress.get('bias_delta', [0., 0.]))
    inertia = np.array([p.Ix, p.Iy]) * stress.get('inertia_scale', 1.)
    damping = np.asarray(model['damping'])
    reaction_matrix = np.asarray(model.get('reaction_matrix', np.eye(2)))
    if stress.get('reaction_rotation'):
        phi = math.radians(stress['reaction_rotation'])
        reaction_matrix = np.array([[math.cos(phi),math.sin(phi)],[-math.sin(phi),math.cos(phi)]])
    matrix,reaction_matrix,bias,damping = perturb_directions(
        matrix,reaction_matrix,inertia,bias,damping,
        stress.get('frame_error_deg',0.),stress.get('ring_error_xy_deg',(0.,0.)))
    reaction_inertia = np.asarray(p.delta_reaction_inertia)[::-1]
    rng = np.random.default_rng(stress.get('seed', 0))
    angles, rates = values[0, :2].copy(), values[0, 3:5].copy()
    lean = np.zeros(2)
    previous_T, command, saturated = 0., np.zeros(2), False
    rec = []
    failed = False
    termination = None
    for n, now in enumerate(t):
        row = values[n]
        if now <= RELEASE+1e-9:
            angles, rates = row[:2].copy(), row[3:5].copy()
        T = row[6]
        if n % int(round(.01/DT)) == 0:
            hold = previous_T < .9*p.m*p.g
            if stress.get('gate_shift', 0.):
                hold = now < 2.444508 + stress['gate_shift']
            a = .01/(.15+.01)
            lean += a * ((np.radians(5.)*row[7:9] if not hold else np.zeros(2))-lean)
            tilt_offset = (0., 0.)
            if candidate['level']:
                fraction = np.clip((previous_T/(p.m*p.g)-.6)/(.85-.6), 0., 1.)
                tilt_offset = (fraction*cp.cg_trim_y/cp.L, -fraction*cp.cg_trim_x/cp.L)
            # Two lateral angles/rates are propagated. Axial rotation is omitted
            # after release (small in this run); no recorded lateral targets used.
            q = euler_to_quat(*np.radians([*angles, row[2] if now <= RELEASE else 0.]))
            noise = rng.normal(0., stress.get('rate_noise', 0.), 2)
            omega = np.radians([*(rates+noise), row[5] if now <= RELEASE else 0.])
            command = np.degrees(ctrl.update(q, omega, *lean, T, .01, roll_hold=False,
                                             hold_integrators=hold, tilt_offset=tilt_offset))[::-1]
            saturated = ctrl.last_alloc.gimbal_saturated
            previous_T = T
            if T <= 0.:
                ctrl.reset()
                command = np.zeros(2)
                lean[:] = 0.
                saturated = False
        if recorded_command:
            command = row[9:11]
        delta, dd = servo.step(command)
        if now >= RELEASE-1e-9:
            q = euler_to_quat(*np.radians([*angles, 0.]))
            tilt = math.degrees(tilt_angle(q))
            rec.append([now-RELEASE, *angles, *rates, tilt, *command, *delta, float(saturated)])
            # Small-angle moment model fitted in body x/y. No torque depending on
            # body attitude, and no recorded acceleration injected into the plant.
            actual_T = T * stress.get('thrust_scale', 1.)
            acceleration = (bias*actual_T/(p.m*p.g)/stress.get('inertia_scale', 1.)
                            - actual_T*p.L/inertia * (matrix @ delta)
                            - (reaction_matrix @ (reaction_inertia*dd))/inertia - damping@rates)
            new_rates = rates + acceleration*DT
            angles += .5*(rates+new_rates)*DT
            rates = new_rates
            if tilt > 45. or np.max(np.abs(rates)) > 500.:
                failed = tilt > 45.
                termination = 'tilt_gt_45' if failed else 'rate_gt_500'
                break
    result = pd.DataFrame(rec, columns=['t','angle_x','angle_y','rate_x','rate_y','tilt',
                                       'command_x','command_y','ring_x','ring_y','saturated'])
    first = result.t <= 1.1+1e-9
    late = result.t >= 6.
    at3 = int(np.argmin(np.abs(result.t-3.)))
    peak_index = result.tilt[first].idxmax()
    metric = dict(peak_1s=float(result.tilt[first].max()), peak_all=float(result.tilt.max()),
                  max_rate_1s=float(result.loc[first, ['rate_x','rate_y']].abs().max().max()),
                  saturation_1s=float(result.saturated[first].sum()*DT),
                  peak_time_1s=float(result.t[peak_index]),
                  tilt_at3=float(result.tilt.iloc[at3]) if result.t.iloc[-1] >= 3. else None,
                  rate_at3=float(result[['rate_x','rate_y']].iloc[at3].abs().max()) if result.t.iloc[-1] >= 3. else None,
                  final_t=float(result.t.iloc[-1]), final_tilt=float(result.tilt.iloc[-1]),
                  final_rate=float(np.abs(result[['rate_x','rate_y']].iloc[-1]).max()),
                  failed_45deg=failed,
                  termination=termination,
                  late_peak=float(result.tilt[late].max()) if late.any() else None)
    within=(result.tilt.to_numpy()<=2.) & (result[['rate_x','rate_y']].abs().max(axis=1).to_numpy()<=5.)
    last_bad=np.flatnonzero(~within)
    settled_index=int(last_bad[-1]+1) if len(last_bad) else 0
    metric['settled_2deg_5dps_s']=(float(result.t.iloc[settled_index])
        if settled_index<len(result) and result.t.iloc[-1]-result.t.iloc[settled_index]>=1.
        and termination is None else None)
    if duration <= 1.11:
        target = np.column_stack([np.interp(result.t+RELEASE, data.t, data[c])
                                  for c in ['pitch_deg','yaw_deg','rate_x_dps','rate_y_dps']])
        predicted = result[['angle_x','angle_y','rate_x','rate_y']].to_numpy()
        metric['rmse_angle_xy'] = np.sqrt(np.mean((predicted[:,:2]-target[:,:2])**2, axis=0)).tolist()
        metric['rmse_rate_xy'] = np.sqrt(np.mean((predicted[:,2:]-target[:,2:])**2, axis=0)).tolist()
        tail = result.t.to_numpy() > model['fits'][0]['end']-RELEASE+1e-8
        if tail.any():
            metric['tail_rmse_angle_xy'] = np.sqrt(np.mean((predicted[tail,:2]-target[tail,:2])**2, axis=0)).tolist()
            metric['tail_rmse_rate_xy'] = np.sqrt(np.mean((predicted[tail,2:]-target[tail,2:])**2, axis=0)).tolist()
    return result, metric


def mount_error_study(data,params,gains,models,output):
    """Archived hover surrogates under small unprovided direction errors."""
    labels=['baseline','bounded','mix36notch','mix36ki1']
    cases=[case for case in candidates(gains) if case['name'] in labels]
    models=[m for m in models if m['name'] in ['coupled_3.70','rotation_3.70','longdelay_3.70']]
    stresses=[('nominal',dict(hard_limits=True))]
    for magnitude in [5.,9.]:
        for sign in [-1,1]:
            error=sign*magnitude
            stresses.append((f'frame{error:+g}',dict(hard_limits=True,frame_error_deg=error)))
            stresses.append((f'nonorthogonal{error:+g}',dict(hard_limits=True,
                                                           ring_error_xy_deg=[error,-error])))
    for axis in range(2):
        for sign in [-1,1]:
            error=[0.,0.];error[axis]=sign*9.
            stresses.append((f'ring{axis}_{sign*9:+g}',dict(hard_limits=True,ring_error_xy_deg=error)))
    rows=[]
    for model in models:
        for case in cases:
            for label,stress in stresses:
                _,metrics=simulate(data,params,case,model,duration=8.,stress=stress)
                rows.append(dict(model=model['name'],candidate=case['name'],label=case['label'],
                                 stress=label,stress_parameters=stress,**metrics))
            print('direction stress',model['name'],case['name'],flush=True)
    sourcefiles=[RUN/'controller.csv',RUN/'settings/vehicle.yaml',RUN/'settings/gains.yaml',
                 RUN/'settings/flight.yaml',ROOT/'logs/px4/px4_082_20261006_192106.ulg',Path(__file__),
                 Path(__file__).with_name('hover_identification.py'),
                 *[ROOT/'src/tvc_control/tvc_control/control'/name for name in
                   ['experimental.py','attitude.py','allocation.py','pid.py','lowpass.py','mathx.py','params.py']],
                 ROOT/'src/tvc_control/tvc_control/config.py']
    payload=dict(
        method='Historical hover surrogate closed-loop direction-error stress; not the rebuilt vehicle.',
        historical_configuration_only=True,
        controller_belief='Existing candidates retain their supplied fixed map, never the perturbed plant map or bias.',
        perturbation='Apply per-ring and common rotations to angular-acceleration maps after inertia; rotate reaction too. Common frame also rotates bias and damping.',
        horizon_s=8.,settling_definition='First time after which tilt<=2 deg and both rates<=5 deg/s until end, at least 1 s remaining; comparison criterion, not an approved flight gate.',
        models=models,candidates=[{**{k:v for k,v in case.items() if k!='gains'},'gains':asdict(case['gains'])}
                                  for case in cases],results=rows,
        sha256={str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest() for path in sourcefiles})
    safe_output(output/'mount_error_stress.json').write_text(
        json.dumps(payload,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    table=pd.DataFrame(rows)
    table.to_csv(safe_output(output/'mount_error_stress.csv'),index=False,lineterminator='\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(1,2,figsize=(13,5.5),sharey=True,layout='constrained')
    colors=['#2764a5','#c66b2b','#488365']
    for n,model in enumerate(models):
        for k,case in enumerate(cases):
            group=table[(table.model==model['name'])&(table.candidate==case['name'])]
            ys=np.full(len(group),k+(n-1)*.18)
            for ax,metric in zip(axes,['peak_1s','peak_all']):
                ax.scatter(group[metric],ys,color=colors[n],s=24,alpha=.65,
                           label=model['name'] if k==0 else None)
    axes[0].set_yticks(range(len(cases)),[c['label'] for c in cases])
    axes[0].set(title='처음 1.1초 최대 기울기',xlabel='기울기 (도)')
    axes[1].set(title='8초 동안 최대 기울기',xlabel='기울기 (도)')
    axes[1].legend(fontsize=8)
    for ax in axes:ax.grid(axis='x',alpha=.2)
    fig.suptitle('예전 호버에 맞춘 모델의 작은 방향 오차 시험\n각 점: 프레임 또는 링 방향을 ±5°/±9° 바꾼 예측 · 새 배치의 비행 검증 아님',fontsize=14)
    fig.savefig(safe_output(output/'mount_error_stress.png'),dpi=150)
    plt.close(fig)
    print(table.groupby(['model','candidate'])[['peak_1s','peak_all','failed_45deg']].agg(['min','max']).to_string())


def plot(data, traces, verification, results, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig, axes = plt.subplots(2,2,figsize=(14,9),layout='constrained')
    ax = axes[0,0]
    keep = (data.t >= RELEASE) & (data.t <= STOP)
    ax.plot(data.t[keep]-RELEASE, data.tilt_deg[keep], color='black', lw=2.5, label='실제 기록')
    model_labels = {'coupled_3.70':'두 축 결합: 전체 적합', 'coupled_3.40':'두 축 결합: 앞 0.8초 적합',
                    'coupled_3.20':'두 축 결합: 앞 0.6초 적합','direct40_3.70':'축 독립 가정',
                    'longdelay_3.70':'긴 지연 가정','rotation_3.70':'추력·반작용 모두 결합'}
    for name, trace in verification.items():
        ax.plot(trace.t, trace.tilt, label=model_labels[name], lw=1.4)
    ax.set(title='기존 제어기의 기울기 재현', ylabel='전체 기울기 (도)', xlabel='이륙 후 시간 (초)')
    ax.legend(fontsize=8)
    ax = axes[0,1]
    chosen = ['기존 코드','보정 제거 + 적분 제한·포화 처리','자세 3 / 속도 6 + 노치',
              '축간 영향 보상 + 3 / 6 + 노치','축간 영향 보상 + 자세 3 / 속도 6']
    for name, trace in traces.items():
        if name not in chosen:
            continue
        view = trace.t <= 1.1
        ax.plot(trace.t[view], trace.tilt[view], label=name)
    ax.axhline(10,color='#999999',ls=':',label='비교 목표 10°')
    ax.set(title='이륙 직후 개선안 비교 — 전체 기록에 맞춘 결합 모델', ylabel='전체 기울기 (도)', xlabel='이륙 후 시간 (초)')
    ax.legend(fontsize=8)
    ax = axes[1,0]
    for name, trace in traces.items():
        if name not in chosen:
            continue
        ax.plot(trace.t, trace.tilt, label=name)
    ax.set(title='8초 연장 — 기록 이후는 예측 가정', ylabel='전체 기울기 (도)', xlabel='이륙 후 시간 (초)', ylim=(0,46))
    ax.axvline(1.1,color='gray',ls=':')
    ax = axes[1,1]
    for name, rows in results.groupby('label', sort=False):
        ax.scatter(rows.peak_1s, [name]*len(rows), s=28, alpha=.7)
    ax.axvline(10,color='gray',ls=':')
    ax.set(title='모델을 바꾸면 예상값도 달라짐 — 6개 모델', xlabel='첫 1.1초 최대 기울기 (도)')
    for ax in axes.flat:
        ax.grid(alpha=.18)
    fig.suptitle('무게중심 값을 모르는 제어기 비교 | 비행용 게인 확정 자료가 아님',fontsize=16)
    fig.savefig(path,dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT/'out/hover_compare')
    parser.add_argument('--no-stress', action='store_true')
    parser.add_argument('--mount-stress', action='store_true',
                        help='Only historical-model residual frame/ring-direction study, using archived settings.')
    args = parser.parse_args()
    args.out = safe_output(args.out/'summary.json').parent
    data = load()
    params = load_vehicle_params(str(RUN/'settings/vehicle.yaml'))
    gains = load_gains(path=str(RUN/'settings/gains.yaml'))
    cases = candidates(gains)
    if args.mount_stress:
        mount_error_study(data,params,gains,identify(data),args.out)
        return
    for filename in ['summary.json','comparison.csv','stress.csv','bias_grid.csv','comparison.png',
                     *[case['name']+'.csv' for case in cases]]:
        safe_output(args.out/filename)
    models = identify(data)
    verification, validation = {}, []
    for model in models:
        for recorded in [True, False]:
            trace, metrics = simulate(data,params,cases[0],model,1.1,recorded_command=recorded)
            validation.append(dict(model=model['name'],recorded_commands=recorded,**metrics))
            if not recorded:
                verification[model['name']] = trace
        print('model',model['name'],validation[-1],flush=True)
    rows, traces = [], {}
    for model in models:
        for case in cases:
            trace, metrics = simulate(data,params,case,model)
            rows.append(dict(model=model['name'],candidate=case['name'],label=case['label'],**metrics))
            if model['name'] == 'coupled_3.70':
                traces[case['label']] = trace
                trace.to_csv(args.out/(case['name']+'.csv'),index=False)
            print(model['name'],case['name'],round(metrics['peak_1s'],2),
                  round(metrics['peak_all'],2),metrics['failed_45deg'],flush=True)
    stress_rows = []
    stresses = [('limits',dict(hard_limits=True)),
                ('slow',dict(hard_limits=True,extra_delay=.04,frequency_scale=.8)),
                ('less_damped',dict(hard_limits=True,damping_scale=.5)),
                ('low_thrust',dict(hard_limits=True,thrust_scale=.8)),
                ('bias_opposite',dict(hard_limits=True,bias_delta=(-2*np.array(models[0]['bias'])).tolist())),
                ('bias_plus40',dict(hard_limits=True,bias_delta=[40.,40.])),
                ('bias_plus80',dict(hard_limits=True,bias_delta=[80.,80.])),
                ('gate_early',dict(hard_limits=True,gate_shift=-.3)),
                ('gate_late',dict(hard_limits=True,gate_shift=.3))]
    stresses += [('reaction30',dict(hard_limits=True,reaction_rotation=30.)),
                 ('combo_low',dict(hard_limits=True,extra_delay=.02,frequency_scale=.8,
                                  damping_scale=.5,thrust_scale=.8,rate_noise=1.,seed=31)),
                 ('combo_high',dict(hard_limits=True,extra_delay=.04,frequency_scale=1.2,
                                   damping_scale=.5,thrust_scale=1.2,rate_noise=1.,seed=32))]
    stresses += [(f'noise{i}',dict(hard_limits=True,rate_noise=1.,seed=i)) for i in range(3)]
    if not args.no_stress:
        for case in cases:
            for label, stress in stresses:
                _, metrics = simulate(data,params,case,models[0],stress=stress)
                stress_rows.append(dict(candidate=case['name'],stress=label,**metrics))
            print('stress completed',case['name'],flush=True)
    bias_rows = []
    if not args.no_stress:
        for case in cases:
            if case['name'] not in ['baseline','bounded','mix36','mix36notch']:
                continue
            for magnitude in [60., 100.]:
                for direction in range(0,360,45):
                    angle = math.radians(direction)
                    vector = magnitude*np.array([math.cos(angle),math.sin(angle)])
                    stress = dict(hard_limits=True,bias_delta=(vector-np.array(models[0]['bias'])).tolist())
                    _, metrics = simulate(data,params,case,models[0],stress=stress)
                    equilibrium = np.linalg.solve(np.array(models[0]['matrix']),
                                                  np.array([params.Ix,params.Iy])*vector/(params.m*params.g*params.L))
                    bias_rows.append(dict(candidate=case['name'],magnitude=magnitude,direction=direction,
                                          equilibrium_outer=equilibrium[0],equilibrium_inner=equilibrium[1],**metrics))
            print('bias directions completed',case['name'],flush=True)
    table = pd.DataFrame(rows)
    table.to_csv(args.out/'comparison.csv',index=False)
    pd.DataFrame(stress_rows).to_csv(args.out/'stress.csv',index=False)
    pd.DataFrame(bias_rows).to_csv(args.out/'bias_grid.csv',index=False)
    manifest = {}
    for file in [RUN/'controller.csv', RUN/'settings/vehicle.yaml', RUN/'settings/gains.yaml',
                 RUN/'settings/flight.yaml', ROOT/'logs/px4/px4_082_20261006_192106.ulg',
                 Path(__file__), Path(__file__).with_name('hover_identification.py'),
                 *[ROOT/'src/tvc_control/tvc_control/control'/name for name in
                   ['experimental.py','attitude.py','allocation.py','pid.py','lowpass.py','mathx.py','params.py']],
                 ROOT/'src/tvc_control/tvc_control/config.py']:
        manifest[str(file.relative_to(ROOT))] = hashlib.sha256(file.read_bytes()).hexdigest()
    payload = dict(assumptions=dict(release_s=RELEASE,dt_s=DT,control_dt_s=.01,
                   horizon_s=8.,integral_limit_rad_s2=2.,notch_hz=11.3,notch_q=1.2,notch_depth=.1,
                   warning='Empirical two-axis fit, same-flight check only; no flight-approved gains.'),
                   candidates=[{**{k:v for k,v in case.items() if k!='gains'},'gains':asdict(case['gains'])}
                               for case in cases],
                   models=models,validation=validation,comparison=rows,stress=stress_rows,
                   bias_grid=bias_rows,sha256=manifest)
    (args.out/'summary.json').write_text(json.dumps(payload,ensure_ascii=False,indent=2)+'\n',encoding='utf-8',newline='\n')
    plot(data,traces,verification,table,args.out/'comparison.png')
    print(table[['model','candidate','peak_1s','peak_all','failed_45deg']].to_string(index=False))


if __name__ == '__main__':
    main()
