"""Pi-only retrospective gain, recovery and coupling analysis for October 11.

No controller changes or vehicle access. Windows and exclusions are explicit;
recovery intervals are observed threshold returns, not identified step responses.
"""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.ndimage import gaussian_filter1d

from flight_report import read
from lean_response import load_vehicle_params, signals
from session_20261011 import WINDOWS
from verify_cleanup import local

ROOT = Path(__file__).resolve().parents[2]
RUNS = {
    'R2': '165916_lean_r2_baseline', 'R3': '170732_lean_r3b_candidate',
    'R4': '171657_hover_r4_stick', 'R5': '173706_hover_r5_candidate',
    'R5b': '174447_hover_r5b_candidate', 'R6': '183717_hover_r6_candidate',
    'R6b': '183920_hover_r6b_candidate', 'R7': '185850_hover_r7_fast',
    'R8b': '191005_hover_r8b_fast', 'R9': '191332_hover_r9_candidate',
    'R10': '191827_hover_r10_retuned', 'R10b': '192253_hover_r10b_retuned',
    'R11': '192537_hover_r11_retuned',
}
# Deliberate excitation windows, ending before the reported late hand disturbances.
FIT_WINDOWS = [('R2', 5., 29.5), ('R5b', 20., 35.), ('R6b', 10., 42.)]


def intervals(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    return list(zip(edges[::2], edges[1::2]))


def continuous(mask, t, duration):
    out = np.zeros(len(t), dtype=bool)
    for a, b in intervals(mask):
        if t[b-1]-t[a] >= duration:
            out[a:b] = True
    return out


def recovery(t, error, rate, fraction, eligible, angle_band=3., rate_band=10., dwell=1.):
    """Excursions >5 deg, censored on gate exit or >0.05 W command change.

    Return time is to the beginning of the first fully observed dwell, and
    confirmation time includes the dwell. Segment-start excursions have unknown
    onset and are left-censored. Persistent oscillations count as one episode.
    """
    events = []
    for a, b in intervals(eligible):
        i = a
        while i < b:
            above = np.flatnonzero(error[i:b] > 5.)
            if not len(above):
                break
            onset = i + int(above[0])
            changed = np.flatnonzero(np.abs(fraction[onset:b]-fraction[onset]) > .05)
            end = onset + int(changed[0]) if len(changed) else b
            returned = confirmed = None
            inside = (error[onset:end] <= angle_band) & (rate[onset:end] <= rate_band)
            for s, e in intervals(inside):
                s, e = s+onset, e+onset
                if t[e-1]-t[s] >= dwell:
                    returned = s
                    confirmed = int(np.searchsorted(t, t[s]+dwell))
                    break
            observation_end = confirmed+1 if confirmed is not None else end
            events.append(dict(onset_s=float(t[onset]), onset_left_censored=bool(onset == a),
                               peak_error_deg=float(error[onset:observation_end].max()),
                               observed_until_s=float(t[observation_end-1]),
                               return_s=None if returned is None else float(t[returned]),
                               recovery_s=None if returned is None or onset == a else float(t[returned]-t[onset]),
                               confirmed_s=None if confirmed is None else float(t[confirmed]),
                               outcome='recovered' if returned is not None else
                               'command_changed' if end < b else 'gate_or_record_ended'))
            i = observation_end
            if confirmed is None and end < b:
                # A changing throttle terminates this trial; do not relabel
                # successive samples of the same excursion as new disturbances.
                break
    return events


def metrics(d, mask):
    if not np.any(mask):
        return None
    ix = np.flatnonzero(mask)
    err = np.hypot(d['err_x_deg'], d['err_y_deg'])
    rate = np.hypot(d['rate_x_dps'], d['rate_y_dps'])
    rms = lambda x: float(np.sqrt(np.mean(x[mask]**2)))
    return dict(samples=len(ix), observed_s=sum(float(d['time'][b-1]-d['time'][a]) for a,b in intervals(mask)),
                error_rms_deg=rms(err), error_max_deg=float(err[mask].max()),
                tilt_rms_deg=rms(d['tilt_deg']), tilt_max_deg=float(d['tilt_deg'][mask].max()),
                lateral_rate_rms_dps=rms(rate),
                sat_fraction=float(d['sat_gimbal'][mask].mean()),
                thrust_weight_min=float(d['fraction'][mask].min()), thrust_weight_max=float(d['fraction'][mask].max()),
                voltage_min=float(d['battery_V'][mask].min()), voltage_max=float(d['battery_V'][mask].max()),
                max_abs_right_stick=float(np.abs(d['stick_right'][mask]).max()),
                max_abs_forward_stick=float(np.abs(d['stick_forward'][mask]).max()),
                inner_mean_deg=float(d['gimbal_inner_deg'][mask].mean()),
                outer_mean_deg=float(d['gimbal_outer_deg'][mask].mean()))


def fit_coupling(d, folder, start, end):
    """Compare diagonal/full command models with 3 blocked validation folds.

    Linear model: angular acceleration = G*nominal_delayed - K*own_tilt
    - D*own_rate + bias. Single common delay is a model simplification, scanned
    from 0 to 300 ms. Actual ring positions and external forces are unobserved.
    """
    a, b = np.searchsorted(d['time'], [start, end])
    p = load_vehicle_params(str(folder/'settings/vehicle.yaml'))
    t, tilt, rate, nominal = signals(d, a, b, p)
    dt = np.median(np.diff(t))
    filt = lambda x: gaussian_filter1d(x, .05/dt, axis=0, mode='nearest')
    tilt, rate, nominal = map(filt, (tilt, rate, nominal))
    acc = np.gradient(rate, t, axis=0)
    stride = max(1, round(.05/dt))
    ix = np.flatnonzero((t >= .5) & (t <= t[-1]-.5))[::stride]
    y = acc[ix]
    tt = t[ix]
    delays = np.arange(0., .3001, .01)

    def design(delay, axis, full):
        command = np.column_stack([np.interp(tt-delay, t, nominal[:, k]) for k in range(2)])
        return np.column_stack((command if full else command[:, axis:axis+1],
                                -tilt[ix,axis], -rate[ix,axis], np.ones(len(ix))))

    def solve(train, test, full):
        best = None
        scale = np.maximum(y[train].var(axis=0), 1e-12)
        for delay in delays:
            xs = [design(delay, axis, full) for axis in range(2)]
            cs = [np.linalg.lstsq(x[train], y[train,axis], rcond=None)[0] for axis,x in enumerate(xs)]
            pred = np.column_stack([x@c for x,c in zip(xs,cs)])
            loss = float(np.mean(np.mean((pred[train]-y[train])**2, axis=0)/scale))
            if best is None or loss < best[0]:
                best = loss, delay, cs, pred
        _, delay, cs, pred = best
        g = np.array([c[:2] for c in cs]) if full else np.diag([c[0] for c in cs])
        sse = np.sum((pred[test]-y[test])**2,axis=0)
        denom = np.sum((y[test]-y[test].mean(axis=0))**2,axis=0)
        return dict(delay_s=float(delay), G=g.tolist(),
                    sse=sse.tolist(), r2=(1-sse/np.maximum(denom,1e-12)).tolist())

    all_mask = np.ones(len(ix), bool)
    fitted = {name:solve(all_mask,all_mask,full) for name,full in [('diagonal',False),('full',True)]}
    folds = []
    for ids in np.array_split(np.arange(len(ix)),3):
        test = np.zeros(len(ix),bool)
        test[ids] = True
        # Guard exceeds 0.2 s Gaussian support + maximum 0.3 s command delay.
        train = (tt < tt[ids[0]]-.55) | (tt > tt[ids[-1]]+.55)
        folds.append({name:solve(train,test,full) for name,full in [('diagonal',False),('full',True)]})
    diagonal_sse = np.sum([f['diagonal']['sse'] for f in folds],axis=0)
    full_sse = np.sum([f['full']['sse'] for f in folds],axis=0)
    return dict(start_after_arm_s=start,end_after_arm_s=end, samples=len(ix),
                command_rms_dps2=np.degrees(np.sqrt(np.mean(nominal[ix]**2,axis=0))).tolist(),
                command_correlation=float(np.corrcoef(nominal[ix].T)[0,1]),
                gimbal_saturated_fraction=float(d['sat_gimbal'][a:b].mean()),
                fitted=fitted,blocked_validation=folds,
                heldout_error_reduction_fraction=(1-full_sse/diagonal_sse).tolist())


def main():
    datasets, provenance = {}, {}
    for label, suffix in RUNS.items():
        folder = local('logs/pi/20261010_'+suffix)
        d = read(folder/'controller.csv')
        if np.any(np.diff(d['t_s']) <= 0) or np.any(np.diff(d['stamp_s']) <= 0):
            raise ValueError(f'nonmonotonic clock: {label}')
        d['time'] = d['t_s']-d['t_s'][d['armed'] == 1][0]
        vehicle = yaml.safe_load((folder/'settings/vehicle.yaml').read_text())
        d['fraction'] = d['thrust_N']/(vehicle['mass_properties']['mass_kg']*9.81)
        datasets[label] = d
        provenance[label] = {}
        for name in ['controller.csv','run.txt','settings/flight.yaml','settings/gains.yaml','settings/vehicle.yaml','settings/px4.yaml']:
            path = folder/name
            provenance[label][name] = hashlib.sha256(path.read_bytes()).hexdigest()
    result = dict(date_kst='2026-10-15', input_sha256=provenance, selected_windows=[],
                  near_weight_neutral={}, recovery={}, coupling={})
    for label,suffix,start,end in WINDOWS:
        run = next(k for k,v in RUNS.items() if v == suffix)
        d = datasets[run]
        mask = (d['armed'] == 1) & (d['time'] >= start) & (d['time'] < end)
        result['selected_windows'].append(dict(label=label, start_s=start, end_s=end, **metrics(d,mask)))
    for run,d in datasets.items():
        t = d['time']
        eligible = ((d['armed'] == 1) & (d['phase'] == 3) &
                    (d['fraction'] >= .9) & (d['fraction'] <= 1.15) &
                    (np.abs(d['stick_right']) <= .1) & (np.abs(d['stick_forward']) <= .1))
        # Split at missing-state gaps; never bridge missing observations for a dwell.
        gaps = np.r_[False,np.diff(t) > .1]
        eligible[gaps] = False
        eligible = continuous(eligible,t,1.)
        result['near_weight_neutral'][run] = dict(metrics=metrics(d,eligible),
            intervals_s=[[float(t[a]),float(t[b-1])] for a,b in intervals(eligible)],
            nominal_voltage_comparison=run != 'R11')
        if run == 'R9':
            # Context window before the late, repeated disturbances in the ledger.
            # This is explicitly post hoc and is not a second independent trial.
            result['near_weight_neutral'][run]['pre_disturbance_before_32s'] = metrics(d,eligible & (t < 32.))
        error = np.hypot(d['err_x_deg'],d['err_y_deg'])
        rate = np.hypot(d['rate_x_dps'],d['rate_y_dps'])
        result['recovery'][run] = {
            '3deg_10dps_1s':recovery(t,error,rate,d['fraction'],eligible),
            '2deg_5dps_1s':recovery(t,error,rate,d['fraction'],eligible,2.,5.)}
    for run,start,end in FIT_WINDOWS:
        result['coupling'][run] = fit_coupling(datasets[run],local('logs/pi/20261010_'+RUNS[run]),start,end)
    dest = local('docs/vehicle/data_catalog/flight_evidence.json')
    dest.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    fig,axs = plt.subplots(4,3,figsize=(14,11))
    for row,(label,suffix,start,end) in enumerate(WINDOWS):
        run = next(k for k,v in RUNS.items() if v == suffix)
        d = datasets[run]
        t = d['time']
        mask = (d['armed'] == 1) & (t >= start-2) & (t < end+2)
        axs[row,0].plot(t[mask],d['tilt_deg'][mask],label='Absolute tilt')
        error = np.where((d['phase']==3)&(d['thrust_N']>0),
                         np.hypot(d['err_x_deg'],d['err_y_deg']),np.nan)
        axs[row,0].plot(t[mask],error[mask],label='Target error (loop on)')
        axs[row,0].set(ylabel='Degrees',title=label)
        axs[row,1].plot(t[mask],np.hypot(d['rate_x_dps'],d['rate_y_dps'])[mask],label='Lateral rate')
        axs[row,1].axhline(10,color='grey',ls=':',label='10 deg/s')
        axs[row,1].set(ylabel='deg/s')
        axs[row,2].plot(t[mask],d['fraction'][mask],label='Requested thrust / weight')
        axs[row,2].plot(t[mask],d['stick_forward'][mask],label='Forward stick')
        axs[row,2].plot(t[mask],d['stick_right'][mask],label='Right stick')
        for ax in axs[row]:
            ax.axvspan(start,end,color='#249083',alpha=.15)
            ax.grid(alpha=.2)
            ax.set_xlabel('Seconds after first armed CSV sample')
            ax.legend(fontsize=7,loc='upper left')
    fig.suptitle('Successful short intervals and their exits — Pi controller records\nShading is ledger-selected; no inference of line tension or exact video synchronization')
    fig.tight_layout(rect=(0,0,1,.95))
    fig.savefig(local('docs/figures/flight_evidence_20261011.png'),dpi=160)
    plt.close(fig)
    fig,axs = plt.subplots(2,1,figsize=(12,7))
    for ax,run in zip(axs,['R6b','R9']):
        d = datasets[run]
        t = d['time']
        mask = (d['armed']==1) & (d['phase']==3) & (d['thrust_N']>0) & (t>=40 if run=='R6b' else t>=30)
        error = np.hypot(d['err_x_deg'],d['err_y_deg'])
        ax.plot(t[mask],error[mask],color='#226f9a',label='Target tilt error')
        ax.axhline(3,color='#249083',ls=':',label='3 deg band (also requires rate <=10 deg/s)')
        for event in result['recovery'][run]['3deg_10dps_1s']:
            ax.axvline(event['onset_s'],color='grey',lw=.6)
            if event['confirmed_s'] is not None:
                ax.axvspan(event['return_s'],event['confirmed_s'],color='#249083',alpha=.25)
        ax.set(title=run+' — candidate, supported and externally disturbed',ylabel='Degrees',xlabel='Seconds after first armed CSV sample')
        ax.grid(alpha=.2)
        ax.legend(fontsize=8)
    fig.suptitle('Observed return to a 1 s quiet band; repeated pushes are not isolated step inputs')
    fig.tight_layout(rect=(0,0,1,.95))
    fig.savefig(local('docs/figures/recovery_20261011.png'),dpi=160)
    plt.close(fig)
    print(json.dumps(result['selected_windows'],indent=2))
    for run,item in result['near_weight_neutral'].items():
        print(run, json.dumps(item['metrics']))
        print('recovery', json.dumps(result['recovery'][run]))
    for run,item in result['coupling'].items():
        print('coupling',run,json.dumps(item))


if __name__ == '__main__':
    main()
