"""Compare frame rotation, cross-axis thrust and long-delay hover hypotheses.

python tools/analysis/hover_hypotheses.py

Fits recorded-command responses, then predicts blocked tails without updating
states/parameters. A frame rotation acts on angular acceleration AFTER nominal
inertia, unlike a torque cross-map. Both thrust and stack reaction rotate.
No controller, vehicle setting, or deployed frame is changed.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import least_squares
from scipy.signal import lfilter

from hover_identification import Axis, DT, ROOT, load, safe_output


def rotation(phi_deg):
    phi = np.radians(phi_deg)
    return np.array([[np.cos(phi), np.sin(phi)],[-np.sin(phi),np.cos(phi)]])


class Hypotheses:
    def __init__(self, data):
        self.axes = [Axis(data, a) for a in 'xy']
        self.t = self.axes[0].t
        self.w = np.column_stack([a.omega for a in self.axes])
        self.angle = np.column_stack([a.angle for a in self.axes])
        self.inertia = np.array([a.I for a in self.axes])
        self.thrust_fraction = self.axes[0].T/self.axes[0].weight
        self._cache = {}

    def forcing(self, delay):
        key = round(float(delay), 6)
        if key not in self._cache:
            servo = [a.servo(delay) for a in self.axes]
            thrust = np.column_stack([-a.T*a.L/a.I*s[0] for a,s in zip(self.axes,servo)])
            reaction = np.column_stack([-a.J/a.I*s[1] for a,s in zip(self.axes,servo)])
            self._cache[key] = thrust,reaction
        return self._cache[key]

    def integrate(self, forcing, damping, initial):
        result = np.empty_like(forcing)
        for k in range(2):
            decay = np.exp(-damping[k]*DT)
            step = (1-decay)/damping[k] if damping[k]>1e-7 else DT
            result[:,k] = np.r_[initial[k],lfilter([step],[1,-decay],forcing[:-1,k],
                                                   zi=[decay*initial[k]])[0]]
        return result

    def predict_frame(self, pars, delay=.04, phi_fixed=None):
        phi = pars[4] if phi_fixed is None else phi_fixed
        damping = pars[5:7] if phi_fixed is None else pars[4:6]
        R = rotation(phi)
        thrust,reaction = self.forcing(delay)
        # Unknown constant bias is parameterized in observed axes. Physical
        # diagonal damping and inertia live in the hypothesized ring axes.
        forcing = thrust*np.array(pars[2:4])+reaction+self.thrust_fraction[:,None]*(R.T@pars[:2])
        rate_ring = self.integrate(forcing,damping,R.T@self.w[0])
        rate = rate_ring@R.T
        angle = self.angle[0]+cumulative_trapezoid(rate,self.t,axis=0,initial=0.)
        return rate,angle

    def predict_ring_angles(self, pars, phi_fixed, delay=.04):
        """Fixed historical reference plus independent effective ring directions.

        Parameters are bias_xy, gain_xy, residual_direction_xy_deg, damping_xy.
        Directions refer to measured angular acceleration AFTER nominal inertia,
        not surveyed hinge angles. Both thrust and reaction follow each column.
        Damping is diagonal in observed axes; this is a declared empirical
        model choice, not a nonorthogonal change of state coordinates.
        """
        directions = np.column_stack([rotation(phi_fixed+pars[4])[:,0],
                                      rotation(phi_fixed+pars[5])[:,1]])
        thrust,reaction = self.forcing(delay)
        forcing = ((thrust*np.asarray(pars[2:4])+reaction)@directions.T
                   +self.thrust_fraction[:,None]*pars[:2])
        rate = self.integrate(forcing,pars[6:8],self.w[0])
        angle = self.angle[0]+cumulative_trapezoid(rate,self.t,axis=0,initial=0.)
        return rate,angle

    def fit_ring_angles(self, end, phi_fixed, max_error_deg=9., delay=.04):
        train = self.t<=end+1e-8
        def residual(pars):
            rate,angle = self.predict_ring_angles(pars,phi_fixed,delay)
            return np.r_[(rate-self.w)[train].ravel(),2*(angle-self.angle)[train].ravel()]
        fit = least_squares(residual,[60.,60.,.8,.8,0.,0.,.1,.1],
                            bounds=([-350.,-350.,.15,.15,-max_error_deg,-max_error_deg,0.,0.],
                                    [350.,350.,2.5,2.5,max_error_deg,max_error_deg,12.,12.]),
                            max_nfev=250)
        rate,angle = self.predict_ring_angles(fit.x,phi_fixed,delay)
        return dict(end=end,delay=delay,phi_fixed=phi_fixed,pars=fit.x.tolist(),n_parameters=8,
                    direction_error_limit_deg=max_error_deg,
                    direction_error_xy_deg=fit.x[4:6].tolist(),
                    direction_bound_hit=(np.abs(fit.x[4:6])>max_error_deg-.001).tolist(),
                    train=self.metrics(rate,angle,train),
                    tail=self.metrics(rate,angle,~train) if (~train).any() else None,
                    weighted_mse=float(np.mean(residual(fit.x)**2)),success=bool(fit.success))

    def metrics(self, rate, angle, keep):
        return dict(rate_rmse=np.sqrt(np.mean((rate[keep]-self.w[keep])**2,axis=0)).tolist(),
                    angle_rmse=np.sqrt(np.mean((angle[keep]-self.angle[keep])**2,axis=0)).tolist())

    def fit_frame(self, end=3.70, delay=.04, phi_fixed=None):
        train = self.t<=end+1e-8
        def residual(pars):
            w,a = self.predict_frame(pars,delay,phi_fixed)
            return np.r_[(w-self.w)[train].ravel(),2*(a-self.angle)[train].ravel()]
        initial,lower,upper = [60.,60.,.8,.8],[-350.,-350.,.15,.15],[350.,350.,2.5,2.5]
        if phi_fixed is None:
            initial += [30.]; lower += [-80.]; upper += [80.]
        initial += [.1,.1]; lower += [0.,0.]; upper += [12.,12.]
        fit = least_squares(residual,initial,bounds=(lower,upper),max_nfev=150)
        w,a = self.predict_frame(fit.x,delay,phi_fixed)
        return dict(end=end,delay=delay,phi_fixed=phi_fixed,
                    phi_deg=float(fit.x[4] if phi_fixed is None else phi_fixed),
                    pars=fit.x.tolist(),n_parameters=len(initial),
                    train=self.metrics(w,a,train),tail=self.metrics(w,a,~train) if (~train).any() else None,
                    weighted_mse=float(np.mean(residual(fit.x)**2)),success=bool(fit.success))

    def fit_frame_delay(self,end=3.70):
        trials = [self.fit_frame(end,delay=float(d)) for d in np.arange(.010,.2401,.005)]
        best = min(trials,key=lambda x:x['weighted_mse'])
        lower,upper = max(.010,best['delay']-.005),min(.240,best['delay']+.005)
        trials += [self.fit_frame(end,delay=float(d)) for d in np.arange(lower,upper+.00001,.001)]
        best = dict(min(trials,key=lambda x:x['weighted_mse']))
        best['n_parameters'] += 1
        best['delay_profile'] = [{k:v for k,v in x.items() if k in ['delay','phi_deg','weighted_mse']} for x in trials]
        return best

    def independent_fit(self,kind,end):
        fits = [a.fit_cross(end,.04) if kind=='cross_thrust' else
                a.fit(end,None if kind=='long_delay' else .04) for a in self.axes]
        def combine(part):
            return {field:[f[part][field] for f in fits] for field in ['rate_rmse','angle_rmse']}
        result = dict(end=end,fits=fits,train=combine('train'),tail=combine('tail') if fits[0]['tail'] else None,
                      n_parameters=8 if kind in ('cross_thrust','long_delay') else 6)
        if kind=='long_delay':
            result['delay_xy']=[f['delay'] for f in fits]
        return result

    def predict_independent(self,kind,fit):
        rates,angles=[],[]
        for k,(a,f) in enumerate(zip(self.axes,fit['fits'])):
            if kind=='cross_thrust':
                bias,own,cross,damp = f['pars']
                own_delta,dd = a.servo(.04)
                other_delta,_ = self.axes[1-k].servo(.04)
                forcing=(bias*a.T/a.weight-a.T*a.L/a.I*(own*own_delta+cross*other_delta)-a.J/a.I*dd)
                w,ang = a.integrate(forcing,damp)
            else:
                w,ang = a.predict(f['pars'],f['delay'])
            rates.append(w);angles.append(ang)
        return np.column_stack(rates),np.column_stack(angles)


def plot(h,results,output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(2,2,figsize=(13,9),layout='constrained')
    labels={'cross_thrust':'두 축 결합','long_delay':'긴 지연',
            'frame40':'고정 방향 오차 + 40 ms','frame_free_delay':'고정 방향 오차 + 지연 적합',
            'ring_angles9':'각 링 방향 오차 ±9°'}
    for k in range(2):
        ax=axes[0,k]
        ax.plot(h.t-2.6,h.w[:,k],color='black',lw=2.4,label='실제 기록')
        for kind,label in labels.items():
            fit=next(r for r in results if r['kind']==kind and r['end']==3.20)
            if kind in ['cross_thrust','long_delay']:
                w,_=h.predict_independent(kind,fit)
            elif kind=='ring_angles9':
                w,_=h.predict_ring_angles(fit['pars'],fit['phi_fixed'],fit['delay'])
            else:
                w,_=h.predict_frame(fit['pars'],fit['delay'],fit['phi_fixed'])
            ax.plot(h.t-2.6,w[:,k],label=label)
        ax.axvspan(.6,1.1,color='#eeeeee',label='맞춤에 쓰지 않은 구간')
        ax.set(title=('외측/x' if k==0 else '내측/y')+' 방향: 앞 0.6초로 나머지 예측',
               xlabel='지면 이탈 후 시간 (초)',ylabel='기우는 속도 (도/초)')
        if k==0:ax.legend(fontsize=8)
    for k,end in enumerate([3.20,3.40]):
        ax=axes[1,k]
        selected=[r for r in results if r['end']==end and r['kind'] in labels]
        x=np.arange(len(selected))
        ax.bar(x-.17,[r['tail']['rate_rmse'][0] for r in selected],width=.34,label='외측/x')
        ax.bar(x+.17,[r['tail']['rate_rmse'][1] for r in selected],width=.34,label='내측/y')
        ax.set_xticks(x,[labels[r['kind']].replace(' + ','\n') for r in selected])
        ax.set(title=f'앞 {end-2.6:.1f}초 적합 → 뒤 {3.7-end:.1f}초 속도 예측 오차',ylabel='오차 RMS (도/초)')
        ax.legend(fontsize=8)
    for ax in axes.flat:ax.grid(axis='y',alpha=.2)
    fig.suptitle('호버만으로 장착 방향을 확정할 수 있는가? | 전체 곡선 맞춤과 이후 구간 예측을 구분',fontsize=15)
    fig.savefig(safe_output(output),dpi=150)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=ROOT/'out/frame_validation/hover_hypotheses.json')
    parser.add_argument('--sweep-angle',type=float,default=None,
                        help='Override the angle otherwise fit ONLY on standing 5–9 Hz sweeps, never hover.')
    args=parser.parse_args()
    data=load();h=Hypotheses(data);results=[]
    sweep_sources=[]
    if args.sweep_angle is None:
        from gimbal_frame_validation import SPECS, read_sweep, fit_rotation as fit_sweep_rotation
        sweeps=[read_sweep(s) for s in SPECS if s[1]=='standing']
        independent=fit_sweep_rotation(sweeps,(5,9))
        args.sweep_angle=independent['phi_deg']
        sweep_sources=[p for s in sweeps for p in s['sources']]+[Path(__file__).with_name('gimbal_frame_validation.py')]
    else:
        independent=dict(phi_deg=args.sweep_angle,source='explicit CLI override')
    # Recover a known synthetic frame without refitting the commands. This
    # checks the rotation/inertia/damping order independently of hover fit error.
    original_rate,original_angle=h.w.copy(),h.angle.copy()
    truth=np.array([50.,65.,.8,.9,34.,.2,.7])
    synthetic_rate,synthetic_angle=h.predict_frame(truth)
    h.w,h.angle=synthetic_rate,synthetic_angle
    synthetic_fit=h.fit_frame()
    h.w,h.angle=original_rate,original_angle
    recovery_error=float(np.max(np.abs(np.array(synthetic_fit['pars'])-truth)))
    if recovery_error>1e-4:
        raise AssertionError('synthetic frame recovery failed')
    ring_truth=np.array([50.,65.,.8,.9,3.,-4.,.2,.7])
    synthetic_rate,synthetic_angle=h.predict_ring_angles(ring_truth,args.sweep_angle)
    h.w,h.angle=synthetic_rate,synthetic_angle
    synthetic_ring_fit=h.fit_ring_angles(3.70,args.sweep_angle)
    h.w,h.angle=original_rate,original_angle
    ring_recovery_error=float(np.max(np.abs(np.asarray(synthetic_ring_fit['pars'])-ring_truth)))
    if ring_recovery_error>1e-4:
        raise AssertionError('synthetic independent ring-direction recovery failed')
    for end in [3.20,3.40,3.70]:
        for kind in ['direct40','cross_thrust','long_delay']:
            results.append(dict(kind=kind,**h.independent_fit(kind,end)))
        results.append(dict(kind='frame40',**h.fit_frame(end)))
        results.append(dict(kind='frame_fixed_sweep',**h.fit_frame(end,phi_fixed=args.sweep_angle)))
        results.append(dict(kind='ring_angles9',**h.fit_ring_angles(end,args.sweep_angle)))
        results.append(dict(kind='frame_free_delay',**h.fit_frame_delay(end)))
        print('completed prefix',end,flush=True)
    sourcefiles=[Path(v) for v in data.attrs['sources'].values()]+sweep_sources+[Path(__file__),Path(__file__).with_name('hover_identification.py')]
    result=dict(method='Recorded-command fit with blocked same-flight prediction; observed axes receive rotated accelerations.',
                supplied_sweep_angle_deg=args.sweep_angle,independent_sweep_fit=independent,
                synthetic_recovery_max_parameter_error=recovery_error,results=results,
                synthetic_ring_recovery_max_parameter_error=ring_recovery_error,
                historical_configuration_only=True,
                caveats=['AIC/BIC not interpreted: repeated gyro samples and angle integrals are dependent.',
                         'A common angle may describe mounting, mode polarization, or other mechanics; it is not a surveyed orientation.',
                         'Servo parameters are props-off estimates. Fixed40ms and free-delay models are assumptions, not loaded-angle measurements.',
                         'This analysis holds flight commands fixed; no candidate control is evaluated here.'],
                sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sourcefiles})
    safe_output(args.out).write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf-8',newline='\n')
    rows=[]
    for r in results:
        row={k:r[k] for k in ['kind','end','n_parameters']}
        for part in ['train','tail']:
            if r[part]:
                for quantity in ['angle_rmse','rate_rmse']:
                    for axis,value in zip('xy',r[part][quantity]):row[f'{part}_{quantity}_{axis}']=value
        rows.append(row)
    table=pd.DataFrame(rows)
    table.to_csv(safe_output(args.out.with_suffix('.csv')),index=False)
    plot(h,results,args.out.with_suffix('.png'))
    print(table.to_string(index=False))


if __name__=='__main__':main()
