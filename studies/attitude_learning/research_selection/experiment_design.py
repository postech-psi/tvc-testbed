"""Convex allocation of a fixed bounded probe library, not waveform synthesis.

Small-signal rotational model around trim. This is a proposed identification
experiment, not a flight command or a hardware noise/accuracy certification.
The design variables are proportions of precomputed probes; max-min logdet is
convex. Integer scheduling is a disclosed rounding heuristic.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import sys

import cvxpy as cp
import numpy as np
import pandas as pd

from studies.attitude_learning.adaptive_setups import setups
from studies.attitude_learning.adaptive_setups.mpc import continuous_model,delay_model
from studies.attitude_learning.controllers import inertia_tensor
from studies.attitude_learning.benchmark import dump,sha

ROOT=setups.ROOT
OUT=ROOT/'out/attitude_learning/research_selection/experiment_design'
DT=.01
SCALES=np.array([.15,.015,.25])
DIFFERENCES=np.array([.005,.0005,.005])
DESIGN=np.array([[1.,.030,1.],[.85,.050,.75],[1.15,.020,1.25]])
VALIDATION=np.array([[.92,.043,1.10],[1.08,.037,.85],[.80,.060,1.30]])


def library():
    return [dict(id=f'{axis}_{frequency:g}Hz',axis=axis,frequency_hz=frequency,
                 amplitude_deg=.8,duration_s=8.)
            for axis in ('x','y') for frequency in (.35,.7,1.2,2.,3.5,5.)]


def model(theta):
    theta=np.asarray(theta,dtype=float)
    if theta.shape!=(3,) or not np.isfinite(theta).all() or min(theta)<=0:
        raise ValueError('Three finite positive aggregate parameters required')
    p=copy.deepcopy(setups.context()['p'])
    p.L*=float(theta[0])
    for axis in p.gimbal_axes.values():axis.damping*=float(theta[2])
    thrust=p.m*p.g
    A,B,E,G=continuous_model(p,inertia_tensor(p),thrust)
    Ad,Bd,Ed,queue=delay_model(A,B,E,DT,.013+float(theta[1]))
    nominal=setups.context()['p']
    _,_,_,Gn=continuous_model(nominal,inertia_tensor(nominal),thrust)
    return p,Ad,Bd,Gn


def response(theta,probe):
    """Angle/rate feedback only; hidden ring state never enters feedback."""
    p,A,B,G=model(theta);state=np.zeros(len(A));u=np.zeros(2)
    times=np.arange(round(probe['duration_s']/DT)+1)*DT
    goals=np.zeros((len(times),2));axis=0 if probe['axis']=='x' else 1
    envelope=np.sin(np.pi*times/times[-1])**2
    goals[:,axis]=math.radians(probe['amplitude_deg'])*envelope*np.sin(2*np.pi*probe['frequency_hz']*times)
    out=[];commands=[];rings=[];rates=[]
    alpha=1-math.exp(-2*np.pi*5.*DT)
    # Explicit local PD/first-order software-filter surrogate, not a claim of
    # exact deployed PID dynamics. Probe assessment must be repeated on hardware.
    for reference in goals:
        request=np.linalg.solve(G,2.25*9*(reference-state[:2])-9*state[2:4])
        u+=alpha*(request-u)
        u=np.clip(u,p.delta_min,p.delta_max)
        out.append(state[:4].copy());commands.append(u.copy())
        rings.append(state[4:6].copy());rates.append(state[6:8].copy())
        state=A@state+B@u
    return dict(time=times,output=np.array(out),reference=goals,command=np.array(commands),
                rings=np.array(rings),rates=np.array(rates))


def information(theta,probe):
    # Thin to20Hz and assume independent observation noise. Real gyro/EKF
    # errors are correlated; these are conditional relative information scores.
    derivatives=[]
    for j,h in enumerate(DIFFERENCES):
        delta=np.zeros(3);delta[j]=h
        plus=response(theta+delta,probe)['output'][::5]
        minus=response(theta-delta,probe)['output'][::5]
        derivatives.append((plus-minus)/(2*h)*SCALES[j])
    J=np.stack(derivatives,axis=-1)
    std=np.radians([.03,.03,.5,.5])
    J=(J/std[None,:,None]).reshape(-1,3)
    return J.T@J


def allocate_information(matrices,costs,axes,*,prior=.02,cap=.35):
    """Maximize the minimum scenario logdet under equal average energy."""
    matrices=np.asarray(matrices);costs=np.asarray(costs);axes=np.asarray(axes)
    if matrices.ndim!=4 or matrices.shape[-1]!=matrices.shape[-2] or not np.isfinite(matrices).all():
        raise ValueError('Finite scenario/probe information matrices required')
    if np.linalg.eigvalsh(matrices).min() < -1e-7:
        raise ValueError('Information matrix must be positive semidefinite')
    scenarios,count,n,_=matrices.shape
    reference=matrices[0].mean(axis=0)
    eig,V=np.linalg.eigh(reference)
    whitening=(V*(1/np.sqrt(np.maximum(eig,1e-12))))@V.T
    scaled=np.einsum('ab,skbc,cd->skad',whitening,matrices,whitening)
    weights=cp.Variable(count,nonneg=True);floor=cp.Variable()
    constraints=[cp.sum(weights)==1,weights<=cap,costs@weights<=costs.mean()]
    for axis in np.unique(axes):constraints.append(cp.sum(weights[np.where(axes==axis)[0]])>=.2)
    for scenario in range(scenarios):
        matrix=prior*np.eye(n)+sum(weights[k]*scaled[scenario,k] for k in range(count))
        constraints.append(floor<=cp.log_det(matrix))
    problem=cp.Problem(cp.Maximize(floor),constraints)
    if not problem.is_dcp():raise AssertionError('Experiment allocation is not convex')
    problem.solve(solver='CLARABEL',max_iter=300)
    if problem.status not in ('optimal','optimal_inaccurate'):raise RuntimeError(problem.status)
    w=np.maximum(0.,weights.value);w/=w.sum()
    residual=max(0.,float((w-cap).max()),float(costs@w-costs.mean()),
                 max(.2-w[axes==axis].sum() for axis in np.unique(axes)))
    if residual>1e-6:raise AssertionError('Design constraint residual:'+str(residual))
    return w,dict(status=problem.status,is_dcp=True,objective=float(problem.value),
        constraint_residual=residual,average_cost=float(costs@w),cost_budget=float(costs.mean()),
        whitening=whitening.tolist(),prior=prior,cap=cap)


def score(matrices,weights,whitening,prior=.02):
    scores=[]
    for F in matrices:
        M=whitening@np.einsum('k,kij->ij',weights,F)@whitening+prior*np.eye(F.shape[-1])
        values=np.linalg.eigvalsh(M)
        scores.append(dict(logdet=float(np.log(values).sum()),minimum_information=float(values.min()),
                           normalized_variance_trace=float(np.trace(np.linalg.inv(M)))))
    return scores


def rounded_schedule(weights,slots=12):
    counts=np.floor(np.asarray(weights)*slots).astype(int)
    counts[np.argsort(-(np.asarray(weights)*slots-counts))[:slots-counts.sum()]]+=1
    return counts


def main():
    if (OUT/'protocol.json').exists():raise FileExistsError('Preserve existing experiment-design evidence')
    probes=library()
    setups.context()
    sources={str(Path(__file__).relative_to(ROOT)).replace('\\','/'):sha(Path(__file__))}
    earlier=json.loads((ROOT/'out/attitude_learning/gain_sweep/receipt.json').read_text(encoding='utf-8'))
    sources.update(earlier['production_sha256']);sources.update(earlier['source_sha256'])
    for name in ('studies/attitude_learning/adaptive_setups/setups.py',
                 'studies/attitude_learning/adaptive_setups/mpc.py'):
        sources[name]=sha(ROOT/name)
    for module in tuple(sys.modules.values()):
        name=getattr(module,'__file__',None)
        if name:
            path=Path(name).resolve()
            if path.suffix=='.py' and path.is_relative_to(ROOT):
                sources[path.relative_to(ROOT).as_posix()]=sha(path)
    dump(OUT/'protocol.json',dict(date='2026-11-10',probes=probes,design_scenarios=DESIGN.tolist(),
        validation_scenarios=VALIDATION.tolist(),parameter_names=['aggregate_effectiveness','aggregate_servo_delay_s','damping_multiplier'],
        local_parameter_scales=SCALES.tolist(),finite_difference_steps=DIFFERENCES.tolist(),
        noise_assumption='20Hz independent angle0.03deg andgyro0.5deg/s; hypothetical, not fitted sensor covariance.',
        scope='Trim-linearized rotational identification planning only; no translation/height/hardware qualification.',
        controller_surrogate='Nominal angle/rate PD2.25/9 with5Hz firstorder commandfilter; nohiddenrings infeedback.',
        criterion='Max-min normalized logdet over3design models, sameaverage command-energy budget asuniform, weightcap.35, eachaxis>=.2.',
        proposed_probe_screen='For everydesign model: tilt<5deg;command<60%min travel;predictedrings<85%min travel;predictedrate<70%limit.',
        rounding='Largest-remainder12slots; report budget/cap violations, nevercallroundeddesign certifiedoptimal.',
        source_sha256=sources))
    data=[];screens=[];energy=[]
    params=setups.context()['p'];travel=np.minimum(-np.asarray(params.delta_min),np.asarray(params.delta_max))
    for index,probe in enumerate(probes):
        matrices=[];cost=[]
        for theta in DESIGN:
            trace=response(theta,probe)
            matrices.append(information(theta,probe));cost.append(float(np.mean(np.sum((trace['command']/travel)**2,axis=1))))
            metrics=dict(probe=probe['id'],theta=theta.tolist(),peak_angle_deg=float(np.degrees(np.linalg.norm(trace['output'][:,:2],axis=1)).max()),
                command_fraction=float(np.max(np.abs(trace['command'])/travel)),ring_fraction=float(np.max(np.abs(trace['rings'])/travel)),
                rate_fraction=float(np.max(np.abs(trace['rates'])/np.asarray(params.delta_rate_max))))
            metrics['eligible']=bool(metrics['peak_angle_deg']<5 and metrics['command_fraction']<.6 and metrics['ring_fraction']<.85 and metrics['rate_fraction']<.7)
            screens.append(metrics)
        data.append(matrices);energy.append(max(cost))
        print('OED probe',index+1,'/',len(probes),flush=True)
    F=np.transpose(np.array(data),(1,0,2,3));screen=pd.DataFrame(screens)
    eligible=np.array([screen[screen.probe==p['id']].eligible.all() for p in probes])
    if not eligible.all():
        dump(OUT/'screen_failure.json',dict(screen=screens,reason='Predeclared library fails model envelope; no redesign afteroutcomes.'))
        raise RuntimeError('A predeclared probe failed the model envelope')
    costs=np.array(energy);axes=np.array([p['axis'] for p in probes])
    weights,optimization=allocate_information(F,costs,axes)
    uniform=np.ones(len(probes))/len(probes);counts=rounded_schedule(weights)
    dump(OUT/'selection.json',dict(weights=weights.tolist(),uniform_weights=uniform.tolist(),rounded_counts=counts.tolist(),
        optimization=optimization,protocol_sha256=sha(OUT/'protocol.json')))
    # Only after selection is frozen calculate the separately declared model scores.
    heldout=np.array([[information(theta,p) for p in probes] for theta in VALIDATION])
    W=np.array(optimization['whitening']);results=[]
    for split,matrices in [('design',F),('validation',heldout)]:
        for name,w in [('uniform',uniform),('convex_design',weights),('rounded_12',counts/12)]:
            for scenario,row in enumerate(score(matrices,w,W)):
                results.append(dict(split=split,scenario=scenario,design=name,**row))
    screen.to_csv(OUT/'probe_screen.csv',index=False,lineterminator='\n')
    pd.DataFrame(results).to_csv(OUT/'information_scores.csv',index=False,lineterminator='\n')
    np.savez_compressed(OUT/'information_matrices.npz',design=F,validation=heldout,costs=costs)
    for name,digest in sources.items():
        if sha(ROOT/name)!=digest:raise AssertionError('Changed source:'+name)
    budget=float(costs.mean());rounded_cost=float(costs@(counts/12))
    dump(OUT/'receipt.json',dict(completed=True,source_unchanged=True,selection_sha256=sha(OUT/'selection.json'),
        matrices_sha256=sha(OUT/'information_matrices.npz'),scores_sha256=sha(OUT/'information_scores.csv'),
        rounded_energy=rounded_cost,energy_budget=budget,rounded_energy_feasible=rounded_cost<=budget+1e-8,
        rounded_cap_feasible=bool(np.max(counts/12)<=.35+1e-8),
        continuous_design_dcp=True,hardware_commands=False,measured_parameter_accuracy=False))
    plots()


def plots():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    protocol=json.loads((OUT/'protocol.json').read_text());selection=json.loads((OUT/'selection.json').read_text())
    d=pd.read_csv(OUT/'information_scores.csv');fig,axes=plt.subplots(1,2,figsize=(13,5),layout='constrained')
    names=[p['id'] for p in protocol['probes']];x=np.arange(len(names))
    axes[0].bar(x-.15,selection['weights'],.3,label='Convex proportions')
    axes[0].bar(x+.15,np.array(selection['rounded_counts'])/12,.3,label='Rounded12slots')
    axes[0].axhline(1/len(names),color='gray',ls='--',label='Uniform')
    axes[0].set_xticks(x,names,rotation=65);axes[0].set_ylabel('Experiment allocation');axes[0].legend(fontsize=8)
    q=d[d.split=='validation'].pivot(index='scenario',columns='design',values='normalized_variance_trace')
    q.plot.bar(ax=axes[1]);axes[1].set_ylabel('Local normalized variance proxy (lower is better)')
    axes[1].set_xlabel('Unseen model hypothesis');axes[1].tick_params(axis='x',rotation=0)
    fig.suptitle('Convex experiment allocation | model-conditional information, not measured identification accuracy')
    fig.savefig(OUT/'experiment_design.png',dpi=150);plt.close(fig)


if __name__=='__main__':main()
