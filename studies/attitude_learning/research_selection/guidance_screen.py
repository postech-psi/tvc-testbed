"""Optimistic point-mass SOCP necessary-condition screen, never flight control.

This is not SCvx or a full TVC model: it omits body/servo moments, sensing,
actuator dynamics, and PID tracking. Feasibility is not vehicle feasibility.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import platform
import time

import cvxpy as cp
import clarabel
import numpy as np
import pandas as pd
import yaml

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT/'out/attitude_learning/research_selection/guidance_screen'
ARCHIVE = ROOT/'logs/pi/20261106_113825_station_fast_plus_20261106_204601/settings'


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def save(name, value):
    path = OUT/name
    if not path.resolve().is_relative_to(OUT.resolve()): raise ValueError(path)
    for part in (path, *path.parents):
        if part == ROOT: break
        if part.is_symlink() or (hasattr(part, 'is_junction') and part.is_junction()): raise ValueError(part)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')


def necessary_time(distance, acceleration, speed):
    """Rest-to-rest double-integrator minimum, without force continuity limits."""
    if acceleration <= 0. or speed <= 0.: return math.inf
    return (2.*math.sqrt(distance/acceleration) if distance <= speed**2/acceleration
            else distance/speed+speed/acceleration)


def cases():
    rows = [dict(distance_m=d, duration_s=t, thrust_weight_ratio=cap,
                 speed_limit_mps=1., family='research_speed')
            for d in (2., 4.) for t in (4., 6., 8.) for cap in (1.05, 1.25)]
    rows += [dict(distance_m=d, duration_s=t, thrust_weight_ratio=1.25,
                  speed_limit_mps=.5, family='archived_return_speed')
             for d in (2., 4.) for t in (4., 6., 8.)]
    for row in rows:
        row['id'] = f'{row["family"]}_{row["distance_m"]:g}m_{row["duration_s"]:g}s_cap{row["thrust_weight_ratio"]:g}'
    return rows


def freeze():
    path = OUT/'protocol.json'
    if path.exists():
        protocol = json.loads(path.read_text(encoding='utf-8'))
        verify(protocol)
        return protocol
    vehicle = yaml.safe_load((ARCHIVE/'vehicle.yaml').read_text(encoding='utf-8'))
    flight = yaml.safe_load((ARCHIVE/'flight.yaml').read_text(encoding='utf-8'))
    protocol = dict(created_utc=datetime.now(timezone.utc).isoformat(), cases=cases(),
        label='Optimistic necessary-condition screen only; not SCvx, PID tracking, full TVC feasibility, or onboard runtime qualification',
        mass_kg=vehicle['mass_properties']['mass_kg'], gravity_mps2=vehicle['env']['gravity'],
        archived_command_cap_weight_ratio=flight['flight']['cap_fraction'],
        inertial_force_cone_deg=flight['navigation']['max_tilt_deg'],
        cone_qualification='Declared inertial force-direction cone inspired by archived body-lean target; body tilt plus ring angle is not the same physical constraint',
        archived_return_speed_mps=flight['navigation']['max_velocity_mps'],
        archived_test_target_speed_mps=flight['navigation']['test_speed_mps'],
        height_m=.6, control_intervals=40, replay_step_s=.005, force_smooth_tau_s=.25,
        objective='dt*sum(||(F-mg ez)/mg||^2) + tau^2/dt*sum(||diff(F)/mg||^2) + .05/(N+1)*sum(||(p-straight_reference)/distance||^2)',
        endpoint_force='First and last piecewise-constant interval equal hover force; zero endpoint velocity',
        force_assumption='Command budget modeled as instantly delivered thrust. Neither 1.05mg nor archived1.25mg is a measurement of delivered flight thrust at present voltage.',
        score='Solver status, primal residual, exact fine-step replay terminal/dynamics/constraint residuals, planning wall/canonicalization/solver time separately; no closed-loop tracking claim',
        solver=dict(name='CLARABEL', max_iter=200, tol_gap_abs=1e-8, tol_feas=1e-8, tol_gap_rel=1e-8, max_threads=1),
        source_hashes={str(p.relative_to(ROOT)).replace('\\','/'):sha(p)
            for p in [Path(__file__), ARCHIVE/'vehicle.yaml', ARCHIVE/'flight.yaml']},
        versions=dict(python=platform.python_version(), cvxpy=cp.__version__, clarabel=clarabel.__version__, numpy=np.__version__),
        pre_outcome_scope_note='All18 cases declared together before solving, including six .5m/s cases requested from archived return-speed cap. No tuning or case selection from outcomes.')
    save('protocol.json', protocol)
    return protocol


def verify(protocol):
    for name, expected in protocol['source_hashes'].items():
        if sha(ROOT/name) != expected: raise ValueError('Frozen input changed: '+name)


def replay(force, duration, mass, gravity, height, max_step):
    n = force.shape[1]; interval = duration/n
    position = np.array([0., 0., height]); velocity = np.zeros(3)
    rows = [np.r_[0., position, velocity]]
    for k in range(n):
        acceleration = force[:, k]/mass-np.array([0., 0., gravity])
        count = max(1, math.ceil(interval/max_step)); dt = interval/count
        for j in range(count):
            position += velocity*dt+.5*acceleration*dt**2
            velocity += acceleration*dt
            rows.append(np.r_[k*interval+(j+1)*dt, position, velocity])
    return np.asarray(rows)


def solve_case(case, protocol):
    start = time.perf_counter()
    n = protocol['control_intervals']; dt = case['duration_s']/n
    mass, gravity = protocol['mass_kg'], protocol['gravity_mps2']; weight = mass*gravity
    theta = math.radians(protocol['inertial_force_cone_deg']); tangent = math.tan(theta)
    cap = case['thrust_weight_ratio']*weight; speed = case['speed_limit_mps']
    acceleration_limit = min(gravity*tangent, gravity*math.sqrt(max(0., case['thrust_weight_ratio']**2-1.)))
    lower_time = necessary_time(case['distance_m'], acceleration_limit, speed)
    position, velocity, force = cp.Variable((3,n+1)), cp.Variable((3,n+1)), cp.Variable((3,n))
    hover = np.array([0.,0.,weight]); initial = np.array([0.,0.,protocol['height_m']])
    target = np.array([case['distance_m'],0.,protocol['height_m']])
    acceleration = force/mass-np.tile([0.,0.,gravity],(n,1)).T
    constraints = [position[:,0]==initial, position[:,-1]==target,
        velocity[:,0]==0., velocity[:,-1]==0.,
        position[:,1:]==position[:,:-1]+dt*velocity[:,:-1]+.5*dt**2*acceleration,
        velocity[:,1:]==velocity[:,:-1]+dt*acceleration,
        position[2,:]==protocol['height_m'], force[2,:]>=0.,
        force[:,0]==hover, force[:,-1]==hover]
    constraints += [cp.norm(force,axis=0)<=cap,
                    cp.norm(force[:2,:],axis=0)<=tangent*force[2,:],
                    cp.norm(velocity,axis=0)<=speed]
    straight = initial[:,None]+(target-initial)[:,None]*np.linspace(0.,1.,n+1)
    normalized = (force-np.tile(hover,(n,1)).T)/weight
    cost = dt*cp.sum_squares(normalized)
    cost += protocol['force_smooth_tau_s']**2/dt*cp.sum_squares(cp.diff(normalized,axis=1))
    cost += .05/(n+1)*cp.sum_squares((position-straight)/case['distance_m'])
    problem = cp.Problem(cp.Minimize(cost),constraints)
    built = time.perf_counter()
    data, _, _ = problem.get_problem_data(cp.CLARABEL)
    canonicalized = time.perf_counter()
    options = dict(protocol['solver']); options.pop('name')
    problem.solve(solver=cp.CLARABEL, verbose=False, **options)
    finished = time.perf_counter()
    result = dict(case, status=problem.status, analytic_min_duration_s=lower_time,
        analytic_time_test_pass=case['duration_s']+1e-10>=lower_time,
        max_horizontal_acceleration_mps2=acceleration_limit,
        planning_wall_ms=1000.*(finished-start), build_ms=1000.*(built-start),
        canonicalize_ms=1000.*(canonicalized-built),
        cached_solve_wall_ms=1000.*(finished-canonicalized),
        solver_reported_ms=1000.*float(problem.solver_stats.solve_time or 0.),
        solver_iterations=int(problem.solver_stats.num_iters or 0),
        decision_scalars=3*(3*n+2), canonical_scalar_variables=int(data['c'].size),
        equality_rows=int(data['dims'].zero), nonnegative_rows=int(data['dims'].nonneg),
        soc_dimensions=list(data['dims'].soc), objective=None,
        is_dcp=bool(problem.is_dcp()), feasible_solution_verified=False)
    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE): return result, None
    F, P, V = force.value, position.value, velocity.value
    primal = max(float(np.max(np.abs(c.violation()))) for c in constraints)
    fine = replay(F,case['duration_s'],mass,gravity,protocol['height_m'],protocol['replay_step_s'])
    terminal_position = float(np.linalg.norm(fine[-1,1:4]-target))
    terminal_velocity = float(np.linalg.norm(fine[-1,4:7]))
    force_excess = max(0.,float(np.linalg.norm(F,axis=0).max()-cap))
    cone_excess = max(0.,float(np.max(np.linalg.norm(F[:2],axis=0)-tangent*F[2])))
    speed_excess = max(0.,float(np.linalg.norm(fine[:,4:7],axis=1).max()-speed))
    height_error = float(np.max(np.abs(fine[:,3]-protocol['height_m'])))
    knots = fine[np.linspace(0,len(fine)-1,n+1).round().astype(int)]
    knot_error = float(np.max(np.abs(knots[:,1:4]-P.T)))
    result.update(objective=float(problem.value), primal_residual=primal,
        replay_terminal_position_error_m=terminal_position, replay_terminal_speed_mps=terminal_velocity,
        replay_knot_position_error_m=knot_error, replay_height_error_m=height_error,
        thrust_norm_excess_N=force_excess, force_cone_excess_N=cone_excess, speed_excess_mps=speed_excess,
        maximum_thrust_weight_ratio=float(np.linalg.norm(F,axis=0).max()/weight),
        maximum_force_tilt_deg=float(np.degrees(np.arctan2(np.linalg.norm(F[:2],axis=0),F[2])).max()),
        maximum_speed_mps=float(np.linalg.norm(fine[:,4:7],axis=1).max()),
        feasible_solution_verified=max(primal,terminal_position,terminal_velocity,knot_error,force_excess,cone_excess,speed_excess,height_error)<1e-6)
    trace = pd.DataFrame(fine,columns=['time_s','x_m','y_m','z_m','vx_mps','vy_mps','vz_mps'])
    ci = np.minimum((trace.time_s.to_numpy()/dt).astype(int),n-1)
    for j,name in enumerate(['fx_N','fy_N','fz_N']):trace[name]=F[j,ci]
    trace['thrust_weight_ratio']=np.linalg.norm(F[:,ci],axis=0)/weight
    return result,trace


def figures(frame, traces):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(12,4))
    for ax,speed in zip(axes,[1.,.5]):
        for distance,color in [(2.,'#2678aa'),(4.,'#d97927')]:
            part=frame[(frame.speed_limit_mps==speed)&(frame.distance_m==distance)&(frame.thrust_weight_ratio==1.25)]
            ax.scatter(part.duration_s,[distance]*len(part),c=[color if s else 'white' for s in part.feasible_solution_verified],edgecolors=color,s=100,label=f'{distance:g}m')
            ax.axvline(part.analytic_min_duration_s.iloc[0],color=color,linestyle=':',alpha=.7)
        ax.set_title(f'Speed cap {speed:g}m/s');ax.set_xlabel('Duration [s]');ax.set_ylabel('Transfer distance [m]');ax.set_xlim(2,9);ax.set_ylim(1.5,4.5);ax.legend();ax.grid(alpha=.2)
    fig.suptitle('Point-mass SOCP screen: filled=verified model solution, open=infeasible\nDotted lines=analytic optimistic minimum; no attitude/servo/PID tracking')
    fig.tight_layout();fig.savefig(OUT/'feasibility.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(10,9),sharex=True)
    for key,label in [('research_speed_4m_6s_cap1.25','4m/6s at1m/s'),('archived_return_speed_2m_6s_cap1.25','2m/6s at0.5m/s')]:
        trace=traces.get(key)
        if trace is None:continue
        axes[0].plot(trace.time_s,trace.x_m,label=label)
        axes[1].plot(trace.time_s,trace.vx_mps,label=label)
        axes[2].plot(trace.time_s,trace.thrust_weight_ratio,label=label)
    for ax,label in zip(axes,['Horizontal position [m]','Horizontal speed [m/s]','Commanded thrust / weight']):ax.set_ylabel(label);ax.grid(alpha=.2)
    axes[0].legend();axes[0].set_title('Feasible point-mass plans; instantly delivered force assumption\nFixed0.6m height, 8deg inertial force cone, no TVC coupling');axes[-1].set_xlabel('Time [s]')
    fig.tight_layout();fig.savefig(OUT/'example_plans.png',dpi=160);plt.close(fig)


def run():
    protocol=freeze();rows=[];traces={}
    for case in protocol['cases']:
        result,trace=solve_case(case,protocol);rows.append(result)
        if trace is not None:
            traces[case['id']]=trace
            trace.to_csv(OUT/(case['id']+'.csv'),index=False,lineterminator='\n')
        print(case['id'],result['status'],f'{result["planning_wall_ms"]:.1f}ms',flush=True)
    verify(protocol);save('results.json',rows)
    frame=pd.DataFrame(rows);frame.drop(columns=['soc_dimensions']).to_csv(OUT/'results.csv',index=False,lineterminator='\n')
    figures(frame,traces)
    save('source_guard.json',dict(unchanged=True,protocol_sha256=sha(OUT/'protocol.json'),cases=len(rows),all_reported=True))
    print(frame[['id','status','analytic_min_duration_s','maximum_thrust_weight_ratio','planning_wall_ms','solver_reported_ms']].to_string(index=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['prepare','run']);args=parser.parse_args()
    freeze() if args.action=='prepare' else run()
