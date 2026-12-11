"""Offline, within-event voltage-only model pairs for the two focal returns.

    python tools/analysis/r6b_r9_voltage.py

One fixed battery voltage per branch. Use the repository's post-motor-lag
BatteryState.derate once; its voltage slope acts on thrust alone. A polar
angle of zero here means crossing the outbound direction's projection.
"""
import copy
import csv
import hashlib
import json

import numpy as np

from r6b_r9_braking import configure, initial_state, simulate
from r6b_r9_prediction import dataset, physical_interval, plant_command, prepare, projection
from r6b_r9_returns import detect_returns, load_run
from tvc_control.config import load
from tvc_control.control.types import EstimatedState
from tvc_control.physics.battery import BatteryState
from verify_cleanup import local

OUT = 'out/r6b_r9_voltage_20261103'
V_HIGH, V_LOW = 11.50, 10.83
REFERENCE = 11.9
FOCAL_CRESTS = {'R6b':61.5236,'R9':93.8648}
MODES = ('constant_voltage_primed','same_delivered_force_at_origin')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_table(filename,rows):
    with local(OUT+'/'+filename).open('w',newline='',encoding='utf-8') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def voltage_chain(initial, slope, voltage, mode):
    chain,pending = copy.deepcopy(initial.actuators)
    if chain.battery is not None:
        raise ValueError('Voltage would be applied twice')
    if slope:
        # Constant model voltage: zero coulomb-count voltage slope and the
        # original, independently supplied fresh-surface reference voltage.
        chain.battery = BatteryState(v_full=voltage,v_per_mah=0.,capacity_mah=4200.,
                                     thrust_sensitivity_n_per_v=slope,v_ref=REFERENCE)
        if mode=='same_delivered_force_at_origin':
            # This auxiliary branch starts from the SAME delivered force,
            # nominal_T - k*(Vref-Vmid). The latent pre-derating motor state
            # then relaxes to its usual value through the archived motor lag.
            midpoint = .5*(V_HIGH+V_LOW)
            chain.motor.T += slope*(midpoint-voltage)
    return chain,pending


def delivered(chain):
    nominal = chain.motor.T
    return nominal if chain.battery is None else chain.battery.derate(nominal)


def branch(initial, slope, voltage, mode):
    ctrl = copy.deepcopy(initial.controller)
    configure(ctrl,'candidate')
    p = initial.params
    chain,pending = voltage_chain(initial,slope,voltage,mode)
    state = np.r_[[0.,0.,1.],np.zeros(3),initial.q,initial.omega]
    grid = np.linspace(0.,5.,1+round(5./initial.dt))
    dt = float(grid[1])
    rows=[]
    for k,t in enumerate(grid):
        q,omega = state[6:10],state[10:13]
        v = np.degrees(projection(q))
        cmd,_ = ctrl.step(EstimatedState(quat=q,omega_b=omega),dt,True,initial.pilot)
        rows.append(dict(time=float(t),signed_deg=float(v@initial.direction),tilt_deg=float(np.linalg.norm(v)),
                         wx_dps=float(np.degrees(omega[0])),wy_dps=float(np.degrees(omega[1])),
                         wz_dps=float(np.degrees(omega[2])),inner_command_deg=float(np.degrees(cmd.gimbal_inner_rad)),
                         outer_command_deg=float(np.degrees(cmd.gimbal_outer_rad)),
                         inner_model_angle_deg=float(np.degrees(chain.gimbal.delta[0])),
                         outer_model_angle_deg=float(np.degrees(chain.gimbal.delta[1])),
                         nominal_motor_thrust_N=float(chain.motor.T), delivered_thrust_N=float(delivered(chain)),
                         motor_torque_Nm=float(chain.motor.tau_p)))
        if np.linalg.norm(v)>=45. or k==len(grid)-1:
            break
        command = plant_command(p,initial.limit,(cmd.motor_a,cmd.motor_b),
                                (cmd.gimbal_inner_rad,cmd.gimbal_outer_rad))
        state = physical_interval(state,chain,pending,initial.t+t,dt,command,initial.delay,p)
    return {key:np.array([r[key] for r in rows]) for key in rows[0]}


def crossing(trace):
    t,y = trace['time'],trace['signed_deg']
    ix = np.flatnonzero((y[1:]<=0.) & (y[:-1]>0.))
    result = dict(status='tip_before_cross' if trace['tilt_deg'][-1]>=45. else 'no_cross_before_3s',
                  cross_s=None,cross_speed_dps=None,cross_total_tilt_deg=None,cross_wx_dps=None,cross_wy_dps=None,
                  opposite_max_deg=None,opposite_lower_bound_deg=None,opposite_time_s=None,
                  initial_delivered_N=float(trace['delivered_thrust_N'][0]))
    if not len(ix):
        return result
    i = int(ix[0])
    zero = float(t[i]+(t[i+1]-t[i])*y[i]/(y[i]-y[i+1]))
    if zero>3.:
        return result
    omega = np.array([np.interp(zero,t,trace[k]) for k in ('wx_dps','wy_dps')])
    end = min(float(t[-1]),zero+2.)
    # Include interpolated end to avoid selecting an out-of-window sample.
    keep = (t>=zero)&(t<=end)
    times = np.r_[zero,t[keep],end]
    values = np.r_[0.,y[keep],np.interp(end,t,y)]
    j = int(np.argmin(values))
    amp = max(0.,-float(values[j]))
    complete = t[-1]>=zero+2.-1e-9
    result.update(status='crossed_complete' if complete else 'censored_after_cross',cross_s=zero,
                  cross_speed_dps=float(np.linalg.norm(omega)),cross_wx_dps=float(omega[0]),cross_wy_dps=float(omega[1]),
                  cross_total_tilt_deg=float(np.interp(zero,t,trace['tilt_deg'])),
                  opposite_max_deg=amp if complete else None,opposite_lower_bound_deg=None if complete else amp,
                  opposite_time_s=float(times[j]-zero))
    return result


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    pairs,traces = [],[]
    meta = dict(high_V=V_HIGH,low_V=V_LOW,ref_V=REFERENCE,run_inputs={},checks={},
                method='Five seconds from a shared pre-cross origin. Frozen pilot and clock, same archived candidate, 0.9 motor cap, rigid body, physical ring/motor dynamics and prefix of all original commands. Constant voltage, no rail or torque sensitivity, no external wrench. Voltage influences only delivered thrust downstream of nominal motor lag; later closed-loop commands may change. Crest chosen retrospectively; confirm is earliest 1 degree radial return. The primary primed branch uses identical stored nominal motor/servo history, equivalent to applying a fixed voltage to that same prefix downstream of motor lag. Auxiliary common-force initialization offsets latent motor state to start both levels at the midpoint-voltage delivered force, then lets the 0.10 s motor lag restore equilibrium. Crossing metrics use first projected zero within 3 s, linearly interpolated time and 2-component gyro vector; opposite maximum includes both boundaries of the following 2.0 s; a 45 degree tip truncates. Signed tilt is a projection, not proof of exactly vertical attitude. No active battery path at slope zero.')
    for run_name,crest in FOCAL_CRESTS.items():
        run = dataset(run_name)
        observed = load_run(run_name)
        event = next(e for e in detect_returns(observed) if e['peak_s'] is not None and abs(e['peak_s']-crest)<.03)
        origins = {'crest':event['peak_idx'],'confirmed_return':event['peak_confirm_idx']}
        prepare(run,set(origins.values()))
        vehicle = load(run['settings']/'vehicle.yaml')
        params = vehicle.motor_dynamics
        slopes = [float(params['thrust_sensitivity_n_per_v']),float(params['battery']['thrust_sensitivity_n_per_v'])]
        if not np.isclose(REFERENCE,params['battery']['v_full_v']):
            raise ValueError('Archived reference voltage does not match')
        meta['run_inputs'][run_name] = dict(folder=run['name'],hashes=run['hashes'],profile=run['gains'],
                                            motor_model=params['model'],motor_tau_s=params['tau_s'],slopes_N_per_V=slopes,
                                            motor_limit=run['motor_limit'],thrust_surface_geometry_source='run-local settings/vehicle.yaml')
        for origin_name,index in origins.items():
            initial = initial_state(run,event,index)
            _,standard = simulate(initial,'candidate','physical')
            baseinfo = dict(run=run_name,origin=origin_name,after_arm_s=float(initial.t))
            for slope in (0.,*slopes):
                for mode in MODES if slope else MODES[:1]:
                    cases = {}
                    for voltage,label in [(V_HIGH,'high'),(V_LOW,'low')]:
                        trace = branch(initial,slope,voltage,mode)
                        cases[label] = (trace,crossing(trace))
                        for k,t in enumerate(trace['time']):
                            traces.append(dict(baseinfo,slope_N_per_V=slope,initialization=mode,voltage_V=voltage,
                                               **{key:float(values[k]) for key,values in trace.items()}))
                        if not slope:
                            for key in ('time','signed_deg','tilt_deg'):
                                if not np.array_equal(trace[key],standard[key]):
                                    raise ValueError(f'Unmodified plant mismatch: {run_name} {origin_name} {key}')
                    h,l = cases['high'][1], cases['low'][1]
                    force_delta = h['initial_delivered_N']-l['initial_delivered_N']
                    expected = slope*(V_HIGH-V_LOW) if mode==MODES[0] else 0.
                    if not np.isclose(force_delta,expected,atol=1e-10):
                        raise ValueError('Delivered-thrust initialization mismatch')
                    if not slope and any(not np.array_equal(cases['high'][0][key],cases['low'][0][key]) for key in trace):
                        raise ValueError('Zero-sensitivity branches must be identical')
                    difference = {}
                    for key in ('cross_s','cross_speed_dps','opposite_max_deg'):
                        difference['high_minus_low_'+key] = h[key]-l[key] if h[key] is not None and l[key] is not None else None
                    pairs.append(dict(baseinfo,slope_N_per_V=slope,initialization=mode,high_V=V_HIGH,low_V=V_LOW,
                                      **{'high_'+k:v for k,v in h.items()},**{'low_'+k:v for k,v in l.items()},**difference))
            meta['checks'][run_name+'/'+origin_name] = 'Zero slope exactly equals standard physical simulator; all output traces equal for both labels. Checked each slope initialization analytically.'
    sources = ['tools/analysis/'+x+'.py' for x in ('r6b_r9_voltage','r6b_r9_braking','r6b_r9_prediction','r6b_r9_returns')]
    sources += ['src/tvc_control/tvc_control/'+x+'.py' for x in ('control/experimental','control/attitude','control/allocation','control/effectiveness','control/flight','control/mathx','control/lowpass','physics/actuators','physics/battery','physics/rigidbody')]
    meta['source_sha256'] = {s:digest(local(s)) for s in sources}
    write_table('pairs.csv',pairs)
    write_table('traces.csv',traces)
    local(OUT+'/method.json').write_text(json.dumps(meta,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print(local(OUT+'/pairs.csv'))


if __name__=='__main__':
    main()

