"""Explicit research factory used by the measured-origin full-loop assay."""
import copy


def make_controller(attitude, method, *, warmup_s=0.):
    from studies.attitude_learning.flight_domain.effective_allocation import make_controller as previous
    from studies.attitude_learning.adaptive_setups.mpc import make_controller as old_mpc
    att=copy.deepcopy(attitude)
    gains=method.get('gains',{})
    for pid in (att.pid_pitch_angle,att.pid_yaw_angle):
        pid.kp=gains.get('angle_p',pid.kp)
    for pid in (att.pid_pitch_rate,att.pid_yaw_rate):
        pid.kp=gains.get('rate_p',pid.kp)
    kind=method['kind'];config=dict(method.get('config',{}))
    if kind in ('mpc_soft','mpc_scenario'):
        from .predictive import make_controller as predictive
        return predictive(att,kind,config=config,warmup_s=warmup_s)
    if kind in ('mpc_nominal','mpc_offset'):
        return old_mpc(att,kind,config=config,warmup_s=warmup_s)
    if kind in ('baseline','dob'):
        return previous(att,kind,config=config,warmup_s=warmup_s)
    raise ValueError('Unknown research controller: '+str(kind))


def fixed_methods():
    """No selection on new retrospective recovery outcomes."""
    return [
        dict(id='pid_current',kind='baseline',config={}),
        dict(id='pid_previous_tuned',kind='baseline',config={},gains=dict(angle_p=4.,rate_p=8.)),
        dict(id='eso_previous',kind='dob',config=dict(dob_bandwidth_hz=.5)),
        dict(id='mpc_hard_previous',kind='mpc_offset',config=dict(effort_weight=.2)),
        dict(id='mpc_soft',kind='mpc_soft',config=dict(effort_weight=.2)),
        dict(id='mpc_scenario',kind='mpc_scenario',config=dict(effort_weight=.2)),
    ]
