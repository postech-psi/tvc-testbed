"""Shared frame-exact symbolic nominal model, not the simulated truth plant.

World z up, body z along thrust; q=wxyz, rings=(inner,outer).
The plant is separately imported from the archived flight source. No physical
actuator state or true external wrench is made available to these functions.
"""
from __future__ import annotations
import hashlib
import json
from pathlib import Path

import casadi as ca
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT/'out/attitude_learning/paper_reproduction'


def rotation(q):
    w,x,y,z = (q[k] for k in range(4))
    return ca.vertcat(ca.horzcat(1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
                     ca.horzcat(2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),
                     ca.horzcat(2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))


def quat_derivative(q,w):
    a,b,c,d = (q[k] for k in range(4)); x,y,z = (w[k] for k in range(3))
    return .5*ca.vertcat(-x*b-y*c-z*d,x*a+z*c-y*d,y*a-z*b+x*d,z*a+y*b-x*c)


def thrust_axis(delta):
    a,b=delta[0],delta[1]
    return ca.vertcat(ca.sin(a),-ca.sin(b)*ca.cos(a),ca.cos(a)*ca.cos(b))


def motor_map(a,b,spec):
    a,b=2*a-1,2*b-1
    basis=ca.vertcat(1,a,b,a*a,a*b,b*b,a**3,a*a*b,a*b*b,b**3)
    return ca.dot(ca.DM(spec['thrust_coeffs']),basis),ca.dot(ca.DM(spec['torque_coeffs']),basis)


def rigid_rhs(x,u,spec,force=None,moment=None,thrust_scale=1.,torque_scale=1.):
    """13state rigid body; nominal force in world N, moment in body Nm."""
    force=ca.DM.zeros(3) if force is None else force
    moment=ca.DM.zeros(3) if moment is None else moment
    n=thrust_axis(u[:2]); fb=n*u[2]*thrust_scale
    inertia=ca.DM(spec['inertia']); w=x[10:13]
    mb=ca.cross(ca.DM(spec.get('pivot_offset',[0,0,-spec['lever_arm']])),fb)+n*u[3]*torque_scale+moment
    acceleration=(rotation(x[6:10])@fb+force)/spec['mass']+ca.DM([0,0,-spec['gravity']])
    wd=ca.solve(inertia,mb-ca.cross(w,inertia@w))
    return ca.vertcat(x[3:6],acceleration,quat_derivative(x[6:10],w),wd)


def rk4(f,x,u,h):
    k1=f(x,u);k2=f(x+h*k1/2,u);k3=f(x+h*k2/2,u);k4=f(x+h*k3,u)
    return x+h*(k1+2*k2+2*k3+k4)/6


def make_spec(ctx):
    """Only archived measured/configured hardware values; no fitted test wrench."""
    p=ctx['p'];raw=ctx['vehicle'].raw
    s=raw['thrust_torque_surface']
    return dict(mass=p.m,gravity=p.g,inertia=[[p.Ix,p.Ixy,p.Ixz],[p.Ixy,p.Iy,p.Iyz],[p.Ixz,p.Iyz,p.Iz]],
        lever_arm=p.L,pivot_offset=[p.dx,p.dy,-p.L],thrust_min=0.,thrust_max=1.25*p.m*p.g,
        gimbal_min=list(p.delta_min),gimbal_max=list(p.delta_max),
        gimbal_rate=list(p.delta_rate_max),motor_tau=float(ctx['vehicle'].motor_dynamics['tau_s']),
        motor_min=0.,motor_max=.9,torque_max=.04,thrust_coeffs=s['thrust_n'],torque_coeffs=s['torque_nm'],
        servo_delay_s=p.gimbal_deadtime_s,control_dt=.01)


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump(path,value):
    path=Path(path)
    if not path.resolve().is_relative_to(ROOT):raise ValueError(path)
    for item in [path,*path.parents]:
        if item==ROOT:break
        if item.is_symlink() or (hasattr(item,'is_junction') and item.is_junction()):raise ValueError(item)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
