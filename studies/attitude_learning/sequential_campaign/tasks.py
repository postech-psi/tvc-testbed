"""Serializable whole-flight reference tasks and bounded ILC acceleration bases.

All targets are world-z-up. The fixed reference, rather than a learned shifted
reference, remains the performance goal. A learned signal is feedforward only.
"""
from __future__ import annotations

import math
import numpy as np

_CACHE = {}
_BASIS_NORM = None


def minimum_jerk(s):
    """Position blend and its first two derivatives on normalized time."""
    s = np.asarray(s, dtype=float)
    return (10*s**3-15*s**4+6*s**5,
            30*s**2-60*s**3+30*s**4,
            60*s-180*s**2+120*s**3)


def outback(distance=2., leg_s=8., height=1.2, dwell_s=2.):
    if min(distance, leg_s, height) <= 0 or dwell_s < 0:
        raise ValueError('Positive distance/time/height and nonnegative dwell required')
    return dict(kind='outback', distance=float(distance), leg_s=float(leg_s),
                height=float(height), dwell_s=float(dwell_s),
                duration=float(2*dwell_s+2*leg_s))


def smooth_transfer(initial, target, move_s=8., dwell_s=2.):
    initial, target = np.asarray(initial, float), np.asarray(target, float)
    if initial.shape != (3,) or target.shape != (3,) or move_s <= 0 or dwell_s < 0:
        raise ValueError('Invalid smooth-transfer task')
    return dict(kind='smooth_transfer', initial=initial.tolist(), target=target.tolist(),
                move_s=float(move_s), dwell_s=float(dwell_s),
                duration=float(move_s+2*dwell_s))


def _poly_segment(p0, p1, v0, v1, a0, a1, h):
    """Quintic Hermite coefficients, normalized time, each axis one row."""
    c = np.zeros((3, 6))
    c[:, 0], c[:, 1], c[:, 2] = p0, h*v0, .5*h*h*a0
    rhs = np.array([p1-c[:, :3].sum(axis=1),
                    h*v1-c[:, 1]-2*c[:, 2], h*h*a1-2*c[:, 2]])
    c[:, 3:] = np.linalg.solve(np.array([[1.,1.,1.],[3.,4.,5.],[6.,12.,20.]]), rhs).T
    return c


def _compile(path):
    key = id(path)
    if key in _CACHE and _CACHE[key][0] is path:
        return _CACHE[key][1]
    times = np.asarray(path['time_s'], float)
    pos, vel, acc = (np.asarray(path[name], float) for name in ('position', 'velocity', 'acceleration'))
    if times.ndim != 1 or len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError('Guidance times must be strictly increasing')
    if any(v.shape != (len(times), 3) or not np.isfinite(v).all() for v in (pos,vel,acc)):
        raise ValueError('Guidance p/v/a must have shape (nodes,3) and be finite')
    coeffs = np.array([_poly_segment(pos[k],pos[k+1],vel[k],vel[k+1],acc[k],acc[k+1],times[k+1]-times[k])
                       for k in range(len(times)-1)])
    result = (times, pos, vel, acc, coeffs)
    _CACHE[key] = (path,result)
    return result


def reference(path, t):
    """Return desired p/v/a without reading a physical state or future data."""
    if path is None:
        raise ValueError('A reference path is required')
    kind = path['kind']; t = float(t)
    p = np.zeros(3);v=np.zeros(3);a=np.zeros(3)
    if kind == 'outback':
        distance,leg,dwell = path['distance'],path['leg_s'],path['dwell_s']
        p[2] = path['height']; time = t-dwell
        if 0 < time < 2*leg:
            returning = time >= leg
            s = (time-leg if returning else time)/leg
            b,bp,bpp = minimum_jerk(s)
            sign = -1. if returning else 1.
            p[0] = distance*(1.-b if returning else b)
            v[0] = sign*distance*bp/leg; a[0] = sign*distance*bpp/leg**2
        elif time >= 2*leg:
            p[0] = 0.
    elif kind == 'smooth_transfer':
        initial,target = np.asarray(path['initial']),np.asarray(path['target'])
        s = np.clip((t-path.get('dwell_s',0.))/path['move_s'],0.,1.)
        b,bp,bpp = minimum_jerk(s);delta=target-initial
        p=initial+delta*b
        if 0 < s < 1:
            v=delta*bp/path['move_s'];a=delta*bpp/path['move_s']**2
    elif kind == 'sampled_guidance':
        times,pos,vel,acc,coeffs = _compile(path)
        time=t-path.get('dwell_s',0.)
        if time <= times[0]:p=pos[0].copy()
        elif time >= times[-1]:p=pos[-1].copy()
        else:
            index=int(np.searchsorted(times,time,side='right')-1)
            h=times[index+1]-times[index];s=(time-times[index])/h;c=coeffs[index]
            p=np.array([np.polynomial.polynomial.polyval(s,row) for row in c])
            v=np.array([np.polynomial.polynomial.polyval(s,np.polynomial.polynomial.polyder(row)) for row in c])/h
            a=np.array([np.polynomial.polynomial.polyval(s,np.polynomial.polynomial.polyder(row,2)) for row in c])/h**2
    else:
        raise ValueError('Unknown reference task: '+kind)
    return dict(position=np.asarray(p,float),velocity=np.asarray(v,float),acceleration=np.asarray(a,float))


def learning_basis(t, path):
    """Four zero-endpoint displacement-bump second derivatives, unit max.

    A correction is acceleration feedforward in m/s², not a new target. Basis
    accelerations integrate to zero velocity and displacement over the full
    moving interval, avoiding a constant trim correction beside the PID I.
    """
    if path['kind'] != 'outback':
        raise ValueError('ILC basis is declared only for the repeated out/back task')
    duration=2*float(path['leg_s']);s=(float(t)-float(path['dwell_s']))/duration
    if not 0 < s < 1:
        return np.zeros(4)
    # f(s)=s³(1-s)³ sin(kπs), all f,f' and f'' vanish at both endpoints.
    g=s**3*(1-s)**3;gp=3*s*s-12*s**3+15*s**4-6*s**5
    gpp=6*s-36*s*s+60*s**3-30*s**4
    k=np.arange(1,5,dtype=float)*np.pi
    raw=(gpp-k*k*g)*np.sin(k*s)+2*k*gp*np.cos(k*s)
    # Fixed normalization computed from the mathematical basis, never data.
    global _BASIS_NORM
    if _BASIS_NORM is None:
        grid=np.linspace(0,1,2001)[:,None];kg=np.arange(1,5)*np.pi
        gg=grid**3*(1-grid)**3;ggp=3*grid**2-12*grid**3+15*grid**4-6*grid**5
        ggpp=6*grid-36*grid**2+60*grid**3-30*grid**4
        _BASIS_NORM=np.max(np.abs((ggpp-kg*kg*gg)*np.sin(kg*grid)+2*kg*ggp*np.cos(kg*grid)),axis=0)
    return raw/_BASIS_NORM


def learning_acceleration(t,path,coefficients):
    coefficients=np.asarray(coefficients,float)
    if coefficients.shape != (8,) or not np.isfinite(coefficients).all():
        raise ValueError('Eight finite ILC coefficients required')
    basis=learning_basis(t,path)
    return np.r_[basis@coefficients[:4],basis@coefficients[4:],0.]


def basis_matrix(times,path):
    """Axis-major rows [x samples,y samples], eight acceleration coefficients."""
    scalar=np.array([learning_basis(t,path) for t in np.asarray(times,float)])
    n=len(scalar);matrix=np.zeros((2*n,8));matrix[:n,:4]=scalar;matrix[n:,4:]=scalar
    return matrix


def sampled_path(times,position,velocity,acceleration,*,dwell_s=2.,label='guidance'):
    times=np.asarray(times,float);times=times-times[0]
    path=dict(kind='sampled_guidance',time_s=times.tolist(),position=np.asarray(position,float).tolist(),
              velocity=np.asarray(velocity,float).tolist(),acceleration=np.asarray(acceleration,float).tolist(),
              dwell_s=float(dwell_s),duration=float(times[-1]+2*dwell_s),label=label)
    _compile(path)
    return path
