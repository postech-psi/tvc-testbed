"""Train effective-parameter and residual models, then replay held-out recordings."""

import argparse
from dataclasses import dataclass, replace
import json

import numpy as np
import pandas as pd
from scipy.optimize import lsq_linear

from .replay import OUT, load_segments
from .signals import AXES, FEATURES, LATERAL, PARAMETERS
from tvc_control.control.residual_model import Head, Online, restore
from studies.attitude_learning.adaptive_residual.models import ResidualModel, basis_from_training


WINDOW = .10
RIDGES = (.012, .12, 1.2)
ONLINE_OPTIONS = ((2., 4.), (5., 15.), (9., 35.))
RING_INPUTS = ("inner", "outer", "inner_rate", "outer_rate", "inner_pending", "outer_pending")
MOTOR_INPUTS = ("thrust_over_weight", "motor_a", "motor_b", "motor_a_pending", "motor_b_pending", "prop_torque")
FEATURE_ABLATIONS = {
    "No voltage": ("voltage",),
    "No velocity or height": ("velocity_body_x", "velocity_body_y", "velocity_body_z", "height"),
    "No direct attitude or gyro": ("wx", "wy", "wz", "up_body_x", "up_body_y", "up_body_z"),
    "No direct ring inputs": RING_INPUTS,
    "No direct motor inputs": MOTOR_INPUTS,
    "No actuator inputs or nominal acceleration": (*RING_INPUTS, *MOTOR_INPUTS,
                                                   "ax_nom", "ay_nom", "az_nom", "alpha_x", "alpha_y", "alpha_z"),
}






@dataclass(frozen=True)
class Batches:
    segments: list
    spans: list
    names: np.ndarray
    reset: np.ndarray
    dt: np.ndarray
    target: np.ndarray
    valid: np.ndarray
    physical: np.ndarray


def average(values, dt, start, stop):
    weights = dt.reshape((-1,) + (1,) * (values.ndim - 1))
    integral = np.vstack((np.zeros((1,*values.shape[1:])), np.cumsum(values*weights, axis=0)))
    elapsed = (np.r_[0.,np.cumsum(dt)][stop]-np.r_[0.,np.cumsum(dt)][start])
    return (integral[stop]-integral[start]) / elapsed.reshape((-1,) + (1,) * (values.ndim - 1))


def batches(segments):
    spans, names, resets, dts, targets, valid, physics = [], [], [], [], [], [], []
    for segment in segments:
        pair = np.asarray(list(segment.spans(WINDOW)),dtype=int)
        if not len(pair):
            continue
        a,b = pair.T
        dt = np.diff(segment.time)
        elapsed = segment.time[b] - segment.time[a]
        ok = np.vstack([segment.sample_valid[x:y].all(axis=0) for x,y in pair])
        spans.append((segment,a,b,dt))
        names.extend([segment.name]*len(a))
        resets.extend([True]+[False]*(len(a)-1))
        dts.extend(elapsed)
        targets.append(average(segment.residual,dt,a,b))
        valid.append(ok)
        physics.append(average(segment.physics[:-1],dt,a,b))
    return Batches(segments,spans,np.asarray(names),np.asarray(resets),np.asarray(dts),
                   np.concatenate(targets),np.concatenate(valid),np.concatenate(physics))


def basis_blocks(batch, model, indices=slice(None)):
    return np.concatenate([average(model.basis(seg.raw[:-1,indices]),dt,a,b)
                           for seg,a,b,dt in batch.spans])


def arm_balance(names):
    _, index, counts = np.unique(names,return_inverse=True,return_counts=True)
    return 1. / (len(counts) * counts[index])


def axis_rmse(prediction, batch):
    error = (prediction-batch.target)**2
    score = np.full(6,np.nan)
    for j in range(6):
        use = batch.valid[:,j]
        if np.any(use):
            score[j] = np.sqrt(np.sum(error[use,j]*arm_balance(batch.names[use])))
    return score


def fit_learning(train, validation, scale, lateral, *, exclude=()):
    indices, axes = (LATERAL, (3,4)) if lateral else (slice(None), tuple(range(6)))
    if exclude:
        available = LATERAL if lateral else range(len(FEATURES))
        indices = tuple(j for j in available if FEATURES[j] not in exclude)
    raw = np.concatenate([s.raw[:-1,indices] for s in train.segments])
    best = None
    for count in (0, 16):
        basis = basis_from_training(raw,count,4.)
        x, vx = (basis_blocks(batch,basis,indices) for batch in (train,validation))
        for ridge in RIDGES:
            coeff = np.zeros((x.shape[1],6))
            for j in axes:
                use = train.valid[:,j]
                if not np.any(use):
                    continue
                w = arm_balance(train.names[use])
                reg = np.eye(x.shape[1])*ridge
                reg[0,0] = 1e-8
                wt = x[use]*w[:,None]
                coeff[:,j] = np.linalg.solve(wt.T@x[use]+reg, wt.T@train.target[use,j])
            score = float(np.nanmean((axis_rmse(vx@coeff,validation)[list(axes)]/scale[list(axes)])**2))
            if best is None or score < best[0]:
                best = score, count, ridge, replace(basis, weights=coeff)
    score,count,ridge,model = best
    head = Head("lateral" if lateral else "learned", model,
                feature_indices=indices if exclude else None)
    return head, dict(centres=count,ridge=ridge,validation_loss=score)


def physical_problem(batch, scale):
    phi = batch.physical.copy()
    target = batch.target.copy()
    for j in range(6):
        use = batch.valid[:,j]
        if np.any(use):
            weights = np.sqrt(arm_balance(batch.names[use])) / scale[j]
            phi[use,j] *= weights[:,None]
            target[use,j] *= weights
    return phi[batch.valid],target[batch.valid]


def fit_physics(train, validation, scale):
    x,y = physical_problem(train,scale)
    best = None
    for ridge in RIDGES:
        augmented = np.vstack((x,np.sqrt(ridge)*np.eye(x.shape[1])))
        fit = lsq_linear(augmented,np.r_[y,np.zeros(x.shape[1])],bounds=(-1.,1.),tol=1e-9)
        if not fit.success:
            raise RuntimeError(fit.message)
        score = float(np.nanmean((axis_rmse(validation.physical@fit.x,validation)/scale)**2))
        if best is None or score < best[0]:
            best = score,ridge,fit.x
    score,ridge,coeff = best
    norm = np.linalg.norm(x,axis=0)
    good = norm>1e-6
    singular = np.linalg.svd(x[:,good]/norm[good],compute_uv=False)
    audit = dict(scaled_column_norm=norm.tolist(),normalized_singular_values=singular.tolist())
    return Head("physics", coeff=coeff), dict(ridge=ridge,validation_loss=score), audit


def replay(batch, head, scale, online=None):
    base, matrix = [], []
    for seg,a,b,dt in batch.spans:
        f,phi = head.evaluate(seg.raw[:-1],seg.physics[:-1])
        f = average(f,dt,a,b)
        phi = average(phi,dt,a,b) if phi.shape[-1] else np.empty((len(a),6,0))
        f,phi = head.adaptive_terms(f,phi,scale)
        base.extend(f)
        matrix.extend(phi)
    result = np.array(base)
    if online is None:
        return result
    d = matrix[0].shape[-1]
    estimate = Online(d,scale,head.range(d),*online)
    for k,(f,phi) in enumerate(zip(base,matrix)):
        if batch.reset[k]:
            estimate.reset()
        result[k] += phi @ estimate.theta
        estimate.observe(f,phi,batch.target[k],batch.valid[k],batch.dt[k])
    return result


def tune_online(batch, head, scale):
    trials = [(float(np.nanmean((axis_rmse(replay(batch,head,scale,choice),batch)/scale)**2)), choice)
              for choice in ONLINE_OPTIONS]
    return min(trials)[1]


def head_json(head):
    result = {"kind": head.kind}
    if head.coeff is not None:
        result["coeff"] = head.coeff.tolist()
    if head.model is not None:
        result["model"] = {k:(v.tolist() if isinstance(v,np.ndarray) else v)
                           for k,v in vars(head.model).items()}
    return result




def audit_features(train, validation, test):
    """Refit with named groups absent, without selecting anything on test."""
    freeze = json.loads((OUT/"models.json").read_text(encoding="utf-8"))
    scale = np.asarray(freeze["scale"])
    model = restore(freeze["fitted"]["Full residual"])
    online = freeze["online"]["Adaptive residual"]
    rows = []
    for label, excluded in {"Full inputs": (), **FEATURE_ABLATIONS}.items():
        if excluded:
            head, selection = fit_learning(train, validation, scale, False, exclude=excluded)
        else:
            head, selection = model, freeze["chosen"]["full"]
        adaptive = replace(head, kind="adaptive_residual")
        if excluded:
            online = tune_online(validation, adaptive, scale)
        for run, settings in ((head, None), (adaptive, online)):
            for role, batch in (("validation", validation), ("test", test)):
                error = axis_rmse(replay(batch, run, scale, settings), batch)
                joint = np.sqrt(np.mean((error/scale)**2))
                rows.extend(dict(variant=label, excluded=" ".join(excluded), split=role,
                                 online=settings is not None, **selection, axis=axis, rmse=rmse,
                                 normalized_joint_rmse=joint)
                            for axis, rmse in zip(AXES, error))
    pd.DataFrame(rows).to_csv(OUT/"feature_audit.csv",index=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--feature-audit", action="store_true")
    args = parser.parse_args()
    train, val = (batches(load_segments(OUT/f"{role}.npz")) for role in ("train", "validation"))
    if args.feature_audit:
        audit_features(train, val, batches(load_segments(OUT/"test.npz")))
        return
    scale = np.maximum(axis_rmse(np.zeros_like(train.target),train),[.05,.05,.08,.15,.15,.30])
    if not np.isfinite(scale).all():
        raise ValueError("One or more training channels lack valid observations.")
    heads = {"Nominal": Head("nominal"), "Adaptive bias": Head("adaptive_bias")}
    heads["Lateral residual"], lateral = fit_learning(train,val,scale,True)
    heads["Physics"], physics, audit = fit_physics(train,val,scale)
    heads["Full residual"], residual = fit_learning(train,val,scale,False)
    heads["Adaptive physics"] = replace(heads["Physics"],kind="adaptive_physics")
    heads["Adaptive residual"] = replace(heads["Full residual"],kind="adaptive_residual")
    online = {name:tune_online(val,head,scale) for name,head in heads.items()
              if name.startswith("Adaptive")}
    freeze = dict(block_s=WINDOW, features=list(FEATURES), parameters=list(PARAMETERS),scale=scale.tolist(),
                  fitted={name:head_json(head) for name,head in heads.items()}, online=online,
                  chosen={"lateral":lateral,"physics":physics,"full":residual}, identifiability=audit)
    (OUT/"models.json").write_text(json.dumps(freeze,indent=2)+"\n",encoding="utf-8")

    test = batches(load_segments(OUT/"test.npz"))
    records, curves = [], []
    for split,batch in (("train",train),("validation",val),("test",test)):
        for name,head in heads.items():
            forecast = replay(batch,head,scale,online.get(name))
            errors = axis_rmse(forecast,batch)
            for i,axis in enumerate(AXES):
                ok = batch.valid[:,i]
                records.append(dict(split=split,method=name,axis=axis,rmse=errors[i],
                                    blocks=int(ok.sum()),arms=len(set(batch.names[ok]))))
                if split=="test":
                    for arm in np.unique(batch.names[ok]):
                        use = ok & (batch.names==arm)
                        r = np.sqrt(np.mean((forecast[use,i]-batch.target[use,i])**2))
                        curves.append(dict(arm=arm,method=name,axis=axis,rmse=r,blocks=int(use.sum())))
    result = pd.DataFrame(records)
    result.to_csv(OUT/"prediction.csv",index=False)
    pd.DataFrame(curves).to_csv(OUT/"prediction_by_arm.csv",index=False)
    print(result.loc[result.split.eq("test")].pivot(index="method",columns="axis",values="rmse").round(4))


if __name__ == "__main__":
    main()
