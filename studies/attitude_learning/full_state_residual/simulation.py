"""Compare lateral-only and four-actuator compensation on matched closed-loop cases."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import json
from pathlib import Path
import time

import numpy as np
import pandas as pd
import yaml

from .replay import OUT, ROOT, SETTINGS, setup
from .control import Augmentation
from .learning import restore
from studies.attitude_learning.adaptive_residual.experiment import checksum, file_receipts
from studies.attitude_learning.adaptive_residual.recovery import run_case, scenarios
from tvc_control.config import load_vehicle_params


HERE = Path(__file__).resolve().parent
METHODS = {
    "PI": (None, False, False),
    "LQR + ESO": (None, False, False),
    "Lateral residual + ESO": ("Lateral residual", False, True),
    "Full features + lateral ESO": ("Full residual", False, True),
    "Full residual + 4 actuators": ("Full residual", True, True),
    "Adaptive residual + 4 actuators": ("Adaptive residual", True, True),
    "Physics + 4 actuators": ("Physics", True, True),
    "Adaptive physics + 4 actuators": ("Adaptive physics", True, True),
    "Adaptive bias + 4 actuators": ("Adaptive bias", True, True),
}
ALLOCATION_ABLATIONS = {
    "Adaptive physics, lateral only": ("Adaptive physics", False, True),
    "Adaptive physics, secondary only": ("Adaptive physics", True, False),
}


def make_cases(config, design):
    legacy = scenarios(config["simulation"])
    extra = []
    for family in design["extra_families"]:
        for angle in family["directions_deg"]:
            case = {k:v for k,v in family.items() if k!="directions_deg"}
            case.update(id=f"{family['name']}_{angle}", direction_deg=angle, seed=3190+len(extra))
            extra.append(case)
    return legacy+extra


def production_paths():
    dirs = (ROOT/"src/tvc_control/tvc_control/control",
            ROOT/"src/tvc_control/tvc_control/physics",
            ROOT/"src/tvc_control/tvc_control/ros")
    return sorted(p for root in dirs for p in root.rglob("*")
                  if p.is_file() and p.suffix in (".py",".yaml") and not p.is_symlink())


def run_one(case, method, config, design, frozen):
    basis, four, lateral = (METHODS | ALLOCATION_ABLATIONS)[method]
    online = frozen["online"].get(basis)
    factory = (partial(Augmentation, head=restore(frozen["fitted"][basis]),scale=frozen["scale"],
                       online=online, config=design, voltage=case["voltage_v"],
                       motor_limit=config["motor_limit"],four=four,lateral=lateral) if basis else None)
    start = time.perf_counter()
    metrics, trace = run_case((case,method,config,None,None,None,SETTINGS),
                              baseline_pi=method=="PI",make_augmentation=factory,research_trace=True)

    post = trace.loc[trace.t_s >= config["simulation"]["onset_s"]-1e-9]
    params = load_vehicle_params(SETTINGS/"vehicle.yaml")
    assert trace.motor_a.between(-1e-8,config["motor_limit"]+1e-8).all()
    assert trace.motor_b.between(-1e-8,config["motor_limit"]+1e-8).all()
    for key,axis in (("inner_deg",0),("outer_deg",1)):
        low, high = np.degrees([params.delta_min[axis],params.delta_max[axis]])
        assert trace[key].between(low-1e-7,high+1e-7).all()
    correction_fields = ("inner_adjust_deg","outer_adjust_deg","motor_a_adjust","motor_b_adjust")
    durations = {k:float((post[k].abs()>1e-5).sum()*.01) if k in post else 0. for k in correction_fields}
    metrics.update({k+"_active_s":value for k,value in durations.items()})
    metrics.update(
        peak_axial_rate_dps=float(post.axial_rate_dps.abs().max()),
        height_error_rms_m=float(np.sqrt(np.mean((post.height_m-config["simulation"]["hover_height_m"])**2)))
        if metrics["completed"] else np.nan,
        peak_thrust_n=float(post.applied_thrust_n.max()),
        worker_s=time.perf_counter()-start,
    )
    # The earlier study also recorded the containment through first recovery.
    # The full-window score verifies the later portion of the same log.
    pre = trace.loc[(trace.t_s>=config["simulation"]["onset_s"]-1.-1e-9)
                    & (trace.t_s<config["simulation"]["onset_s"]-1e-9)]
    full_loss = max(0.,float(pre.height_m.mean()-post.height_m.min())) if len(pre) and len(post) else np.nan
    metrics["full_height_loss_m"] = full_loss
    metrics["full_window_pass"] = bool(metrics["contained_and_recovered"]
        and metrics["xy_peak_m"]<=config["simulation"]["containment_xy_m"]
        and full_loss<=config["simulation"]["max_height_loss_m"])
    return metrics,trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=6)
    parser.add_argument("--out",type=Path)
    parser.add_argument("--quick",action="store_true")
    parser.add_argument("--step",type=float)
    parser.add_argument("--case")
    parser.add_argument("--allocation-ablation",action="store_true")
    args = parser.parse_args()
    config, _, _, _ = setup()
    design = yaml.safe_load((HERE/"settings.yaml").read_text(encoding="utf-8"))
    step = args.step or design["physics_step_s"]
    config["simulation"]["physics_step_s"] = step
    frozen = json.loads((OUT/"models.json").read_text(encoding="utf-8"))
    cases = make_cases(config, design)
    if args.case:
        cases = [item for item in cases if item["id"]==args.case]
        if not cases:
            raise ValueError("Unknown case")
    if args.quick:
        cases = cases[:1]
    methods = list(ALLOCATION_ABLATIONS if args.allocation_ablation else METHODS)
    output = args.out or OUT/("ablation" if args.allocation_ablation else "closed_loop")
    traces = output/"traces"
    traces.mkdir(parents=True,exist_ok=True)
    before = file_receipts(production_paths())
    protocol = dict(cases=cases,methods=methods,settings=design,simulation=config["simulation"],
                    physics_step_s=step, learner_sha256=checksum(OUT/"models.json"),
                    production=before)
    (output/"protocol.json").write_text(json.dumps(protocol,indent=2)+"\n",encoding="utf-8")
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        pending = [pool.submit(run_one,case,method,config,design,frozen)
                   for case in cases for method in methods]
        rows = []
        for future in pending:
            result, trace = future.result()
            i = methods.index(result["method"])
            trace.to_csv(traces/f"{result['case']}_{i}.csv.gz",index=False,
                         compression="gzip",float_format="%.7g",lineterminator="\n")
            rows.append(result)
            print(f"{len(rows)}/{len(pending)} {result['case']} | {result['method']} | "
                  f"{result['stop']} | {result['xy_peak_m']:.3f} m",flush=True)
    pd.DataFrame(rows).to_csv(output/"metrics.csv",index=False)
    if file_receipts(production_paths())!=before:
        raise RuntimeError("Flight/plant source changed while the comparison was running.")


if __name__ == "__main__":
    main()
