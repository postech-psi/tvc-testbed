"""Stress-test the simulation against products of inertia that were never measured.

Prints the hard physical limits on Ixy, Ixz and Iyz that follow from the measured diagonal
inertias, then runs the closed-loop simulation (default gains, the built mass and CG) with
products drawn at a fraction of those limits, random signs, and shows whether the results move.

Limit: for a real mass distribution, |Ixz| <= sqrt(sum(m x^2) * sum(m z^2)) and the same for the
other pairs, with sum(m x^2) = (Iyy + Izz - Ixx) / 2, sum(m y^2) = (Ixx + Izz - Iyy) / 2 and
sum(m z^2) = (Ixx + Iyy - Izz) / 2. It needs only the three diagonal inertias.

Usage: python tools/sim/products_sweep.py [--ixx 0.0336 --iyy 0.0350 --izz 0.00609] [--samples 6]
Settings are copied to a temporary folder; the real vehicle.yaml is never changed. Needs PyYAML,
NumPy and the project's simulation. Details: docs/vehicle/inertia_measurement.md, section 5.5.
"""
import argparse
import math
import os
import sys
import tempfile
from multiprocessing import Pool

import numpy as np
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'src', 'tvc_control'))
SETTINGS = os.path.join(REPO, 'src', 'tvc_control', 'tvc_control', 'settings', 'vehicle.yaml')
FRACTIONS = (0.05, 0.1, 0.25, 0.5)


def bounds(ixx, iyy, izz):
    """Hard limits on |Ixy|, |Ixz|, |Iyz| from the diagonal inertias."""
    sx2, sy2, sz2 = (iyy + izz - ixx) / 2, (ixx + izz - iyy) / 2, (ixx + iyy - izz) / 2
    return math.sqrt(sx2 * sy2), math.sqrt(sx2 * sz2), math.sqrt(sy2 * sz2)


def run(job):
    """One simulation. Returns (case, scenario, metrics dict or None if not positive definite)."""
    case, scenario, diag, products, folder = job
    from tvc_control.config import load_gains, load_vehicle_params
    from tvc_control.simulation import SimConfig, simulate
    ixx, iyy, izz = diag
    ixy, ixz, iyz = products
    if np.linalg.eigvalsh([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]).min() <= 0:
        return case, scenario, None
    settings = yaml.safe_load(open(SETTINGS, encoding='utf-8'))
    props = settings['mass_properties']
    props['inertia_kg_m2'] = dict(ixx=ixx, iyy=iyy, izz=izz, ixy=float(ixy), ixz=float(ixz), iyz=float(iyz))
    path = os.path.join(folder, f'{os.getpid()}_{abs(hash((case, scenario)))}.yaml')
    yaml.safe_dump(settings, open(path, 'w', encoding='utf-8'), sort_keys=False)
    extra = {'init_att_roll_deg': 10.0} if scenario == 'roll 10 deg' else {}
    result = simulate(load_vehicle_params(path), load_gains(), SimConfig(t_final=5.0, **extra))
    m = result['metrics']
    return case, scenario, dict(settle=m['settling_time_s'], gin=m['max_gimbal_inner_deg'],
                                gout=m['max_gimbal_outer_deg'], sat=m['gimbal_sat_frac'],
                                err=max(abs(m['pitch_error_deg']), abs(m['yaw_error_deg']),
                                        abs(m['roll_error_deg'])))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    with open(SETTINGS, encoding='utf-8') as source:
        configured = yaml.safe_load(source)
    inertia = configured['mass_properties']['inertia_kg_m2']
    products = tuple(inertia.get(key, 0.0) for key in ('ixy', 'ixz', 'iyz'))
    ap.add_argument('--ixx', type=float, default=inertia['ixx'])
    ap.add_argument('--iyy', type=float, default=inertia['iyy'])
    ap.add_argument('--izz', type=float, default=inertia['izz'])
    ap.add_argument('--samples', type=int, default=6, help='random sign combinations per fraction')
    ap.add_argument('--seed', type=int, default=5)
    args = ap.parse_args()
    diag = (args.ixx, args.iyy, args.izz)
    limit = bounds(*diag)
    print('Hard limits from the diagonals: |Ixy| <= %.5f, |Ixz| <= %.5f, |Iyz| <= %.5f kg m^2' % limit)
    print('Configuration: %s; mass/CG retained in its configured frame (not remeasured here).'
          % configured.get('configuration_id', 'unversioned'))
    print('The configured products in vehicle.yaml are %s of those limits.' % ', '.join(
        '%.1f %%' % (100 * abs(p) / b) for p, b in zip(products, limit)))

    rng = np.random.default_rng(args.seed)
    with tempfile.TemporaryDirectory() as folder:
        jobs = []
        for scenario in ('nominal', 'roll 10 deg'):
            jobs.append(('zero', scenario, diag, (0.0, 0.0, 0.0), folder))
            jobs.append(('configured', scenario, diag, products, folder))
            for fraction in FRACTIONS:
                for _ in range(args.samples):
                    sign = rng.choice([-1, 1], 3)
                    jobs.append((f'{fraction:.0%} of limits', scenario, diag,
                                 tuple(float(s * fraction * b) for s, b in zip(sign, limit)), folder))
        with Pool(min(4, os.cpu_count() or 1)) as pool:
            results = pool.map(run, jobs)

    for scenario in ('nominal', 'roll 10 deg'):
        print(f'\nScenario: initial pitch 3 and yaw -4 degrees' + (', roll 10 degrees' if scenario != 'nominal' else ''))
        print('  products                  n   settling [s]   max inner [deg]   max outer [deg]   gimbal at limit   final error [deg]')
        groups = {}
        for case, name, r in results:
            if name == scenario and r:
                groups.setdefault(case, []).append(r)
        for case, rs in groups.items():
            rng_of = lambda key, fmt: f"{min(r[key] for r in rs):{fmt}} - {max(r[key] for r in rs):{fmt}}"
            print(f"  {case:22s} {len(rs):3d}   {rng_of('settle', '.2f'):13s}  {rng_of('gin', '.2f'):15s}   "
                  f"{rng_of('gout', '.2f'):15s}   {rng_of('sat', '.3f'):15s}   <= {max(r['err'] for r in rs):.3f}")


if __name__ == '__main__':
    main()
