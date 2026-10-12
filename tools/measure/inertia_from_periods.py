"""Turn measured pendulum periods into the vehicle's inertia about its own centre of mass.

Izz         bifilar (two-string) twist about the thrust axis, vehicle alone.
Ixx, Iyy    physical pendulum: vehicle plus top holder hung from a pivot above it. The pivot
            offset, the CG shift and the holder are removed with the parallel-axis theorem.

Every step is printed with its numbers so the result can be checked by hand. Formulas, the
holder model, assumptions and the uncertainty budget: docs/vehicle/inertia_measurement.md.

Usage: python tools/measure/inertia_from_periods.py --results pendulum_out/results.csv
       python tools/measure/inertia_from_periods.py --tx 1.4720 --ty 1.4753 --tz 1.1077
--results is the CSV written by tools/measure/pendulum_period.py (trials named "Ixx 1", "Izz 3 (2)", ...).
Lengths are millimetres and masses grams on the command line; the maths is in SI.
Needs numpy only.
"""
import argparse
import csv
import math
import re

import numpy as np

FOUR_PI2 = 4 * math.pi ** 2


def read_periods(path):
    """{'Ixx': [T, ...], 'Iyy': [...], 'Izz': [...]} from a pendulum_period results.csv.

    One value per trial: the mean of the zero-crossing and the fitted period. Both Izz camera
    angles ("Izz 1" and "Izz 1 (2)") go into one list.
    """
    periods = {'Ixx': [], 'Iyy': [], 'Izz': []}
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            m = re.match(r'(Ixx|Iyy|Izz) \d', row['file'])
            if m:
                periods[m.group(1)].append((float(row['T_zc']) + float(row['T_fit'])) / 2)
    return periods


def izz_bifilar(T, m, a, b, length, g):
    """Izz [kg m^2] from the twist period T [s] of a body hung on two strings.

    a, b: half the string spacing at the body and at the rig [m]; length: string length [m].
    Restoring torque constant m*g*a*b/h with h the vertical string-plane separation, so
    Izz = m*g*a*b*T^2 / (4*pi^2*h). Equal to m*g*D^2*T^2 / (16*pi^2*h) for spacing D = 2a = 2b.
    """
    h = math.sqrt(length ** 2 - (a - b) ** 2)
    return m * g * a * b * T ** 2 / (FOUR_PI2 * h)


def holder_inertia(m_total, diameter, m_peg, inset, pegs, vertical=1.0e-5):
    """Top holder's own inertia about a horizontal axis through its CG [kg m^2], SI inputs.

    A uniform disk of the remaining mass (m r^2 / 4 about a diameter) plus two point-mass pegs
    at radius r - inset. The pegs add 2 m_peg r_peg^2 only if the swing axis is perpendicular
    to the line joining them (pegs == 'across'); along it they add nothing. `vertical` lumps the
    vertical offsets of disk and pegs from the holder CG (a rough 1e-5).
    """
    r = diameter / 2
    disk = (m_total - 2 * m_peg) * r ** 2 / 4
    across = 2 * m_peg * (r - inset) ** 2
    return disk + (across if pegs == 'across' else 0.0) + vertical, disk, across


def lateral_inertia(T, g, m_v, m_h, h_top, pivot_dp, holder_above_top, z_c, i_h):
    """Ixx or Iyy about the vehicle CG from the pendulum period T. All lengths in metres.

    h_top: vehicle top above the vehicle CG. pivot_dp: pivot above the vehicle top.
    holder_above_top: holder CG above the vehicle top. z_c: combined CG above the vehicle CG.
    """
    M = m_v + m_h
    pivot = h_top + pivot_dp                       # pivot above the vehicle CG
    z_h = h_top + holder_above_top                 # holder CG above the vehicle CG
    d = pivot - z_c                                # pivot to combined CG
    i_pivot = M * g * d * T ** 2 / FOUR_PI2        # physical pendulum, small angle
    md2 = M * d ** 2
    holder_offset = m_h * (z_h - z_c) ** 2
    vehicle_offset = m_v * z_c ** 2
    return dict(M=M, pivot=pivot, z_h=z_h, d=d, i_pivot=i_pivot, md2=md2,
                i_comb=i_pivot - md2, holder_offset=holder_offset, i_h=i_h,
                vehicle_offset=vehicle_offset,
                i_vehicle=i_pivot - md2 - holder_offset - i_h - vehicle_offset)


def print_lateral(name, T, r, g):
    print(f"  {name}: T = {T:.5f} s, T^2 = {T * T:.5f}")
    print(f"    P  = pivot above vehicle CG        = {r['pivot'] * 1000:.1f} mm")
    print(f"    z_h = holder CG above vehicle CG   = {r['z_h'] * 1000:.1f} mm")
    print(f"    d  = P - z_c                       = {r['d'] * 1000:.2f} mm")
    print(f"    I_pivot = M g d T^2/(4 pi^2) = {r['M']:.6f} x {g} x {r['d']:.5f} x {T * T:.5f} / "
          f"{FOUR_PI2:.4f} = {r['i_pivot']:.5f}")
    print(f"    M d^2   = {r['M']:.6f} x {r['d'] ** 2:.6f} = {r['md2']:.5f}      "
          f"I_comb = {r['i_comb']:.5f}")
    print(f"    holder offset m_h (z_h - z_c)^2 = {r['holder_offset']:.5f};  holder own I_h = "
          f"{r['i_h']:.5f};  vehicle offset m_v z_c^2 = {r['vehicle_offset']:.5f}")
    print(f"    I_{name[1:]} about the vehicle CG = {r['i_comb']:.5f} - {r['holder_offset']:.5f} - "
          f"{r['i_h']:.5f} - {r['vehicle_offset']:.5f} = {r['i_vehicle']:.5f} kg m^2")


def monte_carlo(T, T_sd, g, p, i_h, sigma, n=300000, seed=1):
    """16-84 % range of I_vehicle with independent normal errors on the inputs (SI)."""
    rng = np.random.default_rng(seed)
    m_v = rng.normal(p['m_v'], sigma['mass'], n)
    m_h = rng.normal(p['m_h'], sigma['mass'], n)
    h_top = rng.normal(p['h_top'], sigma['h_top'], n)
    dp = rng.normal(p['pivot_dp'], sigma['pivot_dp'], n)
    r = lateral_inertia(rng.normal(T, T_sd, n), g, m_v, m_h, h_top, dp,
                        rng.normal(p['holder_above_top'], sigma['holder'], n),
                        rng.normal(p['z_c'], sigma['z_c'], n), rng.normal(i_h, sigma['i_h'], n))
    v = r['i_vehicle']
    return np.median(v), np.percentile(v, 16), np.percentile(v, 84), v.std() / np.median(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--results', help='results.csv from tools/measure/pendulum_period.py')
    ap.add_argument('--tx', type=float, help='Ixx pendulum period, s (overrides --results)')
    ap.add_argument('--ty', type=float, help='Iyy pendulum period, s')
    ap.add_argument('--tz', type=float, help='Izz twist period, s')
    ap.add_argument('--g', type=float, default=9.81)
    ap.add_argument('--vehicle-mass', type=float, default=1173.325, help='g, without holder')
    ap.add_argument('--holder-mass', type=float, default=73.0, help='g, everything above the vehicle top')
    ap.add_argument('--string-length', type=float, default=224.0, help='mm')
    ap.add_argument('--spacing-vehicle', type=float, default=121.0, help='mm, string spacing at the vehicle')
    ap.add_argument('--spacing-rig', type=float, default=126.0, help='mm, string spacing at the rig')
    ap.add_argument('--vehicle-top-to-cg', type=float, default=449.0, help='mm, vehicle top above vehicle CG')
    ap.add_argument('--pivot-above-top', type=float, default=30.0, help='mm, pivot above the vehicle top')
    ap.add_argument('--holder-cg-above-top', type=float, default=14.0, help='mm, estimated')
    ap.add_argument('--cg-shift', type=float, default=26.5, help='mm, measured CG rise with the holder on')
    ap.add_argument('--disk-diameter', type=float, default=135.0, help='mm')
    ap.add_argument('--peg-mass', type=float, default=6.0, help='g, each of two')
    ap.add_argument('--peg-inset', type=float, default=16.0, help='mm, peg centre inside the disk edge')
    ap.add_argument('--ixx-pegs', choices=('along', 'across'), default='along',
                    help='peg line along or across the swing axis in the Ixx runs')
    ap.add_argument('--iyy-pegs', choices=('along', 'across'), default='across')
    ap.add_argument('--pivot-scan', type=float, nargs='*', default=[38.0, 50.0],
                    help='extra pivot offsets (mm) to show the sensitivity')
    ap.add_argument('--sigma-zc', type=float, default=1.2, help='mm, uncertainty of the CG shift in the range')
    args = ap.parse_args()

    periods = read_periods(args.results) if args.results else {'Ixx': [], 'Iyy': [], 'Izz': []}
    for key, value in (('Ixx', args.tx), ('Iyy', args.ty), ('Izz', args.tz)):
        if value:
            periods[key] = [value]
    T = {k: float(np.mean(v)) for k, v in periods.items() if v}
    T_sd = {k: (float(np.std(v, ddof=1)) if len(v) > 1 else 0.0) for k, v in periods.items() if v}
    g = args.g
    m_v, m_h = args.vehicle_mass / 1000, args.holder_mass / 1000
    print('Periods used (mean of trials; SD between trials):')
    for k in T:
        print(f"  {k}: T = {T[k]:.5f} s from {len(periods[k])} trial(s), SD {T_sd[k]:.5f} s "
              f"({100 * T_sd[k] / T[k]:.2f} %)")

    if 'Izz' in T:
        a, b, L = args.spacing_vehicle / 2000, args.spacing_rig / 2000, args.string_length / 1000
        izz = izz_bifilar(T['Izz'], m_v, a, b, L, g)
        h = math.sqrt(L ** 2 - (a - b) ** 2)
        rel = math.sqrt((2 * T_sd['Izz'] / T['Izz']) ** 2 + (0.0005 / a) ** 2 + (0.0005 / b) ** 2
                        + (0.001 / L) ** 2 + (0.001 / m_v) ** 2)
        print(f"\nIzz, bifilar: a = {a * 1000:.1f} mm, b = {b * 1000:.1f} mm, L = {L * 1000:.0f} mm, "
              f"h = sqrt(L^2 - (a-b)^2) = {h * 1000:.2f} mm")
        print(f"  Izz = m g a b T^2/(4 pi^2 h) = {m_v:.6f} x {g} x {a:.4f} x {b:.4f} x {T['Izz'] ** 2:.5f} / "
              f"({FOUR_PI2:.4f} x {h:.4f})")
        print(f"  Izz = {izz:.6f} kg m^2   (= {izz / T['Izz'] ** 2:.4e} x T^2),  +/- {100 * rel:.1f} % "
              f"(1st-order: T {200 * T_sd['Izz'] / T['Izz']:.2f} %, spacings +/-0.5 mm, L +/-1 mm, m +/-1 g)")

    if 'Ixx' not in T and 'Iyy' not in T:
        return
    pegs = {'Ixx': args.ixx_pegs, 'Iyy': args.iyy_pegs}
    i_h = {}
    print(f"\nHolder's own inertia about a horizontal axis through its CG "
          f"({args.disk_diameter:.0f} mm disk, {args.holder_mass - 2 * args.peg_mass:.0f} g; "
          f"2 x {args.peg_mass:.0f} g pegs {args.peg_inset:.0f} mm inside the edge):")
    for k in pegs:
        i_h[k], disk, across = holder_inertia(m_h, args.disk_diameter / 1000, args.peg_mass / 1000,
                                              args.peg_inset / 1000, pegs[k])
        print(f"  {k}: disk {disk:.3e} + pegs {across if pegs[k] == 'across' else 0:.3e} ({pegs[k]} the axis)"
              f" + vertical offsets 1.0e-5 = {i_h[k]:.3e}")
    base = dict(m_v=m_v, m_h=m_h, h_top=args.vehicle_top_to_cg / 1000, pivot_dp=args.pivot_above_top / 1000,
                holder_above_top=args.holder_cg_above_top / 1000, z_c=args.cg_shift / 1000)
    sigma = dict(mass=0.0005, h_top=0.004, pivot_dp=0.002, holder=0.008, z_c=args.sigma_zc / 1000, i_h=3e-5)
    zc_balance = m_h * (base['h_top'] + base['holder_above_top']) / (m_v + m_h)

    print(f"\nLateral axes, measured CG shift z_c = {args.cg_shift:.1f} mm, pivot {args.pivot_above_top:.0f} mm "
          f"above the vehicle top, holder CG {args.holder_cg_above_top:.0f} mm above it, "
          f"vehicle top {args.vehicle_top_to_cg:.0f} mm above the CG:")
    results = {}
    for k in ('Ixx', 'Iyy'):
        if k in T:
            results[k] = lateral_inertia(T[k], g, m_v, m_h, base['h_top'], base['pivot_dp'],
                                         base['holder_above_top'], base['z_c'], i_h[k])
            print_lateral(k, T[k], results[k], g)

    print(f"\nCross-check: z_c from the moment balance m_h z_h / M = {zc_balance * 1000:.2f} mm "
          f"(measured {args.cg_shift:.1f} mm):")
    for k in results:
        alt = lateral_inertia(T[k], g, m_v, m_h, base['h_top'], base['pivot_dp'],
                              base['holder_above_top'], zc_balance, i_h[k])['i_vehicle']
        print(f"  {k}: {alt:.5f} kg m^2 ({100 * (alt / results[k]['i_vehicle'] - 1):+.1f} % against the primary)")

    print(f"\nSensitivity to the pivot offset above the vehicle top (the weakest input):")
    for dp in [args.pivot_above_top] + list(args.pivot_scan):
        row = ', '.join(f"{k} {lateral_inertia(T[k], g, m_v, m_h, base['h_top'], dp / 1000, base['holder_above_top'], base['z_c'], i_h[k])['i_vehicle']:.4f}"
                        for k in results)
        print(f"  {dp:.0f} mm: {row}")
    for k in results:
        pivot_up = lateral_inertia(T[k], g, m_v, m_h, base['h_top'], base['pivot_dp'] + 0.001,
                                   base['holder_above_top'], base['z_c'], i_h[k])['i_vehicle']
        top_up = lateral_inertia(T[k], g, m_v, m_h, base['h_top'] + 0.001, base['pivot_dp'],
                                 base['holder_above_top'], base['z_c'], i_h[k])['i_vehicle']
        print(f"  {k}: {pivot_up - results[k]['i_vehicle']:+.5f} kg m^2 per +1 mm of pivot offset, "
              f"{top_up - results[k]['i_vehicle']:+.5f} per +1 mm of vehicle-top-to-CG")

    print('\nRange from independent input errors (16-84 %): vehicle top to CG +/-4 mm, pivot offset +/-2 mm, '
          f'holder CG +/-8 mm, CG shift +/-{args.sigma_zc:g} mm, masses +/-0.5 g, I_h +/-3e-5, period SD')
    for k in results:
        med, lo, hi, rel = monte_carlo(T[k], T_sd[k], g, base, i_h[k], sigma)
        print(f"  {k}: median {med:.4f}, range {lo:.4f} to {hi:.4f} (+/-{100 * rel:.0f} %)")


if __name__ == '__main__':
    main()
