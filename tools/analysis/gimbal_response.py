"""How the vehicle answers the gimbal: frequency response from a bench_command sweep.

    python tools/analysis/gimbal_response.py logs/pi/<run>/sweep_inner.csv --ring inner --plot out/inner.png

The sweep file has the ring's command and the body rates at 100 Hz. With the propellers off,
what turns the body is the reaction of the swinging motor stack, so the response from the
command [deg] to the body rate about the ring's axis [deg/s] is

    -(J / I) * s * G(s) * exp(-s * delay)

G is the servo with its load (unity at low frequency, a resonance of natural_hz and damping),
J the stack's reaction inertia and I the body's inertia. The fit reports J / I, natural_hz,
damping and delay; the table is the measurement itself, which is what a filter is designed on.
"""
import argparse
import csv

import numpy as np
from scipy import optimize, signal

AXIS = {"inner": "rate_y_dps", "outer": "rate_x_dps"}     # inner ring turns about body y


def read(path, ring):
    with open(path, newline="", encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if float(r["t_s"]) >= 0.0]
    stamp = np.array([float(r["stamp_s"]) for r in rows])
    command = np.array([float(r["%s_cmd_deg" % ring]) for r in rows])
    rate = np.array([float(r[AXIS[ring]]) for r in rows])
    return stamp, command - command.mean(), rate - rate.mean()


def response(stamp, command, rate, segment_s=4.0):
    """-> frequency [Hz], complex response [deg/s per deg], coherence."""
    fs = 1.0 / np.median(np.diff(stamp))
    n = int(segment_s * fs)
    kw = dict(fs=fs, nperseg=n, noverlap=n * 3 // 4, window="hann")
    f, pxy = signal.csd(command, rate, **kw)
    _, pxx = signal.welch(command, **kw)
    _, coherence = signal.coherence(command, rate, **kw)
    return f, pxy / pxx, coherence, fs


def model(x, f):
    ratio, natural_hz, damping, delay = x
    s, wn = 2j * np.pi * f, 2.0 * np.pi * natural_hz
    return -ratio * s * wn ** 2 / (s * s + 2.0 * damping * wn * s + wn ** 2) * np.exp(-s * delay)


def fit(f, h, coherence, f_lo, f_hi):
    use = (f >= f_lo) & (f <= f_hi) & (coherence > 0.6)
    best = None
    for sign in (1.0, -1.0):            # the ring's positive direction is not assumed
        for start_hz in (6.0, 10.0, 14.0):
            def residual(x):
                m = sign * model(x, f[use])
                return np.concatenate([np.log(np.abs(m) / np.abs(h[use])), np.angle(m / h[use])])
            r = optimize.least_squares(residual, [0.1, start_hz, 0.2, 0.03],
                                       bounds=([1e-4, 2.0, 0.02, 0.0], [2.0, 40.0, 2.0, 0.15]))
            if best is None or r.cost < best[0]:
                best = (r.cost, sign, r.x, np.sqrt(np.mean(r.fun ** 2)), int(use.sum()))
    return best[1:]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("csv")
    ap.add_argument("--ring", choices=("inner", "outer"), required=True)
    ap.add_argument("--band", type=float, nargs=2, default=(1.0, 20.0), metavar=("LO", "HI"))
    ap.add_argument("--plot")
    a = ap.parse_args()

    stamp, command, rate = read(a.csv, a.ring)
    f, h, coherence, fs = response(stamp, command, rate)
    print("%d samples at %.1f Hz, command +/- %.2f deg, rate rms %.2f deg/s" % (
        len(stamp), fs, np.abs(command).max(), rate.std()))
    print("  Hz   deg/s per deg   phase deg   coherence")
    for i in range(len(f)):
        if a.band[0] <= f[i] <= a.band[1] and i % 2 == 0:
            print("%5.1f %12.2f %11.0f %10.2f" % (f[i], abs(h[i]), np.degrees(np.angle(h[i])), coherence[i]))
    sign, x, rms, n = fit(f, h, coherence, *a.band)
    print("fit on %d points (rms error %.2f): J/I %.4f, natural_hz %.1f, damping %.2f, delay %.0f ms, "
          "sign %+d" % (n, rms, x[0], x[1], x[2], x[3] * 1e3, sign))

    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        use = (f >= a.band[0]) & (f <= a.band[1])
        m = sign * model(x, f[use])
        fig, ax = plt.subplots(3, 1, figsize=(7, 8), sharex=True)
        ax[0].loglog(f[use], np.abs(h[use]), "k.", label="measured")
        ax[0].loglog(f[use], np.abs(m), "r-", label="fit")
        ax[0].set_ylabel("deg/s per deg")
        ax[0].legend()
        ax[1].semilogx(f[use], np.degrees(np.unwrap(np.angle(h[use]))), "k.")
        ax[1].semilogx(f[use], np.degrees(np.unwrap(np.angle(m))), "r-")
        ax[1].set_ylabel("phase [deg]")
        ax[2].semilogx(f[use], coherence[use], "k.")
        ax[2].set_ylabel("coherence")
        ax[2].set_xlabel("Hz")
        fig.suptitle("%s ring: command to body rate" % a.ring)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=130)
        print("plot: %s" % a.plot)


if __name__ == "__main__":
    main()
