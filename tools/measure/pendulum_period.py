"""Measure the oscillation period of a swinging or twisting body from video, with no marker.

The pixels of the whole frame are the signal. Inside a stretch where the body swings
steadily, the first principal component of the frames is the swing itself, so no tracking
point, region of interest or calibration is needed. The script then
  1. scans the video for the most periodic stretch (narrow spectral peak of that component),
  2. projects every frame onto that swing pattern and grows the stretch outwards while the
     cycles stay regular (hand release at the start and hand catch at the end drop out),
  3. fits the period two ways over the window: a regression on the upward zero crossings
     and a least-squares fit of a decaying periodic waveform (fundamental plus harmonics).
The two should agree to 0.2 % (docs/vehicle/mass_properties.md, section 5.4). Frame times come
from the file's own timestamps, so a variable frame rate does not matter.

Usage: python tools/measure/pendulum_period.py VIDEO_OR_FOLDER [...] [--out DIR] [--window T0 T1]
       [--roi X0 Y0 X1 Y1] [--scan SECONDS] [--fmin HZ] [--skip CYCLES]
  python tools/measure/pendulum_period.py "C:/path/Inertia videos" --out pendulum_out
Writes one PNG per video and results.csv into --out (default: pendulum_out). Look at the
PNGs: the shaded window should cover clean regular swings. --window T0 T1 (seconds) forces
the window, for one video, when the automatic choice is wrong. --roi X0 Y0 X1 Y1 (fractions of
the frame) ignores everything outside the box: use it when a person moves in the frame or the
swinging part is small. Needs numpy, scipy, matplotlib, av.
"""
import argparse
import csv
import glob
import multiprocessing
import os
import re
import sys

import av
import numpy as np

FMIN, FMAX = 0.25, 3.0           # Hz, plausible swing frequencies for this rig
SCAN_S, STEP_S = 8.0, 1.0        # window length and step for the periodicity scan
REGULAR = 0.10                   # a cycle is regular if within 10 % of the median period
MIN_AMPLITUDE = 0.2              # ... and its amplitude is at least 20 % of the peak


def load_video(path, long_side=240, roi=(0, 0, 1, 1)):
    """Return gray frames (T, H, W) float32 and their timestamps in seconds.

    roi = (x0, y0, x1, y1) as fractions of the frame keeps only that part, at long_side pixels.
    """
    container = av.open(path)
    stream = container.streams.video[0]
    stream.thread_type = 'AUTO'
    w, h = stream.codec_context.width, stream.codec_context.height
    x0, y0, x1, y1 = roi
    scale = long_side / max((x1 - x0) * w, (y1 - y0) * h)
    w, h = int(round(w * scale / 2) * 2), int(round(h * scale / 2) * 2)
    frames, times = [], []
    for frame in container.decode(stream):
        gray = frame.reformat(width=w, height=h, format='gray').to_ndarray()
        frames.append(gray[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)])
        times.append(float(frame.pts * stream.time_base))
    container.close()
    return np.asarray(frames, np.float32), np.asarray(times)


def spectrum(signal, dt, pad=8):
    """Windowed amplitude spectrum of a signal; returns (frequencies, amplitudes)."""
    s = signal - signal.mean()
    n = len(s)
    freq = np.fft.rfftfreq(pad * n, dt)
    return freq, np.abs(np.fft.rfft(s * np.hanning(n), pad * n))


def periodicity(signal, dt, fmin=FMIN):
    """(score, frequency): share of the signal's power in one narrow peak, and that peak."""
    freq, amp = spectrum(signal, dt)
    power = amp ** 2
    band = (freq >= fmin) & (freq <= FMAX)
    if not band.any() or power[band].max() == 0:
        return 0.0, 0.0
    f0 = freq[band][np.argmax(power[band])]
    total = power[(freq >= 0.05) & (freq <= 4.0)].sum()
    return power[np.abs(freq - f0) <= 0.1].sum() / total, f0


def scan_best_window(gram, times, scan_s=SCAN_S, fmin=FMIN):
    """Find the scan_s-long stretch whose first principal component is most periodic."""
    dt = np.median(np.diff(times))
    n = int(round(scan_s / dt))
    best = (0.0, 0, 0.0)
    for i0 in range(0, len(times) - n, max(1, int(round(STEP_S / dt)))):
        g = gram[i0:i0 + n, i0:i0 + n]
        centre = np.eye(n) - 1.0 / n
        w, u = np.linalg.eigh(centre @ g @ centre)
        score, f0 = periodicity(u[:, -1] * np.sqrt(max(w[-1], 0.0)), dt, fmin)
        if score > best[0]:
            best = (score, i0, f0)
    return best[1], best[1] + n, best[0], best[2]


def swing_signal(frames, i0, i1):
    """Project every frame onto the first principal pattern of frames i0:i1."""
    flat = frames.reshape(len(frames), -1)
    sub = flat[i0:i1] - flat[i0:i1].mean(0)
    _, u = np.linalg.eigh(sub @ sub.T)            # (frames x frames), far cheaper than an SVD
    return flat @ (sub.T @ u[:, -1])


def upward_crossings(t, s):
    """Times where s crosses zero going up, by linear interpolation between frames."""
    k = np.nonzero((s[:-1] < 0) & (s[1:] >= 0))[0]
    return t[k] - s[k] * (t[k + 1] - t[k]) / (s[k + 1] - s[k])


def grow_window(t, s, i0, i1):
    """Extend [i0, i1) outwards while consecutive upward crossings stay regular."""
    zc = upward_crossings(t, s - s[i0:i1].mean())
    inside = zc[(zc >= t[i0]) & (zc <= t[i1 - 1])]
    if len(inside) < 3:
        return i0, i1
    period = np.median(np.diff(inside))
    amp = np.abs(s - s[i0:i1].mean())
    floor = MIN_AMPLITUDE * np.percentile(amp[i0:i1], 95)
    lo, hi = inside[0], inside[-1]
    ok = lambda a, b: (abs((b - a) / period - 1) < REGULAR
                       and amp[(t >= a) & (t <= b)].max() > floor)
    while True:                       # grow to the right
        later = zc[zc > hi]
        if len(later) and ok(hi, later[0]):
            hi = later[0]
        else:
            break
    while True:                       # grow to the left
        earlier = zc[zc < lo]
        if len(earlier) and ok(earlier[-1], lo):
            lo = earlier[-1]
        else:
            break
    return int(np.searchsorted(t, lo)), int(np.searchsorted(t, hi, side='right'))


def harmonic_design(t, period, rate, harmonics):
    """Columns of a decaying fundamental plus its harmonics, and a constant."""
    envelope = np.exp(-rate * (t - t[0]))
    w = 2 * np.pi * (t - t[0]) / period
    cols = [envelope * f(h * w) for h in range(1, harmonics + 1) for f in (np.cos, np.sin)]
    return np.column_stack(cols + [np.ones_like(t)])


def fit_decaying_periodic(t, s, period0, harmonics=3):
    """Least-squares period of s(t) = exp(-r t) * sum_h (a_h cos h w t + b_h sin h w t) + c.

    The amplitudes are solved linearly for each trial (period, rate), so only those two are
    searched. The harmonics absorb a flat-topped (saturated) waveform that a pure sine fit
    would misread as a period shift. Returns (period, fitted curve).
    """
    from scipy.optimize import least_squares

    def residual(theta):
        a = harmonic_design(t, theta[0], theta[1], harmonics)
        coef = np.linalg.lstsq(a, s, rcond=None)[0]
        return s - a @ coef

    sol = least_squares(residual, [period0, 0.01], x_scale=[0.01, 0.01])
    return sol.x[0], s - sol.fun


def fit_period(t, s):
    """Period by zero-crossing regression and by harmonic decaying-periodic fit."""
    s = s - s.mean()
    zc = upward_crossings(t, s)
    k = np.arange(len(zc))
    slope, offset = np.polyfit(k, zc, 1)
    resid = zc - (offset + slope * k)
    zc_err = resid.std(ddof=2) / np.sqrt(((k - k.mean()) ** 2).sum()) if len(zc) > 2 else np.nan
    out = {'cycles': len(zc) - 1, 'T_zc': slope, 'T_zc_err': zc_err, 'resid': resid}
    out['T_fit'], out['fit'] = fit_decaying_periodic(t, s, slope)
    h = len(t) // 2
    out['T_first'] = fit_decaying_periodic(t[:h], s[:h], slope)[0]
    out['T_second'] = fit_decaying_periodic(t[h:], s[h:], slope)[0]
    return out


def analyse(path, out_dir, forced_window=None, roi=(0, 0, 1, 1), scan_s=SCAN_S, fmin=FMIN,
            skip=3):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    frames, t = load_video(path, roi=roi)
    flat = frames.reshape(len(frames), -1)
    if forced_window:
        i0, i1 = np.searchsorted(t, forced_window[0]), np.searchsorted(t, forced_window[1])
        score = periodicity(swing_signal(frames, i0, i1)[i0:i1], np.median(np.diff(t)), fmin)[0]
    else:
        i0, i1, score, _ = scan_best_window(flat @ flat.T, t, scan_s, fmin)
    s = swing_signal(frames, i0, i1)
    if not forced_window:
        i0, i1 = grow_window(t, s, i0, i1)
    if skip:                                          # drop the release transient
        zc = upward_crossings(t[i0:i1], s[i0:i1] - s[i0:i1].mean())
        if len(zc) > skip + 4:
            i0 += int(np.searchsorted(t[i0:i1], zc[skip]))
    r = fit_period(t[i0:i1], s[i0:i1])

    fig, ax = plt.subplots(2, 2, figsize=(13, 7))
    ax[0, 0].plot(t, s, lw=0.7)
    ax[0, 0].axvspan(t[i0], t[i1 - 1], color='g', alpha=0.15)
    ax[0, 0].set_title(f'{os.path.basename(path)}: swing signal, window {t[i0]:.1f}-{t[i1 - 1]:.1f} s')
    ax[0, 1].plot(t[i0:i1], s[i0:i1] - s[i0:i1].mean(), '.', ms=3, label='data')
    ax[0, 1].plot(t[i0:i1], r['fit'], lw=0.8, label='decaying periodic fit')
    ax[0, 1].legend()
    ax[0, 1].set_title(f"T zero-crossing {r['T_zc']:.4f} s, fit {r['T_fit']:.4f} s")
    ax[1, 0].plot(r['resid'], 'o-')
    ax[1, 0].set_title('zero-crossing residuals [s] (random, under one frame = good)')
    ax[1, 0].set_xlabel('cycle')
    freq, amp = spectrum(s[i0:i1], np.median(np.diff(t)))
    ax[1, 1].plot(freq, amp)
    ax[1, 1].set_xlim(0, 4)
    ax[1, 1].set_title('spectrum of the window')
    fig.tight_layout()
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(path))[0].strip().replace(' ', '_')
    fig.savefig(os.path.join(out_dir, stem + '.png'), dpi=80)
    plt.close(fig)

    r.update(file=os.path.basename(path), t0=t[i0], t1=t[i1 - 1], score=score)
    r['diff_pct'] = 100 * (r['T_fit'] - r['T_zc']) / r['T_zc']
    r['half_pct'] = 100 * (r['T_second'] - r['T_first']) / r['T_zc']
    return r


def analyse_safe(job):
    try:
        return analyse(*job)
    except Exception as exc:                          # keep going over a folder
        print(f'{os.path.basename(job[0])}: failed ({exc})', file=sys.stderr)
        return None


def collect(paths):
    files = []
    for p in paths:
        files += sorted(glob.glob(os.path.join(p, '*.mp4'))) if os.path.isdir(p) else [p]
    return files


def group_of(filename):
    """'Izz 3 (2).mp4' -> 'Izz (2)': the trials of one setup share a group."""
    stem = os.path.splitext(filename)[0]
    return re.sub(r'\s*\d+(?=\s*(\(|$))', '', stem).strip()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('inputs', nargs='+', help='video files or folders of .mp4')
    ap.add_argument('--out', default='pendulum_out')
    ap.add_argument('--window', nargs=2, type=float, metavar=('T0', 'T1'))
    ap.add_argument('--roi', nargs=4, type=float, default=(0, 0, 1, 1), metavar=('X0', 'Y0', 'X1', 'Y1'),
                    help='analyse only this part of the frame, as fractions 0-1 (small or slow objects)')
    ap.add_argument('--scan', type=float, default=SCAN_S, metavar='SECONDS',
                    help='length of the window used to find the swing (use about 3 periods)')
    ap.add_argument('--skip', type=int, default=3, metavar='CYCLES',
                    help='cycles dropped at the start of the window (release wobble); doc 5.4 says 3 to 5')
    ap.add_argument('--fmin', type=float, default=FMIN, help='lowest swing frequency to look for, Hz')
    ap.add_argument('--jobs', type=int, default=min(4, os.cpu_count() or 1))
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    rows = []
    with multiprocessing.Pool(args.jobs) as pool:
        jobs = [(path, args.out, args.window, tuple(args.roi), args.scan, args.fmin, args.skip)
                for path in collect(args.inputs)]
        results = pool.imap(analyse_safe, jobs)
        for r in filter(None, results):
            rows.append(r)
            print(f"{r['file']:34s} win {r['t0']:5.1f}-{r['t1']:5.1f} s  cycles {r['cycles']:3d}  "
                  f"T_zc {r['T_zc']:.4f}  T_fit {r['T_fit']:.4f}  diff {r['diff_pct']:+.2f} %  "
                  f"halves {r['half_pct']:+.2f} %  score {r['score']:.2f}", flush=True)

    keys = ['file', 't0', 't1', 'cycles', 'T_zc', 'T_zc_err', 'T_fit',
            'T_first', 'T_second', 'diff_pct', 'half_pct', 'score']
    with open(os.path.join(args.out, 'results.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, keys, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)

    print('\nPer group (mean of the fit and zero-crossing periods of each trial):')
    for g in dict.fromkeys(group_of(r['file']) for r in rows):
        T = np.array([(r['T_zc'] + r['T_fit']) / 2 for r in rows if group_of(r['file']) == g])
        sd = T.std(ddof=1) if len(T) > 1 else float('nan')
        print(f'  {g:20s} n={len(T)}  T = {T.mean():.4f} s  SD {sd:.4f} s ({100 * sd / T.mean():.2f} %)')


if __name__ == '__main__':
    main()
