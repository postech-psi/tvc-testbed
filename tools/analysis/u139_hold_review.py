"""Separate U139 capture, settled HOLD and terminal upset using preserved records."""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'out/u139_hold_review'
NATIVE = ROOT / 'logs/pi/20261106_113825_station_fast_plus_20261106_204601/controller.csv'
DERIVED = ROOT / 'out/session_20261106/U139.csv'
VIDEO_OFFSET = 5.25


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    native = pd.read_csv(NATIVE, comment='#')
    d = pd.read_csv(DERIVED)
    arm = float(native.loc[native.armed.eq(1), 't_s'].iloc[0])
    ix = np.searchsorted(native.t_s.to_numpy(), d.t_s.to_numpy())
    # The prepared export supplies extra PX4 channels, never replacement Pi values.
    for key in ('t_s', 'x_m', 'y_m', 'position_error_x_m', 'position_error_y_m',
                'position_target_x_m', 'position_target_y_m', 'position_hold_enabled'):
        assert np.allclose(native[key].to_numpy()[ix], d[key], equal_nan=True), key
    t = d.t_s.to_numpy() - arm
    selected = d.position_hold_enabled.eq(1).to_numpy()
    on = float(t[selected][0])
    target = d.loc[selected, ['position_target_x_m', 'position_target_y_m']].iloc[0].to_numpy()
    assert np.max(np.abs(d.loc[selected, ['position_target_x_m', 'position_target_y_m']].to_numpy() - target)) < 1e-10
    error = np.hypot(d.position_error_x_m, d.position_error_y_m).to_numpy()
    phases = [(on, 32, 'Capture / braking', '#db7c32'),
              (32, 59.014, 'Return', '#367ca8'),
              (59.014, 80.382, 'Settled HOLD', '#188773'),
              (80.382, 95, 'Later excursions', '#82529a'),
              (95, 97.5581, 'Terminal upset', '#ba4242')]
    fig, axes = plt.subplots(2, 2, figsize=(15, 10))
    ax = axes[0, 0]
    ax.plot(t, np.where(selected, error, np.nan), color='#273b4a', lw=1.2)
    for lo, hi, name, color in phases:
        ax.axvspan(lo, hi, color=color, alpha=.11)
    ax.axvline(on, color='#555', ls='--', lw=1)
    ax.text(on + .6, 10.7, 'ON while moving 2.30 m/s', fontsize=9)
    ax.set(title='One fixed target: capture error versus later holding', ylabel='Estimated XY target error (m)', xlim=(15, 100))
    ax = axes[0, 1]
    xy = d[['x_m', 'y_m']].to_numpy() - target
    pre = (t >= 12) & (t < on)
    ax.plot(xy[pre, 0], xy[pre, 1], color='#b4b9bd', lw=1, label='Before HOLD')
    for lo, hi, name, color in phases:
        m = (t >= lo) & (t < hi)
        ax.plot(xy[m, 0], xy[m, 1], color=color, lw=1.5, label=name)
    ax.scatter([0], [0], marker='x', s=100, color='black', label='Unchanged ON target', zorder=5)
    ax.set(title='Estimated path relative to captured target', xlabel='Bridge x from target (m)', ylabel='Bridge y from target (m)')
    ax.axis('equal')
    ax.legend(fontsize=8, loc='lower right')
    ax = axes[1, 0]
    ax.plot(t, error, label='Estimated XY error (m)', color='#188773', lw=1.3)
    ax.plot(t, d.horizontal_speed_mps, label='Horizontal speed (m/s)', color='#dc9144', lw=1)
    ax.axvspan(60, 80, color='#188773', alpha=.1)
    ax.text(60.4, 1.67, '60-80 s: error RMS 0.075 m / max 0.124 m', fontsize=9)
    ax.set(title='Late HOLD: real settling, then bounded excursions', xlim=(55, 95), ylim=(0, 1.9), ylabel='Error (m) / speed (m/s)')
    ax.legend(fontsize=8, loc='upper right')
    ax = axes[1, 1]
    ax.plot(t, d.pitch_deg, color='#238d88', lw=1, label='Measured pitch')
    ax.plot(t, d.pitch_target_deg, color='#238d88', lw=1.5, ls='--', label='Reconstructed pitch target')
    ax.plot(t, d.yaw_deg, color='#9b6897', lw=1, label='Measured yaw')
    ax.plot(t, d.yaw_target_deg, color='#9b6897', lw=1.5, ls='--', label='Reconstructed yaw target')
    ax.axhline(0, color='#aaa', lw=.7)
    ax.set(title='Settled balance uses a nonzero body lean (~2.2 deg)', xlim=(60, 78), ylim=(-3.3, 2.8), ylabel='Project lateral body angles (deg)')
    ax.legend(fontsize=8, loc='lower right')
    for a in (axes[0, 0], axes[1, 0], axes[1, 1]):
        a.set_xlabel('Seconds after Pi ARM')
        secondary = a.secondary_xaxis('top', functions=(lambda x: x - VIDEO_OFFSET, lambda x: x + VIDEO_OFFSET))
        secondary.set_xlabel('Video seconds (+/-1 s alignment)', fontsize=8)
    for a in axes.flat:
        a.grid(alpha=.2)
    fig.suptitle('U139: GPS HOLD recovered and held the target; initial capture and terminal upset are separate', fontsize=13)
    fig.text(.5, .01, 'GPS-estimator error is not independently surveyed clearance/position accuracy. Actual gimbal angle and external force are unmeasured.', ha='center', fontsize=9)
    fig.tight_layout(rect=(0, .03, 1, .95))
    fig.savefig(OUT / 'u139_hold_phases.png', dpi=160)
    plt.close(fig)
    late = (t >= 94.8) & (t < 99)
    def first(mask):
        return float(t[late & np.asarray(mask)][0])
    events = dict(
        rapid_rotation=first(np.hypot(d.rate_x_dps, d.rate_y_dps) > 20),
        inner_command_lower_limit=first(d.gimbal_inner_deg <= -6.979),
        gimbal_saturation_flag=first(d.sat_gimbal.eq(1)),
        commanded_thrust_ceiling=first(d.thrust_N >= 14.3875),
        thrust_saturation_flag=first(d.sat_thrust.eq(1)),
        throttle_reduction=first(d.throttle < .8),
        altitude_hold_released=first(d.altitude_hold_active.eq(0)),
        zero_commanded_thrust=first(d.thrust_N.eq(0)),
        tilt_45=first(d.tilt_deg >= 45),
        motor_commands_zero=first(d.motor_a.eq(0) & d.motor_b.eq(0)),
        disarmed=first(d.armed.eq(0)),
    )
    fig, axes = plt.subplots(3, 2, figsize=(15, 11), sharex=True)
    ax = axes[0, 0]
    ax.plot(t, d.tilt_deg, label='Measured body tilt', color='#ab433f')
    ax.plot(t, np.where(d.thrust_N > 0, np.hypot(d.pitch_target_deg, d.yaw_target_deg), np.nan), label='Reconstructed active target norm', color='#188773')
    ax.axhline(45, color='#666', ls=':', label='45 deg stop threshold')
    ax.set(ylabel='Body tilt (deg)', ylim=(0, 85), title='Strong push; braking begins before throttle reduction')
    axes[0, 1].plot(t, d.rate_y_dps, color='#447ba7', label='Body-y angular rate')
    axes[0, 1].axhline(0, color='#aaa', lw=.7)
    axes[0, 1].set(ylabel='Angular rate (deg/s)', title='Rate reverses while attitude is still tilted')
    ax = axes[1, 0]
    ax.plot(t, d.gimbal_inner_deg, label='Inner COMMAND', color='#9069a8')
    ax.plot(t, d.gimbal_outer_deg, label='Outer COMMAND', color='#568b8e')
    ax.axhline(-6.98, color='#666', ls=':', label='Inner calibrated lower command limit')
    ax.set(ylabel='Gimbal command (deg)', title='Correction reaches calibrated command boundary')
    ax = axes[1, 1]
    ax.plot(t, d.thrust_N, color='#d88331', label='Commanded thrust (N)')
    ax.axhline(14.387591, color='#666', ls=':', label='Configured thrust cap (~14.39 N)')
    ax.set(ylabel='Model-based thrust command (N)', title='Thrust cap, then manual throttle reduction')
    ax2 = ax.twinx()
    ax2.plot(t, d.throttle, color='#647786', lw=1, label='RC throttle')
    ax2.set(ylabel='RC throttle (0-1)', ylim=(0, 1))
    ax = axes[2, 0]
    ax.plot(t, d.height_m, color='#188773', label='Frozen-reference HEIGHT')
    ax.plot(t, d.height_target_m, color='#188773', ls='--', label='Applied height target')
    ax.axhline(0, color='#aaa', lw=.7)
    ax.set(ylabel='Estimated relative height (m)', title='Most height is lost before throttle is reduced', ylim=(-.5, .8))
    ax = axes[2, 1]
    ax.plot(t, d.horizontal_speed_mps, color='#b2623d', label='Horizontal speed')
    ax.plot(t, -d.climb_mps, color='#447ba7', label='Downward speed')
    ax.set(ylabel='Estimated speed (m/s)', title='Translation and descent continue during attitude recovery')
    for ax in axes.flat:
        ax.axvline(events['rapid_rotation'], color='#ab433f', lw=.8, ls='--')
        ax.axvline(events['throttle_reduction'], color='#777', lw=.8, ls='--')
        ax.axvline(events['tilt_45'], color='#ba4242', lw=.8, ls=':')
        ax.set_xlim(94.8, 98.1)
        ax.grid(alpha=.2)
        ax.legend(fontsize=8, loc='best')
    for ax in axes[-1]:
        ax.set_xlabel('Seconds after Pi ARM (video = ARM - 5.25 s)')
    fig.suptitle('U139 terminal push: actuator limits and height loss precede manual reduction and the tilt stop', fontsize=13)
    fig.text(.5, .01, 'Dashed: rapid rotation / RC reduction. Dotted: 45 deg crossing. Gimbal/thrust are commands; actual ring angle and force are unmeasured.', ha='center', fontsize=9)
    fig.tight_layout(rect=(0, .03, 1, .96))
    fig.savefig(OUT / 'u139_terminal_sequence.png', dpi=160)
    plt.close(fig)
    windows = []
    for lo, hi in ((on, 32), (32, 59), (60, 80), (80, 95), (95, 97.5581)):
        m = (t >= lo) & (t < hi) & selected
        windows.append(dict(arm_s=[lo, hi], video_s=[lo-VIDEO_OFFSET, hi-VIDEO_OFFSET], samples=int(m.sum()),
                            error_rms_m=float(np.sqrt(np.mean(error[m]**2))), error_max_m=float(np.max(error[m])),
                            median_speed_mps=float(d.loc[m, 'horizontal_speed_mps'].median())))
    receipt = dict(on_arm_s=on, target_xy_m=target.tolist(), windows=windows, terminal_events_arm_s=events,
                   sources={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in (NATIVE, DERIVED)},
                   limits='Recorded estimator error, approximate video alignment; gimbal commands are not achieved angles. No production change.')
    (OUT / 'phase_summary.json').write_text(json.dumps(receipt, indent=2)+'\n', encoding='utf-8', newline='\n')
    print(json.dumps(receipt['windows'], indent=2))


if __name__ == '__main__':
    main()
