"""Actual-flight figures after the 18 November lab meeting.

No simulation, actuator test, or vehicle access. Sources are explicit local Pi
launches and ground recordings. Controller comparisons are descriptive, not
randomized matched experiments. Rebuild with NumPy, SciPy and Matplotlib.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path
import textwrap

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import FuncFormatter, ScalarFormatter
from scipy.signal import welch

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "out/labmeeting_flights_20261209"
SUFFIXES = (
    "20261128_192601", "20261128_193750", "20261129_154317",
    "20261129_160839", "20261129_161338", "20261129_161724",
    "20261129_163524", "20261129_163922", "20261129_164615",
    "20261129_164814", "20261203_184256", "20261204_170828",
    "20261204_172811", "20261205_010413", "20261205_011634",
)
FIELDS = """t_s stamp_s height_m height_target_m altitude_hold_target_m climb_mps x_m y_m z_m
pitch_deg yaw_deg roll_deg tilt_deg gimbal_inner_deg gimbal_outer_deg
rate_x_dps rate_y_dps rate_z_dps err_x_deg err_y_deg thrust_N
motor_a motor_b sat_gimbal sat_thrust armed offboard phase throttle
battery_V battery_A compute_s state_age_s dt_s altitude_hold_active landing_active
position_hold_state position_hold_enabled position_error_x_m position_error_y_m
position_target_x_m position_target_y_m position_test_active position_test_pattern
position_test_state position_test_leg position_test_legs test_path_elapsed_s
eso_trans_ax_mps2 eso_trans_ay_mps2 eso_tilt_ff_x_deg
eso_tilt_ff_y_deg gps_i_x_deg gps_i_y_deg pitch_target_deg yaw_target_deg
""".split()
PATTERNS = ("forward_2m", "right_2m", "forward_4m", "right_4m",
            "square_2m", "square_4m", "circle_2m", "circle_4m",
            "figure_eight_2m", "figure_eight_4m", "forward_2m_ff", "right_2m_ff")
COLOR = {"pi": "#242629", "pi_eso": "#B0124A", "lqr_eso": "#2F7DC4"}
LABEL = {"pi": "PI", "pi_eso": "PI + ESO", "lqr_eso": "LQR + ESO"}
INNER, OUTER, CONTEXT = "#2F7DC4", "#E58A2B", "#A8A8A8"
MANIFEST, METRICS, CAPTIONS, GROUND_CACHE = [], {}, {}, {}
SOURCE_INDEX = None


def source_index():
    global SOURCE_INDEX
    if SOURCE_INDEX is None:
        cache = ROOT / "logs/analysis/pi_recovery_cache.json"
        SOURCE_INDEX = json.loads(cache.read_bytes()).get("local", {}) if cache.is_file() else {}
    return SOURCE_INDEX


def data_file(run_name, relative):
    row = source_index().get(run_name + "/" + relative)
    path = Path(row["path"]) if row else ROOT / "logs/pi" / run_name / relative
    if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
        raise ValueError(path)
    return path


def provenance(path):
    path = Path(path)
    if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
        raise ValueError(f"Source must be an explicit repository file: {path}")
    relative=str(path.relative_to(ROOT))
    if any(item["path"]==relative for item in MANIFEST):return
    checksum = hashlib.sha256(path.read_bytes()).hexdigest()
    expected = next((r["sha256"] for r in source_index().values() if r["path"] == str(path)), None)
    if expected and checksum != expected:
        raise ValueError(f"Changed acquired source: {path}")
    MANIFEST.append(dict(path=relative, bytes=path.stat().st_size, sha256=checksum))


def blocks(mask):
    ix = np.flatnonzero(mask)
    return [b for b in np.split(ix, np.flatnonzero(np.diff(ix) > 1) + 1) if len(b)]


def rms(x):
    x = np.asarray(x)
    return float(np.sqrt(np.nanmean(x*x))) if x.size and np.isfinite(x).any() else np.nan


def duration(t, mask):
    return float(sum(t[b[-1]]-t[b[0]] for b in blocks(mask) if len(b)>1))


def load(suffix):
    names = {p.name for p in (ROOT / "logs/pi").glob("*_" + suffix)}
    names.update(key.split("/")[0] for key in source_index()
                 if key.endswith("/controller.csv") and key.split("/")[0].endswith("_" + suffix))
    matches = sorted(names)
    if len(matches) != 1:
        raise ValueError((suffix, matches))
    name = matches[0]
    csv_path, manifest = data_file(name, "controller.csv"), data_file(name, "run.txt")
    p = csv_path.parent
    info = dict(line.split(": ", 1) for line in manifest.read_text().splitlines()
                if ": " in line)
    assert info["motors_enabled"] == "true"
    provenance(manifest)
    provenance(csv_path)
    with csv_path.open() as f:
        reader = csv.reader(line for line in f if not line.startswith("#"))
        header = next(reader)
        keys = [k for k in FIELDS if k in header]
        ids = [header.index(k) for k in keys]
        rows, malformed = [], 0
        for row in reader:
            if len(row) != len(header):
                malformed += 1
                continue
            rows.append([row[j] for j in ids])
    arr = np.array(rows, dtype=float)
    c = {k: arr[:, j] for j, k in enumerate(keys)}
    for k in FIELDS:
        c.setdefault(k, np.full(len(arr), np.nan))
    c["flight"] = ((c["armed"] == 1) & (c["offboard"] == 1)
                   & (c["thrust_N"] > 5) & (c["height_m"] > .25))
    c["hold"] = (c["flight"] & (c["altitude_hold_active"] == 1)
                 & (c["landing_active"] != 1) & (c["phase"] != 4)
                 & (c["position_hold_state"] == 3))
    t = c["t_s"]
    good_time = np.r_[True, np.diff(t) > 0]
    if not good_time.all():
        raise ValueError(f"Non-increasing source time in {suffix}")
    # Derivatives are computed within the source run, never after joining windows.
    c["ring_rate"] = np.hypot(np.gradient(c["gimbal_inner_deg"], t),
                              np.gradient(c["gimbal_outer_deg"], t))
    c["body_rate"] = np.hypot(c["rate_x_dps"], c["rate_y_dps"])
    c["xy_error"] = np.hypot(c["position_error_x_m"], c["position_error_y_m"])
    # The applied target changes during ALT STEP while the selected HOLD value does not.
    c["height_error"] = c["height_m"]-c["height_target_m"]
    return dict(suffix=suffix, info=info, c=c, malformed_rows=malformed,
                method=info["attitude_controller"], gains=info["gains"], path=p, run_name=name)


def style():
    for name in ("Arial.ttf", "Arial Bold.ttf"):
        font_manager.fontManager.addfont("/System/Library/Fonts/Supplemental/"+name)
    plt.rcParams.update({"font.family": "Arial", "font.size": 7,
        "font.weight": "bold", "axes.labelweight": "bold", "axes.titleweight": "bold",
        "axes.titlesize": 7, "axes.linewidth": .75, "xtick.direction": "in",
        "ytick.direction": "in", "xtick.major.width": .75, "ytick.major.width": .75,
        "text.color": "black", "axes.labelcolor": "black", "xtick.color": "black",
        "ytick.color": "black", "legend.frameon": False, "legend.fontsize": 6,
        "svg.fonttype": "none", "axes.unicode_minus": True, "savefig.dpi": 300,
        "lines.linewidth": 1.0})


def panel(ax, letter, title):
    ax.text(-.14, 1.10, letter, transform=ax.transAxes, size=8, va="bottom", weight="bold")
    ax.set_title(title, loc="left", pad=9)
    ax.tick_params(length=3, pad=3)


def save(fig, name, caption, bottom=.16):
    fig.subplots_adjust(left=.09, right=.98, top=.86 if fig.get_figheight()<3.2 else .91,
                        bottom=bottom, hspace=.65, wspace=.4)
    for ax in fig.axes:
        for axis,scale in ((ax.xaxis,ax.get_xscale()),(ax.yaxis,ax.get_yscale())):
            if scale != "linear":continue
            if not isinstance(axis.get_major_formatter(),ScalarFormatter):continue
            ticks=axis.get_majorticklocs()
            if len(ticks)<2:continue
            step=float(np.min(np.diff(ticks)))
            digits=next((d for d in range(7) if np.isclose(step,round(step,d),rtol=1e-6,atol=1e-10)),6)
            axis.set_major_formatter(FuncFormatter(lambda x,pos,d=digits: "0" if abs(x)<1e-10 else f"{x:.{d}f}".replace("-","−")))
    for i, line in enumerate(textwrap.wrap(caption, 150)):
        fig.text(.02, .015 + (len(textwrap.wrap(caption,150))-1-i)*.024,
                 line, size=5.8, weight="normal", color="black")
    for extension in ("png", "svg"):
        target = OUT / f"{name}.{extension}"
        if target.is_symlink():
            raise ValueError(target)
        fig.savefig(target, facecolor="white")
    CAPTIONS[name] = caption
    plt.close(fig)


def tests(run):
    c = run["c"]
    # Full active references retained, including transient height/low-thrust interruptions.
    for b in blocks((c["position_test_active"] == 1) & (c["armed"] == 1)):
        if len(b) < 100:
            continue
        idx = int(c["position_test_pattern"][b[0]])
        if 0 <= idx < len(PATTERNS):
            yield PATTERNS[idx], b


def get_test(run, name):
    return next(b for pattern,b in tests(run) if pattern == name)


def plot_square(runs):
    fig=plt.figure(figsize=(7.2,5.0))
    gs=fig.add_gridspec(3,2,width_ratios=(1.03,1))
    left=fig.add_subplot(gs[:,0]);right=[fig.add_subplot(gs[i,1]) for i in range(3)]
    ax=np.array([[left,right[0]],[right[1],right[2]]])
    rows=[];visible_power=[]
    for key in ("20261129_161338", "20261129_163922"):
        r=runs[key];c=r["c"];b=get_test(r,"square_4m");t=c["t_s"][b]-c["t_s"][b[0]]
        x,y=c["position_target_x_m"][b],c["position_target_y_m"][b]
        x0,y0=x[0],y[0];col=COLOR[r["method"]];label=LABEL[r["method"]]
        ax[0,0].plot(y-y0,x-x0,"--",color=CONTEXT,lw=.9)
        ax[0,0].plot(c["y_m"][b]-y0,c["x_m"][b]-x0,color=col,label=label)
        ax[0,1].plot(t,c["xy_error"][b],color=col,label=label)
        ax[1,0].plot(t,c["height_error"][b],color=col)
        dt=float(np.median(np.diff(c["t_s"][b])))
        freq,power=welch(np.gradient(c["gimbal_inner_deg"][b],dt),fs=1/dt,nperseg=1024)
        _,p2=welch(np.gradient(c["gimbal_outer_deg"][b],dt),fs=1/dt,nperseg=1024)
        ax[1,1].loglog(freq[1:],(power+p2)[1:],color=col)
        visible_power.extend((power+p2)[(freq>=.2)&(freq<=20)])
        rows.append(dict(run=key,controller=label,reference_s=float(t[-1]),
            xy_rms_m=rms(c["xy_error"][b]),xy_p95_m=float(np.nanpercentile(c["xy_error"][b],95)),
            height_rms_m=rms(c["height_error"][b]),ring_command_rate_rss_rms_dps=rms(c["ring_rate"][b]),
            body_lateral_rate_rss_rms_dps=rms(c["body_rate"][b])))
    ax[0,0].set_aspect("equal",adjustable="box");ax[0,0].set(xlabel="Right (m)",ylabel="Forward (m)")
    ax[0,0].legend(loc="center",fontsize=6)
    ax[0,1].set(xlabel="Time from reference start (s)",ylabel="XY error (m)")
    ax[1,0].axhline(0,color=CONTEXT,ls="--",lw=.7)
    ax[1,0].set(xlabel="Time from reference start (s)",ylabel="Height error (m)")
    ax[1,1].set(xlabel="Frequency (Hz)",ylabel="Command rate PSD\n((deg/s)²/Hz)",xlim=(.2,20))
    ax[1,1].set_ylim(max(min(visible_power)*.35,1e-8),max(visible_power)*2)
    for a,l,title in zip(ax.flat,"ABCD",("4 m square, one flight per controller","Tracking error","Height tracking","Command activity")):panel(a,l,title)
    METRICS["same_path_square_4m"]=rows
    save(fig,"fig01_square4m_controllers","Team, 2026. Pi controller.csv, 11/29 launches 16:13:38 and 16:39:22, sim_tuned, motor cap 0.90. Dashed: reference. XY/height are PX4 estimates. Different packs and conditions, n=1 flight per controller. Ring angles are commands.")


def spectral_run(run):
    c=run["c"];t=c["t_s"]
    mask=c["hold"] & (c["position_test_active"]==0)
    # Separate command transients from the stationary-spectrum question.
    target=c["altitude_hold_target_m"]
    entries=np.flatnonzero(np.r_[False,c["hold"][1:]&~c["hold"][:-1]])
    changes=np.flatnonzero(np.r_[False,np.abs(np.diff(target))>.05])
    for k in np.unique(np.r_[entries,changes]):
        mask[(t>=t[k])&(t<t[k]+3)]=False
    powers=[];weights=[]
    for b in blocks(mask):
        if t[b[-1]]-t[b[0]]<12 or np.max(np.diff(t[b]))>.05:
            continue
        tt=np.arange(t[b[0]],t[b[-1]],.01)
        signals=[np.interp(tt,t[b],c[k][b]) for k in ("rate_x_dps","rate_y_dps","gimbal_inner_deg","gimbal_outer_deg")]
        signals[2:]=[np.gradient(s,.01) for s in signals[2:]]
        pp=[]
        for s in signals:
            freq,p=welch(s,fs=100,nperseg=1024,detrend="constant")
            pp.append(p)
        powers.append(np.array([pp[0]+pp[1],pp[2]+pp[3]]));weights.append(len(tt))
    if not powers:return None
    power=np.average(powers,axis=0,weights=weights)
    band=(freq>=.5)&(freq<=3)
    return dict(freq=freq,power=power,seconds=sum(weights)/100,
                body_rms=float(np.sqrt(np.trapezoid(power[0,band],freq[band]))),
                ring_rms=float(np.sqrt(np.trapezoid(power[1,band],freq[band]))),
                body_peak_hz=float(freq[band][np.argmax(power[0,band])]),
                ring_peak_hz=float(freq[band][np.argmax(power[1,band])]))


def plot_spectra(runs):
    fig,ax=plt.subplots(2,2,figsize=(7.2,4.8));rows=[];groups={};visible_power=[[],[]]
    for run in runs.values():
        if not run["suffix"].startswith("20261129"):continue
        spec=spectral_run(run)
        if spec:
            groups.setdefault(run["method"],[]).append((run,spec))
            rows.append(dict(run=run["suffix"],controller=run["method"],eligible_s=spec["seconds"],
                             body_rate_rss_0p5_3Hz_dps=spec["body_rms"],ring_command_rate_rss_0p5_3Hz_dps=spec["ring_rms"],
                             body_peak_0p5_3Hz_hz=spec["body_peak_hz"],ring_peak_0p5_3Hz_hz=spec["ring_peak_hz"]))
    for j,method in enumerate(("pi","pi_eso","lqr_eso")):
        vals=groups.get(method,[])
        if not vals:continue
        weight=[s["seconds"] for _,s in vals]
        power=np.average([s["power"] for _,s in vals],axis=0,weights=weight);freq=vals[0][1]["freq"]
        for i in range(2):
            ax[0,i].loglog(freq[1:],power[i,1:],color=COLOR[method],label=LABEL[method])
            visible_power[i].extend(power[i,(freq>=.2)&(freq<=15)])
        for k,(r,s) in enumerate(vals):
            pos=j+(k-(len(vals)-1)/2)*.12
            for i,key in enumerate(("body_rms","ring_rms")):
                ax[1,i].plot(pos,s[key],"o",ms=4,color=COLOR[method])
                ax[1,i].annotate(r["suffix"][-6:-2][:2]+":"+r["suffix"][-4:-2],(pos,s[key]),xytext=(3,3 if k%2==0 else -9),textcoords="offset points",size=5.5,weight="normal")
    for a,y in zip(ax[0],("Lateral body rate PSD\n((deg/s)²/Hz)","Ring command rate PSD\n((deg/s)²/Hz)")):
        a.set(xlabel="Frequency (Hz)",ylabel=y,xlim=(.2,15));a.axvspan(.5,3,color="#F8EDF1",zorder=-5)
    for i in range(2):ax[0,i].set_ylim(max(min(visible_power[i])*.35,1e-8),max(visible_power[i])*2)
    ax[0,0].legend(loc="upper right")
    for a,y in zip(ax[1],("Body rate RMS (deg/s)","Command rate RMS (deg/s)")):
        a.set_xticks(range(3),["PI","PI + ESO","LQR + ESO"]);a.set(ylabel=y,xlim=(-.45,2.5),ylim=(0,None))
        a.set_ylim(0,a.get_ylim()[1]*1.2)
    for a,l,title in zip(ax.flat,"ABCD",("Body motion during position control","Command activity","0.5–3 Hz, each point is one run","0.5–3 Hz, each point is one run")):panel(a,l,title)
    METRICS["controller_spectra"]=rows
    save(fig,"fig02_controller_spectra","Team, 2026. Eligible 11/29 Pi sim_tuned launches. ALT+GPS, thrust >5 N, estimated height >0.25 m, no path/LAND. First 3 s after ALT entry or target changes omitted. Windows >=12 s, 100 Hz resampling, Welch 10.24 s, 50% overlap. Two-axis PSDs summed. Observational flights.")


def first_common_hover(r):
    c=r["c"];t=c["t_s"]
    mask=c["hold"]&(c["position_test_active"]==0)&np.isclose(c["altitude_hold_target_m"],.8)
    for b in blocks(mask):
        start=t[b[0]]+2
        if t[b[-1]]-start>=12:
            return b[(t[b]>=start)&(t[b]<start+12)]
    raise ValueError("No eligible first 12 s hover in "+r["suffix"])


def plot_pi_eso(runs):
    fig,ax=plt.subplots(3,2,figsize=(7.2,5.4));rows=[]
    for j,key in enumerate(("20261204_170828","20261204_172811")):
        r=runs[key];c=r["c"];b=first_common_hover(r);tt=c["t_s"][b]-c["t_s"][b[0]]
        ax[0,j].plot(tt,c["rate_x_dps"][b],color=INNER,label="Body x")
        ax[0,j].plot(tt,c["rate_y_dps"][b],color=OUTER,label="Body y")
        ax[1,j].plot(tt,c["gimbal_inner_deg"][b],color=INNER,label="Inner command")
        ax[1,j].plot(tt,c["gimbal_outer_deg"][b],color=OUTER,label="Outer command")
        ax[2,j].plot(tt,c["xy_error"][b],color=COLOR[r["method"]])
        row=dict(run=key,window_start_s=float(c["t_s"][b[0]]),window_end_s=float(c["t_s"][b[-1]]),
                 body_rate_rss_rms_dps=rms(c["body_rate"][b]),ring_command_rate_rss_rms_dps=rms(c["ring_rate"][b]),
                 xy_rms_m=rms(c["xy_error"][b]),height_rms_m=rms(c["height_error"][b]))
        rows.append(row)
        ax[0,j].text(.98,.93,"RMS %.2f°/s"%row["body_rate_rss_rms_dps"],transform=ax[0,j].transAxes,ha="right",va="top",size=6)
        ax[1,j].text(.98,.93,"Rate RMS %.1f°/s"%row["ring_command_rate_rss_rms_dps"],transform=ax[1,j].transAxes,ha="right",va="top",size=6)
    for i in range(3):
        ymin=min(a.get_ylim()[0] for a in ax[i]);ymax=max(a.get_ylim()[1] for a in ax[i])
        for a in ax[i]:a.set_ylim(ymin,ymax);a.set_xlim(0,12)
    for a in ax[0]:a.legend(loc="lower left",ncol=2)
    ax[1,0].legend(loc="lower left",ncol=2)
    for a in ax[2]:a.set_xlabel("Time in selected ALT-control window (s)")
    for a,y in zip(ax[:,0],("Body rate (deg/s)","Ring command (deg)","Estimated XY error (m)")):a.set_ylabel(y)
    for a,l,title in zip(ax.flat,"ABCDEF",("PI, 12/04 17:08 launch","PI + ESO, 12/04 17:28 launch","Gimbal commands","Gimbal commands","Position error","Position error")):panel(a,l,title)
    METRICS["dec04_first_12s_hover"]=rows
    save(fig,"fig03_pi_vs_eso_hover","Team, 2026. Pi controller.csv, 12/04 17:08:28 and 17:28:11, fast_plus. First 12 s of continuous 0.8 m ALT+GPS control after a 2 s entry exclusion, no path/LAND. Selection does not filter tracking error or tilt. Same axes. Different packs, one window per controller.",bottom=.14)


def plot_paths(runs):
    fig,ax=plt.subplots(2,2,figsize=(7.2,5.0));rows=[]
    selections=(("20261129_154317","circle_2m"),("20261129_160839","figure_eight_2m"),
                ("20261204_172811","forward_2m_ff"),("20261204_172811","right_2m_ff"))
    for a,letter,(key,name) in zip(ax.flat,"ABCD",selections):
        r=runs[key];c=r["c"];b=get_test(r,name)
        x0,y0=c["position_target_x_m"][b[0]],c["position_target_y_m"][b[0]]
        a.plot(c["position_target_y_m"][b]-y0,c["position_target_x_m"][b]-x0,"--",color=CONTEXT,label="Reference")
        a.plot(c["y_m"][b]-y0,c["x_m"][b]-x0,color=COLOR[r["method"]],label=LABEL[r["method"]])
        a.plot(0,0,"o",color="black",ms=3);a.set_aspect("equal",adjustable="box")
        if name=="forward_2m_ff":a.set_xlim(-1.3,1.3);a.set_ylim(-.4,2.2)
        elif name=="right_2m_ff":a.set_xlim(-2.2,.4);a.set_ylim(-1.3,1.3)
        a.set(xlabel="Right (m)",ylabel="Forward (m)")
        score=rms(c["xy_error"][b]);a.text(.98,.05,"XY RMS %.2f m"%score,ha="right",transform=a.transAxes,size=6,
                                                   bbox=dict(facecolor="white",edgecolor="none",alpha=.9,pad=1))
        panel(a,letter,name.replace("_"," ")+"   "+key[4:6]+"/"+key[6:8])
        a.legend(loc="upper left",fontsize=5.8)
        rows.append(dict(run=key,pattern=name,xy_rms_m=score,duration_s=float(c["t_s"][b[-1]]-c["t_s"][b[0]])))
    METRICS["completed_path_examples"]=rows
    save(fig,"fig04_actual_flight_paths","Team, 2026. Pi controller.csv: 11/29 launches 15:43:17 (circle), 16:08:39 (figure eight), 12/04 17:28:11 (FF returns). Complete active-reference intervals. Positions are GNSS-aided PX4 estimates. These paths differ, and do not establish a feedforward benefit without a matched OFF/ON trial.")


def plot_height(runs):
    fig,ax=plt.subplots(2,2,figsize=(7.2,4.9));rows=[]
    for key in ("20261129_164615","20261129_164814","20261129_163922"):
        r=runs[key];c=r["c"];t=c["t_s"]
        hold=c["hold"]
        change=np.flatnonzero(hold[1:]&hold[:-1]&np.isclose(c["altitude_hold_target_m"][1:],1.0)&np.isclose(c["altitude_hold_target_m"][:-1],.6))+1
        if not len(change):continue
        k=change[0];end=k
        while end+1<len(t) and hold[end+1] and np.isclose(c["altitude_hold_target_m"][end+1],1.):end+=1
        b=np.arange(max(0,k-100),min(end+1,np.searchsorted(t,t[k]+4)))
        col=COLOR[r["method"]];tt=t[b]-t[k]
        ax[0,0].plot(tt,c["height_m"][b],color=col,label=LABEL[r["method"]])
        ax[0,1].plot(tt,c["climb_mps"][b],color=col)
        ax[1,0].plot(tt,np.maximum(c["motor_a"][b],c["motor_b"][b]),color=col)
        rows.append(dict(run=key,step="0.6 to 1.0 m",pre_height_m=float(c["height_m"][k]),window_s=float(t[b[-1]]-t[k])))
    ax[0,0].plot([-1,0,0,4],[.6,.6,1,1],"--",color=CONTEXT,label="Reference")
    ax[0,0].set(ylabel="Estimated height (m)",ylim=(.5,1.1));ax[0,0].legend(loc="lower right",fontsize=5.8)
    ax[0,1].set_ylabel("Estimated climb (m/s)")
    ax[1,0].set_ylabel("max(u_A, u_B)")
    for a in (ax[0,0],ax[0,1],ax[1,0]):a.set_xlim(-1,4);a.set_xlabel("Time from target change (s)")
    # Independent illustration of estimation-reference drift while armed at idle.
    ground=load_ground("20261129_154738")
    b=np.flatnonzero(ground["armed"])
    first=b[0];pre=b[(ground["t"][b]<=ground["t"][first]+10)&(ground["throttle"][b]<=.05)]
    ax[1,1].plot(ground["t"][pre]-ground["t"][first],ground["height"][pre]-ground["height"][first],color=COLOR["pi"],label="PX4 relative height")
    ax[1,1].set(xlabel="Time from ARM at idle (s)",ylabel="Height-estimate change (m)")
    ax[1,1].legend(loc="upper left",fontsize=5.7)
    for a,l,title in zip(ax.flat,"ABCD",("0.6 to 1.0 m, 11/29 flights","Vertical response","Motor commands","Armed-idle reference drift, 15:47")):panel(a,l,title)
    METRICS["altitude_step_examples"]=rows
    METRICS["nov29_1547_idle_estimate_change_m"]=float(ground["height"][pre[-1]]-ground["height"][first])
    save(fig,"fig05_altitude_response_and_reference","Team, 2026. Pi CSV, 11/29 launches 16:39:22, 16:46:15, 16:48:14, sim_tuned, cap 0.90; same requested step, unmatched initial conditions/packs. Panel D: ground record 15:47:38, armed idle before throttle movement. Height is an estimator output, with no independent clearance reference.")


def arm_blocks(c):
    # A temporary exit from Offboard is not another physical ARM interval.
    return blocks(c["armed"]==1)


def plot_eso(runs):
    r=runs["20261204_172811"];c=r["c"];b=arm_blocks(c)[0];t=c["t_s"][b]-c["t_s"][b[0]]
    land=c["landing_active"][b]==1;lt=t[np.flatnonzero(land)[0]]
    fig,ax=plt.subplots(2,2,figsize=(7.2,4.9))
    ax[0,0].plot(t,c["position_error_x_m"][b],color=INNER,label="x")
    ax[0,0].plot(t,c["position_error_y_m"][b],color=OUTER,label="y")
    ax[0,0].set_ylabel("Estimated position error (m)");ax[0,0].legend(loc="lower left")
    ax[0,1].plot(t,c["eso_tilt_ff_x_deg"][b],color=COLOR["pi_eso"],label="ESO x compensation")
    ax[0,1].plot(t,c["gps_i_x_deg"][b],color=INNER,label="GPS x integral")
    ax[0,1].axhline(5,color=CONTEXT,ls="--",lw=.7);ax[0,1].set_ylabel("World-x tilt contribution (deg)")
    ax[0,1].legend(loc="lower left",fontsize=5.8)
    ax[1,0].plot(t,c["eso_trans_ax_mps2"][b],color=INNER,label="ESO d_x")
    ax[1,0].plot(t,c["eso_trans_ay_mps2"][b],color=OUTER,label="ESO d_y")
    ax[1,0].set_ylabel("Estimated acceleration residual (m/s²)");ax[1,0].legend(loc="lower left")
    ax[1,1].plot(t,c["gimbal_inner_deg"][b],color=INNER,label="Inner command")
    ax[1,1].plot(t,c["yaw_deg"][b],color=OUTER,label="Body-y tilt")
    ax[1,1].set_ylabel("Angle (deg)");ax[1,1].legend(loc="lower left")
    for a in ax.flat:
        a.axvspan(lt,min(lt+12,t[-1]),color="#F6E1E9",zorder=-3)
        a.axvline(lt,color="black",ls=":",lw=.7);a.set_xlim(0,min(178,t[-1]));a.set_xlabel("Time from ARM (s)")
    ax[0,0].text(lt-2,ax[0,0].get_ylim()[1]-.2,"LAND",ha="right",va="top",size=6)
    for a,l,title in zip(ax.flat,"ABCD",("Position drift during LAND","Opposing compensation terms","What the horizontal ESO estimated","Commanded ring and measured body tilt")):panel(a,l,title)
    hover=c["hold"][b]&(c["position_test_active"][b]==0)
    METRICS["eso_dec04_first_arm"]={"land_from_arm_s":float(lt),
        "hover_ff_x_median_deg":float(np.nanmedian(c["eso_tilt_ff_x_deg"][b][hover])),
        "land_ff_x_min_deg":float(np.nanmin(c["eso_tilt_ff_x_deg"][b][land])),
        "gps_i_x_max_deg":float(np.nanmax(c["gps_i_x_deg"][b])),
        "land_max_xy_m":float(np.nanmax(c["xy_error"][b][land]))}
    save(fig,"fig06_eso_position_conflict","Team, 2026. Pi controller.csv, 12/04 launch 17:28:11, first arm. Shading: LAND. Raw logged ESO/GPS terms, no replay or modified-controller prediction. The opposing terms are observed. Ring, IMU, thrust calibration and wind contributions cannot be separately identified from these signals.")


def plot_trim(runs):
    fig,ax=plt.subplots(1,3,figsize=(7.2,3.0));rows=[]
    for j,key in enumerate(("20261203_184256","20261204_172811")):
        r=runs[key];c=r["c"];t=c["t_s"];eligible=c["hold"]&(c["position_test_active"]==0)
        for b in blocks(eligible):
            for start in np.arange(t[b[0]]+2,t[b[-1]]-9.99,10):
                w=b[(t[b]>=start)&(t[b]<start+10)]
                if len(w)<800:continue
                vals=[float(np.nanmedian(c[k][w])) for k in ("gimbal_inner_deg","gimbal_outer_deg","eso_trans_ax_mps2","eso_trans_ay_mps2")]
                row=dict(run=key,start_s=float(start),inner_command_deg=vals[0],outer_command_deg=vals[1],eso_dx_mps2=vals[2],eso_dy_mps2=vals[3])
                rows.append(row)
                col=COLOR["pi_eso"] if j else "#242629"
                ax[0].plot(j,vals[0],"o",color=col,ms=4)
                ax[1].plot(vals[0],math.hypot(vals[2],vals[3]),"o",color=col,ms=4)
                ax[2].plot(vals[2],vals[3],"o",color=col,ms=4)
        for a in ax:a.plot([],[],"o",color=COLOR["pi_eso"] if j else "#242629",label="12/04" if j else "12/03")
    ax[0].set_xticks([0,1],["12/03","12/04"]);ax[0].set(xlim=(-.5,1.5),ylabel="Inner command (deg)")
    ax[1].set(xlabel="Inner command (deg)",ylabel="Horizontal ESO magnitude (m/s²)")
    ax[2].set(xlabel="ESO d_x (m/s²)",ylabel="ESO d_y (m/s²)");ax[2].legend(loc="best")
    for a,l,title in zip(ax,"ABC",("Hover trim changed","Model residual and trim","Horizontal residual vector")):panel(a,l,title)
    METRICS["trim_ten_second_blocks"]=rows
    save(fig,"fig07_trim_and_model_residual","Team, 2026. Pi CSV, launches 12/03 18:42:56 and 12/04 17:28:11, PI+ESO fast_plus. Each dot: non-overlapping 10 s ALT+GPS hover bin, paths/LAND excluded, first 2 s omitted. Dots within a flight are correlated. Commands and ESO residuals do not measure actual ring angle or uniquely identify hardware damage.",bottom=.24)


def load_ground(stamp):
    if stamp in GROUND_CACHE:return GROUND_CACHE[stamp]
    path=ROOT/"logs/ground"/(stamp+"_flight")/"telemetry.jsonl"
    provenance(path)
    fields={k:[] for k in ("t","vehicle_time","armed","throttle","height","target","climb","tilt","body_y","inner","xy","motor","thrust","alt","land","hold","battery")}
    with path.open() as f:
        for line in f:
            try:r=json.loads(line)
            except ValueError:continue
            if r.get("src")!="pi" or not r.get("ctl") or not r.get("ap"):continue
            c,a=r["ctl"],r["ap"]
            def val(d,k):
                v=d.get(k);return float(v) if isinstance(v,(int,float)) else np.nan
            cmd=r.get("cmd",{})
            xy=math.hypot(val(c,"position_error_x_m"),val(c,"position_error_y_m"))
            values=dict(t=r["t"],vehicle_time=val(r,"t_vehicle"),armed=bool(a.get("armed")),throttle=val(a,"throttle"),height=val(c,"height"),
                target=val(c,"altitude_hold_target_m"),climb=val(c,"climb"),tilt=val(c,"tilt"),
                body_y=(c.get("att") or [np.nan]*3)[1],inner=val(cmd,"inner"),xy=xy,
                motor=max(val(cmd,"motor_a"),val(cmd,"motor_b")),thrust=val(c,"thrust"),alt=bool(c.get("altitude_hold_active")),
                land=bool(c.get("landing_active")),hold=bool(c.get("position_hold_enabled")),battery=val(a,"battery_v"))
            for k in fields:fields[k].append(values[k])
    GROUND_CACHE[stamp]={k:np.array(v) for k,v in fields.items()}
    return GROUND_CACHE[stamp]


def plot_crash():
    c=load_ground("20261204_173418");first=np.flatnonzero(c["armed"])[0];t=c["t"]-c["t"][first]
    b=(t>=0)&(t<=14);fig,ax=plt.subplots(2,2,figsize=(7.2,4.6))
    ax[0,0].plot(t[b],c["tilt"][b],color=COLOR["pi_eso"]);ax[0,0].set_ylabel("Body tilt from vertical (deg)")
    ax[0,1].plot(t[b],c["inner"][b],color=INNER);ax[0,1].axhline(-15.13,color=CONTEXT,ls="--",lw=.7)
    ax[0,1].set_ylabel("Inner command (deg)")
    ax[1,0].plot(t[b],c["xy"][b],color=COLOR["pi_eso"]);ax[1,0].set_ylabel("Estimated XY error (m)")
    ax[1,1].plot(t[b],c["motor"][b],color=COLOR["pi_eso"],label="max(u_A, u_B)")
    ax[1,1].plot(t[b],c["throttle"][b],color="black",label="Throttle")
    ax[1,1].set_ylabel("Normalized command");ax[1,1].legend(loc="upper left")
    first_land=np.flatnonzero(c["land"] & b);lt=t[first_land[0]]
    for a in ax.flat:a.axvline(lt,color="black",ls=":",lw=.7);a.set_xlim(0,14);a.set_xlabel("Time from ARM (s)")
    for a,l,title in zip(ax.flat,"ABCD",("Loss of lateral attitude control","Command saturation","Runaway estimated displacement","Motor demand and pilot input")):panel(a,l,title)
    last=np.flatnonzero(c["armed"])[-1];end=t[last]
    for a in ax.flat:a.axvline(end,color=CONTEXT,ls="--",lw=.7)
    ax[0,0].text(end-.2,40,"Disarm",ha="right",size=6)
    METRICS["dec04_crash_ground"]={"max_xy_error_m":float(np.nanmax(c["xy"][b])),
        "max_tilt_while_reported_armed_deg":float(np.nanmax(c["tilt"][c["armed"]])),
        "last_armed_from_arm_s":float(end),"land_from_arm_s":float(lt)}
    save(fig,"fig08_dec04_crash","Team, 2026. Ground telemetry 12/04 17:34:18, approximately 20 Hz Pi snapshots. Dotted: automatic LAND. Ring is commanded angle, XY a PX4 estimate. Native ULog recovered Dec 9 (see native companion figure); the Pi CSV/rosbag end before this flight. ESO's exact contribution in the final flight remains unrecorded.")


def plot_latest():
    fig,ax=plt.subplots(2,4,figsize=(7.2,3.8));rows=[];height_range=[]
    for j,stamp in enumerate(("20261205_010449","20261205_011650","20261205_011822","20261205_011929")):
        c=load_ground(stamp);first=np.flatnonzero(c["armed"])[0];t=c["t"]-c["t"][first]
        b=c["armed"]&(t>=0);hold=b&c["alt"]
        height_range.extend(c["height"][b]);height_range.extend(c["target"][hold])
        ax[0,j].plot(t[b],c["height"][b],color=INNER,label="Estimate")
        ax[0,j].plot(t[b],np.where(c["alt"][b],c["target"][b],np.nan),"--",color=CONTEXT,label="Target")
        ax[1,j].plot(t[b],c["xy"][b],color=COLOR["pi"])
        for a in ax[:,j]:a.set_xlim(0,max(t[b]));a.set_xlabel("Time from ARM (s)")
        panel(ax[0,j],"ABCD"[j],stamp[-6:-4]+":"+stamp[-4:-2]+":"+stamp[-2:])
        panel(ax[1,j],"EFGH"[j],"Position error")
        row=dict(record=stamp,armed_s=float(max(t[b])),altitude_active_s=duration(c["t"],hold),
                 height_tracking_rms_all_active_m=rms((c["height"]-c["target"])[hold]),
                 max_armed_xy_m=float(np.nanmax(c["xy"][b])),max_requested_altitude_m=float(np.nanmax(c["target"][hold])))
        rows.append(row)
    ymin=math.floor((float(np.nanmin(height_range))-.1)*2)/2
    ymax=math.ceil((float(np.nanmax(height_range))+.1)*2)/2
    for a in ax[0]:a.set_ylim(ymin,ymax)
    for a in ax[1]:a.set_ylim(0,max(1,a.get_ylim()[1]))
    ax[0,0].set_ylabel("Estimated height (m)");ax[1,0].set_ylabel("Estimated XY error (m)")
    ax[0,0].legend(loc="upper left",fontsize=5)
    METRICS["dec05_ground_context"]=rows
    save(fig,"fig09_latest_ground_records","Team, 2026. Ground records Dec 5 01:04/01:16/01:18/01:19, Pi snapshots. All four armed records shown, not selected by outcome. Recovered manifests identify PI fast_plus, deployed Dec 4 23:16; Pi CSV/bags and native ULogs are now available. Different inputs/initial states. Estimated height is not independent physical clearance.",bottom=.22)


def plot_whole_intervals(runs):
    fig,ax=plt.subplots(2,3,figsize=(7.2,4.9));rows=[]
    for run in runs.values():
        day=run["suffix"][:8]
        if day not in ("20261129","20261204"):continue
        c=run["c"];t=c["t_s"]
        for b in arm_blocks(c):
            m=c["hold"][b]
            seconds=duration(t[b],m)
            if seconds<8:continue
            w=b[m]
            rows.append(dict(run=run["suffix"],arm_start_s=float(t[b[0]]),controller=run["method"],
                altitude_gps_active_s=seconds,ring_command_rate_rss_rms_dps=rms(c["ring_rate"][w]),
                body_lateral_rate_rss_rms_dps=rms(c["body_rate"][w]),height_tracking_rms_m=rms(c["height_error"][w])))
    metric_keys=("ring_command_rate_rss_rms_dps","body_lateral_rate_rss_rms_dps","height_tracking_rms_m")
    for i,day in enumerate(("20261129","20261204")):
        for j,method in enumerate(("pi","pi_eso","lqr_eso")):
            selected=[r for r in rows if r["run"].startswith(day) and r["controller"]==method]
            for k,r in enumerate(selected):
                x=j+(k-(len(selected)-1)/2)*.10
                for col,key in enumerate(metric_keys):ax[i,col].plot(x,r[key],"o",ms=4,color=COLOR[method])
            for col in range(3):
                if selected:
                    yy=max(r[metric_keys[col]] for r in selected)
                    ax[i,col].annotate("n="+str(len(selected)),(j,yy),xytext=(0,7),textcoords="offset points",ha="center",size=6)
        for a in ax[i]:a.set_xticks(range(3),["PI","PI + ESO","LQR + ESO"]);a.set_xlim(-.4,2.4)
    for j,y in enumerate(("Command rate RMS (deg/s)","Lateral body rate RMS (deg/s)","Height tracking RMS (m)")):
        ymax=max(a.get_ylim()[1] for a in ax[:,j])*1.18
        for a in ax[:,j]:a.set_ylim(0,ymax);a.set_ylabel(y)
    for a,l,title in zip(ax.flat,"ABCDEF",("11/29 command activity","11/29 body motion","11/29 estimated height","12/04 command activity","12/04 body motion","12/04 estimated height")):panel(a,l,title)
    METRICS["whole_altitude_position_intervals"]=rows
    save(fig,"fig10_all_eligible_flight_intervals","Team, 2026. All 11/29 and 12/04 Pi ARM intervals with >=8 s airborne ALT+GPS, excluding LAND. All qualifying samples retained, including paths and transients. One dot per arm. Derivatives use source time. Same profiles within each day, different packs/maneuvers. No eligible 12/04 LQR flight. Command motion is not measured ring motion.")


def settled_height(c,b):
    t=c["t_s"];mask=np.zeros(len(t),bool);count=0
    for h in blocks(c["hold"][b]):
        ix=b[h]
        splits=np.flatnonzero(np.abs(np.diff(c["altitude_hold_target_m"][ix]))>.05)+1
        for w in np.split(ix,splits):
            if t[w[-1]]-t[w[0]]>=8:
                mask[w[t[w]>=t[w[0]]+4]]=True;count+=1
    return dict(settled_target_segments=count,settled_target_s=duration(t,mask),
                settled_height_rms_m=rms(c["height_error"][mask]))


def record_census(runs):
    rows=[]
    for folder in sorted((ROOT/"logs/ground").glob("2026*_flight")):
        stamp=folder.name[:15]
        if not "20261118"<=stamp[:8]<= "20261208":continue
        c=load_ground(stamp);armed=np.flatnonzero(c["armed"])
        if not len(armed):continue
        events=(folder/"events.txt").read_text();provenance(folder/"events.txt")
        candidates=[r for key,r in runs.items() if key[:8]==stamp[:8] and key<=stamp]
        r=max(candidates,key=lambda r:r["suffix"]) if candidates else None
        row=dict(record=stamp,controller=r["method"] if r else "unknown",gains=r["gains"] if r else None,
            launch=r["suffix"] if r else None,ground_armed_span_s=float(c["t"][armed[-1]]-c["t"][armed[0]]),
            accepted_tests=[line for line in events.splitlines() if ": accepted" in line and any(s in line for s in ("GPS TEST","ALT HOLD on","ALT HOLD target","LAND on"))])
        if stamp in ("20261204_170213","20261204_170348","20261204_170530"):
            row.update(controller="pi",gains="fast_plus",excluded="motor-disabled bench preset")
        elif np.nanmax(c["thrust"][armed])<=5:
            row["excluded"]="no controlled-thrust interval"
        elif r:
            pairs=[(abs(float(r["c"]["stamp_s"][b[0]]-c["vehicle_time"][armed[0]])),b) for b in arm_blocks(r["c"])]
            offset,b=min(pairs,key=lambda pair:pair[0]);row["arm_source_match_offset_s"]=offset
            if offset<2:
                cc=r["c"];w=b[cc["hold"][b]]
                row.update(csv_arm_start_s=float(cc["t_s"][b[0]]),
                    csv_covers_ground_end=bool(cc["stamp_s"][b[-1]]>=c["vehicle_time"][armed[-1]]-.2),
                    altitude_gps_s=duration(cc["t_s"][b],cc["hold"][b]),
                    ring_command_rate_rss_rms_dps=rms(cc["ring_rate"][w]),
                    body_lateral_rate_rss_rms_dps=rms(cc["body_rate"][w]),
                    xy_tracking_rms_m=rms(cc["xy_error"][w]),
                    height_tracking_all_active_rms_m=rms(cc["height_error"][w]),
                    **settled_height(cc,b))
            else:row["controller_identity_note"]="Expected launch only; this ARM missing from its CSV"
        rows.append(row)
    METRICS["controller_record_census"]=rows


def plot_step_repeatability(runs):
    fig,ax=plt.subplots(2,3,figsize=(7.2,4.7));rows=[]
    for r in runs.values():
        if not r["suffix"].startswith("20261129"):continue
        c=r["c"];t=c["t_s"];target=c["altitude_hold_target_m"];active=c["hold"]
        changes=np.flatnonzero(active[1:]&active[:-1]&(np.diff(target)>=.299)&(np.diff(target)<=.501))+1
        for k in changes:
            pre=np.flatnonzero((t>=t[k]-.5)&(t<t[k]))
            if not len(pre) or not active[pre].all():continue
            if np.max(np.abs(c["height_m"][pre]-target[k-1]))>.07 or np.max(np.abs(c["climb_mps"][pre]))>.10:continue
            end=k
            while end+1<len(t) and active[end+1] and np.isclose(target[end+1],target[k]):end+=1
            if t[end]-t[k]<3:continue
            b=np.arange(pre[0],min(end+1,np.searchsorted(t,t[k]+4)))
            d=float(target[k]-target[k-1]);method=r["method"];j=("pi","pi_eso","lqr_eso").index(method)
            tt=t[b]-t[k];progress=(c["height_m"][b]-target[k-1])/d
            ax[0,j].plot(tt,c["climb_mps"][b],color=COLOR[method],alpha=.7,lw=.85)
            ax[1,j].plot(tt,progress,color=COLOR[method],alpha=.7,lw=.85)
            rows.append(dict(run=r["suffix"],controller=method,command_s=float(t[k]),step_m=d,
                             initial_height_m=float(c["height_m"][k]),initial_climb_mps=float(c["climb_mps"][k]),
                             peak_climb_mps=float(np.max(c["climb_mps"][b]))))
    for j,method in enumerate(("pi","pi_eso","lqr_eso")):
        selected=[r for r in rows if r["controller"]==method]
        ax[0,j].axhline(.25,color=CONTEXT,ls="--",lw=.7);ax[1,j].axhline(1,color=CONTEXT,ls="--",lw=.7)
        ax[0,j].text(.97,.06,f"{len(selected)} step"+("s" if len(selected)!=1 else ""),transform=ax[0,j].transAxes,ha="right",size=6)
        for a in ax[:,j]:a.set_xlim(-.5,4);a.set_xlabel("Time from upward command (s)")
        ax[0,j].set_ylim(-.05,.35);ax[1,j].set_ylim(-.25,1.3)
        panel(ax[0,j],"ABC"[j],LABEL[method]);panel(ax[1,j],"DEF"[j],"Normalized height change")
    ax[0,0].set_ylabel("Climb rate (m/s)");ax[1,0].set_ylabel("Change / commanded step")
    METRICS["qualified_upward_steps_nov29"]=rows
    save(fig,"fig11_within_controller_step_responses","Team, 2026. All qualifying 11/29 +0.30 to +0.50 m ALT+GPS steps, sim_tuned, cap 0.90. Prior 0.5 s: height error <=0.07 m, |climb| <=0.10 m/s, active control. >=3 s before next command. Each curve is one step, not an independent flight. Dashed 0.25 m/s is the configured climb limit. Unequal amplitudes prevent a clean rise-time ranking.")


def plot_land_consistency(runs):
    fig,ax=plt.subplots(2,3,figsize=(7.2,4.8));rows=[]
    for r in runs.values():
        day=r["suffix"][:8]
        if day not in ("20261129","20261204"):continue
        c=r["c"];t=c["t_s"];i=0 if day=="20261129" else 1;j=("pi","pi_eso","lqr_eso").index(r["method"])
        for b in blocks((c["landing_active"]==1)&(c["armed"]==1)):
            if t[b[-1]]-t[b[0]]<1 or c["height_m"][b[0]]<=.25:continue
            tt=t[b]-t[b[0]];d=np.hypot(c["position_error_x_m"][b]-c["position_error_x_m"][b[0]],c["position_error_y_m"][b]-c["position_error_y_m"][b[0]])
            visible=tt<=8
            ax[i,j].plot(tt[visible],d[visible],color=COLOR[r["method"]],alpha=.8,lw=.9)
            ax[i,j].plot(tt[visible][-1],d[visible][-1],"o",ms=2.5,color=COLOR[r["method"]])
            rows.append(dict(run=r["suffix"],controller=r["method"],land_start_s=float(t[b[0]]),
                observed_s=float(tt[-1]),displacement_at_3s_m=float(np.interp(3,tt,d)) if tt[-1]>=3 else None,
                max_displacement_first_8s_m=float(np.nanmax(d[visible])),
                censored_before_8s=bool(tt[-1]<8)))
    for i,day in enumerate(("11/29","12/04")):
        for j,method in enumerate(("pi","pi_eso","lqr_eso")):
            a=ax[i,j];a.set(xlim=(0,8),ylim=(0,9),xlabel="Time from LAND entry (s)")
            panel(a,"ABCDEF"[i*3+j],day+" "+LABEL[method])
            if not any(r["controller"]==method and r["run"].startswith("20261129" if i==0 else "20261204") for r in rows):
                a.text(.5,.5,"No recorded flight",transform=a.transAxes,ha="center",size=6)
        ax[i,0].set_ylabel("Est. XY motion since LAND (m)")
    METRICS["land_episode_consistency"]=rows
    save(fig,"fig12_landing_consistency","Team, 2026. All located 11/29 and 12/04 Pi LAND episodes >=1 s entering above estimated 0.25 m. GPS-error vector change, first 8 s, no extrapolation. Dots mark plotted endpoints; curves shorter than 8 s end at release/disarm. Episodes share flights. Regimes differ between dates. Final 17:34 Pi segment missing.")


def time_rms(t, signal):
    """Observed-time RMS: do not bridge source gaps above 50 ms."""
    y=np.asarray(signal);dt=np.diff(t)
    valid=(dt<=.05)&np.isfinite(y[:-1])&np.isfinite(y[1:])
    return float(np.sqrt(np.sum(.5*(y[:-1]**2+y[1:]**2)[valid]*dt[valid])/np.sum(dt[valid]))) if valid.any() else np.nan


def interpolate_observed(grid, t, signal):
    """Interpolate only within source brackets no longer than 50 ms."""
    upper=np.clip(np.searchsorted(t,grid),1,len(t)-1)
    covered=(grid>=t[0])&(grid<=t[-1])&((t[upper]-t[upper-1])<=.05)
    # Preserve exact source observations adjacent to a gap.
    exact=np.isclose(grid,t[upper],rtol=0,atol=1e-8)|np.isclose(grid,t[upper-1],rtol=0,atol=1e-8)
    out=np.interp(grid,t,signal);out[~(covered|exact)]=np.nan
    return out


def height_events(runs):
    """All applied-height changes in active ALT control, independent of the response."""
    for run in runs.values():
        c=run["c"];t=c["t_s"];target=c["height_target_m"]
        active=((c["altitude_hold_active"]==1)&(c["landing_active"]!=1)
                &(c["armed"]==1)&(c["offboard"]==1))
        for k in np.flatnonzero(active[1:]&active[:-1]&(np.abs(np.diff(target))>.05))+1:
            end=k
            while end+1<len(t) and active[end+1] and np.isclose(target[end+1],target[k]):end+=1
            b=np.arange(k,end+1)
            if end+1==len(t):reason="recording ends"
            elif c["armed"][end+1]!=1:reason="disarmed"
            elif c["offboard"][end+1]!=1:reason="Offboard lost"
            elif c["landing_active"][end+1]==1:reason="LAND"
            elif not active[end+1]:reason="ALT released"
            else:reason="next height command"
            row=dict(kind="height_step",run=run["suffix"],controller=run["method"],
                gains=run["gains"],motor_limit=run["info"]["motor_limit"],
                entry_t_s=float(t[k]),observed_s=float(t[end]-t[k]),
                from_m=float(target[k-1]),to_m=float(target[k]),
                initial_height_m=float(c["height_m"][k]),initial_climb_mps=float(c["climb_mps"][k]),
                initial_error_to_old_target_m=float(c["height_m"][k]-target[k-1]),
                simultaneous_path_first_3s=bool(c["position_test_active"][b[t[b]-t[k]<=3]].any()),end_reason=reason)
            if t[end]-t[k]>=3:
                bracket=b[:min(len(b),np.searchsorted(t[b],t[k]+3,side="right")+1)]
                gap=float(np.max(np.diff(t[bracket])))
                row["max_source_gap_first_3s_s"]=gap
                if gap>.05:
                    row["fixed_3s_unscored_reason"]="source gap exceeds 50 ms; no interpolation across it"
                    yield run,k,b,row
                    continue
                tt=np.linspace(0,3,301)
                hh=np.interp(t[k]+tt,t[b],c["height_m"][b])
                vv=np.interp(t[k]+tt,t[b],c["climb_mps"][b])
                row.update(fixed_3s_height_rms_m=time_rms(tt,hh-target[k]),
                           error_at_3s_m=float(hh[-1]-target[k]),
                           peak_abs_climb_first_3s_mps=float(np.max(np.abs(vv))))
            yield run,k,b,row


def plot_matched_height_tests(runs):
    pairs=((.6,1.0),(1.0,1.5),(1.5,1.0))
    fig,ax=plt.subplots(3,2,figsize=(7.2,6.2));rows=[]
    for run,k,b,row in height_events(runs):
        if not run["suffix"].startswith("20261129"):continue
        matches=[i for i,(a,z) in enumerate(pairs) if np.isclose(row["from_m"],a) and np.isclose(row["to_m"],z)]
        if not matches:continue
        i=matches[0];c=run["c"];t=c["t_s"];tt=t[b]-t[k]
        show=tt<=3;method=run["method"]
        ax[i,0].plot(tt[show],c["height_m"][b][show],color=COLOR[method],label=LABEL[method])
        ax[i,1].plot(tt[show],c["climb_mps"][b][show],color=COLOR[method],label=LABEL[method])
        if row.get("fixed_3s_unscored_reason"):
            ax[i,0].plot(tt[show][-1],c["height_m"][b][show][-1],"o",mfc="white",mec=COLOR[method],ms=3)
            ax[i,1].text(.98,.05,"ESO: 0.62 s record gap",transform=ax[i,1].transAxes,ha="right",size=5.8)
        rows.append(row)
    for i,(a,z) in enumerate(pairs):
        ax[i,0].axhline(a,color=CONTEXT,ls=":",lw=.8);ax[i,0].axhline(z,color=CONTEXT,ls="--",lw=.8)
        ax[i,1].axhline(.25 if z>a else -.20,color=CONTEXT,ls="--",lw=.8)
        panel(ax[i,0],"ACE"[i],f"Same input: {a:.1f} to {z:.1f} m")
        panel(ax[i,1],"BDF"[i],"Climb response")
        ax[i,0].set_ylabel("Estimated height (m)");ax[i,1].set_ylabel("Climb rate (m/s)")
        for aa in ax[i]:aa.set(xlim=(0,3),xlabel="Time from applied command (s)")
        ax[i,0].legend(loc="best",fontsize=5.8)
    METRICS["matched_height_tests_nov29"]=rows
    save(fig,"fig13_matched_height_tests","Team, 2026. Every 11/29 applied 0.6 to 1.0, 1.0 to 1.5 and 1.5 to 1.0 m command during ALT control, sim_tuned, cap 0.90. Fixed first 3 s; no response selection. One command per controller/input where available, different initial states; no LQR down-step. ESO 1.0 to 1.5 m has a 0.62 s source gap crossing 3 s: open endpoint, no invented samples or 3 s score. Dashed: target or climb/descent limit.",bottom=.13)


def plot_square_leg_tests(runs):
    fig,ax=plt.subplots(2,2,figsize=(7.2,4.7));rows=[]
    for key in ("20261129_161338","20261129_163922"):
        run=runs[key];c=run["c"];b=get_test(run,"square_4m");t=c["t_s"]
        for leg in (1,2,3,4):
            bb=b[c["position_test_leg"][b]==leg];tt=t[bb]-t[bb[0]]
            a=ax.flat[leg-1]
            for part,segment in enumerate(np.split(np.arange(len(bb)),np.flatnonzero(np.diff(tt)>.05)+1)):
                a.plot(tt[segment],c["xy_error"][bb][segment],color=COLOR[run["method"]],label=LABEL[run["method"]] if part==0 else None)
            cross="position_error_y_m" if leg in (1,3) else "position_error_x_m"
            rows.append(dict(run=key,controller=run["method"],leg=leg,
                duration_s=float(tt[-1]),xy_time_rms_m=time_rms(tt,c["xy_error"][bb]),
                cross_track_time_rms_m=time_rms(tt,c[cross][bb]),
                initial_xy_error_m=float(c["xy_error"][bb[0]]),
                max_source_gap_s=float(np.max(np.diff(t[bb]))),
                command_rate_time_rms_dps=time_rms(tt,c["ring_rate"][bb]),
                gimbal_saturated_time_fraction=float(np.trapezoid(c["sat_gimbal"][bb],tt)/tt[-1])))
    for i,a in enumerate(ax.flat):
        panel(a,"ABCD"[i],f"Leg {i+1}: "+("forward","right","back","left")[i])
        a.set(xlim=(0,22.1),ylim=(0,1.2),xlabel="Time from leg command (s)",ylabel="Estimated XY error (m)")
    ax[0,0].legend(loc="upper right")
    METRICS["square_4m_per_leg_tests"]=rows
    save(fig,"fig14_square_leg_tests","Team, 2026. Same 4 m square: 11/29 PI+ESO launch 16:13:38 and LQR+ESO 16:39:22. All four legs, sim_tuned, cap 0.90. No response selection. One flight per controller; different directions and inherited errors mean legs are not independent repeats. PI+ESO leg 4 has a 0.12 s source gap: trace broken, RMS uses observed intervals only. XY is a PX4 navigation estimate.")


def plot_land_fixed_horizon(runs):
    fig,ax=plt.subplots(3,2,figsize=(7.2,6.2));rows=[]
    styles=("-","--","-.",":")
    for j,key in enumerate(("20261204_170828","20261204_172811")):
        run=runs[key];c=run["c"];t=c["t_s"];number=0
        for b in blocks((c["landing_active"]==1)&(c["armed"]==1)):
            if t[b[-1]]-t[b[0]]<1 or c["height_m"][b[0]]<=.25:continue
            number+=1;tt=t[b]-t[b[0]];grid=np.linspace(0,min(3,tt[-1]),301)
            # Use estimated position itself; a target recapture cannot masquerade as motion.
            x=interpolate_observed(grid,tt,c["x_m"][b]);y=interpolate_observed(grid,tt,c["y_m"][b])
            motion=np.hypot(x-x[0],y-y[0]);ff=interpolate_observed(grid,tt,c["eso_tilt_ff_x_deg"][b])
            ii=interpolate_observed(grid,tt,c["gps_i_x_deg"][b]);ls=styles[(number-1)%len(styles)]
            label=f"LAND {number}, h={c['height_m'][b[0]]:.2f} m"
            for aa,signal in zip(ax[:,j],(motion,ff,ii)):
                aa.plot(grid,signal,color=COLOR[run["method"]],ls=ls,lw=.95,label=label)
                aa.plot(grid[-1],signal[-1],"o",color=COLOR[run["method"]],ms=2)
            show=tt<=3;gps_x=c["yaw_target_deg"][b][show];gps_y=-c["pitch_target_deg"][b][show]
            final_norm=np.hypot(gps_x+c["eso_tilt_ff_x_deg"][b][show],gps_y+c["eso_tilt_ff_y_deg"][b][show])
            row=dict(run=key,controller=run["method"],land_number=number,entry_t_s=float(t[b[0]]),
                observed_s=float(tt[-1]),full_3s=bool(tt[-1]>=3),initial_height_m=float(c["height_m"][b[0]]),
                initial_xy_error_m=float(c["xy_error"][b[0]]),
                initial_ff_x_deg=float(c["eso_tilt_ff_x_deg"][b[0]]),initial_gps_i_x_deg=float(c["gps_i_x_deg"][b[0]]),
                source_gap_max_first_3s_s=float(np.max(np.diff(tt[:min(len(tt),np.searchsorted(tt,3)+1)]))),
                motion_at_3s_m=float(motion[-1]) if tt[-1]>=3 else None,
                max_combined_target_first_3s_deg=float(np.nanmax(final_norm)),
                max_gps_i_norm_first_3s_deg=float(np.nanmax(np.hypot(c["gps_i_x_deg"][b][show],c["gps_i_y_deg"][b][show]))))
            rows.append(row)
    for j,method in enumerate(("pi","pi_eso")):
        for i,title in enumerate((LABEL[method]+": same LAND clock","Horizontal ESO term, x","GPS integral term, x")):
            panel(ax[i,j],"ABCDEF"[i*2+j],title)
            ax[i,j].set(xlim=(0,3),xlabel="Time from LAND entry (s)")
        ax[0,j].set_ylim(0,4.6);ax[1,j].set_ylim(-9,1);ax[2,j].set_ylim(-1,5.5)
        ax[2,j].axhline(5,color=CONTEXT,ls="--",lw=.7)
        ax[0,j].legend(loc="upper left",fontsize=5.4)
    for a,label in zip(ax[:,0],("Estimated XY motion (m)","Feedforward x (deg)","GPS integral x (deg)")):a.set_ylabel(label)
    METRICS["dec04_land_fixed_3s"]=rows
    save(fig,"fig15_land_fixed_3s","Team, 2026. Every located 12/04 powered LAND episode >=1 s and entry height >0.25 m, launches 17:08:28 (PI) and 17:28:11 (PI+ESO). All seven cover 3 s: fixed horizon, no success selection. Initial states differ; ESO LAND 3 already has 3.85 m error on entry. Shared launches, not independent trials. No interpolation across source gaps >50 ms. Dashed horizontal line: 5 deg integral norm bound.",bottom=.13)


def plot_programmed_alt_step(runs):
    run=runs["20261204_172811"];c=run["c"];t=c["t_s"]
    onset=next(k for r,k,b,row in height_events({run["suffix"]:run})
               if np.isclose(row["from_m"],1.4) and np.isclose(row["to_m"],.9))
    start=t[onset];b=np.flatnonzero((t>=start-1)&(t<=start+7.1));tt=t[b]-start
    fig,ax=plt.subplots(3,1,figsize=(7.2,5.7))
    ax[0].plot(tt,c["height_m"][b],color=COLOR["pi_eso"],label="Estimated height")
    ax[0].step(tt,c["height_target_m"][b],where="post",color="black",ls="--",label="Applied test target")
    ax[0].plot(tt,c["altitude_hold_target_m"][b],color=CONTEXT,ls=":",label="Selected ALT value")
    ax[0].legend(loc="lower right",ncol=3,fontsize=5.6);ax[0].set_ylabel("Height / target (m)")
    ax[1].plot(tt,c["climb_mps"][b],color=COLOR["pi_eso"]);ax[1].set_ylabel("Climb rate (m/s)")
    ax[2].plot(tt,c["xy_error"][b],color=COLOR["pi_eso"]);ax[2].set_ylabel("Estimated XY error (m)")
    for i,a in enumerate(ax):
        panel(a,"ABC"[i],("PI + ESO: programmed 0.5 m down pulse","Descent and return","Position during the test")[i])
        a.texts[-1].set_x(-.065)
        a.axvline(0,color=CONTEXT,lw=.7);a.axvline(3,color=CONTEXT,lw=.7);a.set(xlim=(-1,7.1),xlabel="Time from ALT STEP start (s)")
    pulse=np.flatnonzero((t>=start)&(t<start+3));obs=np.flatnonzero((t>=start)&(t<=start+7))
    METRICS["programmed_alt_step_dec04"]=dict(run=run["suffix"],entry_t_s=float(start),
        applied_target_down_m=.9,selected_alt_value_m=1.4,pulse_s=3,
        actual_height_min_first_3s_m=float(np.min(c["height_m"][pulse])),
        applied_height_error_time_rms_first_7s_m=time_rms(t[obs],c["height_error"][obs]),
        initial_xy_error_m=float(c["xy_error"][onset]),max_xy_error_first_7s_m=float(np.max(c["xy_error"][obs])))
    save(fig,"fig16_programmed_alt_step","Team, 2026. Pi+ESO launch 12/04 17:28:11, one actual ALT STEP: 1.4 to 0.9 m for 3 s, then 4 s return observation. Score the applied height_target_m; altitude_hold_target_m stays at the selected 1.4 m during the test. No matched PI or LQR version was recorded, so this is a test demonstration, not an augmentation benefit.",bottom=.14)


def record_test_episodes(runs):
    rows=[row for r,k,b,row in height_events(runs)]
    for run in runs.values():
        c=run["c"];t=c["t_s"]
        for pattern,b in tests(run):
            n=int(b[-1])+1;complete=n<len(t) and c["position_test_state"][n]==3
            rows.append(dict(kind="horizontal_path",run=run["suffix"],controller=run["method"],gains=run["gains"],
                motor_limit=run["info"]["motor_limit"],pattern=pattern,entry_t_s=float(t[b[0]]),
                observed_s=float(t[b[-1]]-t[b[0]]),reference_completed=bool(complete),
                xy_time_rms_m=time_rms(t[b],c["xy_error"][b]),
                end_reason="reference complete" if complete else "reference interrupted or source ends"))
        for b in blocks((c["landing_active"]==1)&(c["armed"]==1)):
            rows.append(dict(kind="land",run=run["suffix"],controller=run["method"],gains=run["gains"],
                motor_limit=run["info"]["motor_limit"],entry_t_s=float(t[b[0]]),
                observed_s=float(t[b[-1]]-t[b[0]]),initial_height_m=float(c["height_m"][b[0]])))
    METRICS["test_episode_inventory"]=rows
    columns=list(dict.fromkeys(key for row in rows for key in row))
    destination=OUT/"test_episodes.csv"
    if destination.is_symlink():raise ValueError(destination)
    with destination.open("w",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=columns,lineterminator="\n");writer.writeheader();writer.writerows(rows)


def clean(value):
    if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
    if isinstance(value,list):return [clean(v) for v in value]
    if isinstance(value,float) and not math.isfinite(value):return None
    return value


def main():
    if OUT.is_symlink():raise ValueError(OUT)
    OUT.mkdir(parents=True,exist_ok=True);style()
    runs={}
    for key in SUFFIXES:
        print("Loading",key,flush=True);runs[key]=load(key)
    checks=[]
    for key,expected in (("20261129_161338",.42882897563422223),("20261129_163922",.45746946775075137)):
        c=runs[key]["c"];b=get_test(runs[key],"square_4m")
        assert abs(rms(c["xy_error"][b])-expected)<1e-9
        reconstructed=np.hypot(c["x_m"][b]-c["position_target_x_m"][b],c["y_m"][b]-c["position_target_y_m"][b])
        checks.append(dict(run=key,archived_score_reproduced=True,
            plotted_position_rms_m=rms(reconstructed),logged_navigation_error_rms_m=rms(c["xy_error"][b]),
            state_vs_navigation_error_p95_difference_m=float(np.nanpercentile(np.abs(reconstructed-c["xy_error"][b]),95))))
    METRICS["source_consistency_checks"]=checks
    for fn in (plot_square,plot_spectra,plot_pi_eso,plot_paths,plot_height,plot_eso,plot_trim):
        print("Plotting",fn.__name__,flush=True);fn(runs)
    plot_crash();plot_latest();plot_whole_intervals(runs)
    record_census(runs);plot_step_repeatability(runs);plot_land_consistency(runs)
    record_test_episodes(runs)
    for fn in (plot_matched_height_tests,plot_square_leg_tests,plot_land_fixed_horizon,plot_programmed_alt_step):
        print("Plotting",fn.__name__,flush=True);fn(runs)
    payload=dict(meeting_date="2026-12-09",actual_flight_only=True,
        caveat="Observational flights. Estimator outputs, not independent truth. No p-values or simulated performance.",
        figures=CAPTIONS,metrics=METRICS,inputs=MANIFEST,
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (OUT/"analysis.json").write_text(json.dumps(clean(payload),indent=2,ensure_ascii=False)+"\n",encoding="utf-8",newline="\n")
    print(json.dumps(dict(figures=len(CAPTIONS),source_files=len(MANIFEST),
                         ground_records=len(METRICS["controller_record_census"]),
                         output=str(OUT.resolve().relative_to(ROOT))),ensure_ascii=False),flush=True)
    return runs


if __name__=="__main__":main()
