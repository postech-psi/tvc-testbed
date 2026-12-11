"""Plot held-out prediction and matched model trials with meaningful denominators."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm
import numpy as np
import pandas as pd

from .replay import OUT
from .signals import AXES
from .simulation import ALLOCATION_ABLATIONS, METHODS


INK, BLUE, ROSE, TEAL, GRAY = "#25282D", "#3B6FB6", "#CC6677", "#249C8B", "#77838F"
LABELS = (
    "PI", "LQR + ESO", "Lateral residual", "Full features, lateral",
    "Full residual, four", "Adaptive residual, four", "Physics, four",
    "Adaptive physics, four", "Adaptive bias, four",
)
TONES = (INK, "#68717A", "#8694A3", "#70679A", BLUE, TEAL, "#628DB5", ROSE, "#967368")


def typography():
    plt.rcParams.update({
        "font.family":"Arial", "font.size":7, "axes.labelsize":7,
        "axes.spines.top":False, "axes.spines.right":False,
        "text.color":INK, "axes.labelcolor":INK, "axes.edgecolor":INK,
        "xtick.color":INK, "ytick.color":INK, "pdf.fonttype":42,
        "savefig.facecolor":"white", "figure.facecolor":"white",
    })


def save(fig, path, name):
    fig.savefig(path/f"{name}.png",dpi=190)
    fig.savefig(path/f"{name}.pdf")
    plt.close(fig)


def prediction(path, values):
    table = values.loc[values.split.eq("test")].pivot(index="method",columns="axis",values="rmse")[list(AXES)]
    methods = ["Lateral residual","Adaptive bias","Physics","Adaptive physics","Full residual","Adaptive residual"]
    ratio = table.loc[methods].div(table.loc["Nominal"]).to_numpy()*100
    fig,ax = plt.subplots(figsize=(7.2,3.2))
    fig.subplots_adjust(left=.249,right=.925,top=.80,bottom=.184)
    colours = LinearSegmentedColormap.from_list("error",["#3367A6","#ECF1F7","#FCFAFA","#D17282"])
    heat = ax.pcolormesh(np.arange(7)-.5,np.arange(len(methods)+1)-.5,ratio,
                         cmap=colours,norm=TwoSlopeNorm(vmin=0,vcenter=100,vmax=330))
    ax.invert_yaxis()
    ax.set_xticks(range(6),["x", "y", "z", "x", "y", "z"])
    ax.set_yticks(range(len(methods)),methods)
    ax.tick_params(axis="both",length=0)
    ax.text(.25,1.06,"Linear acceleration",transform=ax.transAxes,ha="center")
    ax.text(.75,1.06,"Angular acceleration",transform=ax.transAxes,ha="center")
    for i,j in np.ndindex(ratio.shape):
        value = ratio[i,j]
        ax.text(j,i,f"{value:.0f}",va="center",ha="center",
                color="white" if value < 30 or value > 278 else INK,weight="bold")
    ax.axvline(2.5,color="white",lw=1.1)
    for spine in ax.spines.values():
        spine.set_visible(False)
    display = fig.colorbar(heat,ax=ax,orientation="horizontal",fraction=.09,pad=.17,
                           ticks=[0,100,200,300],aspect=35)
    display.solids.set_rasterized(False)
    display.set_label("Held-out RMSE (% of nominal model)")
    fig.text(.09,.935,"Prediction on the 15 November recordings",weight="bold")
    save(fig,path,"flight_prediction")


def recovery(path, df):
    order = list(METHODS)
    base = df.loc[df.method.eq("LQR + ESO")].set_index("case")
    aggregate = []
    fig,(peak,counts) = plt.subplots(1,2,figsize=(7.2,4.6),sharey=True,
                                   gridspec_kw={"width_ratios":[1.45,1.]})
    fig.subplots_adjust(left=.245,right=.97,top=.836,bottom=.162,wspace=.28)
    for index,(name,tone) in enumerate(zip(order,TONES)):
        trials = df.loc[df.method.eq(name)].set_index("case").reindex(base.index)
        shared = (trials.completed & base.completed).to_numpy()
        delta = trials.xy_peak_m.to_numpy()[shared]-base.xy_peak_m.to_numpy()[shared]
        if name == "PI":
            peak.text(.06,index,f"PI median {np.median(delta)*100:+.1f} cm (outside scale)",
                      transform=peak.get_yaxis_transform(),va="center")
        else:
            paired_points(peak,delta*100,index,tone)
        success = int(trials.full_window_pass.sum())
        counts.barh(index,success,height=.44,color=tone,alpha=.85)
        counts.text(success+.45,index,f"{success}/{len(trials)}",va="center")
        aggregate.append(dict(
            method=name, cases=len(trials), precondition=int(trials.precondition.sum()),
            completed=int(trials.completed.sum()), passed=success,
            median_peak_xy_m=trials.xy_peak_m.where(trials.completed).median(),
            median_paired_peak_change_m=np.median(delta) if len(delta) else np.nan,
            improved_cases=int((delta < -1e-8).sum()),
            median_height_rmse_m=trials.height_error_rms_m.median(),
            median_post_gimbal_limit_s=trials.gimbal_limit_after_s.median(),
            median_peak_axial_rate_dps=trials.peak_axial_rate_dps.median(),
            median_case_p99_ms=trials.desktop_update_p99_ms.median(),
        ))
    peak.axvline(0,color=GRAY,ls=(0,(1,2)),lw=.9)
    peak.set_yticks(range(len(order)),LABELS)
    peak.set_ylim(len(order)-.45,-.55)
    peak.set_xlabel("Δ peak XY vs LQR + ESO (cm)")
    counts.set_xlim(0,len(base)+3.)
    counts.set_xlabel("Joint recovery passes")
    counts.tick_params(axis="y",left=False,labelleft=False)
    fig.text(.08,.935,"Matched closed-loop recovery",weight="bold")
    fig.text(.245,.059,"Open marks are completed pairs. Filled marks are their medians. "
             "Counts include every attempt.",size=6.4)
    panel_labels((peak,counts))
    pd.DataFrame(aggregate).to_csv(path/"simulation_summary.csv",index=False)
    save(fig,path,"closed_loop_comparison")


def paired_points(ax, values, index, tone):
    offset = np.linspace(-.16,.16,len(values))
    ax.scatter(values,index+offset,s=11,edgecolor=tone,facecolor="white",linewidth=.65)
    if len(values):
        ax.scatter(np.median(values),index,s=27,color=tone,edgecolor="white",linewidth=.62,zorder=4)


def panel_labels(axes):
    for label,ax in zip("abcd",axes):
        ax.text(-.095,1.03,label,transform=ax.transAxes,size=8,weight="bold")


def allocation_ablation(path, main_trials, ablation_trials):
    combined = pd.concat([main_trials,ablation_trials])
    base = combined.loc[combined.method.eq("LQR + ESO")].set_index("case")
    names = (*ALLOCATION_ABLATIONS,"Adaptive physics + 4 actuators")
    labels = ("Lateral compensation", "Secondary allocation", "Both")
    fig,(xy,axial) = plt.subplots(1,2,figsize=(7.2,2.65),sharey=True)
    fig.subplots_adjust(left=.253,right=.97,top=.76,bottom=.24,wspace=.30)
    rows = []
    for i,(name,tone) in enumerate(zip(names,(BLUE,TEAL,ROSE))):
        trials = combined.loc[combined.method.eq(name)].set_index("case").reindex(base.index)
        shared = trials.completed & base.completed
        d_xy = (trials.xy_peak_m-base.xy_peak_m)[shared].to_numpy()*100
        d_rate = (trials.peak_axial_rate_dps-base.peak_axial_rate_dps)[shared].to_numpy()
        paired_points(xy,d_xy,i,tone)
        paired_points(axial,d_rate,i,tone)
        rows.append(dict(method=name,compared=len(d_xy),passes=int(trials.full_window_pass.sum()),
                         median_peak_xy_delta_cm=np.median(d_xy),xy_improved=int((d_xy<0).sum()),
                         median_peak_axial_rate_delta_dps=np.median(d_rate)))
    for ax in (xy,axial):
        ax.axvline(0,color=GRAY,ls=(0,(1,2)),lw=.9)
    xy.set_yticks(range(len(names)),labels)
    xy.set_ylim(len(names)-.5,-.5)
    xy.set_xlabel("Δ peak XY (cm)")
    axial.set_xlabel("Δ peak axial rate (°/s)")
    axial.tick_params(axis="y",left=False,labelleft=False)
    fig.text(.08,.91,"Adaptive physics compensation",weight="bold")
    fig.text(.08,.82,"Paired changes relative to LQR + ESO in the same simulated disturbance",size=6.8)
    panel_labels((xy,axial))
    pd.DataFrame(rows).to_csv(path/"allocation_ablation_summary.csv",index=False)
    save(fig,path,"allocation_ablation")


def time_response(path, directory, case):
    series = (
        ("LQR + ESO", INK),
        ("Full residual + 4 actuators", BLUE),
        ("Adaptive residual + 4 actuators", TEAL),
        ("Adaptive physics + 4 actuators", ROSE),
    )
    fig, axes = plt.subplots(2,2,sharex=True,figsize=(7.2,4.6))
    fig.subplots_adjust(left=.122,right=.98,top=.81,bottom=.142,hspace=.27,wspace=.33)
    protocol = json.loads((directory/"protocol.json").read_text(encoding="utf-8"))["simulation"]
    onset, duration = protocol["onset_s"], protocol["pulse_duration_s"]
    keys = ("xy_m","height_m","axial_rate_dps","applied_thrust_n")
    labels = ("XY deviation (m)","Height (m)","Axial rate (°/s)","Thrust (N)")
    for method,tone in series:
        filename = directory/"traces"/f"{case}_{list(METHODS).index(method)}.csv.gz"
        d = pd.read_csv(filename)
        d = d.loc[d.t_s>=onset-1.]
        time = d.t_s - onset
        for ax,key in zip(axes.flat,keys):
            ax.plot(time,d[key],color=tone,lw=1.3,label=method)
    for ax,label in zip(axes.flat,labels):
        ax.axvspan(0,duration,fc="#EDF0F4",zorder=-1,lw=0)
        for start in (0,duration):
            ax.axvline(start,color=GRAY,ls=(0,(1,2)),lw=.72)
        ax.set_ylabel(label)
    for ax in axes[1]:
        ax.set_xlabel("Time from disturbance onset (s)")
    axes[0,1].axhline(protocol["hover_height_m"],color=GRAY,ls=(0,(1,2)),lw=.72)
    axes[1,0].axhline(0,color=GRAY,ls=(0,(1,2)),lw=.72)
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="upper center",bbox_to_anchor=(.53,.914),
               ncol=2,frameon=False)
    fig.text(.081,.956,"Combined force and axial torque (simulation)",weight="bold")
    panel_labels(axes.flat)
    save(fig,path,"combined_disturbance")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulation",type=Path,default=OUT/"closed_loop")
    parser.add_argument("--ablation",type=Path,default=OUT/"ablation")
    args = parser.parse_args()
    typography()
    path = OUT/"plots"
    path.mkdir(exist_ok=True)
    prediction(path,pd.read_csv(OUT/"prediction.csv"))
    trials = pd.read_csv(args.simulation/"metrics.csv")
    recovery(path,trials)
    time_response(path,args.simulation,"combined_force_and_torque_90")
    ablation = args.ablation/"metrics.csv"
    if ablation.is_file():
        allocation_ablation(path,trials,pd.read_csv(ablation))


if __name__ == "__main__":
    main()
