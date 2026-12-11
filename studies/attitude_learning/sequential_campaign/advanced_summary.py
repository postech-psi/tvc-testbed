"""Build scenario tables and comparison figures from accepted advanced trials."""
import json
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from .advanced_trials import DEST
from .benchmark import DT


def generate():
    receipt=json.loads((DEST/'complete.json').read_text())
    protocols=json.loads((DEST/'protocol.json').read_text())
    metrics=pd.read_csv(DEST/'metrics.csv')
    jobs=[job['id'] for job in protocols['scenarios']]
    methods=protocols['methods']
    assert len(metrics)==receipt['cases']==len(jobs)*len(methods)
    assert not metrics.duplicated(['job','method']).any()
    figures=DEST/'figures'
    figures.mkdir(exist_ok=True)
    table=metrics.pivot(index='method',columns='job',values='xy_rms_m').reindex(index=methods,columns=jobs)
    complete=metrics.pivot(index='method',columns='job',values='completed').reindex(index=methods,columns=jobs)
    contained=metrics.pivot(index='method',columns='job',values='contained').reindex(index=methods,columns=jobs)
    pivot=table.where(complete)
    pivot.to_csv(DEST/'completed_xy_rms.csv',lineterminator='\n')
    status=np.where(~complete,0,np.where(~contained,1,2))
    fig,ax=plt.subplots(figsize=(15,7),layout='constrained')
    from matplotlib.colors import ListedColormap
    ax.imshow(status,cmap=ListedColormap(['#e9a7a4','#f2d89c','#a1d3bd']),vmin=0,vmax=2,aspect='auto')
    ax.set_xticks(range(len(jobs)),labels=[j.replace('_',' ') for j in jobs],rotation=27,ha='right')
    ax.set_yticks(range(len(methods)),labels=methods)
    ax.set_title('TVC scenario outcomes and position tracking')
    for i in range(len(methods)):
        for j in range(len(jobs)):
            ax.text(j,i,'Exit' if not complete.iloc[i,j] else f'{table.iloc[i,j]:.2f} m',
                    va='center',ha='center',fontsize=8)
    ax.set_xlabel('Green: completed and within 2 m · amber: completed with containment breach · red: domain exit')
    fig.savefig(figures/'scenario_outcomes.png',dpi=155)
    plt.close(fig)

    inspected=['pulses_delay','figure8_push','wet','wet_thrust_mismatch']
    selected=['PI','PI+ESO','LQR+ESO','INDI','MPC+ESO','L1 TVC','GP-MPC',
              'Adaptive NMPC','Rapid policy adaptation','Fixed outer NMPC','Adaptive outer NMPC']
    fig,axes=plt.subplots(len(inspected),3,figsize=(15,12),layout='constrained')
    for index,job in enumerate(inspected):
        for method in selected:
            path=DEST/'traces'/f'{job}__{method}.csv'
            trace=pd.read_csv(path)
            line=axes[index,0].plot(trace.t_s,trace.xy_error_m,label=method)[0]
            axes[index,1].plot(trace.t_s,trace.height_error_m,color=line.get_color())
            axes[index,2].plot(trace.t_s,trace.tilt_deg,color=line.get_color())
        for ax,label in zip(axes[index],['XY error (m)','Height error (m)','Tilt (°)']):
            ax.set(title=f'{job.replace("_"," ")} · {label}',xlabel='Time (s)',ylabel=label)
            ax.grid(alpha=.17)
        axes[index,0].set_yscale('symlog',linthresh=.25)
        axes[index,0].axhline(2.,ls=':',color='.5')
    axes[0,0].legend(fontsize=6,ncol=2)
    fig.savefig(figures/'recovery_traces.png',dpi=155)
    plt.close(fig)

    rows=[]
    for job in jobs:
        group=metrics[metrics.job.eq(job)]
        feasible=group[group.contained]
        best=feasible.loc[feasible.xy_rms_m.idxmin()] if len(feasible) else None
        rows.append(dict(job=job,completed=int(group.completed.sum()),contained=int(group.contained.sum()),
                         lowest_contained_xy=best.method if best is not None else '',
                         xy_m=best.xy_rms_m if best is not None else math.nan))
    pd.DataFrame(rows).to_csv(DEST/'scenario_summary.csv',index=False,lineterminator='\n')
    for method in methods:
        group=metrics[metrics.method.eq(method)]
        print(f'{method:25} {group.completed.sum()}/{len(group)} complete, {group.contained.sum()} contained')


if __name__=='__main__':
    generate()
