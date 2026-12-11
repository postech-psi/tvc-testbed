"""Plot measured flight beside fixed-state research forecasts, without reruns.

Recorded response is context: an alternate controller was never flown. Later
hand/contact forces are unknown. Every curve uses native samples; actual error
is recomputed from measured quaternion and the same reconstructed reference.
"""
from __future__ import annotations

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from studies.attitude_learning.shared_bias_review import (
    ROOT,FOLDER,jobs,read_version_trace,model_api,dump,sha,trace_name)


def generate():
    selected=[job for job in jobs() if job['group']=='primary']
    if len(selected)!=3:raise AssertionError('Expected the three frozen primary origins')
    contexts={run:model_api.load_run(run) for run in ('U135','U139')}
    source_paths=[ROOT/'studies/attitude_learning/compensation_actual_plot.py',
                  ROOT/'tools/analysis/disturbance_attitude_model.py']
    for context in contexts.values():
        path=context['source']
        source_paths.append(path/'controller.csv' if path.is_dir() else path)
    overlays=[('baseline','#247bb0','PID baseline'),
              ('adaptive_physical','#ce8621','Shared bias: physical'),
              ('learned_residual','#b14794','Shared bias: learned'),
              ('sensorless_indi','#258d67','Shared bias: filtered residual')]
    fig,axes=plt.subplots(4,3,figsize=(18,15),sharex='col')
    exported=[];alignment=[]
    for col,job in enumerate(selected):
        context=contexts[job['run']];d=context['d']
        first=int(np.argmin(np.abs(d.arm_s.to_numpy()-job['origin'])))
        last=int(np.searchsorted(d.arm_s,job['end'],side='right')-1)
        rows=context['inputs'].iloc[first:last+1]
        x=context['x'][first:last+1]
        target=np.asarray([model_api.base.euler_to_quat(
            *np.radians((r.reference_pitch_deg,r.reference_yaw_deg)),0.) for r in rows.itertuples()])
        measured=pd.DataFrame(dict(arm_s=rows.arm_s.to_numpy(),
            target_pointing_error_deg=np.degrees(model_api.pointing_error(x[:,6:10],target)),
            lateral_rate_dps=np.degrees(np.linalg.norm(x[:,10:12],axis=1)),
            gimbal_inner_deg=rows.gimbal_inner_deg.to_numpy(),
            gimbal_outer_deg=rows.gimbal_outer_deg.to_numpy()))
        measured['run']=job['run'];measured['event']=job['event'];measured['origin']=job['origin']
        exported.append(measured)
        curves=[(measured,'#111111','Recorded flight',2.1)]
        for method,color,label in overlays:
            tr=read_version_trace(job,'baseline',method,'v3_shared_bias').copy()
            # No interpolation is allowed to hide a different time axis.
            if len(tr)!=len(measured) or not np.allclose(tr.arm_s,measured.arm_s,rtol=0,atol=1e-12):
                raise AssertionError('Forecast and actual native sample axes differ')
            tr['lateral_rate_dps']=np.degrees(np.linalg.norm(tr[['wx','wy']].to_numpy(),axis=1))
            alignment.append(dict(run=job['run'],event=job['event'],method=method,
                samples=len(tr),max_timestamp_difference_s=float(np.max(np.abs(tr.arm_s-measured.arm_s))),
                initial_pointing_difference_deg=float(abs(tr.target_pointing_error_deg.iloc[0]-measured.target_pointing_error_deg.iloc[0])),
                initial_lateral_rate_difference_dps=float(abs(tr.lateral_rate_dps.iloc[0]-measured.lateral_rate_dps.iloc[0]))))
            curves.append((tr,color,label,1.4))
            source_paths.append(FOLDER/'traces'/trace_name(job,'baseline',method))
        columns=('target_pointing_error_deg','lateral_rate_dps','gimbal_inner_deg','gimbal_outer_deg')
        labels=('Thrust-axis pointing error (deg)','Lateral angular rate norm (deg/s)',
                'Inner ring command (deg)','Outer ring command (deg)')
        for row,(metric,ylabel) in enumerate(zip(columns,labels)):
            ax=axes[row,col]
            for curve,color,label,width in curves:
                ax.plot(curve.arm_s-job['origin'],curve[metric],color=color,label=label,lw=width,
                        alpha=1. if label=='Recorded flight' else .88)
            ax.set_ylabel(ylabel);ax.grid(alpha=.2)
            if row==3:ax.set_xlabel('Time from measured initial condition (s)')
        axes[0,col].set_title(f"{job['run']} · {job['event']}\nARM t0={job['origin']:.4f}s | M0",fontsize=12)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='upper center',ncol=5,bbox_to_anchor=(.5,.995),fontsize=10)
    fig.suptitle('Measured release response and simulated controller alternatives',fontsize=17,y=1.025)
    fig.text(.5,.012,'Actual flight is context, not an alternate-controller result; later hand/contact forces are unknown. Same native timestamps and reconstructed reference; no interpolation.\n'
             'Ring traces are commands, not measured actuator angles. M0 is a fixed plant hypothesis; current PID uses Icap3 (historical U135 used Icap2).',
             ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.055,1,.965))
    output=FOLDER/'actual_overlay.png';fig.savefig(output,dpi=160,bbox_inches='tight');plt.close(fig)
    samples=FOLDER/'actual_overlay_samples.csv'
    pd.concat(exported,ignore_index=True).to_csv(samples,index=False,lineterminator='\n')
    dump(FOLDER/'actual_overlay_receipt.json',dict(selected_jobs=selected,model='baseline',
        scope='Read-only plot: no controller/model run, fitting or selection.',
        actual_error='Pointing error between measured quaternion thrust-axis and same reconstructed attitude reference.',
        actual_rate='Euclidean norm of measured bodywx,wy, converted radians/s todegrees/s.',
        alignment_checks=alignment,no_interpolation=True,
        source_sha256={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in source_paths},
        output_sha256={output.name:sha(output),samples.name:sha(samples)}))
    print(f'Actual overlay saved: {output}',flush=True)


if __name__=='__main__':generate()
