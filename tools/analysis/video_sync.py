"""Audio-event evidence for retrospective camera/controller clock alignment.

Original MP4/AAC bytes are never rewritten. Candidate clock offsets are not
declared exact: loudness is not RPM or a hardware timestamp, and event residuals
and competing runs are retained for review.
"""
import json
from pathlib import Path

import av
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.signal import spectrogram

from archive_audit import sha
from flight_evidence import RUNS
from flight_report import read
from verify_cleanup import local

ROOT = Path(__file__).resolve().parents[2]
OUT = local('out/visual_review_20261028')


def audio_features(path):
    with av.open(path) as c:
        s=c.streams.audio[0]
        start=float(s.start_time*s.time_base) if s.start_time else 0.
        fs=s.codec_context.sample_rate
        chunks=[]
        for frame in c.decode(s):
            x=frame.to_ndarray().astype(float)
            if not np.issubdtype(frame.to_ndarray().dtype,np.floating):
                x/=np.iinfo(frame.to_ndarray().dtype).max
            if not frame.format.is_planar:
                x=x.reshape(-1,len(s.codec_context.layout.channels)).T
            chunks.append(x.mean(axis=0))
        x=np.concatenate(chunks)
    f,t,p=spectrogram(x,fs,nperseg=2048,noverlap=1024)
    bins=np.floor((t+start)/.05).astype(int)
    n=bins.max()+1
    out={'t':np.arange(n)*.05+.025}
    for name,lo,hi in [('low',80,450),('mid',450,1500),('high',1500,7000),('motor',350,5000)]:
        power=p[(f>=lo)&(f<hi)].sum(axis=0)
        out[name]=10*np.log10(np.maximum(np.bincount(bins,weights=power,minlength=n)/np.maximum(np.bincount(bins,minlength=n),1),1e-15))
    return out


def motor_trace(d):
    t=d['t_s']-d['t_s'][d['armed']==1][0]
    x=(d['motor_a']+d['motor_b'])/2
    # Controller motor requests are inactive outside armed samples.
    x=np.where(d['armed']==1,x,0.)
    return t,x


def standardized(x):
    return (x-x.mean())/max(x.std(),1e-6)


def motion_features(path):
    """Camera-stabilized image-change energy in a declared central vehicle ROI.

    Not a calibrated angle: people occluding this ROI contaminate the feature.
    Global background affine motion is estimated outside the ROI and removed.
    """
    import cv2
    times,energy,area=[],[],[]
    prev=None;last=-1.
    with av.open(path) as c:
        for frame in c.decode(video=0):
            time=float(frame.pts*frame.time_base)
            if time-last<.095:continue
            last=time
            rgb=frame.to_ndarray(format='gray')
            scale=480/rgb.shape[1]
            gray=cv2.resize(rgb,None,fx=scale,fy=scale)
            h,w=gray.shape
            # Full silhouette and immediate space; not a physical tracking sensor.
            x0,x1=int(.36*w),int(.67*w)
            y0,y1=int(.34*h),int(.75*h)
            if prev is not None:
                mask=np.full_like(prev,255);mask[y0:y1,x0:x1]=0
                pts=cv2.goodFeaturesToTrack(prev,150,.02,12,mask=mask)
                warped=prev
                if pts is not None:
                    nxt,status,_=cv2.calcOpticalFlowPyrLK(prev,gray,pts,None)
                    keep=status.ravel()==1
                    if keep.sum()>=10:
                        mat,_=cv2.estimateAffinePartial2D(pts[keep],nxt[keep],method=cv2.RANSAC)
                        if mat is not None:warped=cv2.warpAffine(prev,mat,(w,h))
                delta=np.abs(gray[y0:y1,x0:x1].astype(float)-warped[y0:y1,x0:x1])
                # Top pixels avoid diluting the small vehicle in a mostly white ROI.
                k=max(20,int(delta.size*.025))
                energy.append(float(np.partition(delta.ravel(),-k)[-k:].mean()))
                area.append(float((delta>20).mean()))
                times.append(time)
            prev=gray
    return dict(t=np.array(times),energy=np.array(energy),moving_fraction=np.array(area))


def scan(audio,t,x):
    tv=audio['t']
    a=gaussian_filter1d(audio['high'],4.)
    # Compare only timestamps actually observed in both sources.
    result=[]
    for offset in np.arange(-80,85,.05):
        time=tv+offset
        m=(time>=t[0])&(time<=t[-1])
        if m.mean()<.65 or m.sum()<100:
            continue
        y=np.interp(time[m],t,x)
        if y.std()<.035:
            continue
        corr=float(np.mean(standardized(a[m])*standardized(y)))
        # Derivatives give starts/stops influence despite camera AGC.
        dy=gaussian_filter1d(np.gradient(y),3.)
        da=gaussian_filter1d(np.gradient(a[m]),3.)
        dc=float(np.mean(standardized(dy)*standardized(da)))
        result.append((.65*corr+.35*dc,float(offset),corr,dc,float(m.mean())))
    return sorted(result,reverse=True)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    datasets={k:read(local('logs/pi/20261010_'+v+'/controller.csv')) for k,v in RUNS.items()}
    result=[]
    for path in sorted(local('logs/video/20261011').glob('*.mp4')):
        audio=audio_features(path)
        np.savez(OUT/('audio_'+path.stem.rsplit('_',1)[-1]+'.npz'),**audio)
        candidates=[]
        for run,d in datasets.items():
            scores=scan(audio,*motor_trace(d))
            if not scores:continue
            best=scores[0]
            alternatives=[s for s in scores if abs(s[1]-best[1])>1.]
            candidates.append(dict(run=run,score=best[0],offset_s=best[1],level_correlation=best[2],
                                   derivative_correlation=best[3],overlap_fraction=best[4],
                                   alternate_offset=alternatives[0] if alternatives else None))
        candidates.sort(key=lambda r:r['score'],reverse=True)
        row=dict(video=path.relative_to(ROOT).as_posix(),sha256=sha(path),candidates=candidates)
        result.append(row)
        print(path.name,[(r['run'],round(r['offset_s'],2),round(r['score'],3)) for r in candidates[:4]],flush=True)
        fig,axs=plt.subplots(3,1,figsize=(12,7),sharex=True)
        for k in ['low','mid','high']:
            axs[0].plot(audio['t'],audio[k],label=k,lw=.7)
        for r in candidates[:3]:
            t,x=motor_trace(datasets[r['run']])
            axs[1].plot(t-r['offset_s'],x,label=r['run']+f" offset {r['offset_s']:.2f}s",lw=.8)
        axs[2].plot(audio['t'],gaussian_filter1d(audio['high'],4.),label='Audio high band (smoothed)')
        for ax in axs:
            ax.legend(fontsize=8);ax.grid(alpha=.2)
        axs[0].set_title(path.name+' - candidate alignments, not accepted clock mappings')
        axs[-1].set(xlim=(0,audio['t'][-1]),xlabel='Video presentation time (s)')
        fig.tight_layout();fig.savefig(OUT/('alignment_'+path.stem.rsplit('_',1)[-1]+'.png'),dpi=120);plt.close(fig)
    local('out/visual_review_20261028/audio_candidates.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8',newline='\n')


if __name__=='__main__':main()
