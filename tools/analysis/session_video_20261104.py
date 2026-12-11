"""Preserve November flight videos, extract audio/frames, and match original logs.

python tools/analysis/session_video_20261104.py prepare --source EXTERNAL_FOLDER
python tools/analysis/session_video_20261104.py match

No original is rewritten. Capture metadata is a clue, never an exact clock.
"""
import argparse
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess

import av
import numpy as np
from PIL import Image,ImageDraw,ImageOps
from scipy.ndimage import gaussian_filter1d
from scipy.signal import correlate

from video_sync import audio_features

ROOT=Path(__file__).resolve().parents[2]
RAW=ROOT/"logs/video/20261103_04"
OUT=ROOT/"out/session_video_20261104"
KST=dt.timezone(dt.timedelta(hours=9))


def sha(path):
    with path.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()


def safe(path):
    if not path.resolve().is_relative_to(ROOT):raise ValueError(path)
    for p in (path,*path.parents):
        if p==ROOT:break
        if p.is_symlink() or (hasattr(p,"is_junction") and p.is_junction()):raise ValueError(p)
    return path


def write(name,value):
    safe(OUT/name).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8",newline="\n")


def scan(folder):
    for entry in sorted(os.scandir(folder),key=lambda x:x.name):
        p=Path(entry.path)
        if p.is_symlink() or (hasattr(p,"is_junction") and p.is_junction()):continue
        if p.is_dir():yield from scan(p)
        elif p.suffix.lower() in (".mp4",".mov",".m4v",".avi"):yield p


def thumbnails(path,metadata):
    """Decode complete video once; 1 s evidence frames and 12-point overview."""
    if path.name in excluded_review_names():
        with av.open(str(path)) as container:decoded=sum(1 for _ in container.decode(video=0))
        return dict(decoded_frames=decoded,review_frames=0,review_sheets=[],overview=None,
                    sampled_pts_s=[],review_excluded=True)
    duration=metadata["duration_s"]
    overview=np.linspace(0,max(0,duration-.05),12)
    targets=np.unique(np.r_[np.arange(0,duration,1.),overview])
    index=0;frames=[];overview_frames=[];times=[]
    with av.open(str(path)) as c:
        s=c.streams.video[0]
        decoded=0
        for frame in c.decode(s):
            decoded+=1
            if frame.pts is None:continue
            time=float(frame.pts*frame.time_base)
            if index>=len(targets):continue
            if time+1e-8<targets[index]:continue
            rotation=int(getattr(frame,"rotation",0))
            metadata["rotation_deg"]=rotation
            pic=frame.to_image().rotate(rotation,expand=True) if rotation else frame.to_image()
            portrait=pic.height>pic.width
            tile_size=(238,420) if portrait else (318,179)
            tile_w,tile_h=(240,445) if portrait else (320,204)
            while index<len(targets) and time+1e-8>=targets[index]:
                requested=targets[index]
                tile=ImageOps.contain(pic,tile_size)
                frames.append((time,tile.copy()));times.append(time)
                if np.min(abs(overview-requested))<1e-7:overview_frames.append((time,tile.copy()))
                index+=1
    folder=safe(OUT/"frames"/path.stem);folder.mkdir(parents=True,exist_ok=True)
    sheets=[]
    for page in range(math.ceil(len(frames)/16)):
        subset=frames[page*16:(page+1)*16]
        image=Image.new("RGB",(4*tile_w,30+4*tile_h),"#f7f7f5");draw=ImageDraw.Draw(image)
        draw.text((8,6),f"{path.name} | original PTS seconds | page {page+1}",fill="black")
        for n,(time,pic) in enumerate(subset):
            x,y=(n%4)*tile_w,28+(n//4)*tile_h
            image.paste(pic,(x,y));draw.text((x+5,y+tile_h-23),f"{time:.3f}s",fill="black")
        dest=safe(folder/f"page_{page+1:02d}.jpg");image.save(dest,quality=88)
        sheets.append(dest.relative_to(ROOT).as_posix())
    sheet=Image.new("RGB",(4*tile_w,30+3*tile_h),"white");draw=ImageDraw.Draw(sheet)
    draw.text((8,5),f"{path.name} | {duration:.3f}s | capture metadata {metadata['creation_time']}",fill="black")
    for n,(time,pic) in enumerate(overview_frames[:12]):
        x,y=(n%4)*tile_w,28+(n//4)*tile_h
        sheet.paste(pic,(x,y));draw.text((x+5,y+tile_h-23),f"{time:.3f}s",fill="black")
    dest=safe(OUT/(path.stem+"_overview.jpg"));sheet.save(dest,quality=90)
    return dict(decoded_frames=decoded,review_frames=len(frames),review_sheets=sheets,
                overview=dest.relative_to(ROOT).as_posix(),sampled_pts_s=times)


def prepare(source):
    records=[]
    for original in scan(source):
        code=sha(original)
        dest=safe(RAW/original.name)
        if dest.exists():
            if sha(dest)!=code:raise ValueError(f"Conflicting existing media: {dest}")
        else:shutil.copyfile(original,dest)
        assert sha(dest)==code
        with av.open(str(dest)) as c:
            s=c.streams.video[0]
            duration=float(c.duration/av.time_base) if c.duration else float(s.duration*s.time_base)
            record=dict(name=dest.name,path=dest.relative_to(ROOT).as_posix(),bytes=dest.stat().st_size,sha256=code,
                duration_s=duration,width=s.width,height=s.height,fps=float(s.average_rate),
                creation_time=c.metadata.get("creation_time"),container_metadata=dict(c.metadata),
                video_metadata=dict(s.metadata),audio_streams=len(c.streams.audio))
        record.update(thumbnails(dest,record))
        if record["audio_streams"] and dest.name not in excluded_review_names():
            features=audio_features(dest)
            np.savez_compressed(safe(OUT/(dest.stem+"_audio.npz")),**features)
        records.append(record)
        print("Archived/extracted",dest.name,record["duration_s"],flush=True)
    write("media.json",dict(source_root=str(source),records=records,source_program_sha256=sha(Path(__file__)),
        note="Original MP4 bytes copied and independently hashed; source untouched. Metadata creation time is not a verified capture clock. Full frames decoded, 1s review sheets plus overview frames retained."))


def traces():
    summary=json.loads((ROOT/"out/todays_tests_20261104/summary.json").read_text(encoding="utf-8"))
    result=[]
    for record in summary["sources"]:
        if not record["intervals"]:continue
        row=record["intervals"][0]
        if not row["powered_s"]:continue
        cache=json.loads((ROOT/f"out/todays_tests_20261104/native_{record['id']}.json").read_text(encoding="utf-8"))
        tr=cache["traces"][0]
        # Absolute native listing time is only an approximate wall-time prior;
        # fit identities from multi-event motor/audio structure independently.
        start=dt.datetime.fromisoformat(row["approximate_start_kst"]).timestamp()
        result.append(dict(id=record["id"],wall_start=start,time=np.array(tr["time"]),
                           motor=np.array(tr["motor"]),tilt=np.array(tr["tilt"]),rate=np.array(tr["rate"])))
    return result


def match():
    """Search every clip against every flight, allowing observed outside-arm silence.

    Audio loudness is not calibrated thrust/RPM. Competing matches are retained.
    """
    media=json.loads((OUT/"media.json").read_text(encoding="utf-8"))["records"]
    logs=traces();rows=[]
    for record in media:
        if record["duration_s"]<3:
            rows.append(dict(video=record["name"],status="too_short_for_audio_identity",candidates=[]));continue
        audio=np.load(OUT/(Path(record["name"]).stem+"_audio.npz"))
        t=audio["t"];signal=gaussian_filter1d(audio["high"],2.)
        y=(signal-signal.mean())/max(float(signal.std()),1e-9)
        da=np.gradient(gaussian_filter1d(signal,4.))
        da=(da-da.mean())/max(float(da.std()),1e-9)
        candidates=[]
        for log in logs:
            n=len(log["time"]);duration=log["time"][-1]
            offsets=np.arange(-record["duration_s"]+3,duration-3,.05)
            query=offsets[0]+t[0]+np.arange(len(offsets)+len(t)-1)*.05
            motor=np.interp(query,log["time"],log["motor"],left=0.,right=0.)
            derivative=np.gradient(gaussian_filter1d(motor,4.))
            def window_sum(value):
                total=np.r_[0.,np.cumsum(value)]
                return total[len(t):]-total[:-len(t)]
            sigma=np.sqrt(np.maximum(0.,window_sum(motor**2)/len(t)-(window_sum(motor)/len(t))**2))
            sd=np.sqrt(np.maximum(0.,window_sum(derivative**2)/len(t)-(window_sum(derivative)/len(t))**2))
            corr=correlate(motor,y,mode="valid",method="fft")/len(t)/np.maximum(sigma,1e-9)
            dc=correlate(derivative,da,mode="valid",method="fft")/len(t)/np.maximum(sd,1e-9)
            valid=(window_sum((motor>.2).astype(float))>=min(60,len(t)*.2))&(sigma>=.03)
            options=[]
            for k in np.flatnonzero(valid):
                offset=float(offsets[k])
                options.append(dict(ulog_id=log["id"],offset_s=offset,
                    score=float(.6*corr[k]+.4*dc[k]),level_correlation=float(corr[k]),transition_correlation=float(dc[k]),
                    video_to_wall_epoch_s=float(log["wall_start"]+offset)))
            options.sort(key=lambda r:r["score"],reverse=True)
            if options:candidates.append(options[0])
        candidates.sort(key=lambda r:r["score"],reverse=True)
        created=dt.datetime.fromisoformat(record["creation_time"].replace("Z","+00:00")).timestamp() if record["creation_time"] else None
        for row in candidates:
            row["wall_minus_creation_s"]=None if created is None else row["video_to_wall_epoch_s"]-created
        rows.append(dict(video=record["name"],status="candidate_only_not_reviewed",candidates=candidates))
        print(record["name"],[(r["ulog_id"],round(r["offset_s"],2),round(r["score"],3),round(r["wall_minus_creation_s"],1)) for r in candidates[:3]],flush=True)
    write("audio_candidates.json",dict(rows=rows,definition="log seconds after arm = video PTS + offset_s",
        method="50 ms high-frequency audio energy + transitions versus native motor commands; all flights compete. No final identity/precision claim before visual review."))


def motion_features(path):
    """Rotation-aware central image change with estimated camera motion removed.

    This intentionally returns image evidence, not body angle, thrust or line
    tension. People, shadows and an occluded body remain confounders.
    """
    import cv2
    result={k:[] for k in ("t","energy","moving_fraction","camera_px","background_inliers")}
    prev=None;last=-1.
    with av.open(str(path)) as container:
        for frame in container.decode(video=0):
            if frame.pts is None:continue
            time=float(frame.pts*frame.time_base)
            if time-last<.095:continue
            last=time
            picture=frame.to_image()
            rotation=int(getattr(frame,"rotation",0))
            if rotation:picture=picture.rotate(rotation,expand=True)
            gray=cv2.cvtColor(np.asarray(picture),cv2.COLOR_RGB2GRAY)
            gray=cv2.resize(gray,None,fx=360/gray.shape[1],fy=360/gray.shape[1])
            h,w=gray.shape
            x0,x1,y0,y1=int(.29*w),int(.70*w),int(.46*h),int(.84*h)
            if prev is not None:
                mask=np.zeros_like(prev)
                # Ceiling / distant top wall and bottom floor avoid the person
                # next to the vehicle as much as possible; no perfect separation.
                mask[:int(.43*h),:]=255;mask[int(.92*h):,:]=255
                points=cv2.goodFeaturesToTrack(prev,160,.015,7,mask=mask)
                warped=prev;displacement=np.nan;inliers=0
                if points is not None:
                    nxt,status,_=cv2.calcOpticalFlowPyrLK(prev,gray,points,None)
                    keep=status.ravel()==1
                    if keep.sum()>=10:
                        matrix,good=cv2.estimateAffinePartial2D(points[keep],nxt[keep],method=cv2.RANSAC,
                            ransacReprojThreshold=2.)
                        if matrix is not None:
                            warped=cv2.warpAffine(prev,matrix,(w,h))
                            displacement=float(np.linalg.norm(matrix[:,2]));inliers=int(good.sum())
                delta=np.abs(gray[y0:y1,x0:x1].astype(float)-warped[y0:y1,x0:x1])
                k=max(20,int(delta.size*.025))
                values=(time,float(np.partition(delta.ravel(),-k)[-k:].mean()),
                        float((delta>20).mean()),displacement,inliers)
                for name,value in zip(result,values):result[name].append(value)
            prev=gray
    return {key:np.asarray(value) for key,value in result.items()}


def features():
    metadata=json.loads((OUT/"media.json").read_text(encoding="utf-8"))
    for record in metadata["records"]:
        if record["duration_s"]<3:continue
        dest=safe(OUT/(Path(record["name"]).stem+"_motion.npz"))
        np.savez_compressed(dest,**motion_features(ROOT/record["path"]))
        print("Image-motion evidence",record["name"],flush=True)


ASSOCIATIONS={3855:(109,1.50),3856:(110,8.36),3858:(111,10.38),3859:(113,-.83),
              3860:(114,1.19),3861:(115,-1.19),3862:(116,7.05),3863:(117,3.46),
              3864:(118,6.78),3865:(119,-17.95)}


def alignment_plots():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    logs={row["id"]:row for row in traces()}
    for number,(ident,offset) in ASSOCIATIONS.items():
        name=f"IMG_{number}"
        audio=np.load(OUT/(name+"_audio.npz"));log=logs[ident]
        fig,axs=plt.subplots(3,1,figsize=(13,7),sharex=True)
        for key in ("low","mid","high"):
            axs[0].plot(audio["t"],gaussian_filter1d(audio[key],2.),lw=.8,label=key)
        axs[0].legend(ncol=3,fontsize=8);axs[0].set_ylabel("Audio dB (uncalibrated)")
        axs[1].plot(log["time"]-offset,log["motor"],color="#21766a",lw=1)
        axs[1].set_ylabel("Motor request")
        axs[2].plot(log["time"]-offset,log["tilt"],lw=1,label="Native tilt (deg)")
        right=axs[2].twinx()
        path=OUT/(name+"_motion.npz")
        if path.exists():
            motion=np.load(path)
            right.plot(motion["t"],motion["energy"],color="#cf7946",lw=.6,alpha=.7)
            right.set_ylabel("Stabilized image-change proxy",color="#cf7946")
        axs[2].set_ylabel("Tilt (deg)");axs[2].set_xlabel("Original video PTS (s)")
        for axis in axs:axis.grid(alpha=.2)
        axs[0].set_title(f"{name} -> U{ident} | candidate reviewed offset {offset:+.2f}s | not a shared clock")
        axs[-1].set_xlim(0,audio["t"][-1]);fig.tight_layout()
        fig.savefig(safe(OUT/(name+"_alignment.png")),dpi=130);plt.close(fig)


def selected_frames(path,times,name,crop=None,columns=4):
    """Explicit diagnostic frame sheet; caption is source PTS, never log time."""
    times=sorted(set(float(t) for t in times));found=[];index=0
    with av.open(str(path)) as container:
        for frame in container.decode(video=0):
            if frame.pts is None:continue
            time=float(frame.pts*frame.time_base)
            if index>=len(times):break
            if time+1e-8<times[index]:continue
            pic=frame.to_image();rotation=int(getattr(frame,"rotation",0))
            if rotation:pic=pic.rotate(rotation,expand=True)
            if crop:
                w,h=pic.size;pic=pic.crop(tuple(int(x*y) for x,y in zip(crop,(w,h,w,h))))
            tile=ImageOps.contain(pic,(320,360))
            found.append((time,tile));index+=1
    rows=math.ceil(len(found)/columns)
    sheet=Image.new("RGB",(columns*322,35+rows*389),"white");draw=ImageDraw.Draw(sheet)
    draw.text((8,6),f"{path.name} | source PTS seconds | image crop {crop}",fill="black")
    for i,(time,pic) in enumerate(found):
        x,y=(i%columns)*322,32+(i//columns)*389
        sheet.paste(pic,(x,y));draw.text((x+4,y+362),f"{time:.3f} s",fill="black")
    sheet.save(safe(OUT/(name+".jpg")),quality=92)


def old_frames():
    """Review all old camera files without changing their published mapping."""
    reviewed=json.loads((ROOT/"docs/vehicle/data_catalog/video_sync_20261028.json").read_text(encoding="utf-8"))
    for row in reviewed["videos"]:
        path=ROOT/f"logs/video/20261011/KakaoTalk_20261011_{row['code']}.mp4"
        with av.open(str(path)) as c:
            duration=c.duration/av.time_base;s=c.streams.video[0]
            metadata=dict(duration_s=duration,creation_time=c.metadata.get("creation_time"))
        record=thumbnails(path,metadata)
        row.update(record);print("Old contact review sheets",row["code"],flush=True)
    write("old_review_sheets.json",reviewed)
    selected_frames(ROOT/"logs/video/20261011/KakaoTalk_20261011_034129245.mp4",
        np.arange(45,60.6,.5),"R6b_release_crossing",(.32,.30,.85,.76))
    selected_frames(ROOT/"logs/video/20261011/KakaoTalk_20261011_041645072.mp4",
        np.arange(75,87.5,.5),"R9_release_crossing",(.25,.28,.95,.77))


def window_label(record,start_log,end_log,annotation_margin=1.):
    """Classify a *complete* forecast window from frozen video-only annotations.

    No observed tilt, prediction error or rebound size is consulted. The clock
    window and annotation margin are both expanded, including a past 0.5 s load
    estimate. 'Clear' only means no visible active handling, never zero tension.
    """
    offset=record["offset_s"]
    start=start_log-offset-.5;end=end_log-offset
    tolerance=record["working_tolerance_s"]+annotation_margin
    if start-tolerance<0 or end+tolerance>record["duration_s"]:return "outside_reviewed_camera"
    if any(start<=b+tolerance and end>=a-tolerance for a,b in record["camera_unusable_intervals_pts_s"]):
        return "camera_unusable"
    if any(start<=x["end_pts_s"]+tolerance and end>=x["start_pts_s"]-tolerance
           for x in record["handling_intervals"]):return "visible_or_possible_handling"
    return "no_visible_active_handling"


def reviewed_records():
    review=json.loads((ROOT/"docs/vehicle/data_catalog/video_contact_review_20261104.json").read_text(encoding="utf-8"))
    media=json.loads((OUT/"media.json").read_text(encoding="utf-8"))["records"]
    old=json.loads((OUT/"old_review_sheets.json").read_text(encoding="utf-8"))["videos"]
    result=[]
    for row,source in zip(review["new_videos"],media):
        assert row["video"]==source["name"]
        record=dict(source,**row,era="November",run=f"U{row['ulog_id']}" if row["ulog_id"] else "setup")
        record["max_anchor_residual_s"]=max((abs(x["residual_s"]) for x in row["anchors"]),default=None)
        result.append(record)
    for row,source in zip(review["old_videos"],old):
        assert row["video"]==f"KakaoTalk_20261011_{source['code']}.mp4"
        path=ROOT/"logs/video/20261011"/row["video"]
        assert sha(path)==source["source_sha256"]
        with av.open(str(path)) as container:duration=container.duration/av.time_base
        result.append(dict(source,**row,era="October",path=path.relative_to(ROOT).as_posix(),
            sha256=source["source_sha256"],duration_s=duration,working_tolerance_s=source["tolerance_s"],
            camera_unusable_intervals_pts_s=[],ulog_id=None))
    return review,result


def annotated_scores(records):
    import pandas as pd
    flights={row["ulog_id"]:row for row in records if row["era"]=="November" and row["ulog_id"]}
    frame=pd.read_csv(ROOT/"out/session_model_20261104/forecast_errors.csv")
    all_rows=[]
    for margin in (.5,1.,1.5):
        copy=frame.copy();copy["annotation_margin_s"]=margin
        copy["video_category"]=[window_label(flights[int(r.ulog_id)],r.start_s,r.start_s+r.horizon_s,margin)
                                 for r in copy.itertuples()]
        all_rows.append(copy)
    annotated=pd.concat(all_rows,ignore_index=True)
    annotated.to_csv(safe(OUT/"video_conditioned_forecast_errors.csv"),index=False,lineterminator="\n")
    scores=[]
    for keys,group in annotated.groupby(["annotation_margin_s","split","method","horizon_s","video_category"]):
        margin,split,method,horizon,category=keys
        per_flight=group.groupby("ulog_id").tilt_error_deg.apply(lambda x:np.sqrt(np.mean(x**2)))
        scores.append(dict(annotation_margin_s=margin,split=split,method=method,horizon_s=horizon,
            video_category=category,n=len(group),flights=int(group.ulog_id.nunique()),
            pooled_rmse_deg=float(np.sqrt(np.mean(group.tilt_error_deg**2))),
            equal_flight_rmse_mean_deg=float(per_flight.mean()),median_error_deg=float(group.tilt_error_deg.median())))
    scores=pd.DataFrame(scores)
    scores.to_csv(safe(OUT/"video_conditioned_forecast_scores.csv"),index=False,lineterminator="\n")
    returns=pd.read_csv(ROOT/"out/todays_tests_20261104/all_neutral_returns.csv")
    for target in ("two_second","first_lobe"):
        # Indices belong to the detector's regular 100 Hz grid. Include the
        # *confirmation* of the first opposite lobe, not just its earlier peak.
        labels=[]
        for row in returns.itertuples():
            end=row.cross_s+2. if target=="two_second" else row.cross_s+(row.opposite_confirm_idx-row.cross_idx)*.01
            if not np.isfinite(end):labels.append("incomplete_or_uncrossed");continue
            labels.append(window_label(flights[int(row.ulog_id)],row.peak_s,end))
        returns[target+"_video_category"]=labels
    returns.to_csv(safe(OUT/"video_annotated_returns.csv"),index=False,lineterminator="\n")
    return annotated,scores,returns


def review_figures(records,scores):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    logs={row["id"]:row for row in traces()}
    fig,axes=plt.subplots(3,1,figsize=(12,9),gridspec_kw={"height_ratios":[1,1,1.15]})
    for axis,ident in zip(axes[:2],(114,119)):
        record=next(row for row in records if row["era"]=="November" and row["ulog_id"]==ident)
        log=logs[ident];time=log["time"]-record["offset_s"]
        axis.plot(time,log["tilt"],color="#246f8a",lw=1.1,label="Onboard estimated tilt")
        for k,interval in enumerate(record["handling_intervals"]):
            axis.axvspan(interval["start_pts_s"],interval["end_pts_s"],color="#d89545",alpha=.24,
                         label="Visible / possible hand or line handling" if k==0 else None)
        axis.set(xlim=(0,record["duration_s"]),ylim=(0,48),ylabel="Tilt (deg)",
                 title=f"{record['video']} / U{ident} | broad visual annotations; line tension unmeasured")
        axis.legend(loc="upper left",fontsize=8,ncol=2);axis.grid(alpha=.2)
        axis.set_xlabel("Original video presentation time (s)")
    subset=scores[(scores.annotation_margin_s==1)&(scores.split=="held_out")&(scores.horizon_s==1)]
    categories=["no_visible_active_handling","visible_or_possible_handling"]
    colors=["#246f8a","#a65f39","#738460"]
    for k,method in enumerate(("physical","past_constant","bounded_0.04")):
        values=[];counts=[]
        for category in categories:
            g=subset[(subset.method==method)&(subset.video_category==category)]
            values.append(float(g.pooled_rmse_deg.iloc[0]) if len(g) else np.nan)
            counts.append(int(g.n.iloc[0]) if len(g) else 0)
        axes[2].bar(np.arange(2)+(k-1)*.24,values,.22,label=method,color=colors[k])
        for x,y,n in zip(np.arange(2)+(k-1)*.24,values,counts):
            if np.isfinite(y):axes[2].text(x,y+.12,f"{y:.2f} / n={n}",ha="center",fontsize=8)
    axes[2].set_xticks((0,1),["No visible active handling\n(not verified zero line force)","Visible / possible handling"])
    axes[2].set_ylabel("1 s forecast pooled RMS error (deg)");axes[2].legend(fontsize=8)
    axes[2].set_title("Same frozen forecasts, held-out flights U115-U119; only video-based labels added")
    axes[2].grid(axis="y",alpha=.2);axes[2].margins(y=.2)
    fig.tight_layout()
    for suffix in ("png","svg"):fig.savefig(safe(OUT/("contact_audit_and_forecasts."+suffix)),dpi=150)
    plt.close(fig)


def axis_motion_census(records):
    """Separate lateral tilt from spin about the propeller/thrust axis."""
    import pickle
    import pandas as pd
    from flight_evidence import RUNS
    from flight_report import read
    # Trusted local analysis cache generated from the archived records by the
    # companion model study. Never load an externally supplied pickle here.
    import session_model_20261104  # Makes the cache's local project types available.
    with (ROOT/"out/session_model_20261104/prepared.pkl").open("rb") as stream:runs=pickle.load(stream)
    rows=[]
    for record in records:
        if record["run"]=="setup":continue
        if record["era"]=="November":
            run=runs[record["ulog_id"]];d=run["log"]
            time=d["time"];rates=np.degrees(run["omega"])
            source="native/GS-derived" if run["derived"] else "original Pi CSV"
        else:
            d=read(ROOT/("logs/pi/20261010_"+RUNS[record["run"]]+"/controller.csv"))
            time=d["t_s"]-d["t_s"][d["armed"]==1][0]
            rates=np.column_stack([d[f"rate_{axis}_dps"] for axis in "xyz"])
            source="original Pi CSV"
        active=(d["armed"]==1)&(d["phase"]==3)&(d["thrust_N"]>0)
        if not active.any():continue
        indices=np.flatnonzero(active);peak=indices[np.argmax(abs(rates[active,2]))]
        rows.append(dict(era=record["era"],run=record["run"],camera=record["video"],rate_source=source,
            lateral_rate_max_dps=float(np.linalg.norm(rates[active,:2],axis=1).max()),
            thrust_axis_rate_abs_max_dps=float(abs(rates[peak,2])),
            thrust_axis_rate_p99_dps=float(np.percentile(abs(rates[active,2]),99)),
            spin_peak_log_s=float(time[peak]),spin_peak_video_pts_s=float(time[peak]-record["offset_s"]),
            tilt_at_spin_peak_deg=float(d["tilt_deg"][peak])))
    pd.DataFrame(rows).to_csv(safe(OUT/"body_axis_motion.csv"),index=False,lineterminator="\n")


def excluded_review_names():
    review=json.loads((ROOT/"docs/vehicle/data_catalog/video_contact_review_20261104.json").read_text(encoding="utf-8"))
    return {row["video"] for group in ("new_videos","old_videos") for row in review[group]
            if row.get("include_in_review") is False}


def browser_media(records,only=None):
    """Make browser-compatible derivatives; retain full source presentation time."""
    import imageio_ffmpeg
    folder=safe(OUT/"browser_media");folder.mkdir(parents=True,exist_ok=True)
    manifest=OUT/"browser_media.json"
    saved=json.loads(manifest.read_text(encoding="utf-8")) if manifest.exists() else dict(records={})
    candidates=[r for r in records if r.get("include_in_review",True) and (only is None or r["video"]==only)]
    if only and not candidates:raise ValueError(f"Unknown included video: {only}")
    # Let the team watch the default example while remaining clips are built.
    candidates.sort(key=lambda r:(r.get("ulog_id")!=119,r.get("era")!="November",r["video"]))
    for r in candidates:
        source=safe(ROOT/r["path"]);source_sha=sha(source)
        if source_sha!=r["sha256"]:raise ValueError(f"Original hash changed: {r['video']}")
        name=r["era"]+"_"+source.stem+".webm";dest=safe(folder/name)
        old=saved["records"].get(r["path"],{})
        if old.get("source_sha256")==source_sha and dest.exists() and old.get("playback_sha256")==sha(dest):
            print("Browser copy already verified",r["video"],flush=True);continue
        command=[imageio_ffmpeg.get_ffmpeg_exe(),"-hide_banner","-loglevel","error","-nostdin","-y",
            "-i",str(source),"-map","0:v:0","-map","0:a:0?",
            "-vf","scale=540:-2:force_original_aspect_ratio=decrease,setsar=1",
            "-c:v","libvpx","-deadline","realtime","-cpu-used","6","-threads","4",
            "-b:v","1100k","-g","30","-pix_fmt","yuv420p","-fps_mode","passthrough",
            "-c:a","libopus","-b:a","64k","-ar","48000",str(dest)]
        print("Building browser copy",r["video"],flush=True)
        subprocess.run(command,check=True,capture_output=True)
        with av.open(str(source)) as c:
            source_first=next(c.decode(video=0));source_start=float(source_first.pts*source_first.time_base)
            source_duration=c.duration/av.time_base
        with av.open(str(dest)) as c:
            stream=c.streams.video[0];first=next(c.decode(video=0))
            playback_start=float(first.pts*first.time_base);duration=c.duration/av.time_base
            info=dict(codec=stream.codec_context.name,width=stream.width,height=stream.height)
        if abs(playback_start-source_start)>.04 or abs(duration-source_duration)>.1:
            raise ValueError(f"Browser copy changed camera time: {r['video']}")
        saved["records"][r["path"]]=dict(source_sha256=source_sha,playback_path=dest.relative_to(ROOT).as_posix(),
            playback_sha256=sha(dest),source_start_pts_s=source_start,playback_start_pts_s=playback_start,
            source_duration_s=source_duration,playback_duration_s=duration,**info)
        saved["method"]="Full-duration VP8/Opus browser copies; display rotation baked into pixels; source media and reviewed log offsets unchanged."
        write("browser_media.json",saved)
        print("Browser copy verified",r["video"],info,flush=True)


def preview_frame(record,time,path):
    """A display-rotated original frame, with no synthesized flight imagery."""
    with av.open(str(ROOT/record["path"])) as container:
        container.seek(int(max(0.,time-1.)*av.time_base),backward=True)
        for frame in container.decode(video=0):
            if frame.pts is None or float(frame.pts*frame.time_base)<time:continue
            picture=frame.to_image();rotation=int(getattr(frame,"rotation",0))
            if rotation:picture=picture.rotate(rotation,expand=True)
            picture=ImageOps.contain(picture,(360,640))
            picture.save(safe(path),quality=90)
            return float(frame.pts*frame.time_base)
    raise ValueError(f"No frame at {record['video']} {time}")


def build_highlights(records):
    import pandas as pd
    spec_path=ROOT/"docs/vehicle/data_catalog/session_highlights_20261104.json"
    spec=json.loads(spec_path.read_text(encoding="utf-8"))
    events=pd.read_csv(ROOT/"out/todays_tests_20261104/all_neutral_returns.csv")
    folder=safe(OUT/"posters");folder.mkdir(parents=True,exist_ok=True)
    result=[]
    for selected in spec["highlights"]:
        record=next(row for row in records if row.get("ulog_id")==selected["ulog_id"] and row["era"]=="November")
        trace=record["trace"];time=np.asarray(trace["time"])
        start,end=selected["video_start_s"],selected["video_end_s"]
        if not 0<=start<end<=record["duration_s"]:raise ValueError(selected["id"])
        mask=(time>=start+record["offset_s"])&(time<=end+record["offset_s"])
        if mask.sum()<100:raise ValueError(f"Insufficient actual data for {selected['id']}")
        values={key:np.asarray(trace[key],dtype=float)[mask] for key in ("tilt","rate","spin","voltage","rail")}
        metrics=dict(duration_s=end-start,tilt_max_deg=float(np.nanmax(values["tilt"])),
            tilt_rms_deg=float(np.sqrt(np.nanmean(values["tilt"]**2))),
            lateral_rate_max_dps=float(np.nanmax(values["rate"])),
            axial_rate_abs_max_dps=float(np.nanmax(abs(values["spin"]))),
            minimum_voltage_v=float(np.nanmin(values["voltage"])),
            command_rail_percent=float(100*np.nanmean(values["rail"])),samples=int(mask.sum()))
        row=dict(selected,metrics=metrics,video=record["video"],profile=record["profile"],
                 offset_s=record["offset_s"],working_tolerance_s=record["working_tolerance_s"],
                 trace_source=record["trace_source"],markers=list(selected["markers"]))
        if selected.get("event_id"):
            event=events[events.event_id==selected["event_id"]]
            if len(event)!=1:raise ValueError(selected["event_id"])
            e=event.iloc[0]
            row["event"]=dict(peak_deg=float(e.peak_projected_deg),cross_speed_dps=float(e.inward_dps),
                first_rebound_deg=float(e.opposite_peak_deg),peak_log_s=float(e.peak_s),cross_log_s=float(e.cross_s),
                rebound_log_s=float(e.cross_s+e.first_rebound_time_s))
            for key,label in (("peak_log_s","외란 꼭짓점"),("cross_log_s","직립 통과"),("rebound_log_s","첫 반대편 봉우리")):
                row["markers"].append(dict(video_s=row["event"][key]-record["offset_s"],label=label,kind="event"))
        poster=folder/(selected["id"]+".jpg")
        row["poster_pts_s"]=preview_frame(record,selected["poster_s"],poster)
        row["poster"]=poster.relative_to(ROOT).as_posix()
        result.append(row)
    write("highlights.json",dict(date_kst=spec["date_kst"],spec_sha256=sha(spec_path),
        method="Retrospective camera intervals with actual Pi/native data; no model forecast overlays or causal gain ranking.",
        highlights=result))
    return result


def recovered_pi_plot_run(record, fallback):
    """Use hash-verified recovered observations for display, leaving frozen models intact."""
    ident = record.get("ulog_id")
    if ident not in (113, 119):
        return fallback
    receipt = ROOT / "logs/bench/20261106_full_acquisition/pi_historical_manifest.json"
    inventory = ROOT / "out/todays_tests_20261104/summary.json"
    if not receipt.exists() or not inventory.exists():
        return fallback
    sources = json.loads(receipt.read_text(encoding="utf-8"))["files"]
    match = next((row for row in json.loads(inventory.read_text(encoding="utf-8"))["associations"]
                  if row["ulog_id"] == ident and row["candidates"]), None)
    if match is None:
        return fallback
    candidate = match["candidates"][0]
    relative = candidate["run"] + "/controller.csv"
    source = next((row for row in sources if row["path"] == relative), None)
    if source is None:
        return fallback
    if abs(candidate["duration_difference_s"]) > .05 or candidate["tilt_correlation"] < .99:
        raise ValueError("Recovered Pi/ULog association requires review")
    path = safe(ROOT / "logs/pi" / relative)
    if sha(path) != source["sha256"]:
        raise ValueError("Recovered Pi original differs from acquisition manifest")
    from flight_report import read
    log = read(path)
    armed = np.flatnonzero(log["armed"] == 1)
    if not len(armed):
        raise ValueError("Recovered source has no armed samples")
    time = log["t_s"] - log["t_s"][armed[0]]
    # Include the full camera interval, including pre-arm preparation when logged.
    mask = ((time >= record["offset_s"] - 1.) &
            (time <= record["offset_s"] + record["duration_s"] + 1.))
    trimmed = {key: value[mask] for key, value in log.items()}
    trimmed["time"] = time[mask]
    record["recovered_pi_source"] = path.relative_to(ROOT).as_posix()
    record["recovered_pi_sha256"] = source["sha256"]
    return dict(log=trimmed, derived=False,
                omega=np.deg2rad(np.column_stack([trimmed["rate_"+axis+"_dps"] for axis in "xyz"])))


def viewer(records):
    """The full-duration player component in the existing experiment atlas."""
    from flight_evidence import RUNS
    from flight_report import read
    import pickle
    import session_model_20261104
    spec=json.loads((ROOT/"docs/vehicle/data_catalog/session_highlights_20261104.json").read_text(encoding="utf-8"))
    selected_names={row["video"] for row in spec["presentation_selection"]}
    order={row["video"]:i for i,row in enumerate(spec["presentation_selection"])}
    records=sorted([row for row in records if row.get("include_in_review",True) and row["video"] in selected_names],key=lambda r:order[r["video"]])
    logs={row["id"]:row for row in traces()}
    with (ROOT/"out/session_model_20261104/prepared.pkl").open("rb") as stream:runs=pickle.load(stream)
    def values(array,places=4):
        rounded=np.round(np.asarray(array,dtype=float),places)
        if np.all(np.isfinite(rounded)):return rounded.tolist()
        return [float(x) if np.isfinite(x) else None for x in rounded]
    for record in records:
        if record["era"]=="November" and record["ulog_id"]:
            run=recovered_pi_plot_run(record,runs[record["ulog_id"]]);log=run["log"];native=logs[record["ulog_id"]]
            time=np.asarray(log["time"])
            cache=json.loads((ROOT/f"out/todays_tests_20261104/native_{record['ulog_id']}.json").read_text(encoding="utf-8"))["traces"][0]
            previous=np.clip(np.searchsorted(native["time"],time,side="right")-1,0,len(native["time"])-1)
            record["trace"]={key:values(array) for key,array in dict(time=time,tilt=log["tilt_deg"],
                rate=np.degrees(np.linalg.norm(run["omega"][:,:2],axis=1)),spin=np.degrees(run["omega"][:,2]),
                inner=log["gimbal_inner_deg"],outer=log["gimbal_outer_deg"],
                stick_forward=log["stick_forward"],stick_right=log["stick_right"],throttle=log["throttle"],
                motor_a=log["motor_a"],motor_b=log["motor_b"],voltage=log["battery_V"],
                motor=(log["motor_a"]+log["motor_b"])/2,
                active=(np.maximum(log["motor_a"],log["motor_b"])>.2).astype(float),
                rail=np.asarray(cache["servo_rail"])[previous]).items()}
            record["trace_source"]="PX4 원본 + 지상국 연결" if run["derived"] else "Pi 원본 controller.csv"
            record["sample_hz"]=float(1/np.median(np.diff(time)))
            record["profile"]={109:"3 / 6 / 3.5",110:"3 / 6 / 3.5",111:"3 / 6 / 3.5",119:"2.25 / 9 / 5"}.get(record["ulog_id"],"2 / 8 / 5")
        elif record["era"]=="October":
            log=read(ROOT/("logs/pi/20261010_"+RUNS[record["run"]]+"/controller.csv"))
            origin=log["t_s"][log["armed"]==1][0]
            record["trace"]={key:values(array) for key,array in dict(time=log["t_s"]-origin,
                tilt=log["tilt_deg"],rate=np.hypot(log["rate_x_dps"],log["rate_y_dps"]),spin=log["rate_z_dps"],
                inner=log["gimbal_inner_deg"],outer=log["gimbal_outer_deg"],stick_forward=log["stick_forward"],
                stick_right=log["stick_right"],throttle=log["throttle"],motor_a=log["motor_a"],motor_b=log["motor_b"],
                voltage=log["battery_V"],motor=(log["motor_a"]+log["motor_b"])/2).items()}
            import csv
            with (ROOT/"docs/vehicle/data_catalog/runs.csv").open(encoding="utf-8",newline="") as f:
                meta=next(row for row in csv.DictReader(f) if row["path"]=="logs/pi/20261010_"+RUNS[record["run"]])
            record["trace_source"]="Pi 원본 controller.csv"
            record["profile"]=" / ".join(f"{float(meta[key]):g}" for key in ("kp_angle","kp_rate","command_lowpass_hz"))
            record["sample_hz"]=float(1/np.median(np.diff(log["t_s"])))
        else:record["trace"]={key:[] for key in ("time","tilt","rate","motor")}
    media_manifest=OUT/"browser_media.json"
    media=json.loads(media_manifest.read_text(encoding="utf-8"))["records"] if media_manifest.exists() else {}
    for record in records:
        compatible=media.get(record["path"])
        if compatible and compatible["source_sha256"]==record["sha256"]:
            path=safe(ROOT/compatible["playback_path"])
            if path.is_file() and sha(path)==compatible["playback_sha256"]:
                record["playback_path"]=compatible["playback_path"]
    payload=json.dumps(records,ensure_ascii=False,allow_nan=False).replace("</","<\\/")
    highlights=build_highlights(records)
    write("replay_data.json",dict(records=records,highlights=highlights,presentation_selection=spec["presentation_selection"],full_duration=True))
    highlight_payload=json.dumps(highlights,ensure_ascii=False,allow_nan=False).replace("</","<\\/")
    template=(ROOT/"tools/analysis/session_video_review.html").read_text(encoding="utf-8")
    new_count=sum(row["era"]=="November" for row in records)
    old_count=sum(row["era"]=="October" for row in records)
    template=template.replace("__COUNT_SUMMARY__",f"새 시험 영상 {new_count}개 · 과거 영상 {old_count}개 / 원본 영상과 로그를 같은 사건 시각으로 탐색합니다.")
    safe(OUT/"player.html").write_text(template.replace("__RECORDS__",payload).replace("__HIGHLIGHTS__",highlight_payload),encoding="utf-8",newline="\n")
    redirect='''<!doctype html><html lang="ko"><meta charset="utf-8"><title>TVC 통합 실험 기록</title><p><a href="../visual_review_20261028/index.html#explore">전체 영상과 라이브 플롯 열기</a></p><script>const h=location.hash.slice(1),run=({plus_return:'U119',stick_tracking:'U113'})[h]||(['R9','R6b','R7','R11'].includes(h)?h:'U119');location.replace('../visual_review_20261028/index.html?run='+encodeURIComponent(run)+'#explore');</script></html>'''
    safe(OUT/"index.html").write_text(redirect,encoding="utf-8",newline="\n")
    safe(OUT/"OPEN_REVIEW.cmd").write_text('@echo off\r\ncall "%~dp0..\\visual_review_20261028\\START_REVIEW.cmd"\r\n',encoding="utf-8",newline="")
    write("viewer_build.json",dict(program_sha256=sha(Path(__file__)),template_sha256=sha(ROOT/"tools/analysis/session_video_review.html"),
        source_cache_sha256=sha(ROOT/"out/session_model_20261104/prepared.pkl"),
        highlight_spec_sha256=sha(ROOT/"docs/vehicle/data_catalog/session_highlights_20261104.json"),
        browser_media_sha256=sha(media_manifest) if media_manifest.exists() else None,
        viewer_sha256=sha(OUT/"index.html"),records=len(records),highlights=len(highlights),
        player_sha256=sha(OUT/"player.html"),replay_data_sha256=sha(OUT/"replay_data.json"),
        frame_source="Original display-rotated camera frames",raw_plot_source="Actual archived Pi/native observations, no physical-model predictions"))
    from visual_review import prepare as prepare_atlas
    prepare_atlas()


def publish():
    review,records=reviewed_records()
    annotated,scores,returns=annotated_scores(records)
    review_figures(records,scores)
    axis_motion_census(records)
    # The catalogue contains metadata and annotations; traces are a derived UI
    # payload, not another authoritative copy of the original records.
    catalogue=dict(date_kst="2026-11-04",clock_equation="log seconds after arm = video PTS + offset_s",
        no_shared_clock=True,force_measured=False,review_annotations_sha256=sha(ROOT/"docs/vehicle/data_catalog/video_contact_review_20261104.json"),
        source_program_sha256=sha(Path(__file__)),new_clip_count=11,old_video_count=15,old_photo_count=2,
        short_unassigned_clips=[row["video"] for row in records if row["run"]=="setup"],
        review_clip_count=sum(row.get("include_in_review",True) for row in records),
        excluded_from_review=sorted(excluded_review_names()),videos=records,
        scope="Broad visual intervals; no claim that every sub-second hit was resolved, or that no visible handling establishes zero line force.",
        forecast_conditions="Frozen model/gain parameters and forecasts. Video-only full-window labels, prior 0.5 s included, 1 s annotation margin plus each clock tolerance; 0.5/1.5 s margin sensitivity retained.")
    dest=ROOT/"docs/vehicle/data_catalog/video_session_20261104.json"
    safe(dest).write_text(json.dumps(catalogue,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8",newline="\n")
    # 'viewer's additional trace fields must not mutate the metadata catalogue.
    viewer(records)
    write("publication.json",dict(catalogue_sha256=sha(dest),annotations_sha256=catalogue["review_annotations_sha256"],
        viewer_sha256=sha(OUT/"index.html"),forecast_source_sha256=sha(ROOT/"out/session_model_20261104/forecast_errors.csv"),
        output_forecast_rows=len(annotated),event_rows=len(returns),
        review_clip_count=catalogue["review_clip_count"],excluded_from_review=catalogue["excluded_from_review"],
        sources_verified=[dict(path=row["path"],sha256=row["sha256"]) for row in records],
        original_bytes_verified=all(sha(ROOT/row["path"])==row["sha256"] for row in records)))
    print("Published",len(records),"camera records;",len(annotated),"labeled forecast rows;",len(returns),"returns",flush=True)


def main():
    parser=argparse.ArgumentParser();parser.add_argument("stage",choices=("prepare","frames","match","features","plots","old_frames","publish","viewer","web_media"));parser.add_argument("--source",type=Path)
    parser.add_argument("--video",help="Build a browser copy of this included filename only")
    args=parser.parse_args()
    for p in (RAW,OUT):safe(p).mkdir(parents=True,exist_ok=True)
    if args.stage=="prepare":
        if args.source is None:raise ValueError("--source required")
        prepare(args.source)
    elif args.stage=="frames":
        metadata=json.loads((OUT/"media.json").read_text(encoding="utf-8"))
        for record in metadata["records"]:
            record.update(thumbnails(ROOT/record["path"],record));print("Display frames",record["name"],flush=True)
        write("media.json",metadata)
    elif args.stage=="match":match()
    elif args.stage=="features":features()
    elif args.stage=="plots":alignment_plots()
    elif args.stage=="old_frames":old_frames()
    elif args.stage=="publish":publish()
    elif args.stage=="web_media":
        _,records=reviewed_records();browser_media(records,args.video)
    elif args.stage=="viewer":
        _,records=reviewed_records();viewer(records)
        print("Built full-duration player in the existing experiment atlas",flush=True)


if __name__=="__main__":main()
