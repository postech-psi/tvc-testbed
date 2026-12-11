"""Preserve and inspect November 6 source videos; no original is rewritten.

Stages: prepare SOURCE, web, match. Camera identity/offset remains evidence based.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess

import av
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageOps
from scipy.ndimage import gaussian_filter1d
from scipy.signal import correlate

from video_sync import audio_features

ROOT = Path(__file__).resolve().parents[2]
RAW = ROOT / 'logs/video/20261106'
OUT = ROOT / 'out/session_video_20261106'


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def safe(path):
    if not path.resolve().is_relative_to(ROOT):
        raise ValueError(path)
    for p in (path, *path.parents):
        if p == ROOT:
            break
        if p.is_symlink() or os.path.isjunction(p):
            raise ValueError(p)
    return path


def write(name, value):
    OUT.mkdir(parents=True, exist_ok=True)
    safe(OUT/name).write_text(json.dumps(value, ensure_ascii=False, indent=2,
        allow_nan=False)+'\n', encoding='utf-8', newline='\n')


def inspect(path, duration):
    targets = np.unique(np.r_[np.arange(0, duration, 2.), np.linspace(0, max(0,duration-.1),12)])
    frames, index, decoded = [], 0, 0
    with av.open(str(path)) as c:
        c.streams.video[0].codec_context.thread_count = 2
        for frame in c.decode(video=0):
            decoded += 1
            if frame.pts is None:
                continue
            t = float(frame.pts * frame.time_base)
            if index >= len(targets) or t + 1e-7 < targets[index]:
                continue
            rotation = int(getattr(frame, 'rotation', 0))
            picture = frame.to_image().rotate(rotation, expand=True) if rotation else frame.to_image()
            tile = ImageOps.contain(picture, (216, 384))
            while index < len(targets) and t + 1e-7 >= targets[index]:
                frames.append((t, tile.copy())); index += 1
    folder = safe(OUT/'frames'/path.stem); folder.mkdir(parents=True, exist_ok=True)
    sheets = []
    for page in range(math.ceil(len(frames)/16)):
        sheet = Image.new('RGB', (4*220, 30+4*408), 'white')
        draw = ImageDraw.Draw(sheet)
        draw.text((5,5), path.name + ' | original video PTS seconds', fill='black')
        for i,(t,picture) in enumerate(frames[page*16:(page+1)*16]):
            x,y = i%4*220,30+i//4*408
            sheet.paste(picture,(x,y));draw.text((x+4,y+387),f'{t:.3f}s',fill='black')
        dest = safe(folder/f'page_{page+1:02d}.jpg');sheet.save(dest,quality=88)
        sheets.append(dest.relative_to(ROOT).as_posix())
    indices = np.linspace(0,max(0,len(frames)-1),12).astype(int)
    overview = Image.new('RGB',(4*220,30+3*408),'white');draw=ImageDraw.Draw(overview)
    draw.text((5,5),path.name+' | complete-clip overview',fill='black')
    for i,n in enumerate(indices):
        t,picture=frames[n];x,y=i%4*220,30+i//4*408
        overview.paste(picture,(x,y));draw.text((x+4,y+387),f'{t:.3f}s',fill='black')
    dest=safe(OUT/(path.stem+'_overview.jpg'));overview.save(dest,quality=90)
    poster=safe(OUT/(path.stem+'_poster.jpg'));frames[len(frames)//2][1].save(poster,quality=92)
    return dict(decoded_frames=decoded,review_sheets=sheets,
                overview=dest.relative_to(ROOT).as_posix(),
                poster_url='/'+poster.relative_to(ROOT).as_posix())


def prepare(source):
    RAW.mkdir(parents=True,exist_ok=True);OUT.mkdir(parents=True,exist_ok=True)
    records=[]
    sources=[p for p in sorted(source.iterdir()) if p.is_file() and not p.is_symlink() and p.suffix.lower()=='.mp4']
    for original in sources:
        digest=sha(original); dest=safe(RAW/original.name)
        if dest.exists():
            assert sha(dest)==digest, 'Conflicting archived video'
        else:
            shutil.copyfile(original,dest)
        assert sha(dest)==digest
        with av.open(str(dest)) as c:
            s=c.streams.video[0]
            duration=float(c.duration/av.time_base)
            record=dict(id=dest.stem,name=dest.name,path=dest.relative_to(ROOT).as_posix(),
                original_url='/'+dest.relative_to(ROOT).as_posix(),playback_url=None,
                bytes=dest.stat().st_size,sha256=digest,duration_s=duration,
                width=s.width,height=s.height,fps=float(s.average_rate),
                creation_time=c.metadata.get('creation_time'),audio_streams=len(c.streams.audio))
        record.update(inspect(dest,duration))
        if record['audio_streams']:
            np.savez_compressed(safe(OUT/(dest.stem+'_audio.npz')),**audio_features(dest))
        records.append(record)
        write('media.json',dict(records=records,complete=len(records)==len(sources),
              note='Original bytes preserved and full video frames decoded. Forwarded filenames are not verified capture times.'))
        print('PRESERVED',dest.name,duration,flush=True)


def web():
    import imageio_ffmpeg
    saved=json.loads((OUT/'media.json').read_text(encoding='utf-8'))
    folder=safe(OUT/'browser_media');folder.mkdir(parents=True,exist_ok=True)
    for r in saved['records']:
        source=safe(ROOT/r['path']); assert sha(source)==r['sha256']
        dest=safe(folder/(Path(r['name']).stem+'.webm'))
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-hide_banner','-loglevel','error','-nostdin','-y',
            '-i',str(source),'-map','0:v:0','-map','0:a:0?',
            '-vf','scale=360:-2:force_original_aspect_ratio=decrease,setsar=1',
            '-c:v','libvpx','-deadline','realtime','-cpu-used','6','-threads','2','-b:v','950k',
            '-g','30','-pix_fmt','yuv420p','-fps_mode','passthrough',
            '-c:a','libopus','-b:a','64k','-ar','48000',str(dest)],check=True)
        with av.open(str(source)) as c:
            frame=next(c.decode(video=0));source_first=float(frame.pts*frame.time_base)
        with av.open(str(dest)) as c:
            frame=next(c.decode(video=0));first=float(frame.pts*frame.time_base)
            duration=c.duration/av.time_base
            assert abs(first-source_first)<.04 and abs(duration-r['duration_s'])<.1
        r.update(playback_url='/'+dest.relative_to(ROOT).as_posix(),playback_sha256=sha(dest),
                 playback_duration_s=duration,source_start_pts_s=source_first,playback_start_pts_s=first,
                 playback_codec='VP8/Opus')
        write('media.json',saved)
        print('WEB',r['name'],flush=True)


def traces():
    manifest=json.loads((ROOT/'logs/bench/20261106_full_acquisition/pi_remote_manifest.json').read_text())
    ids=[[125,126],[132,133,134],[135],[136],[139]]
    output=[]
    for r,group in zip([r for r in manifest['runs'] if r['selected']],ids):
        path=ROOT/'logs/pi'/r['name']/'controller.csv'
        d=pd.read_csv(path,comment='#',usecols=['t_s','armed','motor_a','motor_b'])
        t=d.t_s.to_numpy();motor=(d.motor_a.to_numpy()+d.motor_b.to_numpy())/2
        for uid,interval in zip(group,r['armed_intervals_t_s']):
            start,end=map(float,interval); mask=(t>=start-10)&(t<=end+10)
            output.append(dict(id=uid,t=t[mask]-start,motor=np.where(d.armed.to_numpy()[mask]==1,motor[mask],0.),duration=end-start))
    return output


def match():
    media=json.loads((OUT/'media.json').read_text(encoding='utf-8'))['records'];logs=traces();rows=[]
    for record in media:
        audio=np.load(OUT/(Path(record['name']).stem+'_audio.npz'))
        t=audio['t'];signal=gaussian_filter1d(audio['high'],2.)
        y=(signal-signal.mean())/max(float(signal.std()),1e-9)
        da=np.gradient(gaussian_filter1d(signal,4.));da=(da-da.mean())/max(float(da.std()),1e-9)
        candidates=[]
        for log in logs:
            offsets=np.arange(-record['duration_s']+3,log['duration']-3,.05)
            query=offsets[0]+t[0]+np.arange(len(offsets)+len(t)-1)*.05
            motor=np.interp(query,log['t'],log['motor'],left=0.,right=0.)
            derivative=np.gradient(gaussian_filter1d(motor,4.))
            def windows(v):
                a=np.r_[0.,np.cumsum(v)];return a[len(t):]-a[:-len(t)]
            sigma=np.sqrt(np.maximum(0.,windows(motor**2)/len(t)-(windows(motor)/len(t))**2))
            sd=np.sqrt(np.maximum(0.,windows(derivative**2)/len(t)-(windows(derivative)/len(t))**2))
            corr=correlate(motor,y,mode='valid',method='fft')/len(t)/np.maximum(sigma,1e-9)
            dc=correlate(derivative,da,mode='valid',method='fft')/len(t)/np.maximum(sd,1e-9)
            valid=(windows((motor>.2).astype(float))>=min(60,len(t)*.2))&(sigma>=.03)
            scores=.6*corr+.4*dc
            choices=np.flatnonzero(valid)
            if len(choices):
                k=choices[np.argmax(scores[choices])]
                candidates.append(dict(run_id='U'+str(log['id']),offset_s=float(offsets[k]),score=float(scores[k]),
                    level_correlation=float(corr[k]),transition_correlation=float(dc[k])))
        candidates.sort(key=lambda r:r['score'],reverse=True)
        rows.append(dict(video_id=record['id'],name=record['name'],candidates=candidates))
        print(record['name'],[(r['run_id'],round(r['offset_s'],2),round(r['score'],3)) for r in candidates[:4]],flush=True)
    write('audio_candidates.json',dict(definition='log_t seconds after arm = video PTS + offset_s',records=rows,
          note='All eight flights compete. Audio levels are affected by camera distance; candidates do not establish identity without visual/event review.'))


def publish():
    """Publish reviewed mapping evidence separately from generated candidate rankings."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    review=ROOT/'docs/vehicle/data_catalog/video_sync_20261106.json'
    data=json.loads(review.read_text(encoding='utf-8'))
    media=json.loads((OUT/'media.json').read_text(encoding='utf-8'))
    known={r['id']:r for r in media['records']}
    candidates={r['video_id']:r['candidates'] for r in json.loads((OUT/'audio_candidates.json').read_text())['records']}
    logs={'U'+str(r['id']):r for r in traces()}
    for row in data['records']:
        assert row['video_id'] in known
        row['candidates']=candidates[row['video_id']]
        r=known[row['video_id']]
        audio=np.load(OUT/(r['id']+'_audio.npz'))
        selections=([dict(run_id=row['run_id'],offset_s=row['offset_s'])] if row['run_id'] else candidates[r['id']][:3])
        fig,axes=plt.subplots(len(selections),1,figsize=(11,3*len(selections)),squeeze=False)
        for ax,choice in zip(axes.ravel(),selections):
            trace=logs[choice['run_id']];offset=choice['offset_s'];t=audio['t']
            energy=gaussian_filter1d(audio['high'],2);energy=(energy-np.percentile(energy,5))/max(np.ptp(energy),1e-9)
            ax.plot(t,energy,label='Microphone high-frequency energy (scaled)',color='#2376b5',lw=1)
            ax.plot(trace['t']-offset,trace['motor'],label='Mean commanded motor fraction',color='#d88711',lw=1)
            ax.set_xlim(0,r['duration_s']);ax.set_title(f"{choice['run_id']} | log t = video t + {offset:.2f} s | "+('reviewed approximate match' if row['run_id'] else 'UNCONFIRMED candidate'))
            ax.set_xlabel('Original video seconds');ax.grid(alpha=.25);ax.legend(fontsize=8,loc='upper right')
        fig.tight_layout();dest=safe(OUT/(r['id']+'_alignment.png'));fig.savefig(dest,dpi=160);plt.close(fig)
        row['alignment_plot_url']='/'+dest.relative_to(ROOT).as_posix()
        row['name']=r['name'];row['duration_s']=r['duration_s']
    data['review_source_sha256']=sha(review)
    write('matches.json',data)
    print('Published',len(data['records']),'video matches/candidate records',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=['prepare','web','match','publish']);parser.add_argument('source',nargs='?')
    args=parser.parse_args()
    if args.stage=='prepare':prepare(Path(args.source))
    elif args.stage=='web':web()
    elif args.stage=='match':match()
    else:publish()
