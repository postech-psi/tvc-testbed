"""Build the local visual experiment atlas from preserved camera and Pi records.

Outputs go to out/visual_review_20261028. Source photos/MP4/CSV are read-only.
The published synchronization manifest, not filename time, controls overlays.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import av
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageOps

from archive_audit import sha
from flight_evidence import RUNS
from flight_report import read
from verify_cleanup import local

ROOT=Path(__file__).resolve().parents[2]
OUT=local('out/visual_review_20261028')
BLUE='#194A70';TEAL='#087F79';ORANGE='#CA662B';INK='#1A2C3D';PALE='#F2F6FA'
NAMES={
 'R2':('Baseline stick response','Half-weight thrust on the overhead line; later hand contact.'),
 'R3':('Candidate under hand disturbances','The candidate ran, but the hand pushes were not matched to R2.'),
 'R4':('First pilot-throttle hover attempt','Floor restraints remained a possible interaction; large axial spin followed.'),
 'R5':('Repeat with axial torque capped','The 0.04 N m roll cap was added; floor strings were still present.'),
 'R5b':('Stick response near weight thrust','Early stick inputs below the integral threshold were suppressed; later inputs passed.'),
 'R6':('A short, low-tilt powered rise','Floor strings removed. Upright motion preceded a large swing and tilt stop.'),
 'R6b':('Recovery after hand pushes','Supported stick responses, then repeated unmeasured physical pushes.'),
 'R7':('Two rises with the fast profile','Two short low-tilt intervals; a throttle cut between them and a final tilt stop.'),
 'R8b':('Fast profile with an estimate offset','A supported trial with a noted estimator offset, then a later reboot.'),
 'R9':('Flight and recovery with a slack safety line','The team confirms the overhead line was slack. Sustained quiet tracking and repeated recoveries make this the strongest available candidate demonstration; inputs were not matched to R6b.'),
 'R10':('Retuned, below lift-off thrust','A quiet supported run. The sequence landing message is not independent touchdown evidence.'),
 'R10b':('Retuned rise, then a swing','A short rising interval with pilot lean inputs before the later large excursion.'),
 'R11':('The power-collapse record','Retuned profile; pack voltage fell severely. Excluded from normal-voltage gain ranking.'),
}
CHAPTERS=[
 dict(date='August 13',title='Understand the gimbal',text='Bench chirps reveal servo resonance. These older measurements later help explain the moving motor stack.',source='docs/vehicle/gimbal_shake.md',image='docs/figures/gimbal_sweep_inner_standing.png'),
 dict(date='October 3-5',title='Build the vehicle and the recording chain',text='Power, RC, outputs and the Pi/PX4 link are brought up. Mass, geometry and inertia become model inputs.',source='docs/bringup_log.md',image=None),
 dict(date='October 6-7',title='Stop the fast shake',text='A roughly 12.8 Hz command/body oscillation appears with motors stopped. Lower gains plus a 3.5 Hz output filter suppress it in the tested fixtures.',source='docs/vehicle/gimbal_shake.md',image='docs/figures/gimbal_shake_before_after.png'),
 dict(date='October 7',title='The first floor lift-off diverges',text='Tilt reaches 25.10 degrees. The pilot stops the flight; impact follows. The original trim is not uniquely recoverable from this record.',source='docs/vehicle/first_hover_attempt.md',image='docs/figures/first_hover_attempt.png'),
 dict(date='October 10-11',title='Rebuild and recheck directions',text='The physical layout changes. Signed servo calibration is corrected; the new moment map stays identity and old CG feedforward is disabled.',source='docs/vehicle/frame_and_delay_validation.md',image='docs/figures/gimbal_axes_20261010.svg'),
 dict(date='October 11 / R2-R5b',title='Exercise commands while supported',text='Baseline and candidate run with stick inputs, hand pushes and changing restraints. These are not matched gain-comparison trials.',run='R2',source='docs/vehicle/research_archive_20261011.md',image=None),
 dict(date='October 11 / R6-R7',title='Achieve short controlled rises',text='The supplied videos show powered rises. Pi records preserve low-tilt intervals, followed by transitions and larger swings.',run='R7',source='docs/vehicle/research_archive_20261011.md',image=None),
 dict(date='October 11 / R8b-R10b',title='Demonstrate sustained recovery in R9',text='The team confirms R9 had a slack overhead safety line. Quiet tracking and repeated recoveries provide stronger evidence for the candidate than the earlier short rises alone; gain trials remain unmatched.',run='R9',source='docs/vehicle/r6b_r9_comparison_20261028.md',image=None),
 dict(date='October 11 / R11',title='Record the severe voltage collapse',text='The last run contains a 6.09 V minimum pack reading. It cannot be treated as a nominal-voltage controller test.',run='R11',source='docs/vehicle/research_archive_20261011.md',image=None),
 dict(date='October 15-28',title='Reconstruct the evidence',text='Canonical logs, source hashes, videos, missing-data records and model checks are assembled. This visual atlas connects the physical scenes to that evidence.',source='docs/vehicle/research_archive_20261011.md',image=None),
]


def write_json(path,value):
    local(str(path.relative_to(ROOT))).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


def frame_at(code,time):
    path=local('logs/video/20261011/KakaoTalk_20261011_'+code+'.mp4')
    with av.open(path) as c:
        s=c.streams.video[0];c.seek(int(max(time,0)/s.time_base),stream=s)
        for f in c.decode(s):
            if float(f.pts*s.time_base)>=time:return f.to_image(),float(f.pts*s.time_base)
        return f.to_image(),float(f.pts*s.time_base)


def load_data():
    sync=json.loads(local('docs/vehicle/data_catalog/video_sync_20261028.json').read_text())
    runs={}
    for k,suffix in RUNS.items():
        folder=local('logs/pi/20261010_'+suffix)
        d=read(folder/'controller.csv')
        t=d['t_s']-d['t_s'][d['armed']==1][0]
        err=np.hypot(d['err_x_deg'],d['err_y_deg'])
        err=np.where((d['phase']==3)&(d['thrust_N']>0),err,np.nan)
        channels=dict(t=t,tilt=d['tilt_deg'],error=err,rate=np.hypot(d['rate_x_dps'],d['rate_y_dps']),
                      voltage=d['battery_V'],fraction=d['thrust_N']/11.510073,
                      motor=(d['motor_a']+d['motor_b'])/2,inner=d['gimbal_inner_deg'],outer=d['gimbal_outer_deg'],
                      right=d['stick_right'],forward=d['stick_forward'],armed=d['armed'])
        # 20 Hz playback view; the full 100 Hz CSV remains primary.
        ix=np.r_[0,np.flatnonzero(np.diff(np.floor(t*20))>0)+1]
        js={name:[None if not np.isfinite(v) else round(float(v),4) for v in x[ix]] for name,x in channels.items()}
        meta=next(r for r in csv.DictReader(local('docs/vehicle/data_catalog/runs.csv').open()) if r['path']==folder.relative_to(ROOT).as_posix())
        runs[k]=dict(id=k,title=NAMES[k][0],description=NAMES[k][1],run=folder.name,
                     profile=meta['effective_profile'],gain=[float(meta[v]) for v in ['kp_angle','kp_rate','ki_rate']],
                     lowpass=float(meta['command_lowpass_hz']),duration=float(meta['armed_observed_s']),
                     maxTilt=float(meta['tilt_max_deg']),minVoltage=float(meta['battery_min_V']),channels=js,
                     original_csv='../../'+str((folder/'controller.csv').relative_to(ROOT)).replace('\\','/'))
    all_runs=list(csv.DictReader(local('docs/vehicle/data_catalog/runs.csv').open(encoding='utf-8',newline='')))
    evidence=json.loads(local('docs/vehicle/data_catalog/flight_evidence.json').read_text())
    comparison_path=local('docs/vehicle/data_catalog/r6b_r9_review_20261028.json')
    comparison=json.loads(comparison_path.read_text()) if comparison_path.exists() else None
    additional=[dict(label='R9-quiet',start_s=25.,end_s=33.,selection='Post-hoc video-led quiet window; team confirms safety line slack')] if comparison else []
    return dict(runs=runs,videos=sync['videos'],synchronization=sync,chapters=CHAPTERS,all_runs=all_runs,evidence=evidence,
                focused_comparison=comparison,additional_windows=additional)


def prepare():
    for name in ['assets','video','renders']:(OUT/name).mkdir(parents=True,exist_ok=True)
    data=load_data()
    media={Path(r['path']).stem.rsplit('_',1)[-1]:r for r in json.loads(local('docs/vehicle/data_catalog/media.json').read_text())}
    for v in data['videos']:
        code=v['code'];v['duration']=media[code]['duration_s']
        v['source']='../../logs/video/20261011/KakaoTalk_20261011_'+code+'.mp4'
        v['proxy']='video/'+code+'.mp4'
        poster_time=v.get('poster_s',2.)
        im,pts=frame_at(code,poster_time)
        im.thumbnail((1280,1000))
        im.save(OUT/'assets'/f'{code}.jpg',quality=92)
        v['poster']='assets/'+code+'.jpg';v['poster_pts_s']=pts
    # Preserve EXIF display orientation; the originals are untouched.
    p=local('logs/video/20261011/KakaoTalk_20261011_023419962.jpg')
    im=ImageOps.exif_transpose(Image.open(p));im.thumbnail((1800,1800));im.save(OUT/'assets'/'vehicle.jpg',quality=94)
    p=local('logs/video/20261011/KakaoTalk_20261011_023419962_01.jpg')
    im=ImageOps.exif_transpose(Image.open(p));im.thumbnail((1800,1800));im.save(OUT/'assets'/'vehicle_alternate.jpg',quality=93)
    for name in ['gimbal_shake_before_after','first_hover_attempt','session_20261011','recovery_20261011']:
        im=Image.open(local('docs/figures/'+name+'.png'));im.save(OUT/'assets'/(name+'.png'))
    for run in data['runs'].values():
        d=run['channels'];t=np.array(d['t']);m=(t>=0)&(t<=run['duration']+.2)
        fig,axs=plt.subplots(3,1,figsize=(10,5.5),sharex=True,gridspec_kw={'height_ratios':[2,1,1]})
        axs[0].plot(t[m],np.array(d['tilt'],float)[m],color=BLUE,label='Estimated absolute tilt')
        axs[0].plot(t[m],np.array(d['error'],float)[m],color=TEAL,label='Target tracking error',lw=.9)
        axs[0].set_ylabel('Degrees');axs[0].legend(fontsize=8,loc='upper left')
        axs[1].plot(t[m],np.array(d['fraction'])[m],color=ORANGE);axs[1].set_ylabel('Asked thrust / weight')
        axs[2].plot(t[m],np.array(d['voltage'])[m],color=INK);axs[2].set_ylabel('Pack V')
        axs[2].set_xlabel('Seconds from first armed controller sample')
        for ax in axs:ax.grid(alpha=.15);ax.spines[['top','right']].set_visible(False)
        for win in data['evidence']['selected_windows']+data['additional_windows']:
            if win['label'].split('-')[0]==run['id']:
                axs[0].axvspan(win['start_s'],win['end_s'],color=TEAL,alpha=.15)
        fig.tight_layout();fig.savefig(OUT/'assets'/(run['id']+'_trace.png'),dpi=150);plt.close(fig)
    replay_path=local('out/session_video_20261104/replay_data.json')
    if replay_path.exists():
        replay=json.loads(replay_path.read_text(encoding='utf-8'))
        previous={Path(v['source']).name:v for v in data['videos']}
        highlights={h['ulog_id']:h for h in replay['highlights']}
        labels={'U119':'작은 반동 복귀 · 2.25/9/5','U113':'스틱 입력과 자세 반응 · 2/8/5',
                'R9':'R9 · 지속 복귀','R6b':'R6b · 큰 반동 비교','R7':'R7 · 두 번의 상승','R11':'R11 · 전압 저하'}
        selected=[]
        for record in replay['records']:
            if record['video'] in previous:
                video=dict(previous[record['video']])
            else:
                h=highlights[record['ulog_id']]
                video=dict(code=record['run'],run=record['run'],poster='../../'+h['poster'],
                    source='../../'+record['path'],status=record['trace_source'],note=record.get('note',''),
                    anchors=record['anchors'],offset_s=record['offset_s'],tolerance_s=record['working_tolerance_s'])
            video.update(proxy='../../'+record['playback_path'],duration=record['duration_s'],label=labels[record['run']])
            selected.append(video)
        data['videos']=selected
        data['presentation_selection']=replay['presentation_selection']
        data['player_url']='../session_video_20261104/player.html?embedded=1'
        data['player_mode']='Full camera duration with recorded live plots; highlights are seek points only.'
    preservation_path=local('docs/vehicle/data_catalog/session_preservation_20261104.json')
    if preservation_path.exists():
        data['recent_archive']=json.loads(preservation_path.read_text(encoding='utf-8'))
    write_json(OUT/'data.json',data)
    (OUT/'data.js').write_text('window.EXPERIMENT_DATA='+json.dumps(data,allow_nan=False)+';\n',encoding='utf-8',newline='\n')
    (OUT/'index.html').write_text(local('tools/analysis/visual_review.html').read_text(encoding='utf-8'),encoding='utf-8',newline='\n')
    (OUT/'START_REVIEW.cmd').write_text('@echo off\ncd /d "%~dp0..\\.."\npython tools\\analysis\\visual_review_server.py --open\n',encoding='utf-8',newline='\n')
    print('Prepared',len(data['videos']),'video entries and',len(data['runs']),'detailed run traces.')


def proxies():
    # One browser-media pipeline for the whole atlas, including its older clips.
    from session_video_20261104 import browser_media,reviewed_records
    _,records=reviewed_records();browser_media(records)
    prepare()


def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['prepare','proxies']);a=p.parse_args()
    (prepare if a.action=='prepare' else proxies)()


if __name__=='__main__':main()
