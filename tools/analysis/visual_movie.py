"""Render a chaptered, annotated film from real camera frames and original audio.

No generated flight imagery. Explicit cut list and source clocks are retained.
Data cursor follows the published estimated camera-to-controller mapping.
"""
import json
import math
import subprocess
import textwrap
from fractions import Fraction
from pathlib import Path

import av
import imageio_ffmpeg
import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageOps

from visual_review import OUT,ROOT,write_json,BLUE,TEAL,ORANGE,INK,PALE

W,H,FPS=1280,720,30
REG='C:/Windows/Fonts/segoeui.ttf';BOLD='C:/Windows/Fonts/seguisb.ttf'
FONTS={}
def font(size,bold=False):
    key=size,bold
    if key not in FONTS:FONTS[key]=ImageFont.truetype(BOLD if bold else REG,size)
    return FONTS[key]


def wrap(draw,s,xy,width,size=22,color=INK,bold=False,line=1.36):
    x,y=xy;f=font(size,bold);words=s.split();row=''
    for word in words:
        candidate=(row+' '+word).strip()
        if draw.textlength(candidate,font=f)>width and row:
            draw.text((x,y),row,font=f,fill=color);y+=size*line;row=word
        else:row=candidate
    if row:draw.text((x,y),row,font=f,fill=color);y+=size*line
    return y


CUTS=[
 dict(card='intro',duration=9.,title='The experiment, in view',subtitle='Actual team footage, connected to the control record.',image='assets/vehicle.jpg'),
 dict(card='archive',duration=10.,title='October 6-7 / First solve the fast shake',subtitle='About 12.8 Hz with motors stopped. Lower gains plus a 3.5 Hz output filter suppress the tested shake.',image='assets/gimbal_shake_before_after.png'),
 dict(card='archive',duration=9.,title='October 7 / The first floor lift-off',subtitle='25.10-degree peak tilt, pilot stop, then impact. This earlier record has no matching video in the supplied set.',image='assets/first_hover_attempt.png'),
 dict(card='chapter',duration=6.,title='October 11 / Rebuilt vehicle, supported input tests',subtitle='The new frame, signed servo checks and bounded integral were applied. The old mixing matrix and optional notch were not flown.',image='assets/vehicle.jpg'),
 dict(run='R2',code='023358597',start=29.,end=51.,note='Baseline at half-weight thrust. Later hand contact contaminates identification; it is retained in the record.'),
 dict(run='R3',code='023407004',start=40.,end=73.5,note='Candidate with repeated hand pushes. Different and unmeasured disturbances prevent a causal comparison with R2.'),
 dict(run='R4',code='023408035',start=17.,end=28.,note='Pilot-throttle baseline attempt. Large axial motion follows; the exclusive physical cause is not measured.'),
 dict(run='R5',code='023845855',start=23.,end=34.,note='Candidate repeat with a 0.04 N m axial-torque cap. The team later confirmed floor strings remained.'),
 dict(run='R5b',code='024642658',start=25.,end=44.,note='Near-weight stick response with floor strings retained. Ring commands and body response are not independent actuator measurements.'),
 dict(card='chapter',duration=5.,title='Short controlled rises',subtitle='Watch the success and its later transition together. An overhead line remains present in every supplied flight clip.',image='assets/040245478.jpg'),
 dict(run='R6',code='034118235',start=0.,end=7.8,note='The short low-tilt rise is successful evidence. The subsequent swing and tilt stop remain visible; clock alignment has one clear anchor.'),
 dict(run='R6b',code='034129245',start=40.,end=61.8,note='The candidate returns past upright and oscillates after repeated hand pushes. A quiet crossing is not settled recovery.'),
 dict(run='R7',code='040245478',start=10.,end=39.,note='Fast profile: two low-tilt rising intervals with a throttle cut and restart between them. Five audio events support the clock estimate.'),
 dict(run='R8b',code='041231753',start=44.,end=62.,note='Fast trial with a noted estimator offset. Keep this supported run distinct from the earlier R7 rises.'),
 dict(run='R9',code='041645072',start=22.,end=51.,note='Candidate is quiet before disturbances, then rings after unmeasured pushes. The event-return median is 4.03 seconds under the stated gate.'),
 dict(card='archive',duration=7.,title='R10 / Retuned, below lift-off thrust',subtitle='A quiet supported run; no supplied clip is assigned. A sequence landing message alone does not independently prove touchdown.',image='assets/R10_trace.png'),
 dict(run='R10b',code='042515772',start=25.,end=36.4,note='Retuned achieves a short rising interval before the later swing. Pilot lean is active; target error differs from absolute tilt.'),
 dict(card='chapter',duration=5.,title='R11 / Read this as a power event',subtitle='The pack reading collapses to 6.09 V. It is excluded from normal-voltage gain ranking. The following cuts retain original camera time.',image='assets/power_event.png'),
 dict(run='R11',code='043059880',start=0.,end=9.,note='Beginning of the final run. The record logs voltage, but the control allocation does not compensate its fixed thrust map for sag.'),
 dict(run='R11',code='043059880',start=30.,end=44.,note='Later in the same run. Visible hand/line/vehicle interactions also prevent treating this as an untouched gain test.'),
 dict(run='R11',code='043059880',start=87.,end=101.,note='Final portion of the same run. The recorded pack voltage is severely depressed; the pilot ends the run.'),
 dict(card='outro',duration=10.,title='Successful short demonstrations. Open control questions.',subtitle='Quiet operation is demonstrated. Best gain, faster settling, solved physical coupling and free-flight trim are still unproven. Explore every full clip in the companion atlas.',image='assets/042515772.jpg'),
]


def encode_frames(frames,dest):
    with av.open(str(dest),'w') as out:
        s=out.add_stream('libx264',rate=FPS);s.width=W;s.height=H;s.pix_fmt='yuv420p'
        s.options={'preset':'veryfast','crf':'21','threads':'2'}
        for i,im in enumerate(frames):
            f=av.VideoFrame.from_image(im);f.pts=i;f.time_base=Fraction(1,FPS)
            for packet in s.encode(f):out.mux(packet)
        for packet in s.encode():out.mux(packet)


def static_frame(cut):
    im=Image.new('RGB',(W,H),'white');d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,12),fill=BLUE)
    d.text((38,33),'POSTECH UGRP 2026 / Team 3',font=font(18),fill=TEAL)
    wrap(d,cut['title'],(38,80),1190,35,INK,True,1.25)
    pic=Image.open(OUT/cut['image']);pic=ImageOps.contain(pic,(690,400))
    im.paste(pic,(38+(690-pic.width)//2,202+(400-pic.height)//2))
    wrap(d,cut['subtitle'],(770,223),455,27,INK,line=1.45)
    d.line((38,636,1238,636),fill='#D7E1E9',width=2)
    d.text((38,660),'Real camera evidence / archival plots are labeled / original records retained',font=font(18),fill='#52677B')
    return im


def background(cut,data):
    r=data['runs'][cut['run']];v=next(v for v in data['videos'] if v['code']==cut['code'])
    im=Image.new('RGB',(W,H),'white');d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,9),fill=BLUE)
    d.text((25,22),r['id']+' / '+r['title'],font=font(30,True),fill=INK)
    d.text((27,66),r['profile']+f"   angle P {r['gain'][0]:g} / rate P {r['gain'][1]:g} / I {r['gain'][2]:g} / {r['lowpass']:g} Hz",font=font(20),fill=BLUE)
    d.text((27,104),v['status']+f"   |   event window +/- {v['tolerance_s']:.2f} s",font=font(18),fill=TEAL if v['status']=='Event-supported' else ORANGE)
    d.rectangle((25,143,737,565),fill=PALE)
    traces=r['channels'];t=np.array(traces['t']);valid=(t>=0)&(t<=r['duration'])
    rows=[('tilt','error','Tilt / target error (deg)',BLUE,TEAL),('fraction',None,'Requested thrust / weight',ORANGE,None),('voltage',None,'Recorded pack voltage (V)',INK,None)]
    for j,(a,b,title,color,other) in enumerate(rows):
        y0=178+j*120;y1=y0+72;x0,x1=798,1234
        d.text((771,y0-28),title,font=font(16),fill='#52677B')
        if j==0:
            for win in data['evidence']['selected_windows']:
                if win['label'].split('-')[0]==r['id']:
                    d.rectangle((x0+win['start_s']/r['duration']*(x1-x0),y0,
                                 x0+win['end_s']/r['duration']*(x1-x0),y1),fill='#E0F2EE')
        values=np.array(traces[a],float);vv=values[valid];minimum=max(0,math.floor(np.nanmin(vv))) if a=='voltage' else 0
        maximum=max(np.nanmax(vv)*1.07,minimum+1)
        if b:maximum=max(maximum,np.nanmax(np.array(traces[b],float)[valid])*1.07)
        for q in [0,.5,1]:
            y=y1-q*(y1-y0);d.line((x0,y,x1,y),fill='#D7E1E9');d.text((755,y-8),f'{minimum+q*(maximum-minimum):.1f}',font=font(13),fill='#52677B')
        for key,col in [(a,color),(b,other)]:
            if key is None:continue
            vals=np.array(traces[key],float);ids=np.flatnonzero(valid);points=[]
            for k in ids:
                if not np.isfinite(vals[k]):
                    if len(points)>1:d.line(points,fill=col,width=2)
                    points=[];continue
                points.append((x0+t[k]/r['duration']*(x1-x0),y1-(vals[k]-minimum)/(maximum-minimum)*(y1-y0)))
            if len(points)>1:d.line(points,fill=col,width=2)
    wrap(d,cut['note'],(28,604),1215,22,INK,line=1.32)
    d.text((28,690),'Camera '+cut['code']+' / full source clip and all clock anchors in companion atlas',font=font(15),fill='#52677B')
    return im,r,v


def clip_frames(cut,data):
    base,r,v=background(cut,data);trace=r['channels'];times=np.array(trace['t'])
    src=OUT/v['proxy'];duration=cut['end']-cut['start'];count=round(duration*FPS)
    with av.open(src) as inc:
        stream=inc.streams.video[0];inc.seek(int(cut['start']/stream.time_base),stream=stream)
        frames=inc.decode(stream);f=next(frames);ft=float(f.pts*f.time_base)
        for i in range(count):
            desired=cut['start']+i/FPS
            while ft+1e-5<desired:
                try:f=next(frames);ft=float(f.pts*f.time_base)
                except StopIteration:break
            cam=f.to_image();im=base.copy();d=ImageDraw.Draw(im)
            if cam.height>cam.width:
                iw,ih=cam.size
                detail=cam.crop((int(.29*iw),int(.27*ih),int(.81*iw),int(.72*ih)))
                detail=ImageOps.contain(detail,(440,398))
                im.paste(detail,(27+(440-detail.width)//2,164+(398-detail.height)//2))
                full=ImageOps.contain(cam,(248,398));im.paste(full,(480+(248-full.width)//2,164))
                d.text((40,145),'Detail crop',font=font(15),fill='#52677B');d.text((485,145),'Full frame',font=font(15),fill='#52677B')
            else:
                pic=ImageOps.contain(cam,(710,420));im.paste(pic,(26+(710-pic.width)//2,144+(420-pic.height)//2))
            now=ft+v['offset_s'];idx=int(np.argmin(np.abs(times-now)));valid=abs(times[idx]-now)<.15
            d.text((771,104),f'Camera {ft:6.2f} s  /  estimated log {now:6.2f} s',font=font(18),fill=BLUE)
            if 0<=now<=r['duration']:
                xx=798+now/r['duration']*(1234-798)
                for j in range(3):d.line((xx,178+j*120,xx,250+j*120),fill=ORANGE,width=2)
            vals=[]
            for label,key,unit in [('Tilt','tilt','deg'),('Target error','error','deg'),('Pack','voltage','V')]:
                value=trace[key][idx]
                vals.append(label+(' --' if value is None or not valid else f' {value:.2f} {unit}'))
            d.text((771,529),'  /  '.join(vals[:2]),font=font(17,True),fill=INK)
            d.text((771,557),vals[2]+'  |  source audio retained',font=font(17),fill='#52677B')
            wins=[win for win in data['evidence']['selected_windows']
                  if win['label'].split('-')[0]==r['id'] and win['start_s']<=now<win['end_s']]
            if wins:
                d.rectangle((27,576,1235,600),fill='#E0F2EE')
                d.text((37,576),'Selected low-tilt interval '+wins[0]['label']+' / estimated alignment / overhead line remains present',font=font(18,True),fill=TEAL)
            yield im


def main():
    data=json.loads((OUT/'data.json').read_text());ff=imageio_ffmpeg.get_ffmpeg_exe();pieces=OUT/'movie_parts';pieces.mkdir(exist_ok=True)
    cursor=0.;index=[]
    for n,cut in enumerate(CUTS):
        duration=cut.get('duration',cut.get('end',0)-cut.get('start',0));duration=round(duration*FPS)/FPS
        title=cut.get('title') or cut['run']+' / '+data['runs'][cut['run']]['title']
        index.append(dict(film_start_s=cursor,film_end_s=cursor+duration,title=title,source=cut));cursor+=duration
        dest=pieces/f'part_{n:02}.mp4'
        if dest.exists():continue
        silent=pieces/f'video_{n:02}.mp4'
        if 'card' in cut:
            card=static_frame(cut)
            encode_frames((card for _ in range(round(duration*FPS))),silent)
            args=[ff,'-hide_banner','-loglevel','error','-i',str(silent),'-f','lavfi','-i','anullsrc=r=48000:cl=stereo','-map','0:v','-map','1:a','-t',str(duration),'-c:v','copy','-c:a','aac','-b:a','128k','-movflags','+faststart',str(dest)]
        else:
            encode_frames(clip_frames(cut,data),silent)
            proxy=OUT/next(v for v in data['videos'] if v['code']==cut['code'])['proxy']
            args=[ff,'-hide_banner','-loglevel','error','-ss',str(cut['start']),'-i',str(proxy),'-i',str(silent),'-map','1:v','-map','0:a','-t',str(duration),'-c:v','copy','-c:a','aac','-b:a','128k','-af','afade=t=in:d=0.08,afade=t=out:st='+str(max(0,duration-.1))+':d=0.1','-movflags','+faststart',str(dest)]
        subprocess.run(args,check=True);print('Rendered',n,title,flush=True)
    concat=pieces/'concat.txt';concat.write_text(''.join("file '"+f'part_{n:02}.mp4'+"'\n" for n in range(len(CUTS))),encoding='utf-8',newline='\n')
    meta=pieces/'chapters.ffmeta';parts=[';FFMETADATA1\n']
    for row in index:
        title=row['title'].replace('=',' ').replace(';',' ')
        parts.append(f"[CHAPTER]\nTIMEBASE=1/1000\nSTART={round(row['film_start_s']*1000)}\nEND={round(row['film_end_s']*1000)}\ntitle={title}\n")
    meta.write_text(''.join(parts),encoding='utf-8',newline='\n')
    dest=OUT/'TVC_experiment_film.mp4'
    subprocess.run([ff,'-y','-hide_banner','-loglevel','error','-f','concat','-safe','0','-i',str(concat),'-f','ffmetadata','-i',str(meta),'-map_metadata','1','-c','copy','-movflags','+faststart',str(dest)],check=True)
    write_json(OUT/'film_chapters.json',index)
    (OUT/'film_chapters.js').write_text('window.FILM_CHAPTERS='+json.dumps(index)+';\n',encoding='utf-8',newline='\n')
    print('Film duration',cursor,'seconds; output',dest,flush=True)


if __name__=='__main__':main()
