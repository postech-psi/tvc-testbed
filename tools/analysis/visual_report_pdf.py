"""Create the illustrated research narrative using actual team photographs/frames."""
import json
from io import BytesIO
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image,ImageOps
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor,white
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import Paragraph
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.utils import ImageReader

from visual_review import OUT,ROOT,frame_at,BLUE,TEAL,ORANGE,INK,PALE

W,H=960,640
FONT='Review';BOLD='ReviewBold'
pdfmetrics.registerFont(TTFont(FONT,'C:/Windows/Fonts/segoeui.ttf'))
pdfmetrics.registerFont(TTFont(BOLD,'C:/Windows/Fonts/seguisb.ttf'))
DATA=json.loads((OUT/'data.json').read_text())
E=DATA['evidence']
C=None;PAGE=0


def text(s,x,y,size=12,color=INK,bold=False):
    C.setFillColor(HexColor(color));C.setFont(BOLD if bold else FONT,size);C.drawString(x,H-y-size*.82,str(s))


def para(s,x,y,width,size=12,color=INK,leading=None):
    style=ParagraphStyle('p',fontName=FONT,fontSize=size,leading=leading or size*1.45,textColor=HexColor(color),spaceAfter=0)
    p=Paragraph(s,style);_,h=p.wrap(width,H);p.drawOn(C,x,H-y-h);return h


def line(x1,y1,x2,y2,color='#D7E1E9',width=1):
    C.setStrokeColor(HexColor(color));C.setLineWidth(width);C.line(x1,H-y1,x2,H-y2)


def box(x,y,w,h,color=PALE):
    C.setFillColor(HexColor(color));C.rect(x,H-y-h,w,h,fill=1,stroke=0)


def image(path,x,y,w,h,cover=False):
    im=path if isinstance(path,Image.Image) else ImageOps.exif_transpose(Image.open(path))
    if cover:im=ImageOps.fit(im,(round(w*2),round(h*2)),centering=(.5,.5))
    else:
        iw,ih=im.size;s=min(w/iw,h/ih);w2,h2=iw*s,ih*s;x+=(w-w2)/2;y+=(h-h2)/2;w,h=w2,h2
    C.drawImage(ImageReader(im),x,H-y-h,w,h,mask='auto')


def page(title,kicker='October 11 experiment reconstruction'):
    global PAGE
    if PAGE:C.showPage()
    PAGE+=1;C.setFillColor(white);C.rect(0,0,W,H,fill=1,stroke=0)
    text(kicker,42,25,10,TEAL)
    text(title,42,49,28,INK,True)
    line(42,100,918,100)
    text('POSTECH UGRP 2026 / Team 3 / Visual evidence review - 28 October 2026',42,615,8,'#52677B')
    text(f'{PAGE:02}',892,610,12,BLUE,True)


def caption(s,x,y,w=870):return para(s,x,y,w,9,'#52677B',12)


def still(code,t,x,y,w,h,crop=True):
    im,actual=frame_at(code,t)
    if crop:
        iw,ih=im.size
        bounds=(.24,.24,.79,.77) if ih>iw else (.26,.00,.76,.85)
        im=im.crop(tuple(int(v*([iw,ih,iw,ih][i])) for i,v in enumerate(bounds)))
    image(im,x,y,w,h,cover=False)
    caption(f'Camera {code} / {actual:.3f} s / '+('detail crop' if crop else 'full frame'),x,y+h+5,w)


def bullet(title,body,x,y,w=390):
    box(x,y,4,45,TEAL);text(title,x+14,y,15,INK,True);return para(body,x+14,y+24,w-18,11.5)


def run_page(run,code,times,captions,lesson):
    r=DATA['runs'][run];v=next(v for v in DATA['videos'] if v['code']==code)
    page(run+' / '+r['title'])
    text(r['profile']+f"  |  angle P {r['gain'][0]:g} / rate P {r['gain'][1]:g} / I {r['gain'][2]:g} / {r['lowpass']:g} Hz",42,112,12,BLUE,True)
    for i,(t,label) in enumerate(zip(times,captions)):
        x=42+i*296;still(code,t,x,145,278,205);text(label,x,134,11,TEAL,True)
    image(OUT/'assets'/(run+'_trace.png'),42,386,478,203)
    para(lesson.replace('<br/><br/>','<br/>'),548,389,368,11,leading=14.8)
    caption(f"Clock: t(controller) = t(camera) {v['offset_s']:+.2f} s; working window +/- {v['tolerance_s']:.2f} s. {v['status']}. Full clip in the viewer.",548,565,368)


def plots():
    plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False,'figure.facecolor':'white'})
    fig,ax=plt.subplots(figsize=(8,3.4))
    labels=['Candidate\nR9 before pushes','Fast\nR7 neutral','Retuned\nR10b neutral']
    vals=[1.0833775,1.8524971,1.1406072]
    ax.barh(labels[::-1],vals[::-1],color=[TEAL,BLUE,'#7C98AD'],height=.5)
    ax.set(xlabel='Target tilt-error RMS (degrees)',xlim=(0,2.4));ax.grid(axis='x',alpha=.15)
    for i,v in enumerate(vals[::-1]):ax.text(v+.05,i,f'{v:.2f}',va='center',color=INK)
    fig.tight_layout();fig.savefig(OUT/'assets'/'gain_context.png',dpi=180);plt.close(fig)
    fig,axs=plt.subplots(1,2,figsize=(9,3.4))
    g=np.array(E['coupling']['R6b']['fitted']['full']['G'])
    im=axs[0].imshow(g,cmap='Blues',vmin=-.05,vmax=.4)
    for i in range(2):
        for j in range(2):axs[0].text(j,i,f'{g[i,j]:.4f}',ha='center',va='center',color='white' if g[i,j]>.2 else INK,fontsize=14)
    axs[0].set(xticks=[0,1],xticklabels=['Nominal x','Nominal y'],yticks=[0,1],yticklabels=['Response x','Response y'],title='R6b diagnostic fit')
    for k,axis in enumerate(['x','y']):
        vals=[100*E['coupling'][r]['heldout_error_reduction_fraction'][k] for r in ['R2','R5b','R6b']]
        axs[1].bar(np.arange(3)+k*.28,vals,width=.27,color=[BLUE,ORANGE][k],label=axis+' axis')
    axs[1].set(xticks=np.arange(3)+.14,xticklabels=['R2','R5b','R6b'],ylabel='Held-out error reduction (%)',title='Cross terms do not improve validation')
    axs[1].axhline(0,color=INK,lw=.7);axs[1].legend();fig.tight_layout();fig.savefig(OUT/'assets'/'coupling_check.png',dpi=180);plt.close(fig)
    r=DATA['runs']['R11'];d=r['channels'];t=np.array(d['t']);m=(t>=0)&(t<r['duration'])
    fig,ax=plt.subplots(figsize=(9,3.2));ax.plot(t[m],np.array(d['voltage'])[m],color=ORANGE,lw=2)
    ax.set(xlabel='Seconds after first armed sample',ylabel='Recorded pack voltage (V)',ylim=(5.5,12));ax.grid(alpha=.2)
    ax.annotate('6.09 V minimum recorded while armed',xy=(100,6.09),xytext=(43,8.5),arrowprops={'arrowstyle':'->','color':ORANGE},color=ORANGE)
    fig.tight_layout();fig.savefig(OUT/'assets'/'power_event.png',dpi=180);plt.close(fig)
    code='040245478';v=next(v for v in DATA['videos'] if v['code']==code)
    a=np.load(OUT/('audio_'+code+'.npz'));d=DATA['runs']['R7']['channels'];fig,axs=plt.subplots(2,1,figsize=(9,3.5),sharex=True)
    axs[0].plot(a['t'],a['high'],color=BLUE,lw=.8);axs[0].set_ylabel('Camera band power\n(relative dB)')
    axs[1].plot(np.array(d['t'])-v['offset_s'],d['motor'],color=ORANGE,lw=1);axs[1].set_ylabel('Requested motor\ncommand');axs[1].set_xlabel('Camera presentation time (s)')
    for anchor in v['anchors']:
        for ax in axs:ax.axvline(anchor['video_pts_s'],color=TEAL,alpha=.5,lw=.8)
    for ax in axs:ax.grid(alpha=.15);ax.set_xlim(0,41.34)
    fig.tight_layout();fig.savefig(OUT/'assets'/'sync_r7.png',dpi=180);plt.close(fig)


def main():
    global C
    plots();C=canvas.Canvas(str(OUT/'TVC_visual_report.pdf'),pagesize=(W,H))
    C.setTitle('TVC - The experiment, in view');C.setAuthor('POSTECH UGRP 2026 / Team 3')
    page('','Visual experiment report / actual camera evidence')
    box(0,0,500,H,BLUE);image(OUT/'assets'/'vehicle.jpg',500,0,460,H,cover=True)
    text('TVC',42,45,20,'#FFFFFF',True)
    para('The experiment,<br/>in view.',42,132,430,49,'#FFFFFF',54)
    para('From a shaking gimbal<br/>to short controlled rises.',45,292,405,22,'#FFFFFF',30)
    para('Actual team photographs and recordings, connected to controller data and a documented experimental history.',45,389,390,14,'#DBEAF4',21)
    text('POSTECH UGRP 2026 / Team 3',45,528,13,'#FFFFFF',True)
    text('Experiments August-October 2026 / prepared 28 October',45,555,11,'#DBEAF4')
    text('Camera material is original. Alignments are event estimates.',45,598,9,'#DBEAF4')

    page('The journey at a glance','Start here / the experimental story')
    for i,ch in enumerate(DATA['chapters']):
        col=i//5;row=i%5;x=42+col*454;y=120+row*91
        text(ch['date'],x,y,10,TEAL,True);text(ch['title'],x,y+16,15,INK,True)
        para(ch['text'],x,y+38,408,10.3,leading=14)
    caption('This map includes older bench/bring-up work from preserved reports. The supplied camera collection covers October 11, not every earlier experiment.',42,586)

    page('Read the fixture before reading the flight','Actual team photograph / October 11 setup')
    image(OUT/'assets'/'vehicle.jpg',42,123,285,452)
    im=Image.open(OUT/'assets'/'vehicle_alternate.jpg');iw,ih=im.size
    detail=im.crop((int(.33*iw),int(.40*ih),int(.67*iw),int(.77*ih)))
    text('Second photograph / detail',341,143,11,TEAL,True)
    image(detail,335,174,205,333)
    bullet('The overhead line', 'When loaded, it supports the vehicle and adds restoring forces. The team confirms it was slack in R9; numerical tension was not measured.',578,129,337)
    bullet('The moving propulsion stack','Two counter-rotating propellers sit on the gimbal. Accelerating this moving mass reacts against the body.',578,239,337)
    bullet('The support transition','A quiet hanging vehicle and a thrust-supported vehicle are different plants. Stored trim on the line is not a free-flight calibration.',578,349,337)
    bullet('Physical motion matters','Watch the rise relative to the initial hanging position and keep the later swing in view. Floor separation alone does not prove zero line tension.',578,459,337)
    caption('Source photographs: KakaoTalk_20261011_023419962.jpg and _01.jpg. EXIF display orientation honored. Right image is a declared crop of the second actual photograph.',42,590)

    page('How to read the replay','Measurements / requests / physical observation')
    labels=[('Camera','Actual motion, people, line, support and occlusion. Its clock needs a mapping.'),('Pixhawk estimate','Body attitude and rates. These are recorded estimator outputs, not independent external truth.'),('Pi controller','Target, requested thrust, ring commands, phase and saturation at about 100 steps/s.'),('Ground display','About 20 Hz, rounded latest Pi values. It is a viewing layer over many of the same sensors.')]
    for i,(title,body) in enumerate(labels):
        x=42+i*225;box(x,133,207,176);text(title,x+15,151,17,BLUE,True);para(body,x+15,185,178,11.4)
    for i in range(3):line(249+i*225,218,265+i*225,218,TEAL,2)
    bullet('Blue = absolute tilt','How close the estimated thrust/body axis is to vertical.',42,354,410)
    bullet('Teal = target error','How closely the body follows the lean being requested. Pilot input makes this differ from absolute tilt.',510,354,410)
    bullet('Orange = requested thrust','One stored model weight is a command. No force sensor proves the same thrust was delivered.',42,461,410)
    bullet('Zero after reset is not perfect control','When the attitude loop is off, a cleared error field is omitted from performance plots.',510,461,410)
    caption('Software evidence: ros/controller.py, telemetry_stream.py, vehicle.launch.py and run-local CSV/settings. Missing late ULogs do not remove the Pi evidence.',42,590)

    page('First solve the fast shake','October 6-7 / props-off investigation')
    para('The rings hit their limits at roughly 12.8 Hz even with motors stopped. A model containing thrust torque alone missed the reaction of the accelerating motor stack and the servo resonance.',42,115,865,14)
    image(OUT/'assets'/'gimbal_shake_before_after.png',42,187,875,300)
    bullet('Combined mitigation','Lateral gains changed from 2.2 / 7 / 10 to 1.6 / 4 / 4.8, with a second-order 3.5 Hz output low-pass.',42,509,410)
    bullet('What this established','Suppression in the tested standing/hanging props-off conditions. Loaded free-flight stability margins remained unmeasured.',510,509,410)
    caption('Source: docs/vehicle/gimbal_shake.md; original before/after figure. The separate filter and gain contributions were not isolated.',42,590)

    page('The first floor lift-off was not recovered','October 7 / earlier build / no matching footage in supplied camera set')
    image(OUT/'assets'/'first_hover_attempt.png',42,120,560,390)
    text('25.10 degrees',630,131,28,ORANGE,True)
    para('Peak estimated tilt in the audited record. The pilot stopped about 1.1 s after inferred lift-off; floor impact followed.',630,177,281,13)
    bullet('What changed the interpretation','The recorded command replay agrees, but the true free-body trim cannot be uniquely identified from one short closed-loop trajectory.',630,310,280)
    para('Do not present an estimated trim fit, reconstructed trajectory or fitted delay as a directly measured calibration.',630,450,280,12,TEAL)
    caption('Evidence owner: docs/vehicle/first_hover_attempt.md. CSV 20261006_192053_hover_01c and ULog 082. Figure contains estimated quantities; no synthetic flight imagery is substituted.',42,554,865)

    page('The rebuilt vehicle changed several things at once','October 10-11 / applied changes and untested proposals')
    applied=[('Physical layout and signed travel','Nominal mounting offset becomes 0 degrees after the physical rearrangement; both servo slopes are checked and corrected.'),('No assumed old trim','Stored-CG feedforward and level-thrust offset are disabled. The residual moment map remains identity.'),('Supported stick input','pilot_lean_supported permits lean targets on the line without changing the integral-enable threshold.'),('Bounded integral and new gains','Candidate, fast and retuned profiles run on the vehicle. Their contribution is not isolated from the rebuilt geometry.')]
    for i,(a,b) in enumerate(applied):bullet(a,b,42,123+i*109,555)
    box(641,121,277,429,PALE);text('Proposed, not flown',662,143,19,BLUE,True)
    para('The old 30-degree / 0.8 cross-axis compensation matrix<br/><br/>The optional notch filter<br/><br/>A validated free-flight trim<br/><br/>A completed autonomous height-hold and landing mission',662,185,228,13)
    caption('Run-local settings and launch arguments take precedence over present defaults. A dirty-tree commit ID is not a complete deployment identity.',42,590)

    page('R2 to R5b: exercise the vehicle while supported','October 11 / real recordings / changing restraints and inputs')
    cases=[('R2','023358597',18),('R3','023407004',39),('R4','023408035',24),('R5b','024642658',25)]
    for i,(r,code,t) in enumerate(cases):
        x=42+i*222;still(code,t,x,135,205,256);text(r+' / '+DATA['runs'][r]['profile'],x,119,12,BLUE,True)
        para(DATA['runs'][r]['description'],x,420,204,11.3)
    para('R2/R3 use half-weight thrust; their integrators remain held. Hand pushes were unmeasured and unequal. R4/R5/R5b involve floor-restraint uncertainty or confirmed strings. These conditions do not give a matched baseline/candidate comparison.',42,530,870,12,TEAL)
    caption('Early R2/R3 video identities remain probable. All source clips, settings, offsets and caveats are individually indexed in the viewer.',42,590)

    run_page('R6','034118235',[2.5,3.8,5.3],['Before the rise','Rising with low tilt','The later swing'],
             '<b>A successful short interval is retained.</b><br/><br/>The selected Pi window [7.85, 9.55) s has 2.27-degree maximum tilt and no gimbal-command saturation.<br/><br/>Thrust is then reduced, and a large swing leads to a tilt stop. The whole run and the achievement are both part of the result.<br/><br/>One clear stop anchor is in this short clip; clock drift cannot be checked independently.')
    run_page('R7','040245478',[13.6,15.3,34.6],['First short rise','Near the first transition','Second short rise'],
             '<b>Two low-tilt intervals with fast gains.</b><br/><br/>Selected windows last 2.30 and 2.20 s, with maximum tilt 3.04 and 3.31 degrees.<br/><br/>Between them, the pilot takes thrust to zero, restarts briefly, then sustains thrust again. Five audio transitions match this pattern.<br/><br/>The second large excursion starts before the final zero-thrust interval; a single-cause line explanation is unproven.')
    run_page('R9','041645072',[18.,83.6,86.4],['Quiet tracking','A later hand disturbance','Between disturbances'],
             '<b>The strongest sustained candidate evidence.</b><br/>The team confirms the overhead safety string was slack in R9. This is flight with a safety catch, not demonstrated line support.<br/>A new [25,33) s quiet window has maximum tilt 1.85 degrees, error RMS 1.00 degree and no recorded gimbal saturation.<br/>The candidate settings match R6b. R9 repeatedly reduces excursions, while R6b amplifies its last return. Input forces are unmeasured and unequal.')
    run_page('R10b','042515772',[29.,32.,35.],['Before clear ascent','The powered rise','The later large swing'],
             '<b>Retuned also achieves a short rising interval.</b><br/><br/>The selected [24.5, 27.8) s controller window has 6.58-degree maximum tilt and 0% recorded gimbal saturation.<br/><br/>Pilot lean input is substantial. Target-error RMS is 3.49 degrees, while absolute-tilt RMS is 2.96 degrees.<br/><br/>Camera motion is an independent observation; barometer height is not a calibrated physical altitude.')

    page('R6b and R9 differ most on the return','Same candidate profile / different operating conditions')
    image(ROOT/'out/r6b_r9_review_20261028/excursion_comparison.png',42,119,590,420)
    still('041645072',40,660,127,241,185)
    para('R9 line slack is confirmed by the team. R6b line loading during its final episode is unverified; hand forces were not matched.',660,341,248,12)
    para('<b>Initial / opposite total tilt</b><br/>R6b: 15.6 / 37.6 degrees<br/>R9: 17.4 / 9.6 degrees<br/><br/>Near vertical, lateral rate is 113 versus 44 deg/s. R6b reaches its large opposite peak before thrust is reduced.',660,432,248,12)
    caption('Selected episodes: R6b [61.2,62.75) s and R9 [93.4,96.65) s. Projection follows the initial world-frame tilt direction. These are separate unmeasured disturbances, not equal-input identification.',42,570,870)

    page('A quieter record does not prove a better gain','Retrospective comparison / common data gate, different physical conditions')
    image(OUT/'assets'/'gain_context.png',42,128,540,305)
    para('Candidate can be quiet too.',620,134,280,23,BLUE,29)
    para('R9 before its late disturbances gives 1.08-degree RMS target error. The whole eligible R9 record is 4.06 degrees because it includes those disturbances.',620,214,280,13)
    para('The retuned result is a useful reference, but calling it a 72% controller improvement would compare unlike conditions.',620,345,280,13,TEAL)
    bullet('Common gate','Armed fly phase, 0.9-1.15 requested weight, both stick axes within +/-0.1 and continuous spans of at least 1 s. Poor tilt and saturation are not filtered out.',42,477,536)
    bullet('Missing comparison','Fast and retuned lack matched eligible disturbance-recovery trials. Their settling advantage remains unproven.',620,477,285)
    caption('Source: flight_evidence.json and research archive section 6.1. Candidate pre-disturbance context is explicitly post-hoc; these are not independent equal-condition replicates.',42,590)

    page('Does the new data still require a cross-axis map?','Diagnostic model validation / not a physical calibration')
    image(OUT/'assets'/'coupling_check.png',42,120,872,330)
    bullet('What the comparison says','On R2, R5b and R6b, adding cross terms worsens aggregate held-out error on both axes. The old large fixed mixing is not robustly reproduced in these intervals.',42,477,425)
    bullet('What it cannot establish','Actual ring angles, line force and loaded moving-stack dynamics were not measured. A small fitted cross term does not prove zero physical coupling or a solved free-flight response.',510,477,408)
    caption('Three contiguous held-out blocks, 0.55 s training buffers, 0-300 ms common-delay search. Current allocation geometry with run-local settings. Negative bars mean worse prediction.',42,590)

    page('R11 must be read as a power event','Last locally recorded flight run / retuned')
    image(OUT/'assets'/'power_event.png',42,120,590,320)
    still('043059880',32,660,130,242,240,crop=False)
    para('<b>6.09 V</b> is the minimum recorded pack voltage while armed. Individual cell voltages and battery disposition are absent.',660,413,248,13)
    bullet('Keep it out of normal-voltage gain fitting','The allocation uses a fixed thrust map. Recording pack voltage is not voltage compensation; requested thrust need not equal delivered force during this collapse.',42,478,566)
    caption('Source: R11 controller CSV and console. Camera footage also contains person/line/vehicle interaction. This audit did not inspect the present battery or operate the vehicle.',42,587)

    page('Connect scenes with events, not filenames','R7 worked example / t(controller) = t(camera) + 7.20 s')
    image(OUT/'assets'/'sync_r7.png',42,122,590,310)
    text('Five retained anchors',660,133,20,BLUE,True)
    y=178
    for a in next(v for v in DATA['videos'] if v['run']=='R7')['anchors']:
        text(f"{a['video_pts_s']:6.3f} s -> {a['controller_after_arm_s']:6.3f} s",660,y,11,INK,True)
        text(a['event'],660,y+17,10,'#52677B');y+=57
    para('Working alignment window: +/-0.40 s. This is deliberately wider than the small fitted anchor residuals. Camera processing, command-to-sound delay and envelope selection are not a shared clock.',42,472,565,12)
    para('A later, louder transient is not the correct final stop anchor. Keeping the rejected candidate exposes why blindly selecting the largest audio change would shift the scene.',660,493,248,11.5,TEAL)
    caption('No clip is certified frame-exact. Event-supported, probable and provisional associations are distinguished in every replay and in the anchor manifest.',42,590)

    page('The complete supplied camera register','15 clips / original timestamps and identities preserved')
    for i,v in enumerate(DATA['videos']):
        x=42+i%5*177;y=119+i//5*153
        image(OUT/v['poster'],x,y,161,98)
        text(v['run']+' / '+v['code'],x,y+103,10,BLUE,True)
        text(f"{v['duration']:.1f} s / offset {v['offset_s']:+.2f} s",x,y+119,9)
        text(v['status'],x,y+133,8,'#52677B')
    caption('All files have prefix KakaoTalk_20261011_. Both cameras of one run are not separate flights. The original MP4s and two JPEGs remain unchanged.',42,590)

    page('What we can now claim - and what remains open','Review / evidence before interpretation')
    yes=[('Actual progress','Short powered rises are preserved. R9 additionally demonstrates quiet tracking and repeated attitude recovery with a team-confirmed slack safety line.'),('Working implementation','Bounded-integral candidate, fast and retuned profiles all ran. R6b and R9 use identical active candidate settings; the throttle curve changed between them.'),('Recoverable experiment narrative','Every supplied clip has a declared association, clock estimate, original time and visible uncertainty. The R9/R6b follow-up owns the new observer clarification.')]
    no=[('Controller qualification','No causal best-gain ranking, validated faster settling or solved physical coupling. The old map and notch were not flown.'),('Missing measurements','No synchronized line tension, actual loaded ring angles, independent altitude or calibrated hand force. Late ULogs remain a deferred acquisition gap.'),('Readiness and preservation','Historical SITL failures, deployed-source provenance and off-device backup remain open. Present battery/vehicle condition was not inspected.')]
    for i,(a,b) in enumerate(yes):bullet(a,b,42,127+i*135,419)
    for i,(a,b) in enumerate(no):bullet(a,b,510,127+i*135,406)
    caption('This report is a visual research record. It does not constitute permission for another hardware run.',42,590)

    page('Replay, inspect and reproduce','The report and film are entry points into the original evidence')
    links=[('Interactive experiment atlas','index.html','All 15 full-length camera proxies, synchronized traces, source links and the 65-record controller inventory.'),('Annotated experiment film','TVC_experiment_film.mp4','A chaptered edit using actual source frames and sound, live data cursors and declared clock tolerances.'),('Synchronization manifest','../../docs/vehicle/data_catalog/video_sync_20261028.json','Original MP4 SHA-256, all chosen anchors, residuals, working windows and association caveats.'),('Research dossier','../../docs/vehicle/research_archive_20261011.md','Complete run ledger, gain/recovery/coupling methods, exclusions, missing-data register and source ownership.'),('Current state and history','../../docs/bringup_log.md','Decisions, changes, incidents, lessons and the remaining work; historical permission is never reused.')]
    for i,(a,b,c) in enumerate(links):
        y=126+i*86;text(a,42,y,17,BLUE,True);para(c,42,y+26,842,12)
        C.linkURL(b,(42,H-y-21,880,H-y+5),relative=1,thickness=0)
    caption('Rebuild: python tools/analysis/finalize_video_sync.py; visual_review.py prepare; visual_report_pdf.py. Viewer/movie builders are in tools/analysis. Large derived media belong to out/, originals to logs/.',42,573)
    C.save();print('Wrote',PAGE,'pages to',OUT/'TVC_visual_report.pdf')


if __name__=='__main__':main()
