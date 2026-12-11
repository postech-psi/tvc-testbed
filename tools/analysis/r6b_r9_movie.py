"""Short silent evidence edit: R9 quiet flight and two different recovery trials."""
import json
from pathlib import Path

import av
import numpy as np
from PIL import Image,ImageDraw,ImageOps

from visual_movie import encode_frames,font,wrap
from visual_review import OUT as ATLAS,BLUE,TEAL,ORANGE,INK,PALE
from verify_cleanup import local

OUT=local('out/r6b_r9_review_20261028')


class Camera:
    def __init__(self,code,start):
        self.c=av.open(ATLAS/'video'/(code+'.mp4'));self.s=self.c.streams.video[0]
        self.c.seek(int(start/self.s.time_base),stream=self.s);self.frames=self.c.decode(self.s);self.f=next(self.frames)

    def at(self,t):
        while float(self.f.pts*self.f.time_base)<t:
            try:self.f=next(self.frames)
            except StopIteration:break
        return self.f.to_image()

    def close(self):self.c.close()


def background(title,sub):
    im=Image.new('RGB',(1280,720),'white');d=ImageDraw.Draw(im)
    d.rectangle((0,0,1280,9),fill=BLUE);d.text((30,24),title,font=font(32,True),fill=INK)
    wrap(d,sub,(30,76),1210,20,TEAL)
    d.text((30,687),'Actual team footage / silent analysis edit / original sound remains in full clips',font=font(17),fill='#52677B')
    return im


def frames():
    base=background('R9 and R6b / same controller, different recovery','Candidate gains 3 / 6 / 4.8; 3.5 Hz filter; integral contribution bound 2 rad/s²')
    d=ImageDraw.Draw(base)
    wrap(d,'R9 deserves greater prominence.',(55,180),1100,43,BLUE,True)
    wrap(d,'The team confirms that the overhead safety string was slack in R9. The records show sustained quiet tracking and repeated disturbance recovery.',(55,270),1100,29)
    wrap(d,'R6b also recovered earlier pushes. Its final response grew into a large opposite-side swing before the pilot reduced thrust.',(55,423),1100,28)
    for _ in range(180):yield base
    camera=Camera('041645072',15.09)
    data=json.loads((ATLAS/'data.json').read_text())['runs']['R9']['channels'];t=np.array(data['t'])
    for i in range(240):
        pts=15.09+i/30;now=pts+9.91;im=background('R9 / a newly highlighted quiet interval','Safety string slack: direct team observation. Selected log window 25-33 s, not the whole run.')
        pic=ImageOps.contain(camera.at(pts),(660,480));im.paste(pic,(40+(660-pic.width)//2,150))
        d=ImageDraw.Draw(im);j=int(np.argmin(abs(t-now)))
        d.text((750,177),f'Camera {pts:.2f} s',font=font(26,True),fill=BLUE)
        d.text((750,225),f'Estimated log {now:.2f} s',font=font(24),fill=INK)
        d.text((750,280),f'Tilt {data["tilt"][j]:.2f} deg',font=font(29,True),fill=TEAL)
        wrap(d,'8.0 s selected interval\nMaximum tilt 1.85 deg\nTracking-error RMS 1.00 deg\nNo recorded gimbal saturation'.replace('\n','  /  '),(750,355),460,25)
        wrap(d,'Camera/log working window +/-0.80 s. Source clock is always shown.',(750,555),450,19,color='#52677B')
        yield im
    camera.close()
    left=Camera('034129245',56.9);right=Camera('041645072',83.55)
    for i in range(210):
        elapsed=i/60;lt=56.9+elapsed;rt=83.55+elapsed
        im=background('Watch the return, not only the first lean','Two separate disturbances at 0.5x speed. Inputs are unmeasured and unequal; this is not a matched-input test.')
        d=ImageDraw.Draw(im)
        for x,run,cam,pts,note in [(30,'R6b',left,lt,'Line tension in this episode is unverified'),(665,'R9',right,rt,'Safety string slack, confirmed by the team')]:
            d.text((x+8,133),run,font=font(27,True),fill=BLUE)
            pic=cam.at(pts);w,h=pic.size;pic=pic.crop((int(.20*w),int(.23*h),int(.92*w),int(.79*h)));pic=ImageOps.contain(pic,(580,425));im.paste(pic,(x+(580-pic.width)//2,178))
            d.text((x+8,611),f'Original camera {pts:.2f} s / detail crop',font=font(19),fill=INK)
            wrap(d,note,(x+8,644),570,18,color=TEAL)
        yield im
    left.close();right.close()
    im=background('The logged difference / rebound versus damping','World-frame projection follows the initial tilt direction, avoiding a changing heading-axis comparison.')
    pic=Image.open(OUT/'excursion_comparison.png');pic=ImageOps.contain(pic,(820,475));im.paste(pic,(20,148))
    d=ImageDraw.Draw(im)
    wrap(d,'R6b: 15.6 deg initial lean -> 37.6 deg opposite total tilt.',(880,170),365,25,BLUE,True)
    wrap(d,'R9: 17.4 deg initial lean -> 9.6 deg opposite total tilt.',(880,304),365,25,TEAL,True)
    wrap(d,'Near vertical: 113 versus 44 deg/s. R6b stays at the inner-ring request limit for about 0.82 s.',(880,440),365,23)
    for _ in range(330):yield im
    im=background('What changed / what did not','R9 is positive evidence of attitude recovery with a slack safety line; it was not a different PID gain set.')
    d=ImageDraw.Draw(im)
    wrap(d,'Recorded changes',(45,160),1100,35,BLUE,True)
    wrap(d,'A gentler throttle curve; higher sustained requested thrust in R9; a reboot after R8b. R6b and R9 retain the same active attitude settings, torque cap, motor limit and geometry settings.',(45,224),1160,27)
    wrap(d,'Why R6b grew past upright',(45,365),1100,35,BLUE,True)
    wrap(d,'Its return carried much more angular speed while ring requests saturated. The large overshoot happened before the throttle reduction. Input force, actual thrust and R6b line loading remain unmeasured, so a unique root cause is not established.',(45,431),1160,27)
    for _ in range(270):yield im


if __name__=='__main__':
    encode_frames(frames(),OUT/'R9_and_R6b_review.mp4')
    print('Wrote 41 s silent evidence edit:',OUT/'R9_and_R6b_review.mp4')
