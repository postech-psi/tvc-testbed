"""Publish explicitly reviewed event anchors and bounded camera clock estimates.

Manual choices are data, not hidden optimizer settings. Re-run video_sync.py
for the competing audio-only hypotheses. No mapping is hardware-clock exact.
"""
import json
from pathlib import Path

from archive_audit import sha
from verify_cleanup import local

# code, run, log=video+offset, working tolerance, identity/alignment status,
# [controller time, camera time, event], representative frame, explanation.
REVIEWED=[
 ('023358597','R2',-2.39,.75,'Probable association',[(2.007,4.175,'Motor ramp becomes audible'),(48.018,50.625,'Motor shutdown')],18.,'R2/R3 timed thrust profiles are almost identical. R2 is favored by chronology and the camera-motion pattern; identity remains less secure than the later multi-event cases.'),
 ('023407004','R3',-23.91,.75,'Probable association',[(2.007,25.675,'Motor ramp becomes audible'),(48.018,72.175,'Motor shutdown')],39.,'Repeated visible hand interactions agree with the candidate disturbance context. Audio alone cannot distinguish this from another timed half-thrust trial.'),
 ('023408035','R4',-3.,.4,'Event-supported',[(8.367,11.325,'Audible thrust ramp'),(22.287,25.325,'Thrust reduced')],24.,'The ramp/stop spacing and late large motion identify the pilot-throttle baseline attempt.'),
 ('023845855','R5',-2.43,.4,'Event-supported',[(4.893,7.275,'Audible motor rise'),(30.194,32.675,'Kill / motor stop')],27.,'Audio shape also resembles R10b; scene, chronology and event spacing favor R5. These non-audio checks are necessary.'),
 ('024642658','R5b',3.81,.4,'Event-supported',[(6.690,2.825,'Audible motor rise'),(46.630,42.875,'Thrust reduced')],25.,'Distinct extended powered interval matches R5b, with known floor restraints retained.'),
 ('034118235','R6',4.26,.75,'Provisional alignment',[(9.884,5.625,'Tilt-stop motor shutdown')],4.,'Recording begins after the ramp. Only one clear command/audio anchor is in frame; the short rise and large swing support the run identity but do not independently determine clock drift.'),
 ('034129245','R6b',3.99,.75,'Event-supported',[(5.811,1.575,'Audible motor rise'),(63.770,60.025,'Thrust reduced')],46.,'Start/end bracket the supported input and hand-disturbance trial. Motor coasting and camera occlusion limit precision.'),
 ('040245478','R7',7.20,.4,'Event-supported',[(22.844,15.675,'First throttle reduction'),(26.379,19.175,'Brief restart'),(26.938,19.775,'Brief reduction'),(28.375,21.125,'Second sustained rise'),(43.302,36.075,'Final stop')],14.,'Five transitions agree. A later louder transient at 37.275 s is rejected as the stop anchor; selecting only the largest audio derivative would misalign this clip by about 1.2 s.'),
 ('041231753','R8b',1.10,.8,'Event-supported',[(6.790,5.525,'Audible ramp'),(55.836,54.925,'Late throttle reduction')],40.,'Side camera. Repeated late throttle changes and occlusion reduce precision.'),
 ('041239057','R8b',9.85,.8,'Event-supported',[(55.836,46.175,'Late throttle reduction'),(56.445,46.725,'Brief restart')],35.,'Alternate camera; a -8.75 s camera-to-camera audio lag agrees with the 8.75 s difference in the published offsets.'),
 ('041645072','R9',9.91,.8,'Provisional alignment',[(101.333,91.425,'Final thrust reduction')],40.,'Clip starts after the ramp. One clear end anchor; broad visual motion correlation peaks near +10.03 s. Repeated hand pushes are not timing beacons with calibrated force.'),
 ('042515772','R10b',-4.81,.5,'Event-supported',[(4.224,8.875,'Audible ramp'),(29.805,34.775,'Final motor stop')],32.,'Close landscape camera. Start/stop spacing supports the mapping; audio envelope timing is not the instant of physical thrust change.'),
 ('042518796','R10b',2.59,.55,'Event-supported',[(4.224,1.475,'Audible ramp'),(29.805,27.425,'Final motor stop')],24.,'Alternate camera; camera-to-camera audio lag is -7.40 s, independently consistent with the offset difference.'),
 ('043059880','R11',1.76,.5,'Event-supported',[(3.415,1.625,'Audible ramp'),(100.208,98.475,'Final thrust reduction')],32.,'Wide landscape view. This is the power-collapse test, not an untouched gain comparison.'),
 ('043109806','R11',4.27,.8,'Provisional alignment',[(100.208,95.925,'Final audible shutdown')],35.,'Far camera begins with motors already audible. End-of-clip shutdown plus broad motion timing favor R11; one clear anchor cannot validate clock drift.'),
]


def main():
    videos=[]
    for code,run,offset,tolerance,status,anchors,poster,note in REVIEWED:
        path=local('logs/video/20261011/KakaoTalk_20261011_'+code+'.mp4')
        anchors=[dict(controller_after_arm_s=l,video_pts_s=v,event=e,implied_offset_s=round(l-v,4),residual_s=round(l-v-offset,4)) for l,v,e in anchors]
        videos.append(dict(code=code,run=run,offset_s=offset,tolerance_s=tolerance,status=status,
                           source_sha256=sha(path),anchors=anchors,poster_s=poster,note=note,
                           max_anchor_residual_s=max(abs(a['residual_s']) for a in anchors)))
    result=dict(date_kst='2026-10-28',equation='controller_seconds_after_first_armed_sample = video_presentation_seconds + offset_s',
                clock_model='Constant offset, unit time scale. No shared hardware/camera clock or recorded sync pulse exists.',
                exact_frame_accuracy_established=False,
                tolerance_definition='Conservative working event-alignment window, not a statistical confidence interval or certified error bound. Includes audio envelope choice, command-to-sound ambiguity and source-topic timing. Constant-offset model can still be wrong outside the anchors.',
                audio_method='AAC presentation timestamps; 50 ms energy bins in 80-450, 450-1500 and 1500-7000 Hz. Candidate search uses level and derivative similarity; final anchors reviewed explicitly. Motor audio is not calibrated RPM or force.',
                visual_method='Decoded frames reviewed; background-affine-compensated image-change energy in central ROI used as corroboration only. Hand/line/camera motion and occlusion prevent calibrated pose or timing claims.',
                inputs='Preserved MP4s in logs/video/20261011 plus run-local controller.csv; filename timestamps are not capture-time anchors.',
                videos=videos)
    local('docs/vehicle/data_catalog/video_sync_20261028.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8',newline='\n')
    print('Published',len(videos),'reviewed video mappings; none labeled frame-exact.')


if __name__=='__main__':main()
