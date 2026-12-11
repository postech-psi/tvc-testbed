"""Video-only context labels must respect the camera clock and whole horizon."""
from pathlib import Path
import sys


sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools/analysis"))
import session_video_20261104 as module


def record():
    return dict(offset_s=7.,working_tolerance_s=.5,duration_s=100.,
        camera_unusable_intervals_pts_s=[(50.,53.)],
        handling_intervals=[dict(start_pts_s=10.,end_pts_s=12.)])


def test_camera_clock_direction_and_full_forecast_horizon():
    # log 15 means video 8: no hand at the origin, but a hand enters the
    # observed outcome window. Checking only the origin would misclassify it.
    assert module.window_label(record(),15.,18.)=="visible_or_possible_handling"
    assert module.window_label(record(),25.,28.)=="no_visible_active_handling"


def test_preorigin_load_history_and_alignment_uncertainty_are_included():
    # Video 13 is after the reviewed touch, but past-load memory and the
    # working timing uncertainty still overlap that touch.
    assert module.window_label(record(),20.,21.)=="visible_or_possible_handling"
    assert module.window_label(record(),22.,23.)=="no_visible_active_handling"


def test_missing_picture_is_never_a_no_hand_observation():
    assert module.window_label(record(),57.,58.)=="camera_unusable"
    assert module.window_label(record(),7.,8.)=="outside_reviewed_camera"
    assert module.window_label(record(),106.,109.)=="outside_reviewed_camera"


def test_recovered_display_uses_verified_native_prearm_data_without_mutating_model(tmp_path,monkeypatch):
    import hashlib
    import json
    import pytest
    monkeypatch.setattr(module,"ROOT",tmp_path)
    folder=tmp_path/"logs/pi/recovered"
    folder.mkdir(parents=True)
    csv=folder/"controller.csv"
    csv.write_text("t_s,armed,rate_x_dps,rate_y_dps,rate_z_dps,tilt_deg\n"+
                   "\n".join(f"{i},{int(2<=i<=5)},1,2,3,0.5" for i in range(7))+"\n")
    receipt=tmp_path/"logs/bench/20261106_full_acquisition/pi_historical_manifest.json"
    receipt.parent.mkdir(parents=True)
    receipt.write_text(json.dumps(dict(files=[dict(path="recovered/controller.csv",
                       sha256=hashlib.sha256(csv.read_bytes()).hexdigest())])))
    inventory=tmp_path/"out/todays_tests_20261104/summary.json"
    inventory.parent.mkdir(parents=True)
    inventory.write_text(json.dumps(dict(associations=[dict(ulog_id=119,candidates=[
        dict(run="recovered",duration_difference_s=.01,tilt_correlation=.999)])])))
    frozen=dict(derived=True,log={"unchanged":True})
    observed=module.recovered_pi_plot_run(dict(ulog_id=119,offset_s=-1.5,duration_s=4.),frozen)
    assert observed["derived"] is False
    assert observed["log"]["time"][0]==-2
    assert observed["omega"].shape==(6,3)
    assert frozen==dict(derived=True,log={"unchanged":True})
    csv.write_text(csv.read_text()+"7,0,1,2,3,0.5\n")
    with pytest.raises(ValueError,match="differs from acquisition"):
        module.recovered_pi_plot_run(dict(ulog_id=119),frozen)


def test_browser_copy_preserves_camera_clock_orientation_and_original(tmp_path,monkeypatch):
    import json
    import subprocess
    import av
    import imageio_ffmpeg

    monkeypatch.setattr(module,"ROOT",tmp_path)
    monkeypatch.setattr(module,"OUT",tmp_path/"out")
    module.OUT.mkdir()
    ff=imageio_ffmpeg.get_ffmpeg_exe()
    base=tmp_path/"base.mp4";source=tmp_path/"rotated.mp4"
    subprocess.run([ff,"-hide_banner","-loglevel","error","-nostdin","-y",
        "-f","lavfi","-i","testsrc2=size=128x96:rate=10:duration=1",
        "-f","lavfi","-i","sine=frequency=440:duration=1",
        "-c:v","libx264","-pix_fmt","yuv420p","-c:a","aac","-shortest",str(base)],check=True)
    subprocess.run([ff,"-hide_banner","-loglevel","error","-nostdin","-y",
        "-display_rotation:v:0","90","-i",str(base),"-c","copy",str(source)],check=True)
    with av.open(str(source)) as c:
        assert abs(next(c.decode(video=0)).rotation)==90
    original_sha=module.sha(source)
    item=dict(path="rotated.mp4",video="rotated.mp4",era="test",sha256=original_sha)
    module.browser_media([item])
    manifest=json.loads((module.OUT/"browser_media.json").read_text(encoding="utf-8"))
    copy=manifest["records"][item["path"]]
    assert module.sha(source)==original_sha
    assert copy["height"]>copy["width"]  # Rotation is baked into the pixels.
    assert copy["codec"]=="vp8"
    with av.open(str(tmp_path/copy["playback_path"])) as c:
        frames=list(c.decode(video=0))
    assert len(frames)==10
    times=[float(f.pts*f.time_base) for f in frames]
    assert max(abs(t-i/10) for i,t in enumerate(times))<.01
    assert abs(copy["source_duration_s"]-copy["playback_duration_s"])<.1
    # A rerun reuses verified bytes rather than silently recompressing them.
    module.browser_media([item])
    assert module.sha(tmp_path/copy["playback_path"])==copy["playback_sha256"]
