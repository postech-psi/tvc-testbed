"""Operator LAND closes vertical velocity until explicit takeover or an existing stop."""
from copy import deepcopy
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))
from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.position import NavigationSample
from tvc_control.control.sequence import FlightProfile, LandingSettings, HEIGHT, LAND, OFF
from tvc_control.control.types import EstimatedState


class Vehicle:
    def __init__(self):
        self.control = FlightController(load_vehicle_params(), load_gains("fast_plus"),
            FlightProfile(vertical="stick", spool_s=0.0), level_thrust=False)
        self.t = 0.
        self.step(throttle=0., height=0., engaged=False, armed=False)
        self.step(throttle=0., height=0.)
        for _ in range(120):
            self.step()

    def step(self, throttle=.53, height=.7, vz=0., engaged=True, armed=True, right=0., **options):
        self.t += .01
        nav = NavigationSample(self.t,self.t,1.,2.,0.,0.,True,True,True,.4)
        state = EstimatedState(pos_i=(1.,2.,3.+height),vel_i=(0.,0.,vz),stamp_s=self.t)
        return self.control.step(state,.01,engaged,Pilot(throttle,right),navigation=nav,
                                 now_s=self.t,armed=armed,**options)


def test_land_starts_without_ground_reference_and_has_no_touchdown_timeout():
    v = Vehicle()
    c = v.control
    c.sequence.ground_reference_valid = False
    assert c.request_landing(True)[0]
    for _ in range(1000):
        command, sequence = v.step(height=-20.,vz=0.)
        assert sequence.phase == LAND and sequence.mode == HEIGHT
        assert not sequence.finished and command.motor_a > 0. and command.motor_b > 0.
        assert c.controller.altitude.vz_des == -.10
        assert c.landing_status()["active"]
    v.step(engaged=False,armed=False)
    assert not c.landing_status()["enabled"]
    assert not c.request_landing(True)[0]


@pytest.mark.parametrize("down_mps", [.05,.10])
def test_land_uses_configured_rate_and_increases_thrust_when_falling_faster(down_mps):
    v = Vehicle()
    v.control.landing_settings = LandingSettings(descend_mps=down_mps)
    assert v.control.request_landing(True)[0]
    slow, fast = deepcopy(v), deepcopy(v)
    slower,_ = slow.step(vz=0.)
    faster,_ = fast.step(vz=-.3)
    assert faster.thrust_n > slower.thrust_n
    assert fast.control.controller.altitude.vz_des == -down_mps


def test_land_stops_path_keeps_gps_target_and_duplicate_preserves_override_anchor():
    v = Vehicle()
    c = v.control
    assert c.request_position_hold(True,now_s=v.t)[0]
    assert c.position_hold.request_motion("forward_2m")[0]
    for _ in range(10):
        v.step()
    target = c.position_hold.commanded_xy
    assert c.request_landing(True)[0]
    assert c.position_hold.enabled and not c.position_hold.motion.active
    assert c.position_hold.commanded_xy == target
    v.step(throttle=.55)
    assert c.request_landing(True)[0]
    assert c._landing_throttle == .53
    assert not c.request_altitude_hold(True,.7)[0]
    v.step(throttle=.59)
    assert not c.landing_status()["enabled"]
    assert c.position_hold.enabled
    for _ in range(5):
        v.step(throttle=.53)
    assert not c.landing_status()["enabled"]


@pytest.mark.parametrize("options", [
    dict(height_valid=False),
    dict(height_stamp_s=-20.),
    dict(height_reset_counter=1),
    dict(throttle=None),
    dict(engaged=False),
    dict(engaged=False,armed=False),
    dict(throttle=0.),
])
def test_loss_or_explicit_takeover_releases_land_without_automatic_restart(options):
    v = Vehicle()
    assert v.control.request_landing(True)[0]
    command,_ = v.step(**options)
    assert not v.control.landing_status()["enabled"]
    if options.get("engaged") is False or ("throttle" in options and options["throttle"] in (None,0.)):
        assert command.thrust_n == 0.
    v.step()
    assert not v.control.landing_status()["enabled"]


def test_manual_release_slews_from_last_thrust_and_keeps_attitude_and_gps():
    v = Vehicle()
    assert v.control.request_landing(True)[0]
    command,_ = v.step(vz=-.2)
    attitude = v.control.controller.attitude
    assert v.control.request_landing(False)[0]
    manual,_ = v.step()
    assert abs(manual.thrust_n-command.thrust_n) <= .12+1e-8
    assert v.control.controller.attitude is attitude


def test_settings_validate_numbers_and_reset_clears_landing():
    assert LandingSettings(**load_flight()["landing"]).descend_mps == .10
    for value in (0.,-1.,True,math.nan,math.inf,".1"):
        with pytest.raises(ValueError):
            LandingSettings(descend_mps=value)
    v = Vehicle()
    for bad in (1,"on",None):
        assert not v.control.request_landing(bad)[0]
    v.control.request_landing(True)
    v.control.reset()
    assert not v.control.landing_status()["enabled"]


# --- automatic LAND: transmitter loss only (battery warnings removed 2026-12-04) -------------

def test_protection_reason_starts_land_that_continues_without_transmitter():
    v = Vehicle()
    c = v.control
    command, sequence = v.step(protect_reason='transmitter lost')
    assert c.landing_status()["enabled"] and c._landing_auto
    assert c.auto_land_event.startswith('automatic LAND: transmitter lost')
    for _ in range(300):
        command, sequence = v.step(throttle=None, protect_reason='transmitter lost')
        assert sequence.phase == LAND and sequence.mode == HEIGHT
        assert command.motor_a > 0. and command.motor_b > 0.
        assert c.controller.altitude.vz_des == pytest.approx(-.10)


def test_operator_takeover_of_automatic_land_is_not_reengaged_for_the_same_reason():
    v = Vehicle()
    c = v.control
    v.step(protect_reason='transmitter lost')
    assert c._landing_auto
    v.step(throttle=.8, protect_reason='transmitter lost')     # deliberate stick move
    assert not c.landing_status()["enabled"]
    for _ in range(20):
        v.step(throttle=.8, protect_reason='transmitter lost')
        assert not c.landing_status()["enabled"]
    v.step(throttle=.8, protect_reason='another reason')               # a new reason
    assert c.landing_status()["enabled"]


def test_protection_reason_does_not_start_land_on_the_ground():
    v = Vehicle()
    v.step(engaged=False, armed=False)
    v.step(engaged=False, armed=False, protect_reason='transmitter lost')
    assert not v.control.landing_status()["enabled"]


def test_transmitter_loss_without_land_still_stops_manual_motors():
    v = Vehicle()
    command, sequence = v.step(throttle=None)
    assert sequence.mode == OFF
