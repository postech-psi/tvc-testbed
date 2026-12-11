"""Independent capture observation tolerates callback ordering, not wrong targets."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import patch


def fixture_module():
    path = Path(__file__).resolve().parents[1] / 'tools/sim/sitl_navigation.py'
    spec = importlib.util.spec_from_file_location('sitl_navigation_fixture', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {
        'rclpy': NS(), 'rclpy.node': NS(Node=object),
        'std_msgs': NS(), 'std_msgs.msg': NS(String=NS),
        'tvc_msgs': NS(), 'tvc_msgs.msg': NS(AutopilotState=NS, ControlDebug=NS),
    }):
        spec.loader.exec_module(module)
    return module


def test_capture_waits_for_independent_callback_without_weakening_spatial_match():
    module = fixture_module()
    target = (.04263476, .13641649)
    positions = [(19.95, target[0] + .001, target[1])]
    assert module.capture_distance(target, positions, 20.) > 1e-4
    # The AP callback carrying the captured XY may follow its confirming debug callback.
    positions.append((20.03, *target))
    assert module.capture_distance(target, positions, 20.) == 0.


def test_missing_invalid_or_outside_request_window_samples_cannot_validate_capture():
    module = fixture_module()
    target = (1., 2.)
    for positions in ([], [(19.49, *target)], [(20.51, *target)],
                      [(20., math.nan, 2.)], [(20., 1., math.inf)]):
        assert math.isinf(module.capture_distance(target, positions, 20.))


def test_capture_keeps_existing_submillimetre_tolerance():
    module = fixture_module()
    assert module.capture_distance((1., 2.), [(20., 1.00015, 2.)], 20.) > 1e-4
