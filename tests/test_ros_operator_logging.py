"""Runtime refusal and recovery with the real ROS executor and messages."""

import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))


def test_position_test_accept_refuse_and_stop_with_real_ros_logger(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("tvc_msgs.msg")
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from tvc_msgs.msg import ActuatorCommand, AutopilotState
    from tvc_control.ros.controller import ControllerNode

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init(args=["--ros-args", "-p", "vertical:=stick"], domain_id=29)
    controller = listener = executor = None
    try:
        controller = ControllerNode()
        listener = rclpy.create_node("operator_logging_observer")
        executor = SingleThreadedExecutor()
        executor.add_node(controller)
        executor.add_node(listener)
        replies = []
        commands = []
        listener.create_subscription(String, "/tvc/operator_result",
                                     lambda message: replies.append(message.data), 10)
        listener.create_subscription(ActuatorCommand, "/tvc/command", commands.append, 10)
        position_test = listener.create_publisher(String, "/tvc/position_test", 10)
        landing = listener.create_publisher(String, "/tvc/landing", 10)

        def spin_until(predicate):
            deadline = time.monotonic() + 3.0
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            assert predicate()

        def update_state(in_flight=False):
            now = controller.get_clock().now()
            stamp_s = now.nanoseconds * 1e-9
            autopilot = AutopilotState()
            autopilot.header.stamp = now.to_msg()
            autopilot.position_valid = autopilot.heading_valid = autopilot.gps_valid = True
            autopilot.rc_valid = autopilot.height_valid = True
            autopilot.navigation_stamp_s = autopilot.gps_stamp_s = autopilot.height_sample_s = stamp_s
            autopilot.horizontal_accuracy_m = 0.4
            autopilot.armed = autopilot.offboard = in_flight
            autopilot.throttle = .53 if in_flight else 0.
            if in_flight:
                controller.flight.sequence.phase = "fly"
                controller.flight.sequence._thrust = controller.flight.weight_n
            controller._autopilot = autopilot
            state = Odometry()
            state.header.stamp = now.to_msg()
            state.pose.pose.orientation.w = 1.0
            controller.on_state(state)

        spin_until(lambda: controller.operator_result_pub.get_subscription_count() == 1
                   and controller.cmd_pub.get_subscription_count() == 1
                   and position_test.get_subscription_count() == 1
                   and landing.get_subscription_count() == 1)
        update_state()
        spin_until(lambda: len(commands) == 1)
        controller.on_position_hold(String(data="on"))
        request = String(data='{"pattern":"forward_2m"}')
        position_test.publish(request)
        spin_until(lambda: len(replies) == 2)
        assert controller.flight.position_hold.motion.active
        position_test.publish(request)
        spin_until(lambda: len(replies) == 3)
        assert controller.flight.position_hold.motion.active
        update_state()
        position_test.publish(String(data='{"stop":true}'))
        spin_until(lambda: len(replies) == 4 and len(commands) == 2)
        assert not controller.flight.position_hold.motion.active
        assert "forward_2m: accepted" in replies[1]
        assert "forward_2m: refused" in replies[2]
        assert "stop the current" in replies[2]
        assert "stop: accepted" in replies[3]
        controller.on_altitude_hold(String(data='{"target_m":' + '9' * 400 + '}'))
        controller.on_altitude_hold(String(data='{"enabled":false}'))
        controller.on_position_hold(String(data="invalid"))
        controller.on_position_hold(String(data="off"))
        spin_until(lambda: len(replies) == 8)
        assert replies[4] == "ALT HOLD: unsupported request"
        assert "ALT HOLD off: accepted" in replies[5]
        assert replies[6] == "GPS HOLD: unsupported request"
        assert "GPS HOLD off: accepted" in replies[7]
        update_state(in_flight=True)
        landing.publish(String(data='{"enabled":true}'))
        spin_until(lambda: len(replies) == 9)
        landing.publish(String(data='{"enabled":true}'))
        spin_until(lambda: len(replies) == 10)
        controller.on_position_test(request)
        update_state(in_flight=True)
        landing.publish(String(data='{"enabled":false}'))
        spin_until(lambda: len(replies) == 12 and len(commands) == 4)
        assert "LAND on: accepted" in replies[8]
        assert "already descending" in replies[9]
        assert "GPS TEST refused: LAND is active" in replies[10]
        assert "LAND off: accepted" in replies[11]
    finally:
        if executor is not None:
            executor.shutdown()
        if listener is not None:
            listener.destroy_node()
        if controller is not None:
            controller.destroy_node()
        rclpy.shutdown()


def test_px4_bridge_ignores_corrupt_samples_without_extending_watchdog(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("px4_msgs.msg")
    pytest.importorskip("tvc_msgs.msg")
    from px4_msgs.msg import VehicleOdometry, VehicleStatus
    from tvc_msgs.msg import ActuatorCommand
    from tvc_control.ros.px4_bridge import Px4BridgeNode

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init(args=[], domain_id=29)
    bridge = None
    try:
        bridge = Px4BridgeNode()
        bridge.publish_actuators = Mock()
        bridge.force_disarm = Mock()
        bridge.odom_pub = Mock()
        bridge.on_status(VehicleStatus(arming_state=VehicleStatus.ARMING_STATE_ARMED))
        valid = ActuatorCommand(axis_convention=ActuatorCommand.AXIS_CONVENTION_ROCKET_V2)
        bridge.on_cmd(valid)
        last = bridge._last_cmd_s
        bridge.on_cmd(ActuatorCommand())
        bridge.on_cmd(ActuatorCommand(axis_convention=valid.axis_convention, motor_a=math.nan))
        bad_stamp = ActuatorCommand(axis_convention=valid.axis_convention)
        bad_stamp.state_stamp.sec = -1
        bridge.on_cmd(bad_stamp)
        assert bridge._last_cmd_s == last
        bridge.publish_actuators.assert_called_once()
        bridge.force_disarm.assert_not_called()

        odometry = VehicleOdometry()
        odometry.q = [0.0, 0.0, 0.0, 0.0]
        bridge.on_px4_odometry(odometry)
        odometry.q = [1.0, 0.0, 0.0, 0.0]
        odometry.angular_velocity = [math.nan, 0.0, 0.0]
        bridge.on_px4_odometry(odometry)
        bridge.odom_pub.publish.assert_not_called()
        odometry.angular_velocity = [0.0, 0.0, 0.0]
        odometry.position = [0.0, 0.0, math.nan]
        odometry.velocity = [0.0, 0.0, 0.0]
        bridge.on_px4_odometry(odometry)
        assert math.isnan(bridge.odom_pub.publish.call_args.args[0].pose.pose.position.z)

        bridge.on_cmd(valid)
        assert bridge.publish_actuators.call_count == 2
        bridge._last_cmd_s = time.monotonic() - bridge.stops.limits.link_timeout_s - 0.1
        bridge.on_cmd(bad_stamp)
        bridge.heartbeat()
        assert bridge.stops.reason.startswith("link lost")
        bridge.force_disarm.assert_called_once()
    finally:
        if bridge is not None:
            bridge.destroy_node()
        rclpy.shutdown()


def test_bench_recording_error_closes_log_and_keeps_callback_available():
    pytest.importorskip("rclpy")
    pytest.importorskip("tvc_msgs.msg")
    from nav_msgs.msg import Odometry
    from tvc_control.ros.bench_command import BenchCommandNode

    bench = SimpleNamespace(_log_file=Mock(), _log=Mock(), _command=(0.0, 0.0, 0.0),
                            _armed=True, get_logger=Mock())
    bench.close = lambda: BenchCommandNode.close(bench)
    bench._log.writerow.side_effect = OSError("disk full")
    bench._log_file.close.side_effect = OSError("disk full")
    BenchCommandNode.on_state(bench, Odometry())
    BenchCommandNode.on_state(bench, Odometry())
    assert bench._log_file is None
    bench.get_logger.return_value.error.assert_called_once()


def test_gazebo_rejects_invalid_commands_without_refreshing_its_watchdog():
    pytest.importorskip("rclpy")
    pytest.importorskip("tvc_msgs.msg")
    pytest.importorskip("actuator_msgs.msg")
    from tvc_msgs.msg import ActuatorCommand
    from tvc_control.ros.gazebo_bridge import GazeboBridgeNode

    bridge = SimpleNamespace(_cmd_s=1.0, _commands=[], actuators=None, get_logger=Mock(),
                             now_s=lambda: 2.0)
    GazeboBridgeNode.on_cmd(bridge, ActuatorCommand())
    valid_axis = ActuatorCommand.AXIS_CONVENTION_ROCKET_V2
    GazeboBridgeNode.on_cmd(bridge, ActuatorCommand(axis_convention=valid_axis, motor_a=math.nan))
    assert not bridge._commands and bridge._cmd_s == 1.0
    GazeboBridgeNode.on_cmd(bridge, ActuatorCommand(axis_convention=valid_axis))
    assert bridge._cmd_s == 2.0 and len(bridge._commands) == 1
