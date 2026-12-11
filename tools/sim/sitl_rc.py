"""A transmitter for the PX4 software build: publish stick and switch positions over DDS.

Only for tools/sim/px4_sitl_tests.sh. PX4 takes these as the pilot's input when COM_RC_IN_MODE is 1,
and passes them on in manual_control_setpoint, which is where the vehicle's bridge reads the
throttle stick and the kill switch channel.

    python3 tools/sim/sitl_rc.py "0:throttle=-1,aux1=-1" "8:throttle=0" "14:aux1=1"

Each argument is "seconds:field=value,...": from that time on the fields hold those values.
Sticks and aux channels are -1 to 1 as in PX4 (throttle -1 is the bottom).
"""
import sys
import time
import os

import rclpy
from px4_msgs.msg import ManualControlSetpoint, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def main():
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('simulated RC requires an isolated nonzero localhost DDS domain')
    after_arm = '--after-arm' in sys.argv[1:]
    steps = []
    for text in sys.argv[1:]:
        if text == '--after-arm':
            continue
        at, _, fields = text.partition(":")
        steps.append((float(at), {k: float(v) for k, v in (f.split("=") for f in fields.split(","))}))
    steps.sort(key=lambda step: step[0])
    rclpy.init()
    node = Node("sitl_rc")
    pub = node.create_publisher(ManualControlSetpoint, "/fmu/in/manual_control_input", QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST, depth=1))
    values = dict(roll=0.0, pitch=0.0, yaw=0.0, throttle=-1.0, aux1=-1.0)
    start = time.monotonic()
    arm_start = [None]
    def on_status(msg):
        if msg.arming_state == VehicleStatus.ARMING_STATE_ARMED and arm_start[0] is None:
            arm_start[0] = time.monotonic()
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', on_status, QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST, depth=1))
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            now = (0.0 if arm_start[0] is None else time.monotonic() - arm_start[0]) if after_arm else time.monotonic() - start
            while steps and steps[0][0] <= now:
                values.update(steps.pop(0)[1])
                print("%.1f s: %s" % (now, values), flush=True)
            msg = ManualControlSetpoint()
            msg.timestamp = msg.timestamp_sample = node.get_clock().now().nanoseconds // 1000
            msg.valid = True
            msg.data_source = ManualControlSetpoint.SOURCE_MAVLINK_0
            for name, value in values.items():
                setattr(msg, name, value)
            msg.sticks_moving = False
            pub.publish(msg)
            time.sleep(0.04)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
