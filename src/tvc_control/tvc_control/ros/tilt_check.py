"""Hand-tilt check: does the gimbal answer a lean on the right ring, in the right direction?

Run it next to px4_bridge_node, with or without the controller. Lean the top of the vehicle
toward a leg by hand and read the lines it prints, twice a second:

    lean 4.8 deg toward 2 deg (leg 1) | requested inner ... outer ...
    nominal feedback-only stack direction ... | verify actual motion separately

Directions are seen from above, counter-clockwise from leg 1:
leg 2 is at 120 degrees, leg 3 at 240. The board arrow need not point at leg 1.
To right itself the vehicle must push its base under its
top, so the ideal bottom-of-stack correction is AWAY from the lean. This tool reads commands,
not ring positions: it cannot certify physical signs, linkage alignment, or the sensor mount.
With a nonidentity lateral moment response, it omits the ideal direction comparison.
Watching the gimbal itself needs the vehicle armed with the motors
disabled and the propellers off (docs/FLIGHT_TEST.md, section 4, stage 0).
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from tvc_msgs.msg import ActuatorCommand
from tvc_control.ros.lifecycle import spin
from tvc_control.config import load_px4, load_vehicle_params
from tvc_control.control.mathx import tilt_angle
from tvc_control.ros.px4_convert import (body_x_azimuth, lean_azimuth, nearest_leg, stack_azimuth,
                                         wrap_deg)


class TiltCheck(Node):
    def __init__(self):
        super().__init__('tilt_check')
        self.min_lean_deg = float(self.declare_parameter('min_lean_deg', 2.0).value)
        # Keep the physical leg reference separate from sensor-frame conversion.
        mounting = load_px4()['mounting']
        self.body_x = body_x_azimuth(float(mounting['forward_to_body_x_deg']),
                                    float(mounting.get('forward_azimuth_from_leg1_deg', 0.0)))
        p = load_vehicle_params()
        self.ideal_response = p.lateral_moment_response.matrix == ((1.0, 0.0), (0.0, 1.0))
        self.trim = (p.cg_trim_x / p.L, -p.cg_trim_y / p.L)      # ring angles of the CG trim
        self.quat = None
        self.cmd = None
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Odometry, '/tvc/state', self.on_odometry, qos)
        self.create_subscription(ActuatorCommand, '/tvc/command',
                                 lambda m: setattr(self, 'cmd', m), qos)
        self.create_timer(0.5, self.report)
        self.get_logger().info(
            'body +x is %.0f deg counter-clockwise of leg 1 (mounting.forward_to_body_x_deg = %.1f)'
            % (self.body_x, load_px4()['mounting']['forward_to_body_x_deg']))

    def on_odometry(self, msg):
        o = msg.pose.pose.orientation
        self.quat = (o.w, o.x, o.y, o.z)

    def report(self):
        if self.quat is None:
            print('no state yet: is px4_bridge_node running?', flush=True)
            return
        lean = math.degrees(tilt_angle(self.quat))
        if lean < self.min_lean_deg:
            print('lean %4.1f deg: lean the top at least %.0f deg toward a leg' % (lean, self.min_lean_deg),
                  flush=True)
            return
        toward = lean_azimuth(self.quat, self.body_x)
        leg, off = nearest_leg(toward)
        text = 'lean %4.1f deg toward %3.0f deg (leg %d%+.0f)' % (lean, toward, leg, off)
        if self.cmd is None:
            print(text + ' | no controller running: start it to see the gimbal command', flush=True)
            return
        raw = math.hypot(self.cmd.gimbal_inner_rad, self.cmd.gimbal_outer_rad)
        text += ' | requested inner %+.1f outer %+.1f deg' % (
            math.degrees(self.cmd.gimbal_inner_rad), math.degrees(self.cmd.gimbal_outer_rad))
        if not self.ideal_response:
            print(text + ' | coupled allocation: no ideal direction verdict; observe actual rings',
                  flush=True)
            return
        inner = self.cmd.gimbal_inner_rad - self.trim[0]
        outer = self.cmd.gimbal_outer_rad - self.trim[1]
        # Disarmed or idle the command is exactly zero; spooling it is the trim. Neither is an
        # answer to the lean, so no verdict (on 2026-10-06 a disarmed run printed WRONG).
        if raw == 0.0 or math.degrees(math.hypot(inner, outer)) < 0.3:
            print(text + ' | gimbal not answering (attitude loop off: disarmed, idle or spooling)',
                  flush=True)
            return
        stack = stack_azimuth(inner, outer, self.body_x)
        miss = abs(wrap_deg(stack - toward - 180.0))
        print('%s | nominal feedback-only stack direction %3.0f deg (%.0f deg from ideal '
              'away direction); verify actual motion separately' % (text, stack, miss), flush=True)


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control tilt_check`."""
    rclpy.init(args=args)
    node = TiltCheck()
    spin(node)


if __name__ == '__main__':
    main()
