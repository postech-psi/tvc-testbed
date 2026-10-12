"""Unpause Gazebo once the controller and the bridges are connected, then exit.

The world starts paused. Unpausing after a fixed wait let the vehicle fall whenever a node was
slow to start; this waits for the nodes instead.
"""
import subprocess
import time

import rclpy
from rclpy.node import Node


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control sim_start`."""
    rclpy.init(args=args)
    node = Node('sim_start')
    world = node.declare_parameter('world', 'tvc_flight').value
    timeout_s = float(node.declare_parameter('timeout_s', 60.0).value)
    settle_s = float(node.declare_parameter('settle_s', 1.0).value)

    def ready():
        return (node.count_publishers('/tvc/command') > 0          # controller, warmed up
                and node.count_subscribers('/tvc/command') > 0     # adapter
                and node.count_subscribers('/tvc_vehicle/command/motor_speed') > 0   # Gazebo bridge
                and node.count_publishers('/gz/odometry') > 0)

    # Wall-clock waiting: simulated time does not move while the world is paused.
    start = time.monotonic()
    try:
        while rclpy.ok() and not ready():
            if time.monotonic() - start > timeout_s:
                node.get_logger().error('nodes not connected after %.0f s: leaving the world paused'
                                        % timeout_s)
                return
            rclpy.spin_once(node, timeout_sec=0.2)
        time.sleep(settle_s)
        result = subprocess.run(
            ['gz', 'service', '-s', '/world/%s/control' % world, '--reqtype', 'gz.msgs.WorldControl',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', 'pause: false'],
            capture_output=True, text=True)
        node.get_logger().info('world unpaused after %.1f s (%s)' % (
            time.monotonic() - start, (result.stdout or result.stderr).strip()))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
