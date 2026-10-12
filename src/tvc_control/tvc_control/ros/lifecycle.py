"""Start a node only if it is the only one of its kind; run it until Ctrl+C or shutdown, and
end without a traceback."""
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException


def refuse_a_second(topic, what, wait_s=2.0):
    """Exit before anything is published if another program already publishes `topic`.

    Two bridges or two controllers at once give the vehicle two sets of commands in turn
    (2026-10-06: the gimbal shook for 20 s, armed). The check is made once, at start, so a
    late second start can never take a running one down. Call it after rclpy.init()."""
    probe = rclpy.create_node('start_check_%d' % (time.time_ns() % 1000000))
    end = time.monotonic() + wait_s
    while time.monotonic() < end and probe.count_publishers(topic) == 0:
        rclpy.spin_once(probe, timeout_sec=0.1)
    others = probe.count_publishers(topic)
    probe.destroy_node()
    if others:
        print('NOT STARTED: %s is already running (%d publisher on %s). Stop it first; never '
              'run two.' % (what, others, topic), file=sys.stderr, flush=True)
        rclpy.shutdown()
        sys.exit(1)


def shut_down(node):
    """Destroy the node and shut rclpy down. A second Ctrl+C during this is not an error."""
    try:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def spin(node):
    """rclpy.spin with the clean ending every node here wants: a launch that is stopped sends
    the interrupt to each node, sometimes twice, and a log file must still be closed."""
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    except RuntimeError:
        # An interrupt that lands while the executor is waiting can surface as a plain
        # RuntimeError from rclpy once the context is gone. Anything else is a real error.
        if rclpy.ok():
            raise
    finally:
        shut_down(node)
