"""Readiness for a person's ground-station ARM request."""
import math


def arm_block_reason(ap, command, age_s, *, max_throttle, timeout_s):
    """Return a reason to withhold ARM, or an empty string when ready."""
    if ap is None or command is None or not math.isfinite(age_s) or age_s > timeout_s:
        return "WAITING FOR PI"
    if ap.get("armed"):
        return "ARMED"
    if ap.get("stopping"):
        return "STOPPING"
    if not ap.get("preflight_ok"):
        return "PX4 CHECKS FAIL"
    if not ap.get("rc"):
        return "TRANSMITTER LOST"
    if not ap.get("kill_visible"):
        return "KILL NOT SEEN"
    if ap.get("kill"):
        return "RELEASE KILL"
    throttle = ap.get("throttle")
    if throttle is None or not math.isfinite(throttle) or not 0 <= throttle <= max_throttle:
        return "LOWER THROTTLE"
    motors = (command.get("motor_a"), command.get("motor_b"))
    if any(value is None or not math.isfinite(value) or value != 0 for value in motors):
        return "CONTROLLER NOT IDLE"
    return ""
