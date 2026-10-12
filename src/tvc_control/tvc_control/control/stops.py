"""The three situations that end a flight early. No clock, no I/O.

    1. Someone stops it    the transmitter's kill switch, STOP in the ground station,
                           or the stop command
    2. It has tipped over  the thrust axis is further than max_tilt_deg from vertical
    3. A link is lost      the controller's commands have stopped reaching the bridge

Every one of them ends the same way: motors off, gimbal centred, autopilot disarmed. A stop
is over once the autopilot reports disarmed; flying again takes a new arm command from a
person. Nothing here needs resetting.

The autopilot has failsafes of its own for the links this computer cannot watch: it disarms
when the transmitter is lost and when this computer goes silent (docs/FLIGHT_TEST.md).
"""

import math
from dataclasses import dataclass

from .mathx import tilt_angle

LANDED = "landed"       # not a stop: the normal end of a flight, disarmed the same way


@dataclass
class StopLimits:
    """settings/flight.yaml, section stops."""

    max_tilt_deg: float = 45.0      # thrust axis from vertical: beyond this it is not coming back
    tilt_samples: int = 3           # consecutive samples over the limit (30 ms at 100 Hz)
    link_timeout_s: float = 1.0     # no command from the controller for this long


class Stops:
    """Decides when a flight must end. Only an armed vehicle can be stopped."""

    def __init__(self, limits: StopLimits = None):
        self.limits = limits or StopLimits()
        self.active = False     # a stop is being carried out: armed, waiting for the disarm
        self.reason = ""        # why the last flight ended; cleared when the next one is armed
        self._armed = False
        self._tilted = 0

    def set_armed(self, armed):
        """Follow the autopilot's armed state."""
        armed = bool(armed)
        if armed and not self._armed:
            self.reason = ""
        if not armed:
            self.active = False
            self._tilted = 0
        self._armed = armed

    def stop(self, reason):
        """End the flight. Returns True if this call is the one that ended it."""
        if self.active or not self._armed:
            return False
        self.active, self.reason = True, str(reason)
        return True

    def check_tilt(self, quat):
        """Situation 2, once per state sample. Returns True when this sample ends the flight."""
        if self.active or not self._armed or not all(math.isfinite(v) for v in quat):
            return False
        tilt = math.degrees(tilt_angle(quat))
        self._tilted = self._tilted + 1 if tilt > self.limits.max_tilt_deg else 0
        if self._tilted >= self.limits.tilt_samples:
            return self.stop("tipped over: %.0f deg from vertical" % tilt)
        return False

    def check_link(self, command_age_s):
        """Situation 3, on the bridge's timer. Returns True when this check ends the flight."""
        if command_age_s > self.limits.link_timeout_s:
            return self.stop("link lost: no command from the controller for %.1f s" % command_age_s)
        return False
