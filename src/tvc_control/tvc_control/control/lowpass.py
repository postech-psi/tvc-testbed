"""Second-order low-pass for a signal sampled at an uneven step."""

import math


class LowPass:
    """Butterworth low-pass, 12 dB per octave above `cutoff_hz`; 0 switches it off.

    Written as a state-variable filter with trapezoidal integration, so `dt` is an argument
    of every step, as in PID: the controller runs one step for every state that arrives and
    the step is not exactly constant.
    """

    def __init__(self, cutoff_hz, damping=0.7071):
        self.cutoff_hz = float(cutoff_hz)
        self.k = 2.0 * damping
        self.reset()

    def reset(self):
        """Forget the signal: the output starts from zero."""
        self._s1 = self._s2 = 0.0

    def update(self, x, dt):
        if self.cutoff_hz <= 0.0 or dt <= 0.0:
            return x
        g = math.tan(min(math.pi * self.cutoff_hz * dt, 1.5))
        v1 = (self._s1 + g * (x - self._s2)) / (1.0 + g * (g + self.k))
        v2 = self._s2 + g * v1
        self._s1, self._s2 = 2.0 * v1 - self._s1, 2.0 * v2 - self._s2
        return v2
