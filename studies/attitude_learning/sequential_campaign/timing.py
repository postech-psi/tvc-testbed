"""Desktop timing metrics and deterministic sample-grid command latency."""
import copy


class PredictiveTiming:
    def __init__(self, controller, period_s, latency_s, initial_command):
        self.controller = controller
        self.period_ms = 1000. * period_s
        self.latency_s = latency_s
        self.active = copy.deepcopy(initial_command)
        self.pending = None
        self.last_call = 0.
        self.attempted = False

    def command(self, state, reference, t):
        self.attempted = False
        if self.pending is not None:
            ready, output = self.pending
            if t < ready - 1e-10:
                return self.active
            self.active = output
            self.pending = None
        before = self.solve_count()
        output = self.controller.command(state, reference, t - self.last_call)
        self.last_call = t
        self.attempted = self.solve_count() > before
        if not self.latency_s:
            self.active = output
        elif self.attempted:
            self.pending = (t + self.latency_s, copy.deepcopy(output))
        return self.active

    def solve_count(self):
        diagnostics = self.controller.diagnostics
        return diagnostics.get('solves', diagnostics.get('total_solves', 0))
