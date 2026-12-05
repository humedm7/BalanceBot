"""Signed STEP/DIR pulse scheduling and emitted-step counts."""

from dataclasses import dataclass
from math import ceil, floor, pi

from ..numerics import clamp

FULL_STEP = 2*pi/200


@dataclass(slots=True)
class PulseChannel:
    step: float
    count: int = 0
    phase: float = 0.
    direction: int = 0
    last_edge_s: float = -1.
    frequency: float = 0.
    issued: int = 0
    edge_period_s: float = 0.

    def advance(self, velocity, dt, time):
        delta = velocity*dt/self.step
        self.frequency = velocity/self.step
        self.issued = 0
        if delta == 0.:
            return self.count*self.step
        direction = 1 if delta > 0. else -1
        delay = 0.
        if direction != self.direction:
            # The MP6500 minimum is 200 ns DIR setup/hold, 1 µs STEP.
            # Use 2 µs DIR setup/hold; configured rates leave at least 41 µs between STEP edges.
            delay = max(0., self.last_edge_s + 2e-6 - time) + 2e-6
            self.direction = direction
        if delay >= dt:
            return self.count*self.step
        phase0 = self.phase
        self.phase += delta*(dt-delay)/dt
        self.issued = floor(self.phase) if self.phase >= 1. else ceil(self.phase) if self.phase <= -1. else 0
        if self.issued:
            self.edge_period_s = self.step/abs(velocity)
            self.last_edge_s = time + delay + clamp((self.issued - phase0)*dt/delta, 0., dt-delay)
            self.count += self.issued
            self.phase -= self.issued
        return self.count*self.step

    def count_at(self, time):
        if not self.issued or time >= self.last_edge_s:
            return self.count
        remaining = min(abs(self.issued), ceil((self.last_edge_s-time)/self.edge_period_s-1e-10))
        return self.count - self.direction*remaining
