"""Controller output and solver diagnostics."""

from dataclasses import dataclass


@dataclass(slots=True)
class ControlSample:
    accel: float
    status: str
    solve_ms: float = 0.
    iterations: int = 0
    slack: float = 0.
    residual: float = 0.
    pitch_offset: float = 0.
    learned_trim: float = 0.
