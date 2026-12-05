"""Scalar helpers shared by the simulator and controllers."""

def clamp(value, low, high):
    return min(high, max(low, value))
