# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

from typing import List, Sequence
import math


def shortest_angular_distance(first: float, second: float) -> float:
    """Return the signed shortest distance from first to second."""
    return math.atan2(math.sin(second - first), math.cos(second - first))


def feedback_is_fresh(valid: bool, age_seconds: float, timeout_seconds: float) -> bool:
    """Return whether feedback is valid and recent enough for motion."""
    return (
        valid
        and math.isfinite(age_seconds)
        and age_seconds >= 0.0
        and math.isfinite(timeout_seconds)
        and timeout_seconds > 0.0
        and age_seconds <= timeout_seconds
    )


def steering_is_aligned(
        target_angles: Sequence[float], measured_angles: Sequence[float],
        tolerance_radians: float) -> bool:
    """Require every module to be within the approved steering tolerance."""
    if (
            len(target_angles) == 0
            or len(target_angles) != len(measured_angles)
            or not math.isfinite(tolerance_radians)
            or tolerance_radians <= 0.0):
        return False
    return all(
        math.isfinite(target)
        and math.isfinite(measured)
        and abs(shortest_angular_distance(measured, target)) <= tolerance_radians
        for target, measured in zip(target_angles, measured_angles)
    )


def rate_limit_velocities(
        previous: Sequence[float], desired: Sequence[float],
        maximum_accelerations: Sequence[float], period_seconds: float) -> List[float]:
    """Apply a symmetric per-axis acceleration limit."""
    if not (
            len(previous) == len(desired) == len(maximum_accelerations)
            and math.isfinite(period_seconds)
            and period_seconds > 0.0):
        return [0.0 for _ in desired]

    limited = []
    for old, target, maximum_acceleration in zip(
            previous, desired, maximum_accelerations):
        if not all(math.isfinite(value) for value in (old, target, maximum_acceleration)):
            limited.append(0.0)
            continue
        maximum_step = max(0.0, maximum_acceleration) * period_seconds
        limited.append(max(old - maximum_step, min(old + maximum_step, target)))
    return limited
