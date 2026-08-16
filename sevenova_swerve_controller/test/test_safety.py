import math

from sevenova_swerve_controller.safety import (
    feedback_is_fresh,
    rate_limit_velocities,
    shortest_angular_distance,
    steering_is_aligned,
)


def test_shortest_angular_distance_wraps_at_pi():
    distance = shortest_angular_distance(math.radians(179), math.radians(-179))
    assert math.isclose(distance, math.radians(2), abs_tol=1e-12)


def test_feedback_freshness_rejects_invalid_or_stale_feedback():
    assert feedback_is_fresh(True, 0.05, 0.10)
    assert not feedback_is_fresh(False, 0.05, 0.10)
    assert not feedback_is_fresh(True, 0.11, 0.10)
    assert not feedback_is_fresh(True, float("nan"), 0.10)


def test_all_steering_modules_must_be_aligned():
    targets = [0.0, 0.0, 0.0, 0.0]
    assert steering_is_aligned(targets, [0.01, -0.01, 0.02, 0.0], 0.05)
    assert not steering_is_aligned(targets, [0.01, -0.01, 0.20, 0.0], 0.05)


def test_velocity_rate_limit_is_applied_per_axis():
    limited = rate_limit_velocities(
        [0.0, 1.0, -1.0, 0.0],
        [2.0, -2.0, 2.0, 0.0],
        [4.0, 4.0, 4.0, 4.0],
        0.25,
    )
    assert limited == [1.0, 0.0, 0.0, 0.0]
