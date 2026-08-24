import math

from gps_lidar_sync.gps_distance_dashboard import DistanceTracker


class AmbiguousCovariance(list):
    """Match NumPy's refusal to coerce multi-element arrays to bool."""

    def __bool__(self):
        raise ValueError("ambiguous truth value")


def test_first_fix_is_zero_origin():
    tracker = DistanceTracker()
    result, reason = tracker.update(10.0, 20.0, 0.0)
    assert reason is None
    assert result["displacement_m"] == 0.0
    assert result["cumulative_distance_m"] == 0.0


def test_supplied_static_reference_is_reported_separately():
    tracker = DistanceTracker(
        static_reference=(10.0, 20.0, 0.0))
    result, reason = tracker.update(10.001, 20.001, 0.0)
    assert reason is None
    assert result["displacement_m"] == 0.0
    assert math.isclose(
        result["supplied_static_distance_m"], 156.238256,
        rel_tol=1e-6)


def test_next_fix_reports_displacement_and_path():
    tracker = DistanceTracker()
    tracker.update(10.0, 20.0, 0.0)
    result, reason = tracker.update(10.0001, 20.0, 0.0)
    assert reason is None
    assert result["displacement_m"] > 10.0
    assert math.isclose(
        result["displacement_m"], result["cumulative_distance_m"], rel_tol=1e-9)
    assert math.isclose(
        result["step_distance_m"], result["cumulative_distance_m"], rel_tol=1e-9)


def test_invalid_fix_does_not_change_origin():
    tracker = DistanceTracker()
    tracker.update(10.0, 20.0, 0.0)
    result, reason = tracker.update(float("nan"), 20.0, 0.0)
    assert result is None
    assert reason == "invalid_position"
    assert tracker.fix_count == 1


def test_array_like_covariance_is_accepted_without_boolean_coercion():
    tracker = DistanceTracker()
    covariance = AmbiguousCovariance([0.01, 0.0, 0.0,
                                      0.0, 0.01, 0.0,
                                      0.0, 0.0, 0.04])
    result, reason = tracker.update(
        10.0, 20.0, 0.0, covariance=covariance)
    assert reason is None
    assert result["displacement_m"] == 0.0
