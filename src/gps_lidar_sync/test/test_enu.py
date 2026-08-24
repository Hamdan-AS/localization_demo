import math

from gps_lidar_sync.enu import gps_to_enu, static_distance


def test_reference_is_origin():
    assert gps_to_enu(10.0, 20.0, 10.0, 10.0, 20.0, 10.0) == (0.0, 0.0, 0.0)


def test_static_distance_is_consistent():
    result = static_distance(10.0009, 20.0, 5.0, 10.0, 20.0, 5.0)
    assert math.isclose(result["horizontal_m"], abs(result["north_m"]))
    assert 99.0 < result["horizontal_m"] < 101.0
