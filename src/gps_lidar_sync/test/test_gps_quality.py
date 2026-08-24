import math

from gps_lidar_sync.gps_quality import gps_quality_reason


GOOD_COVARIANCE = [0.0] * 9
GOOD_COVARIANCE[0] = GOOD_COVARIANCE[4] = 0.04


def quality(**overrides):
    values = {
        "status": 2,
        "covariance_type": 1,
        "covariance": GOOD_COVARIANCE,
        "latitude": 10.0,
        "longitude": 20.0,
        "altitude": 10.0,
        "max_covariance": 25.0,
        "require_known_covariance": True,
    }
    values.update(overrides)
    return gps_quality_reason(**values)


def test_accepts_valid_rtk_fix():
    assert quality() is None


def test_rejects_no_fix_and_unknown_covariance():
    assert quality(status=-1) == "no_fix"
    assert quality(covariance_type=0) == "unknown_covariance"


def test_rejects_invalid_position_and_covariance():
    assert quality(latitude=math.nan) == "invalid_position"
    assert quality(longitude=181.0) == "invalid_position"
    covariance = list(GOOD_COVARIANCE)
    covariance[4] = 30.0
    assert quality(covariance=covariance) == "high_covariance"
