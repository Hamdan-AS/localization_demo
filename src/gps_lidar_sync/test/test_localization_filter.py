import math

from gps_lidar_sync.localization_filter import GpsVelocityEkf


def test_position_and_velocity_updates_initialize_and_follow_motion():
    ekf = GpsVelocityEkf(acceleration_noise_mps2=0.5)
    ekf.initialize(0.0, 0.0, 1.0, 0.0, position_variance_m2=1.0)
    ekf.predict(1.0)
    ekf.update_position(1.0, 0.0, 0.04, 0.04)
    ekf.update_velocity(1.0, 0.0, 0.01, 0.01)
    assert 0.9 < ekf.east_m < 1.1
    assert abs(ekf.north_m) < 0.1
    assert 0.8 < ekf.velocity_x_mps < 1.1
    assert ekf.distance_travelled_m > 0.9


def test_heading_is_held_when_stationary():
    ekf = GpsVelocityEkf()
    ekf.initialize(0.0, 0.0, 0.0, 0.0)
    assert math.isclose(ekf.yaw_rad(0.75, 0.05), 0.75)
    ekf.update_velocity(0.0, 1.0, 0.01, 0.01)
    assert math.isclose(ekf.yaw_rad(0.0, 0.05), math.pi / 2.0, abs_tol=1e-6)


def test_prediction_keeps_covariance_symmetric_and_positive():
    ekf = GpsVelocityEkf()
    ekf.initialize(0.0, 0.0, 1.0, 0.0)
    ekf.predict(2.0)
    for row in range(4):
        assert ekf.covariance[row][row] > 0.0
        for column in range(4):
            assert math.isclose(
                ekf.covariance[row][column],
                ekf.covariance[column][row],
                rel_tol=1e-9,
                abs_tol=1e-9,
            )
