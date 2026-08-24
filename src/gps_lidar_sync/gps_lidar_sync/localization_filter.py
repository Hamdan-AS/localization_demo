"""Small dependency-free planar GPS/velocity EKF.

The filter is deliberately limited to the measurements available in this bag:
local ENU position from GPS and horizontal velocity from ``/vel``.  LiDAR
odometry can be added later as another measurement source without changing the
state layout.
"""

from __future__ import annotations

import math


def _zeros(rows: int, cols: int):
    return [[0.0 for _ in range(cols)] for _ in range(rows)]


def _identity(size: int):
    result = _zeros(size, size)
    for index in range(size):
        result[index][index] = 1.0
    return result


def _transpose(matrix):
    return [list(column) for column in zip(*matrix)]


def _matmul(left, right):
    rows = len(left)
    inner = len(right)
    cols = len(right[0])
    return [
        [sum(left[row][k] * right[k][column] for k in range(inner))
         for column in range(cols)]
        for row in range(rows)
    ]


def _matadd(left, right):
    return [
        [left[row][column] + right[row][column]
         for column in range(len(left[0]))]
        for row in range(len(left))
    ]


def _mat_sub(left, right):
    return [
        [left[row][column] - right[row][column]
         for column in range(len(left[0]))]
        for row in range(len(left))
    ]


def _inverse_2x2(matrix):
    determinant = matrix[0][0] * matrix[1][1] - matrix[0][1] * matrix[1][0]
    if not math.isfinite(determinant) or abs(determinant) < 1e-12:
        raise ValueError("singular EKF innovation covariance")
    return [
        [matrix[1][1] / determinant, -matrix[0][1] / determinant],
        [-matrix[1][0] / determinant, matrix[0][0] / determinant],
    ]


class GpsVelocityEkf:
    """Constant-velocity EKF with state ``[east, north, vx, vy]``."""

    def __init__(
        self,
        initial_position_variance_m2: float = 25.0,
        initial_velocity_variance_m2s2: float = 4.0,
        acceleration_noise_mps2: float = 1.0,
    ):
        self.initial_position_variance = float(initial_position_variance_m2)
        self.initial_velocity_variance = float(initial_velocity_variance_m2s2)
        self.acceleration_noise = max(1e-6, float(acceleration_noise_mps2))
        self.state = [0.0, 0.0, 0.0, 0.0]
        self.covariance = _zeros(4, 4)
        self.initialized = False
        self.distance_travelled_m = 0.0

    def initialize(self, east_m, north_m, velocity_x_mps=0.0, velocity_y_mps=0.0,
                   position_variance_m2=None):
        position_variance = (
            self.initial_position_variance if position_variance_m2 is None
            else max(1e-6, float(position_variance_m2))
        )
        self.state = [
            float(east_m), float(north_m),
            float(velocity_x_mps), float(velocity_y_mps),
        ]
        self.covariance = _zeros(4, 4)
        self.covariance[0][0] = position_variance
        self.covariance[1][1] = position_variance
        self.covariance[2][2] = self.initial_velocity_variance
        self.covariance[3][3] = self.initial_velocity_variance
        self.initialized = True
        self.distance_travelled_m = 0.0

    def predict(self, dt_sec: float):
        if not self.initialized:
            return
        dt = max(0.0, float(dt_sec))
        if dt == 0.0:
            return
        old_east, old_north = self.state[0], self.state[1]
        self.state[0] += self.state[2] * dt
        self.state[1] += self.state[3] * dt

        transition = [
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        acceleration_variance = self.acceleration_noise ** 2
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q_position = 0.25 * dt4 * acceleration_variance
        q_cross = 0.5 * dt3 * acceleration_variance
        q_velocity = dt2 * acceleration_variance
        process_noise = _zeros(4, 4)
        process_noise[0][0] = q_position
        process_noise[0][2] = process_noise[2][0] = q_cross
        process_noise[2][2] = q_velocity
        process_noise[1][1] = q_position
        process_noise[1][3] = process_noise[3][1] = q_cross
        process_noise[3][3] = q_velocity
        self.covariance = _matadd(
            _matmul(_matmul(transition, self.covariance), _transpose(transition)),
            process_noise,
        )
        self.distance_travelled_m += math.hypot(
            self.state[0] - old_east, self.state[1] - old_north)
        self._symmetrize_covariance()

    def update_position(self, east_m, north_m, variance_east_m2, variance_north_m2):
        if not self.initialized:
            self.initialize(east_m, north_m,
                            position_variance_m2=max(variance_east_m2, variance_north_m2))
            return
        self._update(
            [float(east_m), float(north_m)],
            [[max(1e-6, float(variance_east_m2)), 0.0],
             [0.0, max(1e-6, float(variance_north_m2))]],
            [0, 1],
        )

    def update_velocity(self, velocity_x_mps, velocity_y_mps,
                        variance_x_m2s2, variance_y_m2s2):
        if not self.initialized:
            return
        self._update(
            [float(velocity_x_mps), float(velocity_y_mps)],
            [[max(1e-6, float(variance_x_m2s2)), 0.0],
             [0.0, max(1e-6, float(variance_y_m2s2))]],
            [2, 3],
        )

    def _update(self, measurement, measurement_covariance, indices):
        predicted = [self.state[index] for index in indices]
        innovation = [measurement[i] - predicted[i] for i in range(2)]
        h = _zeros(2, 4)
        for row, index in enumerate(indices):
            h[row][index] = 1.0
        innovation_covariance = _matadd(
            _matmul(_matmul(h, self.covariance), _transpose(h)),
            measurement_covariance,
        )
        inverse = _inverse_2x2(innovation_covariance)
        gain = _matmul(
            _matmul(self.covariance, _transpose(h)), inverse)
        for row in range(4):
            self.state[row] += sum(gain[row][column] * innovation[column]
                                   for column in range(2))
        identity = _identity(4)
        self.covariance = _matmul(
            _mat_sub(identity, _matmul(gain, h)), self.covariance)
        self._symmetrize_covariance()

    def _symmetrize_covariance(self):
        for row in range(4):
            for column in range(row + 1, 4):
                value = 0.5 * (self.covariance[row][column] +
                               self.covariance[column][row])
                self.covariance[row][column] = value
                self.covariance[column][row] = value
            self.covariance[row][row] = max(1e-9, self.covariance[row][row])

    @property
    def east_m(self):
        return self.state[0]

    @property
    def north_m(self):
        return self.state[1]

    @property
    def velocity_x_mps(self):
        return self.state[2]

    @property
    def velocity_y_mps(self):
        return self.state[3]

    @property
    def horizontal_speed_mps(self):
        return math.hypot(self.state[2], self.state[3])

    def yaw_rad(self, previous_yaw=0.0, minimum_speed_mps=0.05):
        if self.horizontal_speed_mps >= minimum_speed_mps:
            return math.atan2(self.state[3], self.state[2])
        return float(previous_yaw)
