"""GPS/velocity localization baseline for the recorded rover bag.

This node publishes a real filtered odometry stream from the available GPS and
velocity topics.  It intentionally reports LiDAR odometry as unavailable rather
than pretending that a raw point cloud is a motion estimate.
"""

from __future__ import annotations

import math

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .enu import gps_to_enu
from .gps_quality import gps_quality_reason
from .localization_filter import GpsVelocityEkf


def _quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _stamp_seconds(stamp: Time):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class GpsVelocityLocalizationNode(Node):
    def __init__(self):
        super().__init__("gps_velocity_localization")
        self._declare_parameters()
        self._filter = GpsVelocityEkf(
            self.get_parameter("initial_position_variance_m2").value,
            self.get_parameter("initial_velocity_variance_m2s2").value,
            self.get_parameter("acceleration_noise_mps2").value,
        )
        self._origin = None
        self._latest_velocity = (0.0, 0.0)
        self._last_time_sec = None
        self._last_yaw = 0.0
        self._last_path_east = None
        self._last_path_north = None
        self._velocity_warning_shown = False

        output_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        input_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self._odom_pub = self.create_publisher(
            Odometry, self.get_parameter("odometry_topic").value, output_qos)
        self._path_pub = self.create_publisher(
            Path, self.get_parameter("path_topic").value, output_qos)
        self._distance_pub = self.create_publisher(
            Float64, self.get_parameter("distance_topic").value, output_qos)
        self._gps_sub = self.create_subscription(
            NavSatFix, self.get_parameter("gps_topic").value,
            self._gps_callback, input_qos)
        self._velocity_sub = self.create_subscription(
            TwistStamped, self.get_parameter("velocity_topic").value,
            self._velocity_callback, input_qos)
        self._path = Path()
        self._path.header.frame_id = self.get_parameter("map_frame").value
        self._tf_broadcaster = TransformBroadcaster(self)
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_identity_map_odom()
        period = 1.0 / max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self._timer = self.create_timer(period, self._timer_callback)
        self.get_logger().warn(
            "GPS+velocity EKF baseline active; raw LiDAR is not fused because "
            "no LiDAR odometry topic is available")
        if self.get_parameter("velocity_frame").value.lower() != "enu":
            self.get_logger().error("Only velocity_frame=enu is supported by this baseline")

    def _declare_parameters(self):
        parameters = {
            "gps_topic": "/sync/fresh_fix",
            "velocity_topic": "/vel",
            "odometry_topic": "/odometry/filtered",
            "path_topic": "/localization/path",
            "distance_topic": "/localization/distance_travelled_m",
            "map_frame": "map",
            "odom_frame": "odom",
            "base_frame": "base_link",
            "velocity_frame": "enu",
            "velocity_scale": 1.0,
            "velocity_variance_m2s2": 0.25,
            "gps_default_position_variance_m2": 9.0,
            "initial_position_variance_m2": 25.0,
            "initial_velocity_variance_m2s2": 4.0,
            "acceleration_noise_mps2": 1.0,
            "minimum_heading_speed_mps": 0.05,
            "max_prediction_dt_sec": 10.0,
            "path_append_distance_m": 0.25,
            "path_max_poses": 5000,
            "publish_rate_hz": 20.0,
            "origin_use_first_fix": True,
            "origin_latitude_deg": 0.0,
            "origin_longitude_deg": 0.0,
            "origin_altitude_m": 0.0,
            "max_position_covariance": 25.0,
        }
        for name, value in parameters.items():
            self.declare_parameter(name, value)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _advance(self, now_sec):
        if self._last_time_sec is None:
            self._last_time_sec = now_sec
            return
        dt = max(0.0, now_sec - self._last_time_sec)
        self._last_time_sec = now_sec
        if self._filter.initialized:
            self._filter.predict(min(
                dt, float(self.get_parameter("max_prediction_dt_sec").value)))

    def _gps_callback(self, message):
        if message.status.status < 0:
            return
        if not all(math.isfinite(value) for value in
                   (message.latitude, message.longitude, message.altitude)):
            return
        covariance_reason = gps_quality_reason(
            message.status.status, message.position_covariance_type,
            message.position_covariance, message.latitude, message.longitude,
            message.altitude, self.get_parameter("max_position_covariance").value,
            True)
        if covariance_reason is not None:
            return
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return
        self._advance(now_sec)
        if self._origin is None:
            if self.get_parameter("origin_use_first_fix").value:
                self._origin = (message.latitude, message.longitude, message.altitude)
            else:
                self._origin = (
                    self.get_parameter("origin_latitude_deg").value,
                    self.get_parameter("origin_longitude_deg").value,
                    self.get_parameter("origin_altitude_m").value,
                )
        east, north, _ = gps_to_enu(
            message.latitude, message.longitude, message.altitude, *self._origin)
        default_variance = float(
            self.get_parameter("gps_default_position_variance_m2").value)
        variance_east = float(message.position_covariance[0])
        variance_north = float(message.position_covariance[4])
        if variance_east <= 0.0 or not math.isfinite(variance_east):
            variance_east = default_variance
        if variance_north <= 0.0 or not math.isfinite(variance_north):
            variance_north = default_variance
        if not self._filter.initialized:
            self._filter.initialize(
                east, north, self._latest_velocity[0], self._latest_velocity[1],
                max(variance_east, variance_north))
        else:
            self._filter.update_position(east, north, variance_east, variance_north)
        self._publish(now_sec)

    def _velocity_callback(self, message):
        if self.get_parameter("velocity_frame").value.lower() != "enu":
            return
        velocity_x = float(message.twist.linear.x) * float(
            self.get_parameter("velocity_scale").value)
        velocity_y = float(message.twist.linear.y) * float(
            self.get_parameter("velocity_scale").value)
        if not all(math.isfinite(value) for value in (velocity_x, velocity_y)):
            return
        self._latest_velocity = (velocity_x, velocity_y)
        if not self._velocity_warning_shown:
            self.get_logger().warn(
                "Using /vel X/Y as ENU metres per second; confirm this driver convention")
            self._velocity_warning_shown = True
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return
        self._advance(now_sec)
        if self._filter.initialized:
            variance = float(self.get_parameter("velocity_variance_m2s2").value)
            self._filter.update_velocity(velocity_x, velocity_y, variance, variance)
            self._publish(now_sec)

    def _timer_callback(self):
        now_sec = self._now_sec()
        if now_sec <= 0.0 or not self._filter.initialized:
            return
        self._advance(now_sec)
        self._publish(now_sec)

    def _publish_identity_map_odom(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.get_parameter("map_frame").value
        transform.child_frame_id = self.get_parameter("odom_frame").value
        transform.transform.rotation.w = 1.0
        self._static_tf_broadcaster.sendTransform(transform)

    def _publish(self, now_sec):
        stamp = self.get_clock().now().to_msg()
        yaw = self._filter.yaw_rad(
            self._last_yaw,
            float(self.get_parameter("minimum_heading_speed_mps").value))
        self._last_yaw = yaw
        qx, qy, qz, qw = _quaternion_from_yaw(yaw)
        map_frame = self.get_parameter("map_frame").value
        odom_frame = self.get_parameter("odom_frame").value
        base_frame = self.get_parameter("base_frame").value

        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = odom_frame
        odometry.child_frame_id = base_frame
        odometry.pose.pose.position.x = self._filter.east_m
        odometry.pose.pose.position.y = self._filter.north_m
        odometry.pose.pose.orientation.x = qx
        odometry.pose.pose.orientation.y = qy
        odometry.pose.pose.orientation.z = qz
        odometry.pose.pose.orientation.w = qw
        odometry.twist.twist.linear.x = self._filter.velocity_x_mps
        odometry.twist.twist.linear.y = self._filter.velocity_y_mps
        odometry.pose.covariance[0] = self._filter.covariance[0][0]
        odometry.pose.covariance[7] = self._filter.covariance[1][1]
        odometry.pose.covariance[35] = 1.0
        odometry.twist.covariance[0] = self._filter.covariance[2][2]
        odometry.twist.covariance[7] = self._filter.covariance[3][3]
        self._odom_pub.publish(odometry)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = odom_frame
        transform.child_frame_id = base_frame
        transform.transform.translation.x = self._filter.east_m
        transform.transform.translation.y = self._filter.north_m
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)

        if (self._last_path_east is None or
                math.hypot(self._filter.east_m - self._last_path_east,
                           self._filter.north_m - self._last_path_north) >=
                float(self.get_parameter("path_append_distance_m").value)):
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = map_frame
            pose.pose = odometry.pose.pose
            self._path.header.stamp = stamp
            self._path.poses.append(pose)
            limit = int(self.get_parameter("path_max_poses").value)
            if len(self._path.poses) > limit:
                self._path.poses = self._path.poses[-limit:]
            self._path_pub.publish(self._path)
            self._last_path_east = self._filter.east_m
            self._last_path_north = self._filter.north_m

        distance = Float64()
        distance.data = float(self._filter.distance_travelled_m)
        self._distance_pub.publish(distance)


def main(args=None):
    rclpy.init(args=args)
    node = GpsVelocityLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
