import copy
import math
import threading

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, PointCloud2

from gps_lidar_sync_msgs.msg import GpsLidarAssociation
from .enu import static_distance
from .gps_quality import gps_quality_reason
from .matcher import GpsSample, LidarFrame, Matcher, MatchStatus
from .queue_manager import BoundedQueue
from .time_utils import offset_stamp_parts


STATUS_TO_MESSAGE = {
    MatchStatus.ACCEPTED: GpsLidarAssociation.MATCH_ACCEPTED,
    MatchStatus.REJECTED_RESIDUAL: GpsLidarAssociation.MATCH_REJECTED_RESIDUAL,
    MatchStatus.REJECTED_AGE: GpsLidarAssociation.MATCH_REJECTED_AGE,
    MatchStatus.NO_GPS: GpsLidarAssociation.MATCH_NO_GPS,
}

def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def seconds_to_stamp(seconds):
    sec, nanosec = offset_stamp_parts(0, 0, seconds)
    return Time(sec=sec, nanosec=nanosec)


class GpsLidarSyncNode(LifecycleNode):
    def __init__(self):
        super().__init__("gps_lidar_sync")
        self._declare_parameters()
        self._lock = threading.RLock()
        self._active = False
        self._configured = False
        self._match_timer = None
        self._managed_publishers = []
        self._managed_subscriptions = []
        self._parameter_handler = self.add_on_set_parameters_callback(
            self._on_parameter_change)

    def _declare_parameters(self):
        parameters = {
            "gps_topic": "/fix",
            "lidar_topic": "/rslidar_points",
            "gps_qos_reliability": "best_effort",
            "lidar_qos_reliability": "best_effort",
            "output_qos_reliability": "reliable",
            "qos_depth": 20,
            "matching_timestamp_source": "receipt",
            "gps_lidar_time_offset_sec": 0.0,
            "max_residual_sec": 3.5,
            "max_gps_age_sec": 3.5,
            "processing_delay_sec": 0.10,
            "gps_queue_max_size": 20,
            "lidar_queue_max_size": 15,
            "queue_max_age_sec": 5.0,
            "max_position_covariance": 25.0,
            "require_known_covariance": True,
            "match_rate_hz": 20.0,
            "max_frames_per_cycle": 20,
            "frame_id": "map",
            "path_max_poses": 5000,
            "static_reference_valid": False,
            "static_reference_latitude_deg": 0.0,
            "static_reference_longitude_deg": 0.0,
            "static_reference_altitude_m": 0.0,
        }
        for name, value in parameters.items():
            self.declare_parameter(name, value)

    def on_configure(self, state: State):
        del state
        try:
            queue_age = self.get_parameter("queue_max_age_sec").value
            self._gps = BoundedQueue(
                self.get_parameter("gps_queue_max_size").value, queue_age)
            self._lidar = BoundedQueue(
                self.get_parameter("lidar_queue_max_size").value, queue_age)
            self._matcher = self._make_matcher()
            self._gps_origin = None
            self._path = Path()
            self._path.header.frame_id = self.get_parameter("frame_id").value
            self._setup_publishers()
            self._setup_subscribers()
            self._configured = True
            self.get_logger().info("configured")
            return TransitionCallbackReturn.SUCCESS
        except Exception as exc:
            self.get_logger().error(f"configure failed: {exc}")
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State):
        result = super().on_activate(state)
        if result != TransitionCallbackReturn.SUCCESS:
            return result
        self._active = True
        self._replace_match_timer()
        self.get_logger().info("active")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State):
        self._active = False
        self._destroy_match_timer()
        with self._lock:
            self._gps.clear()
            self._lidar.clear()
        self.get_logger().info("inactive; buffered messages flushed")
        return super().on_deactivate(state)

    def on_cleanup(self, state: State):
        del state
        self._active = False
        self._destroy_match_timer()
        for subscription in self._managed_subscriptions:
            self.destroy_subscription(subscription)
        for publisher in self._managed_publishers:
            self.destroy_publisher(publisher)
        self._managed_subscriptions.clear()
        self._managed_publishers.clear()
        self._configured = False
        self.get_logger().info("cleaned up")
        return TransitionCallbackReturn.SUCCESS

    def _make_matcher(self):
        return Matcher(
            self.get_parameter("gps_lidar_time_offset_sec").value,
            self.get_parameter("max_residual_sec").value,
            self.get_parameter("max_gps_age_sec").value,
        )

    def _matching_stamp(self, msg, arrival_sec):
        source = self.get_parameter("matching_timestamp_source").value.lower()
        if source == "receipt":
            return arrival_sec
        return stamp_seconds(msg.header.stamp)

    def _qos(self, reliability_parameter):
        name = self.get_parameter(reliability_parameter).value.lower()
        reliability = (ReliabilityPolicy.RELIABLE if name == "reliable"
                       else ReliabilityPolicy.BEST_EFFORT)
        return QoSProfile(
            reliability=reliability,
            history=HistoryPolicy.KEEP_LAST,
            depth=self.get_parameter("qos_depth").value,
            durability=DurabilityPolicy.VOLATILE,
        )

    def _create_output_publisher(self, message_type, topic, qos=None):
        publisher = self.create_lifecycle_publisher(
            message_type, topic, qos or self._qos("output_qos_reliability"))
        self._managed_publishers.append(publisher)
        return publisher

    def _setup_publishers(self):
        self._association_pub = self._create_output_publisher(
            GpsLidarAssociation, "/sync/gps_lidar")
        self._accepted_lidar_pub = self._create_output_publisher(
            PointCloud2, "/sync/accepted_lidar")
        self._fresh_fix_pub = self._create_output_publisher(NavSatFix, "/sync/fresh_fix")
        self._path_pub = self._create_output_publisher(Path, "/sync/rover_path")
    def _setup_subscribers(self):
        self._managed_subscriptions.append(self.create_subscription(
            NavSatFix, self.get_parameter("gps_topic").value,
            self._gps_callback, self._qos("gps_qos_reliability")))
        self._managed_subscriptions.append(self.create_subscription(
            PointCloud2, self.get_parameter("lidar_topic").value,
            self._lidar_callback, self._qos("lidar_qos_reliability")))
    def _gps_callback(self, msg):
        if not self._active:
            return
        arrival = self._now_sec()
        reason = gps_quality_reason(
            msg.status.status, msg.position_covariance_type,
            msg.position_covariance, msg.latitude, msg.longitude, msg.altitude,
            self.get_parameter("max_position_covariance").value,
            self.get_parameter("require_known_covariance").value)
        if reason is not None:
            self.get_logger().warn(
                f"GPS fix rejected: {reason}", throttle_duration_sec=5.0)
            return
        sample = GpsSample(self._matching_stamp(msg, arrival), msg)
        with self._lock:
            if self._gps_origin is None:
                self._gps_origin = (msg.latitude, msg.longitude, msg.altitude)
            self._gps.push(sample, arrival)

    def _lidar_callback(self, msg):
        if not self._active:
            return
        arrival = self._now_sec()
        frame = LidarFrame(self._matching_stamp(msg, arrival), msg)
        with self._lock:
            self._lidar.push(frame, arrival)

    def _match_callback(self):
        if not self._active:
            return
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return
        with self._lock:
            self._gps.evict_stale(now_sec)
            self._lidar.evict_stale(now_sec)

        processed = 0
        while processed < self.get_parameter("max_frames_per_cycle").value:
            with self._lock:
                if self._lidar.empty:
                    break
                ready_time = now_sec - self.get_parameter("processing_delay_sec").value
                if self._lidar.peekleft().stamp_sec > ready_time:
                    break
                frame = self._lidar.popleft()
                association = self._matcher.match(frame, self._gps)
            self._publish_association(association, frame)
            processed += 1

    def _publish_association(self, association, frame):
        message = GpsLidarAssociation()
        message.header.stamp = seconds_to_stamp(frame.stamp_sec)
        message.header.frame_id = self.get_parameter("frame_id").value
        message.lidar_stamp = frame.msg.header.stamp
        message.corrected_lidar_stamp = seconds_to_stamp(frame.stamp_sec)
        message.match_status = STATUS_TO_MESSAGE[association.status]
        message.gps_is_repeated = association.reused
        message.time_offset_applied_sec = association.offset_applied
        message.residual_sec = association.residual
        message.absolute_residual_sec = (
            abs(association.residual) if math.isfinite(association.residual) else math.nan)
        message.gps_age_sec = association.gps_age
        if association.gps is not None:
            message.gps_stamp = association.gps.msg.header.stamp
            message.corrected_gps_stamp = seconds_to_stamp(
                association.gps_stamp_corrected)

        distance = None
        if association.gps is not None:
            gps = association.gps.msg
            if self.get_parameter("static_reference_valid").value:
                reference = (
                    self.get_parameter("static_reference_latitude_deg").value,
                    self.get_parameter("static_reference_longitude_deg").value,
                    self.get_parameter("static_reference_altitude_m").value,
                )
            else:
                reference = self._gps_origin
            if reference is not None:
                distance = static_distance(
                    gps.latitude, gps.longitude, gps.altitude,
                    reference[0], reference[1], reference[2])
                message.enu_valid = True
                message.east_m = distance["east_m"]
                message.north_m = distance["north_m"]
                message.up_m = distance["up_m"]
                message.horizontal_distance_m = distance["horizontal_m"]
                message.distance_3d_m = distance["distance_3d_m"]

        self._association_pub.publish(message)
        if association.status == MatchStatus.ACCEPTED:
            # LiDAR headers use a sensor-relative clock in this bag. Publish a
            # copy with the receipt-domain stamp so RViz and TF share a clock.
            accepted_cloud = copy.copy(frame.msg)
            accepted_cloud.header = copy.copy(frame.msg.header)
            accepted_cloud.header.stamp = seconds_to_stamp(frame.stamp_sec)
            self._accepted_lidar_pub.publish(accepted_cloud)
            if not association.reused:
                self._fresh_fix_pub.publish(association.gps.msg)
                if distance is not None:
                    self._publish_path(distance, message.header.stamp)

    def _publish_path(self, distance, stamp):
        self._path.header.stamp = stamp
        pose = PoseStamped()
        pose.header = self._path.header
        pose.pose.position.x = distance["east_m"]
        pose.pose.position.y = distance["north_m"]
        pose.pose.position.z = distance["up_m"]
        pose.pose.orientation.w = 1.0
        self._path.poses.append(pose)
        limit = self.get_parameter("path_max_poses").value
        if len(self._path.poses) > limit:
            self._path.poses = self._path.poses[-limit:]
        self._path_pub.publish(self._path)

    def _on_parameter_change(self, parameters):
        proposed = {parameter.name: parameter.value for parameter in parameters}
        immutable = {
            "gps_topic", "lidar_topic",
            "gps_qos_reliability", "lidar_qos_reliability",
            "output_qos_reliability", "qos_depth",
            "matching_timestamp_source",
        }
        if self._configured and immutable.intersection(proposed):
            return SetParametersResult(
                successful=False,
                reason="topic and QoS parameters require cleanup/configure")
        positive = {
            "max_residual_sec", "max_gps_age_sec", "processing_delay_sec",
            "queue_max_age_sec", "max_position_covariance", "match_rate_hz",
        }
        sizes = {
            "gps_queue_max_size", "lidar_queue_max_size",
            "qos_depth", "max_frames_per_cycle", "path_max_poses",
        }
        for name in positive.intersection(proposed):
            if proposed[name] < 0.0 or (name == "match_rate_hz" and proposed[name] == 0.0):
                return SetParametersResult(successful=False, reason=f"{name} is invalid")
        for name in sizes.intersection(proposed):
            if proposed[name] < 1:
                return SetParametersResult(successful=False, reason=f"{name} must be >= 1")
        if "static_reference_latitude_deg" in proposed and not -90.0 <= proposed[
                "static_reference_latitude_deg"] <= 90.0:
            return SetParametersResult(successful=False, reason="invalid reference latitude")
        if "static_reference_longitude_deg" in proposed and not -180.0 <= proposed[
                "static_reference_longitude_deg"] <= 180.0:
            return SetParametersResult(successful=False, reason="invalid reference longitude")
        if "matching_timestamp_source" in proposed and proposed[
                "matching_timestamp_source"].lower() not in {"receipt", "header"}:
            return SetParametersResult(
                successful=False,
                reason="matching_timestamp_source must be receipt or header")

        if self._configured:
            def value(name):
                return proposed.get(name, self.get_parameter(name).value)
            with self._lock:
                self._matcher.update(
                    value("gps_lidar_time_offset_sec"), value("max_residual_sec"),
                    value("max_gps_age_sec"))
                now_sec = self._now_sec()
                self._gps.update_limits(value("gps_queue_max_size"),
                                        value("queue_max_age_sec"), now_sec)
                self._lidar.update_limits(value("lidar_queue_max_size"),
                                          value("queue_max_age_sec"), now_sec)
            if "match_rate_hz" in proposed and self._active:
                self._replace_match_timer(proposed["match_rate_hz"])
        return SetParametersResult(successful=True)

    def _replace_match_timer(self, rate_hz=None):
        self._destroy_match_timer()
        rate = rate_hz or self.get_parameter("match_rate_hz").value
        self._match_timer = self.create_timer(1.0 / rate, self._match_callback)

    def _destroy_match_timer(self):
        if self._match_timer is not None:
            self.destroy_timer(self._match_timer)
            self._match_timer = None

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = GpsLidarSyncNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
