import copy
import math
import threading
import time
from collections import Counter

import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from gps_lidar_sync_msgs.msg import GpsLidarAssociation, StampedMetric, SyncMetrics
from .enu import static_distance
from .gps_quality import gps_quality_reason
from .matcher import GpsSample, LidarFrame, Matcher, MatchStatus, VelocitySample
from .queue_manager import BoundedQueue, EvictReason
from .time_utils import offset_stamp_parts


STATUS_TO_MESSAGE = {
    MatchStatus.ACCEPTED: GpsLidarAssociation.MATCH_ACCEPTED,
    MatchStatus.REJECTED_RESIDUAL: GpsLidarAssociation.MATCH_REJECTED_RESIDUAL,
    MatchStatus.REJECTED_AGE: GpsLidarAssociation.MATCH_REJECTED_AGE,
    MatchStatus.NO_GPS: GpsLidarAssociation.MATCH_NO_GPS,
}

METRIC_TOPICS = {
    "gps_age": ("/sync/metrics/gps_age", "s"),
    "timestamp_residual": ("/sync/metrics/timestamp_residual", "s"),
    "queue_depth_gps": ("/sync/metrics/queue_depth_gps", "count"),
    "queue_depth_lidar": ("/sync/metrics/queue_depth_lidar", "count"),
    "buffer_memory_mb": ("/sync/metrics/buffer_memory_mb", "MiB"),
    "queue_wait": ("/sync/metrics/queue_wait", "s"),
    "matching_duration": ("/sync/metrics/matching_duration", "s"),
    "output_latency": ("/sync/metrics/output_latency", "s"),
    "match_rate": ("/sync/metrics/match_rate", "ratio"),
    "gps_dropout_duration": ("/sync/metrics/gps_dropout_duration", "s"),
    "distance_horizontal": ("/sync/metrics/distance_horizontal", "m"),
    "distance_3d": ("/sync/metrics/distance_3d", "m"),
}


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def offset_stamp(stamp, offset_sec):
    sec, nanosec = offset_stamp_parts(stamp.sec, stamp.nanosec, offset_sec)
    return Time(sec=sec, nanosec=nanosec)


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
            "velocity_topic": "/vel",
            "velocity_enabled": True,
            "gps_qos_reliability": "best_effort",
            "lidar_qos_reliability": "best_effort",
            "velocity_qos_reliability": "best_effort",
            "output_qos_reliability": "reliable",
            "qos_depth": 20,
            "matching_timestamp_source": "receipt",
            "gps_lidar_time_offset_sec": 0.0,
            "max_residual_sec": 3.5,
            "max_gps_age_sec": 3.5,
            "processing_delay_sec": 0.10,
            "gps_queue_max_size": 20,
            "lidar_queue_max_size": 15,
            "velocity_queue_max_size": 20,
            "queue_max_age_sec": 5.0,
            "max_position_covariance": 25.0,
            "require_known_covariance": True,
            "match_rate_hz": 20.0,
            "max_frames_per_cycle": 20,
            "diagnostic_period_sec": 1.0,
            "gps_dropout_warn_sec": 5.0,
            "moving_speed_threshold_mps": 0.05,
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
            self._velocity = BoundedQueue(
                self.get_parameter("velocity_queue_max_size").value, queue_age)
            self._matcher = self._make_matcher()
            self._counts = Counter()
            self._last_valid_gps_arrival = None
            self._gps_origin = None
            self._active_since = None
            self._last_diagnostic_sec = -math.inf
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
        self._active_since = self._now_sec()
        self._replace_match_timer()
        self.get_logger().info("active")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State):
        self._active = False
        self._destroy_match_timer()
        with self._lock:
            for queue in (self._gps, self._lidar, self._velocity):
                queue.clear(EvictReason.UNMATCHED)
            self._collect_evictions_locked()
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
        self._metrics_pub = self._create_output_publisher(SyncMetrics, "/sync/metrics")
        self._metric_pubs = {
            name: self._create_output_publisher(StampedMetric, topic)
            for name, (topic, _) in METRIC_TOPICS.items()
        }
        self._accepted_lidar_pub = self._create_output_publisher(
            PointCloud2, "/sync/accepted_lidar")
        self._fresh_fix_pub = self._create_output_publisher(NavSatFix, "/sync/fresh_fix")
        self._path_pub = self._create_output_publisher(Path, "/sync/rover_path")
        self._reference_pub = self._create_output_publisher(
            Marker, "/sync/static_reference")
        self._markers_pub = self._create_output_publisher(
            MarkerArray, "/sync/diagnostic_markers")
        self._diagnostics_pub = self._create_output_publisher(
            DiagnosticArray, "/diagnostics")

    def _setup_subscribers(self):
        self._managed_subscriptions.append(self.create_subscription(
            NavSatFix, self.get_parameter("gps_topic").value,
            self._gps_callback, self._qos("gps_qos_reliability")))
        self._managed_subscriptions.append(self.create_subscription(
            PointCloud2, self.get_parameter("lidar_topic").value,
            self._lidar_callback, self._qos("lidar_qos_reliability")))
        if self.get_parameter("velocity_enabled").value:
            from geometry_msgs.msg import TwistStamped
            self._managed_subscriptions.append(self.create_subscription(
                TwistStamped, self.get_parameter("velocity_topic").value,
                self._velocity_callback, self._qos("velocity_qos_reliability")))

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
            with self._lock:
                self._counts["low_quality"] += 1
                self._counts[f"gps_rejected_{reason}"] += 1
            return
        sample = GpsSample(self._matching_stamp(msg, arrival), msg, arrival_sec=arrival,
                           size_bytes=200)
        with self._lock:
            if self._gps_origin is None:
                self._gps_origin = (msg.latitude, msg.longitude, msg.altitude)
            if self._gps.push(sample, arrival):
                self._last_valid_gps_arrival = arrival
            self._collect_evictions_locked()

    def _lidar_callback(self, msg):
        if not self._active:
            return
        arrival = self._now_sec()
        frame = LidarFrame(self._matching_stamp(msg, arrival), msg, arrival_sec=arrival,
                           size_bytes=len(msg.data))
        with self._lock:
            self._lidar.push(frame, arrival)
            self._collect_evictions_locked()

    def _velocity_callback(self, msg):
        if not self._active:
            return
        arrival = self._now_sec()
        sample = VelocitySample(self._matching_stamp(msg, arrival), msg,
                                arrival_sec=arrival, size_bytes=128)
        with self._lock:
            self._velocity.push(sample, arrival)
            self._collect_evictions_locked()

    def _match_callback(self):
        if not self._active:
            return
        cycle_started = time.perf_counter()
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return
        with self._lock:
            for queue in (self._gps, self._lidar, self._velocity):
                queue.evict_stale(now_sec)
            self._collect_evictions_locked()

        processed = 0
        while processed < self.get_parameter("max_frames_per_cycle").value:
            with self._lock:
                if self._lidar.empty:
                    break
                ready_time = now_sec - self.get_parameter("processing_delay_sec").value
                if self._lidar.peekleft().stamp_sec > ready_time:
                    break
                frame = self._lidar.popleft()
                match_started = time.perf_counter()
                association = self._matcher.match(frame, self._gps)
                matching_duration = time.perf_counter() - match_started
                self._counts[association.status.value] += 1
                snapshot = self._snapshot_locked(now_sec)
            self._publish_association(
                association, frame, now_sec, matching_duration,
                time.perf_counter() - cycle_started, snapshot)
            processed += 1

        if now_sec - self._last_diagnostic_sec >= self.get_parameter(
                "diagnostic_period_sec").value:
            with self._lock:
                snapshot = self._snapshot_locked(now_sec)
            self._publish_diagnostics(now_sec, snapshot)
            self._last_diagnostic_sec = now_sec

    def _publish_association(self, association, frame, now_sec,
                             matching_duration, processing_duration, snapshot):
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
        self._publish_markers(message, distance)
        self._publish_metrics(
            message, frame, now_sec, matching_duration, processing_duration,
            snapshot, distance)

    def _publish_metrics(self, association_message, frame, now_sec,
                         matching_duration, processing_duration, snapshot, distance):
        output_latency = now_sec - frame.stamp_sec
        queue_wait = max(0.0, now_sec - frame.arrival_sec)
        metrics = SyncMetrics()
        metrics.header = association_message.header
        metrics.gps_stamp = association_message.gps_stamp
        metrics.lidar_stamp = association_message.lidar_stamp
        metrics.match_status = association_message.match_status
        metrics.gps_is_repeated = association_message.gps_is_repeated
        metrics.gps_age_sec = association_message.gps_age_sec
        metrics.timestamp_residual_sec = association_message.residual_sec
        metrics.absolute_residual_sec = association_message.absolute_residual_sec
        metrics.gps_queue_depth = snapshot["gps_depth"]
        metrics.lidar_queue_depth = snapshot["lidar_depth"]
        metrics.velocity_queue_depth = snapshot["velocity_depth"]
        metrics.buffer_memory_mb = snapshot["memory_mb"]
        metrics.queue_wait_sec = queue_wait
        metrics.matching_duration_sec = matching_duration
        metrics.processing_duration_sec = processing_duration
        metrics.output_latency_sec = output_latency
        metrics.match_rate = snapshot["match_rate"]
        metrics.accepted_count = snapshot["accepted"]
        metrics.rejected_residual_count = snapshot["rejected_residual"]
        metrics.rejected_age_count = snapshot["rejected_age"]
        metrics.no_gps_count = snapshot["no_gps"]
        metrics.low_quality_count = snapshot["low_quality"]
        metrics.stale_eviction_count = snapshot["stale_eviction"]
        metrics.overflow_eviction_count = snapshot["overflow_eviction"]
        metrics.duplicate_count = snapshot["duplicate"]
        metrics.gps_dropout = snapshot["gps_dropout"]
        metrics.gps_dropout_duration_sec = snapshot["gps_dropout_duration"]
        metrics.velocity_available = snapshot["velocity_available"]
        metrics.moving_during_dropout = snapshot["moving_during_dropout"]
        if distance is not None:
            metrics.enu_valid = True
            metrics.east_m = distance["east_m"]
            metrics.north_m = distance["north_m"]
            metrics.up_m = distance["up_m"]
            metrics.horizontal_distance_m = distance["horizontal_m"]
            metrics.distance_3d_m = distance["distance_3d_m"]
        self._metrics_pub.publish(metrics)

        values = {
            "gps_age": association_message.gps_age_sec,
            "timestamp_residual": association_message.residual_sec,
            "queue_depth_gps": snapshot["gps_depth"],
            "queue_depth_lidar": snapshot["lidar_depth"],
            "buffer_memory_mb": snapshot["memory_mb"],
            "queue_wait": queue_wait,
            "matching_duration": matching_duration,
            "output_latency": output_latency,
            "match_rate": snapshot["match_rate"],
            "gps_dropout_duration": snapshot["gps_dropout_duration"],
            "distance_horizontal": (distance["horizontal_m"] if distance else math.nan),
            "distance_3d": (distance["distance_3d_m"] if distance else math.nan),
        }
        for name, value in values.items():
            metric = StampedMetric()
            metric.header = association_message.header
            metric.name = name
            metric.value = float(value)
            metric.unit = METRIC_TOPICS[name][1]
            self._metric_pubs[name].publish(metric)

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

    def _publish_markers(self, association, distance):
        reference = Marker()
        reference.header = association.header
        reference.ns = "gps_lidar_sync_reference"
        reference.id = 0
        reference.type = Marker.SPHERE
        reference.action = Marker.ADD
        reference.pose.orientation.w = 1.0
        reference.scale.x = reference.scale.y = reference.scale.z = 0.5
        reference.color.r, reference.color.g, reference.color.b = 1.0, 0.2, 0.1
        reference.color.a = 1.0
        self._reference_pub.publish(reference)

        marker = Marker()
        marker.header = association.header
        marker.ns = "gps_lidar_sync_status"
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.35
        if distance is not None:
            marker.pose.position.x = distance["east_m"]
            marker.pose.position.y = distance["north_m"]
            marker.pose.position.z = distance["up_m"]
        if association.match_status == GpsLidarAssociation.MATCH_ACCEPTED:
            marker.color.r, marker.color.g, marker.color.b = 0.1, 0.9, 0.2
        elif association.match_status == GpsLidarAssociation.MATCH_REJECTED_AGE:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.6, 0.0
        else:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.1, 0.1
        marker.color.a = 1.0
        marker_array = MarkerArray()
        marker_array.markers = [marker]
        self._markers_pub.publish(marker_array)

    def _snapshot_locked(self, now_sec):
        accepted = self._counts[MatchStatus.ACCEPTED.value]
        processed = sum(self._counts[status.value] for status in MatchStatus)
        dropout_duration = (now_sec - self._last_valid_gps_arrival
                            if self._last_valid_gps_arrival is not None
                            else max(0.0, now_sec - (self._active_since or now_sec)))
        dropout = dropout_duration > self.get_parameter("gps_dropout_warn_sec").value
        velocity_available, moving = self._motion_state(now_sec)
        return {
            "gps_depth": len(self._gps),
            "lidar_depth": len(self._lidar),
            "velocity_depth": len(self._velocity),
            "memory_mb": (self._gps.size_bytes + self._lidar.size_bytes
                          + self._velocity.size_bytes) / (1024.0 * 1024.0),
            "match_rate": accepted / processed if processed else 0.0,
            "accepted": accepted,
            "rejected_residual": self._counts[MatchStatus.REJECTED_RESIDUAL.value],
            "rejected_age": self._counts[MatchStatus.REJECTED_AGE.value],
            "no_gps": self._counts[MatchStatus.NO_GPS.value],
            "low_quality": self._counts["low_quality"],
            "stale_eviction": self._counts["stale_eviction"],
            "overflow_eviction": self._counts["overflow_eviction"],
            "duplicate": self._counts["duplicate"],
            "gps_dropout": dropout,
            "gps_dropout_duration": dropout_duration,
            "velocity_available": velocity_available,
            "moving_during_dropout": dropout and moving,
        }

    def _motion_state(self, now_sec):
        samples = list(self._velocity)
        if not samples:
            return False, False
        sample = samples[-1]
        if now_sec - sample.arrival_sec > self.get_parameter("queue_max_age_sec").value:
            return False, False
        linear = sample.msg.twist.linear
        speed = math.sqrt(linear.x * linear.x + linear.y * linear.y + linear.z * linear.z)
        return True, speed > self.get_parameter("moving_speed_threshold_mps").value

    def _collect_evictions_locked(self):
        for prefix, queue in (("gps", self._gps), ("lidar", self._lidar),
                              ("velocity", self._velocity)):
            for eviction in queue.drain_evictions():
                self._counts[f"{prefix}_{eviction.reason.value}"] += 1
                if eviction.reason == EvictReason.STALE:
                    self._counts["stale_eviction"] += 1
                elif eviction.reason == EvictReason.OVERFLOW:
                    self._counts["overflow_eviction"] += 1
                elif eviction.reason == EvictReason.DUPLICATE:
                    self._counts["duplicate"] += 1

    def _publish_diagnostics(self, now_sec, snapshot):
        status = DiagnosticStatus()
        status.name = "GPS-LiDAR Sync"
        status.hardware_id = "gps_lidar_sync"
        if snapshot["gps_dropout"]:
            status.level = DiagnosticStatus.WARN
            status.message = "GPS dropout while moving" if snapshot[
                "moving_during_dropout"] else "GPS dropout"
        elif snapshot["overflow_eviction"]:
            status.level = DiagnosticStatus.WARN
            status.message = "running with queue overflows"
        else:
            status.level = DiagnosticStatus.OK
            status.message = "running"
        values = dict(snapshot)
        values.update(self._counts)
        status.values = [
            KeyValue(key=str(key), value=str(value))
            for key, value in sorted(values.items())
        ]
        array = DiagnosticArray()
        sec, nanosec = offset_stamp_parts(0, 0, now_sec)
        array.header.stamp = Time(sec=sec, nanosec=nanosec)
        array.status = [status]
        self._diagnostics_pub.publish(array)

    def _on_parameter_change(self, parameters):
        proposed = {parameter.name: parameter.value for parameter in parameters}
        immutable = {
            "gps_topic", "lidar_topic", "velocity_topic", "velocity_enabled",
            "gps_qos_reliability", "lidar_qos_reliability",
            "velocity_qos_reliability", "output_qos_reliability", "qos_depth",
            "matching_timestamp_source",
        }
        if self._configured and immutable.intersection(proposed):
            return SetParametersResult(
                successful=False,
                reason="topic and QoS parameters require cleanup/configure")
        positive = {
            "max_residual_sec", "max_gps_age_sec", "processing_delay_sec",
            "queue_max_age_sec", "max_position_covariance", "match_rate_hz",
            "diagnostic_period_sec", "gps_dropout_warn_sec",
            "moving_speed_threshold_mps",
        }
        sizes = {
            "gps_queue_max_size", "lidar_queue_max_size",
            "velocity_queue_max_size", "qos_depth", "max_frames_per_cycle",
            "path_max_poses",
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
                self._velocity.update_limits(value("velocity_queue_max_size"),
                                             value("queue_max_age_sec"), now_sec)
                self._collect_evictions_locked()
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
