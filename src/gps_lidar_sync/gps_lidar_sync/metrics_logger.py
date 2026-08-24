import csv
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from gps_lidar_sync_msgs.msg import SyncMetrics


FIELDS = [
    "event_time_sec", "gps_time_sec", "lidar_time_sec", "match_status",
    "gps_is_repeated", "gps_age_sec", "timestamp_residual_sec",
    "absolute_residual_sec", "gps_queue_depth", "lidar_queue_depth",
    "velocity_queue_depth", "buffer_memory_mb", "queue_wait_sec",
    "matching_duration_sec", "processing_duration_sec", "output_latency_sec",
    "match_rate", "accepted_count", "rejected_residual_count",
    "rejected_age_count", "no_gps_count", "low_quality_count",
    "stale_eviction_count", "overflow_eviction_count", "duplicate_count",
    "gps_dropout", "gps_dropout_duration_sec", "velocity_available",
    "moving_during_dropout", "enu_valid", "east_m", "north_m", "up_m",
    "horizontal_distance_m", "distance_3d_m",
]


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class MetricsLogger(Node):
    def __init__(self):
        super().__init__("gps_lidar_metrics_logger")
        self.declare_parameter("output_csv", "/tmp/gps_lidar_sync_metrics.csv")
        output = Path(self.get_parameter("output_csv").value).expanduser()
        output.parent.mkdir(parents=True, exist_ok=True)
        self._stream = output.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._stream, fieldnames=FIELDS)
        self._writer.writeheader()
        self._rows = 0
        self.create_subscription(
            SyncMetrics, "/sync/metrics", self._callback,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.get_logger().info(f"writing metrics to {output}")

    def _callback(self, msg):
        row = {name: getattr(msg, name) for name in FIELDS if hasattr(msg, name)}
        row["event_time_sec"] = _seconds(msg.header.stamp)
        row["gps_time_sec"] = _seconds(msg.gps_stamp)
        row["lidar_time_sec"] = _seconds(msg.lidar_stamp)
        self._writer.writerow(row)
        self._rows += 1
        if self._rows % 20 == 0:
            self._stream.flush()

    def destroy_node(self):
        if not self._stream.closed:
            self._stream.flush()
            self._stream.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
