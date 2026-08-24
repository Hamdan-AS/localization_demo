"""Live terminal distance dashboard for the recorded rover GPS stream."""

import math

try:  # Keep the tracker unit-testable without a sourced ROS environment.
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import Float64
except ImportError:  # pragma: no cover - only used by pure-Python tests
    Node = object

from .enu import gps_to_enu
from .gps_quality import gps_quality_reason


class DistanceTracker:
    """Pure-Python state for testing and live distance reporting."""

    def __init__(self, max_covariance=25.0, static_reference=None):
        self.max_covariance = max_covariance
        self.origin = None
        self.static_reference = static_reference
        self.previous_enu = None
        self.previous_fix = None
        self.cumulative_distance_m = 0.0
        self.fix_count = 0

    def update(self, latitude, longitude, altitude, status=0,
               covariance_type=2, covariance=None):
        if covariance is None:
            covariance = [0.0] * 9
        reason = gps_quality_reason(
            status, covariance_type, covariance, latitude, longitude, altitude,
            self.max_covariance, require_known_covariance=False)
        if reason is not None:
            return None, reason
        if self.origin is None:
            self.origin = (latitude, longitude, altitude)
        east, north, up = gps_to_enu(
            latitude, longitude, altitude, *self.origin)
        supplied_static_distance_m = None
        if self.static_reference is not None:
            static_east, static_north, static_up = gps_to_enu(
                latitude, longitude, altitude, *self.static_reference)
            # Report horizontal rover-to-static distance, matching the GPS
            # path metric used elsewhere in this project.
            supplied_static_distance_m = math.hypot(static_east, static_north)
        step_distance_m = 0.0
        if self.previous_enu is not None:
            step_distance_m = math.hypot(
                east - self.previous_enu[0], north - self.previous_enu[1])
            self.cumulative_distance_m += step_distance_m
        self.previous_fix = (latitude, longitude, altitude)
        self.previous_enu = (east, north, up)
        self.fix_count += 1
        return {
            "fix_count": self.fix_count,
            "east_m": east,
            "north_m": north,
            "up_m": up,
            "displacement_m": math.hypot(east, north),
            "cumulative_distance_m": self.cumulative_distance_m,
            "step_distance_m": step_distance_m,
            "supplied_static_distance_m": supplied_static_distance_m,
        }, None


class GpsDistanceDashboard(Node):
    def __init__(self):
        super().__init__("gps_distance_dashboard")
        self.declare_parameter("gps_topic", "/fix")
        self.declare_parameter("displacement_topic", "/demo/rover_static_displacement_m")
        self.declare_parameter("cumulative_topic", "/demo/rover_cumulative_distance_m")
        self.declare_parameter(
            "supplied_static_distance_topic",
            "/demo/rover_supplied_static_distance_m")
        self.declare_parameter("static_reference_enabled", False)
        self.declare_parameter("static_reference_latitude_deg", 0.0)
        self.declare_parameter("static_reference_longitude_deg", 0.0)
        self.declare_parameter("static_reference_altitude_m", 0.0)
        self.declare_parameter("max_position_covariance", 25.0)
        self._static_reference = None
        if self.get_parameter("static_reference_enabled").value:
            self._static_reference = (
                self.get_parameter("static_reference_latitude_deg").value,
                self.get_parameter("static_reference_longitude_deg").value,
                self.get_parameter("static_reference_altitude_m").value,
            )
        self._tracker = DistanceTracker(
            self.get_parameter("max_position_covariance").value,
            static_reference=self._static_reference)
        qos = QoSProfile(depth=20)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE
        self._displacement_pub = self.create_publisher(
            Float64, self.get_parameter("displacement_topic").value, 10)
        self._cumulative_pub = self.create_publisher(
            Float64, self.get_parameter("cumulative_topic").value, 10)
        self._supplied_static_pub = self.create_publisher(
            Float64, self.get_parameter("supplied_static_distance_topic").value, 10)
        self._subscription = self.create_subscription(
            NavSatFix, self.get_parameter("gps_topic").value,
            self._gps_callback, qos)
        reference_status = "disabled"
        if self._static_reference is not None:
            reference_status = "enabled from ROS parameters"
        self.get_logger().info(
            "Distance dashboard active: first valid /fix is the temporary "
            f"origin; supplied static reference is {reference_status}")

    def _gps_callback(self, message):
        result, reason = self._tracker.update(
            message.latitude, message.longitude, message.altitude,
            message.status.status, message.position_covariance_type,
            message.position_covariance)
        if result is None:
            self.get_logger().warn(f"Ignoring GPS fix: {reason}")
            return
        if self._tracker.fix_count == 1:
            self.get_logger().info(
                f"Initial rover/static origin set from first /fix: "
                f"lat={message.latitude:.10f}, "
                f"lon={message.longitude:.10f}, alt={message.altitude:.3f}")
        stamp = message.header.stamp
        elapsed = stamp.sec + stamp.nanosec * 1e-9
        static_text = "disabled"
        if result["supplied_static_distance_m"] is not None:
            static_text = f"{result['supplied_static_distance_m']:.3f} m"
        self.get_logger().info(
            f"FIX {result['fix_count']:03d} | stamp={elapsed:.3f} s | "
            f"initial-origin displacement="
            f"{result['displacement_m']:.3f} m | "
            f"step from previous fix="
            f"{result['step_distance_m']:.3f} m | "
            f"supplied-static distance={static_text} | "
            f"cumulative travelled path={result['cumulative_distance_m']:.3f} m")
        displacement = Float64()
        displacement.data = result["displacement_m"]
        cumulative = Float64()
        cumulative.data = result["cumulative_distance_m"]
        self._displacement_pub.publish(displacement)
        self._cumulative_pub.publish(cumulative)
        if result["supplied_static_distance_m"] is not None:
            supplied_static = Float64()
            supplied_static.data = result["supplied_static_distance_m"]
            self._supplied_static_pub.publish(supplied_static)


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = GpsDistanceDashboard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
