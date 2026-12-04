"""Read-only topic and timestamp diagnostics for simulation and hardware."""

from dataclasses import dataclass
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from px4_msgs.msg import BatteryStatus, FailsafeFlags, SensorGps, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from interfaces.srv import StartPreflight


@dataclass
class TopicHealth:
    received_s: float | None = None
    frame_id: str = ""


class DiagnosticsNode(Node):
    def __init__(self) -> None:
        super().__init__("diagnostics")
        self.declare_parameter("diagnostic_timeout_s", 2.0)
        self.declare_parameter("require_lidar", True)
        # The simulator has no RC transmitter, so PX4 always flags the RC link as lost there.
        self.declare_parameter("require_rc", True)
        self.declare_parameter("lidar_topic", "/lidar/points")
        self.vehicle_status: VehicleStatus | None = None
        self.battery_status: BatteryStatus | None = None
        self.failsafe_flags: FailsafeFlags | None = None
        self.gps: SensorGps | None = None
        self.health = {
            "oakd_depth_image": TopicHealth(),
            "oakd_depth_points": TopicHealth(),
            "lidar_points": TopicHealth(),
            "gps": TopicHealth(),
            "px4_position": TopicHealth(),
            "px4_status": TopicHealth(),
            "battery": TopicHealth(),
            "failsafe_flags": TopicHealth(),
        }
        newest_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # Best effort, newest only: this node just checks frames arrive. Reliable with a queue of 10, every 2 MB depth
        # image had to reach it too, a fifth of a Pi core, and a slow moment here held the camera publisher back.
        self.create_subscription(Image, "/oakd/depth/image", self._callback("oakd_depth_image"), newest_qos)
        self.create_subscription(
            PointCloud2, "/oakd/depth/points", self._callback("oakd_depth_points"), newest_qos
        )
        self.create_subscription(
            PointCloud2, str(self.get_parameter("lidar_topic").value), self._callback("lidar_points"), newest_qos
        )
        # PX4 publishes GPS on hardware and in SITL, so no separate /gps driver is needed.
        self.create_subscription(
            SensorGps, "/fmu/out/vehicle_gps_position", self._on_gps, newest_qos
        )
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self._callback("px4_position"),
            newest_qos,
        )
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self._on_status, newest_qos
        )
        self.create_subscription(
            BatteryStatus, "/fmu/out/battery_status", self._on_battery, newest_qos
        )
        self.create_subscription(
            FailsafeFlags, "/fmu/out/failsafe_flags", self._on_failsafe_flags, newest_qos
        )
        self.preflight_result_pub = self.create_publisher(String, "/autonomy/preflight_result", 10)
        self.create_service(Trigger, "/autonomy/preflight_check", self._check)
        self.create_service(StartPreflight, "/autonomy/start_preflight", self._check_start)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _callback(self, name):
        def receive(msg):
            frame_id = getattr(getattr(msg, "header", None), "frame_id", "")
            self.health[name] = TopicHealth(self._now(), frame_id)
        return receive

    def _on_status(self, msg: VehicleStatus) -> None:
        self.vehicle_status = msg
        self.health["px4_status"] = TopicHealth(self._now())

    def _on_battery(self, msg: BatteryStatus) -> None:
        self.battery_status = msg
        self.health["battery"] = TopicHealth(self._now())

    def _on_failsafe_flags(self, msg: FailsafeFlags) -> None:
        self.failsafe_flags = msg
        self.health["failsafe_flags"] = TopicHealth(self._now())

    def _on_gps(self, msg: SensorGps) -> None:
        self.gps = msg
        self.health["gps"] = TopicHealth(self._now())

    def _check(self, _request, response):
        return self._run_preflight(response)

    def _check_start(self, request, response):
        token = request.authorization_token
        if len(token) != 32 or any(c not in '0123456789abcdef' for c in token):
            response.success = False
            response.message = "invalid Start authorization token"
            return response
        return self._run_preflight(response, token)

    def _run_preflight(self, response, authorization_token=None):
        timeout = float(self.get_parameter("diagnostic_timeout_s").value)
        require_lidar = bool(self.get_parameter("require_lidar").value)
        now = self._now()
        stale = [
            name
            for name, health in self.health.items()
            if (name != "lidar_points" or require_lidar)
            and (health.received_s is None or now - health.received_s > timeout)
        ]
        missing_frames = [
            name
            for name in ("oakd_depth_image", "oakd_depth_points", "lidar_points")
            if self.health[name].received_s is not None and not self.health[name].frame_id
        ]
        details = []
        if stale:
            details.append("missing/stale: " + ", ".join(stale))
        if missing_frames:
            details.append("empty frame_id: " + ", ".join(missing_frames))
        # Missing/stale status already fails above; only interpret fresh telemetry.
        if "px4_status" not in stale and self.vehicle_status is not None:
            if not self.vehicle_status.pre_flight_checks_pass:
                details.append("PX4 preflight checks have not passed")
            if self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
                details.append("drone is not disarmed")
        if "battery" not in stale and self.battery_status is not None:
            if not self.battery_status.connected:
                details.append("battery is not connected")
            if self.battery_status.warning != BatteryStatus.BATTERY_WARNING_NONE:
                details.append(f"battery warning active: {self.battery_status.warning}")
        if "failsafe_flags" not in stale and self.failsafe_flags is not None:
            # These flags must be clear before starting an autonomous mission.
            checks = {
                "manual_control_signal_lost": "RC signal lost",
                "battery_low_remaining_time": "battery remaining flight time low",
                "battery_unhealthy": "battery unhealthy",
                "local_position_invalid": "local position invalid",
                "global_position_invalid": "global position invalid",
                "home_position_invalid": "home position invalid",
            }
            if not bool(self.get_parameter("require_rc").value):
                del checks["manual_control_signal_lost"]
            for field, description in checks.items():
                if getattr(self.failsafe_flags, field):
                    details.append("failsafe: " + description)
            if self.failsafe_flags.battery_warning != BatteryStatus.BATTERY_WARNING_NONE:
                details.append(
                    f"failsafe: battery warning active: {self.failsafe_flags.battery_warning}"
                )
        if "gps" not in stale and self.gps is not None:
            if self.gps.fix_type < SensorGps.FIX_TYPE_3D:
                details.append("GPS requires a 3D fix or better")
            if self.gps.satellites_used < 8:
                details.append(f"GPS requires at least 8 satellites: {self.gps.satellites_used}")
            if not math.isfinite(self.gps.eph) or not 0.0 <= self.gps.eph < 2.5:
                details.append(f"GPS eph must be below 2.5 m and nonnegative: {self.gps.eph}")
        response.success = not details
        response.message = "; ".join(details) if details else "all required inputs are healthy"
        result = {
            "success": response.success,
            "checked_at_s": now,
        }
        if details:
            result["failed_checks"] = details
        if authorization_token is not None:
            result["authorization_token"] = authorization_token
        self.preflight_result_pub.publish(String(data=json.dumps(result)))
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DiagnosticsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or docker stop: ROS has already shut down, so exit quietly.
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
