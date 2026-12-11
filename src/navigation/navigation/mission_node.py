"""Unified PX4 mission controller for routing, avoidance, and landing."""

import json
import math
import time
import uuid
from itertools import chain

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from interfaces.srv import SetGpsDestination, SetLocalDestination, StartMission

from .geo import gps_to_ned
from .grid import RollingGrid
from .mapping import depth_points_to_world
from .planner import (
    astar, escape_leg_clear, find_escape_target, landing_search_offset, leg_clear, simplify,
)
from .state import MissionState, can_transition, data_is_fresh

MAX_CLOUD_POINTS = 5000

ACTIVE_STATES = {
    MissionState.PREFLIGHT,
    MissionState.TAKEOFF,
    MissionState.PLANNING,
    MissionState.NAVIGATING,
    MissionState.REPLANNING,
    MissionState.APPROACH,
    MissionState.LANDING_CHECK,
    MissionState.HOLD,
}

RETURNABLE_STATES = {
    MissionState.PLANNING,
    MissionState.NAVIGATING,
    MissionState.REPLANNING,
    MissionState.APPROACH,
}

class MissionNode(Node):
    """Own the single PX4 offboard-control stream for an autonomous mission."""

    def __init__(self) -> None:
        super().__init__("mission")
        self._declare_parameters()
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos
        )
        self.state_pub = self.create_publisher(String, "/autonomy/state", 10)
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.status_pub = self.create_publisher(
            String, "/autonomy/status", status_qos
        )
        self.path_pub = self.create_publisher(Path, "/autonomy/path", 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/autonomy/occupancy_grid", 10)
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._on_position, px4_qos
        )
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self._on_status, px4_qos
        )
        self.create_subscription(
            VehicleAttitude, "/fmu/out/vehicle_attitude", self._on_attitude, px4_qos
        )
        self.create_subscription(
            VehicleCommandAck, "/fmu/out/vehicle_command_ack", self._on_command_ack, px4_qos
        )
        # Queue of 1: after a slow tick the map takes the newest frame, not ten old ones.
        self.create_subscription(
            PointCloud2, "/oakd/depth/points", self._on_depth_points, 1
        )
        self.create_subscription(
            Bool, "/perception/obstacle_detected", self._on_obstacle, 10
        )
        self.create_subscription(
            String, "/landing/assessment", self._on_landing_assessment, 10
        )
        self.create_subscription(
            String, "/autonomy/preflight_result", self._on_preflight_result, 10
        )
        self.create_service(
            SetLocalDestination, "/autonomy/set_local_destination", self._set_local
        )
        self.create_service(
            SetGpsDestination, "/autonomy/set_gps_destination", self._set_gps
        )
        self.create_service(SetBool, "/autonomy/enable", self._enable)
        self.create_service(Trigger, "/autonomy/resume", self._resume)
        self.create_service(Trigger, "/autonomy/prepare_start", self._prepare_start)
        self.create_service(StartMission, "/autonomy/start", self._authorized_start)
        self.create_service(Trigger, "/autonomy/abort", self._abort)

        self.state = MissionState.IDLE
        self.position: tuple[float, float, float] | None = None
        self.reference: tuple[float, float, float] | None = None
        self.destination: tuple[float, float, float] | None = None
        self.original_destination: tuple[float, float, float] | None = None
        self.yaw = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.vehicle_status: VehicleStatus | None = None
        self.preflight_passed_at: float | None = None
        self.start_preflight_passed_at: float | None = None

        self.start_authorization_token: str | None = None
        self.start_authorization_issued_at: float | None = None
        self.start_authorization_deadline: float | None = None

        self.offboard_seen = False
        self.use_cruise_altitude = False
        self.cruise_override: float | None = None

        self.stamps: dict[str, float | None] = {
            "position": None,
            "depth": None,
            "lidar": None,
            "status": None,
            # #96: a dead perception node left the last obstacle flag in place; now its silence means HOLD.
            "obstacle": None,
        }
        self.obstacle_detected = False
        self.align_detour = False
        self.detour_aligned_since: float | None = None
        self.escape_observations: tuple[tuple[float, float], ...] = ()
        self.escaping_buffer = False
        self.landing_suitable = False
        self.landing_confirmations = 0
        self.grid = RollingGrid(
            resolution=float(self.get_parameter("map.resolution").value),
            size_m=float(self.get_parameter("map.size_m").value),
            inflation_m=float(self.get_parameter("map.inflation_m").value),
            expiry_s=float(self.get_parameter("map.expiry_s").value),
            min_points=int(self.get_parameter("map.min_points").value),
        )
        self.grid_origin = (0.0, 0.0)
        self.path: list[tuple[float, float]] = []
        self.path_index = 0
        self.hold_point: tuple[float, float, float] | None = None
        self.takeoff_point: tuple[float, float, float] | None = None
        self.landing_check_point: tuple[float, float, float] | None = None
        self.operator_hold = False
        self.progress: tuple[tuple[float, float, float], float, float] | None = None  # (goal, best distance, when)
        self.state_started = self._now()
        self.mission_started: float | None = None
        self.flight_history: list[tuple[float, float]] = []
        self.return_waypoints: list[tuple[float, float]] = []
        self.return_waypoint_index = 0
        self.returning_home = False
        self.return_started: float | None = None
        self.landing_search_origin: tuple[float, float, float] | None = None
        self.offboard_warmup = 0
        self.last_command_ack: tuple[int, int] | None = None
        self.pending_commands: set[int] = set()
        self.search_index = 0
        self.timer = self.create_timer(0.1, self._tick)
        auto_start = bool(self.get_parameter("auto_start").value)
        hardware_mode = bool(self.get_parameter("hardware_mode").value)
        if auto_start and hardware_mode:
            self.get_logger().error("auto_start is disabled in hardware mode")
        elif auto_start:
            self.destination = (
                float(self.get_parameter("destination.north").value),
                float(self.get_parameter("destination.east").value),
                float(self.get_parameter("destination.down").value),
            )
            self.original_destination = self.destination
            self.landing_search_origin = self.destination
            self.mission_started = self._now()
            self._transition(MissionState.PREFLIGHT)

    def _declare_parameters(self) -> None:
        values = {
            "auto_start": False,
            "hardware_mode": False,
            "require_lidar": True,
            "cruise_altitude_m": 5.0,
            "arrival_tolerance_m": 0.75,
            "sensor_timeout_s": 1.0,
            "hold_timeout_s": 8.0,
            "mission_timeout_s": 300.0,
            "stuck_timeout_s": 45.0,
            "return_path_spacing_m": 3.0,
            "landing_confirmations": 8,
            "landing_check_timeout_s": 5.0,
            "landing_search_step_m": 1.5,
            "landing_search_limit": 8,
            "map.resolution": 0.5,
            "map.size_m": 30.0,
            "map.inflation_m": 1.0,
            "map.expiry_s": 2.0,
            "map.min_points": 1,
            "map.sensor_translation_flu_m": [0.0, 0.0, 0.0],
            "map.sensor_pitch_down_deg": 0.0,
            "map.min_range_m": 0.2,
            "map.min_height_m": -1.5,
            "map.max_height_m": 1.5,
            "destination.north": 8.0,
            "destination.east": 0.0,
            "destination.down": -5.0,
        }
        for name, value in values.items():
            self.declare_parameter(name, value)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _publish_status(self, reason: str = "", warning: bool = False) -> None:
        payload = {
            "state": self.state.value,
            "reason": reason,
            "severity": "WARNING" if warning else "INFO",
        }
        if payload == getattr(self, "_last_status", None):
            return

        self.status_pub.publish(String(data=json.dumps(payload)))
        self._last_status = payload

    def _transition(
        self, state: MissionState, reason: str = "", warning: bool = False
    ) -> None:
        if state == self.state:
            if reason:
                self._publish_status(
                    reason,
                    warning or state in {
                        MissionState.HOLD,
                        MissionState.ABORT,
                    },
                )
            return
        if not can_transition(self.state, state):
            raise RuntimeError(f"invalid mission transition: {self.state.value} -> {state.value}")
        self.get_logger().info(f"Mission {self.state.value} -> {state.value}" + (f": {reason}" if reason else ""))
        self._invalidate_start_authorization()
        self.state = state
        self.state_started = self._now()
        if state == MissionState.PREFLIGHT:
            self.takeoff_point = None
            self.landing_check_point = None
        if state == MissionState.LANDING_CHECK:
            self.landing_confirmations = 0
            self.landing_check_point = self.position
        if state == MissionState.HOLD and self.position:
            self.hold_point = self.position

        self._publish_status(
            reason,
            warning or state in {MissionState.HOLD, MissionState.ABORT},
        )

    def _on_position(self, msg: VehicleLocalPosition) -> None:
        if not (getattr(msg, "xy_valid", True) and getattr(msg, "z_valid", True)):
            return
        self.position = float(msg.x), float(msg.y), float(msg.z)
        if getattr(msg, "xy_global", False) and getattr(msg, "z_global", False):
            self.reference = float(msg.ref_lat), float(msg.ref_lon), float(msg.ref_alt)
        self.stamps["position"] = self._now()
        self._record_flight_history()

    def _record_flight_history(self) -> None:
        """Record spaced horizontal positions during the outbound flight."""
        if (
            self.position is None
            or self.returning_home
            or self.state not in RETURNABLE_STATES
        ):
            return

        point = self.position[:2]
        spacing = float(self.get_parameter("return_path_spacing_m").value)
        if (
            not self.flight_history
            or math.dist(self.flight_history[-1], point) >= spacing
        ):
            self.flight_history.append(point)

    def _on_status(self, msg: VehicleStatus) -> None:
        self.vehicle_status = msg
        self.stamps["status"] = self._now()
        if self.state not in ACTIVE_STATES and self.state != MissionState.LANDING:
            return
        if msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.offboard_seen = True
        elif (
            self.offboard_seen
            and msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
            and not (
                self.state == MissionState.LANDING
                and msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            )
        ):
            # Any other mode while armed: the pilot, QGroundControl (Land, RTL, Hold) or a
            # PX4 failsafe took over. Stop commanding, or a later abort would override them.
            self._pilot_takeover(int(msg.nav_state))

    def _pilot_takeover(self, nav_state: int) -> None:
        """Relinquish autonomy without asking PX4 to land or change modes."""
        self._transition(MissionState.PILOT_OVERRIDE, "pilot took control", warning=True)
        self.mission_started = None
        self.offboard_warmup = 0
        self.path.clear()
        self.path_index = 0
        self.hold_point = None
        self.get_logger().warning(
            f"PX4 left Offboard (nav_state {nav_state}): pilot or failsafe has control; autonomy stopped"
        )

    def _on_attitude(self, msg: VehicleAttitude) -> None:
        w, x, y, z = (float(value) for value in msg.q)
        self.yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        self.roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        self.pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))

    def _on_command_ack(self, msg: VehicleCommandAck) -> None:
        command = int(msg.command)
        result = int(msg.result)

        if bool(msg.from_external):
            self.get_logger().debug(
                f"Ignored external acknowledgement for command {command}: "
                f"result {result}"
            )
            return

        # PX4 addresses each ack to the command's sender; _command sends as 1/1.
        if (int(msg.target_system), int(msg.target_component)) != (1, 1):
            self.get_logger().debug(
                f"Ignored acknowledgement for another sender's command {command}: "
                f"result {result}"
            )
            return

        if command not in self.pending_commands:
            self.get_logger().debug(
                f"Ignored acknowledgement for untracked command {command}: "
                f"result {result}"
            )
            return
        self.last_command_ack = command, result

        if result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            return

        self.pending_commands.discard(command)

        if (
            result != VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
            and self.state in ACTIVE_STATES
        ):
            self._safe_abort(
                f"PX4 rejected Autonomous command {command}: result {result}"
            )

    def _on_obstacle(self, msg: Bool) -> None:
        self.obstacle_detected = bool(msg.data)
        self.stamps["obstacle"] = self._now()

    def _on_landing_assessment(self, msg: String) -> None:
        try:
            assessment = json.loads(msg.data)
        except (TypeError, json.JSONDecodeError):
            self.get_logger().warning("Ignored malformed landing assessment")
            return
        self.landing_suitable = bool(assessment.get("suitable", False))
        self.stamps["lidar"] = self._now()
        if self.state == MissionState.LANDING_CHECK:
            self.landing_confirmations = (
                self.landing_confirmations + 1 if self.landing_suitable else 0
            )

    def _on_depth_points(self, msg: PointCloud2) -> None:
        if self.position is None:
            return
        raw = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        # shortcut: keeps every n-th point so a full-resolution cloud (Gazebo sends 300 000) cannot
        # stall the 10 Hz offboard stream. The drone's camera node already sends about 4 000.
        raw = raw[::max(1, len(raw) // MAX_CLOUD_POINTS)]
        translation = self.get_parameter("map.sensor_translation_flu_m").value
        # Anything lower than the drone's own centre stood on the pad is ground or grass (#102).
        pad_z = self.takeoff_point[2] if self.takeoff_point else self.position[2]
        above_pad = pad_z - self.position[2]
        max_height = float(self.get_parameter("map.max_height_m").value)
        # Clamped: landed below the pad's height, the cutoff would pass the top of the band and raise.
        # 0.5 m over the pad: stereo noise put half the launch field on the map while climbing, still there 8 s later
        # when the first plan ran, so it began as an escape (2026-12-04, 2026-12-08). Exact sim depth never showed it.
        min_height = min(max(float(self.get_parameter("map.min_height_m").value), -(above_pad + translation[2]) + 0.5),
                         max_height)
        world, valid_count = depth_points_to_world(
            raw, self.position, self.yaw, min_height, max_height,
            translation,
            math.radians(float(self.get_parameter("map.sensor_pitch_down_deg").value)),
            float(self.get_parameter("map.min_range_m").value),
            self.roll, self.pitch,
        )
        now = self._now()
        self.grid_origin = self.grid.origin_around(self.position[:2])
        self.grid.observe(world, self.grid_origin, now)
        self.stamps["depth"] = now
        self.get_logger().debug(
            f"OAK-D mapping: valid={valid_count}, retained={len(world)}, "
            f"occupied_cells={len(self.grid.occupied)}",
            throttle_duration_sec=2.0,
        )

    def _refresh_grid(self) -> None:
        if self.position is None:
            return
        self.grid_origin = self.grid.origin_around(self.position[:2])
        self.grid.observe([], self.grid_origin, self._now())
        self._publish_grid()

    def _set_local(self, request, response):
        if self.state not in {
            MissionState.IDLE, MissionState.COMPLETE, MissionState.ABORT,
            MissionState.PILOT_OVERRIDE,
        }:
            response.accepted = False
            response.message = "mission is active"
            return response
        self._invalidate_start_authorization()
        self.use_cruise_altitude = False
        self.cruise_override = None
        self.destination = request.north, request.east, request.down
        self.original_destination = self.destination
        response.accepted = True
        response.message = "local NED destination stored"
        return response

    def _set_gps(self, request, response):
        if self.reference is None:
            response.accepted = False
            response.message = "PX4 global home reference is unavailable"
            return response
        height = request.cruise_altitude_m
        # Above the 1.5 m map band and prop wash, below where the depth camera stops seeing the ground.
        if height and not 2.0 <= height <= 15.0:
            response.accepted = False
            response.message = f"cruise height {height:g} m is outside 2 to 15 m"
            return response
        local = gps_to_ned(
            request.latitude, request.longitude,
            self.reference[2] if request.use_cruise_altitude else request.altitude,
            self.reference,
        )
        local_request = type("Local", (), {
            "north": local[0], "east": local[1], "down": local[2]
        })()
        response = self._set_local(local_request, response)
        if response.accepted:
            self.use_cruise_altitude = request.use_cruise_altitude
            self.cruise_override = height or None
        return response

    def _on_preflight_result(self, msg: String) -> None:
        try:
            result = json.loads(msg.data)
            if not isinstance(result, dict):
                raise ValueError("Invalid preflight result")
        except (ValueError, TypeError):
            self.preflight_passed_at = None
            self.start_preflight_passed_at = None
            self.get_logger().warning("Ignored malformed preflight result")
            return

        correlated = "authorization_token" in result

        if correlated:
            token = result["authorization_token"]
            if (
                self.start_authorization_token is None
                or token != self.start_authorization_token
            ):
                return

            self.start_preflight_passed_at = None
        else:
            self.preflight_passed_at = None

        try:
            checked_at = float(result["checked_at_s"])

            if (
                result["success"] is False
                and math.isfinite(checked_at)
                and 0.0 <= self._now() - checked_at <= 30.0
            ):
                checks = result.get("failed_checks", [])
                reason = "preflight failed"
                if isinstance(checks, list):
                    details = "; ".join(
                        item for item in checks
                        if isinstance(item, str) and item
                    )
                    if details:
                        reason = f"preflight failed: {details}"
                self._publish_status(reason, warning=True)

            if (
                result["success"] is True
                and math.isfinite(checked_at)
                and 0.0 <= self._now() - checked_at <= 30.0
            ):
                if correlated:
                    if (
                        self.start_authorization_issued_at is not None
                        and checked_at >= self.start_authorization_issued_at
                        and self.start_authorization_deadline is not None
                        and time.monotonic() <= self.start_authorization_deadline
                    ):
                        self.start_preflight_passed_at = checked_at
                else:
                    self.preflight_passed_at = checked_at

        except (ValueError, TypeError, KeyError, OverflowError):
            self.get_logger().warning("Ignored malformed preflight result")

    def _invalidate_start_authorization(self):
        self.start_authorization_token = None
        self.start_authorization_issued_at = None
        self.start_authorization_deadline = None
        self.start_preflight_passed_at = None

    def _prepare_start(self, _request, response):
        self._invalidate_start_authorization()

        if self.state not in {
            MissionState.IDLE,
            MissionState.COMPLETE,
            MissionState.ABORT,
        }:
            response.success = False
            response.message = "mission state does not allow Start"
            return response

        if self.destination is None:
            response.success = False
            response.message = "set a destination first"
            return response

        self.preflight_passed_at = None
        self.start_authorization_token = uuid.uuid4().hex
        self.start_authorization_issued_at = self._now()
        self.start_authorization_deadline = time.monotonic() + 30.0

        response.success = True
        response.message = self.start_authorization_token
        return response

    def _authorized_start(self, request, response):
        if (
            self.start_authorization_token is None
            or request.authorization_token != self.start_authorization_token
        ):
            response.success = False
            response.message = "invalid or cancelled Start authorization"
            return response

        issued_at = self.start_authorization_issued_at
        deadline = self.start_authorization_deadline
        passed_at = self.start_preflight_passed_at

        # Consume the authorization before attempting activation.
        self._invalidate_start_authorization()

        if deadline is None or time.monotonic() > deadline:
            response.success = False
            response.message = "Start authorization expired"
            return response

        if (
            issued_at is None
            or passed_at is None
            or not issued_at <= passed_at <= self._now()
            or not 0.0 <= self._now() - passed_at <= 30.0
        ):
            response.success = False
            response.message = "a matching passing Start preflight is required"
            return response

        return self._start(request, response, authorized_preflight_at=passed_at)

    def _enable(self, request, response):
        # Preserve the existing service contract for legacy clients.
        if not request.data:
            return self._pause(request, response)
        if self.state == MissionState.HOLD:
            return self._resume(request, response)
        return self._start(request, response)

    def _pause(self, _request, response):
        if self.state == MissionState.PILOT_OVERRIDE:
            response.success, response.message = False, "pilot override remains active"
            return response
        if self.state not in ACTIVE_STATES:
            response.success, response.message = False, "mission is not active"
            return response
        self.operator_hold = True
        self._transition(MissionState.HOLD, "operator requested pause")
        response.success, response.message = True, "mission holding"
        return response

    def _resume(self, _request, response):
        if self.state != MissionState.HOLD:
            response.success, response.message = False, "resume requires HOLD state"
            return response
        self.operator_hold = False
        response.success, response.message = True, "mission resume requested"
        return response

    def _start(self, _request, response, authorized_preflight_at=None):
        if self.state == MissionState.HOLD:
            response.success, response.message = False, "start cannot resume a held mission"
            return response
        if self.state == MissionState.PILOT_OVERRIDE:
            now = self._now()
            timeout = float(self.get_parameter("sensor_timeout_s").value)
            # PX4 1.15 does not send vehicle_land_detected over DDS; disarmed is the proof it is down.
            if not (
                data_is_fresh(now, self.stamps["status"], timeout)
                and self.vehicle_status is not None
                and self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_DISARMED
            ):
                response.success = False
                response.message = "pilot override: fresh disarmed telemetry required"
                return response
        if self.destination is None:
            response.success, response.message = False, "set a destination first"
            return response
        if self.state not in {
            MissionState.IDLE, MissionState.COMPLETE, MissionState.ABORT,
            MissionState.PILOT_OVERRIDE,
        }:
            response.success, response.message = False, "mission is already active"
            return response
        passed_at = (
            authorized_preflight_at
            if authorized_preflight_at is not None
            else self.preflight_passed_at
        )
        if (
            passed_at is None
            or not 0.0 <= self._now() - passed_at <= 30.0
        ):
            response.success = False
            response.message = "a passing /autonomy/preflight_check within 30 seconds is required"
            return response
        self.preflight_passed_at = None
        self.operator_hold = False
        self.mission_started = self._now()
        self.flight_history.clear()
        self.return_waypoints.clear()
        self.return_waypoint_index = 0
        self.returning_home = False
        self.return_started = None
        self.landing_search_origin = self.original_destination or self.destination
        self.offboard_seen = False
        self.offboard_warmup = 0
        self.search_index = 0
        self.path.clear()
        self.path_index = 0
        self.hold_point = None
        self.landing_suitable = False
        self.landing_confirmations = 0
        self.last_command_ack = None
        self.destination = self.original_destination or self.destination
        self._transition(MissionState.PREFLIGHT)
        response.success, response.message = True, "preflight started"
        return response

    def _abort(self, _request, response):
        pending_start = (
            self.start_authorization_token is not None
            and self.start_authorization_deadline is not None
            and time.monotonic() <= self.start_authorization_deadline
        )

        self._invalidate_start_authorization()
        self.preflight_passed_at = None

        if self.state == MissionState.PILOT_OVERRIDE:
            response.success, response.message = False, "pilot override: no command sent"
            return response
        if self.state in {MissionState.IDLE, MissionState.COMPLETE, MissionState.ABORT}:
            if pending_start:
                response.success = True
                response.message = "pending Start authorization cancelled"
            else:
                response.success = False
                response.message = "no active mission"
            return response
        self._command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
        self._transition(MissionState.ABORT, "operator requested abort")
        response.success, response.message = True, "return to launch requested"
        return response

    def _health_ok(self) -> bool:
        now = self._now()
        timeout = float(self.get_parameter("sensor_timeout_s").value)
        require_lidar = bool(self.get_parameter("require_lidar").value)
        keys = [key for key in self.stamps if key != "lidar" or require_lidar]
        return all(data_is_fresh(now, self.stamps[key], timeout) for key in keys)

    def _tick(self) -> None:
        self._refresh_grid()
        self.state_pub.publish(String(data=self.state.value))
        if getattr(self, "_last_status", None) is None:
            self._publish_status()
        if self.state == MissionState.PILOT_OVERRIDE:
            return
        if self.state in ACTIVE_STATES:
            self._publish_offboard_mode()
        timeout_s = float(self.get_parameter("mission_timeout_s").value)
        started = self.return_started if self.returning_home else self.mission_started
        return_landing = self.returning_home and self.state == MissionState.LANDING
        if (
            not return_landing
            and started is not None
            and self._now() - started > timeout_s
        ):
            if (
                not self.returning_home
                and self.state in RETURNABLE_STATES
                and self.takeoff_point is not None
                and self.position is not None
                and self._health_ok()
            ):
                self._begin_timeout_return()
            else:
                self._safe_abort("mission timeout")
            return
        if self.state == MissionState.IDLE:
            return
        if self._stuck():
            # The map kept boxing the drone in and it spun in place for 6 minutes (2026-12-08). PX4's RTL needs no map.
            self.get_logger().error("no progress toward the goal: returning to launch")
            self._command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
            self._transition(MissionState.ABORT, "stuck: no progress toward the goal")
            return
        if self.state == MissionState.NAVIGATING and self._leg_blocked():
            self._transition(MissionState.REPLANNING, "path blocked on the map")
            return
        if self.state in ACTIVE_STATES and not self._health_ok():
            if self.state != MissionState.PREFLIGHT:
                self._transition(MissionState.HOLD, "required sensor data stale")
            self._hold()
            if self._now() - self.state_started > float(self.get_parameter("hold_timeout_s").value):
                self._safe_abort("required data timed out")
            return
        handlers = {
            MissionState.PREFLIGHT: self._preflight,
            MissionState.TAKEOFF: self._takeoff,
            MissionState.PLANNING: self._plan,
            MissionState.REPLANNING: self._plan,
            MissionState.NAVIGATING: self._navigate,
            MissionState.APPROACH: self._approach,
            MissionState.LANDING_CHECK: self._landing_check,
            MissionState.HOLD: self._recover_from_hold,
            MissionState.LANDING: self._wait_for_landing,
        }
        handler = handlers.get(self.state)
        if handler:
            handler()

    def _stuck(self) -> bool:
        """True after stuck_timeout_s without getting 1 m closer to the current goal while planning or flying it."""
        if (
            self.state not in {MissionState.PLANNING, MissionState.NAVIGATING, MissionState.REPLANNING, MissionState.HOLD}
            or self.operator_hold or self.position is None or self.destination is None
        ):
            self.progress = None
            return False
        now, distance = self._now(), math.dist(self.position[:2], self.destination[:2])
        progress = getattr(self, "progress", None)
        if progress is None or progress[0] != self.destination or distance < progress[1] - 1.0:
            self.progress = (self.destination, distance, now)
            return False
        return now - progress[2] > float(self.get_parameter("stuck_timeout_s").value)

    def _begin_timeout_return(self) -> None:
        assert self.takeoff_point is not None
        home = self.takeoff_point[:2]

        self.return_waypoints = list(reversed(self.flight_history))
        if not self.return_waypoints or self.return_waypoints[-1] != home:
            self.return_waypoints.append(home)

        self.return_waypoint_index = 0
        self.returning_home = True
        self.return_started = self._now()
        self.get_logger().info("Mission timeout: returning to takeoff")
        self.landing_search_origin = self.takeoff_point
        self.search_index = 0

        north, east = self.return_waypoints[0]
        self.destination = (north, east, self._cruise_z())
        self.path.clear()
        self.path_index = 0
        if self.state != MissionState.PLANNING:
            self._transition(MissionState.REPLANNING)

    def _cruise_z(self) -> float:
        # Height above where the drone stood at preflight, not above PX4's origin, which drifts on the pad.
        ground = self.takeoff_point[2] if self.takeoff_point else 0.0
        return ground - abs(float(self.cruise_override or self.get_parameter("cruise_altitude_m").value))

    def _flight_z(self) -> float:
        # Never below cruise height: a destination's "down" only counts when it is higher (NED, up is negative).
        assert self.destination
        if self.use_cruise_altitude:
            return self._cruise_z()
        return min(self._cruise_z(), self.destination[2])

    def _preflight(self) -> None:
        if self.position is None or not self._health_ok():
            return
        if self.takeoff_point is None:
            self.takeoff_point = self.position
            self.flight_history.append(self.takeoff_point[:2])
        cruise_z = self._cruise_z()
        self._setpoint(self.takeoff_point[0], self.takeoff_point[1], cruise_z, self.yaw)
        self.offboard_warmup += 1
        if self.offboard_warmup >= 10:
            self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            self._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            self._transition(MissionState.TAKEOFF)

    def _takeoff(self) -> None:
        assert self.position is not None
        if self.takeoff_point is None:
            self.takeoff_point = self.position
        cruise_z = self._cruise_z()
        self._setpoint(self.takeoff_point[0], self.takeoff_point[1], cruise_z, self.yaw)
        if abs(self.position[2] - cruise_z) <= 0.5:
            self._transition(MissionState.PLANNING)

    def _leg_blocked(self) -> bool:
        # The map can learn about an obstacle after the path was planned, like the far end of a wall that was
        # outside the camera's view (#95). Without this the drone kept flying the old leg into it.
        if self.escaping_buffer or self.path_index >= len(self.path):
            return False
        return not leg_clear(self.position[:2], self.path[self.path_index], self.grid_origin, self.grid)

    def _planning_goal(self) -> tuple[float, float]:
        assert self.position and self.destination
        half = self.grid.width * self.grid.resolution / 2.0 - self.grid.resolution
        dx = self.destination[0] - self.position[0]
        dy = self.destination[1] - self.position[1]
        scale = min(1.0, half / max(abs(dx), abs(dy), half))
        return self.position[0] + dx * scale, self.position[1] + dy * scale

    def _plan(self) -> None:
        assert self.position and self.destination
        self._refresh_grid()
        start = self.grid.to_cell(self.position[:2], self.grid_origin)
        goal = self.grid.to_cell(self._planning_goal(), self.grid_origin)
        occupied = set(self.grid.occupied)
        self.escaping_buffer = start in occupied
        self.escape_observations = ()
        if self.escaping_buffer:
            target = find_escape_target(self.position[:2], self.grid_origin, self.grid)
            self.path = [target] if target is not None else []
            self.path_index = 0
            self.escape_observations = tuple(self.grid.observations)
        else:
            route = astar(start, goal, occupied, self.grid.width)
            if (
                not route
                and self.returning_home
                and self.grid.to_cell(self.destination[:2], self.grid_origin) in occupied
            ):
                for index in range(self.return_waypoint_index + 1, len(self.return_waypoints)):
                    north, east = self.return_waypoints[index]
                    next_goal = self.grid.to_cell((north, east), self.grid_origin)
                    route = astar(start, next_goal, occupied, self.grid.width)
                    if route:
                        self.return_waypoint_index = index
                        self.destination = (north, east, self._cruise_z())
                        break
            route = simplify(route, occupied)
            self.path = [self.grid.to_world(cell, self.grid_origin) for cell in route]
            self.path_index = 1 if len(self.path) > 1 else 0
        self.hold_point = self.position
        if not self.path:
            self._hold()
            self._transition(MissionState.HOLD, "no safe path found")
            return
        self.align_detour = (
            self.obstacle_detected or self.escaping_buffer
            or (self.state == MissionState.REPLANNING and self.align_detour)
        )
        self.detour_aligned_since = None
        self._publish_path()
        self._transition(MissionState.NAVIGATING)

    def _detour_ready(self, yaw: float) -> bool:
        assert self.hold_point is not None
        error = math.remainder(yaw - self.yaw, math.tau)
        if abs(error) > math.radians(10):
            self.detour_aligned_since = None
        elif self.detour_aligned_since is None:
            self.detour_aligned_since = self._now()
        elif self.obstacle_detected and self._now() - self.detour_aligned_since > 3.0:
            # Facing the detour and still blocked after 3 s: plan again with what the camera sees from here.
            # It used to wait for a clear reading that never came, until the mission timed out (#95).
            self._transition(MissionState.REPLANNING, "detour still blocked")
            return False
        elif (
            self.stamps["obstacle"] is not None
            and self.stamps["obstacle"] > self.detour_aligned_since
            and self._obstacle_reading_fresh()
            and not self.obstacle_detected
        ):
            self.align_detour = False
            return True
        self._setpoint(*self._held(), yaw)
        return False

    def _obstacle_reading_fresh(self) -> bool:
        timeout = float(self.get_parameter("sensor_timeout_s").value)
        return data_is_fresh(self._now(), self.stamps["obstacle"], timeout)

    def _navigate(self) -> None:
        assert self.position and self.destination
        if not self.align_detour and self.obstacle_detected:
            self.align_detour = True
            self.hold_point = self.position
            self._hold()
            self._transition(MissionState.REPLANNING, "obstacle detected")
            return
        if self.path_index >= len(self.path):
            if self.escaping_buffer:
                self._transition(MissionState.PLANNING)
            elif math.dist(self.position[:2], self.destination[:2]) <= float(
                self.get_parameter("arrival_tolerance_m").value
            ):
                next_index = self.return_waypoint_index + 1
                if self.returning_home and next_index < len(self.return_waypoints):
                    self.return_waypoint_index = next_index
                    north, east = self.return_waypoints[next_index]
                    self.destination = (north, east, self._cruise_z())
                    self._transition(MissionState.PLANNING)
                else:
                    self._transition(MissionState.APPROACH)
            else:
                self._transition(MissionState.PLANNING)
            return
        north, east = self.path[self.path_index]
        target_z = self._flight_z()
        tolerance = float(self.get_parameter("arrival_tolerance_m").value)
        if self.escaping_buffer:
            assert self.hold_point is not None
            target_z = self._held()[2]
            tolerance = min(tolerance, self.grid.resolution / 4.0)
            obstacles = chain(self.escape_observations, self.grid.observations)
            if not escape_leg_clear(self.position[:2], (north, east), obstacles, self.grid):
                self.hold_point = self.position
                self._hold()
                self._transition(MissionState.HOLD, "unsafe escape path")
                return
        yaw = math.atan2(east - self.position[1], north - self.position[0])
        if (
            not self.align_detour and math.dist(self.position[:2], (north, east)) > tolerance
            and abs(math.remainder(yaw - self.yaw, math.tau)) > math.radians(45)
        ):
            # Sharp turn: stop and face the new leg first. Turning while flying took seconds at PX4's yaw rate, metres
            # flown in a direction the camera had not seen; after a popup escape that ran it into the wall's far end.
            self.align_detour = True
            self.hold_point = self.position
        if self.align_detour and not self._detour_ready(yaw):
            return
        if self.escaping_buffer and not self._obstacle_reading_fresh():
            self.hold_point = self.position
            self._hold()
            self._transition(MissionState.HOLD, "obstacle data stale")
            return
        self._setpoint(north, east, target_z, yaw)
        reached = math.dist(self.position[:2], (north, east)) <= tolerance
        if self.escaping_buffer:
            start = self.grid.to_cell(self.position[:2], self.grid_origin)
            reached = reached and start not in self.grid.occupied
        if reached:
            self.path_index += 1

    def _approach(self) -> None:
        assert self.position and self.destination
        target = (self.destination[0], self.destination[1], self._flight_z())
        self._setpoint(*target, self.yaw)
        if math.dist(self.position, target) <= float(
            self.get_parameter("arrival_tolerance_m").value
        ):
            self._transition(MissionState.LANDING_CHECK)

    def _landing_check(self) -> None:
        assert self.position
        if self.landing_check_point is None:
            self.landing_check_point = self.position
        self._setpoint(*self.landing_check_point, self.yaw)
        required = int(self.get_parameter("landing_confirmations").value)
        # Without a LiDAR there is no landing verdict, so land at the destination.
        if not self.get_parameter("require_lidar").value or self.landing_confirmations >= required:
            self._command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self._transition(MissionState.LANDING)
            return
        if self._now() - self.state_started <= float(
            self.get_parameter("landing_check_timeout_s").value
        ):
            return
        if not self._next_search_destination():
            self._safe_abort("no safe landing zone found")

    def _next_search_destination(self) -> bool:
        origin = self.landing_search_origin or self.original_destination
        assert origin is not None
        limit = int(self.get_parameter("landing_search_limit").value)
        if self.search_index >= limit:
            return False
        dx, dy = landing_search_offset(
            self.search_index,
            float(self.get_parameter("landing_search_step_m").value),
        )
        self.search_index += 1
        self.destination = (
            origin[0] + dx,
            origin[1] + dy,
            origin[2],
        )
        self._transition(
            MissionState.PLANNING,
            f"landing spot unsafe, trying spot {self.search_index} of {limit}",
            warning=True,
        )
        return True

    def _recover_from_hold(self) -> None:
        self._hold()
        # Try again every 5 s even with something in view: stopped facing a wall, the reading never cleared and the
        # drone held until the mission timed out, though stepping back and planning again would have worked.
        if not self.operator_hold and self._health_ok() and (
            not self.obstacle_detected or self._now() - self.state_started > 5.0
        ):
            self._transition(MissionState.REPLANNING)

    def _wait_for_landing(self) -> None:
        # PX4 1.15 does not publish vehicle_land_detected over DDS; it disarms after touchdown.
        status = self.vehicle_status
        if status is not None and status.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
            self._transition(MissionState.COMPLETE, "mission complete")

    def _held(self) -> tuple[float, float, float] | None:
        target = self.hold_point or self.position
        if target and self.destination and self.state not in {MissionState.PREFLIGHT, MissionState.TAKEOFF}:
            # Never below flight height: each hold caught the drone a little lower as it sank and kept it there,
            # 2 m lower after 6 s of holds on the 2026-12-04 flight.
            return target[0], target[1], min(target[2], self._flight_z())
        return target

    def _hold(self) -> None:
        target = self._held()
        if target:
            self._setpoint(*target, self.yaw)

    def _safe_abort(self, reason: str) -> None:
        if self.state in {
            MissionState.ABORT, MissionState.COMPLETE, MissionState.PILOT_OVERRIDE,
        }:
            return
        self.get_logger().error(reason)
        self._command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self._transition(MissionState.ABORT, reason)

    def _publish_offboard_mode(self) -> None:
        if self.state == MissionState.PILOT_OVERRIDE:
            return
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    def _setpoint(self, north: float, east: float, down: float, yaw: float) -> None:
        if self.state == MissionState.PILOT_OVERRIDE:
            return
        # Lead the drone's heading by 15 deg at most, so PX4 turns it at about 40 deg/s. Sent a whole new heading at
        # once, PX4 yawed at its 200 deg/s limit with the motors pinned at 0 and 100% and the drone sank (2026-12-04).
        lead = math.radians(15.0)
        yaw = self.yaw + max(-lead, min(lead, math.remainder(yaw - self.yaw, math.tau)))
        msg = TrajectorySetpoint()
        msg.position = [float(north), float(east), float(down)]
        msg.yaw = float(yaw)
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)

    def _command(self, command: int, **parameters: float) -> None:
        if self.state == "PILOT_OVERRIDE":
            return
        msg = VehicleCommand()
        msg.command = command
        for index in range(1, 8):
            setattr(msg, f"param{index}", float(parameters.get(f"param{index}", 0.0)))
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pending_commands.add(int(command))
        self.command_pub.publish(msg)

    def _publish_path(self) -> None:
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for north, east in self.path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = north
            pose.pose.position.y = east
            pose.pose.position.z = self.destination[2] if self.destination else 0.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def _publish_grid(self) -> None:
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.grid.resolution
        msg.info.width = msg.info.height = self.grid.width
        msg.info.origin.orientation.w = 1.0
        msg.info.origin.position.x = self.grid_origin[0]
        msg.info.origin.position.y = self.grid_origin[1]
        msg.data = [
            100 if (x, y) in self.grid.occupied else 0
            for y in range(self.grid.width)
            for x in range(self.grid.width)
        ]
        self.grid_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or docker stop: ROS has already shut down, so exit quietly.
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
