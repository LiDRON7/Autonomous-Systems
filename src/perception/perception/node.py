"""ROS node for immediate obstacle distance and landing assessment."""

import json

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, String

from .depth import minimum_depth
from .filters import PassThroughBounds, lidar_to_landing_frame, preprocess_landing_cloud
from .landing import LandingLimits, evaluate_landing_zone


class PerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__("perception")
        self.declare_parameter("depth_topic", "/oakd/depth/image")
        self.declare_parameter("lidar_topic", "/lidar/points")
        # How the LiDAR's frame sits on the drone (see filters.lidar_to_landing_frame).
        self.declare_parameter("lidar_mount_rpy_deg", [180.0, 0.0, 0.0])
        self.declare_parameter("obstacle_threshold_m", 1.5)
        self.declare_parameter("depth_roi_ratio", 0.4)
        self.declare_parameter("landing.footprint_m", 1.2)
        self.declare_parameter("landing.min_points", 80)
        self.declare_parameter("landing.max_slope_deg", 8.0)
        self.declare_parameter("landing.max_roughness_m", 0.08)
        self.declare_parameter("landing.obstacle_height_m", 0.20)
        self.declare_parameter("landing.clearance_m", 0.75)
        self.declare_parameter("filters.voxel_size_m", 0.03)
        self.declare_parameter("filters.outlier_mean_k", 50)
        self.declare_parameter("filters.outlier_threshold", 3.0)
        self.declare_parameter("roi.x_min", -10.0)
        self.declare_parameter("roi.x_max", 10.0)
        self.declare_parameter("roi.y_min", -10.0)
        self.declare_parameter("roi.y_max", 10.0)
        self.declare_parameter("roi.z_enabled", False)
        self.declare_parameter("roi.z_min", -10.0)
        self.declare_parameter("roi.z_max", 10.0)
        self.declare_parameter("self_filter.enabled", False)
        self.declare_parameter("self_filter.x_min", -0.22)
        self.declare_parameter("self_filter.x_max", 0.22)
        self.declare_parameter("self_filter.y_min", -0.22)
        self.declare_parameter("self_filter.y_max", 0.22)
        self.declare_parameter("self_filter.z_min", -0.08)
        self.declare_parameter("self_filter.z_max", -0.02)
        self.declare_parameter("ransac.dist_threshold", 0.01)
        self.declare_parameter("ransac.num_iterations", 500)
        self._landing_roi()  # Validate parameter-file overrides before subscribing.
        self._self_filter()
        self.add_on_set_parameters_callback(self._validate_filter_parameters)

        self.distance_pub = self.create_publisher(Float32, "/perception/obstacle_distance", 10)
        self.detected_pub = self.create_publisher(Bool, "/perception/obstacle_detected", 10)
        self.landing_pub = self.create_publisher(String, "/landing/assessment", 10)
        self.ground_pub = self.create_publisher(PointCloud2, "/landing/ground_points", 10)
        self.non_ground_pub = self.create_publisher(PointCloud2, "/landing/non_ground_points", 10)
        # Queue of 1: a slow LiDAR frame must not leave old depth images waiting for the obstacle check.
        self.create_subscription(
            Image, str(self.get_parameter("depth_topic").value), self._on_depth, 1
        )
        self.create_subscription(
            PointCloud2, str(self.get_parameter("lidar_topic").value), self._on_lidar, 1
        )

    def _value(self, name: str, overrides: dict | None):
        # Parameters about to be set are checked before they replace the current ones.
        return overrides[name] if overrides and name in overrides else self.get_parameter(name).value

    def _landing_roi(self, overrides: dict | None = None) -> PassThroughBounds:
        def value(name):
            return self._value(name, overrides)

        bounds = {
            f"{axis}_{side}": float(value(f"roi.{axis}_{side}"))
            for axis in ("x", "y", "z") for side in ("min", "max")
        }
        PassThroughBounds(**bounds)  # Validate Z settings even while disabled.
        if not value("roi.z_enabled"):
            bounds.update(z_min=-float("inf"), z_max=float("inf"))
        roi = PassThroughBounds(**bounds)
        roi.validate_landing_area(
            float(value("landing.footprint_m")), float(value("landing.clearance_m")),
        )
        return roi

    def _self_filter(self, overrides: dict | None = None) -> PassThroughBounds | None:
        def value(name):
            return self._value(name, overrides)

        bounds = PassThroughBounds(**{
            f"{axis}_{side}": float(value(f"self_filter.{axis}_{side}"))
            for axis in ("x", "y", "z") for side in ("min", "max")
        })
        return bounds if value("self_filter.enabled") else None

    def _validate_filter_parameters(self, parameters) -> SetParametersResult:
        overrides = {parameter.name: parameter.value for parameter in parameters}
        try:
            self._landing_roi(overrides)
            self._self_filter(overrides)
        except (TypeError, ValueError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _on_depth(self, msg: Image) -> None:
        encoding = msg.encoding.lower()
        if encoding in {"32fc1", "32fc"}:
            image, scale = np.frombuffer(msg.data, dtype=np.float32), 1.0
        elif encoding in {"16uc1", "mono16"}:
            image, scale = np.frombuffer(msg.data, dtype=np.uint16), 0.001  # millimetres
        else:
            self.get_logger().warning(f"Unsupported depth encoding: {msg.encoding}")
            return
        expected = msg.height * msg.width
        if image.size < expected:
            self.get_logger().warning("Truncated depth image")
            return
        result = minimum_depth(
            image[:expected].reshape((msg.height, msg.width)),
            float(self.get_parameter("obstacle_threshold_m").value),
            float(self.get_parameter("depth_roi_ratio").value),
            scale,
        )
        distance = Float32(data=result.distance_m)
        detected = Bool(data=result.detected)
        self.distance_pub.publish(distance)
        self.detected_pub.publish(detected)

    def _on_lidar(self, msg: PointCloud2) -> None:
        points = lidar_to_landing_frame(
            point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")),
            self.get_parameter("lidar_mount_rpy_deg").value,
        )
        limits = LandingLimits(
            footprint_m=float(self.get_parameter("landing.footprint_m").value),
            min_points=int(self.get_parameter("landing.min_points").value),
            max_slope_deg=float(self.get_parameter("landing.max_slope_deg").value),
            max_roughness_m=float(self.get_parameter("landing.max_roughness_m").value),
            obstacle_height_m=float(self.get_parameter("landing.obstacle_height_m").value),
            clearance_m=float(self.get_parameter("landing.clearance_m").value),
            ransac_dist_threshold=float(self.get_parameter("ransac.dist_threshold").value),
            ransac_num_iterations=int(self.get_parameter("ransac.num_iterations").value),
        )
        filtered = preprocess_landing_cloud(
            points,
            voxel_size_m=float(self.get_parameter("filters.voxel_size_m").value),
            mean_k=int(self.get_parameter("filters.outlier_mean_k").value),
            threshold=float(self.get_parameter("filters.outlier_threshold").value),
            roi=self._landing_roi(),
            exclusion=self._self_filter(),
        )
        evaluation = evaluate_landing_zone(filtered, limits)
        # Preserve the source frame and timestamp for RViz and cloud alignment.
        self.ground_pub.publish(point_cloud2.create_cloud_xyz32(
            msg.header, evaluation.ground_points.tolist()
        ))
        self.non_ground_pub.publish(point_cloud2.create_cloud_xyz32(
            msg.header, evaluation.non_ground_points.tolist()
        ))
        payload = evaluation.assessment.as_dict() | {
            "input_points": len(points),
            "filtered_points": len(filtered),
            "ground_points": len(evaluation.ground_points),
            "non_ground_points": len(evaluation.non_ground_points),
            "stamp_ns": self.get_clock().now().nanoseconds,
            "frame_id": msg.header.frame_id,
        }
        self.landing_pub.publish(String(data=json.dumps(payload, allow_nan=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or docker stop: ROS has already shut down, so exit quietly.
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
