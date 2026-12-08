#!/usr/bin/env python3
"""Bench check of the obstacle pipeline on the real drone, without flying.

Runs the live OAK-D depth through the same obstacle check and map the mission uses, with the drone's own settings, and
says whether an empty view would stop it: the failure of the 2026-12-04 and 2026-12-08 flights, where an empty field
boxed the drone in and it turned in place for minutes.

On the Pi, with the containers up, point the camera at open space (field, sky, sun) and run:
    docker exec lidron_autonomy python3 /autonomy/scripts/depth_check.py --height 1.5 --seconds 30
--height is how high the camera is above the ground during the check (hand-held, on a stand or a table).
Exit 0 = PASS, 1 = FAIL.
"""
import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/navigation"), str(ROOT / "src/perception")]

# A frame flagging an obstacle in an empty view is a false alarm; a few are tolerated, the mission replans.
MAX_FLAG_RATIO = 0.05


def verdict(frames, flagged, own_cell_hits, near_cells_max):
    """PASS when an empty view leaves the drone free to fly. Returns (passed, reasons)."""
    reasons = []
    if frames == 0:
        reasons.append("no depth frames: is the oak-d container running with publish_depth?")
    elif flagged / frames > MAX_FLAG_RATIO:
        reasons.append(f"obstacle check fired on {flagged}/{frames} frames (over {MAX_FLAG_RATIO:.0%})")
    if own_cell_hits:
        reasons.append(f"the drone's own map cell was blocked on {own_cell_hits} frames: it would start escaping")
    if near_cells_max:
        reasons.append(f"up to {near_cells_max} map cells blocked within 2.5 m of the drone")
    return not reasons, reasons


def load_parameters(drone):
    import yaml

    values = {}
    for name in ("hardware", drone):
        for node, block in yaml.safe_load((ROOT / f"src/bringup/config/{name}.yaml").read_text()).items():
            if node in ("/**", "mission", "perception"):
                values.update(block.get("ros__parameters", {}))
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--height", type=float, required=True, help="camera height above the ground, m")
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--drone", default="widow")
    args = parser.parse_args()

    import numpy as np
    import rclpy
    from navigation.grid import RollingGrid
    from navigation.mapping import depth_points_to_world
    from perception.depth import minimum_depth
    from px4_msgs.msg import VehicleAttitude
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, PointCloud2
    from sensor_msgs_py import point_cloud2

    p = load_parameters(args.drone)
    grid = RollingGrid(resolution=p["map.resolution"], size_m=p["map.size_m"], inflation_m=p["map.inflation_m"],
                       expiry_s=p["map.expiry_s"], min_points=p.get("map.min_points", 1))
    origin = grid.origin_around((0.0, 0.0))
    translation = p["map.sensor_translation_flu_m"]
    # The mission's cutoff over the pad (mission_node._on_depth_points), as if it had taken off from the ground below.
    min_height = min(max(p["map.min_height_m"], -(args.height + translation[2]) + 0.5), p["map.max_height_m"])
    attitude = {"roll": 0.0, "pitch": 0.0}
    stats = {"frames": 0, "flagged": 0, "own": 0, "near_max": 0, "clouds": 0}

    def on_attitude(msg):
        w, x, y, z = (float(v) for v in msg.q)
        attitude["roll"] = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        attitude["pitch"] = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))

    def on_image(msg):
        dtype, scale = (np.float32, 1.0) if msg.encoding.lower().startswith("32f") else (np.uint16, 0.001)
        image = np.frombuffer(bytes(msg.data), dtype=dtype)[: msg.height * msg.width].reshape(msg.height, msg.width)
        result = minimum_depth(image, p["obstacle_threshold_m"], p["depth_roi_ratio"], scale)
        stats["frames"] += 1
        stats["flagged"] += result.detected

    def on_cloud(msg):
        raw = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        world, _ = depth_points_to_world(raw, (0.0, 0.0, 0.0), 0.0, min_height, p["map.max_height_m"], translation,
                                         math.radians(p["map.sensor_pitch_down_deg"]), p["map.min_range_m"],
                                         attitude["roll"], attitude["pitch"])
        grid.observe(world, origin, time.monotonic())
        stats["clouds"] += 1
        stats["own"] += grid.to_cell((0.0, 0.0), origin) in grid.occupied
        near = sum(math.dist(grid.to_world(cell, origin), (0.0, 0.0)) < 2.5 for cell in grid.occupied)
        stats["near_max"] = max(stats["near_max"], near)

    rclpy.init()
    node = rclpy.create_node("depth_check")
    node.create_subscription(Image, p["depth_topic"], on_image, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, "/oakd/depth/points", on_cloud, qos_profile_sensor_data)
    node.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", on_attitude, qos_profile_sensor_data)
    end, report = time.monotonic() + args.seconds, time.monotonic() + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() >= report:
            report += 1.0
            print(f"frames {stats['frames']:4d}  obstacle flags {stats['flagged']:4d}  clouds {stats['clouds']:4d}  "
                  f"own cell blocked {stats['own']:4d}  cells within 2.5 m {stats['near_max']:3d}", flush=True)
    passed, reasons = verdict(stats["frames"], stats["flagged"], stats["own"], stats["near_max"])
    print("PASS: an empty view leaves the drone free to fly" if passed else "FAIL:\n  " + "\n  ".join(reasons))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
