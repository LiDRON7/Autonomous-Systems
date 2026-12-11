# Topics

Every ROS 2 topic and service the autonomy code reads or writes, who sends it and what it is for.

To see them live, open a shell in the container (`docker exec -it lidron_autonomy bash`, then `source /autonomy/install/setup.bash`) and run `ros2 topic list`, or `ros2 topic echo <topic>` for one of them.

## From the sensors

Published by the [Sensor-Control-Data-Gathering](https://github.com/LiDRON7/Sensor-Control-Data-Gathering) containers on the Pi, or by Gazebo in simulation.

| Topic | Type | Sent by | Used by | For |
| --- | --- | --- | --- | --- |
| `/oakd/depth/image` | `sensor_msgs/Image` | `oak-d` | perception ([node.py](../src/perception/perception/node.py)) | Closest obstacle straight ahead |
| `/oakd/depth/points` | `sensor_msgs/PointCloud2` | `oak-d` | mission ([mission_node.py](../src/navigation/navigation/mission_node.py)), diagnostics | Obstacle map for path planning |
| `/lidar/points` | `sensor_msgs/PointCloud2` | `velodyne` | perception, diagnostics | Landing-zone check |

The Velodyne driver publishes `/velodyne_points`, not `/lidar/points`, so `hardware.yaml` sets `lidar_topic: /velodyne_points` for perception and the preflight check. The simulator publishes `/lidar/points`.

## From PX4

Published by PX4 through the `px4-agent` container on the drone, or `lidron_dds_agent` in simulation.

| Topic | Used by | For |
| --- | --- | --- |
| `/fmu/out/vehicle_local_position` | mission, diagnostics | Where the drone is (north, east, down) and the GPS home point |
| `/fmu/out/vehicle_attitude` | mission | Which way the drone is facing |
| `/fmu/out/vehicle_status` | mission, diagnostics | Armed or not, flight mode. Disarmed after landing means the mission is done. |
| `/fmu/out/vehicle_command_ack` | mission | Whether PX4 accepted a command. A rejection aborts the mission. |
| `/fmu/out/vehicle_gps_position` | diagnostics ([diagnostics_node.py](../src/navigation/navigation/diagnostics_node.py)) | 3D-or-better fix, at least 8 satellites, finite nonnegative eph below 2.5 m |
| `/fmu/out/battery_status` | diagnostics | Connected battery with no warning |
| `/fmu/out/failsafe_flags` | diagnostics | RC loss, battery warning/health/remaining time, local/global position and home validity |

## To PX4

Only the mission node sends these. Nothing else commands PX4.

| Topic | For |
| --- | --- |
| `/fmu/in/offboard_control_mode` | Keeps PX4 in offboard position control. Sent every 0.1 s while a mission is active. |
| `/fmu/in/trajectory_setpoint` | The next point to fly to |
| `/fmu/in/vehicle_command` | Arm, switch to offboard, land |

## Between the autonomy nodes

| Topic | Type | Sent by | Used by | For |
| --- | --- | --- | --- | --- |
| `/perception/obstacle_detected` | `std_msgs/Bool` | perception | mission, diagnostics | Stop and replan |
| `/perception/obstacle_distance` | `std_msgs/Float32` | perception | nobody yet | Closest depth, for monitoring |
| `/landing/assessment` | `std_msgs/String` (JSON) | perception | mission | Is the landing spot safe, and why not |
| `/landing/ground_points` | `sensor_msgs/PointCloud2` | perception | RViz | Ground the LiDAR found |
| `/landing/non_ground_points` | `sensor_msgs/PointCloud2` | perception | RViz | Everything else |
| `/autonomy/preflight_result` | `std_msgs/String` (JSON) | diagnostics | mission | Each requested check's `success` and `checked_at_s` (ROS clock seconds), plus `failed_checks` when it failed and `authorization_token` when it came from `/autonomy/start_preflight`. Volatile, not replayed to late subscribers |

## For the operator

Topics published by the mission node, to watch from the laptop or RViz:

| Topic | Type | Shows |
| --- | --- | --- |
| `/autonomy/state` | `std_msgs/String` | Current mission state, like `NAVIGATING` |
| `/autonomy/status` | `std_msgs/String` (JSON) | State, why it changed and `INFO` or `WARNING`, like `{"state": "HOLD", "reason": "obstacle detected", "severity": "WARNING"}`. Latched, so a late subscriber gets the last one (#142) |
| `/autonomy/path` | `nav_msgs/Path` | The planned path |
| `/autonomy/occupancy_grid` | `nav_msgs/OccupancyGrid` | The obstacle map |

Services, called from the laptop:

| Service | Type | Does |
| --- | --- | --- |
| `/autonomy/preflight_check` | `std_srvs/Trigger` | Checks required input freshness, frame IDs, PX4 preflight readiness/disarmed state, battery, failsafe flags and GPS; lists all detected failures |
| `/autonomy/set_local_destination` | `interfaces/SetLocalDestination` | Sets a north/east/down goal. The drone never flies below cruise height on the way; `down` only raises it |
| `/autonomy/set_gps_destination` | `interfaces/SetGpsDestination` | Sets a latitude/longitude/altitude goal; `use_cruise_altitude=true` ignores altitude and uses configured cruise height above takeoff (#141) |
| `/autonomy/enable` | `std_srvs/SetBool` | Starts (`true`) only with a passing check in the last 30 seconds, or holds (`false`) the mission; HOLD resume does not require a new disarmed check |
| `/autonomy/resume` | `std_srvs/Trigger` | Continues a mission in HOLD. Start can't resume one |
| `/autonomy/prepare_start` | `std_srvs/Trigger` | Start from QGC, step 1: returns a one-use token in `message`, good for 30 seconds |
| `/autonomy/start_preflight` | `interfaces/StartPreflight` | Step 2: the preflight check for that token (diagnostics node) |
| `/autonomy/start` | `interfaces/StartMission` | Step 3: starts only if that token's check passed. The QGC bridge makes all three calls (#139) |
| `/autonomy/abort` | `std_srvs/Trigger` | Lands now. With no mission running it cancels a pending Start token |

With `require_lidar: false` (the flight test), the mission and the preflight check ignore `/lidar/points` and `/landing/assessment`.

A failed check invalidates the previous pass. Starting a mission consumes the pass.
Both nodes must use the same ROS clock configuration. Run the check after both nodes
are running; a mission-node restart requires a new check. The result topic is an
internal coordination channel, not an authentication boundary.

Widow's PWM ESCs cannot confirm motor connection or power through these checks.
Perform the props-off QGroundControl motor test on every flight day (#20).
