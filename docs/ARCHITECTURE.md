# Robotics architecture

How Voice Rover is built as a robot: what each part does between the sensors and the motors.
[DESIGN.md](DESIGN.md) says why it was built this way and what was measured.

## Review of the packages

Every package against usual ROS 2 practice. "Standard" means that a known ROS 2 package does the work and this
repository only configures it. Cost: **S** is one package and its tests, **M** several packages or the console and one
run in the simulator, **L** a change after which navigation has to be measured again.

| Package | Robotics job | Layer | Standard or home-made | Verdict | Cost |
|---|---|---|---|---|---|
| `rover_description` | Robot model (URDF, `ros2_control` for the arm) | Robot hardware | Standard. The wheels are driven by Gazebo's own drive plugin, not by `ros2_control` | **Change:** wheels through `diff_drive_controller`, which the image already contains | L |
| `rover_gazebo` | Stands in for motors, sensors, battery and charger | Simulator | Standard bridge; own models of sensor error and battery, as Gazebo has none that fit | Keep | |
| `rover_navigation` | State estimation, SLAM, planning, control, collision avoidance, docking | Localise, plan, control, safety | Standard: `robot_localization`, `slam_toolbox`, Nav2, `opennav_docking`. Own: gyroscope bias at standstill, 1 small C++ node. `imu_complementary_filter` also estimates a bias, but does not look at the wheels to know that the robot stands | Keep | |
| `rover_people` | Finds and tracks people | Perceive | Own node around a YOLOX network and a Kalman filter; boxes as `vision_msgs`, tracks as an own message, because `vision_msgs` has no velocity | Keep | |
| `rover_places` | Landmarks: signs become named poses, the dock included | Perceive, map | `apriltag_ros` reads the tags and estimates their pose; own C++ registry | Keep | |
| `rover_inventory` | Semantic map of labelled goods | Perceive, map | Reads the tags of `apriltag_ros` but computes their position itself; list as JSON in a `String` | **Change:** a message of its own, position from one shared function | M |
| `rover_nightwatch` | Change detection with the depth camera | Perceive | Own; report as JSON in a `String`, with the photo inside as text | **Change:** own message with a `sensor_msgs/CompressedImage` | M |
| `rover_heatmap` | Map of movement from the lidar | Perceive, map | Own; `nav_msgs/OccupancyGrid` | Keep | |
| `rover_zones` | Keep-out and speed zones | Plan, control | Standard Nav2 costmap filters; own editor of the masks; request and list as JSON in a `String` | **Change:** own message with `geometry_msgs/Polygon` | M |
| `rover_explore` | Frontier exploration | Decide | Own C++ action server on Nav2. Nav2 has none, and `explore_lite` is not released for Jazzy | Keep | |
| `rover_mission` | Turns commands and events into goals | Decide | Own state machine over standard actions (`NavigateToPose`, `DockRobot`, `Spin`); following is a Nav2 behaviour tree | Keep. A behaviour tree for the whole mission would be the usual form, but it would replace the part with the most tests | L |
| `rover_schedule` | Orders at a set time | Decide | Own; sends the order as typed text. In fleets this is the job of Open-RMF, outside the robot | **Open question:** remove, or make it part of `rover_mission` | S, M |
| `rover_voice` | Speech in, commands out, speech back; spots "stop" by itself | Operator | Own nodes around sherpa-onnx and Piper; text as `String`, which is what it is | Keep | |
| `rover_arm` | Finds, picks up and puts down boxes | Perceive, plan, act | Standard: MoveIt 2, `ros2_control`, `joint_trajectory_controller`; own action server for the sequence | Keep | |
| `rover_history` | Log of missions | Record | Own SQLite file, list as JSON in a `String`. The robotics way is a recording with `rosbag2`, which can be replayed | **Open question:** replace by `rosbag2` recordings, or keep with an own message | M |
| `rover_diagnostics` | Health of sensors, nodes and computer | Monitor | `diagnostic_updater` on `/diagnostics`. Counts rates itself and has no aggregator | **Change:** `diagnostic_aggregator`, so that parts of the robot are judged, the arm included | S |
| `rover_notify` | Calls a web address when a mission ends | None | Web, not robotics | **Open question:** remove. Nothing depends on it, and it is off by default | S |
| `rover_interfaces` | Messages, services, actions | All | Own, only where no standard message fits | Keep; new messages go here | |
| `rover_bringup` | Launch files | All | Standard; `rosbridge` for the console, with a list of allowed topics | **Change:** add an RViz configuration, there is none | S |
| `rover_benchmark` | Judges the robot by the simulator's truth | Test | Own; not part of the robot | Keep | |

Across the packages:

- **Small Python nodes.** Heat map, zones, history, inventory, diagnostics, notifications and schedule are seven
  processes, each with its own DDS participant and its own copy of `/clock`. One process with one executor could hold
  them all. Cost M.
- **Tag positions are computed three times:** by `apriltag_ros` for the signs, in `rover_inventory` and in `rover_arm`.
  The arm needs its own solver, because small tags have two solutions; the inventory could use the arm's. Cost S.
- **No own node is a lifecycle node.** Nav2's are, and its lifecycle manager starts and watches them. For the C++ nodes and
  `rover_people` this would allow an orderly start on a real robot; in the simulator it changes nothing. Cost M.
