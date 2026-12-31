# Robotics architecture

How Voice Rover works as a robot: a differential-drive base with two lidars, a depth camera on a mast that a motor tilts,
wheel encoders, an IMU and an optional six-joint arm with a camera at its wrist. It maps an unknown warehouse, finds its way in it, watches out for people, and takes orders by
voice. [DESIGN.md](DESIGN.md) says why it was built this way and what was measured.

Nodes, topics, rates and frames on this page were read from the running robot (simulated, `arm:=true`, while exploring and
carrying a box; also with `map3d:=true`, a recording and a saved map), not from the source code. What is marked with ° was not
seen running yet and is read from the source. The same software runs in the large hall (`layout:=warehouse_large`, 2.3 times the
floor), where driving to places and docking passed but exploring all of it is not reliable yet ([numbers](DESIGN.md#exploration)).

## Layers

Data goes down the page from the sensors to the motors. The safety chain works beside it: it takes the sensors directly
and has the last word on every motion of the base.

```mermaid
flowchart TB
  sense["<b>Sense</b><br/>lidars, depth and colour cameras, IMU, wheel encoders, battery"]
  perceive["<b>Perceive</b><br/>signs, people, goods, changes, fallen things"]
  localise["<b>Localise and map</b><br/>EKF, SLAM, places, costmaps"]
  decide["<b>Decide</b><br/>mission, exploration, behaviour trees"]
  plan["<b>Plan</b><br/>paths for the base, trajectories for the arm"]
  control["<b>Control</b><br/>MPPI controller, docking, joint trajectory controllers"]
  act["<b>Act</b><br/>two wheels, camera head, six joints, four suction cups"]
  operator(["Operator: voice and console"])
  safety["<b>Safety</b><br/>collision monitor, stop word, command timeout"]

  sense --> perceive --> decide
  sense --> localise --> decide
  perceive --> localise
  operator --> decide --> plan --> control --> safety --> act
  localise --> plan
  sense ==> safety
  operator == "stop" ==> safety
```

The arm's trajectories do not pass the collision monitor, which only knows the base. MoveIt plans them around obstacles, and
"stop" freezes them, see [The arm](#the-arm).

| Layer | Nodes | Known technology |
|---|---|---|
| Sense | `bridge`, `ros_gz_image`, `sensor_model`, `battery`, all on the simulator's side; `scan_merger` and `depth_filter` on the robot | `sensor_msgs`, `nav_msgs/Odometry` |
| Perceive | `apriltag`, `people`, `inventory`, `nightwatch`, `lookout`, `heatmap` | AprilTag 36h11, YOLOX nano on ONNX Runtime, Kalman filter with Hungarian assignment |
| Localise and map | `gyro_bias`, `ekf_filter_node`, `slam_toolbox`, `places`, `local_costmap`, `global_costmap`, `zones`; on request `maps` and `octomap_server` | `robot_localization`, pose graph SLAM, layered costmaps, costmap filters, OctoMap |
| Decide | `mission`, `schedule`, `explorer`, `bt_navigator`, `round` | State machine, frontier exploration, BehaviorTree.CPP |
| Plan | `planner_server`, `move_group` | Theta*, Smac 2D where it finds nothing, OMPL through MoveIt 2 |
| Control | `controller_server`, `behavior_server`, `docking_server`, `velocity_smoother`, `wheel_controller`, `camera_head`, `head_controller`, `arm`, `arm_controller` | MPPI, `opennav_docking`, `ros2_control` |
| Safety | `collision_monitor`, `stop_node`, `lifecycle_manager_navigation`, and the command timeout of `wheel_controller` | Nav2 collision monitor, keyword spotting, `diff_drive_controller` |
| Operator | `teleop`°, `stt_node`, `intent_node`, `tts_node`, `rosbridge_websocket`, `lights` | Silero VAD, Parakeet, Piper, rosbridge |
| Monitor | `diagnostics`, `diagnostic_aggregator`, `history`, `blackbox`, `recorder` | `/diagnostics` and `/diagnostics_agg`, `rosbag2` |

## Where am I, and what is around me

```mermaid
flowchart LR
  imu[/"IMU"/] -- "/imu/data<br/>100 Hz" --> gyro_bias
  encoders[/"wheel encoders"/] -- "/wheel/odometry<br/>28 Hz" --> gyro_bias
  encoders -- "/wheel/odometry" --> ekf_filter_node
  gyro_bias -- "/imu/unbiased<br/>100 Hz" --> ekf_filter_node
  ekf_filter_node -. "odom → base_footprint<br/>30 Hz" .-> slam_toolbox
  lidars[/"two lidars"/] -- "10 Hz each" --> lidar["scan_merger"] -- "/scan<br/>10 Hz" --> slam_toolbox
  slam_toolbox -- "/map<br/>2 Hz" --> global_costmap
  lidar -- "/scan" --> global_costmap & local_costmap
  picture[/"depth camera"/] -- "/camera/points_raw" --> depth["depth_filter"] -- "/camera/points<br/>10 Hz" --> global_costmap & local_costmap
```

Arrows are topics, dotted ones transforms. Wheels and gyroscope give a smooth position that drifts; matching lidar scans
corrects the drift. `gyro_bias` learns the gyroscope's error while the wheels stand still. The lidars' plane is 0.26 m above the
floor, so the depth camera adds what lies lower, such as pallets. `scan_merger` makes one scan of the two lidars, and `depth_filter`
removes the robot's own body and arm from the depth picture.

Two layers of the costmaps are the project's own, in `rover_navigation`, and off by default. `FreshVoxelLayer` is Nav2's voxel
layer; with `forget_traces:=true` it also reads `/scan` and forgets the traces that walking people leave in the depth camera's
marks. `PeopleLayer`, with `predict_people:=true`, reads `/people/tracks` and makes the way ahead of walking people expensive.
Why they are off: [Distance to people](DESIGN.md#expecting-where-people-walk-faster-not-farther).

Without a saved map the robot begins on an empty one. With `map:=NAME`, `maps` runs once at the start: it searches the saved
map for the one spot that fits a single lidar scan, hands that pose and the pose graph to `slam_toolbox`
(`/slam_toolbox/deserialize_map`), clears the places learned so far (`/places/reset`) and stores the saved ones (`/places/save`). If
two spots fit about equally well, it asks for a rough position instead of guessing. With `map3d:=true`, `octomap_server` builds a
map of 10 cm voxels from `/camera/points` for the console. Nothing drives by it.

## From a goal to the wheels

```mermaid
flowchart TB
  goal(["navigate_to_pose"]) ==> bt_navigator
  bt_navigator == "compute_path_to_pose" ==> planner_server
  bt_navigator == "follow_path" ==> controller_server
  bt_navigator == "spin, backup, wait" ==> behavior_server
  global_costmap --- planner_server
  local_costmap --- controller_server
  controller_server & behavior_server & docking_server -- "/cmd_vel_nav" --> velocity_smoother
  velocity_smoother -- "/cmd_vel_smoothed" --> collision_monitor
  collision_monitor -- "/cmd_vel" --> command_stamper
  command_stamper -- "/wheel_controller/cmd_vel" --> wheel_controller["wheel_controller<br/>stops 0.5 s after the last command"]
  wheel_controller == "ros2_control" ==> wheels[/"wheels"/]
```

Thick arrows are actions. Lines without an arrow: the costmap lives inside the server. Two behaviour trees in
`rover_navigation/behavior_trees`: `navigate.xml` for normal goals is Nav2's default tree, except that it asks the planner again
when something briefly occupies the place where the robot stands; `follow.xml` follows a person.

## Perceiving and deciding

One mission is a behaviour tree instead of the state machine: the inspection round of `rover_round`, started on
`/round/request`. It and `mission` never drive against each other: an order, or the mission setting off by itself, ends
the round.

```mermaid
flowchart LR
  camera[/"colour camera"/]
  depth[/"depth camera"/]
  lidar["scan_merger"]
  battery[/"battery"/]
  mic(["operator"])

  camera -- "/camera/image_raw, 10 Hz" --> apriltag & people
  depth -- "/camera/points, 10 Hz" --> people
  lidar -- "/scan, 10 Hz" --> people & heatmap
  apriltag -- "/detections, 10 Hz<br/>and a transform per tag" --> places
  apriltag -- "/detections" --> inventory
  people -- "/people/tracks, 5 Hz" --> mission
  places -- "/places" --> mission & explorer
  places -- "/charging_dock" --> mission
  places -- "/detected_dock_pose" --> docking_server
  battery -- "/battery_state, 2 Hz" --> mission & docking_server
  mic -- "/voice/audio_in" --> stt_node & stop_node
  stt_node -- "/voice/transcript" --> intent_node
  intent_node & stop_node -- "/voice/command" --> mission
  mission == "navigate_to_pose, spin" ==> nav2["Nav2"]
  mission == "explore" ==> explorer
  mission == "dock_robot, undock_robot" ==> docking_server
  mission == "arm/handle" ==> arm
  explorer & docking_server == "navigate_to_pose" ==> nav2
  mission -- "/goal_update, while following" --> nav2
  mission -- "/voice/say" --> tts_node
```

Thick arrows are actions. Not drawn: `nightwatch` takes the compressed image, the depth points, the places and the people to
compare two visits to a place. `lookout` takes the same four and compares the floor with what it saw of it earlier in the run; the
robot's pose at that moment comes with `/people/tracks`, so it needs `people`. `inventory`, `schedule`, `zones`, `nightwatch` and
`lookout` also speak through `/voice/say`; `schedule` sends its orders to `intent_node`; `zones` publishes the masks for the
costmap filters of both costmaps.

With `language:=de`° the voice nodes take and give German: `intent_node` puts the sentence into the English words its parser
knows, `tts_node` translates the answers and publishes what it says on `/voice/spoken`. Everything else stays in English. `stop_node`
does not change.

`mission` is a state machine without ROS inside (events in, effects out). It owns every goal: whatever drives the
robot was started by it, directly or through the explorer and the docking server, so one place can end it.

## The safety chain

```mermaid
flowchart TB
  sources["controller_server<br/>behavior_server<br/>docking_server<br/>arm (last metres to the table)"]
  sources -- "/cmd_vel_nav" --> velocity_smoother
  velocity_smoother -- "/cmd_vel_smoothed" --> collision_monitor
  collision_monitor -- "/cmd_vel" --> command_stamper
  command_stamper -- "/wheel_controller/cmd_vel" --> wheel_controller["wheel_controller<br/>stops 0.5 s after the last command"]
  wheel_controller == "ros2_control" ==> wheels[/"wheels"/]
  lidar["two lidars<br/>scan_merger"] == "/scan" ==> collision_monitor
  depth["depth camera<br/>depth_filter"] == "/camera/points" ==> collision_monitor
  mic(["&quot;stop&quot;"]) == "/voice/audio_in" ==> stop_node
  stop_node == "/voice/command" ==> mission
  stop_node == "/voice/command" ==> arm
  mission -. "cancels every goal" .-> sources
  arm -. "ends the trajectory" .-> joints[/"arm joints"/]
  lifecycle_manager_navigation -. "heartbeat" .-> collision_monitor
```

1. **Nothing reaches the wheels past the collision monitor.** It is the only publisher of `/cmd_vel`. It reads the lidars and the
   depth camera itself, without map, costmap or planner in between. It slows the robot so that it stays one second from
   touching anything, holds it at 0.15 m/s while something is close enough beside or in front of it to be a person within
   25 cm, and stops forward motion when something is within 18 cm of the front. If a lidar or the depth camera falls silent for
   more than a second, it lets no motion through.
2. **"Stop" has its own way in.** `stop_node` listens to the microphone in a process of its own and does not wait for the
   speech recogniser. The mission then cancels every goal; the arm hears the same message and stops its trajectory by
   itself.
3. **The wheels stop when the commands end.** `wheel_controller` brakes them half a simulated second after the last command, as
   the motor controller of a real robot does. It runs in the control loop of the motors, not in a node of its own, so a stall among the
   ROS nodes does not hold it up. `command_stamper` only adds a header and repeats nothing: when it dies, the commands end as well.
4. **Nav2 is watched twice.** `lifecycle_manager_navigation` hears a heartbeat from each server and shuts Nav2 down when one is missing
   for four seconds. It then waits for an answer of the dead server and goes on reporting that all is well, so `diagnostics` asks every
   server for its state itself. When one is dead or shut down, `/diagnostics` names it, and `mission` ends the task, says that
   navigation has failed and refuses orders to drive until it works again. This takes about five seconds, which is why the third point
   exists.

`ros2 run rover_benchmark link_check` kills one of the three programs between planner and wheels while the robot drives at about
0.5 m/s, and measures how far it rolls. It passes if the robot stands within a metre without touching anything.

| Killed | Without a command timeout (1 run each) | With it: runs passed | Rolled | Still after |
| --- | --- | --- | --- | --- |
| `controller_server` | stopped after 0.64 m, by the timeout of `velocity_smoother` | 3 of 3 | 0.50 to 0.59 m | 1.3 to 1.4 s, in one run a last twitch after 3.7 s |
| `velocity_smoother` | drove on for the 10 s watched, 5.3 m | 3 of 3 | 0.26 to 0.30 m | 0.7 to 0.8 s |
| `collision_monitor` | drove 3.1 m, into a pallet at 0.49 m/s | 6 of 6 | 0.28 to 0.35 m | 0.7 to 0.8 s |

Times are simulated seconds. The robot also says that its navigation has failed. For that half second after the
collision monitor dies nothing looks ahead, so a robot that is already close to something can still touch it. An earlier
watchdog, a ROS node, failed one run of six: several nodes received nothing for a while, the stop came 1.6 s after the
kill, and the robot touched a stack of cartons.

Nav2 does not come back by itself: it has to be started again.

This is not a certified safety system. A robot among real people would need an emergency stop in hardware and a safety
lidar that cuts the motor power without any of this software.

## The border between robot and simulator

Everything above these topics is the robot's software and does not know that it is simulated. Everything below is
`rover_gazebo` and would be replaced by drivers.

| Crosses the border | Type | In the simulator | On a real robot |
|---|---|---|---|
| `/lidar_front/scan`, `/lidar_rear/scan` | `sensor_msgs/LaserScan` | Gazebo's lidars, `bridge` | Drivers of the two lidars |
| `/camera/image_raw`, `/camera/camera_info`, `/camera/points_raw`, `/wrist_camera/*` | `sensor_msgs/Image`, `CameraInfo`, `PointCloud2` | Gazebo's cameras, `ros_gz_image`, `bridge` | Drivers of the cameras, calibrated |
| `/imu/data` | `sensor_msgs/Imu` | `sensor_model`: noise and bias, no orientation | Driver of the IMU |
| `/wheel/odometry` | `nav_msgs/Odometry` | `wheel_controller`, then `sensor_model`: wrong wheel size, noise | `wheel_controller` |
| `/battery_state` | `sensor_msgs/BatteryState` | `battery` | Battery monitor |
| `/lights/strips`, `/lights/headlamps` | `std_msgs/ColorRGBA` | `lamps` colours the model | Driver of the LED strips |
| Wheels, camera head and arm joints: commands, positions, speeds | `ros2_control` hardware interface | `gz_ros2_control` | Hardware interface of motor controller and arm |
| `/clock` | `rosgraph_msgs/Clock` | `clock`, a `topic_tools` node behind `bridge` | Not needed, `use_sim_time:=false` |

With the arm, `box_placer` stands beside the simulator like somebody at the table: it moves boxes when the console asks for it
(`/sim/place_box`, `/sim/boxes`). A test fails if a program of the robot listens to these topics.

The true position of the robot stays below the border. It is bridged for the benchmarks only, and a test fails if
anything that drives the robot subscribes to it.

## Frames

```mermaid
flowchart TB
  map -- "slam_toolbox" --> odom
  odom -- "ekf_filter_node, 30 Hz" --> base_footprint
  base_footprint -- fixed --> base_link
  base_link -- fixed --> lidar_link & lidars["lidar_front_link<br/>lidar_rear_link"] & imu_link & mast_link & cargo_deck & casters["four casters"] & lamps["five lamps"]
  mast_link -- "camera_tilt_joint" --> camera_head_link -- fixed --> camera_link
  base_link -- "wheel encoders" --> wheels["left_wheel_link<br/>right_wheel_link"]
  camera_link -- fixed --> camera_optical_frame
  camera_optical_frame -- "apriltag, while in view" --> tags["tag36h11:&lt;id&gt;"]
  base_link -- fixed --> arm_column
  arm_column --> arm_shoulder_link --> arm_upper_link --> arm_forearm_link --> arm_roll_link --> arm_wrist_link --> arm_tool_link
  arm_tool_link -- fixed --> arm_tcp & wrist_camera_link
```

Names and axes follow REP 103 and REP 105. `odom` is smooth but drifts: the controller, the docking server and the arm
work in it. `map` is corrected by SLAM and may jump: places, people and plans are kept in it. `robot_state_publisher` turns the
robot's model and `/joint_states` into everything below `base_link`. The simulator publishes no transforms.

## The arm

```mermaid
flowchart TB
  camera[/"colour camera"/] -- "/camera/image_raw" --> apriltag
  apriltag -- "/detections<br/>the table's sign" --> arm
  camera -- "/camera/image_raw<br/>boxes, only while looking" --> arm
  depth[/"depth camera"/] -- "/camera/points<br/>how far is the box, is the spot free?" --> arm
  mission == "arm/handle" ==> arm
  arm == "check_state_validity<br/>plan_kinematic_path" ==> move_group
  arm == "apply_planning_scene<br/>table, boxes, floor" ==> move_group
  arm == "follow_joint_trajectory" ==> arm_controller
  arm -- "/suction/valve" --> cups[/"four suction cups"/] -- "/suction/vacuum" --> arm
  arm_controller --> hardware["gz_ros2_control, 100 Hz"] --> joints[/"six joints"/]
  joints --> joint_state_broadcaster -- "/joint_states" --> arm & move_group
  arm -- "/cmd_vel_nav<br/>last metres" --> velocity_smoother
```

`arm` is an action server for one box: look, drive up, pick, put down. MoveIt only checks and plans. `arm` sends the trajectory to
the controller itself, so that "stop" does not have to pass through MoveIt. Whether the box is held is read from the
vacuum in the cups. Where a box goes in a pile is worked out by `rover_stacking`, a library without ROS.

## Two robots

`make fleet` runs everything above twice, each robot in its own namespace, with three nodes that connect them. Read from the
running fleet.

```mermaid
flowchart LR
  mic(["operator"]) -- "/voice/transcript<br/>/voice/text_in" --> dispatcher
  dispatcher -- "/robot_1/voice/command" --> m1["robot_1: mission"]
  dispatcher -- "/robot_2/voice/command" --> m2["robot_2: mission"]
  dispatcher == "compute_path_to_pose:<br/>who is nearer?" ==> planners["both planner_servers"]
  stop_node == "/voice/command: stop" ==> m1 & m2
  n1["robot_1: neighbours"] -- "place_on_map, 5 Hz" --> n2["robot_2: neighbours"]
  n2 -- "place_on_map, 5 Hz" --> n1
  n1 & n2 -- "masks, points" --> own["own costmaps and<br/>collision monitor"]
  n1 & n2 -- "place_on_map" --> traffic
  traffic -- "traffic/wait_for" --> m1 & m2
  traffic -- "traffic/closed_mask" --> planners
```

`traffic` also reads each robot's `plan` and `mission/status`, and the map of robot one. Why it is built this way:
[DESIGN.md](DESIGN.md#several-robots).

## Packages

| Package | Layer | Job | In | Out | Built on |
|---|---|---|---|---|---|
| `rover_description` | Sense, act | Model of the robot: shape, masses, sensors, joints | | `/robot_description` | URDF, xacro, `ros2_control` |
| `rover_base` | Control | Turns the wheels as fast as commanded, stops them without commands, odometry from their encoders | `/cmd_vel` | `/wheel/odometry`, `/joint_states` | `ros2_control`, `diff_drive_controller` |
| `rover_sensors` | Sense, act | One scan of two lidars, depth points without the robot itself, tilts the camera | `/lidar_front/scan`, `/lidar_rear/scan`, `/camera/points_raw`, `/joint_states`, `/camera_head/look` | `/scan`, `/camera/points`, `/camera_head/state` | `ros2_control` |
| `rover_gazebo` | Simulator | World, people, sensor errors, battery | Motor commands through `ros2_control` | See [the border](#the-border-between-robot-and-simulator) | Gazebo Harmonic, `ros_gz_bridge` |
| `rover_navigation` | Localise, plan, control, safety | Where am I, which way, how fast, is it safe | `/scan`, `/camera/points`, `/imu/data`, `/wheel/odometry`, `navigate_to_pose` | `/map`, `/tf`, `/odometry/filtered`, `/plan`, `/cmd_vel` | `robot_localization`, `slam_toolbox`, Nav2, `opennav_docking`; own gyroscope bias filter (C++) |
| `rover_people` | Perceive | Finds people and tracks their motion | `/camera/image_raw`, `/camera/points`, `/scan` | `/people/detections`, `/people/tracks` | YOLOX nano, ONNX Runtime, `vision_msgs` |
| `rover_places` | Perceive, map | Turns signs into named places and the charging dock | `/detections`, tag transforms, `/map` | `/places`, `/charging_dock`, `/detected_dock_pose` | `apriltag_ros` |
| `rover_inventory` | Perceive, map | Where which goods stand, and where to stand to see them | `/detections`, tag transforms, `/places`, `/mission/status` | `/inventory/list`, `/inventory/goods`, `/voice/say` | `apriltag_ros` |
| `rover_nightwatch` | Perceive | What has changed at a place since the last visit | `/camera/image_raw/compressed`, `/camera/points`, `/people/tracks`, `/places` | `/night_patrol/report` | Depth comparison with NumPy |
| `rover_lookout` | Perceive | What lies on floor that was empty before | `/camera/image_raw/compressed`, `/camera/points`, `/people/tracks`, `/places` | `/lookout/report` | Floor grid with NumPy |
| `rover_geometry` | Perceive | Shared library: pose of the camera, points of the depth camera | | | NumPy |
| `rover_heatmap` | Perceive, map | Where the robot was and where things move | `/scan` | `/heatmap/robot`, `/heatmap/moving` | `nav_msgs/OccupancyGrid` |
| `rover_confidence` | Localisation monitor | How well the lidar fits the map; slower when it does not | `/scan`, `/map`, `/people/tracks` | `/localization/confidence`, `/speed_limit`, `/diagnostics` | Own scan fit |
| `rover_calibration`° | Calibration | Measures the wheel odometry's errors against the lidar | `/wheel/odometry`, `/scan` | `/cmd_vel_nav`, a report file | UMBmark, own point-to-line ICP with NumPy |
| `rover_order` | Task planning | Stops of a trip in the shortest order | `/voice/command`, `/places`, `/people/tracks`, `compute_path_to_pose` | `/voice/command`, `/voice/say` | Nav2 planner |
| `rover_bumper` | Safety | Stops and backs off when told to drive and the lidar picture stands still | `/scan`, `/cmd_vel`, `/people/tracks` | `/voice/command` (stop), `/cmd_vel_nav`, `/zones/request` | Keep-out filter of Nav2 |
| `rover_maps` | Localise and map | Saves the map with its places, finds the robot on a saved one, compares two | `/map`, `/places`, `/scan` | A folder per map; pose and pose graph for `slam_toolbox`; `/places/reset` | `slam_toolbox` serialisation, own scan matching with NumPy and OpenCV |
| `rover_zones` | Map | Keep-out and slow zones | `/zones/request` | Filter masks | Nav2 costmap filters |
| `rover_explore` | Decide | Explores until everything is mapped or a sign is found | `/map`, `/global_costmap/costmap`, `/places` | `explore` action, goals to Nav2 | Own frontier search (C++) |
| `rover_fleet` | Decide | Two robots: who gets an order, who goes first in a narrow aisle, how they keep apart, and one saved map after they explored together | `/voice/transcript`, each robot's `place_on_map`, `plan`, `mission/status`, `map`, `places` | `voice/command`, `traffic/*`, `neighbours/*`, `/fleet/saved_map`, `/fleet/ready` | Nav2 costmap filters, `compute_path_to_pose` |
| `rover_fleet_map` | Understand | One map from the maps of several robots, live and to keep, and what the others have read and aim at | each robot's `map`, `places`, `explore/share` | `/fleet/map`; for each robot `fleet/map`, `fleet/others`, `fleet/offset` | Own matching of walls and signs (C++), Karto for the pose graphs |
| `rover_mission` | Decide | Turns orders and events into goals | `/voice/command`, `/places`, `/people/tracks`, `/battery_state`, `/arm/state`, `/diagnostics` | Goals, `/mission/status`, `/voice/say` | Own state machine |
| `rover_round` | Decide | The inspection round, one mission as a behaviour tree (`trees/round.xml`); any spoken order to move or stop calls it off | `/round/request`, `/places`, `/mission/status`, `/voice/command` | Goals to Nav2 (`navigate_to_pose`), `/voice/say` | BehaviorTree.CPP 4 |
| `rover_teleop`° | Operator, control | Manual driving: limits a held key's wish and ends what the robot was doing | `/teleop/wish`, `/voice/command` | `/cmd_vel_teleop` to the `assisted_teleop` behaviour, `/voice/command` (stop) | Nav2 `AssistedTeleop` |
| `rover_schedule` | Decide | Orders at a set time | `/voice/command` | `/voice/text_in` | |
| `rover_arm` | Perceive, plan, control | Finds, picks up and puts down boxes | `arm/handle`, `/detections`, `/camera/image_raw`, `/camera/points`, `/wrist_camera/image_raw`, `/joint_states` | Trajectories, `/camera_head/look`, `/arm/state`, `/arm/view` for people to watch | MoveIt 2, `ros2_control`, OpenCV |
| `rover_stacking` | Plan | Shared library: which box goes where in a pile, in which order, and which slots are taken | | | NumPy |
| `rover_suction` | Simulator | Suction cups: seal, vacuum, and what they can hold | `/sim/suction/valve` | `/sim/suction/vacuum` | Gazebo system plugin (C++) |
| `rover_voice` | Operator, safety | Speech to commands, answers to speech, the stop word | `/voice/audio_in`, `/voice/say` | `/voice/command`, `/voice/audio_out` | sherpa-onnx, Piper |
| `rover_lights` | Operator | Shows people nearby what the robot is doing | `/mission/status` | `/lights/strips`, `/lights/headlamps` | |
| `rover_history` | Monitor | Log of orders and missions | `/voice/command`, `/mission/status`, `/odometry/filtered` | `/history/list` | SQLite |
| `rover_replay` | Monitor | Records a run on request, for the console or any ROS tool | `/record/request`, 12 recorded topics | `/record/status`, `.mcap` files | `rosbag2`, MCAP |
| `rover_blackbox` | Monitor | Keeps the last minute, saves it on a contact, failure or stop | `/scan`, `/imu/data`, `/cmd_vel`, `/mission/status`, `/voice/command` | `.mcap` files | `rosbag2` snapshot mode, RViz |
| `rover_report`° | Monitor | A report of a recorded run, run by hand | An `.mcap` recording | `report.html`, `summary.png` | `rosbag2` |
| `rover_diagnostics` | Monitor | Sensor rates, missing nodes, state of Nav2 and of the controllers, load; judged by part of the robot | Every sensor topic, `get_state` of Nav2's servers, `/diagnostics` of `controller_manager` | `/diagnostics`, `/diagnostics_agg` | `diagnostic_updater`, `diagnostic_aggregator` |
| `rover_engineering` | Monitor | Packs what the robot perceives and considers for the engineering view; listens only while somebody watches | `/trajectories`, `/cmd_vel_nav`, `/cmd_vel`, rates of the sensors, the costmap and the tracks | `/engineering/view`, switches `FollowPath.visualize` | Nav2 MPPI trajectory visualiser |
| `rover_interfaces` | All | Messages, services and actions with no standard form | | | |
| `rover_bringup` | All | Starts everything; the 3D map on request | | | ROS 2 launch, `octomap_server` |
| `rover_benchmark` | Test | Judges the robot by the simulator's truth | `/ground_truth/odom` | Reports | |
| `rover_rviz` | Operator | RViz for developers, on request: `rviz:=true` or `make rviz` | `/people/tracks`, `/places`, `/inventory/list`, `/mission/status`, `/display_planned_path` | `/rviz/people`, `/rviz/places`, `/rviz/goods`, `/rviz/arm_plan` | `rviz2` |
| `console/` | Operator | Map, camera, push to talk | Listed topics through `rosbridge` | `/voice/audio_in`, `/voice/text_in`, `/zones/request`, `/record/request` | React |

## Rates

To keep the CPU load down, the simulator's clock reaches the nodes at 50 Hz (`topic_tools drop` passes one message in
five of `/sim/clock`) and the wheel joints are sent at 25 Hz, or at 100 with the arm. Nodes that only watch use rclpy's `EventsExecutor`.

Messages per simulated second. The sensors keep simulated time. Nav2's loops keep wall time, and this run was at 0.52 of real
time, so they came about twice as often per simulated second as they are set.

| Topic | Set | Measured |
|---|---|---|
| `/imu/data`, `/imu/unbiased` | 100 Hz | 100, 100 |
| `/wheel/odometry` | 30 Hz | 28 |
| `/odometry/filtered` | 30 Hz | 30 |
| `/scan` | 10 Hz | 10 |
| `/camera/image_raw`, `/camera/points` | 10 Hz | 10, 10 |
| `/detections` | every image | 10 |
| `/people/tracks` | 5 Hz | 5 |
| `/battery_state` | 2 Hz | 2 |
| `/map` | at most once a second, wall time | 1.9 |
| Local costmap, updates | 5 Hz, wall time | 9.6 |
| `/plan`, while exploring | 1 Hz, wall time | 1.8 |
| `/cmd_vel_nav` | 15 Hz, wall time | 29 |
| `/cmd_vel_smoothed` | 20 Hz, wall time | 38 |
