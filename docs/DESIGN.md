# Design

Voice Rover is a simulated warehouse robot that starts with no map. It builds one from its own
sensors, learns where places are by reading the signs it drives past, and obeys spoken commands such as
"go to area A" while steering around shelves, clutter and people.

## Ground rules

1. **Sensors only.** Nothing that drives the robot may read simulator ground truth: no pose from
   Gazebo, no pre-made map, no coordinates for the named areas. Ground truth is bridged only when
   `ground_truth:=true`, and only the benchmark package may subscribe to it. A test enforces this.
2. **Offline.** Speech recognition, speech synthesis and navigation run locally. No cloud, no keys.
3. **Measured claims only.** Every number in the README comes from a script in this repository.
4. **One command to run.** Docker is the only requirement on the host.

## Stack

| Concern | Choice | Why |
|---|---|---|
| Middleware | ROS 2 Jazzy (LTS), Ubuntu 24.04 | Current long-term release with full Nav2 support |
| Transport between programs | Fast DDS, shared memory only (`docker/fastdds.xml`) | Over UDP, camera images exceed the socket buffer of a stock Linux host and are silently dropped |
| Simulator | Gazebo Harmonic, Ogre 2 with PBR materials | The officially paired simulator; realistic light and sensors |
| State estimation | `robot_localization` EKF, wheel odometry + IMU | Smooth `odom` frame that survives wheel slip |
| SLAM | `slam_toolbox`, online async | Pose graph with loop closure |
| Navigation | Nav2: Theta* planner (Smac 2D as fallback, and to come near a blocked goal), MPPI controller, voxel layer, collision monitor, velocity smoother | What production robots use |
| Charging | `opennav_docking`, the Nav2 docking server | Staging, final approach on the detected sign, retries |
| Exploration | Own C++ frontier explorer | Maps an unknown building without help |
| Place learning | Own C++ node over `apriltag_ros` | Names come from signs the camera sees |
| Seeing people | YOLOX nano on ONNX Runtime (Apache-2.0, code and weights), own Kalman tracker | The whole node takes 0.30 of a CPU core at 5 Hz (measured, see People); no GPU, no AGPL |
| Wheels | `ros2_control` with `diff_drive_controller` | The usual ROS 2 way to motors; on a real robot only the hardware plugin changes |
| Arm (optional) | `ros2_control` in Gazebo, MoveIt 2 for collisions and planning, own Python node | Planned around table, floor and robot; "stop" does not pass through MoveIt |
| Speech to text | Silero VAD, NVIDIA Parakeet TDT 0.6b through sherpa-onnx | Runs offline on a CPU |
| Text to speech | Piper | Natural voice, offline |
| Operator console | React, TypeScript, Vite over `rosbridge` | Push to talk, live map and camera in a browser |

## Packages

How they work together as a robot, with diagrams of nodes, topics and frames: [ARCHITECTURE.md](ARCHITECTURE.md).

| Path | Language | Responsibility |
|---|---|---|
| `src/rover_interfaces` | IDL | Messages, services, actions |
| `src/rover_description` | xacro | Robot model and sensors |
| `src/rover_sensors` | C++ | One `/scan` of two lidars, depth without the robot itself, the motor of the camera head |
| `src/rover_base` | YAML, C++ | The wheels: controller configuration, from `/cmd_vel` to the motors |
| `src/rover_gazebo` | SDF, Python | Warehouse world, people, battery and charger, bridge |
| `src/rover_navigation` | YAML, Python | EKF, SLAM, Nav2 and docking configuration |
| `src/rover_explore` | C++ | Frontier exploration action server |
| `src/rover_places` | C++ | Place registry and charging dock pose built from tag sightings |
| `src/rover_people` | Python | Finds people with a neural network, places them on the map and tracks them |
| `src/rover_voice` | Python | VAD, speech to text, intent parsing, text to speech |
| `src/rover_mission` | Python | Turns commands and a low battery into Nav2, docking, exploration and arm goals |
| `src/rover_arm` | Python | Optional arm: finds a box with the camera, picks it up, puts it down |
| `src/rover_stacking` | Python | Plans straight piles of boxes and recognises how far one is built; no ROS |
| `src/rover_suction` | C++ | Gazebo plugin: suction cups that seal, pull and let go like real ones |
| `src/rover_heatmap` | Python | Where the robot has been and where the lidar saw something move |
| `src/rover_rviz` | Python | RViz set up for this robot |
| `src/rover_zones` | Python | Keep-out and slow zones drawn in the console, as Nav2 filter masks |
| `src/rover_history` | Python | Keeps commands and missions in SQLite |
| `src/rover_inventory` | Python | Remembers where labelled goods were seen and answers "where is the ...?" |
| `src/rover_diagnostics` | Python | Sensor rates, missing nodes and load of the computer on `/diagnostics` |
| `src/rover_fleet` | Python | Two robots: launch, dispatcher, right of way in narrow aisles, distance to each other |
| `src/rover_engineering` | Python | What the robot perceives and considers, packed for the engineering view |
| `src/rover_bringup` | Python | Top-level launch files |
| `src/rover_benchmark` | Python | Measures SLAM, navigation and voice |
| `console/` | TypeScript | Operator console |

## Against usual ROS 2 practice

What the packages do is in [ARCHITECTURE.md](ARCHITECTURE.md); this is how they compare. "Standard" means that a known ROS 2 package does the work and this
repository only configures it. Cost: **S** is one package and its tests, **M** several packages or the console and one
run in the simulator, **L** a change after which navigation has to be measured again.

| Package | Robotics job | Layer | Standard or home-made | Verdict | Cost |
|---|---|---|---|---|---|
| `rover_description` | Robot model (URDF, `ros2_control` for wheels and arm) | Robot hardware | Standard | Keep | |
| `rover_base` | Drives the wheels, odometry from their encoders | Control | Standard: `diff_drive_controller`. Own: `command_stamper`, which adds the header the controller asks for, 1 small C++ node | Keep | |
| `rover_gazebo` | Stands in for motors, sensors, battery and charger | Simulator | Standard bridge; own models of sensor error and battery, as Gazebo has none that fit | Keep | |
| `rover_navigation` | State estimation, SLAM, planning, control, collision avoidance, docking | Localise, plan, control, safety | Standard: `robot_localization`, `slam_toolbox`, Nav2, `opennav_docking`. Own: gyroscope bias at standstill, 1 small C++ node. `imu_complementary_filter` also estimates a bias, but does not look at the wheels to know that the robot stands | Keep | |
| `rover_people` | Finds and tracks people | Perceive | Own node around a YOLOX network and a Kalman filter; boxes as `vision_msgs`, tracks as an own message, because `vision_msgs` has no velocity | Keep | |
| `rover_places` | Landmarks: signs become named poses, the dock included | Perceive, map | `apriltag_ros` reads the tags and estimates their pose; own C++ registry | Keep | |
| `rover_inventory` | Semantic map of labelled goods | Perceive, map | Reads the tags of `apriltag_ros` but computes their position itself; list as `InventoryItemArray` | **Change:** position from one shared function | S |
| `rover_nightwatch` | Change detection with the depth camera | Perceive | Own; report as `PlaceVisitArray` with a `sensor_msgs/CompressedImage` for each place | Keep | |
| `rover_lookout` | Finds things that have fallen onto the floor | Perceive | Own; report as `FallenThing` with a `sensor_msgs/CompressedImage`. Takes the robot's pose from `/people/tracks` and not from TF, so it stops when people detection does | Keep | |
| `rover_geometry` | Camera pose and points for two nodes | Perceive | Own, 40 lines. `tf2_ros` and `sensor_msgs_py` do the same; neither node keeps a TF buffer, because the pose comes with `/people/tracks` | Keep | |
| `rover_heatmap` | Map of movement from the lidar | Perceive, map | Own; `nav_msgs/OccupancyGrid` | Keep | |
| `rover_maps` | Saved maps, and finding the robot on one | Localise and map | `slam_toolbox` writes and reads the pose graph. It needs a starting pose, so the search for it is own; `nav2_amcl` could search too, but only by driving around | Keep | |
| `rover_zones` | Keep-out and speed zones | Plan, control | Standard Nav2 costmap filters; own editor of the masks; request and list as `ZoneRequest` and `ZoneArray`, two corners for each zone, because only rectangles can be drawn | Keep | |
| `rover_explore` | Frontier exploration | Decide | Own C++ action server on Nav2. Nav2 has none, and `explore_lite` is not released for Jazzy | Keep | |
| `rover_mission` | Turns commands and events into goals | Decide | Own state machine over standard actions (`NavigateToPose`, `DockRobot`, `Spin`); following is a Nav2 behaviour tree | Keep. A behaviour tree for the whole mission would be the usual form, but it would replace the part with the most tests | L |
| `rover_schedule` | Orders at a set time | Decide | Own; sends the order as typed text. In fleets this is the job of Open-RMF, outside the robot | Keep; later as part of the mission layer | M |
| `rover_voice` | Speech in, commands out, speech back; spots "stop" by itself | Operator | Own nodes around sherpa-onnx and Piper; text as `String`, which is what it is | Keep | |
| `rover_lights` | Status lamps for people nearby | Operator | Own; `std_msgs/ColorRGBA` to the driver of the lamps, the simulated one in `rover_gazebo` | Keep | |
| `rover_arm` | Finds, picks up and puts down boxes | Perceive, plan, act | Standard: MoveIt 2, `ros2_control`, `joint_trajectory_controller`; own action server for the sequence | Keep | |
| `rover_history` | Log of missions | Record | Own SQLite file, list as JSON in a `String`. The robotics way is a recording with `rosbag2`, which `rover_replay` now makes | Keep the page | |
| `rover_replay` | Records a run, shown again in the console | Monitor | Standard: `ros2 bag record` with MCAP, started by a small node of its own | Keep. **Add** the last minute before a contact, a stop or a failed mission (`rosbag2` has a snapshot mode for this) | M |
| `rover_diagnostics` | Health of sensors, nodes and computer | Monitor | `diagnostic_updater` on `/diagnostics`, sorted by part of the robot with `diagnostic_aggregator`. Counts rates itself, without unpacking the messages | Keep | |
| `rover_engineering` | Feeds the engineering view of the console | Monitor | Own; packs what Nav2, the sensors and the tracker publish anyway, because about 800 markers per control step would be a lot of JSON for `rosbridge`. In RViz or Foxglove none of it is needed | Keep | |
| `rover_interfaces` | Messages, services, actions | All | Own, only where no standard message fits | Keep; new messages go here | |
| `rover_bringup` | Launch files | All | Standard; `rosbridge` for the console, with a list of allowed topics; `octomap_server` for the 3D map | Keep | |
| `rover_rviz` | What the robot knows, for developers | Operator | Standard: RViz with one configuration. Own: a node that draws people, places, goods and the arm's plan as markers, because RViz shows only standard messages and MoveIt's display draws its plan at the origin of the map. It runs only beside RViz | Keep | |
| `rover_benchmark` | Judges the robot by the simulator's truth | Test | Own; not part of the robot | Keep | |

Across the packages:

- **Small Python nodes.** Heat map, zones, history, inventory, diagnostics, schedule and the recorder are seven
  processes, each with its own DDS participant and its own copy of `/clock`. One process with one executor could hold
  them all. Cost M.
- **Tag positions are computed three times:** by `apriltag_ros` for the signs, in `rover_inventory` and in `rover_arm`.
  The arm's solver also takes the upright one of the two poses that fit a tag; the inventory could use it. Cost S.
- **No own node is a lifecycle node.** Nav2's are, and its lifecycle manager starts and watches them. For the C++ nodes and
  `rover_people` this would allow an orderly start on a real robot; in the simulator it changes nothing. Cost M.

## Transport

All programs run in one container and talk through shared memory (`docker/fastdds.xml`). A 1024x640 image
is 2 MB and a depth cloud 1.2 MB, while the socket buffer of a stock Linux host holds 0.2 MB: over UDP most of it was
dropped without any error, and the robot drove blind. Measured in simulation over 40 simulated seconds, messages
per simulated second that reached a reader, camera at 10 Hz:

| | images at the sign detector | depth clouds | lidar | datagrams dropped |
|---|---|---|---|---|
| CycloneDDS over UDP, 0.2 MB buffer | 0 | 3.6 | 10 | 27,635 |
| Fast DDS, shared memory | 10 | 10 | 10 | none, no UDP |

- Messages travel in pieces of 64 kB. With room for a whole image in one message, black images arrived
  and grey ones did not. `test_apriltag_pipeline` fails with that setting.
- Every program takes 8 MB of `/dev/shm`, the whole robot 200 to 270 MB, with the arm
  and the features of `FEATURES.md` 305 MB, with the console and two film cameras on top 488 MB. Docker's default is 64 MB, so
  `compose.yaml` asks for 1 GB; a container started by hand needs `--shm-size 1g`. With too little,
  programs stop at the start with "failed to create participant".
- Two limits of Fast DDS show with many programs, both without a word in any log. A program gets one of 100 ports or hears
  nobody: enough for two robots, not for four, which need `mutation_tries` of 400. And all announce themselves in one common queue: a program that has not read for
  `healthy_check_timeout_ms` makes the others delete it, and those left on different copies never hear each other. The time
  stays at the default of 1 s, see "The description that got lost" below. Two robots start 66 programs, four 126. For four, 1 s is too
  short: of 130 programs started at once, a new one heard 9 and 3 within 25 s, and all 130 with 2, 3 or 10 s.
- A Python node that runs on several threads must subscribe without rclpy's default event handlers, as
  `rover_arm` does. Under Fast DDS they wake the executor without pause until a waiting message is
  taken. Measured with a small node at 50 messages per second: 0.42 instead of 0.06 of a core, and a
  callback up to 49 ms late instead of 1.4. Nodes on one thread, like the mission, are not affected.
- Messages cost CPU time by their number, not by their size: a Python node spends about 0.4 ms on each.
  So `/clock` runs at 50 Hz instead of Gazebo's 250 (`topic_tools drop` in `sim.launch.py`), and the
  wheel joints at 25 without the arm. Nodes that only watch use rclpy's `EventsExecutor`, which more than halves the cost. It is
  marked experimental: the mission, the stop word and the arm stay on the default executor.
- The benchmarks count what reaches the detector and the depth readers, and fail with "THE ROBOT IS BLIND" below half.

## Frames

`map -> odom` from slam_toolbox, `odom -> base_footprint` from the EKF, everything below from
`robot_state_publisher`. The simulator publishes no TF for the robot.

The racks are identical and 3 m apart, so a scan taken in one aisle also fits the next. Loop closure
therefore searches only 1.25 m around the current estimate, less than half that distance.

## Robot

A mobile manipulator with an arm at the front, a camera on a mast, a lidar at each of two corners and a cargo deck behind the arm.
It replaced a robot with the arm on a column in its middle and the camera 0.21 m above the floor. That one could not see
onto the table, so it backed away to look and was blind when it gripped: 59 s from the order to the lifted box, although it
already stood in front of the table.

![The robot from the side, twice: the camera looking ahead and down](images/redesign/side.png)

| | |
|---|---|
| ![From the front, arm folded](images/redesign/front.png) | ![At the pick-up table, the gripper above the red box](images/redesign/table.png) |
| ![From behind, three boxes on the deck](images/redesign/rear.png) | ![What the camera on the mast and the one on the wrist see at the table](images/redesign/cameras.png) |

The pictures are posed and rendered from the robot's model in the detailed world; they are not from a run.

| | Before | Now |
|---|---|---|
| Footprint, turning circle | 0.52 x 0.46 m, 0.69 m | 0.57 x 0.46 m, 0.73 m |
| Height, arm folded | 0.84 m | 1.19 m |
| Mass with the arm | 17.7 kg | 29.3 kg |
| Centre of mass to the edge of the support, arm stretched out with a box; braking at 1.5 m/s² as well | 84 mm; 74 mm | 141 mm; 120 mm |
| Blind angle of the lidar | 40 degrees | none |
| A square of a sign's code, seen from 6 m | 2.0 pixels | 2.4 pixels |

Numbers elsewhere in the documents were measured with the robot before, unless the text says otherwise. The final runs of the new
one are below.

- **Width and length.** 0.46 m is as wide as before, because of the narrow aisles. The casters stand under the corners instead of on a
  cross; more length than 0.57 m would add little stability and make turning harder.
- **Four casters on the floor.** The centre of mass lies 2.5 cm before the axle, without the arm above it. With 1 mm of play
  at the rear pair, meant as a suspension, the robot rocked at each start and stop, and the IMU felt jolts of up to 13 m/s². Without
  play it is 5.6 m/s² at most, and was 9.7 with the robot before (`wheel_check`): the steps in which the simulator changes the speed.
  But then the casters could carry it alone, and the wheels had no grip (see the piles). So the rear pair hangs 0.2 mm higher. In a
  small test world, starting at 1.5 and braking at 2 m/s² up to 0.8 m/s, that gave no jolts; 0.5 mm gave some of 9.6 m/s².
- **Two lidars, one `/scan`.** A single lidar at the front would have to look through the arm or past the body. Two at opposite corners, in a slot
  between the halves of the body, see 270 degrees each and together everything. `scan_merger` (`rover_sensors`, C++) turns their points into the frame
  of the robot's middle, corrects for the way driven between the two scans, takes the nearest in each of 540 directions, and leaves out what
  is the arm. All other programs see one `/scan`, as if one lidar stood in the middle. Where the middle cannot see past somebody, `/scan` has no value. In these gaps
  the traces that SLAM keeps of people came through and stopped the robot behind the person it followed, so in the global costmap the two lidars
  also clear for themselves, each from its own place. A second lidar costs 6 % of a CPU core in the
  simulator.
- **No beam exactly at 45 degrees.** Gazebo draws the picture of a lidar as the faces of a cube, and a beam that lies exactly on the edge
  between two faces returned the distance in another direction: single points in the middle of a free aisle, for which docking refused to
  start. The beams are shifted by half a step, and a test keeps them there.
- **A motor tilts the camera** (`camera_tilt_joint`, a trajectory controller of `ros2_control`). Its axis is 1.15 m high. The angles are calculated:
  - *Driving*, 20 degrees down: the picture ends 22 degrees above the horizon, so 2 m ahead it reaches 1.89 m up, a standing person's
    head. The floor comes into view 0.43 m before the bumper (measured); what is nearer was seen before and is remembered (`low_things`).
  - *Down*, 40 degrees: the least that shows the floor from the bumper on. For the table and for putting a box down.

  `camera_head` turns it. Whoever wants another view than *driving* asks for it on `/camera_head/look` and asks again before 2 s are over; when nobody
  does, the head looks up again. So a program that dies cannot leave the robot looking at its feet.
- **No picture with a wrong pose.** The joint is in `/joint_states` and TF. `/camera_head/state` says since when the head has stood still,
  and with which pose. Readers of signs, people, goods, boxes and floor leave out every picture taken while it moves.
- **The robot does not see itself.** `depth_filter` takes the points on the robot's own body, arm and box out of the depth picture, with the
  shapes of the URDF at the joints' positions; `/camera/points` is what is left.
- **Cargo deck.** Behind the arm, 0.24 x 0.40 m with a rim of 2.5 cm, made for three boxes. The arm reaches it, but no program uses it yet.

### Declared targets of the new robot

Written down before the first final run. All final runs are made on one commit, every one of them is counted, also a failed one, and
nothing is repeated silently. If a target is missed, its cause is looked for and removed, at most two rounds in all. After that the
numbers stay as they are. "Detailed" means `world_quality:=high`, where a check offers it.

| | Runs | Target |
|---|---|---|
| 1 | `scenario` (spoken orders), variants 0, 1, 2 | every step passed, no contact |
| 2 | `arm_check --quality high --no-stop --start -3.2 -6.55 -1.5708 --item`, once for each box: the middle of the robot 1 m in front of the table, whole deliveries | lifted at most 30 s after the order (simulated; 59 s before), standing upright within 0.15 m, no contact |
| | `arm_check --seed 1`; `arm_surprise` once | passed |
| 3 | `follow_check`: `aisle` seeds 1 and 2, `vanish`, `between` | passed |
| 4 | `dock_check` seeds 1 and 2; `lane_check`; `fleet_check` once; `people_check` once | passed (`people_check` measures and has no limit of its own) |
| 5 | `explore_check --seed 1`, default hall | every place found, no contact, map error at most 0.12 m, at most 870 s |

**Round 1, commit 0a10b26: 13 of 18 runs met their target.** Every run is listed. RTF is the real-time factor; no contact in any run.

| Run | Result | Measured | RTF |
|---|---|---|---|
| `arm_check`, red box from 1 m | passed¹ | lifted after 17.5 s, 5.8 cm off | 0.30 |
| `arm_check`, blue box from 1 m | **failed**¹ | not recognised after it had been put down, so the robot said it was not standing | 0.29 |
| `arm_check`, green box from 1 m | passed¹ | lifted after 17.7 s, 13.5 cm off | 0.24 |
| `arm_check --seed 1` | passed | 11.5 and 7.6 cm off | 0.75 |
| `arm_surprise` | passed | 4 of 4 steps | 0.79 |
| `follow_check` `aisle`, seed 1 | **failed** | stopped behind the person: the way seemed blocked | 0.15 |
| `follow_check` `aisle`, seed 2 | passed | typically 1.98 m behind, at least 1.48 m | 0.16 |
| `follow_check` `vanish` | passed | said that it had lost the person and gave up | 0.15 |
| `follow_check` `between` | **failed** | the way seemed blocked | 0.18 |
| `scenario` 0 | passed, 6 of 6 | area C found after 574 s of the 600 it has | 0.88 |
| `scenario` 1 | passed, 6 of 6 | closest 8 cm, to a rack | 0.89 |
| `scenario` 2 | passed, 6 of 6 | | 0.86 |
| `dock_check`, seed 1 | passed, 3 of 3 | 2.7 to 3.0 cm off | 0.95 |
| `dock_check`, seed 2 | passed, 3 of 3 | 2.4 to 2.8 cm off | 0.96 |
| `lane_check` | passed | 15 passes, none closer than 0.30 m | 0.87 |
| `fleet_check` | **failed** | robot 2 had no map: its SLAM was never activated. Ended by hand after seven failed steps | 0.68 |
| `people_check` | no limit | 98.3 % of people in view had a track; 282 false boxes in 600 images, no false track; see [People](#people) | 0.16 |
| `explore_check --seed 1` | **too slow** | 915 s, 5 of 5 places, map error 0.085 m, 282 m driven | 0.90 |

¹ The first call of these three was refused, before a simulation started, because the box was given as `red`, not `red box`.
They were made up for at the end of the round, on the same commit.

What was found and changed after it:
- Following: the map kept traces of people where the merged scan has gaps beside somebody. Now each lidar clears the global
  costmap from its own place.
- Fleet: with two robots starting at once, the message that activates SLAM was lost. A lifecycle manager asks for it now and waits for the answer.
- Blue box: only the four largest blue patches in a picture were looked at, and the bins and trousers behind the box were
  larger than its tape. Patches that cannot be tape there, by their size, are left out first. In the same scene the box was found in 0 of
  12 pictures before and in 12 of 12 after.
- Boxes further away than 2.5 m are left alone now: in the hall, racks 3 to 6 m away had been taken for one.
- Exploring: no fault was found that explains the time. The same check took 807 s in a trial on an earlier commit.

**Round 2, commit ea1feb2: 17 of 18 runs met their target.** All 18 were run again, each one once, on this commit. No contact in any run.

| Run | Result | Measured | RTF |
|---|---|---|---|
| `arm_check`, red box from 1 m | passed | lifted after 17.4 s, 6.3 cm off | 0.28 |
| `arm_check`, blue box from 1 m | passed | lifted after 17.1 s, 7.7 cm off | 0.27 |
| `arm_check`, green box from 1 m | **failed** | lifted, carried for four minutes, then lost while it was being put down at the charging station: it fell over | 0.22 |
| `arm_check --seed 1` | passed | 10.3 and 5.8 cm off | 0.82 |
| `arm_surprise` | passed | 4 of 4 steps, boxes 4.7 to 12.6 cm off | 0.82 |
| `follow_check` `aisle`, seed 1 | passed | typically 1.67 m behind, at least 1.48 m | 0.18 |
| `follow_check` `aisle`, seed 2 | passed | typically 1.76 m behind, at least 1.49 m | 0.17 |
| `follow_check` `vanish` | passed | said that it had lost the person and gave up | 0.19 |
| `follow_check` `between` | passed | typically 1.73 m behind, at least 1.49 m | 0.18 |
| `scenario` 0 | passed, 6 of 6 | area C found after 357 s | 0.92 |
| `scenario` 1 | passed, 6 of 6 | | 0.94 |
| `scenario` 2 | passed, 6 of 6 | area D found after 518 s of the 600 it has; closest 15 cm, to a barrier | 0.90 |
| `dock_check`, seed 1 | passed, 3 of 3 | 2.4 to 3.3 cm off | 0.98 |
| `dock_check`, seed 2 | passed, 3 of 3 | 2.1 to 2.8 cm off | 0.98 |
| `lane_check` | passed | 14 passes, none closer than 0.30 m | 0.97 |
| `fleet_check` | passed, 8 of 8 | | 0.58 |
| `people_check` | no limit | 98.6 % of people in view had a track; 288 false boxes in 600 images, no false track; 8 id switches | 0.18 |
| `explore_check --seed 1` | passed | 752 s, 5 of 5 places, map error 0.066 m, 230 m driven | 0.92 |

**The green box was an open fault then.** The hand lost it within half a second of starting to lower it. The cause was found later, see below.

### Making it faster

**Why the green box fell.** Its place in the hand was recorded over three deliveries to the charging station, on the version above
(commit 6dc6423). The hand carried the box in the air, 27 mm above the plate of the robot, held by friction only:

| | Slid down between the pads | Tilt on the way | When the arm began to put it down |
|---|---|---|---|
| Carried for 20 s (`arm_check --seed 1`) | 1 and 3 mm | up to 3.3° | stays as it is |
| Carried for 7 min, seed 2 | 25 mm | up to 8.8° | swings to 32° in the air, turns over, falls |
| Carried for 8 min, seed 3 | 27 mm | up to 8.2° | swings to 23° in the air, is pressed flat again by the floor |

The box slides until it touches the plate. Its lid is then far below the palm that is meant to steady it, two pads alone are a hinge, and it
swings as soon as the arm moves fast. Nothing else touched it: when it swung, the hand was more than 0.17 m from wall and sign, and it kept
5.6 cm from the sign when it put the box down. So the check for a free spot was left as it is. Now the arm stands the box on the plate
after folding and lifts it off before it moves on. In a trial the box did not move in the hand at all within ten minutes (0.0°, 0 mm).

**Where the time went**, on the same version, by the true motion of the robot (`time_split` in `rover_benchmark`). "At speed" is at
least 90 % of the top speed of 0.6 m/s:

| | `explore_check --seed 1` | `arm_check --seed 1` |
|---|---|---|
| At speed | 162 s, 19 % | 22 s, 8 % |
| Slower: turns, narrow places, starting and stopping | 578 s, 69 % | 88 s, 34 % |
| Slowed down by the collision monitor | 33 s, 4 % | 2 s, 1 % |
| Turning on the spot | 57 s, 7 % | 15 s, 6 % |
| Standing | 14 s, 2 % | 11 s, 4 % |
| Arm work | | 123 s, 47 % |
| All | 844 s, 272 m | 261 s, 41 m |

Of the exploration, 317 s went by below 0.24 m/s. That was mostly turning, at only about 25 degrees a second, some of it backwards. So the first
change was to turn on the spot instead, and only then the top speed was raised. The two deliveries took 123.5 and 84.0 s from the order to the box put down.

**Top speed: 0.8 m/s.** The way to a stop is reaction (0.3 to 0.5 s) plus braking at 2 m/s² (1.5 before):

| Top speed | Way to a stop | Planned ahead (2.7 s) |
|---|---|---|
| 0.6 m/s, before | 0.30 to 0.42 m | 1.6 m |
| **0.8 m/s** | 0.40 to 0.56 m | 2.1 m |
| 1.0 m/s | 0.55 to 0.75 m | 2.7 m |

The lidars mark obstacles up to 5 m away, the depth camera low ones like pallets up to 2.3 m ahead of the bumper. At 1.0 m/s the controller would plan
past what is known about low things; at 0.8 m/s it does not.

**What was changed**, in this order:

- *Turning.* `CarefulTurn` turns the robot on the spot when its path leaves at more than 45 degrees, instead of creeping round in a bow. It does so
  only while the lidar sees nothing within 0.57 m of the robot's centre, the same rule as for the turn of a recovery.
- *Keeping a path.* A path that is still free is kept for up to 3 s. A new one twice a second made the robot swing between two equally good ways.
- *Top speed* 0.8 m/s, braking at 2 m/s². The zone in which it slows down to 0.15 m/s reaches 0.12 m further ahead and 0.11 m further to the sides.
  Zones and speeds that were a share of the top speed were lowered to keep their value in m/s.
- *Stepping away.* Nav2's recovery always reverses. In a trial of `lane_check` it reversed until the robot stood 4 cm from a person who waited for
  it to leave, and neither moved again. `StepAway` goes back or ahead, where the lidar sees more room, and stays if that would bring it closer to
  something near.
- *Arm* at 95 % of its joint limits instead of 60 %, backing away from a box on the floor while it folds, shorter waits around the grip, and driving up
  to the table at up to 0.35 m/s where nothing is near.
- *Heartbeats.* Nav2 shut itself down when one of its nodes was silent for 4 s of real time, which happens with the detailed world on
  a machine without a graphics card. Now it waits for 10 s.

#### Declared targets

Written down before the final runs. All of them on one commit, each once, every one is counted, no contact in any run. If a target is
missed, its cause is looked for and removed, at most two rounds in all.

| Runs | Target |
|---|---|
| `explore_check --seed 1` | at most 660 s, every place found, map error at most 0.12 m |
| `arm_check --quality high --no-stop --start -3.2 -6.55 -1.5708 --item "green box"`, three times | lifted at most 30 s after the order, upright within 0.15 m |
| `arm_check --seed 1` | passed, and from the order to the box put down at least 20 % shorter than above: at most 166 s for both deliveries together (207.5 s) |
| `scenario --variant 0 --input audio` | 6 of 6 |
| `follow_check --walk aisle --seed 1`, `dock_check --seed 1`, `fleet_check` | passed |
| `lane_check` | passed, no pass closer than 0.30 m |

#### First round

On commit f94575b. No contact in any run, but four of the eight targets were missed.

| Run | Result | Target |
|---|---|---|
| `explore_check --seed 1` | 750 s, 270 m, every place found, map error 0.07 m (95 %, mean 0.03 m) | missed: 660 s |
| `arm_check --seed 1` | passed, 388.4 + 64.0 = 452 s, of which 327 s until the robot was at the table for the first time | missed: 166 s |
| Green box, first | lifted after 14.5 s, carried for 266 s, **lost** while the arm moved it to its spot, picked up again, put down on its side | missed |
| Green box, second | lifted after 14.6 s, carried for 57 s, upright, 0.11 m off | met |
| Green box, third | carried for 246 s, **lost** at the same moment, not found again | missed |
| `scenario --variant 0 --input audio` | 6 of 6, rolls 0.36 m after "stop" | met |
| `follow_check --walk aisle --seed 1` | passed, 1.47 to 2.34 m behind the person | met |
| `dock_check --seed 1` | passed, 3 of 3 | met |
| `fleet_check` | passed, 8 of 8 | met |
| `lane_check` | passed, 15 passes, one of them at 0.281 m | missed: 0.30 m |

**What was behind it, and what was changed:**

- *The green box* had moved in the hand while it stood on the plate. The hand goes 4 mm deeper than before, so that its palm rests on the lid, and
  that also pressed the box onto the plate while the robot drove. The firm finger gave way: by 5 mm after 40 s and by 20 mm after five minutes. The box
  was then turned by 22 degrees, held by one edge, 31 mm from the middle, and fell when the arm moved. In two trials with the palm 1 mm higher the finger had
  stayed where it was for up to ten minutes. Now the palm keeps off the lid on the way, and before the box leaves the plate the hand
  comes down on it and grips it again.
- *Exploration* left a small corner until the end, drove 18 m to it, and did not fit in. An edge of the map narrower than 0.9 m now has to be worth its
  way like an unread wall (`passage`).
- *The two deliveries* start without knowing where the table is. The robot set off towards a spot from which it had found the table in a trial, turned
  round and explored the other half of the hall first. Turning towards a goal now costs twice as much (`heading_weight` 0.8), so it sooner goes on ahead.
- *The close pass* came after a turn on the spot: the robot did 0.35 m/s with a person walking beside it before the slow zone took hold. The zone now
  reaches 0.72 m to the side instead of 0.66 m.

**Trials before the second round**, no contact in any of them:

| Trial | Result |
|---|---|
| `explore_check --seed 1` | 641 s, 233 m, every place found, map error 0.05 m (95 %, mean 0.03 m) |
| `arm_check --seed 1` | passed, 293.4 + 64.9 s, of which 232 s until the robot was at the table for the first time |
| Green box in the detailed world | lifted after 14.6 s, carried for 447 s, upright, 0.12 m off, but 45 mm from the middle of the grip |
| `lane_check` | **failed**: all 17 legs refused. A person 11 m away had left false obstacles on the map where the goal was |

The firm finger stayed where it was, but the box had slid along the fingers and hung 3 cm over the side of the robot. So the robot was made to
turn on the spot to and fro with the box on its plate (60 turns of about 120°, 1.3 rad/s): the hand did not move, and the box crept outwards by
0.9 mm with every turn, with the fingers pressed (5.4 mm in six turns) as well as open (6.1 mm). Neither the grip nor the plate stops it.
Now a rim of 2 cm stands at the edge of the plate beside the box, and the box rides 1 cm further inwards. In the same trial it moved out by
13 mm until it touched the rim, and stayed there to a tenth of a millimetre for the rest of 36 turns. It tilted by 0.7° at most.

With the rim: the green box in the detailed world was lifted after 14.8 s, carried for 348 s and stood upright, 0.14 m off, 14 mm from the middle of the
grip. `lane_check` passed with 11 passes, the closest 0.303 m. The box ends 11 to 14 cm from its target every time, always too near to the sign: the
robot aims for the right spot, but its map is off by about that much in this corner. That was left as it is.

In one of the other trials navigation did not start: a node took more than 2 s to answer while everything was starting, and Nav2 gave up. The robot
then said "something is in my way". This happened once and was not changed.

#### Second round

On commit 0f1d26e, the second and last one. No contact in any run.

| Run | Result | Target |
|---|---|---|
| `explore_check --seed 1` | 671 s, 236 m, every place found, map error 0.07 m (95 %, mean 0.04 m) | missed: 660 s |
| `arm_check --seed 1` | passed, 128.0 + 66.2 = 194 s, of which 72 s until the robot was at the table for the first time | missed: 166 s |
| `scenario --variant 0 --input audio`, first start | **no result**: the programs did not see each other, no order was given | see below |
| `follow_check --walk aisle --seed 1`, first start | **no result**, the same | see below |
| `dock_check --seed 1`, first start | **no result**, the same | see below |
| `fleet_check`, first start | stopped by hand during start-up, for the same reason | see below |
| `scenario --variant 0 --input audio` | 6 of 6, rolls 0.37 m after "stop" | met |
| `follow_check --walk aisle --seed 1` | passed, 1.47 to 2.40 m behind the person (90 %) | met |
| `dock_check --seed 1` | passed, 3 of 3 | met |
| `fleet_check` | passed, 8 of 8 | met |
| `lane_check` | passed, 12 passes, the closest 0.318 m | met |
| Green box, first | lifted after 14.7 s, carried for 106 s, upright, 0.13 m off | met |
| Green box, second | lifted after 14.8 s, carried for 212 s, upright, 0.06 m off | met |
| Green box, third | lifted after 14.7 s, carried for 423 s, upright, 0.14 m off | met |

*The four starts without a result* were the fault of the script that ran the checks, not of the robot. It ended leftover programs by force after every run,
and their shared memory files stayed behind, more than 500 after 16 hours. With them in place `dock_check` failed to start once more, and as soon as they
were deleted it passed (two extra runs, not counted above). The script now deletes them after every run, and the four checks were repeated on the same commit.

**What it adds up to**, against the version before (6dc6423), one run each:

| | Before | Now |
|---|---|---|
| Exploring the hall | 838 s | 671 s, 20 % shorter |
| Two deliveries, table not known at first | 207.5 s | 194 s, 6 % shorter |
| The second of them, table known | 84.0 s | 66.2 s, 21 % shorter |
| Rolls after "stop" | 0.24 to 0.29 m | 0.36 to 0.37 m |

How long the first delivery takes depends on how soon the robot comes past the table: 72, 232 and 327 s in three runs of the new versions. A single run
says little about it. The passes count the distance while the robot drives faster than its crawl near people (0.2 m/s). Below that a person in the lane came within 0.225 m of the
standing robot and within 0.232 m while it did 0.15 m/s. When following, a passer-by came within 0.36 m at 0.6 m/s, just at the edge of the zone in
which the robot slows down.

### Suction hand, quick hands and piles

The arm got four suction cups instead of two fingers, about twice the speed, and a plan for where boxes go. How that works: [Arm](#arm) and [Piles](#piles).
Before (measured in the film, fingers): 23.4 s from the understood order until the robot could drive, 22.3 s at the area until the box stood and the
arm was folded. The box stood 0.33 m behind the middle of the square and about 32 degrees askew.

#### Declared targets of the piles

Written down before the final runs. All in the plain world:

| What | Target |
|---|---|
| Order understood until ready to drive, starting 1 m in front of the table | at most 12 s |
| At the area until the box stands and the arm is folded | at most 11 s |
| Single box in area B | within 3 cm of the middle, within 3 degrees of the square |
| `pile`, 27 equal boxes | none falls, each within 1.5 cm and 2 degrees of its slot, gaps at most 1.5 cm |
| `pile-mixed`, 20 boxes of three sizes | none falls, all parallel within 2 degrees |
| `lane`, three times | no contact, no pass closer than 0.30 m |
| `deliver`, `surprise`, `scenario-0`, `dock-1`, `fleet`, `explore` | passed, no contact |

The slot of a box is counted in the pile's own frame, the one that fits all boxes best. How far that frame is from the painted square is reported beside it.

#### Trials on the way

Simulated, plain world, seed 1, people walking except in the pile checks. "Ready" and "area" are the first two targets, "off" is from the middle of the square.

| Trial | Result | Ready | Area | Off |
|---|---|---|---|---|
| Suction hand, old speeds, one box | passed | not measured, about 20.6 s | 16.9 s | old target |
| Quick arm, first version, one box | passed | 12.6 s | 11.4 s | old target |
| Quick arm, unfolds and folds while driving, one box | passed | 7.5 s | 9.6 s | old target |
| New target, two boxes | failed: Nav2 did not come up, the robot never drove | | | |
| The same again | failed: "I can't reach that far", it lifted the box over the sign instead of over the pile | 1st box only | | |
| The same again | failed: a recorder of the run before was still there, the check gave up after 6 s | | | |
| The same again | passed | 8.2 s, 7.9 s | 8.9 s, 9.6 s | 19 mm, 1.4 degrees |
| Position read again before lowering, two boxes | passed | 7.8 s, 8.6 s | 9.2 s, 12.8 s | 11 mm, 0.1 degrees |
| Mixed pile, first two boxes | failed: the cups lost the box of 0.9 kg while the arm unfolded | | | |
| The same, the hand looks from farther back | failed: first box 1 mm from its slot, the second torn off while folding | | | |
| `pile-mixed` | failed: Nav2 did not come up | | | |
| `pile-mixed` | failed: first box torn off twice | | | |
| `pile` | failed: first box 8 mm from the middle of the square, then "I don't see the green box here" | | | |
| Mixed pile, two boxes of 0.9 kg, arm without the shake | passed, 0.3 mm and 0.1 degrees from their slots | 7.6 s, 8.9 s | 9.4 s, 11.1 s | |
| `pile`, 27 boxes | **passed**, none fell, furthest 1.2 mm and 0.5 degrees from its slot, gaps 7.1 to 9.2 mm, the pile 4 mm and 0.2 degrees from the square | 7.1 to 9.0 s | 9.2 s, the last ones up to 15.6 s | |
| `pile-mixed` | failed: Nav2 said it was up, three of its servers answered to nothing | | | |
| `pile-mixed` | failed: two boxes within 0.4 mm, then "I don't see the red box here"; cause not found, the check did not say where the box was | 7.2 s, 8.5 s | 7.8 s, 12.0 s | |
| `deliver` | passed, no contact, still 0.2 s after "stop" (first start: Nav2 did not come up) | 10.4 s, 9.3 s | 6.2 s, 8.3 s | 12 mm, 4 mm, 0.1 degrees |
| `surprise` | failed in the check, not in the robot: it noticed the lost box before the check began to listen | | | |
| `lane` | passed, 15 passes, none closer than 0.30 m while driving, nearest 0.305 m | | | |
| Mixed pile, three boxes, twice | failed twice: the arm swung the third box into the wall beside the sign | 8.0 to 10.8 s | 8.8 to 9.6 s | |
| `surprise` | failed in the check again, for the same reason: it listened 0.3 s too late | | | |
| `pile-mixed` | failed: four boxes within 1.6 mm, then "I don't see the blue box here", which stood on the table | 7.2 to 9.4 s | 9.6 to 11.6 s | |
| `surprise` | failed: "my arm got stuck", it lowered a box onto the edge of the one beside it; later Nav2's planner crashed ("corrupted unsorted chunks") | | | |
| `pile-mixed` | failed: nine boxes within 1.8 mm, then "something is in my way", which was the corner of its own pile | 7.5 to 9.8 s | 8.1 to 12.9 s | |
| `surprise` | **passed**, 4 of 4 steps, no contact | | | |
| `pile-mixed` | failed: two boxes within 0.3 mm, then no way to area B: its place there was beside the pile | 7.2 s, 7.8 s | 8.1 s, 11.2 s | |
| `pile-mixed` | failed: five boxes within 1.2 mm, then "something is in my way", the wall, on the way to a better place before the pile | 7.5 to 9.3 s | 8.3 to 14.2 s | |
| `deliver` | passed, no contact, still 0.1 s after "stop" | 7.1 s, 9.5 s | 9.0 s, 9.4 s | 3 mm, 0.0 degrees |
| `lane` | passed, 12 passes, none closer than 0.30 m while driving, nearest 0.308 m, no contact | | | |

A round on GitHub's machines on commit `32c304b`, before the last change to the way to the pile. No contact in any run:

| Run | Result | Ready | Area | Off |
|---|---|---|---|---|
| `deliver` | passed | 9.1 s, 9.9 s | 7.5 s, 9.9 s | 6 mm, 0.1 degrees |
| `surprise` | passed, 4 of 4 steps | | | |
| `scenario-0`, `dock-1`, `fleet` | passed | | | |
| `pile` | **failed**: 11 boxes within 3.6 mm, then "something is in the way there, from another side", which was the wall | | | |
| `pile-mixed`, four times | **failed** four times at the sixth box for the same reason, five boxes within 1.3 to 4.7 mm | | | |
| `explore` | **failed**: Nav2's planner crashed after 356 s ("double free or corruption") | | | |
| `lane`, three times | the check passed, but two runs **missed 0.30 m** while driving: four passes with the nearest at 0.293 m, one at 0.285 m, none (0.300 m) | | | |

What tore the heavy box off was a **shake of the arm** at 16 to 33 Hz, which the planned motion did not contain. The controllers live in the simulator but took the time from `/clock`, which
is thinned out to one tick in 20 ms for the other nodes. So the arm got its next target in jumps, 50 times a second. Now they hear every tick, and
the joints follow a little more softly. The part of the pan joint's speed that jitters fell from 0.55 to 0.08 rad/s (root mean square, without a box).

The 12.8 s were four seconds of waiting for a sign that was out of the picture. It waits 1.5 s now, because it looks again after driving up anyway.

The **wall** is 0.25 m beside the middle of every square of this hall, and the arm did not know about it. A pile of three sizes was 0.47 m wide, which left 2 cm. Now a
pile is at most 0.32 m wide and longer instead, and what the depth camera sees standing upright beside the pile is a wall for the arm's planning.

The box that was **not seen** is 0.10 m high. Its white label came to 8 mm below the tape, right where the camera's program checks that there is
cardboard. On low boxes the label is smaller now and 14 mm away. This makes the boxes easier, the program is the same.

The **passes closer than 0.30 m** are not new. Nothing in the navigation or in how people are found was changed for the suction hand, the speeds are the
same and the hand is 0.1 kg lighter. With the gripper the closest passes of single runs were 0.281, 0.303 and 0.318 m, now they are 0.285 to 0.308 m.

The box that got **stuck** had come down beside another one in one move with the swing of the arm. Worked out afterwards, such a move is below the lid
of the neighbour while it is still 5 cm to the side. Where others stand it now ends above them, and the box goes straight down from there.

The **corner of the pile** got into the zone in which nothing may be when the robot drives forwards, because it came at 40 degrees from the side.
Now it looks for a way on which boxes and walls stay out of that zone, if need be with a run-up. And the place where Nav2 ends its way to an area is no
longer on the square or beside it, but at least 0.62 m from the middle of it, where there is room: 1.2 m before the sign instead of 0.8 m.

**Round 1** of the final runs, on GitHub's machines, commit `1bb11eb`. It did not pass. No contact with a person or a shelf in any run. "Speed" is that of
the simulation, 1 is real time:

| Run | Result | Speed |
|---|---|---|
| `deliver` | passed; the second box took 11.4 s at the area, over the target | 0.76 |
| `surprise`, `scenario-0`, `dock-1` | passed | 0.9, 0.92, not noted |
| `explore`, three times | passed three times | |
| `lane`, three times | passed three times | |
| `fleet` | **failed**: 7 of 8 steps. In the narrow aisle both robots were in it for 17 s, and robot two gave up on the upper shelf | 0.29 |
| `pile` 1 | **failed**: 16 boxes stood, the 17th touched something on the way down, fell and pushed others up to 57 mm aside | 0.5 |
| `pile` 2 | **failed**: 19 boxes within 2.5 mm and 1.0 degree, gaps 5.2 to 10.2 mm, then Nav2's planner crashed | 0.83 |
| `pile` 3 | **failed**: 11 boxes within 7.2 mm. It took a hidden slot low in the pile for a free one and put the 12th on top | 0.48 |
| `pile-mixed` 1 | **passed**: all 20 boxes within 2.7 mm and 0.1 degrees; three times up to 17.3 s until ready to drive, over the target | |
| `pile-mixed` 2 | **failed**: 17 boxes within 3.3 mm, then it called the 18th fallen, which stood upright | 0.53 |
| `pile-mixed` 3 | **failed**: four boxes within 0.3 mm, then "there is no room to put it down" | 0.67 |

At the area the target of 11 s was **missed** by most boxes of the piles: 12 of 16, 12 of 19 and 7 of 11 in `pile`, 17 of 20, 16 of 17 and 1 of 4 in
`pile-mixed`, up to 19.3 s. One unit test also failed on this commit, a wrong one for the way to the pile. It had been pushed without running it.

Two runs on the development machine on the same commit, while it was busy with other work (speed 0.32 and 0.45), **failed** too: `pile-mixed` put the 13th box
11 cm beside its slot and the 16th fell; `pile` stopped after three boxes within 0.6 mm with "I can't find a way for my arm".

Why `fleet` failed is **not proven**. It passed on `32c304b`, and between the two commits nothing was changed in the traffic, the navigation or the missions, only
where a robot stops before an area, and the check does not send one to an area. The simulation was the slowest of the round. That speaks for the slow machine.

**A trial round** on GitHub's machines on commit `e855a81`, with the first four of the repairs below. No contact in any run. "Ready" and "area" are those of the last
boxes, more is not in the logs:

| Run | Result | Ready | Area | Speed |
|---|---|---|---|---|
| `fleet`, twice | passed twice | | | 0.51, 0.29 |
| `deliver`, twice | passed twice | | | 0.55, 0.89 |
| `pile` 1 | **failed**: seven boxes stood, the eighth fell and pushed others up to 47 mm aside | 9.0 to 10.2 s | 10.1 to 11.6 s | 0.74 |
| `pile` 2 | **passed**: all 27 boxes | | | 0.82 |
| `pile` 3 | **failed**: 20 boxes within 2.5 mm and 1.2 degrees, then "I lost the green box" | 7.8 to 9.7 s | 10.7 to 16.6 s | 0.64 |
| `pile-mixed` 1 | **passed**: all 20 boxes | | | 0.58 |
| `pile-mixed` 2 | **failed**: 18 boxes within 2.4 mm and 0.7 degrees, then it called the 19th fallen, which stood upright | 8.1 to 9.4 s | 12.0 to 16.5 s | 0.41 |
| `pile-mixed` 3 | **failed**: 19 boxes within 2.3 mm and 1.0 degree, then it called the 20th fallen, which stood upright | 9.3 to 11.0 s | 11.6 to 16.1 s | 0.61 |

Two runs on the development machine on the way there: `pile-mixed` **failed** after three boxes within 0.5 mm, the fourth was torn off at the wall and lay in the way
(speed 0.44, area 10.0 to 13.8 s). `pile` **passed**: 27 boxes within 2.8 mm and 0.8 degrees, gaps 6.9 to 9.6 mm, ready after 7.1 to 9.7 s, area 10.1 to 15.2 s,
12.1 s on average, 23 of 27 over the target (speed 0.47).

One more on the development machine, on commit `b77a4dc` (wheels kept on the floor, one short first look, quicker drive to the pile): `pile-mixed` **failed** after 18 boxes within
3.0 mm and 0.6 degrees, gaps 6.3 to 9.1 mm, ready after 8.3 to 10.0 s, area 9.2 to 16.5 s, 12.3 s on average, 12 of 18 over the target (speed 0.43). It ended with "My navigation has
failed". That was not the robot: unit tests were started beside it on the same ROS network, and their made-up maps and positions reached it.

The next one, on `0c9e193`, was spoiled in the same way, by a test that uses the same number for its ROS network as the trial had been given: `pile-mixed` **failed** after four boxes
within 1.4 mm and 0.6 degrees (speed 0.45), because the robot was sent to area A in the middle of picking. Since then the trials have a number that no test uses, and no test with nodes
runs beside them.

**The second trial round** on GitHub's machines, on commit `24095ec`. No contact in any run:

| Run | Result | Speed |
|---|---|---|
| `deliver`, `surprise` | passed | 0.54, 0.72 |
| `lane` | passed | |
| `pile`, three times | passed three times, all 27 boxes each | 0.8, 0.79, 0.69 |
| `pile-mixed` 1 | **failed**: 18 boxes within 7.5 mm and 0.8 degrees, then "I don't see the green box here", which stood on the table | 0.68 |
| `pile-mixed` 2 | **failed**: three boxes on one side of the sign and the fourth on the other, then "there is no room to put it down" | 0.7 |
| `pile-mixed` 3 | **failed**: 19 boxes within 3.5 mm and 0.9 degrees. The robot lost the last one, it stood on the floor before the pile, and picking it up from there "my arm got stuck" | 0.61 |

Why the box on the table was not seen and why the last one was lost is told below ("late transforms", "turned with the arm out"). At the area the three `pile` runs took 11.7, 11.5 and
11.2 s on average, 16, 15 and 7 of 27 boxes were over 11 s, the longest took 20.0 s. The two long `pile-mixed` runs took 12.6 and 12.9 s on average, `deliver` 10.0 s at most.

On the development machine, on commit `494b067`: `pile-mixed` **failed** like run 3 above: 19 boxes within 4.3 mm and 0.7 degrees, gaps 7.5 to 9.9 mm, then the robot turned by 0.84 rad with
the last box in its hand, lost it, and the arm stood in the wall. The `pile` run after it was stopped before its first box to look for the cause.

**The third trial round** on GitHub's machines, on commit `494b067`, before the repair of that turn. No contact in any run. 5 of 6 passed:

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean | Over 11 s |
|---|---|---|---|---|---|---|
| `pile` 1 | passed, 27 boxes | 1.4 mm | 0.7° | 10.2 s in all three | 11.4 s | 14 of 27 |
| `pile` 2 | passed, 27 boxes | 2.2 mm | 1.2° | | 11.8 s | 18 of 27 |
| `pile` 3 | passed, 27 boxes | 2.0 mm | 0.7° | | 11.6 s | 16 of 27 |
| `pile-mixed` 1 | passed, 20 boxes | 5.3 mm | 0.7° | 11.8 s in both | 12.7 s | 16 of 20 |
| `pile-mixed` 2 | **failed**: two of the highest boxes knocked, one of them on the floor | | | | | |
| `pile-mixed` 3 | passed, 20 boxes | 4.6 mm | 1.8° | | 12.3 s | 15 of 20 |

The longest time at the area was 24.0 s with `pile` and 15.7 s with `pile-mixed`.

On the development machine, on commit `a47f4be`: `pile-mixed` **failed**. The marker of the 18th box was not read on the table, in three looks. The 17 boxes before it stood, but up to 16.5 mm from
their slots and turned by up to 2.3 degrees against each other, more than the target allows. The `pile` run after it was stopped after its first box, because the code had changed by then.

**The fourth trial round** on GitHub's machines, also on `a47f4be`. No contact in any run. 5 of 6 passed:

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean | Over 11 s |
|---|---|---|---|---|---|---|
| `pile` 1 | passed, 27 boxes | 2.3 mm | 0.9° | 10.0 s in all three | 11.6 s | 14 of 27 |
| `pile` 2 | passed, 27 boxes | 2.4 mm | 0.8° | | 11.4 s | 12 of 27 |
| `pile` 3 | passed, 27 boxes | 2.3 mm | 0.8° | | 11.7 s | 18 of 27 |
| `pile-mixed` 1 | **failed**: two of the highest boxes knocked when box 17 was placed | | | | | |
| `pile-mixed` 2 | passed, 20 boxes | 3.2 mm | 0.8° | 10.0 s in both | 12.1 s | 14 of 20 |
| `pile-mixed` 3 | passed, 20 boxes | 3.3 mm | 0.6° | | 12.0 s | 14 of 20 |

The longest time at the area was 21.1 s with `pile` and 14.5 s with `pile-mixed`. In `pile-mixed` 1 one of the two boxes fell to the floor, 21 cm away, and lay across two slots, so that there was
no room for box 19.

On the development machine, on commit `241a204`: the last four boxes of the mixed pile beside 16 that stood there **passed**, 0.4 mm and 0.1 degrees at most. The whole `pile-mixed` **failed** at the 12th box: it was laid at
another angle than its neighbours (see "turns box by box"), was twisted between them on the last centimetre and came off the hand. It landed about 2 cm beside its slot, and the robot did
not recognise it there. The `pile` run after it was stopped at its start, because the code was changed.

On commit `f9bee2c`, on the usual side of the sign, both **passed**:

| Run | Furthest from its slot | Most turned | Gaps | Ready, mean and at most | Area, mean and at most | Over 11 s |
|---|---|---|---|---|---|---|
| `pile-mixed`, 20 boxes | 3.1 mm | 0.2° | 7.2 to 10.5 mm | 7.8 and 9.1 s | 11.8 and 14.5 s | 14 of 20 |
| `pile`, 27 boxes | 1.4 mm | 0.2° | 6.8 to 9.9 mm | 8.7 and 9.8 s | 11.1 and 18.2 s | 8 of 27 |

**The fifth trial round** on GitHub's machines, also on `f9bee2c`: `pile` and `pile-mixed` three times each, 6 of 6 passed, no contact in any run. All six piles stood on the usual side of the sign.

**The second final round** on GitHub's machines, on `ee13b13` (Checks 52633081470 and 52633085772). No contact in any run. It did **not pass**: 15 of 17 checks passed, `lane` failed 2 of 3.

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|
| `pile` 1, 27 boxes | passed | 1.8 mm | 0.2° | 10.0 s in all three | 11.8 and 26.8 s | 14 of 27 | 0.50 |
| `pile` 2 | passed | 1.5 mm | 0.2° | | 11.5 and 24.1 s | 7 of 27 | 0.62 |
| `pile` 3 | passed | 1.8 mm | 0.2° | | 11.3 and 22.7 s | 10 of 27 | 0.49 |
| `pile-mixed` 1, 20 boxes | passed | 3.0 mm | at most 0.3° in all three | under 12 s | 11.8 s | 12 of 20 | 0.49 |
| `pile-mixed` 2 | passed | 3.0 mm | | under 12 s | 12.0 s | 14 of 20 | 0.53 |
| `pile-mixed` 3 | passed | 3.2 mm | | 15.6 s | 11.9 s | 13 of 20 | 0.66 |
| `deliver` | passed | 9 and 5 mm | | 10.8 s | 11.2 s twice | 2 of 2 | |
| `surprise`, `scenario-0`, `dock-1`, `fleet` | passed | | | | | | |
| `explore` 1, 2, 3 | passed | | | | 1099, 680 and 695 s in all | | |
| `lane` 1 | passed | | | | | | |
| `lane` 2 | **failed** | | | | | | |
| `lane` 3 | **failed** | | | | | | |

The longest time at the area in the three `pile-mixed` runs was 14.6 s. All six piles stood on the usual side of the sign. In `pile-mixed` 3 one box was over 12 s until ready: the red box was lost while the arm folded and
picked again. So the target for the area is missed in every run, and the one for ready in one.

- `lane` 1: 14 passes, one closer than 0.30 m while driving (0.291 m), which misses the target as well.
- `lane` 2: one of 13 legs was given up after 66 s, 0.9 m before its goal at the west end, with a person there. None of 14 passes was closer than 0.30 m while driving (0.315 m). Standing
  robot included, the smallest distance to a person was 0.192 m, in the leg it gave up, and 0.263 to 0.285 m in five others.
- `lane` 3: all 16 legs failed, the robot drove 7 m in 411 s. The planner said 138 times "Either of the start or goal pose are an obstacle" and "no valid path found", and clearing the
  global costmap timed out 94 times. The failed run on `main` (`9b3436f`) looks the same, with 132 and 100, so the fault is older than this branch. It came in 1 of 10 runs here and 1 of 4 there. The likely cause and the repair are in "The robot that stood still in the aisle".

**Behind the sign.** No pile of the last two rounds stood there, so it was tried on the development machine: `pile_check --mixed --standing 16 --behind`, the last four boxes beside 16 that stand
there. A board covered the front of the sign, so that the robot went behind it by itself (since the signs hang flat on the walls there is no behind, and the option is gone). "Room" is the smallest one between the hand, the forearm or the carried box and the two highest
boxes, calculated from the joint angles and from where robot and boxes really were. The simulation did about 0.3 of real time.

| Run | Result | Boxes that moved | Room |
|---|---|---|---|
| `ee13b13`, before the check started the robot behind the sign | stopped by hand | | it looked for the area all the time and put nothing down |
| `ee13b13`, seed 1 | **failed** at box 19, the arm got stuck | box 17 by 11.5 mm and 11.2°, box 18 by 7.0 mm and 5.9° | 31.0 mm |
| `ee13b13`, seed 2 | **failed** at box 17, the arm got stuck | box 9 by 1.1 mm and 0.1°, box 10 by 0.9 mm and 0.5° | 19.1 mm |
| `ee13b13`, seed 3 | **failed** at box 18: 17 came off the hand and stood 7.6 mm beside its slot at the second try, 18 was not picked within 180 s | none | 27.1 mm |
| `ee13b13`, whole `pile-mixed` | **failed** at box 1, lost three times while the arm folded | none | |
| the same with more output, seed 2 | **failed** at box 17, "there is no room to put it down" | none | |
| the same, seed 1 | box 17 came off the hand and stood at the second try, 18 stood; stopped by hand during box 19 | none at box 17, not measured after | 24.8 mm at box 17 |
| the same, seed 2 | stopped by hand before the first box | | |
| repaired, seed 1 | **passed**, 0.6 mm and 0.3° at most, gaps 7.5 to 8.3 mm | none | 29.1 mm |
| repaired, seed 2 | **failed** at box 17, "there is no room to put it down" | none | |
| repaired, seed 3 | **failed** at the start, "my arm is not ready" | none | |
| repaired, seed 3 again | **failed** at box 18, "there is no room to put it down"; box 17 stood 0.5 mm from its slot | none | 30.8 mm |
| repaired, seed 1 again | boxes 17 to 19 stood, then the time for the check was over, on the way with box 20 | none | 30.3 mm |
| repaired, usual side, seed 1 | **failed** at box 17, "there is no room to put it down" | none | |

With the repair the arm got stuck no more: 8 of 8 boxes that came as far as being lowered went into their slots, and no other box moved by 1 mm or 0.5 degrees. Before it was 5 of 7, and two of the
five only at the second try. But only 1 of 5 tries behind the sign passed, so **a mixed pile behind the sign is not reliable yet**. What ended the others is below. The whole `pile-mixed` was not tried again.

**Why the area takes longer than 11 s.** The parts of these 18 boxes, in seconds of the simulation:

| Part | Shortest | Longest | Average |
|---|---|---|---|
| First look | 1.2 | 1.9 | 1.4 |
| Drive to the pile | 0.8 | 8.8 | 4.9 |
| Second look | 1.0 | 8.4 | 1.7 |
| Swing out, stand still, lower | 2.0 | 2.9 | 2.5 |
| Fold | 1.0 | 1.7 | 1.2 |
| Check | 0.3 | 1.1 | 0.5 |

The drive decides it. The robot stops 1.2 m from the pile and then goes round it with two turns, and with something ahead of it in the near zone it may only do 0.15 m/s.
That limit is there for safety and stays. If Nav2 ended its way beside the pile and facing the next slot, the two turns would go. By calculation that takes 3 to 4 s off the
time at the area, but most of it is added to Nav2's part, because the same limit holds on the way round the pile. So the order as a whole gets hardly faster, and it is not built.

For comparison, `main` before the suction hand (`9b3436f`) on the same machines: `explore` passed 4 of 4 and Nav2's planner did not crash in any of 8 runs. `lane` passed 3
of 4, with 1 of 15, 2 of 9 and 1 of 12 passes closer than 0.30 m while driving, the nearest at 0.298, 0.271 and 0.295 m. That is 4 of 36 passes, and 8 of 80 with
the new hand: about as often. The fourth `lane` run **failed**: in 16 legs the robot stood still for 410 s, with 264 aborted requests for a path and 100 timeouts
in clearing the global costmap. The cause is unknown.

What was behind the crooked and lost boxes:

- **The tape of neighbours runs into one.** Seen across a corner, two boxes of the same colour side by side make one long strip, and the program that
  looks for single boxes finds none. In 21 of 32 looks at a mixed pile it measured no box and went by the sign alone, which is up to 13 mm off. Now
  all tapes of the pile are fitted at once: the plan says which box stands where, only the pile's place and turn are searched for. On
  eight pictures of piles, starting up to 2 cm and 1.1 degrees off, the result was within 2.3 mm and 0.17 degrees.
- **Hidden is not empty.** A slot counted as free when the camera saw nothing in it, also when another box was in front. Now it has to have seen
  through the slot to something behind it, and the arm remembers the slots it has filled itself until it sees through them.
- **The box that stood** was called fallen because it was looked for alone, by the same program. Now it is looked for as part of the pile, or by its lid.
- **The wall that turned along.** While the arm swung out, the robot once turned by 0.5 rad on the spot. The arm corrected for it, but the wall
  in its planning was remembered relative to the robot and stood in the hand afterwards. Now it stays where it is.
- **The wheels without grip** are why it turned. Two wheels and four casters touched the floor on exactly one level. After a small jolt the
  casters, which have no friction in the simulation, could carry the robot alone, and the arm swinging out turned the robot with still wheels. In the failed trial it
  was 0.07 rad, which took the box 5 cm to the side and into the wall. In a small test world, let down askew and jolted, the robot slid round in 14 of 230 swings, by up to
  0.25 rad. With the rear casters 0.2 mm higher it slid in none of 200. The wheels and the front pair carry it then, the centre of mass
  is in front of the axle.
- **Turned with the arm out.** Not the wheels, the robot drove that turn itself. The first, quick look at the pile tells where to drive to, the second one is for the exact slot. If the
  first one found no free slot, which happened with the last box, whose slot is hard to see from there, the robot stayed where it was. The second look found the slot, up to 0.6 rad to the
  side, and the robot drove there with the arm already on its way out, which was meant for the last centimetres. A way to a point at the side is a curve, so it turned, and the
  arm swept into the wall. It was tried with 19 boxes in place and the first look made to fail: with the old program the robot turned by 1.22 and 1.26 rad and
  gave up, in 2 of 2 tries. The new one put the box into its slot without a turn, in 1 of 1. Another try with it ran out of time while the robot still looked for the area. Now it always drives first and looks exactly from there, and with the arm out it only drives straight ahead or back.
- **No plan for the arm.** MoveIt's error 99999 stood for "the arm already touches something where it starts", here the wall, after such a turn. The log of `pile-mixed` 3 says so three
  times (`arm_tool_link - wall_right`). For `pile` 3 of the first trial round the same cause is likely, its log has no such line. Now the arm first goes a few centimetres straight away
  from the wall, up or back, until it stands free. Losing a box and turning by more than 0.1 rad are written to the log with what the arm was doing.
- **Late transforms.** "I don't see the green box here" in `pile-mixed` 1, though the camera saw it: 175 pictures in 7 s were thrown away because the robot did not know yet where the camera
  had been at that moment. A picture often arrives before the transform of its time: measured on a running simulation 174 of 212 did, up to 15 in a row and by up to 44 ms, and the transform
  came 0.11 s later (median, by the clock on the wall), at most 0.25 s. Whether they were lost depended on how busy the arm's program was: when it got to a picture late, the transform was there.
  Now a picture waits up to 0.5 s for its transform.
- **Too close over the highest boxes.** In `pile-mixed` 2 of the third trial round the pile stood behind the sign. There the arm, folded to the right, swings over the end with the two highest
  boxes, on the usual side it does not. The hand rose to 1.5 cm above them and cut the corner. Calculated from where the robot stood: with box 17 there were 7 mm on the way out and
  1 mm on the way back, with box 18 5 mm, with box 20 more than 50. So they were most likely knocked at box 17 or 18, not at the last one. In `pile-mixed` 1 of the fourth round, again behind the sign, it was box 17. The robot did not notice, because a slot it has filled
  itself counts as taken until it sees through it. Now there are 25 mm above and 10 mm beside every box higher than where the next one goes, by the same calculation at least 19 mm
  on the way out and 39 mm on the way back. After every box it looks for slots that it had filled and now sees through, and says so. A box that is only turned in its slot it still does not notice.
- **One gap further along.** Behind the sign the arm got stuck or lost box 17 to 19 on the last centimetres, pushed from the side with 13 N. By the tapes the pile was 7 and 9 mm further along the row
  than it was, with 8 mm between the boxes, so the box came down on the next one. Across the row it was right to 0.3 mm. Of 121 places to start from, only the four that fit best roughly were looked at
  closely, and these could all be beside the right one: moved by one gap, the tapes of a row nearly fit again. From the right place the same program ended 0.5 mm off and fitted better.
  Now the best start of every line of places, along and across, has its turn. On four pictures from such runs, each from 27 starts, the result was at most 1.7 mm off, before it was up to 20.6 mm
  and in 13 of 108 more than 3 mm. It takes 0.3 s longer for each look.
- **The sign seen from the side**, repaired since, see "Signs flat on the walls". When the path has 0.5 m left, the arm takes over, to save time. Behind the sign the robot was then up to 72 degrees and more off the sign's axis, where the sign often
  cannot be read. Then the place on the map has to do, but that has only the direction in which the robot was to stand, which may be 45 degrees off the axis. The whole pile is
  thought to be turned by that, 0.4 m away, and "there is no room to put it down". It ended 3 of the runs above behind the sign.
- **No room on an empty square**, not repaired. In the run on the usual side the robot, which had to look for the area first, came to the back of the sign, where nothing stood. It read the sign, saw no
  box, and still found no free slot. The cause is **not known**. Signs have no back any more, so this case can not come up again, but that is not a proof of what it was.
- **The red box lost while folding**: 3 times in a row from the same spot at the table, once in `pile-mixed` 3 of the second final round, twice in the sixth trial round and twice on `e67bf05`.
  - **Not the cause:** the planned path. It is within 1.3 mm of a straight line there and asks for a few newtons. The straight descent of `4bf4805` did not repair it either.
  - **The cause, shown.** 30 picks on `4bf4805`, each after driving up to the table, with the forces at the cups written down at every step: 2 were lost, 0.21 and 0.24 s after the cups had closed. The box
    still stood on the table, not even 0.1 mm higher. Hand, box and table are then one closed chain, and the simulator's forces in it jump by up to 30 N from one step to the next with nothing moving.
    The suction plugin leaves out the moments as long as the hand presses, but it asked the force of a single step whether it does. So single steps let 2 to 3 Nm through and the box was "torn off".
  - **The repair.** The plugin asks the averaged force (20 ms) that it already uses for the load. Both rules on the 30 recordings: the old one loses exactly the two boxes that were lost and had less than
    3 N to spare in 3 more, the new one loses none and has at least 18 N to spare. A box that hangs is judged as before. With the
    repair in place the same 30 picks were driven again: none was lost.
  - **The blue box in `surprise`** has nothing to do with it and is no fault: the check itself takes that box from the hand while it is lifted, 4 cm above the table, to see whether the robot notices. It notices
    about 2 s later, with the hand at 0.61 to 0.62 m, and says that it has lost the box.
- **A pile that turns box by box.** On `a47f4be` the pile turned from 0.1 degrees at the first box to 2.6 at the sixth. On `241a204` the first five boxes stood at 0.0 to 0.4 degrees, but by
  their tapes the pile was 2.0 degrees off the sign, so the next ones were put at 1.2 to 1.5. The wall beside the pile agreed with the sign, not with the tapes. A few tapes tell well where the pile
  is, but not how it is turned. Now the sign tells the direction and the tapes only the place. Turning every box a little towards the sign, tried on `241a204`, was not enough.
- **A marker that is not read.** Why box 18 was not recognised is **not known**: it stood upright at the usual distance, and none of the 66 pictures of each look was lost. All three looks
  were from the same spot. Now the second one is from 12 cm farther back.
- **The other side of the sign** (gone since the signs hang flat on the walls, and so is what is described here). Sign B had two faces with a square before each, 0.9 m apart. The place "area B" was before the face that was better known, and that could change in
  the middle of a pile. In `pile-mixed` 2 of the trial round on `24095ec` red boxes 1 to 3 went to one side and the fourth to the other. There the blue box had one
  red box to stand on instead of four, and "there was no room to put it down". `pile-mixed` 3 of round 1 ended with the same sentence, also after four red boxes. The same cause is likely,
  but not proven, because the log does not show the square of the last look. Now, once a box was put down before a face, the area stays there, however often the other face is seen,
  and on the way with a box the robot keeps to the side it set off for. Only if there is no room for the box on that side, or no way to it, does it say so and go to the other side, once.
- **Half a slot off.** In `pile` 1 of the trial round the first box stood 25 and 20 mm beside its slot. From then on the tapes gave a place for the pile 43 to 51 mm from the one the
  sign gave, about half a slot, and boxes there lay across two slots: four slots taken by three boxes, nine by seven. So the eighth box was let go in the second layer
  with nothing below it. Now, if the tapes and the sign are more than 3 cm apart, the one counts by which fewer slots are taken that it has not filled itself. If there still are more, it
  looks again. And a box is only put on boxes that it put there itself or whose lid it sees on all four sides of the slot.
- **The place that was no longer right.** After such a slide the pile is not where the wheels say. The boxes called fallen in the trial round were
  in plain view, so this is the likely cause there, but it is not proven. If a box is not seen in its slot, the whole pile is now measured anew before it counts as fallen,
  and a pile that is not found where it should be is also looked for 2 cm beside that. On the pictures of piles it was found from all of 80 starts 2 to 3.5 cm off,
  within 2.3 mm.

**Signs flat on the walls.** Piles behind a sign were not reliable, and the owner decided to move the signs to the walls, so that every pile is built in view of its sign. The signs of
the areas were blades that stood out from the walls, 0.24 m above the floor, with a face and a square on both sides. Now each is one plate, flat on a wall, a rack end or a post, that looks into the
hall, with one square before it. In the small hall A hangs on the north wall, B on the south wall, C and D on the east wall. Only the charging station keeps its sign with two faces, because its two
chargers are found from it.

- **Height.** The plate hangs from 0.65 to 1.17 m, the tag from 0.69 to 1.01 m. Calculated from the camera (1.15 m high, 110 x 84 degrees, tilted down 20 degrees while driving and 40 while
  placing) for every position from which the arm takes over and for every one from which it places, with full piles of 0.29 x 0.29 x 0.48, 0.32 x 0.42 x 0.64 and 0.88 x 0.88 x 0.48 m
  (9 x 9 x 4 small boxes) on the square:

| Lower edge of the plate | Tag readable when the arm takes over | While placing |
|---|---|---|
| 0.24 m, as before, pile of 9 x 9 x 4 | 2 % | 6 % |
| 0.65 m, all three piles | 912 of 918, the other 6 are more than 70 degrees off its axis | 94 to 99 % |

  At 0.40 m a pile 0.64 m high hides it. At 0.70 m a third of the pictures at the steepest tilt loses it. So one height does for everything. It takes for granted that the robot turns to the point between
  square and sign: without that, 22 % of the positions have the sign outside the picture. A unit test repeats the calculation from the robot's model.
- **Room.** Every square, the robot before it and the ways of the people are free of each other: at least 1.2 m between the robot's place and the next way. Beside the squares there are 9.8 to 11 m
  of free wall in the small hall. In the large one 5.4 (C), 6.0 (F), 8.0 (A) and 11 m (G). B, D and H hang on posts and rack ends, there is free floor beside the square, but no wall.
- **From afar.** The floor from which a sign can be read, before and now: A 32 and 31 m², B 39 and 41, C 27 and 32, D 25 and 31. In the large hall it is less, because most signs could be read
  from two sides: for example A 30 and 20, B 53 and 30, D 62 and 33, F 19 and 25. From the pick-up table the robot no longer reads sign B, which is 71 degrees off its axis there. If it has not
  seen B before, it has to look for it.
- **Never by a guess.** The robot builds only by a direction that it has read from the sign during this task. If it can not read the sign where the arm takes over, it turns to where the sign is and
  looks again. If that does not help either, it drives all the way to its place (`GO_CLOSER`), once. After that it says "Sorry, I can't read the sign." and builds nothing.

**The robot that stood still in the aisle.** In `lane` 3 above and once on `main` the robot refused every leg for 400 s.

- **What the log says.** "Either of the start or goal pose are an obstacle" comes from Theta*, and it frees the robot's own cell before it asks. "No valid path found" from the grid planner is not
  its message for an occupied start either. So the goal was blocked, not the robot.
- **The cause, shown on purpose.** SLAM keeps marks of a person who stood at a place, and the lidars clear them only within 6 m, the camera within 3 m. From farther away there is no path, so the
  robot stays, never comes near and never sees that nobody is there. `trace_check` marks the floor around a goal like that. With the navigation of before the robot failed as in the
  log: each message 10 times, 4 clearings timed out, 0.65 m driven. That this also happened in `lane` 3 is very likely but **not proven**, because its map was not kept.
- **Side effects.** Clearing the global costmap waits for its next update, which is longer than the 40 ms the navigator gave it, so it "timed out" although it worked. The keepout filter
  subscribes anew after each clearing. Neither is the cause. The navigator now waits up to 2 s.
- **The repair.** If there is no path to the goal, the robot drives to the free place nearest to it, up to 1.5 m away, and the usual path follows as soon as it sees that the goal is free. Not while somebody
  stands on the goal, see "Giving way at the goal". It has only arrived within 0.5 m of the goal. The arm takes over by the distance to the goal, no longer by the length of the path that is left.
- **A first try that was wrong.** On `1e28ba0` the robot stopped 3 m before a blocked goal. That ended `pile-mixed` at box 15, "I can't get to area B": the place before the pile was about 0.4 m from the
  nearest box, the planner wants 0.5 m, and from 3 m away nothing changes that.
- **The leg that was given up** (`lane` 2). The person of that aisle turns round 0.5 m from the goal, and stands still as long as the robot is within 0.9 m ahead. The robot stood 0.9 m before the goal. So
  the two very probably waited for each other with the person on the goal, which is no fault of the robot. The old log can not prove it. `lane_check` now writes down where everybody
  is when a leg ends. It has not become easier to pass.

**The box on the edge.** In a `pile-mixed` on `d30027b` the robot put box 11 down and said "another box is missing from the pile". All ten boxes stood in their slots. Box 11 stood on the floor 11 cm
in front of its own.

- **What happened.** While the box was lowered beside its neighbours, at full speed, it came down on something. The gyroscope shows the front of the robot rising by 3.5 degrees within 0.2 s. It stayed up for
  half a second, and the lidar shows the robot 0.115 m farther back afterwards. The wheels did not turn, so the robot did not know. It saw the box where it believed the slot to be, and the
  others 11 cm off. The gap to the neighbour is 8 mm, so the edge of that box is the likely place, but what it touched is **not proven**.
- **Why nothing stopped it.** The arm is stiff, so no joint lags behind when the hand is held up, and only the last 15 mm were driven with care.
- **The repair.** The arm node adds up the gyroscope's pitch rate during a movement. In all recordings of these rounds the standing robot tilted by at most 0.005 rad, this time by 0.062. At 0.01 rad the arm
  now stops, lifts the box, folds, looks for the place anew and tries once more. The second time it keeps the box and says that something is in the way.
- **Shown on purpose.** With a change that is not in the repository the robot aimed box 11 at a place 2 cm too far, on its neighbour. It stopped on the edge, lifted the box, looked again and put it
  0.4 mm or less from its slot. No other box moved. That placing took 18.3 s.
- **Why the box came near its neighbour at all.** The hand did not go straight down. To limit the jerk the arm averaged the angles of its joints over a short time, and that bends a straight line. Beside a
  neighbour the path was up to 8.6 mm off in the middle and right again at both ends, so the end never showed it. The gap is 8 mm. In a whole `pile_check --mixed` on `e67bf05` the measured room to
  green box 9 was 21.5 mm instead of 38 mm. Now only the progress along the line is averaged: the line stays straight and takes practically as long as before. A bent line is very likely what
  box 11 met as well, but that run does not prove it.
- **A fault in the repair.** In the same run on `e67bf05` box 12 stopped on an edge by itself and stood right at the second try. But the stopped box was lifted too little, probably that pushed green
  box 9 by 42 mm, and then there was no room for box 13. A stopped box is now lifted over the highest box of the pile first.

**Runs with the signs on the walls**, on the development machine, plain world, seed 1, every one of them:

| Commit | Run | Result |
|---|---|---|
| `d12d1c1` | `pile_check --mixed --standing 16` | passed, 4 of 4, all 20 boxes within 0.6 mm, turned by 0.1 degrees |
| `0de214c` | `trace_check`, navigation of before | **failed**, as it should: 0.65 m driven |
| `1e28ba0` | `trace_check` | passed, 27.6 s |
| `1e28ba0` | `lane_check` | passed, 12 of 12 legs, but 2 of 14 passes closer than 0.30 m (0.297 m): misses that target |
| `1e28ba0` | `pile_check --mixed` | **failed** at box 15, "I can't get to area B". 14 boxes within 2.0 mm |
| `1e28ba0` | `arm_check --seed 1` | **failed**: Nav2 did not come up, the robot never moved |
| `1e28ba0` | `explore_check --seed 1` | passed, 592.7 s, every place found, map error 0.037 m |
| `d30027b` | `trace_check` | passed, 27.6 s |
| `d30027b` | `pile_check --mixed` | **failed** at box 11, 11 cm beside its slot. The other 10 within 4.5 mm |
| `d30027b` | `lane_check` | passed, 15 passes, none closer than 0.30 m |
| `d30027b` | `arm_check --seed 1` | passed, both boxes |
| `d30027b` | `explore_check --seed 1` | passed, 621.4 s, every place found, map error 0.041 m |
| `e67bf05` with the wrong aim | `pile_check --mixed --standing 10 --boxes 1` | passed at the second try, 11 boxes within 0.4 mm |
| `e67bf05` | `pile_check --mixed` | **failed** at box 13, "there is something in the way where the blue box belongs". Of the 12 others green 9 was 42.3 mm off, blue 7 9.7 mm. The red box was lost twice while folding |
| `4bf4805` | `pile_check --mixed` | passed, 20 of 20 within 2.7 mm and 0.2 degrees, gaps 6.9 to 8.6 mm, no box moved. Ready after at most 10.0 s. At the area 11.0 s on average, 12 of 20 over 11 s, longest 13.3 s: misses that target |
| `4bf4805` | `arm_check --seed 1` | passed, both boxes, ready after 10.1 and 8.9 s |
| `4bf4805` | 24 picks from the table, not driving up between them | none lost |
| `4bf4805` | 30 picks, each after driving up | 2 lost, see "The red box lost while folding" |
| `4bf4805` | `lane_check` | **failed**: 1 of 11 legs given up. 1 of 12 passes closer than 0.30 m while driving (0.277 m), and at 0.02 m/s the robot was 0.038 m from the person |
| `e841c26` | the same 30 picks | none lost |
| `e841c26` | `lane_check` | passed, 12 legs, 0.194 m at the nearest while standing or slow. 3 of 16 passes closer than 0.30 m while driving (0.222, 0.265 and 0.295 m): misses that target |
| `e841c26` | `lane_check` again | passed, 10 legs, 0.156 m at the nearest while standing or slow. 1 of 15 passes closer than 0.30 m while driving (0.293 m): misses that target |
| `e841c26` | `trace_check` | passed, 29.9 s |
| `e578777` | `lane_check` | passed, 11 legs, 0.147 m at the nearest while standing or slow. 1 of 13 passes closer than 0.30 m while driving (0.299 m): misses that target |
| `e578777` | `lane_check` again | passed, 11 legs, 0.181 m at the nearest while standing or slow. 1 of 15 passes closer than 0.30 m while driving (0.299 m): misses that target |
| `e578777` | `arm_check --seed 1` | passed, both boxes, ready after 9.7 and 10.3 s |
| `e9c67e7` | `goal_check`, navigation of before | **failed**, as it should: 0.77 m from the person when they wanted to walk on. It arrived after 68.0 s, and by the first version of the check that was a pass |
| `c184766` | `goal_check` | passed, 1.98 m away, arrived after 43.8 s |
| `c184766` | `goal_check --stays` | passed, gave up after 60 s of waiting, never closer than 1.47 m |
| `c184766` | `lane_check` | passed, 10 legs, 0.221 m at the nearest while standing or slow. 2 of 15 passes closer than 0.30 m while driving (0.290 and 0.292 m): misses that target |
| `c184766` | `lane_check` again | **failed**: 1 of 8 legs given up, after 117.9 s. None of 10 passes closer than 0.30 m |
| `c184766` | `arm_check --seed 1` | passed, both boxes, ready after 9.9 and 9.1 s |
| `c184766` | `pile_check --mixed --standing 16` | passed, all 20 boxes within 0.5 mm and 0.1 degrees, ready after at most 9.2 s |
| `c184766` | `lane_check`, writing down the costmaps | **did not start**, twice: Nav2's planner crashed (signal 11) before the robot reached the start. Only in these two runs a subscriber listened to every single layer of the global costmap. Without that it did not crash in the ten runs after them. Whether that is the cause is **not proven** |
| `c184766` | `lane_check`, writing down the costmaps | passed, 9 legs, none of 12 passes closer than 0.30 m (0.312 m), 0.171 m while standing or slow |
| `3039d6c`, only the global costmap cleared | `goal_check` | passed, 1.97 m away, arrived after 37.4 s |
| `3039d6c` | `lane_check` | passed, 10 legs, the longest 116.5 s. None of 14 passes closer than 0.30 m (0.309 m), 0.230 m while standing or slow |
| `3039d6c` | `lane_check` again | passed, 10 legs. 1 of 12 passes closer than 0.30 m while driving (0.293 m): misses that target |
| `3039d6c` | `lane_check`, writing down the local costmap | passed, 8 legs, the longest 119.8 s. None of 13 passes closer than 0.30 m (0.301 m) |
| `030f412`, both cleared | `goal_check` | passed, 1.98 m away, arrived after 40.4 s |
| `030f412` | `lane_check` | passed, 11 legs, 0.187 m at the nearest while standing or slow. 1 of 15 passes closer than 0.30 m while driving (0.295 m): misses that target |
| `030f412` | `lane_check` again | passed, 10 legs, none of 13 passes closer than 0.30 m (0.300 m), 0.252 m while standing or slow |
| `030f412` | `arm_check --seed 1` | passed, both boxes, ready after 9.0 s each, placed in 9.2 and 11.1 s |
| `030f412` | `pile_check --mixed --standing 16` | passed, all 20 boxes within 0.3 mm and 0.1 degrees, ready after at most 9.1 s. Nobody taken for a person |
| `8d17410`, the way out as a new case | `goal_check --behind`, robot facing north | passed: it had room to step past the forklift. The case did not show the fault, so the robot now faces the forklift itself |
| `8d17410` | `goal_check --behind` | **failed**, as it should: 0.94 m from the person after the step, 60 s without moving, goal given up |
| `522c1e1` | `goal_check --behind` | passed, 1.34 m away when they walked on, arrived after 21.4 s |
| `522c1e1` | `goal_check` | passed, 2.12 m away, arrived after 45.0 s |
| `522c1e1` | `goal_check --stays` | passed, gave up after 60 s of waiting, never closer than 1.48 m |
| `522c1e1` | `lane_check` | passed, 10 legs, the longest 66.7 s. None of 12 passes closer than 0.30 m (0.302 m), 0.241 m while standing or slow |
| `522c1e1` | `lane_check` again | passed, 10 legs, the longest 68.5 s. None of 15 passes closer than 0.30 m (0.307 m), 0.175 m while standing or slow |

**The sixth trial round** on GitHub's machines, on `d30027b` (CI 52698320128, Checks 52698324034 and 52698327623), before the hand went down in a straight line. No contact in any run, 11 of 12 passed:

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|
| `pile` 1, 27 boxes | passed | 2.0 mm | 0.5° | 9.6 s in all three | 11.0 and 12.4 s | 12 of 27 | 0.52 |
| `pile` 2 | passed | 2.6 mm | 0.3° | | 11.9 and 34.4 s | 12 of 27 | 0.64 |
| `pile` 3 | passed | 1.0 mm | 0.2° | | 11.6 and 33.3 s | 12 of 27 | 0.63 |
| `pile-mixed` 1 | **failed** at box 14 | 4.5 mm (13 boxes) | 2.3° | | | | 0.83 |
| `pile-mixed` 2, 20 boxes | passed | 2.9 mm | 0.2° | 9.5 s | 11.3 and 14.3 s | 12 of 20 | 0.55 |
| `pile-mixed` 3 | passed | 2.6 mm | 0.1° | 22.6 s | 11.1 and 13.4 s | 12 of 20 | 0.38 |
| `deliver` | passed | | | 10.4 s | 10.3 and 11.7 s | | |
| `surprise`, `explore` | passed | | | | | | |
| `lane`, three times | passed, no leg failed | | | | | | |

- In `pile` 2 and 3 the robot once said "the boxes are not recognised, only the sign is". Those are the two longest times.
- `pile-mixed` 1 said "slots 4 to 12 were filled and are empty now" and "another box is missing from the pile". Blue 8 had moved by 5.1 mm, green 10 by 5.4, blue 13 by 2.9 mm and 2.4 degrees, red 3
  by 1.3. It looks like a box on the edge, but that is **not proven**.
- `pile-mixed` 3 lost the red box twice in a row while folding.
- `lane`: 1 of 17, 2 of 12 and 3 of 15 passes were closer than 0.30 m while driving, the nearest at 0.249, 0.283 and 0.201 m. That **misses** the target.

**The seventh trial round** on GitHub's machines, on `4bf4805` (CI 52708297237, Checks 52708301126 and 52708305165). No contact in any run, 11 of 11 passed:

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|
| `pile` 1, 27 boxes | passed | 1.6 mm | 0.3° | 10.2 s | 12.0 and 33.8 s | 18 of 27 | 0.76 |
| `pile` 2 | passed | 1.3 mm | 0.3° | 10.3 s | 12.0 and 28.0 s | 17 of 27 | 0.56 |
| `pile` 3 | passed | 2.9 mm | 0.3° | 10.5 s | 11.8 and 32.6 s | 17 of 27 | 0.72 |
| `pile-mixed` 1, 20 boxes | passed | 2.0 mm | 0.3° | 9.7 s in all three | 11.2 and 15.6 s | 11 of 20 | 0.67 |
| `pile-mixed` 2 | passed | 2.8 mm | 0.3° | | 11.2 and 14.3 s | 13 of 20 | 0.63 |
| `pile-mixed` 3 | passed | 2.6 mm | 0.2° | | 11.9 and 16.5 s | 15 of 20 | 0.43 |
| `deliver` | passed | | | 10.0 s | 10.0 and 10.5 s | none | |
| `surprise`, `fleet`, `scenario-0`, `dock-1` | passed | | | | | | |

In each `pile` run "the boxes are not recognised, only the sign is" came once. In `surprise` the robot noticed the blue box that the check takes from its hand, at (0.80, 0.04, 0.62). So the target for the area is met in
`deliver` and missed in every pile.

**The eighth trial round** on GitHub's machines, on `18bc067` (CI 52718636722, Checks 52718641313 and 52718645948). No contact in any run, 7 of 8 passed:

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|
| `pile-mixed` 1, 20 boxes | passed | 3.4 mm | 0.2° | 9.9 s | 11.7 and 14.5 s | 13 of 20 | 0.58 |
| `pile-mixed` 2 | passed | 3.5 mm | 0.3° | 10.3 s | 11.8 and 16.3 s | 14 of 20 | 0.50 |
| `pile-mixed` 3 | passed | 0.7 mm | 0.2° | 10.5 s | 11.2 and 13.4 s | 12 of 20 | 0.50 |
| `deliver` | passed | | | 10.6 s | 9.6 and 10.9 s | none | |
| `surprise` | passed | | | | | | |
| `lane` 1 | passed, 2 of 16 passes closer than 0.30 m (0.290 m) | | | | | | |
| `lane` 2 | **failed**, one leg given up after 101 s, the robot at (5.67, 5.46), the person at (6.38, 5.67) on the goal. 2 of 13 passes closer (0.279 m) | | | | | | |
| `lane` 3 | passed, 1 of 18 passes closer (0.223 m) | | | | | | |

**The ninth trial round**, on `e9c67e7`, with the slow start and without giving way (CI 52730687715, Checks 52730692147 and 52730696609). No contact in any run, 5 of 5 passed:

- `lane`: none of 14, 2 of 17 and none of 13 passes closer than 0.30 m while driving, the nearest at 0.302, 0.297 and 0.309 m. That **misses** the target by 3 mm.
- `deliver`: ready after at most 11.3 s, at the area 10.1 s on average and 11.1 s at most, 1 of 2 over 11 s: misses that target by 0.1 s. Speed 0.72.
- `explore` passed.

**The tenth trial round**, on `030f412` (CI 52746852483, Checks 52746857059 and 52746861240). No contact in any run, 9 of 9 passed: `lane` and `pile-mixed` three times each, `deliver`, `surprise` and `explore`.

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|
| `pile-mixed` 1, 20 boxes | passed | 0.7 mm | 0.1° | 10.1 s | 11.4 and 13.8 s | 11 of 20 | 0.56 |
| `pile-mixed` 2 | passed | 2.4 mm | 0.2° | 9.9 s | 11.1 and 14.1 s | 8 of 20 | 0.53 |
| `pile-mixed` 3 | passed | 2.4 mm | 0.3° | 9.8 s | 11.3 and 13.5 s | 12 of 20 | 0.44 |
| `deliver` | passed | | | 11.4 s | 9.7 and 11.4 s | 1 of 2 | 0.63 |
| `lane` 1 | passed, 2 of 14 passes closer than 0.30 m while driving (0.293 m) | | | | | | |
| `lane` 2 | passed, 2 of 12 passes closer (0.291 m) | | | | | | |
| `lane` 3 | passed, none of 16 passes closer (0.302 m) | | | | | | |

**One extra final round**, on `54c4d00` (CI 52759094432, Checks 52759099558 and 52759104393). It was declared before it started, and no run was repeated or left out. No contact in any run. It did **not pass**: 16 of 17
checks passed, `lane` failed 1 of 3.

| Run | Result | Furthest from its slot | Most turned | Ready, at most | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|
| `pile` 1, 27 boxes | passed | 3.9 mm | 0.2° | 10.0 s | 11.9 and 15.1 s | 22 of 27 | 0.59 |
| `pile` 2 | passed | 2.1 mm | 0.3° | 9.9 s | 11.2 and 13.3 s | 15 of 27 | 0.66 |
| `pile` 3 | passed | 1.9 mm | 0.2° | 10.2 s | 11.9 and 36.9 s | 13 of 27 | 0.65 |
| `pile-mixed` 1, 20 boxes | passed | 1.3 mm | 0.2° | 10.7 s | 11.4 and 13.2 s | 14 of 20 | 0.64 |
| `pile-mixed` 2 | passed | 2.3 mm | 0.3° | 10.0 s | 11.0 and 13.5 s | 10 of 20 | 0.52 |
| `pile-mixed` 3 | passed | 1.0 mm | 0.3° | 9.8 s | 11.3 and 13.5 s | 13 of 20 | 0.44 |
| `deliver` | passed | | | 11.4 s | 9.7 and 11.6 s | 1 of 2 | 0.58 |
| `lane` 1 | passed, none of 14 passes closer than 0.30 m while driving (0.316 m) | | | | | | |
| `lane` 2 | **failed**, the last 3 of 9 legs given up. None of 11 passes closer (0.313 m) | | | | | | |
| `lane` 3 | passed, none of 13 passes closer (0.302 m) | | | | | | |
| `explore` 1 to 3, `surprise`, `scenario-0`, `dock-1`, `fleet` | passed | | | | | | |

- **Met:** ready to drive within 12 s, 0.30 m from people while driving, and how straight the piles stand.
- **Missed:** 11 s at the area, by 88 of 143 boxes.
- **Known fault, repaired after this round: in the way of somebody and no room to leave.** In `lane` 2 the robot had driven past its goal at (6.3, 5.6) and stood at (7.32, 6.0), 0.31 m from the forklift. The person at (6.54, 5.60)
  wanted to go that way. The robot had stepped away from them as far as there was room, but was still so near that they stood still. Then it waited for them to walk on, three times for 60 s. Giving way helps
  only if the robot gets out of the way, and here it has to drive round them instead: see "Making room" under "Giving way at the goal". On this driving code `lane` passed 5 of 6 runs in the tenth and this round, before this branch 3 of 4.

**The passes near people**, from the runs above in which the place of everybody was written down all the time:

- **Beside somebody who stands on the goal**, a fault of the new navigation. In the failed `lane_check` on `4bf4805` the person had stopped at (-4.93, 5.60), on the goal. The free place nearest to it was right
  beside them. The robot drove past at 0.15 m, turned there on the spot to 0.038 m, and the leg was given up. The first repair asked the camera's tracker whether somebody is there. It hardly ever took
  effect: only 79 of 3855 messages of the tracker held anybody at all. In the eighth trial round a leg failed the same way, so it is replaced by "Giving way at the goal" below.
- **Giving way at the goal**, what replaces it. The robot stopped 0.6 to 0.7 m in front of whoever stood on its goal, and they wait while it is within 0.9 m ahead of them: both waited.
  - **What it does.** Somebody stands on the goal if the lidar sees two things as narrow as legs, 0.15 to 0.35 m apart, within 0.65 m of it. From the side one leg hides the other for up to 7 s, so one leg is
    enough to keep somebody known. Then the robot stops, 1.8 to 2.2 m before the goal if it knows by then. If it is nearer, it drives straight away from them, without turning, until it is 1.8 m from the
    goal or something is in the way. There it waits, and drives on as soon as nobody is on the goal. After 60 s of waiting the leg fails. Boxes, piles, tables and marks on the map are handled as before.
  - **Shown on purpose, `goal_check`.** Somebody stands on the goal and walks on only when there is room. As first written it asked for the arrival alone, and the navigation of before **passed** that: it stood 0.77 m
    from the person for 22 s, until one of Nav2's recoveries happened to move it away. That is luck, so the check also asks that the robot has stopped more than 0.9 m away. With that the old
    navigation fails and the new one passes: 1.98 m away. With `--stays` nobody ever leaves, and the drive has to end by itself.
  - **The goal stayed blocked after they had left.** In the failed `lane_check` on `c184766` the robot gave way three times and the person left, but the camera's marks of them stayed on the costmap at the goal. The free
    places beside it were not near enough, and the leg ran out of its six retries. Clearing the global costmap after the wait was not enough. No leg failed any more, but some took up to 120 s. The local
    costmap, written down once a second, showed why: with the person gone it still had about 300 blocked cells at the goal 21 s later, where the global one had none, so the controller could not follow
    the path. Now both are cleared after the wait. No leg failed in the two runs after that, a leg took 39.2 and 40.6 s instead of 45 to 64 s, and the longest 66 s.
  - **Low things stay.** Boxes and pallets on the floor that the camera no longer sees are kept by a node of their own. The costmap marks them again from its last message in the first update after a clearing, and the
    controller waits for that update. A unit test shows it.
  - **Making room.** A step helps only if it gets the robot out of the way. With the forklift in front it did not, and then robot and person waited for each other. So if the robot is still within 1.1 m of
    them after the step, it looks in its scan for a free place 1.4 m from them, turns there and drives to it in a straight line. The line has to keep 0.8 m from the person, or what there is already, and
    0.42 m from everything else. Within 0.75 m of somebody it does not turn at all. If there is no such place, or somebody comes nearer than 1 m while it waits, the usual recoveries follow at once
    instead of 60 s of waiting. `goal_check --behind` puts the robot between the person and the forklift: the navigation of before fails there, the new one passes.
  - **Boxes are no people.** Two boxes of an upper layer with a gap between them look like legs, and the nearest such pair was 0.68 m from the building place, only 3 cm outside the 0.65 m that count. But legs
    stand alone: in at least 9 of 10 recorded scans nothing else was within 1 m of them, while boxes always had something within 0.5 m. So a pair with anything else within 0.6 m of its middle is nobody.
    With that no pair is left anywhere in the recordings of fifteen piles, not only near the goal, and in the two aisle runs used as a control the person is found on the goal in 227 of 1077 scans, as many as
    before. Unit tests hold three of the box pairs and two of the people. Somebody who leans on a table or a pile is not seen as a person at the goal by this rule, but is still an obstacle.
- **Setting off with somebody behind it**, much reduced. In the passes of these three runs that were closer than 0.30 m while driving, but for the one above, the robot had arrived, the person had come up
  behind it and stood still, 0.8 to 0.9 m from its middle and 125 to 145 degrees off its nose. The robot set off for the other end at 0.21 to 0.36 m/s, and its rear corner swung towards them. The zone in
  which it does at most 0.15 m/s ends at its rear edge. The code for this is that of `main`. Most of the six passes in the sixth trial round lie at the ends of the aisle as well, so the
  same is likely there, but **not proven**.
- **Slowly while legs are near.** The camera and so the tracker do not know the person behind the robot: in none of the recorded passes with somebody behind it was the person in `people/tracks`. The lidar
  does. Legs are narrow and stand in front of what is beside them: at most 0.35 m wide, while a table, a wall and a pile are wider. On the recorded scans of the three runs that finds the legs in all
  1050 scans with somebody closer than 0.30 m, 553 of them behind the robot. In a delivery and a mixed pile it would have slowed the robot in 2 of 3884 scans. A box that stands alone passes for a
  leg. On `e578777` the controller drives the same curve at no more than 0.15 m/s while legs are within 0.45 m of the robot (0.13 m from legs to body, 0.30 m, 2 cm for slowing down). Turns on the spot are as
  fast as before, and a person who stands is still passed at 0.15 to 0.2 m in such a turn.
- **What it changed.** Two runs before and two after, seed 1: passes closer than 0.30 m while driving 4 of 31 before and 2 of 28 after, the nearest 0.222 and 0.299 m. No leg failed in any of the four, and a
  leg took 36.0 and 42.0 s before, 38.4 and 36.9 s after. The target is still missed, by 1 mm twice. In the delivery the boxes were ready after 9.7 and 10.3 s (before: 10.1 and 8.9 s) and placed in 8.9 and
  11.5 s (7.8 and 9.8 s), and something like a leg was near in 7 of
  2726 scans, so the difference is not from the slow start. It took 175 s to find the table instead of 101 s, because the robot searched the other way round, 80 m instead of 37 m. In
  earlier runs that was 54 to 229 s.

**Nav2's planner crashed** in `surprise`, `explore` and `pile`, each time with damaged memory. The cause is in Nav2: its `ObstacleLayer` has one laser projector
for all laser scans it listens to. The projector keeps a table of sines for the last shape of scan and makes it anew when the next one has another number of
beams, and two threads do that without a lock. The global costmap here listened to three scans, of 540 and 405 beams, since the robot
has two lidars. Fed with such scans, the released planner crashed 5 times out of 5 within 19 s. With the same number of beams in all of them it survived 5 times out
of 5, each 25 s and about 44,000 scans. Now the two lidars reach the global costmap as points (`/lidar_front/points`, `/lidar_rear/points`), which need no
projector, and only `/scan` is a laser scan. The same test with the points in place: 5 of 5 survived 25 s and about 44,000 scans each. With the three scans it
crashed again, after 2 s.

## Wheels

`/cmd_vel` -> `command_stamper` -> `diff_drive_controller` -> `ros2_control` -> two velocity-controlled wheel joints in
Gazebo (`gz_ros2_control`). The arm's controllers run in the same controller manager. With two robots,
each has a controller manager in its own namespace.

- The controller takes only `TwistStamped`, the Nav2 nodes here publish `Twist`. `command_stamper` passes every command on
  once and repeats nothing, so the controller's timeout works: 0.5 s after the last command the wheels brake.
- Odometry comes from the wheel encoders. In the simulator these are exact, so the topic is diverted to `sensor_model`,
  which adds calibration errors and noise before the estimator sees it.
- The controller takes the wheels' speed from the speed interface (`position_feedback: false`). Worked out from
  positions, at 100 Hz in a simulator that steps every 4 ms, it was noisy and 0.529 m/s at a true 0.500. Every check
  still passed, but the position on the map was off by 0.05 to 0.06 m instead of 0.03: the estimator uses the speed.
- `ros2 run rover_benchmark wheel_check` drives the base alone and compares it with ground truth. Simulated, before (Gazebo's drive
  plugin) and after: the same speeds, 90 percent of 0.5 m/s after 0.33 and 0.36 s. When the commands end at 0.5 m/s, the
  plugin drove on for as long as the test watched (4 s); now the robot stands after 0.8 s and 0.31 m.
- A wheel's collision shape is only 4 mm wide, so that it touches the floor in its middle, as a rounded tyre does. Over
  the full 4 cm the simulator picked one edge or the other, depending on the load: without the arm the robot turned
  11 % faster than asked, and a correction for that made it turn 9 % too slowly in a curve with the arm. Now 1.0 rad/s
  asked is 1.01 without the arm and 1.00 with it, and the encoders are less than 1 % off in a turn instead of 10 %.
- The timeout counts simulated time, as Gazebo without a graphics card pauses for up to 0.7 s of real time while it
  draws. With the world frozen for 2 s the wheels turned on at the same speed; at a quarter of the speed they braked 0.60
  simulated and 2.4 real seconds after the last command.
- When a program between planner and wheels dies, the robot stands within 0.6 m: 12 of 12 runs of `link_check`, see
  [the safety chain](ARCHITECTURE.md#the-safety-chain).

## Interfaces

| Name | Type | Producer |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `scan_merger`, 10 Hz, from `/lidar_front/scan` and `/lidar_rear/scan` |
| `/lidar_front/points`, `/lidar_rear/points` | `sensor_msgs/PointCloud2` | `scan_merger`, 10 Hz, where the beams of each lidar end, for the global costmap |
| `/camera_head/look` | `std_msgs/String` | whoever needs a view: `driving` or `down` |
| `/camera_head/state` | `rover_interfaces/CameraHead`, latched | `camera_head`: view, moving or not, since when, pose |
| `/imu/data` | `sensor_msgs/Imu` | IMU, 100 Hz |
| `/imu/unbiased` | `sensor_msgs/Imu` | `gyro_bias`, input of the EKF; bias learned at standstill |
| `/wheel/odometry` | `nav_msgs/Odometry` | wheel encoders, 30 Hz |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF |
| `/camera/image_raw`, `/camera/camera_info` | image, info | RGB-D camera |
| `/camera/points` | cloud | `depth_filter`: the depth picture without the robot itself |
| `/wrist_camera/image_raw`, `/wrist_camera/camera_info` | image, info | camera at the wrist, only while the arm looks through it |
| `/cmd_vel` | `geometry_msgs/Twist` | after smoother and collision monitor; the wheels stop 0.5 s after the last one |
| `/wheel_controller/cmd_vel` | `geometry_msgs/TwistStamped` | `command_stamper`, the same command for the wheel controller |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster`, wheels and arm; 25 Hz, 100 with the arm |
| `/battery_state` | `sensor_msgs/BatteryState` | simulated battery, 2 Hz and when charging starts or ends |
| `/ground_truth/odom` | `nav_msgs/Odometry` | benchmark only |
| `/voice/audio_in` | `rover_interfaces/AudioChunk` | console or file player, 16 kHz mono int16 |
| `/voice/transcript` | `std_msgs/String` | speech to text; also accepts typed text on `/voice/text_in` |
| `/voice/command` | `rover_interfaces/VoiceCommand` | intent parser |
| `/voice/say` | `std_msgs/String` | anything that wants the robot to speak |
| `/voice/audio_out` | `rover_interfaces/AudioChunk` | Piper |
| `/people/detections` | `vision_msgs/Detection2DArray` | people node, 5 Hz: boxes in the image |
| `/people/tracks` | `rover_interfaces/PersonArray` | people node, 5 Hz: positions and velocities in `map` |
| `/places` | `rover_interfaces/PlaceArray`, latched | place registry |
| `/places/save` | `rover_interfaces/srv/SavePlace` | place registry |
| `/charging_dock` | `geometry_msgs/PoseStamped`, latched | place registry; where to stand to charge, in `map` |
| `/detected_dock_pose` | `geometry_msgs/PoseStamped` | place registry; the same from the current view of the sign |
| `/dock_robot`, `/undock_robot` | `nav2_msgs/action/DockRobot`, `UndockRobot` | docking server |
| `/explore` | `rover_interfaces/action/Explore` | explorer |
| `/goal_update` | `geometry_msgs/PoseStamped` | mission node, the moving goal while following |
| `/arm/handle` | `rover_interfaces/action/HandleBox` | arm node: pick, place, stow |
| `/arm/state` | `rover_interfaces/ArmState`, latched | arm node: folded or not, which box is held |
| `/arm/view` | `rover_interfaces/ArmView`, 10 Hz | arm node, only while somebody listens: stage, joints, planned path, target, vacuum |
| `/mission/status` | `rover_interfaces/MissionStatus`, latched | mission node |
| `/engineering/view` | `rover_interfaces/EngineeringView` | engineering node, 5 Hz and only while somebody listens |
| `/zones/request` | `rover_interfaces/ZoneRequest` | console |
| `/zones/list` | `rover_interfaces/ZoneArray`, latched | zones node |
| `/inventory/list` | `rover_interfaces/InventoryItemArray`, latched | inventory node |
| `/night_patrol/report` | `rover_interfaces/PlaceVisitArray`, latched | nightwatch node, the latest visit of every place |

### Definitions

- `AudioChunk`: `std_msgs/Header header`, `uint32 sample_rate`, `bool last`, `int16[] samples`
- `VoiceCommand`: `std_msgs/Header header`, `string transcript`, `uint8 action`, `string place`,
  `float32 confidence`, `string[] stops` (every place in order when there are several; on
  `UNKNOWN` with "charge" among them, an order that mixes charging with others), `string item`
  (for `DELIVER`, which box); actions
  `UNKNOWN=0 GO_TO=1 EXPLORE=2 STOP=3 PAUSE=4 RESUME=5 REMEMBER=6 STATUS=7 LIST_PLACES=8
  RETURN_HOME=9 PATROL=10 CHARGE=11 FOLLOW=12 DELIVER=20`
- `Place`: `string name`, `geometry_msgs/Pose pose` (where the robot should stand, in `map`),
  `uint8 source` (`TAG=0 VOICE=1 START=2`), `uint32 observations`,
  `float32 sign_distance` (from there to the sign, 0 without one)
- `PlaceArray`: header, `Place[] places`
- `Person`: `uint32 id`, `geometry_msgs/PoseWithCovariance pose`, `geometry_msgs/TwistWithCovariance
  twist` (along the axes of `map`), `float32 confidence`, `float32 unseen` (seconds since the camera
  last saw them; above 0 the position is a prediction)
- `PersonArray`: header (time of the image, frame `map`), `geometry_msgs/Pose robot`,
  `Person[] people`; also published when nobody is there
- `EngineeringView`: header, the motions the controller considers and the chosen one as points, the speed asked for and let
  through, rate and age of every input, real-time factor, camera projection; see the comments in the `.msg` file
- `MissionStatus`: header, `uint8 state` (`IDLE=0 NAVIGATING=1 EXPLORING=2 PAUSED=3 SUCCEEDED=4
  FAILED=5 DOCKING=6 CHARGING=7 UNDOCKING=8 FOLLOWING=9 HANDLING=20`), `string place`,
  `float32 distance_remaining` (to the person while following), `string detail`,
  `string[] remaining` (the stops after `place`), `uint32 person` (id of the person followed, 0 for
  nobody)
- `Zone`: `uint8 kind` (`KEEPOUT=0 SLOW=1`), `geometry_msgs/Point min`, `max` (corners, in `map`)
- `ZoneArray`: header, `Zone[] zones`; `ZoneRequest`: `uint8 op` (`ADD=0 CLEAR=1`), `Zone zone`
- `InventoryItem`: `string name`, `geometry_msgs/Point position`, `string where` (in words),
  `builtin_interfaces/Time seen`, `uint32 sightings`; `InventoryItemArray`: header, `InventoryItem[] items`
- `PlaceVisit`: `string place`, `uint32 visit`, `builtin_interfaces/Time taken`, `bool compared`,
  `geometry_msgs/Point[] appeared`, `gone`, `sensor_msgs/CompressedImage photo`; `PlaceVisitArray`:
  header, `PlaceVisit[] visits`
- `SavePlace.srv`: `string name`, optional pose (`bool use_current_pose`) -> `bool success`, `string message`
- `Explore.action`: goal `string until_place` (empty means the whole building) -> result
  `bool complete`, `float32 explored_area`; feedback `float32 explored_area`, `uint32 frontiers`

## Behaviour

- **Go to a known place:** navigate, announce arrival.
- **Go to a place not seen yet:** say so, explore until its sign is seen, then go there.
- **Several places:** visits them in the order given and says what comes next. An unreachable one is
  skipped, and said to be. If any name in the list is unclear, ask and do not drive.
- **Patrol:** the same, round after round until told to stop; without names, all known areas.
- **Pause, stop:** pause keeps the remaining stops, stop and any new command clear them.
- **Stop:** cancels everything at once. It is recognised before any other intent.
- **Remember this as X:** stores the current pose under a spoken name.
- **Return home:** goes to where the robot was switched on.
- **Follow me:** follows the nearest person in view and says where that person is, so that a wrong
  choice is noticed. With nobody in view it says so and stays. A low battery ends following and the
  robot says so; when it is charged it does not go and look for somebody from long ago.
- **Go charge:** drives to the charging station and docks; looks for the station first if it has not
  been seen. "Go to the charger" only drives there.
  "Go to area A, then charge" is two orders: the robot asks for one at a time and does neither.
- **Any goal while docked:** undocks first, also between two stops.
- **Battery low** (20 %, a parameter): says so, puts the task off and goes to charge. When full it
  offers to carry on with the task. If the station is not known yet it only warns, and goes once it
  has seen the sign. After "stop" or "pause" it warns and stays where it is, and a task given with a
  low battery is finished first: the person has the last word. "Don't charge" cancels it.
- **Battery low on a patrol:** a patrol is never finished, so one given with a low battery charges at
  the next stop. When full the robot goes on by itself with the stop it was heading for and the rest
  of the round, unless it was told to pause: then it waits for "carry on". Stop forgets the patrol.
- **Charger lost or docking failed:** tries once more, then says so. "Carry on" then goes on with
  the task that was put off.
- **No battery data** for 5 s: the level counts as unknown, in the console too. The robot says so and
  does not go to charge because of an old value.
- **Unclear command:** ask again; never guess a destination below the confidence threshold.
- **A place, but no order understood** ("pilted the coffee corner"): asks "Did you mean I should go to coffee corner?" and
  sets off only after a clear "yes" within 10 s. "No", stop, any other sentence or silence drops the question. It asks only
  if exactly one known place was named and no "not". What it was doing goes on meanwhile. There is no echo cancellation, so
  a sentence that begins like its own question is never an order. With two robots an order for the other one drops it too.
  While a question is open, the name of a place on its own is asked about as well: where there is a "north corner", a spoken "no"
  is often heard as that.

## People

`rover_people` looks at five images a second. Each box of the network is given a position by the
depth camera: of the points inside it, the nearest group that makes up a good part of the box is the
person, so a wall behind them or a shelf edge in front does not count. Where the depth camera does not
reach (beyond 5 m, and 15 degrees at either side) the lidar's hits on the legs stand in. Points that
belong to somebody nearer do not count, nor do points so far away that the box would have to be a
giant, and a person with too few points left is not placed at all. Nor is a box that ends less than 1.1 m above the
floor at that distance, unless the edge of the picture cuts it off: from the mast the network takes coloured crates
under a shelf for people, with scores of up to 0.59, and the robot once followed them. Whoever sits or crouches is
therefore not followed; the lidar and the depth camera see them as an obstacle all the same. Points and box
are put on the map with the transforms of the time the image was taken, not of the time it was
processed.

The tracker keeps one constant-velocity Kalman filter per person and assigns all detections at once
(Hungarian algorithm, gated by the Mahalanobis distance). A person is reported after three
detections, and for up to 2.5 s without one, with a growing covariance. Position, velocity, both
covariances and `unseen` are in the message, which is what a costmap layer needs to predict where
people will walk.

Measured with `people_check` in `world_quality:=high`: three people who cross and hide one another,
the robot standing and then looking from side to side. "Walking" is the same with the people of
`feat/realistic-look`, who move their legs, measured before the last changes to how half hidden and
very near people are placed.

| | `high`, 120 s | walking, 90 s |
|---|---|---|
| Visible people detected, 2 to 5 m | 100 % of 1021 | 99 % of 772 |
| 5 to 8 m | 99 % of 74 | 97 % of 61 |
| 8 to 10 m | 55 % of 49 | 46 % of 35 |
| beyond 10 m | 3 % of 335 | 3 % of 260 |
| False boxes, false tracks | 3 in 600 images, 0 | 2 in 450 images, 0 |
| Visible people within 8 m with a track | 99 % | 99 % |
| Position error, median and 95 % | 0.08 m, 0.13 m | 0.08 m, 0.13 m |
| ... while hidden, predicted | 0.24 m, 0.77 m | 0.27 m, 0.81 m |
| Velocity error of walkers, median and 95 % | 0.06 m/s, 0.44 m/s | 0.06 m/s, 0.42 m/s |
| Id switches | 9 | 3 |

The new robot looks from 1.15 m up and 20 degrees down, one trial run (`high`, 120 s): people detected at 2 to 6 m 98 to 100 %, at 6 to 8 m 79 % of 48,
at 8 to 10 m 16 % of 51; 98 % of the visible people within 8 m with a track; position error 0.09 m and 0.13 m; 7 id switches. So it
sees less far. **False boxes: 276 in 600 images, no false track.** 271 of them are one and the same: a rack's post, cut off by the left edge of
the picture, that the network takes for a person as long as the robot stands there.
Until this run the check worked out the direction of a box as if the camera looked level; it now uses the box's middle. That changes little: on the
same images the old way counts 283.

Processor time of the whole node, from `people_cpu`, a recording played at real speed on a 4-core
cloud machine: 0.30 cores at 5 Hz. The larger network, YOLOX tiny, needs three times as long per
image (92 ms instead of 31 ms) and sees only a little farther.

### Following

Whoever talks through the console is not in the building, so "me" is the nearest person within 6 m
that the camera sees. Distances are from the middle of the robot to the middle of the person.

| Phase | What happens | Ends |
|---|---|---|
| Standing | No goal at all, so nothing can push towards the person. Turns if they walk round it. | farther than 1.7 m |
| Chasing | Nav2 with its own tree, `rover_navigation/behavior_trees/follow.xml`: the goal lies 1.3 m in front of the person and moves with them, up to 0.45 m further ahead behind somebody who walks away | end of the path, or nearer than 1.25 m |
| Waiting | 1.5 s without the person, and somebody stands in between: says so, stands and keeps looking there | person seen again; way clear for 1.5 s without them, or 20 s in all: goes to look |
| Going | 1.5 s without the person, nobody in between: says so, drives to where they were last seen | there, or as near as it gets |
| Looking | One full turn, first to the side they went | person found, or gives up and says so; waits if somebody stands in between |

A person who comes back after a long time has a new track. If exactly one new track appears within
2 m of where the person was lost, not much nearer to the robot, and it was never seen beside them, the
robot takes it for the same person and says that it only thinks so. Anybody else is never followed.
A camera that has been silent for 3 s ends following, and so does a way that has been blocked for
10 s, or 30 s if somebody stands in it. The network does not recognise anybody nearer than about 0.7 m,
so somebody that near who drops out of view counts as still in the way. Stop works in every phase; pause keeps the person in mind.

People leave traces in the maps: SLAM keeps those of somebody who stood still, and the depth camera's
marks are not all cleared again. Following leads right through them. So the live lidar overrules the
SLAM map in the global costmap, and the follow tree has both costmaps forget older marks before each
plan, except in the local costmap within 0.8 m of the robot.

Measured with `follow_check` in `world_quality:=high`, judged by ground truth. No collisions in any run:

| Walk | Runs | Result |
|---|---|---|
| `aisle`: somebody else crosses in between | seeds 1, 2, 3 | right person 100 % of the time; distance 1.45 m at least, 1.60 to 1.74 m typically, 1.5 m when the person stands; stands 0.22 to 0.31 s after "stop following" |
| `vanish`: the person hurries out of sight | seeds 1, 2, 3 | says so, searches where they were last seen, gives up and says so |
| `vanish_stop`: "stop" in the middle of the search | seeds 1, 2 | stands after 0.30 and 0.38 s |
| `back`: the person turns round and walks up | seeds 1, 2 | stands still, 0.88 m at the nearest |

![The robot follows a person while somebody else crosses](images/follow/follow.jpg)

The picture and the [clip](images/follow/follow.mp4) (22 s, real speed) show the `aisle` run with seed 2,
rendered afterwards from its recorded poses with `film_render`. The people of this world do not move
their legs.

With the arm (`follow_check --arm`, `aisle`, one run): the same, 1.49 m at least and 1.81 m typically,
0.29 s to the stop. A box in the grip stays there while the robot follows, and "stop" freezes arm and base.
A delivery ends following, and following ends a delivery. If the battery runs low while following with a
box, the robot goes to charge with it, because the box has no destination.

The person walks at 0.45 m/s and the robot drove at most 0.6 m/s then (0.8 m/s now), so it caught up slowly. It was more
than 2 m behind for about half of the `aisle` walk: at the start, while it waits for the one who crosses, and
when the person sets off again.

An earlier `vanish` run with seed 2 failed: with the passer-by right in front of it, the robot believed
it had found the lost person again five metres away. It did not happen again. The likely cause, somebody
near placed at the wall behind them, is fixed and has a test, but was not proven for that run.

## Arm

`arm:=true` (`make demo ARM=1`) adds a six-joint arm with four suction cups, a table with a sign ("pick-up table")
and three cardboard boxes with coloured tape. "Bring the red box to area B" drives to the table, or explores until it is
found, picks the box and puts it into the square on the floor in front of the sign of area B, beside or on what is piled up there. "Put it down" and "pick up the blue
box" work too.

![The arm picks the red box from the table and puts it on the floor, simulated, twice the simulated speed](images/robot-arm/pick-and-place.webp)

The clips and most pictures of the arm show earlier hands with two fingers, the clips boxes that still had tags.

- **At the front.** The shoulder stands 0.42 m high and 0.21 m ahead of the robot's middle, so the arm's reach begins where the work is. With
  the hand pointing down it gets to boxes on the table from 0.32 to 0.84 m and to the floor from 0.38 to 0.91 m from the robot's middle.
  It does not get to the upper levels of the racks.
- **Seeing without codes.** The boxes are ordinary parcels: cardboard, coloured tape all the way round, a small shipping label
  (`cartons.py`). They carry no tag; areas, table, charger and the goods in the racks keep theirs. `boxes.py` finds a box in
  four steps, without a trained network:
  1. The colour of the tape says where in the picture to look, and which box it is.
  2. A cuboid of known size is moved until the edges of its tape, projected into the picture, lie on the edges found there, to
     a fraction of a pixel (Gauss-Newton from six starting angles, bad edges count little). That gives position, height and turn. If
     only a cuboid on its side fits, the box has fallen over.
  3. Where the depth picture shows the same sides, their distance replaces the one estimated from the size in the picture. If it
     shows something else there, it is not a box.
  4. A box has cardboard on both sides of its tape and stands on the floor or at the height of the table (`surfaces` in `arm.yaml`).
     The racks are full of cardboard with a red strip and blue steel: in a delivery the robot took one of them for a box it had
     dropped, and without this step a camera looking round the detailed hall found 43 boxes that were none in 192 pictures.

  Poses are the median of at least four looks and are kept in `odom`, because the hand covers a box before it grips it.
- **Why not from the depth picture alone,** with the table top removed first and the rest fitted with a cuboid? It does not say which of
  the boxes is the red one, and boxes that stand close together are one lump. It is the better ruler, and is used as one.
- **Measured** (simulated, detailed world, `ros2 run rover_benchmark box_check`): a still copy of the camera on the mast looking down, 108 arrangements:
  0.5 to 1.7 m from the camera to the box, turned by 0 to 45 degrees, three colours, two neighbours 3.5 cm away, the end of the table,
  the floor. Right is within 1.5 cm and 5 degrees of the simulator's truth.

  | | Right | Largest error of these |
  |---|---|---|
  | On the table | 71 of 72 | 1.0 mm, 0.8 degrees |
  | Between two neighbours | 12 of 12 | 0.7 mm, 0.4 degrees |
  | End of the table | 12 of 12 | 0.8 mm, 0.4 degrees |
  | On the floor | 12 of 12 | 1.0 mm, 1.3 degrees |

  With 1 % of noise in the depth picture the numbers are the same. The camera of the robot before, 0.21 m above the floor, was up to 7 mm off.
  **Known limits:** the green box straight ahead at 0.5 m was not found. Of 24 lying boxes 17 were recognised as such, and none was taken for a
  standing one. The others turn their lid or underside towards the camera, where there is no tape; then the robot says that it does not
  see the box. From the mast the tape of a box on the floor is only about 4 pixels high; in the shadow of a sign its colour was
  outside the limits, and the robot said of a standing box that it does not stand. The limits are wider now.
- **What looks like a box** (`box_check --hall 1.5`, detailed world): the camera looks round from 119 places all over the hall in eight
  directions, with the people in it. In 5 of 952 pictures something else was taken for a box, each time 3.8 to 5.2 m away.
- **What it cannot do.** It knows three colours, each with one size (`items.sides`, `items.heights` in `arm.yaml`). Two boxes of the same colour would be mixed up, a parcel with a red strip that
  stands on the floor and has the right size would be taken for the red box, the light in the hall is steady, and a box whose tape is mostly hidden is not found.
- **Driving up.** One turn at most, then straight ahead to the nearest place from which the arm reaches the box, by odometry, sent
  through the velocity smoother and the collision monitor like every other motion. If the table was seen, its sign is within 1.8 m and the box is in view, the
  mission does not send Nav2 to the table first (`GO_THERE` is the arm node's answer when they are not). `approach.py` calculates the way:
  the bumper stays 2 cm before the table, and the box may be up to 50 degrees to the side of the arm. If that does not work out, the
  robot moves sideways to the place in front of the box, 0.49 m from the table, at most 0.6 m away; otherwise Nav2 takes it there.
- **Putting down.** Into the square on the floor before the sign, see [Piles](#piles). The charging station has none: there the box goes 0.22 m
  in front of the sign, or beside that, up to 0.36 m away, if the depth camera sees something there.
- **Moving.** Poses with the hand pointing down have a closed-form solution, so every grasp uses the same posture.
  Between them the arm takes the straight way through its joint angles: shoulder, elbow and wrist then always add up to half a
  turn, so the hand stays upright. If MoveIt finds a collision on that way (table, floor, neighbouring boxes, the robot itself), the arm draws back
  first, and only if that is blocked too does MoveIt plan a free way. Straight lines down and up are calculated the same way.
  Its free ways (OMPL) turned the wrist on the way: with them the hand leaned by up to 15.6 degrees and the box turned by up to 28 degrees
  in the grip; with the straight way, on the same delivery, by 0.5 and 3.9 degrees (simulated, one run each).
- **Moving quickly.** All joints turn with up to 3.1 rad/s, with 8 to 14 rad/s². `timing.py` rounds off every corner of the speed by averaging the
  distance over a short window, twice. A long window costs time itself, a short one asks for more acceleration, so it takes the quickest of six. What
  needs no check in between is one motion: unfolding while the robot drives up, up and folded in one go while it backs away. Folding or
  unfolding takes 1.4 s instead of 3.2 s.
  **Near people nothing is faster than before**: with somebody within 2.5 m, or when the tracker is silent, the old limits hold, and arm and base move one after the other.
- **Motors.** A test (`dynamics.py`, Newton and Euler with the masses of the model) asks for less than 70 % of what each motor may give, with a box of 1 kg:

  | Joint | Needed, 0.35 kg | Needed, 1 kg | Limit in the model | Motor of that class |
  |---|---|---|---|---|
  | Pan | 6.0 Nm | 8.9 Nm | 17 Nm | RobStride 02: 17 Nm peak, 6 Nm rated, 405 g |
  | Shoulder | 14.8 Nm | 20.7 Nm | 60 Nm | RobStride 03: 60 Nm peak, 21 Nm rated, 900 g |
  | Elbow | 5.5 Nm | 8.5 Nm | 17 Nm | RobStride 02 |
  | Roll, wrist, tool | 0.7 Nm | 1.5 Nm | 5 Nm | a small actuator of about 5 Nm, none chosen |

  The motor numbers come from a dealer's guides ([03](https://openelab.io/blogs/learn/what-is-robstride03-qdd-60n-m-actuator),
  [02](https://openelab.io/blogs/learn/robstride02-qdd-17n-m-joint-motor-module-complete-technical-guide)), not from data sheets.
- **Looks only.** The hand's cover, plate and cups with their bellows (`build_gripper.py`) and the cable with its clips
  (`build_cable.py`) are meshes. Collision shapes stay plain boxes and cylinders, masses are unchanged. The cable is one piece per
  link that ends inside the next joint, so it does not bend or drag. Gazebo has no sound: `film_sound` makes the motor hum
  of a film from the recorded joint speeds. The tone is invented, when and how fast it hums is not.
  [Clip with sound](images/arm-looks/pick-with-sound.mp4): a live simulator run, the sound added afterwards.

  ![The arm lifts one of three parcels with coloured tape, simulated](images/arm-looks/lifting.jpg)

- **Four suction cups** hold a box by its lid. `rover_suction` is a Gazebo plugin of our own, for the reason that a box in the simulator
  must not be held better than a real one:
  - *Nothing is held from a distance.* All four lips have to lie on the lid, completely, within 2 mm and 0.1 rad. One that sucks air empties all.
    The box stays where it is and is never moved to the hand.
  - *What they pull.* A cup has a lip of 30 mm and an inner diameter of 26 mm, so 5.31 cm² under vacuum. An ejector gets about 40 kPa on cardboard, which lets
    air through (60 to 80 on plastic). That is 40 000 Pa x 5.31 cm² = 21 N for each cup, 85 N for four: 8.7 kg hanging still in the middle.
  - *When they let go.* The plugin adds up weight, inertia and everything that touches the box, 20 ms averaged. The cups share it like four springs, so
    a pull beside the middle peels one edge first; as soon as one cup gets more than its 21 N, all let go. Sideways and against twisting only friction
    holds, 0.5 for rubber on cardboard.
  - *The robot knows only the vacuum*, as a real one would from its pressure sensor. It builds up in 0.05 s. Below half of it the box counts as lost, and the mission says so.
  - *Heavy boxes are moved more gently.* `grip.py` slows a motion down until it asks for at most a quarter of what the cups hold. The arm shakes: with 0.9 kg the
    peaks were three times the planned acceleration, and a motion planned for 0.4 tore the box off. The boxes of 0.35 kg are not slowed down.
- **A last look from the hand.** The lips have to lie on a lid 9 cm wide, and the wheels slip unnoticed on the way to
  the table, by up to 18 mm. So the hand stops above the box, the camera on the wrist finds the tape
  below the lid's edge, and the hand comes down where the box is seen now. Without a clear picture it goes by the camera on the
  mast, which sees the box until then. On the way over the box MoveIt keeps the hand 15 mm away from it.
- **After putting a box down** the robot looks at it and says so if it does not stand. A box tipped by the simulator was
  recognised 9 times out of 9, a standing one was never taken for a fallen one. It does not pick a lying box up again.
- **Surprises.** The arm node reports a box that was not where it was seen, or that left the grip, and how to go on; the
  mission says so and tries again, at most twice. So stop, pause and the battery rules hold during a retry as well.
  - The hand comes down the last 1.5 cm at 6 cm/s, until the cups have sealed. If they do not, nothing is where it was seen. If the hand meets something else, the arm
    or the whole robot gives way a little; it feels that, stops and lifts.
  - Missed on the table: fold, back away, look again. If it is not seen from the middle, look from both sides.
  - Lost on the way: stop, look around in steps of 60 degrees, and pick the box up from the floor. Not there: look on the table.
  - After the third try, or if the box lies on its side, it says that it gives up.
  - Measured with `arm_surprise`, which moves boxes with the simulator's pose service and never tells the robot (simulated, seeds 1, 2 and 3
    on one commit, no map at the start, two people walking):

    (with the fingers of the first hand)

    | Surprise | Noticed after | Result in 3 runs |
    |---|---|---|
    | moved before and again after the look | 13 to 17 s, when the hand comes down | 3 of 3 delivered, 11 to 13 cm off target |
    | pulled out while lifting, put back on the table | 2.1 s | 3 of 3 delivered, 6 to 7 cm |
    | taken away while driving, put on the floor | 0.1 to 0.2 s | 3 of 3 delivered, 9 to 11 cm |
    | "stop" while it tries again | | 3 of 3 still after 0.15 to 0.22 s |

    One retry was enough each time, so giving up after the third try has unit tests only. Earlier states failed, and that is how
    these were found: labels hidden by the edge of the table, a box swept off the table by the folding arm, boxes that slid out of
    the grip after minutes of driving, and a hand that knocked over a box it had not seen moving.

    ![Somebody moves the red box, the robot notices, looks again and grips it](images/robot-arm/surprise.webp)

    *Simulated, detailed world, with the cardboard boxes: recorded live in Gazebo with physics, one take, played at four times the simulated
    speed ([twice, as MP4](images/robot-arm/surprise.mp4)). The box is moved by a test program, the ring is drawn from the simulator's truth, the
    frames on the right from the tags the robot detects. Four takes: the first was complete, but the camera stood too far away; the second was cut
    off by the recorder's time limit; in the third the program moved the box before the robot had looked, so there was nothing to
    notice; the fourth is shown. Filmed before the fingers were made 22 mm longer.*

  - `ros2 run rover_benchmark one_take --start -3.1 -6.75 -1.5708` films a whole delivery live: spoken order, one camera, no cuts, with a clock
    and the speed of the simulation in the picture.
  - Limits: the camera cannot see what is in the hand. If somebody swaps two boxes after the look, the robot takes the wrong
    one. A box that falls onto the robot's own deck is out of the camera's view. On the floor, up to 1.1 m
    away was tested.
- **Stop** cancels the arm's trajectory directly at the controller and stops the base; the cups keep holding. Before the
  next journey the arm folds up and the robot backs away.
- **With charging.** "Stop" forgets the delivery, "pause" keeps it. A battery that runs low while a box is held waits
  until the box is put down. Before the pick, charging comes first, and the robot asks to be told to carry on with the box
  afterwards. On the charger, it undocks before it sets off.
- **Measured with the hands before**, which had fingers (simulated, `ros2 run rover_benchmark arm_check --seed 1`, 2 and 3: no map at the start, two people walking,
  typed commands, two boxes to area B and a stop while the arm reaches): 6 of 6 boxes delivered standing upright, 4 to 13 cm
  from the target point, nothing touched; the arm stood still at most 0.08 s of simulated time after "stop".
  After patrols and charging were merged, seed 1 again: 12 and 8 cm.
  With the cardboard boxes, the gentle motion, the firm finger and the slower approach, seeds 1 to 3 again: 6 of 6 upright,
  nothing touched, the arm still after at most 0.06 s. Five boxes 6 to 14 cm from the target point; one 32 cm, beside the
  first box, which had taken the spot.
  With the longer fingers, seed 1 three times and seed 2 once: 8 of 8 upright, 7 to 17 cm from the target point, nothing touched, no box leaned by more than
  2.7 degrees at any moment. `arm_surprise --seed 1`: 4 of 4 steps, the largest tilt 20 degrees, in the step in which a finger
  meets the edge of a moved box.
- **The viewer places the box.** With the arm on, "Move the boxes" in the console shows the table from above: drag a box,
  turn it, or fetch it back from the floor. `box_placer`, a part of the simulator, puts it there with Gazebo's pose service
  and refuses places out of reach, too close to another box, or a box that the robot is holding. The robot is not told:
  the two topics (`/sim/place_box`, `/sim/boxes`) may only be used by the box placer, the console and the benchmark, which a
  test enforces, and `place_check` lists every program that listens to them while the robot runs.
  Measured (simulated, people walking, start near the table, `place_check --rounds 6`, seeds 1 and 2): 11 orders for boxes
  at random places and angles, 11 delivered upright, 11 to 14 cm from the target point. In a twelfth round the check found no
  free place for the box, so the robot was not asked.

  ![The red box, dragged and turned in the console, and the same moment in the robot's camera](images/place-box/moved-by-hand.jpg)
- **What the arm is thinking.** With the arm on, the console offers this view instead of the map (or open it with `?arm=1`).
  It draws the signs and the boxes the camera recognises, the path MoveIt has planned for the hand and the target into the live picture,
  the arm from the side as its joint encoders report it, and the vacuum in the cups over the last minute, with the line above which a box is on them. Everything in it is what the robot measured, saw or planned, nothing
  comes from the simulator's truth. Where the arm hides the box from the camera, it reaches for where the box was
  measured before, and the view says so. Nothing is sent while the view is closed.

  ![The console while the robot drives up: the three boxes it has recognised by their tape](images/arm-view/recognised.jpg)

  ![The console while the arm puts the red box down: planned path and target in the camera picture](images/arm-view/putting-down.jpg)

  Picking up and putting down as a clip, one simulated delivery without the drive in between: a recording of what
  rosbridge sent, replayed in the console at simulated speed: [pick-and-place.webp](images/arm-view/pick-and-place.webp).

- **One sentence, four places.** The same recorded sentence (a synthetic voice) is played to the robot's microphone topic in four runs, each with
  all three boxes at other random places and angles. Filmed live in the detailed world by cameras only the simulator knows,
  shown on one clock that starts with the sentence. Beforehand the robot had driven to area B and back once, so it knew the way.
  The seeds 21 to 24 were written down before the first run, every run was started once, none was left out: 4 of 4 delivered
  upright after 79 to 81 s, 6 to 8 cm from the target point ([`runs.json`](images/four-ways/runs.json)). By chance the red box stood right of the
  middle in all four. In a test of the recorder before the series (seed 5) the robot lost the box while folding the arm; it fell
  over and the robot gave up. Again: `four_ways run --seed 21`, then `four_ways compose --seeds 21 22 23 24`.

  ![Four live simulator runs of the same order on one clock, 8 times the simulated speed](images/four-ways/four-ways.webp)

  Filmed before the fingers were made 22 mm longer.

  At 4 times the speed: [four-ways.mp4](images/four-ways/four-ways.mp4)
- **Limits.** The arm watches for nobody while it moves: only a spoken stop interrupts it. Boxes are fetched from the
  table only, not from where they were put down.
- **In both halls.** The table and its boxes stand in the large hall too, behind the shelf for small parts:
  `make demo ARM=1 LAYOUT=warehouse_large`, `arm_check --layout warehouse_large`. One tag means one thing everywhere:
  0 the charging station, 1 to 4 areas A to D, 5 the table, 6 to 9 areas E to H; the boxes have the numbers 20 to 22 only inside the programs. A test checks it.

### Piles

| The hand holds a box above the pile | The finished pile: 27 boxes, brought one by one |
|---|---|
| ![Four suction cups hold a box by its lid](images/straight-piles/hand-holds-box.jpg) | ![Three layers of nine boxes, all parallel](images/straight-piles/finished-pile.jpg) |

Both from one run of `pile_check` in the plain world.

"Put it in area B" goes to the next free slot of a pile. The planner (`rover_stacking/pile.py`) knows nothing of this robot or of ROS: it gets sizes, weights and how far and
how high an arm reaches, and gives slots in an order that can be built.

- **One size:** a block as near to a cube as the reach allows, all parallel, 8 mm apart, rows filled from the far side to the near one. The first box stands in the
  middle, so a single box is in the middle of the square.
- **Several sizes:** heavy ones at the bottom, one size in a layer where possible, at least 80 % of every underside on something. It tries outlines from narrow
  to wide and takes the one nearest to a cube. The order comes from taking the finished pile apart: only a box with nothing on it that the arm reaches
  over the others may go next.
- **300 boxes** in unit tests: no overlap, enough support, straight sides, every slot in reach when its turn comes. One size: 0.78 x 0.78 x 0.60 m.
  Three sizes, with room on all sides: 0.93 x 1.14 x 0.56 m, 74 to 78 % full. That is flatter than a cube, because no box may stand higher than the arm reaches.
- **Where the pile is.** The sign, seen on arrival, gives middle and direction of the square: 0.55 m before it, parallel to it. The painted lines are not used: the plain
  world has none, so nothing about them could be tested, and the sign alone was good enough. Then the tapes of all boxes that stand there are fitted
  at once (`straighten` in `boxes.py`): the plan says which box stands where, and the pile's place and turn are moved until all of it lies on the
  colours in the picture. The next box goes beside its neighbours, not to where the map has them. The robot looks, so a pile is recognised after a restart too.
- **Walls.** The sign hangs flat on
  a wall, so the arm takes a wall 5 cm behind the square for granted, 2 m wide. Something upright beside the pile that the depth camera
  sees is a wall that the arm keeps away from.
- **What is taken.** A slot is full when the depth camera sees something in it or when something stands on it, and when the arm has filled it itself. It is free only when
  the camera has seen through it to something behind. If a box was taken away, the camera sees through there, and the slot is free again.
- **Lowering.** Hover above everything that stands there, wait until the base is still, see once more where it stands (the arm swinging out turns the base by about a degree), straight
  down, the last bit slowly. Before, the first box was 19 mm and 1.4 degrees off.

### Many piles

The plan for hundreds of boxes in one area (`rover_stacking/yard.py`, and what this arm can do in `rover_arm/piling.py`). The robot builds by it. `pile.py` above still tells where the boxes stand that it sees; its own blocks are no longer built.

- **Grid.** Piles of 3 x 3 stacks, four layers high, all parallel, with the same 8 mm between piles as between boxes. Nine piles fill the painted square: 0.87 x 0.87 x 0.48 m, 324 boxes. When it is full, strips one pile wide
  follow beside it, left and right in turns, up to four on each side. Farther out the tag would be seen too much from the side.
- **Order.** The first box stands in the middle of the square. Then comes the row of piles at the wall, the middle one first, then the row before it, then the front row. A pile is finished before the next one begins. The
  boxes behind the first one are reached over one layer.
- **In reach** means that there is a place to stand from which the robot sets down every box of a stack: at most 0.60 m from the axis of the arm, nothing in the zone in which the robot stops, room to
  turn, a way to get there, the arm 5 mm or more from every finished pile and not over a wall, and the tag in sight over the piles. Between the middle box and a pile at the wall the robot passes at an angle.
- **Near a side wall** stacks are left out, always from the far corner and never as a hole. With the wall 0.45 m to the side of the middle, eleven of the 81 stacks are lost, from 0.50 to 0.60 m four, from 0.65 m on none. With
  walls 0.5 or 0.7 m away on both sides, eighteen. A strip beside the square is built whole or not at all.
- **A way through.** No pile may cut off a part of the floor that Nav2 could reach before, with the 0.5 m that it keeps around the robot. That needs 1.0 m between the front of the piles and whatever is
  opposite, more than the robot's own 0.58 m. Places that have to stay free, such as those before other signs, can be named.
- **Several sizes.** One size for each pile. The boxes may come in any order: a new pile is begun only where every place of the unfinished ones stays in reach. If there is no such place, the box is refused, with the reason.
- **The grid never moves.** The distance between piles follows from all sizes the robot knows, not from those that are there. Each box is planned on what already stands, so one box or a thousand get the same slots, and the
  same again after a restart. A changing map can only decide about a stack at the edge of what is in reach, and only as long as nothing stands on it.
- **Out of reach after all.** Somebody else may have begun a pile, the map may have moved, or somebody stands in the way. Nothing is put on such a stack, and it does not count as blocked by a new pile. If it is still empty when the
  second layer begins, it is left out for good, as after a restart. A stack that has stayed two layers behind the others is not filled any more either: the arm would have to go down between them.

- **By looking.** The robot keeps no list of what stands there. On arrival it compares the lids that the depth camera sees with the grid: which pile begins where, which size it has and
  how high each stack is (`area.py`). So it goes on after a restart. A stack that is hidden behind others counts as built if the order of building says so. If the next slot is hidden,
  the robot drives nearer instead of beginning another pile.
- **The next pile** begins by itself when one is full. If stacks of a pile are left out, the robot says so once, and again if there are more: "I leave out 4 places there, my arm doesn't reach them." If nothing more fits, it says why and keeps the box:
  the area is full, or full as far as the arm gets there, or a box of this size would block a pile that is not finished.
- **"Put all the boxes in area B"** ("Bring alle Kisten zu Bereich B") goes on box by box, always the nearest one on the table, until the table has stayed empty for 12 s, looked at from two distances. "Stop" ends it.
  If the battery gets low, it charges and goes on when told to.
- **Where it stops.** 0.95 m before the middle of the square (`pile_room` in `places.yaml`), where Nav2 can stop also before a full square. From there it reads the sign over the piles, which are on the map as soon as they are higher than
  the lidars. The last bit it drives by what it sees.
- **The arm** lifts a box only over what it passes on its way, the box and its swing included, not over all that stands there.

Unit tests plan 324 and 1000 boxes, in the open, beside walls and in a corridor: no overlap, something under every box, every box in reach when its turn comes. That takes 1.4 and 6.2 s. Others compare box by box with all
at once, with a restart in the middle, with a size that comes late, and with a map whose points move by up to 3 cm. In
the two halls, with everything in the layout files that stands there, each of the twelve areas takes the 324 boxes of the square with no stack left out. With the strips the room is:

| Hall | A | B | C | D | E | F | G | H |
|---|---|---|---|---|---|---|---|---|
| Default | 1404 | 1404 | 1188 | 972 | | | | |
| Large | 972 | 1404 | 1188 | 1188 | 1404 | 1404 | 1404 | 1188 |

**In the simulator.** `yard_check` puts real, movable boxes into the slots before the start and lets the robot bring about 15 more, one order for each. Targets: none falls, each within 15 mm and 2 degrees of its slot, no standing one moved
by more than 5 mm, ready within 12 s, at the area at most 11 s. Every counted run, once each, the first two on `0181956`, the next two on `4e7d0f1`, the fifth on `bd3f20d`, the last on `09869dd`:

| Run | Result | Furthest from its slot | Most turned | Standing ones moved | Ready, mean and longest | Area, mean and longest | Over 11 s | Speed |
|---|---|---|---|---|---|---|---|---|
| `yard_check`, 15 boxes | passed, but misses 11 s | 3.7 mm | 0.3° | | 9.1 and 10.2 s | 15.7 and 37.5 s | 14 of 15 | 0.77 |
| `yard_check --standing 100`, 15 boxes | passed, but misses 11 s | 1.3 mm | 0.4° | none by 1 mm | 8.7 and 10.1 s | 14.1 and 18.6 s | 13 of 15 | 0.48 |
| `yard_check --standing 200`, 19 boxes | passed, but misses 11 s | 4.2 mm | 0.2° | none by 1 mm | 8.3 and 9.0 s | 13.8 and 19.4 s | 19 of 19 | 0.29 |
| `yard_check --standing 300`, 27 boxes | **not finished**, stopped by the time limit of 7100 s during box 25 | 4 mm | 0.4° | none by 1 mm | 8.3 and 9.0 s | 18.0 and 23.0 s | 24 of 24 | about 0.18 |
| `yard_check --standing 300`, 26 of 27 boxes, second run | **failed**: two boxes turned, box 26 not brought | 6.9 mm | **3.5°** | none by 1 mm | 8.3 and 9.1 s | 16.6 and 27.0 s | 25 of 25 | 0.19 |
| `yard_check --standing 300`, 27 boxes, third run | passed, but misses 11 s | 2.1 mm | 0.5° | none by 1 mm | 8.2 and 8.8 s | 13.3 and 19.8 s | 23 of 27 | 0.19 |

"Passed" is about the boxes; the times are counted beside it. No box fell. In the first three runs and the last one no box that
stood there was moved by 1 mm, and the robot touched nothing else. The list of contacts knows walls, shelves, people and vehicles, not boxes: whether it touched one shows only in whether that box moved.

**The first run with 300** counts as failed. The simulator was so slow with 324 boxes that the two hours were over. The numbers in its row are those of the 24 boxes it had brought, each taken when that box had been put down. All 24 stood upright, and
with them the ninth pile was full. What is missing: three boxes that begin the next row, the last look at all boxes together, and the list of contacts.

**The second run with 300** had three hours (`--minutes 180`) and failed as well. The robot brought 25 boxes. The first 24 filled the ninth pile. Box 25, the first of the new row to the left of the square, stood 7 mm from its slot.

- **While it brought box 25, the robot turned two boxes of the full pile**: the third and fourth layer of the stack at the front left corner, by 3.6° and 3.3° and by 4 mm each. At the end one of them was turned by 3.5°. The layers below did not
  move. The 300 boxes that stood there at the start did not either.
- **Box 26 it did not bring.** On the way to its place it stood still and gave up after 8 s: "Sorry, something is in my way." The recording shows it 9 mm from the same corner, held by the zone that slows it before it touches something.
- **Cause: the plan led the robot too close past the pile.** For the straight parts of the way it kept only the zone clear in which the bumper stops the robot. That is 0.40 m wide, the robot is 0.46 m. By calculation, from straight in front of
  the square, its side would have overlapped that corner by 18 mm on the way to box 25 and by 11 mm on the way to the box after the next. For box 26 the recording confirms it. For box 25 it fits the place and the time, but the recording begins only
  after the drive, so there it is very likely, not proven.
- **Changed after the run:** on every straight part the whole robot now keeps 3 cm from boxes and walls. Where that leaves no way from where it stands, it first backs away by 0.3 or 0.6 m. By calculation there is then a way to each of the 16 slots
  that were tried, 8 in the last pile and 8 in the new row, each from two places. For the new row the way takes longer, up to 20 s by calculation.
- **The side of the new row was not the reason.** It began on the left, as the check had planned. In a trial before, with 323 boxes and not counted, it had begun on the right, because the map showed no room on the left. The check knew only the left
  and refused boxes that stood well. Now either side is right, but all boxes of one run have to fit the plan with the row on one side, within the same 15 mm and 2 degrees.
- A wall beside the square counted from 5 mm beside its middle on instead of 18 cm, since `4e7d0f1`: two constants had the same name. No run shows an effect of it. It is repaired.

**The third run with 300** passed: all 27 boxes, 24 for the ninth pile and three for the new row, in 1 h 50 min. For the first 24 boxes the robot needed 12.7 s at the area in the mean, in the run before 16.1 s. The three of the new row took
17.3 to 19.8 s.

- **Room between the robot and the boxes on the square**, from its true position in the simulator, written down 20 times a second: 145 mm or more for the ninth pile, 41, 37 and 62 mm for the three boxes of the new row. In a trial before, with 324
  boxes and not counted, it was 24 and 61 mm for the second and third box. The plan keeps 30 mm on straight parts and 14 mm where the robot turns on the spot.
- **Not driven: the way past the left corner**, where the robot turned the two boxes. In the third run and in the trial the new row began on the right. For the left there is only the calculation and the unit test.
- The tapes were not recognised once in this run. The recorder on the robot suspected a contact once, while it brought box 325 or 326. No box moved by 1 mm and the list of contacts is empty. What it felt is not known.

The run with 100 finished the third pile at the wall and put seven boxes into the one before it. During the one with 15, unit tests ran on the
same machine for some minutes, so its speed may be too low.

- **Slower than before: 14 to 16 s at the area, with the single pile 11 to 12 s.** The piles at the wall are farther away, and the robot drives around the box in the middle: 8.4 and 6.9 s of driving for each box. The
  37.5 s are one box for which the robot searched 21 s for the tapes of the boxes and did not recognise them. It went by the sign and set the box down well. Why they were not
  recognised is not known. It takes so long because up to 30 tries of about 0.7 s follow each other when every one fails. Now it stops after 2 s for each of the two ways of looking, and keeps the picture and what should have been in it in
  `out/unrecognised`.
- **With 200 and 300 boxes the tapes were not recognised** at 2 of 19 and 4 of 24 boxes. The limit held: 4.9 to 5.6 s of looking before the box goes down, usually about 1 s. The robot went by the sign, and these boxes stand 0 to 4 mm from
  their slots. In all six pictures the boxes and their tapes are in plain view, so the fault is in the recognition.
  - **Which part:** only the 40 nearest boxes were taken into account. Tapes hidden by a nearer row, but belonging to boxes beyond those 40, counted as missing, and the share of tapes found fell to 0.31 to 0.34, just below the
    0.35 that is asked for. Now the boxes further away are left out of the comparison but still known as something that hides. The share in the same six pictures is 0.44 to 0.63, and all six are recognised.
  - **It still refuses a wrong match.** With the expected place moved by 1 to 3 cm it finds the right one within 0.5 mm. Moved by 4.9, 7 and 9.8 cm (a whole slot) in all four directions it refuses, in all six pictures. A place a whole slot
    off would otherwise have passed with up to 0.43. So it also compares with the places part of a slot and a whole slot further along, and gives up if one of them fits better. Of 120 made-up piles of 1 to 27 boxes it was right in 120.
    A picture takes 0.51 s instead of 0.35 s.
- **With 300 boxes the robot drives longer at the area**, 10.9 s for each box, with 200 it was 7.2 s. That is most of the difference between the two. It stopped 0.54 m to the right of the square, a place chosen while exploring
  and kept, because it was only given up for one more than 34 degrees better. By calculation the way from there takes 6.2 s for these slots, from straight in front 2.2 to 3.4 s, and to some places of a new row there is none. Before a
  square it now moves to straight in front if that is 11 degrees better or more. That is very likely also why the last box of that run found "no clear way to the pile".
- **Room beside other boxes** in the runs with 200 and the first with 300: at least 3.7 mm for solid parts, there the box in the hand, and 1.7 mm for the soft cable at the wrist.
- **Where the time for driving goes**, from the recordings of three of the boxes: 1 to 1.5 s to turn to the sign, then 0.3 to 0.9 m in 2 to 5.7 s. There the robot does 0.15 m/s, the limit near everything that could be a person, and that
  stays. Choosing the place to stand by this speed would gain 0.1 to 0.2 s, stopping to the side of the square, towards the next slot, about 1.5 s by calculation. Neither is worth its risk, so nothing was changed.
- **Beside a full pile** the check gave 1.4 to 1.6 mm between the forearm and the boxes of the full pile at three of the 15 boxes. It took the whole forearm to be as thick as the elbow, and it knew neither the cable nor the camera at the
  hand. The planner allowed for the elbow, but not for those two either. Now both take the outline of the arm from its meshes (`rover_arm/shape.py`). Calculated for all 2745 places it might have stood at, the solid parts keep 5.4 mm or
  more, and the cable at the wrist, which is soft and has no body in the simulator, 2.8 mm. So the gap between the piles stays.
  - **What probably cost the room: the way up.** Averaging the angles of the joints bends a straight line. On the way down that was repaired before, on the way up not: by calculation the hand moved up to 14 mm to the side between the boxes, and it has
    13 mm. Now it goes straight up, within 0.5 mm, until it is 25 mm above them, and swings from there. That takes about 0.3 s longer, and only beside higher boxes. A second constant with the same name had also made the 25 mm above
    higher boxes 15 mm.
  - **Tried** at the same three places (`--standing 109 --boxes 3`, not counted): in the postures in which the arm came nearest, the solid parts had 9.6 to 11.4 mm, the cable 4.1, 2.3 and 1.3 mm. The planner asks for 5 mm for solid parts
    and 3 mm for the cable: with 5 mm for the cable, 6 of the 81 stacks between two walls would be left out.
  - **A fault this trial found**, in the version after the two runs above: the first look from far off took in one of the four piles that stood there. When the turn of the others came, the program had no entry for them and stopped with an
    error. Repaired, with a test. The trial failed at its first box, and passed when repeated.
- **Lifting only over what is on the way**, tried in the same short trial: lowering took 1.0 s instead of 1.5 to 1.8 s.
- **One order for all**, a short trial with 3 boxes: all three stood in their slots, and the robot noticed that the table was empty.

The checks on GitHub for `e2099f0`, before the robot built by this plan (CI 52779268344, Checks 52779273823 and 52779279185): 7 of 7 passed without contact. In `lane` 1 of 42 passes was closer than 0.30 m (0.296 m), in `pile-mixed` the
furthest box was 2.4 mm from its slot.

The checks on GitHub for `1b55348`, the same program as `0181956` (Checks 52792101560): `deliver`, `pile-mixed`, `surprise`, `fleet` and `explore` passed without contact. **`pile` failed**: its 45 minutes were over on a slow machine, about 0.45 of
real time. 26 of 27 boxes had been judged, all within 8 mm and 0.3°, ready after 10.4 s at most. The last one had just been put down and was not judged. The limit is now 70 minutes; the check itself is the same.

The checks on GitHub for `5feb7a1` (CI 52844622556, Checks 52844626922), no contact in any run, 3 of 4 passed:

| Check | Result | |
|---|---|---|
| `pile` | passed | 27 boxes within 1.2 mm and 0.2°, ready after 10.2 s at most, at the area 14.0 s in the mean and 17.3 s at most |
| `pile-mixed` | passed | 20 boxes within 1.1 mm and 0.1°, ready after 10.6 s at most, at the area 15.1 and 23.1 s |
| `surprise` | passed | |
| `deliver` | **failed** | the second box stood 0.402 m from the middle of the square, the limit was 0.40 m |

The checks on GitHub for `bd3f20d` (Checks 52850679579), no contact in any run, 2 of 5 passed:

| Check | Result | |
|---|---|---|
| `fleet` | passed | |
| `pile-mixed` | passed | 20 boxes within 0.9 mm and 0.2°, ready after 10.4 s at most, at the area 15.5 and 24.8 s |
| `surprise` | **failed** | "lost while lifting": the second box stood 0.406 m from the middle of the square, the limit was 0.40 m |
| `explore` | **failed** | area B was 1.09 m from where the check expected it, the limit is 1.0 m; the other three areas 0.66 to 0.71 m |
| `lane` | **failed** | one of 7 legs timed out: the robot stood for 150 s. 1 of 7 passes was closer than 0.30 m (0.297 m) |

These runs stay failed. What they showed, and what was changed after them:

- **`deliver` and `surprise` judged the second box wrongly.** The limit of 0.40 m from the middle is older than the piles, and the second slot of the plan is itself 0.402 m from the middle. Now a box on a square is judged by its own
  slot, the first box by the first, the second by the second: within 15 mm and 2 degrees. That is stricter. Before a sign without a square, the charging station, the 0.40 m stay.
- **`explore` measured from the wrong place.** It expected the robot 0.8 m before every sign, but before a square the robot is meant to stop at 1.5 m, to leave room for the piles. So 0.70 m of each error was by design. `explore`,
  `scenario` and `tour_check` now measure from where the robot is meant to stop. The limit of 1.0 m stays.
- **Area B was also too far back.** 1.09 m fits a stop at 1.25 times the usual distance, straight ahead: chosen when the sign was first read in passing, and kept because only the angle was compared. That is a calculation, the run did not
  record it. Now the robot also comes nearer when it would stop more than 15 % further back than usual and the usual place is free.
- **`lane`: Nav2 lost a goal.** It came in just as the last one ended. Nav2 accepted it, never began, and ended it only when the next one came, with "Forgot to handle a preemption". In Nav2's action server there is a short moment, after
  it has looked for a waiting goal and before its thread has ended, in which this can happen. Nothing in the robot watched for it, so it would have stood there for ever. Nav2 is set to report 100 times a second on a goal that it drives to.
  If nothing comes for 5 s after it was accepted, the mission now cancels the goal and sends it again, twice at most, and then it has failed like any other. `nav_check` and `lane_check` do the same and report how often. The explorer
  gave up such a goal after 20 s, but blamed the place and did not go there again. Now it chooses again after 5 s.

The checks on GitHub for `09869dd`, with these changes (CI 52874723676, Checks 52874726831), no contact in any run, 7 of 7 passed: `deliver`, `explore`, `fleet`, `lane`, `pile`, `pile-mixed`, `surprise`. In `pile-mixed` navigation did not
come up at the first start, and the check started it again. The 11 s at the area were missed in this round: a mean of 15.8 s and at
most 22.1 s in `pile`, 15.7 and 23.2 s in `pile-mixed`, 12.1 and 15.9 s in `deliver`.

## Charging

The charging plates lie at a fixed place relative to the station's sign, one for either face: 0.9 m in
front of it and 0.35 m towards the side that is open. That offset is configuration of `rover_places`,
as somebody who installs a charger would know it; where the sign is, the robot finds out by itself.
So there must be room on one side of the sign only: a wall in the default hall, a partition in the
large one, and a test checks both.

1. The mission sends `/charging_dock` to the docking server, which has Nav2 drive to a staging pose
   0.8 m before the plate.
2. The last stretch follows `/detected_dock_pose` in the `odom` frame, so a correction of the map
   does not move the target. The position comes from the current image, the direction from all views
   of the sign, because one view from close by is precise in position but not in angle.
3. The robot is docked when the battery reports a charging current.

The docking server's velocity commands pass the velocity smoother and the collision monitor like all
others. At the plate the sign is 0.64 m ahead of the robot's front, outside the collision monitor's
bumper, which would otherwise stop it before it arrives.

The battery is a node on the simulator's side. It drains with time and motion, and charges while the
robot stands within 5 cm and 0.2 rad of a plate. Contact is physics, so for this it asks Gazebo for the
true pose; all the robot sees is `/battery_state`. Its parameters, the level included, can be changed
while it runs: `ros2 param set /battery level 0.19`.

`dock_check` in `rover_benchmark` judges docking against ground truth: from three places, with
`--low-battery` without being told, with `--interrupted` through stops, new goals and a task put off,
with `--patrol` when the battery is low on a round, and with `--person` while somebody walks past the station.
`--layout warehouse_large` does the same in the large hall.

## Exploration

The explorer drives to the edges of the known floor (frontiers) and to places from which the camera
can read walls it has not read yet, until neither is left. It scores a goal by the metres it shows
against the way and the turn it takes. Eight rules keep that from wasting time:

- **It looks round first.** If there are unread walls close by, or the map does not say yet, it turns
  on the spot before it drives off. A sign behind the starting point would otherwise wait until the
  end.
- **The way counts too** (`read_on_the_way`). The camera reads the walls beside the way while the robot drives. A goal counts
  for all that it shows from here to its end, the robot turns at the end only if that shows enough (`arrival_weight`), and
  a goal is done when 15 % of its walls are left (`leave`): the next one then takes over in motion. Once a second the
  explorer also asks whether another goal has become better by more than 1.6 times (`keep`). Before, the robot braked and
  turned at more than 100 places in the default hall, often to look at walls it could have read in passing.
- **A goal counts for 4 m at most** (`max_value`). Otherwise a long wall far away beats the last bit
  close by, and the robot ends with a second lap of the hall for such leftovers.
- **Unread gaps narrower than 0.3 m do not count** (`min_unread_width`). No sign fits into them.
- **A wall that moves by up to 0.2 m stays read** (`drift`). slam_toolbox corrects its map all the time, and a wall that
  counted as new after every correction sent the robot round the hall again.
- **One region after the other** (`region`). Only goals at most 3 m further away than the nearest one are compared. Before,
  the robot turned round halfway for something better at the other end, and later came back for the rest.
- **The end: when the rest is not worth the way** (`way_per_metre`). A goal has to show a metre of unread wall for every
  25 m of way to it. If only less is left and no unknown floor, the exploration is complete. Unknown floor always counts.
  While somebody waits for a certain place, the robot drives for the leftovers as well before it says it cannot find it.
- **No goal is given up while the pose is out of date.** With a long history slam_toolbox needs
  seconds to correct its map, and Nav2 refuses every goal meanwhile. The explorer waits instead of
  taking those places for unreachable.

Measured with `explore_check`, one run per row, `low` quality, people walking, simulated time:

| Hall | Explorer | Time | Driven | Places | Contacts | Map error, 95 % |
|---|---|---|---|---|---|---|
| default, 384 m² | before the rules | 1192 s | 404 m | 5 of 5 | 0 | 0.06 m |
| default | first four rules | 833 s | 251 m | 5 of 5 | 0 | 0.06 m |
| default | first four rules, second run | 816 s | 258 m | 5 of 5 | 0 | 0.06 m |
| default | first four rules, more distance to people | 1037 s | 300 m | 5 of 5 | 0 | 0.07 m |
| default | all seven rules, seed 1 | 886 s | 268 m | 5 of 5 | 0 | 0.08 m |
| large, 896 m² | before the rules | stopped unfinished at 2444 s | 812 m | 9 of 9 | 0 | not measured |
| large | first four rules | 2467 s | 734 m | 9 of 9 | 0 | 0.16 m |
| large | first four rules, second run | **cut off unfinished at 2688 s** | 849 m | 9 of 9 | **1** | 0.08 m |
| large | all seven rules, seed 1 | 2123 s | 494 m | **8 of 9** | **1** | 0.08 m |
| large | all seven rules, seed 2 | 2464 s | 535 m | 9 of 9 | **1** | 0.09 m |
| large | all seven rules, seed 3 | 1961 s | 540 m | 9 of 9 | 0 | 0.08 m |
| default | rules, stages, low things, seed 1 | 884 s | 233 m | 5 of 5 | 0 | 0.08 m |
| large | rules, stages, low things, seed 1 | 2034 s | 555 m | 9 of 9 | 0 | 0.08 m |
| large | rules, stages, low things, seed 2 | 2541 s | 713 m | 9 of 9 | 0 | 0.11 m |
| large | rules, stages, low things, seed 3 | 2257 s | 643 m | 9 of 9 | 0 | 0.11 m |
| default | the same with the new planner and wheel control, seed 1 | 906 s | 207 m | 5 of 5 | **1** | 0.07 m |
| large | the same with the new planner and wheel control, seed 2 | **cut off unfinished at 2688 s** | 706 m | 9 of 9 | 0 | 0.10 m |
| default | all four fixes, seed 1 | 869 s | 227 m | 5 of 5 | 0 | 0.06 m |
| default | all four fixes, seed 2 | 875 s | 238 m | 5 of 5 | 0 | 0.08 m |
| large | all four fixes, seed 2 | 2447 s | 651 m | 9 of 9 | 0 | 0.11 m |
| default | the way counts too, trial, seed 3 | 717 s | 213 m | 5 of 5 | 0 | 0.08 m |
| default | the way counts too, trial, seed 4 | 654 s | 196 m | 5 of 5 | 0 | 0.07 m |
| default | the way counts too, seed 1 | 734 s | 223 m | 5 of 5 | 0 | 0.07 m |
| default | the way counts too, seed 2 | 842 s | 251 m | 5 of 5 | 0 | 0.07 m |
| large | the way counts too, seed 2 | 1940 s | 593 m | 9 of 9 | 0 | 0.15 m |
| default | second round, trial, seed 5 | 764 s | 225 m | 5 of 5 | 0 | 0.07 m |
| large | second round, trial, seed 4 | 2241 s | 720 m | 9 of 9 | 0 | 0.09 m |
| default | second round, seed 1 | 862 s | 254 m | 5 of 5 | 0 | 0.07 m |
| default | second round, seed 2 | **simulation did not start** | - | - | - | - |
| default | second round, seed 2, repeated | 809 s | 249 m | 5 of 5 | 0 | 0.07 m |
| large | second round, seed 2 | 2231 s | 661 m | 9 of 9 | 0 | 0.11 m |
| large | second round, seed 3 | 2174 s | 668 m | 9 of 9 | 0 | 0.08 m |
| large | all four fixes, seed 3, to compare with the second round | **cut off unfinished at 2688 s** | 708 m | 9 of 9 | 0 | 0.07 m |

**The way counts too: faster, but the goals set for it were missed.** The setting was found on recorded maps and with the two trial
runs in the default hall, seed 3 (`keep` 1.3) and seed 4 (`keep` 1.6, as it is now). Declared before they were started:
default hall seeds 1 and 2 and large hall seed 2, once each, all counted. Success meant no contact, every place found, a
map error within 0.12 m, and at least 15 % less time on average.

| | Default, seed 1 | Default, seed 2 | Large, seed 2 |
|---|---|---|---|
| Time | 869 to 734 s, -16 % | 875 to 842 s, -4 % | 2447 to 1940 s, -21 % |
| Goals driven to their very end | 40 to 25 | 56 to 28 | 127 to 45 |
| Turning on the spot | 121 to 68 s | 107 to 70 s | 305 to 157 s |
| Map error, 95 % | 0.06 to 0.07 m | 0.08 to 0.07 m | 0.11 to **0.15 m** |
| Floor mapped | 100 to 100 % | 100 to 100 % | 100 to 100 % |
| Wall faces read, reconstructed | 94.8 to 94.8 % | 95.4 to 92.3 % | 94.7 to 92.4 % |
| Unread and wide enough for a sign, reconstructed | 5.0 to 4.8 m | 3.0 to 3.4 m | 6.4 to 15.6 m |

Nothing was touched and every place was found, and the runs passed the wider limits of `explore_check`. But the map of the
large hall was worse than allowed, and the mean of the three savings is 13 %, not 15 % (16 % of the time of all three
together). One run each does not tell whether the map error comes from the new way of driving or from chance.

**The robot left more behind.** `way_per_metre` had gone from 25 to 15 m for these runs (it is 25 m again), so it gave up on leftovers sooner, and part of the
time saved comes from that and not from fewer stops. On the recorded maps this alone made 7 of the 18 % saved in the
default hall and nothing in the large one. `explore_check` does not record which walls were read. The two last rows were
worked out afterwards from the recorded path, the final map and the camera model of the explorer; about 21 s of the new
run with seed 2 in the default hall and 12 s of the one in the large hall are missing in the recording, so the true
shares there may be a little higher.

The closest pass in the large hall was 0.13 m, to `person_3`. The person stood still. The robot had come round a corner,
the collision monitor had slowed it to 0.15 m/s, and it was at 0.02 m/s, almost stopped, when it was closest. Its own
people tracker listed nobody at that moment.

**Where the map error came from.** Almost all of it is one slight turn of the whole map about the starting point, 0.4° in the
run above. Without that turn the error is 0.06 m, against 0.05 m in the run before. The robot's heading is off within the
first minute, on the way north along the west wall, and again after about five minutes. The recorded scans and wheel
odometry were then given to slam_toolbox again, several times each, with 5 mm of extra noise on the ranges:

| Recorded drive in the large hall | Matcher | Replays | Map error, 95 %: mean | Lowest to highest | Mean turn of the map |
|---|---|---|---|---|---|
| the way counts too | as before | 7 | 0.138 m | 0.09 to 0.18 m | 0.35° |
| the way counts too | 30 scans | 4 | 0.123 m | 0.09 to 0.15 m | 0.31° |
| the way counts too | finer angles | 6 | 0.112 m | 0.08 to 0.17 m | 0.25° |
| the way counts too | finer angles and 30 scans, as it is now | 6 | 0.094 m | 0.07 to 0.14 m | 0.21° |
| all four fixes | as before | 6 | 0.101 m | 0.07 to 0.12 m | 0.13° |
| all four fixes | finer angles and 30 scans, as it is now | 3 | 0.079 m | 0.05 to 0.11 m | 0.10° |

So it is both. The same drive gives anything from 0.09 to 0.18 m by chance, but the newer drive also turns the map more on
average. slam_toolbox corrected the heading in steps of 0.2°, the grid of its angle search (`fine_search_angle_offset`).
That grid is now half as wide, and a scan is matched against the last 30 instead of 10 (`scan_buffer_size`), for about a tenth
more computing time of the matcher. This lowers the error but does not rule out a bad run: one replay in six was still
above 0.12 m. These replays also served to choose the setting, and there is only one recorded drive of each kind, so other
drives may differ. The true pose was not recorded, it was worked out by fitting the scans to the true walls.

**Second and last round, declared before its runs.** Now with 25 m in `way_per_metre` and the finer matching above; the
explorer itself is the same. Two trial runs came first. Default hall, seed 5: 764 s, map error 0.07 m. Large hall, seed 4:
2241 s, map error 0.09 m; it drove back and forth for leftovers at the end. Both without contact and with every place found.
The runs to be judged are the default hall with seeds 1 and 2 and the large hall with seeds 2 and 3, once each. The large
hall with seed 3 is also driven with the version before (commit 1ff1583, with its own matcher settings) to compare with.
All five count. The goals are the same as before: no contact, every place found, a map error within 0.12 m in every run, and
a mean of the four savings of at least 15 %. If the version before misses 0.12 m itself, that is reported and changes nothing.
The share of wall faces read is worked out for every run from its recording, the same way as above.

**The second round missed its goal as well: the map is good again, but the time saved is too little.**

| Old to new | Default, seed 1 | Default, seed 2 | Large, seed 2 | Large, seed 3 |
|---|---|---|---|---|
| Time | 869 to 862 s, -1 % | 875 to 809 s, -8 % | 2447 to 2231 s, -9 % | over 2688 to 2174 s, at least -19 % |
| Map error, 95 % | 0.06 to 0.07 m | 0.08 to 0.07 m | 0.11 to 0.11 m | 0.07 to 0.08 m |
| Wall faces read, reconstructed | 94.8 to 95.8 % | 95.4 to 97.0 % | 94.7 to 94.9 % | 94.6 to 94.5 % |
| Unread and wide enough for a sign, reconstructed | 5.0 to 3.8 m | 3.0 to 3.2 m | 6.4 to 10.4 m | 10.2 to 8.2 m |

- No contact, every place found, and the map within 0.12 m in all of them.
- The mean of the savings is at least 9 %, not 15 %. The version before ran out of time in the large hall with seed 3, so that
  saving is not known exactly. It would have had to need about 3800 s for the mean to reach 15 %. When it was cut off it was on
  its way to a last piece of unknown floor, with every place found.
- The first start of the default hall with seed 2 failed before the robot was in the world: the description of the robot
  never reached the program that puts it there. Why is not known. It counts as a failed run, so not every declared run
  passed. The run was repeated once after all the others, and the table shows the repetition.
- With 25 m in `way_per_metre` as much wall is read as before the change, and most of the time saved in the first round is
  gone. So part of what the first round saved came from walls left unread. One run per seed does not say how large a part,
  as the matcher settings changed too and the same hall takes 764 to 862 s with different seeds.
- The closest pass was 0.06 m, to `person_2` in the large hall with seed 2. The person stood still and the robot moved at
  0.12 m/s. The version before came within 0.07 m of `person_3` with seed 3.

**With all four fixes below the three runs passed: default hall seeds 1 and 2, large hall seed 2.** With the first two
fixes alone all three runs in the large hall had passed as well, but driven again with the new planner and wheel control
both runs failed, one on a contact and one on time. The last two fixes come from them. One run in the large hall is little,
it needed 2447 s of the 2688 s allowed, and a person came within 0.04 m of the robot in it.

What had gone wrong with the rules alone, and what was changed:

- **Goals at the far end.** Nav2 plans in a window of 25 m to every side of the robot. With one region after the other
  the robot finishes one end of the hall first, and what is left lies more than 24 m away, at the edge of that window.
  Nav2 found no way, tried its recoveries for about 25 s each time, and the explorer gave those places up. Seed 1 lost
  area G that way, and seed 2 about 6 minutes. The robot now drives to such a goal in stages that end 5 m inside the window
  (`window_margin`), and chooses again at the end of a stage. That happened on two ways of seed 3 and one in the default
  hall, and the robot got there each time. Seeds 1 and 2 did not need it.
- **Low things.** Seed 1 touched a pallet (14 cm high) at 0.15 m/s, seed 2 a carton (18 cm high) while it turned at
  0.04 m/s. The lidar looks over both, only the depth camera sees them, and only ahead. Nav2 clears its costmaps where
  the robot stands, with some margin, so the edge of a pallet beside it was erased and nothing put it back. Driven again on
  purpose, the costmaps knew 59 (local) and 69 (global) of the 96 cells along the edge, and the robot touched it.
  `low_things` in `rover_navigation` now remembers what the camera saw until the camera sees the floor there or the robot is
  4 m away: 94 and 96 of 96 cells, no contact. That is one drive each way, and the carton was not driven again separately.
- **The end of a thing nobody has seen.** With that memory the robot still touched a pallet, at 0.12 m/s. The camera had seen
  its far end only. The robot came round to the near one in a curve, and the corner it touched stayed just outside the picture
  the whole way, so there was nothing to remember. Floor beside a low thing now counts as part of it, up to 0.4 m
  far, until the camera has seen it.
- **Goals the robot does not fit in.** That goal lay 3 cm from the pallet, chosen before the pallet was in the map. In the large
  hall Nav2 tried goals of this kind again and again with its recoveries, and about 200 s were lost. The explorer now
  chooses again as soon as the costmap shows that the robot does not fit where it is going.

About the earlier rows:

- **Contacts.** Two runs that are not in the table touched something, one a person in the default hall, one something
  not recorded in the large hall (three times). They had the first four rules, but Nav2's local costmap ignored the lidar
  then. Every row with rules has it.
  The contact in the row "first four rules, second run" was a person at the end of their way. The robot had been stuck in front of them for about
  50 s, each waiting for the other. Nav2's recovery then backed up and turned on the spot (0 m/s, 1 rad/s), and a corner
  of the robot touched the person before the behaviour noticed. The robot now asks the lidar before
  it turns on the spot in a recovery, and waits while anything is within 0.55 m of its centre.
- **The seeds** 1, 2 and 3 for the large hall and 1 for the default one were written down before the runs started.
- **The rows with stages and low things** were written down before they started as well. Every run counts, there were no
  others. In those that passed, the closest the robot came to anything was 0.04 m (a person, large hall, the last run). In the first
  run of seed 2 its own position was off by up to 0.66 m for a while (0.03 m at the end), in the later two by up to 0.25 m.
- **The time limit is 3 s per square metre**, so 1152 s and 2688 s. The walls to read grow with the floor (0.6 m per m² in
  both halls), but the ways between leftovers grow with the length of the hall as well: 2.2 s per m² in the default hall
  and 2.75 in the large one. The limit lies a tenth above the slower one. It is there to notice when exploring gets
  slower, not a goal: a first guess of 2 s per m², made before any hall was explored to the end, was never met.

## Distance to people

`lane_check` and `roam_check` in `rover_benchmark` compare navigation settings. `lane_check` drives up
and down the way of a person who stops whenever the robot is in front of them, `roam_check` explores the
unknown building for a fixed time. Both report contacts, how close the robot came to people while faster
than 0.2 m/s and where it got stuck. The same `--seed` gives the same sensor noise. Exploring meets people
by chance, so trust `lane_check` more. `trace_check` marks the floor around a goal as if somebody had stood there who has left, and sees whether the
robot still gets there. `goal_check` puts somebody on the goal who walks on only when the robot leaves them room.

Both costmaps once ignored the lidar: Nav2 drops every point higher than `max_obstacle_height`, and its
default for a source is 0. A test reads `nav2.yaml` for that now. Measured without and with the lidar:

| Run | Seed | Contacts | Closest to a person while moving | Map after 2 min | Time stuck |
|---|---|---|---|---|---|
| `lane_check`, 400 s | 1 | 2, 0 | 0.00 m, 0.16 m | | |
| | 2 | 1, 0 | 0.00 m, 0.17 m | | |
| `roam_check`, 480 s | 1 | 0, 0 | 0.11 m, 0.14 m | 233, 324 m² | 16, 42 s |
| | 2 | 2, 0 | 0.29 m, 0.08 m | 293, 319 m² | 47, 0 s |
| | 3 | 0, 0 | 0.35 m, 0.13 m | 303, 305 m² | 0, 51 s |
| `dock_check` | 1 | 0, 0 | 0.33 m, 0.07 m | | |
| | 2 | 0, 0 | 1.21 m, 0.43 m | | |

What was left were people who step in front of the robot and stop: the plan round them keeps 0.64 m from
their middle, which leaves 0.1 to 0.2 m. The long stops are at a goal behind a packing table that no
path leads to, with either setting.

So the controller now gives obstacles more weight and looks at them from 1.1 m, and the collision monitor
limits the robot to 0.15 m/s near anything that could be a person closer than 0.25 m beside it or 0.9 m
ahead. A person can also stand so near that the planner calls the robot's own place occupied, for which
Nav2 ends the goal at once: `behavior_trees/navigate.xml` asks again after a second while the controller
stays on the last path.
Without and with all of this, the lidar on in both:

| Run | Seed | Passes closer than 0.3 m | Closest while moving | Legs failed | Time per leg | Time stuck |
|---|---|---|---|---|---|---|
| `lane_check`, 400 s | 1 | 6 of 16, 0 of 11 | 0.15 m, 0.32 m | 1, 0 | 30 s, 30 s | 26, 0 s |
| | 2 | 4 of 15, 4 of 15 | 0.14 m, 0.21 m | 1, 0 | 30 s, 38 s | 65, 17 s |
| | 3 | 7 of 16, 1 of 16 | 0.18 m, 0.29 m | 0, 0 | 27 s, 31 s | 0, 0 s |
| `roam_check`, 480 s | 1 | 4 of 11, 1 of 5 | 0.17 m, 0.26 m | | | 43, 52 s |
| | 2 | 3 of 8, 0 of 8 | 0.08 m, 0.31 m | | | 0, 31 s |
| | 3 | 4 of 6, 3 of 8 | 0.13 m, 0.21 m | | | 51, 25 s |

No contact in any of them. In the 9 passes that are still closer the robot is down to 0.15 m/s or less at
the closest point, and the person stands still. The map is as large after 480 s (331 m²) but once grew
more slowly: 242 instead of 319 m² after two minutes. Aisles 2 m wide, without people, take as long as
before. "Start occupied" is no matter of the global costmap's `combination_method`: it came once in 400 s
with either value (`lane_check`, seed 1). With 1 (the larger cost wins), one of two such runs also found
no way through the lane any more after meeting a person, so it stays at 0. Docking works as before
(`dock_check`, seeds 1 and 2: 6 of 6, 2.6 to 3.5 cm off), and so does following (`follow_check`, seeds 1
and 2).

Again with the later features running as well, which slow the simulator to 0.8 of real time: `lane_check`
seed 2 without 7 of 17 and 0.14 m, with 4 of 14 and 0.26 m; seed 3 with 0 of 14; `roam_check` seed 1 with
0 of 4; no contact.

### Expecting where people walk: faster, not farther

Two switches of `rover.launch.py`. Both were off by default with the robot before, because together they save
time but do not keep the robot farther from people. With the camera on the mast `forget_traces` is on: it does not
see the floor within 0.70 m of the robot's centre, so nothing else clears what somebody leaves there who crosses
close ahead. The table below was measured with the robot before.

- `forget_traces:=true`. The depth camera sees somebody walk up to the robot, but not the floor behind them, so
  Nav2's voxel layer kept every place they had left: once a wall 3 m long, just where the robot should pass
  behind them. `FreshVoxelLayer` forgets a place when the lidar sees through it twice in a row and the camera had
  seen something there that reached through the lidar's plane, together with what was marked within 20 cm of it at
  the same time (shoes). Pallets and cartons are lower than that plane and stay.
- `predict_people:=true`. `PeopleLayer` makes the next three seconds of a tracked person's way expensive, never
  forbidden. Alone it is worse than nothing: in one trial 2 of 4 legs failed, the way ahead of the person being
  expensive and the way behind them full of traces. Use it with `forget_traces` only.

![The local costmap with and without the traces of a person](images/predict-people/traces.jpg)

The same moment of one drive in two costmaps fed by the same sensors. Dark: marked, brown: near it, blue: the
robot, red: where the person really is. They have walked from left to right.

Measured with `lane_check --seconds 300`, simulated, seeds 1, 2 and 3 declared beforehand, all 18 runs counted.
`along` is the way of `person_1`; with `--way across` the robot goes through an aisle and crosses the ways of both
people.

| Way | Setting | Runs that failed | Passes closer than 0.3 m | Closest while moving | Mean of the passes | Time per leg | Times stuck |
|---|---|---|---|---|---|---|---|
| along | default | 0 of 3 | 2 of 30 | 0.29 m | 0.38 m | 36.9 s | 1 (11 s) |
| | `forget_traces` | 1 of 3 | 1 of 21 | 0.29 m | 0.32 m | 29.8 s | 0 |
| | both | 0 of 3 | 2 of 31 | 0.29 m | 0.33 m | 30.0 s | 0 |
| across | default | 0 of 3 | 5 of 28 | 0.23 m | 0.58 m | 41.1 s | 0 |
| | `forget_traces` | 1 of 3 | 10 of 24 | 0.20 m | 0.45 m | 40.7 s | 4 (54 s) |
| | both | 0 of 3 | 7 of 39 | 0.23 m | 0.51 m | 35.8 s | 2 (21 s) |

No contact, and no leg failed in the 16 runs that got to the start. The two failed runs, both seed 3, ended before
they met anybody and have no numbers. In one Nav2 did not come up: a service call to the velocity smoother failed.
In the other the first goal was given up because the planner did not acknowledge a request within 40 ms; the state
estimator and the controller were late at that same moment. The new layer is unlikely to be the reason. Its part of
an update takes 0.1 ms, at most 3.1 ms in the global costmap and 7.4 ms in the local one, against 11 to 17 ms and
7 to 9 ms for Nav2's own part (medians, two drives of 150 s). It cannot be ruled out, as neither failure came again.

Not tried: the detailed world, the large hall, several robots (`/scan` and `/people/tracks` are fixed names), and
following a person with the switches on. Three seeds are few: the differences in close passes may be chance.

## World

A warehouse of about 24 x 16 m: racking aisles, a packing area, a loading bay, a charging corner and an
office. Areas A, B, C and D and the charging station each have a printed sign with an AprilTag
(family 36h11). Two people walk fixed routes, and loose pallets and boxes sit low enough to be missed
by the lidar, so the depth camera matters.

### The large warehouse

`layout:=warehouse_large` (or `LAYOUT=warehouse_large` for the `demo` service) swaps in a hall of
32 x 28 m, 2.3 times the floor. The default stays the hall above, and a test
compares its generated world with a stored checksum, so work on the large hall can not change it.

**Exploring the large hall to the end** passed in the three runs with the present code: every place found, no contact,
36 to 37 minutes of simulated time of the 45 allowed, map error 0.08 to 0.11 m. The numbers, also those of the runs that failed before, are in
[Exploration](#exploration). Driving to places and docking passed.

![The large warehouse from above, roof and south wall cut away](images/large-warehouse/overview.jpg)

More pictures are in [`images/large-warehouse`](images/large-warehouse).

| Place | Sign | What is there |
|---|---|---|
| Charging area | charging station | The sign with its two plates before a partition, three chargers behind barriers, drums, a pallet jack |
| High racks | area A (far end), area E (near end) | Six racks 3.9 m high, aisles 1.8, 2.6 and 3.4 m wide |
| Bulk storage | area B | Pallets stacked on the floor in blocks of different shapes |
| Packing area | area C | An L of conveyors with a cell inside, packing tables, a packer |
| Loading docks | area D | An open door with a lit, partly loaded truck outside behind a safety gate, a barrier between the bays, pallets and a pallet truck in the staging lanes |
| Cold room | area F | Panel walls, a doorway 1.8 m wide, a pallet stretch wrapper outside |
| Office | area G | Glass walls, desks, a clerk |
| Returns | area H | A crate, a parked forklift, loose pallets |

Four people walk, and a tugger with its driver goes between the racks and the packing area at 0.4 m/s. It stops for
the robot as people do; the benchmarks judge it as the box it is.

- **A lidar must be able to tell places apart.** No two pairs of racks of one size are the
  same distance apart, so the map cannot be shifted onto itself, and a test checks it.
- **Nav2 plans in a window of 25 m to every side of the robot.** Signs and the start therefore lie well
  inside the hall, so that every place is within the window from anywhere. A test checks that too.
- **Vehicles, meshes and floor plan are data.** `config/warehouse_large.yaml` holds the plan,
  `config/placements_large.json` what only the detailed world shows. `assets/scripts/build_world_large.py`
  makes the meshes, `assets/scripts/placements_large.py` places them and
  `assets/scripts/floor_light_large.py` bakes the light on its floor. Run all three, in the order
  placements, meshes, light, after a change of the plan.
- **The truck stands outside and is only scenery.** Its bed is level with the hall floor, the yard is
  1.2 m lower. A safety gate in front of the open door and the unbroken outer wall behind it are the
  same collision boxes in `low` and `high`, so no sensor and no wheel gets through. A test checks it.
  Facades, yard and sky (`assets/scripts/build_outside.py`) are only for the film cameras. Their
  colours are paler than real ones, because the lights are set for the hall and have to pass for daylight.

`explore_check` explores a whole hall and compares the map with the true walls:

    ros2 run rover_benchmark explore_check --layout warehouse_large
    ros2 run rover_benchmark nav_check --layout warehouse_large
    ros2 run rover_benchmark scenario --variant 5

## Several robots

`make fleet` starts two robots in the large hall (`src/rover_fleet`). A single robot is not affected: its launch files,
parameters and topics are the same as without the package.

![Left, two robots at a narrow aisle between high racks; right, both on their shared map, one waiting outside](images/fleet/narrow-aisle.webp)

*Simulator run at 3 times its speed, film rendered afterwards from the recorded positions. The right side is what the robots published.*

- **Each robot is a whole robot.** Its sensors, EKF, SLAM, Nav2, sign reader and mission run in a namespace of their own (`robot_1`,
  `robot_2`), transforms included, with unchanged frame names. The launch file includes the launch files of a single robot.
- **One map for both.** They start on the same saved map and each finds itself on it with one lidar scan (`rover_maps`). So a
  position means the same to both. The map in the package was made by one robot exploring the hall. From there on each robot
  keeps mapping for itself. Robots that make the map together: [below](#exploring-together).
- **They know of each other by telling, hardly by seeing.** At the height of the lidars the other robot is only
  as large as the core between the two halves of its body. So each robot reports its place five times a second. It goes into the other one's costmaps as the
  mask of a `KeepoutFilter`, which leaves no traces behind, and as points into its collision monitor. A robot that falls
  silent stays where it was last.
- **Keep right.** Two robots that met head-on once both dodged to the same side and passed at 0.21 m. Now each finds extra cost to the
  left of a robot that comes towards it, and from 2.5 m on that side stays the same until they are past each other.
  The cost reaches from the other robot to half way between them, where they will meet.
- **One at a time in a narrow aisle.** Two robots abreast need 2.2 m. Strips narrower than that and at least 1.5 m long are looked for in the
  robots' own map (`aisles.py`), not in the plan of the building. An aisle belongs to the robot in it, else to the one that
  asked first, at the same moment to the lower number. The other one waits 2 m before it, with its task kept. If the traffic node dies,
  nobody waits any more and the collision monitor is what is left.
- **The rule holds from the start.** The aisles come from the saved map, before anybody drives. They used to come from the first live map,
  which shows a few metres until the saved one is loaded, and in one run the rule was off because of that. Orders to drive are
  kept until every robot has the saved map and its places (`/fleet/ready`). "Stop" always works and drops them.
- **Nobody waits inside an aisle.** A robot that wants from one narrow aisle into another drives out first and waits in the open. So two
  that want each other's aisle cannot wait for each other for ever. Aisles less than 1.5 m apart count as one, as there is no
  room to wait in between.
- **A robot that only stands in the aisle** is waited for 15 s. Then the aisle is closed for the other one's planner, as the mask of a
  `KeepoutFilter`, and it says so. It takes another way, or if its goal is in there, its mission says that it cannot get
  there and gives up. The aisle opens again when the first robot leaves or gets a task.
- **Changing places.** The planner keeps off the spot where the other robot stands. Two robots sent to each other's places therefore
  both found no way and stayed. If the other one is on its way elsewhere, the plan may end there; the controller and the
  collision monitor still keep off its body.
- **Orders.** The dispatcher takes the place of the parser node. "Robot two, go to area B" goes to that robot, "send a robot to area C" or
  just "go to area C" to the free robot with the shortest path, asked from each robot's planner. If both are busy, the order waits.
- **Stop** goes from the stop listener to both missions directly, not through the dispatcher. That also means that a *spoken* "robot
  two, stop" stops both: the listener does not wait for the rest of the sentence. Typed, it stops that robot only. Any stop, also one
  for a single robot, drops the orders that wait in the queue: nobody sets off after a stop without a new order.

Measured with `fleet_check` in the large hall, plain world, people walking, judged by ground truth. The runs were declared before they
were started, and all of them are listed:

| Run | Orders | Steps passed | Bodies apart when passing each other in the open |
|---|---|---|---|
| seeds 1, 2, 3 | typed | 6, 6, 6 of 6 | 1.08 to 2.00 m (9 meetings) |
| seed 4, robot one sent into the aisle first | typed | 6 of 6 | 1.50, 1.82, 0.40 m |
| seed 5 | spoken, synthetic voice | 5 of 6 | 0.63, 1.75, 1.39 m |
| seed 1 again, after a review and a merge had changed the code | typed | 6 of 6 | 0.89, 1.42, 2.27 m |

No contact in 925 m of driving, with each other or anything else. The two were never in the aisle together. Each found its place on the map
within 1.2 cm, and both stood 0.2 to 0.46 s after "stop". The step that failed: "send a robot to the south gate" was
heard as "send a robot to the south. 8." three times, so nobody set off (the parser takes that for the gate now, see [rover_voice](../src/rover_voice/README.md)). The other 16 spoken orders were understood at once.
With the last three rules above, all eight steps of the check, typed orders, again declared first: seeds 1 and 2, and seed 3 with the robots
asking for an aisle 8 m before it instead of 2, because the aisles of this hall lie far apart. 8 of 8 in each, no contact in 744 m, never both in
the aisle, 0.52 to 2.77 m apart in 9 passes in the open. Sent to each other's places in two aisles, both arrived within 32 to 39 s. In these three runs
neither had to wait for that; in a development run one did, outside. Sent into the aisle in which the other one stood without a
task, the robot said so and gave up after 70 to 85 s. After `main` had changed the mission, seed 4 with four of the steps, the last two among them: 4 of 4, no contact.

An earlier series was broken off after its first run (5 of 6, a fault of the check) because it showed the 0.21 m; "keep right" came from it.

**Computing.** Two robots run at 0.55 to 0.62 of real time on 4 cores without a graphics card, one with the same few nodes at about 1.0. So in
the fleet the optional features are off: heat map, zones, inventory, people tracking, history, health page, lights.

**Limits.** Somebody who stops on a goal can block it for good: people here stop for a robot within 0.9 m before them, and the robot waits for its goal
to become free. In a trial of the new robot, robot one gave up on the south gate for that reason. Sent to that gate 12 times, a single robot
always arrived, but three times it took 35 to 55 s instead of about 15. Backing up 0.6 m instead of 0.3 did not help (105 instead of 87 s of standing).
Two robots, not more. A robot is not told to move aside: one that stands on another one's goal without a task stays, and the other one
gives up after about a minute.
The rule for aisles holds for driving to a place and exploring, not for following a person or docking. No arm, and nobody plans who charges
when. The seed changes only the sensor noise, so the runs are alike. Not tried in the detailed world. One start of the
fleet in about twenty stayed without a clock; the cause was not found.

### How much the simulator can carry

**Recommendation for stages 3 to 6, on 4 cores: two robots, at most 50 boxes that can move, every other box fixed, up to 300 in all, with
`savings:="fixed_boxes simulator_first nav2_together slow_cameras"`.** 120 simulated seconds then take about 6 minutes on the wall, after 3 to 4
minutes of starting. Three and four robots are not usable on 4 cores.

- **Measured.** Two robots with 300 boxes, all fixed, and the four switches: 0.34 of real time, mean of three runs (0.29 to 0.39), so 5 to 7
  minutes. Without switches it is 0.13, or 15 minutes. Two robots with 50 free boxes and no switch: 0.38, or 5 minutes.
- **Guessed.** 50 free boxes among 250 fixed ones will be slower than either, perhaps 7 to 8 minutes. It was not measured, because the switch
  fixes **all** boxes and a fixed box cannot be picked up. Until the simulator can replace a fixed box by a free one when a robot comes for
  it, a scenario that moves boxes has 50 in all and leaves `fixed_boxes` off.
- **Not measured.** A computer with a graphics card; whether people and labels are seen as well with `slow_cameras`. A scenario about the
  camera leaves that switch off. All switches are off by default.

`load_check` measures this and passes or fails nothing: the plain world of the large hall, the saved map, nobody walking, the boxes in
finished piles as `rover_stacking` plans them. Each robot drives to and fro on a lane of its own, and the lanes do not cross. Time counts
from when every robot has reached its first place. Computers differ, so each job on GitHub first measures a case to compare with on the same
one. Start it there with `load-2-50` and the like in `only`.

**Robots and boxes.** GitHub, 4 cores, 15.6 GB, one run each, 120 simulated seconds unless another time is given. "Cores" are what would be
needed to keep up with real time. "Late" counts how often the 20 Hz loop of the controller was late.

| Robots | Boxes | Share of real time | against one robot without boxes | Cores, all | Gazebo: physics / pictures / rest | Programs of each robot | Late | Memory (GB) |
|---|---|---|---|---|---|---|---|---|
| 1 | 0 | 0.905 | 1.01 | 3.9 | 0.16 / 1.58 / 0.23 | 1.81 | 9 | 2.5 |
| 1 | 50 | 0.660 | 0.72 | 5.2 | 0.91 / 1.63 / 0.30 | 2.18 | 4 | 2.7 |
| 1 | 150 | 0.436 | 0.44 | 5.9 | 2.01 / 1.29 / 0.31 | 2.11 | 11 | 3.1 |
| 1 | 300 | 0.227 | 0.23 | 10.7 | 3.97 / 1.90 / 0.62 | 3.93 | 26 | 3.8 |
| 2 | 0 | 0.588 | 0.60 | 6.3 | 0.22 / 1.75 / 0.34 | 1.89 | 10 | 4.2 |
| 2 | 50 | 0.383 | 0.39 | 9.8 | 1.03 / 2.77 / 0.38 | 2.69 | 37 | 4.4 |
| 2 | 150 | 0.213 | 0.22 | 16.8 | 2.61 / 2.92 / 0.76 | 5.08 | 105 | 4.9 |
| 2 | 300 | 0.105 | 0.11 | 33.6 | 5.87 / 6.00 / 1.18 | 9.95 | 124 | 5.6 |
| 3 | 0 | 0.302 | 0.30 | 12.5 | 0.22 / 3.13 / 0.45 | 2.78 | 64 | 6.4 |
| 3 | 50 | 0.156 | 0.16 | 24.7 | 1.10 / 2.98 / 0.89 | 6.38 | 147 | 6.6 |
| 3 | 150 | 0.049 | 0.05 | 78.6 | 3.63 / 6.43 / 1.80 | 21.7 | 1006 | 7.1 |
| 3, 101 s | 300 | 0.034 | 0.04 | 115.4 | 7.19 / 8.69 / 2.44 | 31.6 | 780 | 7.8 |
| 4, 106 s | 0 | 0.035 | 0.04 | 111.4 | 0.51 / 4.40 / 1.84 | 25.6 | 1247 | 9.0 |
| 4, 41 s | 50 | 0.014 | 0.02 | 284 | 1.64 / 7.59 / 3.78 | 66.2 | 4863 | 9.3 |
| 4, 73 s, repeated | 50 | 0.024 | 0.02 | 160.8 | 1.34 / 4.99 / 2.44 | 37.1 | 2368 | 9.1 |
| 4 | 150 | did not come up in three starts | | | | | | 9.1 |
| 4 | 300 | 0.050 | 0.05 | 77.4 | 4.75 / 6.74 / 1.83 | 15.6 | 526 | 10.4 |

- Three robots with 50, 150 and 300 boxes were measured a second time, and the table has the second runs: in the first ones a fault of the
  check gave robot 3 no order, so it stood still.
- No robot touched anything. Paths were aborted only with four robots and 50 boxes, 9 and 31 times.
- **What takes the time.** Boxes cost physics, robots cost pictures and their own programs. Each robot's programs take 0.9 to 1.4 cores per
  second on the wall, however slow the simulator is, and it gets what is left. **Guessed:** that is because loops in Nav2 and `slam_toolbox`
  keep time by the clock on the wall.

**Savings.** Two robots, 300 boxes. First on one computer, an Intel Xeon at 2.1 GHz with 4 cores, 40 simulated seconds:

| Switched on | Share of real time, each run | Gazebo: physics / pictures / rest (first run) | Programs of each robot | Memory (GB) |
|---|---|---|---|---|
| nothing | 0.131, 0.135 | 5.00 / 3.70 / 1.20 | 6.78 | 5.6 |
| `simulator_first`: Gazebo at normal priority | 0.137 | 5.01 / 3.67 / 1.27 | 6.63 | 5.6 |
| `nav2_together`: Nav2 of a robot in one process | 0.143 | 4.96 / 3.68 / 1.18 | 5.56 | 5.1 |
| `slow_cameras`: 5 pictures a second instead of 10 | 0.132 | 5.07 / 2.64 / 1.23 | 7.06 | 5.6 |
| `fixed_boxes`: boxes that cannot move | no start, 0.268, 0.227 | 0.48 / 3.55 / 0.63 | 3.59 | 5.6 |
| fixed, `simulator_first` | no start, 0.260 | 0.47 / 3.69 / 0.69 | 3.71 | 5.5 |
| fixed, `nav2_together` | no start twice, 0.246 | 0.56 / 3.79 / 0.76 | 3.76 | 5.2 |
| fixed, `slow_cameras` | 0.279 | 0.56 / 2.74 / 0.71 | 3.81 | 5.6 |
| fixed, `nav2_together`, `slow_cameras` | 0.285, 0.290, 0.254 | 0.61 / 2.71 / 0.75 | 3.29 | 5.2 |
| all four | 0.385, 0.289, 0.339 | 0.44 / 2.42 / 0.58 | 2.26 | 5.1 |

Then on GitHub, 120 simulated seconds, without and with the switch on the same computer:

| Switch | Without | With | Gain |
|---|---|---|---|
| `fixed_boxes` | 0.130 | 0.244 | 1.88 times |
| `simulator_first` | 0.144 | 0.149 | 1.03 times |
| `nav2_together` | 0.103 | 0.111 | 1.08 times |
| `slow_cameras` | 0.097 | did not come up in two starts | |

- **Measured.** Only `fixed_boxes` shows a clear gain alone. Each of the others is worth less than 10 % alone, which one run cannot prove.
  Together they bring fixed boxes from a mean of 0.25 to 0.34, so they stay in the recommendation.
- **Tried and taken out: a whole pile as one free body.** The world alone with 300 boxes ran at 0.016 of real time, separate free boxes at 0.21
  to 0.23, fixed ones at about 1.0.
- **Not built: one map server for all.** Each robot runs its own `slam_toolbox`, which also finds its place on the map: 0.54 of a robot's
  3.59 cores with fixed boxes. **Guessed:** another way to find the place would cost a good part of what is saved.

**Four robots on that computer.** The launch file takes up to four, only to measure; robots 3 and 4 start 60 and 120 s later.

| Attempt | Result |
|---|---|
| No boxes, Fast DDS as it was | Did not come up: robot 1's controllers waited for its description for ever |
| 400 ports, 10 s of patience | Did not come up: the robots queue for one lock to start their controllers, and two gave up |
| and a lock for each robot | Up after 594 s, but Nav2 shut down in all four, so nobody drove. 0.23 of real time, standing |
| the same again | Did not come up in 32 min: the description of a robot got lost, and the simulator waited for it |
| and robots 3 and 4 started later | Up after 930 s, all drove. **0.043 of real time**, 20 s measured |
| 300 boxes, all switches but `simulator_first` | Robots 1 and 2 did not reach a first place in 47 min. Why is not known, the log was lost |
| 300 boxes, all four switches | No result: stopped by its time limit of 50 min, with the 40 s not yet measured |

**The description that got lost.** `robot_state_publisher` sends it once and keeps it for whoever comes later; `create` and the controllers
inside Gazebo wait for it without a limit. Neither the order of start nor the QoS was at fault. In a start that hung, the
common queue of Fast DDS had been deleted in use, the programs hung on some 60 copies of it, and a new program heard 11 of about 64. Sending again
would not have helped. The cause was our own setting of 10 s for the time above. Starts of two robots in an empty hall, `map:=none`:

| Time, ports | Came up | Lost a description |
|---|---|---|
| 10 s, 400 | 11 of 14 | 3 |
| 60 s, 400 | 11 of 13 | not looked into |
| 10 s, 400, a port number for each program | 5 of 9 | at least 3 |
| 10 s, 400, discovery over UDP | 5 of 6 | 0, but it took 15 to 26 s |
| 3 s, 400 | 11 of 15 | at least 3 |
| **1 s, 100 (as it was before, and now again)** | 15 of 15 | 0 |
| 1 s, 400 | 26 of 30 | 0 |

With 1 s and 400 ports, one robot came up in 10 of 10 starts and one with the arm in 5 of 5; with 3 s in 4 of 5 and 5 of 5. A test freezes one program for 12 s while
others start: with 10 s they end up on 8 copies, with 1 s on one. It does not see the fault of 3 s.

**Still open.** Four of those 30 starts did not come up, for other reasons. In one the answer to the program that starts the controllers
got lost; it asks again after 60 s, when the trial was already over. In two Gazebo stopped while it loaded the controllers of robot 1, after the
description had arrived, and in one `create` did not get as far as asking. These three came one after the other; why is not known. So a start can
still hang, and `load_check` starts such a case once more and says so. Whether the 400 ports had a part in them is not
known. Only four robots need them, and those are not usable here, so the fleet has its old settings again: 1 s, 100 ports, and two robots
start at once, without the timer and the locks of their own that four need. To measure four again, set `mutation_tries` to 400 in
`docker/fastdds.xml`. The speeds on GitHub and the savings were measured with 10 s and 400 ports. With the old settings `fleet_check` came up
and passed in 10 of 10 runs on GitHub, and in 10 of 10 before this work. The traffic rules were made for two
robots: three at an aisle or head-on were not tried.


### Exploring together

`ros2 launch rover_fleet fleet.launch.py map:=none` starts the robots in a hall nobody knows. "Explore the building" sends all of them,
"robot two, explore" one.

- **One frame from the start.** The distance between their chargers is known, so the odometry of each starts there, and all maps
  begin in the frame of the first robot.
- **Each keeps its own SLAM, a node joins the maps.** `fleet_map` gives every robot the joined map in its own frame; the explorer and
  the planner work on that, the controller on what the robot sees itself. The maps drift apart, so every new one is fitted to the others: by its walls, and
  by the signs both have read. A fit that the signs contradict is refused, because racks look alike and an aisle further on
  fits as well. The node is C++ in a package of its own, `rover_fleet_map`, as `rover_fleet` is all Python.
- **The work is shared by telling.** Each robot says once a second where it is, where it is going, which walls it has read and what
  it has given up. A goal close to that of another robot, or nearer to another robot, counts as a longer way, up to 12 m; one
  within 1.5 m of it is left alone if the other one is nearer. After 5 s of silence a robot's goals are free again. One with
  nothing left to do waits until the others are done.
- **One map to keep.** When all are done, their pose graphs are put into one: the scans of the others are matched against those of
  the first, and the whole is solved again. It is saved like any map of `rover_maps`, and every robot loads it.
- **One that fails holds up nobody.** A robot that is silent for 10 s, or cannot load the map, is left out: the others go on, and people are
  told which one is missing. It gets no more orders, unless by name. If the maps could not be put together at all, the
  robots say so, and the next exploration tries it again.

**One robot alone, measured first.** `explore_check --layout warehouse_large` on `d252251`, three runs, before two robots had explored
at all. The time counts from the order until the explorer says that everything is seen; the map is finished then.

| Seed | Time | Driven | Map error (95 %) | Longest wall drawn twice | Places | Contacts |
|---|---|---|---|---|---|---|
| 1 | 1977 s | 613 m | 0.114 m | 1.2 m | 9 of 9 | none |
| 2 | 2172 s | 682 m | 0.055 m | 0.3 m | 9 of 9 | none |
| 3 | 2058 s | 650 m | 0.054 m | 0.9 m | 9 of 9 | none |

The mean is 2069 s. Targets for two robots, fixed with these numbers and before their first run: at most 65 % of that, 1344 s,
counted from the order until every robot goes on with the common map, which is longer than until the last one
stops; both end by themselves; every place found; no contact; map error at most 0.12 m; no wall drawn twice over more
than 2 m. "Drawn twice" is a row of obstacle points more than 0.15 m from every true surface, beside a wall that is on the
map in its right place as well; the column above was taken from the images of the three maps.

**First trial with two robots**, seed 1, on `19de403`, not one of the counted runs: 1212 s until both went on with the common map, 59 % of
the mean above. Both ended by themselves, within a second of each other, after 429 and 434 m, so together they drove a third more than one robot alone. Of the
0.5 m squares each of them drove over, 39 % were driven over by the other one, too. Map error 0.060 m, no wall drawn twice, 9 of
9 places, no contact, joining and loading the maps took 21 s. The simulator ran at 0.57 of real time.

In the counted runs, seeds 1, 2 and 3, `fleet_check` then drives on the map that run has made, in a new simulation. A run passes only if both do.
Tried once before them, not counted: `fleet_check` on the map of the trial above passed, 8 of 8 steps, no contact, and two robots explored the
small hall in 690 s, map error 0.095 m, every place found, no contact.

**First final round** on `90e090d` (GitHub Checks 52930827707): 7 of 9 checks passed. Exploring met every target:

| Seed | Time | Map error (95 %) | Longest wall drawn twice | Places | Contacts | `fleet_check` on this map |
|---|---|---|---|---|---|---|
| 1 | 1099 s | 0.046 m | 0.15 m | 9 of 9 | none | **failed**, 4 of 8 steps: the robots gave up |
| 2 | 1215 s | 0.031 m | 0.50 m | 9 of 9 | none | passed, 8 of 8 |
| 3 | 1047 s | 0.039 m | 0.71 m | 9 of 9 | none | **failed**, cut off by the limit of 105 minutes in the last step |

The mean is 1120 s, 54 % of one robot. `fleet`, `explore`, `lane`, `surprise`, `pile` and `deliver` passed.

**Why the robots gave up on their own map.** The controller stopped 110 times with seed 1 and 142 times with seed 3, because the position of the robot on the
map (`map` to `odom`) was up to 3 s old. `slam_toolbox` draws the whole map anew from all its scans every second, and new scans have to
wait for that. The joined map has the scans of both robots, 2214 in the trial. As soon as drawing takes longer than the second, the next
drawing begins at once, and the scans get their turn only by chance. Measured with `slam_toolbox` alone, without a simulator, on one
core or a quarter of one, with recorded scans at 10 Hz:

| Map | Scans | Drawing it, full core | Drawn every, quarter of a core | Position too old, quarter of a core | At worst |
|---|---|---|---|---|---|
| One robot | 613 | 0.14 to 0.19 s | 1.0 s | 34 % of the time | 0.55 s |
| Joined | 2214 | 0.42 to 0.61 s | 2.1 s | 87 % | 3.74 s |
| Joined, never drawn | 2214 | | | 6 % | 0.34 s |
| Joined and thinned | 579 | 0.11 s | 1.0 s | 23 % | 0.48 s |

So once all scans have found their places, `join_graphs` keeps only one every 0.5 m; the size of the map then depends on the hall and not on
how often it was driven over. The scans that stay do not move. Readings with no obstacle of the full map within 0.1 m are taken out of them: people who
walked by, whom the many scans had wiped out and the few would not. Without that the largest error was 2.9 m, with it 0.19 m. The error of
95 % went from 0.060 to 0.063 m, and the files from 100 to 31 MB. The robots still add scans as they drive, on a map of one robot as well: on
this computer drawing would take a second at about 5000 scans.

A first trial of `fleet_check` with the thinned and with the full map, not counted, was of no use. Four busy loops were to slow the computer down,
and slowed it so much that no robot left its charger: every step that ended had failed on both maps, and both runs were cut off after 55 minutes.
The controller never stopped, but no robot drove either. 
A second trial on `e00ee24`, not counted, with the thinned map and one busy loop: passed, 8 of 8 steps, no contact, at 0.24 of real time. Both
robots found themselves at once, 5 mm off, and the controller never stopped. The full map was not driven at this speed for comparison.

**Second final round** on `e00ee24` (GitHub Checks 52966055783): 7 of 9 checks passed. The robots knew where they were all the time (no late
position, the controller never stopped), and two other faults came up:

| Seed | Time | Driven | Map error (95 %) | Longest wall drawn twice | Places | Contacts | `fleet_check` on this map |
|---|---|---|---|---|---|---|---|
| 1 | 1248 s | 367 + 457 m | 0.080 m | 0.00 m | 9 of 9 | none | **never started** |
| 2 | 1003 s | 354 + 376 m | 0.073 m | 0.85 m | 9 of 9 | none | passed, 8 of 8 |
| 3 | 1415 s | 469 + 541 m | 0.111 m | **2.05 m**, the limit is 2 | 9 of 9 | none | passed, 8 of 8 |

The mean is 1222 s, 59 % of one robot. `fleet`, `explore`, `lane`, `surprise`, `pile` and `deliver` passed.

- **A wall drawn twice.** With seed 3 the north wall, 24 m from the start, was on the map a second time, 16 to 26 cm beside the first. Whether one
  robot's own map already had that is not known: those maps were not kept. SLAM holds a scan only to those taken near it, so what was seen on two
  visits from different places can lie apart. `join_graphs` now goes on when all scans have been added: one every 0.5 m of way is
  matched against those of another visit, of the other robot or of the same one, that met the same things, wherever they were taken
  (`match.hpp`, every point is drawn to the wall next to it). Then all find their places again, up to five times, until 95 % of them move less than 1 cm.
- **The fleet check did not start.** One program held the lock with which the wheel controllers are started one after the other, and said nothing;
  the other robot gave up waiting. The cause is not proven. The guess was shared memory left by the killed simulation of the exploring. In a small
  test, 40 times eight programs were killed while one lived on, and the next ones always started. A lock left taken on purpose cost 10 s,
  not for ever. What could be left over is now gone all the same: exploring and `fleet_check` run in programs of their own, and before
  every start what still runs of the last simulation is ended and its shared memory removed. The logs of all starts are kept.

The exploring with two robots of the first trial, and two more pairs with the map of one robot that is part of this project, joined without and with the new step:

| Maps | Error (95 %), without | with | Longest wall drawn twice, without | with |
|---|---|---|---|---|
| Robot 1 and robot 2 | 0.063 m | 0.056 m | 0.00 m | 0.00 m |
| Robot 1 and the project's map | 0.073 m | 0.065 m | 0.25 m | 0.30 m |
| Robot 2 and the project's map | 0.072 m | 0.079 m | 0.30 m | 0.25 m |
| The project's map and robot 2 | 0.109 m | 0.104 m | 0.30 m | 0.30 m |
| Robot 1 and robot 2 of the trial below | 0.100 m | 0.076 m | 0.40 m | 0.50 m |

So it does no harm here and gains a little, but none of these maps had the fault of seed 3. Thinning is not to blame on them: drawn from all
scans, the longest wall drawn twice differed by 0.05 m at most. One robot's own map did have a wall drawn twice, 1.0 m long, which was gone after joining.
Every run now also judges the map each robot has made by itself (`own_maps` in the report) and keeps it.

Tried once on `fe244a3`, not counted: seed 3, exploring and then `fleet_check` with one command, at 0.33 of real time. Passed: 1167 s, 434 + 381 m,
error 0.076 m, longest wall drawn twice 0.50 m, 9 of 9 places, no contact; `fleet_check` came up at the first start and passed, 8 of 8, and the
controller never stopped. The robots' own maps had an error of 0.101 and 0.075 m and a wall drawn twice over 0.54 and 1.20 m, so a good part of
that comes from the SLAM of a single robot.

**Third final round** on `fe244a3` (GitHub Checks 52986923938), each seed twice. `fleet`, `explore`, `lane`, `surprise`, `pile` and `deliver`
passed. Exploring kept every target, but `fleet_check` on the new map failed twice, by faults in the traffic between the robots:

| Seed, run | Time | Map error (95 %) | Longest wall drawn twice | The same on the map of robot 1 / 2 alone | `fleet_check` on this map |
|---|---|---|---|---|---|
| 1, first | 1201 s | 0.063 m | 0.75 m | 0.90 / 0.95 m | passed, 8 of 8 |
| 1, second | 1187 s | 0.065 m | 0.55 m | 1.11 / 1.20 m | passed, 8 of 8 |
| 2, first | 1087 s | 0.081 m | 0.80 m | 5.30 / 0.85 m | **failed, 7 of 8**: a robot stood without a word |
| 2, second | 1306 s | 0.099 m | 0.30 m | 1.15 / 0.65 m | passed, 8 of 8 |
| 3, first | 1334 s | 0.110 m | 0.65 m | 1.65 / 0.60 m | **failed, 7 of 8**: passed at 0.08 m |
| 3, second | 1080 s | 0.087 m | 0.11 m | 2.35 / 0.54 m | passed, 8 of 8 |

So 4 of 6 passed. The mean is 1199 s, 58 % of one robot. Everywhere 9 of 9 places, no contact, and the controller never stopped. The walls
drawn twice come from the SLAM of single robots, and the matching takes them out again: 5.30 m on the map of one robot, 0.80 m on the joined one.

- **Passed at 0.08 m, the limit is 0.3.** Both had turned to the same side, one of them against the rule to keep right, and drove side by side for
  13 s, ever closer. The rule held only while the other robot came nearer, and side by side neither does. Now the side stays the same from
  2.5 m on until they are past each other, or for 20 s if the other one has stopped. The first two rows of the table below show what that changed.
- **A robot stood for 240 s without a word.** Nav2 lost a request, as in `lane` further up, but this time one to the planner. The tree asks three
  planners in turn, and the third was asked just when the second had answered. That this can happen is measured: of 5000 requests to
  Nav2's action server, each sent as soon as the last was answered, 7 were accepted and never begun. The log of the run fits, but does not prove
  it. Nav2's behaviour tree waits for the answer without a limit. Now a planner that has not answered after 10 s is asked again (`AnswerInTime`),
  once, and then counts as failed. And whatever else may go wrong: a robot that is on one spot for 120 s during a drive ends that
  drive, tries once more, and then says that it can't get there.

40 passes in the open before the repair, 40 after it and 40 with a second step, on the map of the seed 3 trial, at 0.3 of real time and without contact:

| | Smallest gap | Under 0.3 m | 0.3 to 0.5 m | Median |
|---|---|---|---|---|
| Before, `fe244a3` | 0.23 m | 1 | 3 | 0.98 m |
| After, `e9dce88` | 0.34 m | 0 | 3 | 1.32 m |
| With the second step | 0.44 m | 0 | 1 | 1.54 m |

The aim was none under 0.3 m and clearly fewer from 0.3 to 0.5 m. The repair reached only the first, and one pass against none is too few to prove it. The
0.23 m were not the fault of the round either: one robot crept past while the other drove to its goal right beside that way. In two of
the three narrow passes that are left, one robot turned to its left early, probably because its goal lay there.

So a second step came after the fourth final round: the extra cost no longer lies only beside the oncoming robot, it reaches from there to half way between the
two, where they will meet. It is still only cost and closes no way. Of 40 passes 2 were under 0.7 m, before 10 and 11. Then on `0c7d984` on GitHub
(Checks 53034922113 and 53034926241), everything passed without contact: `lane`, `fleet_check` four times on the project's map, and seeds 1, 2 and 3 of
exploring, each with `fleet_check` on the new map. The 21 passes in these seven `fleet_check` runs were 0.77 to 2.61 m apart, in the fourth final round 0.33 to 2.42 m.
Exploring took 1272, 1212 and 1150 s, with a map error of 0.083, 0.112 and 0.077 m and a wall drawn twice over 0.10, 0.60 and 0.95 m.

**Fourth final round** on `e9dce88` (GitHub Checks 53015049001), each seed twice. All six passed, and `fleet`
(twice), `explore`, `lane`, `surprise`, `pile` and `deliver` too:

| Seed, run | Time | Driven | Map error (95 %) | Longest wall drawn twice | The same on the map of robot 1 / 2 alone | `fleet_check` on this map | Gaps of its 3 passes |
|---|---|---|---|---|---|---|---|
| 1, first | 1275 s | 452 + 431 m | 0.059 m | 0.27 m | 0.60 / 0.27 m | passed, 8 of 8 | 0.34, 2.42, 0.40 m |
| 1, second | 1225 s | 438 + 469 m | 0.071 m | 0.11 m | 0.16 / 0.66 m | passed, 8 of 8 | 0.69, 1.60, 0.59 m |
| 2, first | 1037 s | 360 + 389 m | 0.074 m | 0.20 m | 0.95 / 1.35 m | passed, 8 of 8 | 1.27, 0.33, 2.35 m |
| 2, second | 1244 s | 355 + 423 m | 0.069 m | 0.95 m | 1.41 / 1.65 m | passed, 8 of 8 | 1.00, 1.69, 0.48 m |
| 3, first | 1250 s | 491 + 338 m | 0.051 m | 0.80 m | 1.15 / 0.38 m | passed, 8 of 8 | 0.56, 2.05, 0.93 m |
| 3, second | 1127 s | 405 + 366 m | 0.083 m | 0.75 m | 1.25 / 1.50 m | passed, 8 of 8 | 0.43, 2.14, 2.25 m |

The mean is 1193 s, 58 % of one robot. Everywhere 9 of 9 places, no contact, `fleet_check` came up at the first start, and the controller never
stopped. On the map that is part of the project, `fleet_check` passed twice, with gaps of 0.64, 1.20, 0.59 m and 0.53, 1.69, 0.83 m. The smallest gap of the
round, 0.33 m, is just over the limit; that was before the second step. `AnswerInTime` and the watch of 120 s never had to act in these runs. So they are shown to work
only by their tests: with a planner that does not answer, and with a drive that stays on one spot.

**Repeated later, and less reliable than it looked.** On 1 January 2027 `fleet_explore_check` ran 21 more times on GitHub, on the version above and on
three steps of the work on the load of the simulator. That work changed nothing in exploring itself. All runs:

| Version | Passed | What failed |
|---|---|---|
| `6bab3ff`, the version above | 3 of 6 | a wall drawn twice over 2.95 m; the same over 4.3 m, with a map error of 0.129 m; `fleet_check`: the robots passed at 0.26 m |
| `418b787`, 10 s and 400 ports in Fast DDS | 2 of 3 | a map error of 0.133 m |
| `eaa16c9`, the same settings | 3 of 6 | a wall drawn twice over 4.3 m; `fleet_check` twice: a robot gave up in the aisle, and a controller that no longer answered |
| `e16c0d9`, the old settings, robots started by a timer | 4 of 6 | `fleet_check` twice, at its start: one robot did not find itself, and in the other run nothing was heard of both |

- **Measured.** 12 of 21 passed. In 4 of 21 the map was the reason (limits: 0.12 m, and 2 m of wall drawn twice), on old and new versions alike.
  So the good rounds before were partly luck. Nobody touched anything, every place was found, and the mean times were 1162 to 1296 s.
- Why walls are drawn twice, and why two robots pass closely in the open, is answered below.
- The two failed starts are why two robots start without a timer again. That it was the timer is **guessed**.

**Why a wall is drawn twice.** One exploring with seed 3 was recorded here and its two maps joined again and again, without driving. With the order of the
robots changed, or the start off by some centimetres, 12 of 12 maps were good, so joining is not a matter of luck. Then the robots' own maps were bent
on purpose before joining, as by a SLAM that drifts between two visits: smoothly along the way, by random shifts every 40 m
(standard deviation 0.10 or 0.05 m, and 0.17 or 0.09 degrees). That gave the fault of the runs above, walls drawn twice over up to 6.7 m.

The cause on these maps: `join_graphs` added its links between two visits to those that SLAM had made itself, before and while the second robot
was added. Those hold a wall where it was when the robot came back, in the wrong place if it had drifted, and the map ended between the two. Now they are let go of
first. What stays is how each robot drove, and the links that are found with all scans known. The same bent maps, before and after:

| Bent by | Over a limit, before | after | Mean error (95 %), before | after | Longest wall drawn twice, before | after |
|---|---|---|---|---|---|---|
| 0.10 m, 12 pairs | 6 | 1 | 0.107 m | 0.078 m | 6.74 m | 2.05 m |
| 0.05 m, 8 pairs | 0 | 1 | 0.084 m | 0.079 m | 0.10 m | 2.05 m |

- The two that are left are no walls drawn twice: one row of cells, 24 m from the start, 0.15 m beside its place, which is just over where the check
  begins to count. The whole map is turned a little against the start.
- Tried on the same maps and not kept: the same reach in every round, ten rounds, and links to four other visits instead of the best one. Each still left walls drawn twice.

**The map turned against the start.** With that, 16 of 18 runs on GitHub passed (`ba95db5`, seeds 1, 2 and 3, six times each, mean 1174 s, no contact). Two failed because
of the map: an error of 0.129 m with 3.65 m of wall drawn twice, and 0.112 m with 2.00 m. Those two and two older failures were joined again here:

- **Measured.** The four joined maps are not torn. Turned as a whole by 0.18 to 0.24 degrees, and moved by up to 0.05 m, their errors are 0.044 to 0.065 m. Robot 1's own map was
  already turned by 0.19 to 0.38 degrees. What the check counted as drawn twice is mostly one wall, 0.16 m beside its place.
- **Measured.** In all ten maps of single robots looked at, the first scan lies on the true hall to 0.02 degrees. The next ones are off by up to 0.2 degrees, and the map stays turned
  from there on, by up to 0.5 degrees. SLAM turns a scan in steps of 0.1 degrees (`fine_search_angle_offset`). That the steps are the reason is **guessed**.

So at the end the joined map is laid on its first scan, as it is: what was seen within 8 m of the start is matched with that scan, and the whole map turned and moved by the difference.
Joined with the order of the robots changed and the start off by some centimetres, as before; over a limit means more than 0.12 m, or 2 m drawn twice:

| Maps | Joins | Over a limit, `main` | `ba95db5` | laid on the first scan | Mean error (95 %) then | Largest | Longest wall drawn twice |
|---|---|---|---|---|---|---|---|
| The four failed ones from GitHub | 16 | 6 | 4 | 0 | 0.060 m | 0.070 m | 0.70 m |
| Bent by 0.10 m | 12 | 6 | 1 | 0 | 0.070 m | 0.107 m | 1.35 m |
| Bent by 0.05 m | 8 | 0 | 1 | 0 | 0.068 m | 0.097 m | 0.11 m |
| As recorded | 12 | 0 | 0 | 0 | 0.055 m | 0.067 m | 0.11 m |

- So the bent maps showed only one part of the fault of the real runs. Letting go of the links alone did not repair those.
- Tried and not kept: trusting SLAM's links between visits 100 or 1,000,000 times less instead of letting go of them (1 of 48 over a limit each), or as much as before (5 of 48),
  all three laid on the first scan. And laying the map back to where it had been on average: 6 of 16 of the real ones over a limit, as that place is turned already.
- All four real maps and the recorded one come from the simulator, where a robot starts exactly where it is told. On a real floor the map is only as true as the robot was put down.

**The test of joining was changed.** It joined the project's map with itself and wanted every place within 0.10 m of where it was. On `ba95db5` it failed in CI, with 0.13 m.
But that map is itself turned by 0.45 degrees, and 95 % of its walls are within 0.236 m of the true ones. Joined now, it is 0.126 m, and the places, up to 0.24 m off before, are at most 0.11 m off.
So the test now compares with the true hall: the joined map may not be worse than the stored one (0.01 m), and no place more than 0.05 m further from where it really is, which
the walls around it tell. Shown to fail on joins that were bent on purpose and not repaired: 0.20 m with two seeds (0.260 and 0.250 m), and 0.10 m with one (area C 0.137 m off, 0.081 m before).
**It is a weak test**: as the stored map is that far off, 0.05 m with one seed and 0.10 m with two others still passed, and by its numbers 0.20 m with a third seed would, too.

**Why two robots pass closely in the open.** 40 passes with people were driven here on the recorded map, and the same again with a wider expensive strip (`KEEP_RIGHT`):

| Strip beside the oncoming robot | Smallest gap | Under 0.4 m | Under 0.7 m | Median | Time | Step |
|---|---|---|---|---|---|---|
| 0.8 m | 0.22 m | 1 of 40 | 9 of 40 | 1.50 m | 1299 s | failed |
| 2.0 m | 0.30 m | 1 of 40 | 2 of 40 | 1.85 m | 1395 s | passed |

- **Measured.** In the seven narrow ones looked at with 0.8 m, robot 1 turned to the left, against the rule. Its goal lies to its left in this step, and the plan went round the strip.
  The planning moments of the recording, planned again: robot 1 to the left in 18 of 46 with 0.8 m, in 6 of 46 with 2.0 m.
- **Not reached:** no pass under 0.40 m. In the one at 0.30 m robot 1 first planned to the left and then to the right, across the way of robot 2. Robot 2, already beside it, then planned
  a way round behind robot 1, turned back and drove next to it. Why the side changed is not known; that a person stood in the way is **guessed**.
- No contact in either. The passes take 7 % longer with the wider strip, in one series each, so how much of that is chance is not known.
- Two earlier starts with the wider strip gave no pass at all: in one, nothing was heard of both robots. In the other, robot 2 never moved, as the spawner could not reach its
  `controller_manager` and its wheel controller was not loaded. Both are faults of the start, as in the table of the repeated runs, and still **open**.

**The final round.** With both repairs, `fleet_explore_check` on GitHub's computers, every run counted. The aims were fixed before: no failure because of the map, no pass in the open
under 0.40 m, a mean time of at most 1344 s, no contact. **18 of 18 passed**, against 3 of 6 on `main` before and 16 of 18 with the first repair alone:

| Seed | Runs passed | Time | Map error (95 %) | Longest wall drawn twice | Smallest gap in the open |
|---|---|---|---|---|---|
| 1 | 6 of 6 | 1125 to 1352 s | 0.055 to 0.074 m | 0.07 to 1.30 m | 0.65 m |
| 2 | 6 of 6 | 1020 to 1430 s | 0.050 to 0.080 m | 0.07 to 0.96 m | 0.72 m |
| 3 | 6 of 6 | 921 to 1254 s | 0.051 to 0.073 m | 0.00 to 1.21 m | 0.63 m |

- The mean time was 1176 s, every place was found, nobody touched anything, and `fleet_check` came up at the first start each time.
- **Still open:** the one pass of 40 at 0.30 m, and the faulty starts, neither of which showed up in these 18 runs.
- Of the 12 checks that are not about exploring together, 10 passed and two failed once, both with a single robot. In `dock` 2 the controller of Nav2 crashed
  (exit code -11). In `scenario` 1 the map went wrong near the end, and a place was 1.8 m off. Repeated five times each, both passed 5 of 5, and 5 of 5 on `main` as well.
  Neither of them runs the code that was changed, so these are taken for rare older faults. That is **guessed**, and why they happen is open.

## Memory over a long run

Measured with the whole demo (simulator, navigation, speech, one console connected), plain world, software rendering,
3.5 CPUs, 32 minutes, of which the robot explored 28 (one run, simulated):

| | After 1 minute | After 31 minutes |
|---|---|---|
| `gz sim` | 604 MB | 600 MB |
| `slam_toolbox` (from minute 4) | 52 MB | 105 MB |
| Whole container | 2.09 GiB | 2.26 GiB |

The simulator does not grow. SLAM does, by about 2 MB a minute while the robot drives, as its pose graph gets longer. The
container is limited to 4.75 GiB. With GPU rendering, Mesa's `d3d12` driver leaks on indirect draws; `compose.gpu.yaml` turns
those off.
