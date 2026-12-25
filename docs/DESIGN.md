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
| Navigation | Nav2: Smac planner, MPPI controller, voxel layer, collision monitor, velocity smoother | What production robots use |
| Charging | `opennav_docking`, the Nav2 docking server | Staging, final approach on the detected sign, retries |
| Exploration | Own C++ frontier explorer | Maps an unknown building without help |
| Place learning | Own C++ node over `apriltag_ros` | Names come from signs the camera sees |
| Arm (optional) | `ros2_control` in Gazebo, MoveIt 2 (OMPL) as planner, own Python node | Planned around table, floor and robot; "stop" does not pass through MoveIt |
| Speech to text | Silero VAD, NVIDIA Parakeet TDT 0.6b through sherpa-onnx | Runs offline on a CPU |
| Text to speech | Piper | Natural voice, offline |
| Operator console | React, TypeScript, Vite over `rosbridge` | Push to talk, live map and camera in a browser |

## Packages

| Path | Language | Responsibility |
|---|---|---|
| `src/rover_interfaces` | IDL | Messages, services, actions |
| `src/rover_description` | xacro | Robot model and sensors |
| `src/rover_gazebo` | SDF, Python | Warehouse world, people, battery and charger, bridge |
| `src/rover_navigation` | YAML, Python | EKF, SLAM, Nav2 and docking configuration |
| `src/rover_explore` | C++ | Frontier exploration action server |
| `src/rover_places` | C++ | Place registry and charging dock pose built from tag sightings |
| `src/rover_voice` | Python | VAD, speech to text, intent parsing, text to speech |
| `src/rover_mission` | Python | Turns commands and a low battery into Nav2, docking, exploration and arm goals |
| `src/rover_arm` | Python | Optional arm: finds a box with the camera, picks it up, puts it down |
| `src/rover_bringup` | Python | Top-level launch files |
| `src/rover_benchmark` | Python | Measures SLAM, navigation and voice |
| `console/` | TypeScript | Operator console |

## Transport

All programs run in one container and talk through shared memory (`docker/fastdds.xml`). An 800x500 image
is 1.2 MB and a depth cloud 0.9 MB, while the socket buffer of a stock Linux host holds 0.2 MB: over UDP most of it was
dropped without any error, and the robot drove blind. Measured in simulation over 40 simulated seconds, messages
per simulated second that reached a reader, camera at 10 Hz:

| | images at the sign detector | depth clouds | lidar | datagrams dropped |
|---|---|---|---|---|
| CycloneDDS over UDP, 0.2 MB buffer | 0 | 3.6 | 10 | 27,635 |
| Fast DDS, shared memory | 10 | 10 | 10 | none, no UDP |

- Messages travel in pieces of 64 kB. With room for a whole image in one message, black images arrived
  and grey ones did not. `test_apriltag_pipeline` fails with that setting.
- Every program takes 8 MB of `/dev/shm`, the whole robot 200 to 270 MB. Docker's default is 64 MB, so
  `compose.yaml` asks for 512; a container started by hand needs `--shm-size 512m`. With too little,
  programs stop at the start with "failed to create participant".
- The benchmarks count what reaches the detector and the depth readers, and fail with "THE ROBOT IS BLIND" below half.

## Frames

`map -> odom` from slam_toolbox, `odom -> base_footprint` from the EKF, everything below from
`robot_state_publisher`. The simulator publishes no TF for the robot.

The racks are identical and 3 m apart, so a scan taken in one aisle also fits the next. Loop closure
therefore searches only 1.25 m around the current estimate, less than half that distance.

## Interfaces

| Name | Type | Producer |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | lidar, 10 Hz |
| `/imu/data` | `sensor_msgs/Imu` | IMU, 100 Hz |
| `/imu/unbiased` | `sensor_msgs/Imu` | `gyro_bias`, input of the EKF; bias learned at standstill |
| `/wheel/odometry` | `nav_msgs/Odometry` | wheel encoders, 30 Hz |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF |
| `/camera/image_raw`, `/camera/camera_info`, `/camera/points` | image, info, cloud | RGB-D camera |
| `/cmd_vel` | `geometry_msgs/Twist` | after smoother and collision monitor |
| `/battery_state` | `sensor_msgs/BatteryState` | simulated battery, 2 Hz and when charging starts or ends |
| `/ground_truth/odom` | `nav_msgs/Odometry` | benchmark only |
| `/voice/audio_in` | `rover_interfaces/AudioChunk` | console or file player, 16 kHz mono int16 |
| `/voice/transcript` | `std_msgs/String` | speech to text; also accepts typed text on `/voice/text_in` |
| `/voice/command` | `rover_interfaces/VoiceCommand` | intent parser |
| `/voice/say` | `std_msgs/String` | anything that wants the robot to speak |
| `/voice/audio_out` | `rover_interfaces/AudioChunk` | Piper |
| `/places` | `rover_interfaces/PlaceArray`, latched | place registry |
| `/places/save` | `rover_interfaces/srv/SavePlace` | place registry |
| `/charging_dock` | `geometry_msgs/PoseStamped`, latched | place registry; where to stand to charge, in `map` |
| `/detected_dock_pose` | `geometry_msgs/PoseStamped` | place registry; the same from the current view of the sign |
| `/dock_robot`, `/undock_robot` | `nav2_msgs/action/DockRobot`, `UndockRobot` | docking server |
| `/explore` | `rover_interfaces/action/Explore` | explorer |
| `/arm/handle` | `rover_interfaces/action/HandleBox` | arm node: pick, place, stow |
| `/arm/state` | `rover_interfaces/ArmState`, latched | arm node: folded or not, which box is held |
| `/mission/status` | `rover_interfaces/MissionStatus`, latched | mission node |

### Definitions

- `AudioChunk`: `std_msgs/Header header`, `uint32 sample_rate`, `bool last`, `int16[] samples`
- `VoiceCommand`: `std_msgs/Header header`, `string transcript`, `uint8 action`, `string place`,
  `float32 confidence`, `string[] stops` (every place in order when there are several; on
  `UNKNOWN` with "charge" among them, an order that mixes charging with others), `string item`
  (for `DELIVER`, which box); actions
  `UNKNOWN=0 GO_TO=1 EXPLORE=2 STOP=3 PAUSE=4 RESUME=5 REMEMBER=6 STATUS=7 LIST_PLACES=8
  RETURN_HOME=9 PATROL=10 CHARGE=11 DELIVER=20`
- `Place`: `string name`, `geometry_msgs/Pose pose` (where the robot should stand, in `map`),
  `uint8 source` (`TAG=0 VOICE=1 START=2`), `uint32 observations`,
  `float32 sign_distance` (from there to the sign, 0 without one)
- `PlaceArray`: header, `Place[] places`
- `MissionStatus`: header, `uint8 state` (`IDLE=0 NAVIGATING=1 EXPLORING=2 PAUSED=3 SUCCEEDED=4
  FAILED=5 DOCKING=6 CHARGING=7 UNDOCKING=8 HANDLING=20`), `string place`,
  `float32 distance_remaining`, `string detail`, `string[] remaining` (the stops after `place`)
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

## Arm

`arm:=true` (`make demo ARM=1`) adds a six-joint arm with a parallel gripper, a table with a sign ("pick-up table")
and three boxes with small tags. "Bring the red box to area B" drives to the table, or explores until it is
found, picks the box and puts it on the floor in front of the sign of area B. "Put it down" and "pick up the blue
box" work too.

![The arm picks the red box from the table and puts it on the floor, simulated, twice the simulated speed](images/robot-arm/pick-and-place.webp)

- **Same robot, not a taller one.** The deck is 0.19 m high and the lidar looks over it at 0.26 m, so the shoulder sits
  on a column at 0.42 m, behind the lidar. The lidar does without the 40 degrees that the column covers. With 0.74 m of
  reach the arm gets to a 0.43 m table and to the floor, not to the upper levels of the racks.
- **Seeing.** The robot's one camera reads the tags. Tag corners become poses with OpenCV's IPPE solver; of the two poses
  that fit a small tag, the one that stands upright is taken. Positions are the median of at least four looks and are
  kept in `odom`, because the boxes leave the picture during the last half metre.
- **Driving up.** Turn, straight ahead, turn, by odometry, sent through the velocity smoother and the collision monitor
  like every other motion. The robot stops 0.49 m from the table, just outside the zone in which the monitor stops it.
- **Putting down.** 0.22 m in front of the sign, wherever the robot stands: `Place` carries the distance to it. The depth
  camera checks that the spot is free; if not, the box goes beside it, up to 0.36 m away.
- **Moving.** Poses with the gripper pointing down have a closed-form solution, so every grasp uses the same posture.
  MoveIt plans the way between them around table, floor, neighbouring boxes and the robot itself, and the straight
  lines down and up.
- **Gripping is friction.** Nothing is attached in the simulator: the pads press with at most 25 N per finger. The node feels
  from the finger positions whether the box is there, and the mission says so when it is lost.
- **Stop** cancels the arm's trajectory directly at the controller and stops the base; the fingers keep holding. Before the
  next journey the arm folds up and the robot backs away.
- **With charging.** "Stop" forgets the delivery, "pause" keeps it. A battery that runs low while a box is held waits
  until the box is put down. Before the pick, charging comes first, and the robot asks to be told to carry on with the box
  afterwards. On the charger, it undocks before it sets off.
- **Measured** (simulated, `ros2 run rover_benchmark arm_check --seed 1`, 2 and 3: no map at the start, two people walking,
  typed commands, two boxes to area B and a stop while the arm reaches): 6 of 6 boxes delivered standing upright, 4 to 13 cm
  from the target point, nothing touched; the arm stood still at most 0.08 s of simulated time after "stop".
  After patrols and charging were merged, seed 1 again: 12 and 8 cm.
- **Limits.** The arm watches for nobody while it moves: only a spoken stop interrupts it. Boxes are fetched from the
  table only, not from where they were put down.

## Charging

The charging plates lie at a fixed place relative to the station's sign, one for either face: 0.9 m in
front of it and 0.35 m towards the side that is open. That offset is configuration of `rover_places`,
as somebody who installs a charger would know it; where the sign is, the robot finds out by itself.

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

## World

A warehouse of about 24 x 16 m: racking aisles, a packing area, a loading bay, a charging corner and an
office. Areas A, B, C and D and the charging station each have a printed sign with an AprilTag
(family 36h11). Two people walk fixed routes, and loose pallets and boxes sit low enough to be missed
by the lidar, so the depth camera matters.
