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
| Simulator | Gazebo Harmonic, Ogre 2 with PBR materials | The officially paired simulator; realistic light and sensors |
| State estimation | `robot_localization` EKF, wheel odometry + IMU | Smooth `odom` frame that survives wheel slip |
| SLAM | `slam_toolbox`, online async | Pose graph with loop closure |
| Navigation | Nav2: Smac planner, MPPI controller, voxel layer, collision monitor, velocity smoother | What production robots use |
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
| `src/rover_gazebo` | SDF, Python | Warehouse world, people, bridge |
| `src/rover_navigation` | YAML, Python | EKF, SLAM and Nav2 configuration |
| `src/rover_explore` | C++ | Frontier exploration action server |
| `src/rover_places` | C++ | Place registry built from tag sightings |
| `src/rover_voice` | Python | VAD, speech to text, intent parsing, text to speech |
| `src/rover_mission` | Python | Turns commands into Nav2 and exploration goals |
| `src/rover_arm` | Python | Optional arm: finds a box with the camera, picks it up, puts it down |
| `src/rover_bringup` | Python | Top-level launch files |
| `src/rover_benchmark` | Python | Measures SLAM, navigation and voice |
| `console/` | TypeScript | Operator console |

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
| `/ground_truth/odom` | `nav_msgs/Odometry` | benchmark only |
| `/voice/audio_in` | `rover_interfaces/AudioChunk` | console or file player, 16 kHz mono int16 |
| `/voice/transcript` | `std_msgs/String` | speech to text; also accepts typed text on `/voice/text_in` |
| `/voice/command` | `rover_interfaces/VoiceCommand` | intent parser |
| `/voice/say` | `std_msgs/String` | anything that wants the robot to speak |
| `/voice/audio_out` | `rover_interfaces/AudioChunk` | Piper |
| `/places` | `rover_interfaces/PlaceArray`, latched | place registry |
| `/places/save` | `rover_interfaces/srv/SavePlace` | place registry |
| `/explore` | `rover_interfaces/action/Explore` | explorer |
| `/arm/handle` | `rover_interfaces/action/HandleBox` | arm node: pick, place, stow |
| `/arm/state` | `rover_interfaces/ArmState`, latched | arm node: folded or not, which box is held |
| `/mission/status` | `rover_interfaces/MissionStatus`, latched | mission node |

### Definitions

- `AudioChunk`: `std_msgs/Header header`, `uint32 sample_rate`, `bool last`, `int16[] samples`
- `VoiceCommand`: `std_msgs/Header header`, `string transcript`, `uint8 action`, `string place`,
  `float32 confidence`; actions `UNKNOWN=0 GO_TO=1 EXPLORE=2 STOP=3 PAUSE=4 RESUME=5 REMEMBER=6
  STATUS=7 LIST_PLACES=8 RETURN_HOME=9 DELIVER=20`; for DELIVER also `string item`
- `Place`: `string name`, `geometry_msgs/Pose pose` (where the robot should stand, in `map`),
  `uint8 source` (`TAG=0 VOICE=1 START=2`), `uint32 observations`
- `PlaceArray`: header, `Place[] places`
- `MissionStatus`: header, `uint8 state` (`IDLE=0 NAVIGATING=1 EXPLORING=2 PAUSED=3 SUCCEEDED=4
  FAILED=5 HANDLING=20`), `string place`, `float32 distance_remaining`, `string detail`
- `SavePlace.srv`: `string name`, optional pose (`bool use_current_pose`) -> `bool success`, `string message`
- `Explore.action`: goal `string until_place` (empty means the whole building) -> result
  `bool complete`, `float32 explored_area`; feedback `float32 explored_area`, `uint32 frontiers`

## Behaviour

- **Go to a known place:** navigate, announce arrival.
- **Go to a place not seen yet:** say so, explore until its sign is seen, then go there.
- **Stop:** cancels everything at once. It is recognised before any other intent.
- **Remember this as X:** stores the current pose under a spoken name.
- **Return home:** goes to where the robot was switched on.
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
- **Moving.** Poses with the gripper pointing down have a closed-form solution, so every grasp uses the same posture.
  MoveIt plans the way between them around table, floor, neighbouring boxes and the robot itself, and the straight
  lines down and up.
- **Gripping is friction.** Nothing is attached in the simulator: the pads press with at most 25 N per finger. The node feels
  from the finger positions whether the box is there, and the mission says so when it is lost.
- **Stop** cancels the arm's trajectory directly at the controller and stops the base; the fingers keep holding. Before the
  next journey the arm folds up and the robot backs away.
- **Measured** (simulated, `ros2 run rover_benchmark arm_check --seed 1`, 2 and 3: no map at the start, two people walking,
  typed commands, two boxes to area B and a stop while the arm reaches): 6 of 6 boxes delivered standing upright, 4 to 13 cm
  from the target point, nothing touched; the arm stood still at most 0.08 s of simulated time after "stop".
- **Limits.** The arm watches for nobody while it moves: only a spoken stop interrupts it. Boxes are fetched from the
  table only, not from where they were put down.

## World

A warehouse of about 24 x 16 m: racking aisles, a packing area, a loading bay, a charging corner and an
office. Areas A, B, C and D and the charging station each have a printed sign with an AprilTag
(family 36h11). Two people walk fixed routes, and loose pallets and boxes sit low enough to be missed
by the lidar, so the depth camera matters.
