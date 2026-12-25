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
- **In both halls.** The table and its boxes stand in the large hall too, behind the shelf for small parts:
  `make demo ARM=1 LAYOUT=warehouse_large`, `arm_check --layout warehouse_large`. One tag means one thing everywhere:
  0 the charging station, 1 to 4 areas A to D, 5 the table, 6 to 9 areas E to H, 20 to 22 the boxes. A test checks it.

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
`--layout warehouse_large` does the same in the large hall.

## Exploration

The explorer drives to the edges of the known floor (frontiers) and to places from which the camera
can read walls it has not read yet, until neither is left. It scores a goal by the metres it shows
against the way and the turn it takes. Four rules keep that from wasting time:

- **It looks round first.** If there are unread walls close by, or the map does not say yet, it turns
  on the spot before it drives off. A sign behind the starting point would otherwise wait until the
  end.
- **A goal counts for 2 m at most** (`max_value`). Otherwise a long wall far away beats the last bit
  close by, and the robot ends with a second lap of the hall for such leftovers.
- **Unread gaps narrower than 0.3 m do not count** (`min_unread_width`). No sign fits into them.
- **No goal is given up while the pose is out of date.** With a long history slam_toolbox needs
  seconds to correct its map, and Nav2 refuses every goal meanwhile. The explorer waits instead of
  taking those places for unreachable.

## World

A warehouse of about 24 x 16 m: racking aisles, a packing area, a loading bay, a charging corner and an
office. Areas A, B, C and D and the charging station each have a printed sign with an AprilTag
(family 36h11). Two people walk fixed routes, and loose pallets and boxes sit low enough to be missed
by the lidar, so the depth camera matters.

### The large warehouse

`layout:=warehouse_large` (or `LAYOUT=warehouse_large` for the `demo` service) swaps in a hall of
32 x 28 m, 2.3 times the floor. The default stays the hall above, and a test
compares its generated world with a stored checksum, so work on the large hall can not change it.

![The large warehouse from above, roof and south wall cut away](images/large-warehouse/overview.jpg)

More pictures are in [`images/large-warehouse`](images/large-warehouse).

| Place | Sign | What is there |
|---|---|---|
| Charging area | charging station | Three chargers behind barriers, drums, a pallet jack |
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
