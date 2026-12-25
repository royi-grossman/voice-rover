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
| `/mission/status` | `rover_interfaces/MissionStatus`, latched | mission node |

### Definitions

- `AudioChunk`: `std_msgs/Header header`, `uint32 sample_rate`, `bool last`, `int16[] samples`
- `VoiceCommand`: `std_msgs/Header header`, `string transcript`, `uint8 action`, `string place`,
  `float32 confidence`; actions `UNKNOWN=0 GO_TO=1 EXPLORE=2 STOP=3 PAUSE=4 RESUME=5 REMEMBER=6
  STATUS=7 LIST_PLACES=8 RETURN_HOME=9`
- `Place`: `string name`, `geometry_msgs/Pose pose` (where the robot should stand, in `map`),
  `uint8 source` (`TAG=0 VOICE=1 START=2`), `uint32 observations`
- `PlaceArray`: header, `Place[] places`
- `MissionStatus`: header, `uint8 state` (`IDLE=0 NAVIGATING=1 EXPLORING=2 PAUSED=3 SUCCEEDED=4
  FAILED=5`), `string place`, `float32 distance_remaining`, `string detail`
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
