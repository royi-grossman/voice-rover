# Voice Rover

**A simulated warehouse robot that starts without a map, finds its way with its own sensors, and does what you tell it.**

[![CI](https://github.com/royi-grossman/voice-rover/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/royi-grossman/voice-rover/actions/workflows/ci.yml)

![Left: the robot drives through a warehouse until it stands at the sign of area C. Right: the map it draws at the same time](docs/images/project-page/go-to-area-c.webp)

*"Go to area C." One real run in the simulator at 6 times its speed. The film on the left was rendered afterwards
from the recorded positions. On the right is what the robot itself published at each moment.*

With two lidars, a depth camera, an IMU and wheel encoders, the robot

- **maps** a building it has never seen, and knows where it is on that map
- **explores** until its camera has read the sign it is looking for
- **drives** around racks, people, and pallets too low for the lidar
- **picks up** a box with its optional arm and brings it to a named place
- **charges** itself when the battery is low

It never gets the true position from the simulator. A test fails if any part of the robot's software asks for it.

Built with **ROS 2 Jazzy, Nav2, slam_toolbox, robot_localization, MoveIt 2, ros2_control and Gazebo Harmonic**, in C++ and
Python. Everything here is simulated. Nothing has run on a real robot.

## Architecture

![From the sensors through perception, localisation, mission, planner and controller to the wheels; lidar and depth camera also reach the collision monitor directly](site/media/architecture.svg)

| Layer | What happens there | Built on |
|---|---|---|
| **Sense** | Lidar, depth and colour camera at 10 Hz, IMU at 100 Hz, wheel encoders at 30 Hz. The simulator's ideal values are given noise, bias and wrong wheel sizes first | `sensor_msgs`, `ros_gz_bridge` |
| **Perceive** | Reads signs and labels, finds people and tracks how they move | AprilTag, YOLOX nano on ONNX Runtime, Kalman filter |
| **Localise and map** | Wheels and gyroscope give a smooth position, matching lidar scans corrects its drift. Signs become named places that move along when the map is corrected | `robot_localization`, `slam_toolbox`, own C++ node |
| **Decide** | One state machine owns every goal. The explorer weighs the edge of the map against walls the camera has not yet read | own state machine, own C++ frontier explorer, BehaviorTree.CPP in Nav2 |
| **Plan** | A path for the base, a trajectory for the arm around table, boxes and the robot itself | Theta* planner (any-angle), MoveIt 2 with OMPL |
| **Control** | Follows the path, docks at the charger, moves the joints | MPPI, `opennav_docking`, `ros2_control` |
| **Act** | Two wheels, six joints and four suction cups that let go of what is too heavy or pulled too hard | Gazebo physics, own suction plugin (C++) |
| **Safety** | The collision monitor takes lidar and depth camera directly and is the last to change a speed before the wheels. "Stop" has its own listener that does not wait for speech recognition | Nav2 collision monitor, sherpa-onnx |

Nodes, topics, rates, frames and the border between robot and simulator: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
Why it was built this way: [docs/DESIGN.md](docs/DESIGN.md).

![RViz, two views. Left: the robot between racks with its costmaps, the plan in blue, the paths it considers in green, a tracked person and the tag of area A. Right: the hand on its planned way, in pink, putting a box down](docs/images/rviz/rviz.jpg)

*What the robot knows, in RViz (`make rviz`): map and costmaps, lidar in red, plan in blue, the paths the controller
considers in green, people, tags, goods, and the arm's planned path in pink.*

## What it can do

All of it simulated. "First version" means that it works in its simplest form.

| | | Limits |
|---|---|---|
| **Find a place** | "Go to area C" before it has seen area C: it explores until it has read the sign, then goes there | Only for names its signs can carry |
| **Tours and patrols** | "Go to area A, then area C", "patrol" | |
| **Follow a person** | Follows the nearest person, waits at a distance, searches when it loses them | Stays 1.6 to 1.8 m behind somebody who walks, more than planned |
| **Pick and deliver** | "Bring the red box to area B": finds the box with the camera, plans, grips, puts it down. Notices when the box was moved or pulled away, and tries again | Only from its table. The arm does not watch for people, and a fallen box stays where it is |
| **Charge** | Docks when the battery is low, then offers to carry on; a patrol goes on by itself | |
| **Keep-out and slow zones** | Drawn on the map, kept by the planner (first version) | Rectangles only, not saved |
| **Fallen things** | Reports something new on floor that was empty before (first version) | Nothing lower than 6 cm, so no spills, and nothing higher than 0.8 m |
| **Inventory** | Lists which labelled goods stand where, and answers "where are the gloves?" (first version) | Eight known labels |
| **Saved maps** | Finds itself on an earlier map from one lidar scan (first version) | Asks for a hint when two aisles look the same |
| **Glass** | Feels that it is pushing against something its sensors cannot see, stops, backs off and keeps the spot out (first version) | Forwards only; it learns half a metre per bump |
| **Two robots** | On one map; an order goes to the nearest free one, and they take turns in narrow aisles (first version) | Plain large hall only, about half of real time on 4 cores. They know of each other by reporting positions |
| **Knows how sure it is** | Warns and slows down when the lidar no longer fits the map (first version) | A warning only; errors under 20 cm mostly go unseen |
| **Odometry calibration** | Drives two squares and measures from the lidar how wrong the wheel odometry is (first version) | Proposes wheel sizes, changes nothing |
| **Shortest round** | "Visit A, B and C in the best order": sorts the stops by the planner's path lengths (first version) | Up to seven stops, English only |
| **3D map** | OctoMap from the depth camera (first version) | Not used for driving |
| **Engineering view** | Live: lidar, costs, path, the motions the controller weighs up, people and signs in the camera picture (first version) | |
| **Record and replay** | A run as a rosbag2 recording with a timeline (first version) | |
| **Black box** | The last minute, saved when the robot knocks or pushes into something, a mission fails or somebody says stop; replayed in RViz (first version) | |

How to try each of them, and more: [docs/FEATURES.md](docs/FEATURES.md).

![The arm picks the red box from the table and puts it on the floor](docs/images/robot-arm/pick-and-place.webp)

*The arm at twice the simulated speed.*

## Results

**The robot was rebuilt after these runs**: arm at the front, a camera that tilts on a mast, a lidar at each of two corners.
The pictures on this page and the table below show the robot before. In its last round of tests the new one met its target
in 17 of 18 runs, without contact. In the other one a box fell over while the arm put it down. It also takes things for people more often
than the robot before. All runs are listed in [docs/DESIGN.md](docs/DESIGN.md).

Measured in the simulator by programs in this repository that know the true positions. The robot does not.

| What | Runs | Result |
|---|---|---|
| **Whole scenario, spoken**: find an area it has not seen, stop, another area with a pause, save a place, go home, go to the saved place | 5 | Twice 6 of 6 and three times 5 of 6 steps, no contact. Every failed step was a misheard order: twice the robot asked three times and did not move, once it understood "pause" only the second time. In the fifth run it also asked "Did you mean ...?" about a garbled order, and drove after the "yes". Finding an area took up to 9 minutes |
| **Exploring** a hall to the end | 2 default hall, 1 large | All places found, no contact. 15 minutes for 384 m², 41 minutes for 896 m²; there a person came within 4 cm |
| **Distance to people** who step in the way and stop | 3 of `lane_check`, 3 of `roam_check` | No contact. 9 of 63 passes closer than 0.3 m, the closest 0.21 m while moving |
| **Following a person**: past somebody who crosses, out of sight, turning back | 10 | No contact. In the 3 runs with somebody crossing it stayed with the right person throughout. An earlier version failed one run |
| **Finding people** with the camera, detailed world | 1, 120 s | All of 1021 views at 2 to 5 m, 99 % at 5 to 8 m, 55 % at 8 to 10 m. Median position error 8 cm |
| **Picking and delivering** a box, detailed world | 10 and 9 | Usual spot, before the last change: 10 of 10 upright, 6 to 13 cm off target. Three harder spots, with a second look before the grip: 9 of 9 gripped, 3 of these taken all the way and upright. In a later run with two boxes one stood 26 cm off |
| **Boxes without codes**, whole deliveries from both ends of the table, detailed world | 15 | 12 delivered upright. One box turned in the grip and fell. Twice the arm did not get ready at the start, so nothing was tried |
| **Boxes moved or pulled away** while the arm works | 2, 4 surprises each | 7 of 8 passed. In the other the box turned over in the grip and fell; the robot noticed and gave up. The way it grips has been improved since |
| **Docking** at the charger | 2, 3 times each | 6 of 6, 2.6 to 3.5 cm off |
| **Two robots**: nearest one goes, turns in a narrow aisle, passing in the open, "stop" | 9, one of them spoken | 40 of 42 steps, no contact. A spoken order was misheard three times and nobody set off; once the robots did not meet at the aisle in time, so its rule was not tested. Closest pass 0.40 m |
| **Finding itself on a saved map** | 7 places | 6 found within 1.6 cm. The seventh could have been two aisles, so it did not guess |
| **"Go to area A / B / C / D"** | 192 recordings, half in noise | 176 understood, 3 taken for a wrong area |
| **Orders in many wordings** | 160 recordings, clean to very noisy | 98 understood, 2 wrong drives |
| **"Stop"** | 44 recordings, clean to very noisy | 37 recognised |

The scenario of the film was recorded before the robot learned to keep more distance from people. All voices are
synthetic, so the last three rows do not say how well it understands a real person. The recordings of the last two
rows had been used once before, to compare recognisers.

The numbers come from `scenario`, `lane_check`, `roam_check`, `follow_check`, `people_check`, `explore_check`, `arm_check` and `dock_check` in
`rover_benchmark`. Details are in [DESIGN.md](docs/DESIGN.md), [FEATURES.md](docs/FEATURES.md) and the
[voice package](src/rover_voice/README.md).

### Limits

- This is not a safety system. A robot among people needs an emergency stop and a safety lidar in hardware.
- Voice is not an emergency stop either: 7 of 44 spoken "stop" were missed, most of them in noise.
- "Area D" is sometimes heard as "area B" in noise, and then the robot does not ask.
- Somebody who stands in the way is passed at 0.2 to 0.3 m, slowly. That is still close.

## Run it

You need Docker with 5 processor cores and 5 GB of memory. A graphics card is not needed.

```bash
git clone https://github.com/royi-grossman/voice-rover.git
cd voice-rover
make demo            # with the arm: make demo ARM=1
```

The first start builds the image and takes a while. Then open <http://localhost:8080>, hold the space bar and say "go to
area C", or type it. Escape stops the robot.

![The operator console: map with the planned path, camera and conversation](docs/images/quick-history/console.jpg)

| Command | |
|---|---|
| `make fleet` | Two robots in the large hall. Needs 6 GB of memory |
| `make demo GPU=1` | Renders on an NVIDIA card (Docker Desktop for Windows) |
| `make check` | Drives to three goals in an unknown building and judges the result |
| `GPU=1 make detailed` | Boxes, following and people in the detailed warehouse, one check after the other, with a table at the end |
| `make test` | Builds, then runs the tests of all ROS packages |
| `make rviz` | RViz beside a running demo. Needs an X server, see the [Makefile](Makefile) |
| `make shell` | A shell in the development container, for `ros2 run rover_benchmark ...` |
| `make down` | Stops everything |

## Licence

[MIT](LICENSE). The image also contains software and models by others, under their own terms:

- **Speech recognition:** "Parakeet TDT 0.6B V2" © NVIDIA Corporation, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), used in
  the int8 ONNX form published by [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx), not otherwise changed. The other speech models are listed in
  the [voice package](src/rover_voice/README.md#models-and-licences).
- **piper-tts** is GPL-3.0. It is installed into the image and is not part of this repository. Whoever passes the image on has
  to follow the GPL.
- **People detector:** YOLOX, Apache-2.0.
- **Textures and people** in the simulator are CC0, see [assets/LICENSES.md](assets/LICENSES.md).
