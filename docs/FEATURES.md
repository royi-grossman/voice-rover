# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080. "Layer" is where the feature belongs in the robot, see
[ARCHITECTURE.md](ARCHITECTURE.md#layers).

| Feature | Layer | What it does | How to try it | Technology |
|---|---|---|---|---|
| Heat map (first version) | Perceive, map | Shows on the map where the robot has been and where the lidar saw something move, which in this warehouse is mostly people | Press **Heat** above the map, then say "explore" or "patrol" | ROS 2 node `rover_heatmap` (NumPy ray casting), `nav_msgs/OccupancyGrid` |
| Keep-out and slow zones (first version) | Map | Rectangles drawn on the map that the robot plans around, or in which it drives at 40 % of its top speed | Press **Keep out** or **Slow**, then drag on the map | ROS 2 node `rover_zones`, Nav2 costmap filters |
| Mission history (first version) | Monitor | Keeps every command and every mission with its route, duration and distance, and shows them on a page of the console | Give a few commands, then press **History** | ROS 2 node `rover_history`, SQLite |
| Inventory scan (first version) | Perceive, map | Reads the labels on pallets and rack ends with the robot's camera while it drives, lists what stands where and exports CSV | Say "explore" or "patrol", then press **Stock** | ROS 2 node `rover_inventory`, tags from `apriltag_ros` |
| "Where is the ...?" (first version) | Operator | Answers from the inventory, aloud and by circling the item on the map | Say "where are the gloves" after the robot has driven around | A voice command answered by `rover_inventory` |
| Diagnostics panel (first version) | Monitor | Shows by part of the robot what works: sensor rates, missing nodes, whether every server of Nav2 is active, the arm's controllers, and the computer's load. If navigation fails, the robot says so | Press **Health**; its dot shows the worst state | ROS 2 node `rover_diagnostics`, `diagnostic_updater`, `diagnostic_aggregator` |
| Scheduled orders (first version) | Decide | Carries out a spoken order at a set time, once or every day | Say "go to area A in two minutes" or "patrol every evening at eight" | ROS 2 node `rover_schedule`; the order is replayed as a command |
| Patrol photos (first version) | Perceive | Photographs every place the robot arrives at and boxes what has appeared or gone since its last visit there | Patrol two places, change something in front of one, then press **Photos** | ROS 2 node `rover_nightwatch`, depth camera, NumPy, OpenCV |
| Status lights (first version) | Operator | Shows people nearby what the robot is doing and about to do: strips on the sides and back change colour with its state, headlamps are on while it drives | Give any order and watch the robot | ROS 2 node `rover_lights`; in the simulator `rover_gazebo` colours the model |
| Fallen things (first version) | Perceive | Reports something that now stands on floor the robot has seen empty before, with a photo and its position | Let the robot patrol a way, put a carton on it, then press **Found** | ROS 2 node `rover_lookout`, depth camera, NumPy, OpenCV |
| Engineering view | Monitor | Shows live what the robot perceives and considers: lidar, costs, path and the motions the controller weighs up around the robot, signs and people in the camera picture, states and speeds over time, rate and age of every input | Press **Engineering** above the map, or open the console with `?engineering=1`, then send the robot somewhere | ROS 2 node `rover_engineering`, Nav2's MPPI trajectory visualiser, canvas |
| Replay (first version) | Monitor | Records a run of the robot and plays it back in the console with a timeline: map, lidar, path, camera and conversation | Press **Replay**, then **Record**; later **Open recording** and pick the `.mcap` file from `out/bags` | `rosbag2` with MCAP storage, ROS 2 node `rover_replay`; the console reads the file with `@mcap/core` |
| Shortest round (first version) | Task planning | Visits several places in the shortest order, says which and how much it saves | Say "visit area B, area A and area C in the best order" | Nav2 `ComputePathToPose`, every order tried, ROS 2 node `rover_order` |
| Bumped into something unseen (first version) | Safety | When the robot pushes against something its sensors look through, such as glass, it stops, backs off a metre and keeps that spot out of later routes | Runs in the demo; `ros2 run rover_benchmark bumper_check` shows it against an invisible wall | Lidar standstill while told to drive, Nav2 keep-out filter, ROS 2 node `rover_bumper` |
| Black box (first version) | Monitor | Keeps the last 60 s of sensors, transforms, plan, commands, people, state and diagnostics in memory, and saves them when the robot knocks or pushes into something, a mission fails or somebody says stop | Say "stop", then `ros2 run rover_blackbox replay out/blackbox/<file>.mcap` | `rosbag2` snapshot mode, MCAP, RViz, ROS 2 node `rover_blackbox` |
| Knows how sure it is (first version) | Localisation monitor | Lays each lidar scan on the map from where the robot believes it is; when too little of it fits, says it is not sure and drives at 40 % | Runs in the demo; see it under **Health**, or `ros2 topic echo /localization/confidence` | Own scan fit with NumPy and OpenCV, Nav2 `speed_limit`, `/diagnostics`, ROS 2 node `rover_confidence` |
| Kidnapped robot (first version) | Localise and map | Notices that somebody has carried the robot elsewhere, stops, finds itself on its own map and says where; asks to be shown when it cannot tell | `make demo KIDNAP=1`, explore, then move the robot: `docker compose exec demo entrypoint.sh ros2 run rover_gazebo kidnap X Y YAW` | ROS 2 node `rover_relocalise`, lidar against map, the scan search of `rover_maps`, `slam_toolbox` pose graph |
| Sensor failure (first version) | Safety, monitor | When the lidar or depth camera falls silent the robot stands, when the camera or IMU does it goes on slowly; it says which, and carries on when the sensor is back | `make demo SENSOR_WATCH=1`, send the robot somewhere, then `docker compose exec demo entrypoint.sh ros2 run rover_gazebo sensor_fail lidar` (and `--back`) | ROS 2 node `rover_sensorwatch`, Nav2 collision monitor and speed limit |
| Odometry calibration (first version) | Calibration | Drives a 1 m square both ways, measures every leg and turn with the lidar, says how wrong the wheel odometry is and proposes wheel radius and track width | `ros2 run rover_calibration calibrate` while the demo runs, with 1 m of free floor ahead and beside | UMBmark drive, point-to-line ICP with NumPy, ROS 2 package `rover_calibration` |
| 3D map (first version) | Map | Builds a 3D map from the depth camera while the robot drives; the console shows it, coloured by height | `MAP3D=true make demo`, let it explore, press **3D map** | OctoMap (`octomap_server`), canvas view |
| Saved maps (first version) | Localise and map | Saves the map with its places; a later run finds itself on it from one lidar scan and carries on. Compares two saved maps | `make save-map NAME=hall` while the demo runs, later `make demo MAP=hall` | slam_toolbox serialize and deserialize, scan matching with NumPy and OpenCV in `rover_maps` |
| Moving the boxes (first version) | Outside the robot | You put a box somewhere else on the pick-up table, turned as you like. The robot is not told and has to find it with its camera | `make demo ARM=1`, press **Move the boxes**, drag one, then say "bring the red box to area B" | `rover_gazebo` moves the box in Gazebo; a test keeps its topics away from the robot |
| What the arm is thinking (first version) | Plan, control | Draws recognised signs and boxes, the planned path of the hand and its target into the live camera picture, with the arm from the side and the vacuum in its suction cups | `make demo ARM=1`, press **What the arm is thinking** | `/arm/view` from `rover_arm`, only while somebody looks |
| Boxes without codes (first version) | Perceive | Recognises the boxes on the table and on the floor by their shape and the colour of their tape, no tags; notices when one lies on its side | `make demo ARM=1`, "bring the red box to area B"; measure it with `ros2 run rover_benchmark box_check` | Own cuboid fit in `rover_arm` with OpenCV and NumPy, corrected by the depth camera |
| Straight piles (first version) | Perceive, plan | Puts box after box into a straight pile in the square before a sign, the first one in its middle, each next one in line with those that stand there. A pile that is already there is recognised by looking | `make demo ARM=1`, "bring the red box to area B", then the blue one; a whole pile with `ros2 run rover_benchmark pile_check` | Own planner `rover_stacking` without ROS, camera and depth camera in `rover_arm` |
| Many piles (first version) | Plan, decide | Builds pile after pile in one grid, one size for each, and begins the next one by itself. Goes on after a restart, by looking. "Put all the boxes in area B" goes on until the table stays empty | `make demo ARM=1`, "put all the boxes in area B"; with boxes standing there `ros2 run rover_benchmark yard_check --standing 100` | Own planner and recognition in `rover_stacking` without ROS, `rover_arm`, `rover_mission` |
| Boxes that move (first version) | Perceive, decide | Notices that a box was not where it saw it, or was pulled off its suction cups, says so, looks again and tries at most three times | `make demo ARM=1`, order a box and move it while the robot drives up | Vacuum and camera in `rover_arm`, retries in `rover_mission` |
| German (first version) | Operator | Takes spoken or typed commands in German and answers aloud in German. Off by default | `make demo GERMAN=1`, hold the talk button and say "Fahr zu Bereich A" | Parakeet TDT 0.6b v3 (CC BY 4.0) and the Piper voice thorsten (CC0); a small translation layer around the English parser |
| RViz for developers | Operator | One prepared view of what the robot knows: map, both costmaps, lidar, plan, the paths the controller considers, people, places with their tags, goods, and the arm's plan | `make rviz` beside a running demo, or `ros2 launch rover_bringup rover.launch.py rviz:=true` | `rviz2`, ROS 2 node `rover_rviz` for the markers |
| Inspection round (first version) | Decide | Drives to every known area in turn and home again, tries each drive twice and skips what it cannot reach. The mission is a behaviour tree | After exploring: `ros2 topic pub --once /round/request std_msgs/msg/Bool "{data: true}"` | BehaviorTree.CPP 4, Nav2 action, ROS 2 node `rover_round`; Groot2 port 1667 |
| Large warehouse | Simulated world | A second hall of 32 x 28 m, 2.3 times the floor: loading docks with a truck, aisles of three widths, a packing line, a cold room, an office with glass, a slow tugger and four people. Explored to the end without contact in the three runs with the present code (2174 to 2241 s of the 2688 s allowed, map error 0.08 to 0.11 m, a person came within 0.06 m). Of the seven runs before them five passed and two ran out of time | `LAYOUT=warehouse_large make demo`, then say "explore" | World made from one YAML file by `rover_gazebo`; exploration by `rover_explore`; measured in [DESIGN.md](DESIGN.md#exploration) |
| Sweep an area (first version) | Decide | Covers the free floor in front of a place in lanes, back and forth like a cleaning robot, and says how much of it it covered | After exploring, say or type "sweep area B" | ROS 2 node `rover_sweep`: lanes from the map, Nav2 `NavigateToPose` to each lane and `FollowPath` along it |
| Two robots (first version) | Decide | Two robots in the large hall on one map. An order goes to the robot named or to the nearest free one, only one at a time enters a narrow aisle, and "stop" stops both | `make fleet`, then "robot two, go to area B" or "send a robot to area C" | ROS 2 namespaces, `rover_fleet`, Nav2 costmap filters; measured in [DESIGN.md](DESIGN.md#several-robots) |
| Exploring together (first version) | Decide | Two robots explore a hall nobody knows, share it out between them and go on with one map and one list of places. In the large hall they took 57 % of the time of one robot (mean of five runs with the present code, 1037 to 1275 s), with every place found, a map error of 0.05 to 0.08 m and no contact | `ros2 launch rover_fleet fleet.launch.py map:=none`, then "explore the building" | `rover_explore`, `rover_fleet_map`, slam_toolbox; [DESIGN.md](DESIGN.md#exploring-together) |
| Take me to the goods (first version) | Decide | Drives to a thing the camera has seen earlier, stands in front of it and says whether it is there | After exploring: "go to the drills" or "take me to the paint" | `rover_inventory` gives a standing pose as `rover_interfaces/PlaceArray` from the tag's orientation; `rover_mission` drives there with Nav2 |
| Safe manual driving (first version) | Control, safety | Drive by hand from the console; the robot still slows and stops before obstacles, and "stop" holds it | Press **Drive**, then hold a button or W A S D | ROS 2 node `rover_teleop`, Nav2 `AssistedTeleop` behaviour, velocity smoother, collision monitor |
| Run report (first version) | Monitor | Turns a recording of a run into one page: the path on the map, distance to people over time, what it was doing, how long stopping took | `ros2 run rover_report report out/bags/RUN --out out/report`, then open `report.html` | `rosbag2` with MCAP, static HTML and SVG |

## Heat map: what was measured

![Heat map in the console: two orange bands where people walk, blue where the robot drove](images/quick-heatmap/console.jpg)

Simulated, one run each, counted against the two walking routes of the world file, cells within 0.75 m:

- With the two walking people, explore and then patrol: 228 cells of movement, 97 % of the weight near a route.
- Without people, exploring for 7 minutes: 8 cells of movement, all false.

Still simple: it cannot tell a person from anything else that moves, somebody who stands still is soon forgotten,
the maps start empty at every launch, and cells are not moved when SLAM corrects the map. The node took about
15 % of one CPU core.

## Zones: what was measured

![Console with a red keep-out zone across one aisle, a yellow slow zone, and the path going through the next aisle](images/quick-zones/console.jpg)

Simulated, single runs, the robot's true position from the simulator used only for judging:

- Without a zone the robot drove through an aisle. With a keep-out zone drawn across that aisle it took the
  next one, and its centre stayed at least 1.9 m from the zone.
- In a slow zone it drove at 0.24 m/s, outside it at about 0.5 m/s. After **Clear zones** the limit was gone.

Still simple: rectangles only, no editing of a single zone, and zones are lost at every launch. A keep-out zone
is kept by Nav2's planner and controller: the last stretch onto the charger and the arm's last metres to
its table do not look at it. A zone over the robot itself is refused.

## Mission history: what was measured

![Mission history beside the console: a route drawn on the map above a list of missions](images/quick-history/console.jpg)

Simulated: for three drives the recorded distance (from the robot's own odometry) was 16.3, 17.4 and 16.9 m,
against a true path of 15.9, 17.1 and 16.6 m.

The demo keeps the database in `out/history.db`, so it survives restarts.

Still simple: the page shows the 30 newest missions, without search or export. A pause counts into the duration.
Routes are drawn over the current map, and are not moved when SLAM corrects it. The database is never pruned.

![Console with the inventory list, and the items marked on the map](images/quick-inventory/console.jpg)

## Inventory scan: what was measured

Simulated, one exploration of about 4 minutes: 7 of the 8 labels listed, median position error 5 cm, worst 11 cm,
judged against the world file. The eighth is on a rack end the run had not read by then.

Still simple: each label stands for one kind of item and is an AprilTag, not a barcode. There is no scan route of
its own, the list starts empty at every launch, and an item that was taken away stays listed. Tried in the low
quality world only; the detailed world may hide labels behind its models.

## Where is ...?

![The robot answers "The gloves are 7 metres from area D" and the gloves are circled on the map](images/quick-whereis/console.jpg)

Simulated, typed commands: questions for two listed items were answered and the last one circled, and an unknown
word got "I don't keep track of unicorn". Spoken audio was not tried.

Still simple: it knows only the eight labelled things, by their name with or without a final "s", describes a spot
by its distance from the nearest known place, and does not drive there.

![Diagnostics panel beside the console: the checks by part of the robot. All are green but the load of this computer](images/quick-diagnostics/console.jpg)

## Diagnostics: what was measured

Simulated: lidar 10 Hz, IMU 100 Hz, wheel odometry 28 Hz, fused odometry 30 Hz, camera 10 Hz. After the place
registry was killed the node list reported "missing: places". The node took about 19 % of one CPU core, measured
before it asked Nav2's servers. After one of them was killed (`link_check`), the robot said that its navigation had
failed. "Nav2 Health", from Nav2 itself, still said "active" 20 s after its collision monitor had been killed.

`diagnostic_aggregator` sorts the reports by part of the robot: sensors, localisation, perception, navigation, mission,
operator, computer and, with `arm:=true`, the arm. A part is as bad as its worst report, and "stale" when nothing is
heard about it. The controllers of the wheels are a part of their own. "Nav2 Health" is left out, because it is wrong
after a crash; the servers are asked instead.

`controller_manager` calls a controller that never started "OK", so `rover_diagnostics` reads the states itself and
reports an error unless all of them are active, for the wheels and for the arm. The controllers also report their timing: a warning from 5 % off the
update rate, an error from 10 % (`src/rover_base/config/controllers.yaml`). The simulator slows down when the computer is
busy, so its launch file adds limits that are never reached (`src/rover_gazebo/config/controllers_sim.yaml`).

Still simple: a node counts as healthy when it exists, except for Nav2's servers and the controllers; the list of
expected nodes is fixed; nothing is logged, and only a failed navigation is announced.

![Console: the robot says it is time and sets off for area A](images/quick-schedule/console.jpg)

## Scheduled orders: what was measured

Simulated, one run, typed commands: a daily patrol and "go to area A in two minutes" were accepted and listed by
"what's scheduled"; two minutes later the robot announced it and drove off. The daily repetition is covered by unit
tests only. Spoken audio was not tried.

Orders that drive somewhere, patrol, explore or charge can be scheduled. "Clear the schedule" empties it. The demo
keeps it in `out/schedule.json`; times are in the time zone of `TZ` (UTC if unset).

Still simple: no weekdays, no single order can be removed, and an order more than five minutes overdue (the demo
was off) is skipped. A due order is announced 5 s before the robot sets off. "Stop" in that time calls that start
off. **"Stop" keeps the later orders**; the robot says so once and how to drop them.

## Patrol photos: how it decides, and what was measured

A point the depth camera sees now counts as new if, on the last visit, the camera saw at least 0.3 m past
that spot. The same test the other way round finds what has gone. So the two photos need not be taken from
exactly the same pose, and lighting and shadows play no part in it. The photos are also saved in
`out/night_patrol`.

Simulated, two runs on the plain world with walking people: two places saved by a test tool, a patrol between
them, a crate of 0.3 x 0.35 x 0.4 m put 1.6 m in front of one and later taken away. Both changes were found in
both runs, within 0.3 m of where the crate stood. Of 12 compared visits one carried a mark where nothing had
changed. The node took about 5 % of one core.

Still simple: only what lies within 4 m and within the depth camera's view (80 degrees of the photo's 110) is
compared. The box covers the part the test could confirm, which can be less than the whole object. Flat things
such as spills or a sheet of paper are not seen. Only the last visit is compared, and it is kept in memory, so
a restart begins anew. It was not tried in the dark, in the detailed world or with the arm.

## Status lights: what they show

| Strips | State |
|---|---|
| dim white | resting, or arrived |
| green | driving on its own, exploring, docking |
| amber | paused |
| red | a mission failed |
| cyan | charging |
| purple | following somebody |
| orange | the arm is working |

![The robot seen from behind while driving, paused, docking and resting, and its charging and failed colours](images/quick-lights/states.jpg)

![Front of the robot with both headlamps lit](images/quick-lights/headlamps.jpg)

A [short clip](images/quick-lights/clip.webp), sped up: driving, paused, driving again, then docking at the charger.

Simulated: driving, paused, docking and resting were seen in a real run; charging and failed were shown by
sending the state by hand, as were the headlamps in their picture. Following and the arm's colour were not looked
at. The node took about 1 % of one CPU core.

The colours are set on the simulator's model; a real robot would need a driver for a LED strip instead. Still
simple: no blinking or turn signals, no horn, and the lamps are plain glowing surfaces that light nothing.

## Fallen things: how it decides, and what was measured

The floor is kept as a grid of 10 cm cells. The depth camera marks the cells where it sees bare floor. What
stands in a cell when it is first looked at belongs to the building. Something that appears later on floor
seen empty is reported once, after four looks. People the robot tracks are left out.

A first version did only that, and was often wrong. It reported people it did not track at that moment, the tugger, and the
thin boards that carried the signs then, which a few centimetres of error in the position put onto floor seen empty. So
two rules were added:

- **What has fallen is low.** A look counts only if it shows the top of the thing, lower than 0.8 m, and both its sides.
  Legs right before the camera go on above the image, a long vehicle goes on beside it.
- **The building is forgotten slowly.** What belongs to it is struck off only after three looks at bare floor with nothing
  standing within 20 cm.

Measured with `lookout_check`, 10 simulated minutes each, plain world, people walking, nothing added to the hall:

| False reports | First version | Now, other runs | First version on the recordings of those |
|---|---|---|---|
| Default hall, patrol of four places | 6 | 0 | 2 |
| Large hall, patrol of four or five places | 12 | 0 | 8 |
| Default hall, exploring | 0 | 0 | 0 |
| Large hall, exploring | 2 | 0 | 1 |

Then a carton of 0.35 x 0.3 x 0.18 m (below the lidar's scan plane) was put beside the way of the patrol after its first
round, at two spots in each hall. In all four runs it was reported once, 0.13 to 0.17 m from its middle, and nothing else was
reported. The first version would have made 14 false reports in the same four runs. In one of them it would have found the
carton a minute earlier. A fifth run with `--kidnap-watch`, which holds each report back for 3 s, found its carton too, 0.18 m from the
middle, and reported nothing else.

Four runs do not count and were repeated: one never set off because of a fault in the check, three were broken off (one by a pause,
two by a mistake in starting them). Each hall was driven with a few seeds on the same routes; other buildings were not tried.

Still simple: **flat spills are not seen**, only things 6 cm to 0.8 m high, and a long thing only from far enough away to see both
its ends. The robot must have seen that floor empty earlier in the same run, within 3 m. Nothing is kept across restarts, the
report does not disappear when the thing is taken away, and there is no mark on the map. Not tried with the arm or in the
detailed world.

## RViz: what it shows

![RViz, two views. Left: the robot between racks with both costmaps, its plan in blue, the paths it considers in green, the tracked person 11 and the tag of area A. Right: the hand on its planned way, in pink, putting a box down](images/rviz/rviz.jpg)

RViz can only draw standard messages. The node `markers` turns people, places, goods and the way the hand will take
into markers and runs only beside RViz. It also tells the controller to publish the paths it considers, which is off
otherwise. The box in the picture's list switches each layer; the depth camera's points and the frames are off at first.

`make rviz` opens a window of the container on your screen and needs an X server. On Windows that is the one of WSL 2, see
the [Makefile](../Makefile). Without a graphics card it draws in software and is slow.

## Replay: how it works, and what was measured

![Replay in the console: the recorded map with the robot's path, the camera picture, the conversation and a timeline](images/quick-replay/console.jpg)

**Record** starts `ros2 bag record` on the robot for the topics the view needs. The file is an ordinary rosbag2
recording, so the usual ROS tools open it as well. **Open recording** reads it in the browser: nothing is played
back into ROS, so a replay cannot move the robot, and **Stop** in the header still stops the live one. Without the
page: `ros2 topic pub --once /record/request std_msgs/msg/Bool "{data: true}"`.

Simulated, one run of 3 minutes 30 seconds (explore, then go to area A): 17,651 messages in 64 MB, about 18 MB a
minute, mostly camera. The recording process took about 2 % of one CPU core and 110 MB of memory, and the browser
opened the file in under half a second. A recording stops by itself after 10 minutes.

Still simple: the file is chosen by hand, old recordings are never deleted, and the console's other pages (heat
map, zones, history, health) and the battery are not replayed. Spoken audio is not recorded. Tried without the
arm only.

## 3D map: what was measured

![Console with the 3D view: racks and walls as coloured blocks beside the 2D map](images/quick-map3d/console.jpg)

Simulated, one run: after about three minutes of exploring the map held about 13,000 voxels of 10 cm, and
`octomap_server` took 12 % of one CPU core. It is off unless asked for.

Only the robot's own depth camera and its own pose estimate are used. Still simple: points count up to 3.5 m, the
floor is left out, the map is not saved, and it is not corrected when SLAM moves the 2D map. It is not used for
driving. The 3D view draws plain squares and was looked at on a desktop only.

## Saved maps: how to use them, and what was measured

```
make save-map NAME=hall        # while the demo runs; writes out/maps/hall
make demo MAP=hall             # a later run starts on that map, with its named places
```

slam_toolbox writes and reads the pose graph with its own services. It needs a first guess of where the
robot is, so `rover_maps` finds that first: it tries every heading and free spot of the saved map against
one lidar scan, and checks the best by how many rays end where the map says they should. If two spots fit
nearly equally well, as in two identical rack aisles, it does not guess. Then say roughly where the robot
is (map metres and radians, within 1 m and 30 degrees):

```
ros2 run rover_maps maps load hall --near 10.5 6.9 1.4
ros2 run rover_maps maps compare hall later   # a picture of what one map has and the other does not
```

Simulated, plain world: a map made by exploring for 7 minutes, then the simulator restarted with the robot
at seven different spots. Six were found without a hint, within 1.6 cm and 0.4 degrees of the true pose,
7.8 to 10.6 s after the command started (4.6 to 6.2 s of it searching). The seventh was in a rack aisle: the
aisle 3 m away fitted 99 % against 98 %, and it was refused. With `--near` it was found, and after driving
on the loaded map the robot was 3 cm from where it believed it was.

![Two saved maps compared: a crate that was added shows in red](images/quick-maps/compare.jpg)

Still simple: save after the robot has driven around (a map saved right after start was refused on loading).
"Home" is the spot where the robot was switched on in the new run. Compare only works for maps that share a
frame, such as one saved after loading the other, and leaves a few stray cells. Not tried on a map whose
surroundings have changed a lot, with the arm or in the detailed world. There is no page in the console.

## German: how it works, and what was measured

![Console: German commands are understood and the robot answers in English text and German speech](images/quick-german/console.jpg)

`make demo GERMAN=1` builds the image with the German models (about 730 MB more) and starts the voice nodes with
`language:=de`. A German command is put into the English words the parser already knows, and only when the whole
sentence fits one of the patterns; otherwise the robot asks again. The answers are translated sentence by
sentence before they are spoken. The console shows them in both languages.

Understood: going to one or several places, patrolling, exploring, following, going home, charging, pause and
resume, status, the known places, saving a place, "where are the ...", fetching a box, and stop.

Simulated, in the demo, with synthetic speech of the robot's own German voice and of the voice kerstin played
into the microphone topic: commands drove the robot and the answers came back in German.

`evaluation/german.py` in `rover_voice` speaks 21 sentences with four other synthetic voices (kerstin, karlsson,
ramona, pavoque). Three runs: **54 to 60 of 84 right, and no run in which a wrong sentence moved the robot**.
Stop was understood in only 5 to 9 of 12 cases. These voices are of low quality and no person was recorded, so
this says little about real speech in either direction. **Do not rely on spoken stop in German: the Stop button
and the Escape key always work**, and "Stop" with the robot's own German voice was caught.

Still simple: German only, no scheduled orders in German, no German names on signs, area letters and short words
are often misheard, the console itself and its log of what was understood stay in English, and a sentence without
a translation is spoken in English. The arm and most of its messages were not tried in German.

## Inspection round: the tree, and what was measured

![The console during a round: the robot says it is starting and drives from area A to area B](images/quick-bt/console.jpg)

One mission type is written as a behaviour tree instead of code: `src/rover_round/trees/round.xml`.

```text
Sequence
  Say "Starting the round."
  LoopString (every area)
    Fallback
      Sequence: RetryUntilSuccessful x2 (NavigateTo area), Sleep 3 s
      Say "I can't reach {area}. Skipping it."
  RetryUntilSuccessful x2 (NavigateTo home)
  Say "Round finished."
```

With the demo running (`make demo`, then say "explore" until the areas are found, then "stop"):

```bash
docker compose exec demo entrypoint.sh ros2 topic pub --once /round/request std_msgs/msg/Bool "{data: true}"
```

`{data: false}` ends it, and so does any spoken command that moves or stops the robot, or the mission node
setting off by itself, for example to charge. In the demo, Groot2 can connect to `localhost:1667` to watch the
tree; it has 12 nodes. **Groot2 itself was not tried**: the publisher was asked for the tree with a small client
of its protocol and answered.

Simulated, one run each:

- A round over three areas and home finished in just under 4 minutes, every stop reached.
- "Stop" during a round halted the tree and the robot stood.
- With a keep-out zone drawn around area B, Nav2 found no path, the tree tried twice, skipped it, went on to area
  C and home. In the same run it also skipped area A: the planner reported the spot the robot stood on as occupied.

Still simple: only this one mission is a tree, the others are still in `rover_mission`. The console's status
panel does not know about the round and shows "Idle" while it drives, and "status" is answered the same way.
There is no voice command and no button to start it, a lost round is not taken up again after charging, and a
skipped area is not tried again later.

## A lighter clock: what it changes, and what was measured

No new feature to try: the simulator's clock reaches the nodes 50 times a second instead of 250, the wheel joints
25 times a second, and the nodes that only watch use rclpy's `EventsExecutor`. A Python node spends about 0.4 ms of
CPU on every message, whatever its size.

Simulated, 4 cores, default headless demo, two runs each, on the third bundle: real time while exploring went from
0.57 and 0.52 to 0.86 and 0.88, and all rover nodes together from about 277 % of a core to 182 %. Still simple: the
nodes are not merged into one process (little gain, and one crash would take them all), and the `EventsExecutor` is
marked experimental, so the mission, the stop word and the arm do not use it.

## Kidnapped robot: how it works, and what was measured

![About 15 simulated seconds: the robot is moved, notices it, and finds itself; the scene beside its map and lidar](images/quick-kidnapped/kidnapped.webp)

The clip is a live run (`ros2 run rover_gazebo film_kidnap`, demo with `chase_view:=true`), played at the speed
of the simulator's clock.

![The robot's map with the eight spots it was put at: green found by itself, orange found after being shown](images/quick-kidnapped/spots.jpg)

Each scan is compared with the map from where the robot believes it is. Rays that go into unmapped space say
nothing. When fewer than half of the others fit for 1.5 s, the robot stops, pauses SLAM, searches the map it had
before for the spot that fits the scan (no first guess), puts SLAM's pose graph back there and carries on. It
accepts a spot only if two scans agree on it and no other spot fits nearly as well. Otherwise it asks to be shown:
publish a rough pose on `/initialpose` (RViz: "2D Pose Estimate"). While lost the mission refuses to drive, and
saved places, listed goods and "fallen things" are not taken from what it sees.

`ros2 run rover_benchmark kidnap_check`, simulated, with walking people: explore the hall, then lift the robot to
eight spots, three of them in aisles that look alike. Judged by the simulator's true pose, which the robot never
gets.

| Outcome | Spots |
|---|---|
| Found by itself | 5 |
| Asked, then found with the spot shown (rounded to 0.5 m) | 3 |
| Believed to be somewhere it was not | 0 |
| False alarms while exploring | 0 |

In this run it noticed after 1.7 to 1.9 s, except once after 12.5 s (the first move, into an aisle), and was
afterwards within 0.03 m. The four places saved before the first move stayed within 1 cm. Two earlier runs gave the
same five and three.

Still simple: one hall (the small one, 24 x 16 m), moves onto mapped floor only. A spot the robot has not mapped yet
could be mistaken for a lookalike that it has; the strict acceptance rule makes this unlikely, it is not impossible,
and it was not tried. It cannot tell a move from a lidar that is badly disturbed. A move to a lookalike spot with
the same heading a whole aisle over would not raise the alarm at all. SLAM goes back to its state of up to a minute
earlier, so floor mapped since then is lost. A move while the arm is working, and the console, were not tried:
there is no button to show the spot.

## Black box: how it works, and what was measured

![A saved file replayed in RViz: map, lidar, the robot, its planned path and the way it had driven](images/black-box/replay.jpg)

`ros2 bag record --snapshot-mode` holds the data in a ring in memory and writes nothing. When there is a reason,
`rover_blackbox` waits 3 s for the aftermath, tells it to write, and keeps the last 60 s in `out/blackbox`, with
the map, the fixed transforms and the robot model added in front. `replay` plays such a file in RViz on a ROS
domain of its own, so that nothing recorded can reach a running robot. A message on `/blackbox/save` saves too.

"Contact" comes from the robot's own sensors, in two ways: a jolt on the IMU while the commanded speed is
steady, and pushing, where the robot is told to drive and the lidar's picture stops changing.

Simulated:
- A test tool drove the robot past every safety into a wall, a rack, a low pallet, a packing table and a stack
  on the floor: a file was saved for all five. The IMU alone had caught only one or two per run: a knock lasts
  one physics step, and the pushing check is what finds the rest.
- 7 minutes of exploring with people walking saved nothing. That was the robot before. The new one is jolted by up to 7.8 m/s² when it
  starts and brakes, and with the old limit of 4 m/s² files were saved for nothing, 34 in one exploration of the hall. The limit is 9 now: played back over
  5480 s of recordings of the new robot it finds no contact. Driving into things was not repeated with it.
- With the collision monitor killed (`link_check`) the robot stood, said that navigation had failed, and the file
  was saved.
- Cost: 4.7 % of one core and 157 MB for the recorder, 2.6 % and 108 MB for the node. A file of 60 s is about 9 MB.

Still simple: no camera images, so the replay shows what the lidar saw, not the picture. A light brush against
something, a knock from behind while standing, or a person walking into the robot may go unnoticed. Right after a
file was written, the next one is complete only because the node joins it to the one before. RViz needs a display;
it was tried on a virtual one, not on a desktop. Files are never deleted. Not tried with the arm or the large hall.

## Take me to the goods: what was measured

![The robot was asked to take me to the paint: it arrived and says "Here is the paint"](images/quick-goto-goods/console.jpg)

Simulated, typed orders, after one exploration: to batteries, drills, cables and paint the robot arrived 0.84, 0.85,
0.76 and 0.84 m from the label (judged by the simulator's true pose) and confirmed each one. A thing it had not
seen got "I don't know a place called gloves". "I can't see the ... here" is covered by a unit test only.

Still simple: only things the inventory has already seen; the standing spot comes from the views so far and can be
turned by some 30 degrees; the spot is not updated while the robot is on its way; one thing per order was tried;
not tried in German or by voice.

## Safe manual driving: what was measured

![The console with the manual driving pad in the lower left corner](images/quick-teleop/console.jpg)

A held key or button becomes a wish on `/teleop/wish`. `rover_teleop` limits it (0.4 m/s forward, 0.15 back), ends
whatever the robot was doing, and hands it to Nav2's `AssistedTeleop`, which checks it against the local costmap;
behind that are the velocity smoother and the collision monitor. Without input for 0.4 s the robot stands.

Simulated, a script that pushes at full speed at what it aims for, clearance judged from the true pose: it stopped
17 cm before a low pallet that only the depth camera sees, 18 to 20 cm before a rack, 24 to 26 cm before a wall; in
8 pushes across a walking person's route the gap never fell below 18 cm. A first version with the collision monitor
alone **touched the low pallet** when driven up beside it: the monitor only knows what the sensors see right now, the
costmap remembers. In the console, "stop" held the robot although the button was still down.

Still simple: no joystick. Low things the camera has never seen, above all behind the robot, are not known to it.
Keep-out zones are honoured by the costmap, slow zones are not. One run of each test; a person walking into a
standing robot is not something it can prevent.
## Run report: what is in it, and what was measured

![The summary picture of a report: the map with the driven path](images/run-report/summary.jpg)

It reads a recording made by **Replay** or by the black box (or `ros2 bag record` of the same topics) and writes
`report.html` and `summary.png`. The page needs no server and nothing from the network. All of it is what the robot
knew itself: its own position estimate and the people it tracked, from the robot's centre. It does not judge against
the simulator's truth.

Simulated, one run of 318 s: 59.6 m driven, the closest tracked person 3.5 m, four stretches of work with how each
ended, one "stop" while driving with the robot standing 0.6 s later (to the resolution of about 0.4 s the positions
allow). A black box file of 60 s was read as well.

Still simple: a person the robot did not see is not in the distance curve; no comparison between runs or commits, no
pass or fail judgement.

## Knows how sure it is: what was measured

![How much of a lidar scan fits the map, at the true position and at provoked errors of 10 cm to 1 m and 3 to 30 degrees](images/quick-confidence/fit.jpg)

First the question whether any number follows the true error. The covariance that `slam_toolbox` publishes did
not (correlation 0.10 over 113 poses). The share of lidar points that fall on an obstacle of the map does: 0.89
or more at the true position while driving (189 samples), mostly under 0.8 at 20 cm, under 0.5 at 10 degrees.
**An error of 10 cm does not show.**

Simulated, `ros2 run rover_benchmark confidence_check --seed 1` and 2: 240 s of exploring each, no doubt raised
(true error at most 8 cm). Then the robot was moved four times without being told: 6 of 8 times it said it was
not sure within 1.5 to 2.8 s and held to 0.24 m/s. The node took about 1 % of one core.

When the kidnapped-robot watch has found the robot again on the old map, the doubt and the warning end; while
it is lost, only that watch speaks.

**On its own it is a warning, not a cure.** While SLAM is mapping, it writes the new scans where the robot believes it is,
and the map soon fits again although the position is wrong: after such a move the robot was still up to 2.4 m
off. It therefore says that its position may still be wrong, and `/diagnostics` keeps the warning until restart.

Still simple: no ellipse on the map (slam_toolbox's covariance says nothing), only the lidar is used, it needs
the people perception (it takes the robot's pose from `/people/tracks`), and a slow zone set at the same moment
could override the speed limit. Not tried with a saved map, in the large hall or with the arm.

## Odometry calibration: how it works, and what was measured

![Seen from above: the route the robot really drove, the route its wheels claim, and the claim corrected, which lies on the real one](images/quick-calibration/paths.jpg)

At every corner the robot stands and takes a lidar scan. Matching the two scans of a leg or a turn gives what
really happened, independently of the wheels. The ratios give a wheel radius and track width with which the
odometry would have been right. It drives through the velocity smoother and the collision monitor, takes about
two minutes, writes `out/calibration/report.yaml` and changes nothing. Saying or typing "stop" ends it.

Simulated (`ros2 run rover_benchmark calibration_check --seed 1`, 2 and 3): at the end of two squares the
wheel odometry was 0.63 to 0.65 m from the true position, and 0.013 to 0.022 m with the measured factors
applied to the same drive. Against ground truth the lidar measurement was within 2 cm on every leg and 0.6
degrees on every turn.

The simulator's odometry has errors built in (2 % long, 3 % short in turns). In those runs the calibration measured
1.5 to 2 % in distance, but 12 % in turns. That was a fault of the simulated wheels, found by this tool: they touched
the floor on their inner edges, so the robot turned too fast. With the wheels as they are now ([Wheels](DESIGN.md#wheels))
one more run (seed 1) measured 2.1 % and 3.8 %, and the end was 0.23 m off before and 0.03 m after the correction.

A second run with seed 1 on the state with the best-order and calm-driving changes measured 6 % in turns (track
0.386 m) instead of 3.8 %, so single runs differ by a few per cent.

Still simple: nothing is applied, only proposed. The heading error at the end (0.2 to 2.9 degrees) was not
improved. The factors were checked on the drive they were measured on, not on a new one. It needs walls or
objects around for the lidar to match. Not tried on a real robot.

## Engineering view: what is in it, and what was measured

![The robot from above with lidar, costs, path and a fan of possible motions round the end of a rack; beside it the camera picture with a person at 3.5 m](images/engineering-view/console.jpg)

*Live simulator run in the detailed world, looking for area A.*

- Around the robot: lidar points, Nav2's costs, the planned path, 80 of the 800 motions that the controller (MPPI) weighs up in
  every step, the one it chose, and people with the way they walk. In the camera picture: people with their distance, and signs.
- Every input with its rate and age, the speed the controller asks for beside the speed the collision monitor lets through, and both over
  the last 40 seconds with the state of the mission.
- It costs next to nothing until somebody opens it: simulated, plain world, one measurement each, `rover_engineering` took 0.2 % of a core with
  the view closed and 28 % with it open. Nav2 publishes the motions only meanwhile.

Still simple: the motions carry no time stamp from Nav2, so they count as fresh for 0.7 s after they arrive. With software
rendering the detailed world ran at a tenth of real time with the view open.

## Sensor failure: the rule, and what was measured

![True speed of the robot around each of four sensor failures: it stands without lidar or depth camera, and drives at 0.15 m/s without camera or IMU](images/quick-sensor-loss/speeds.jpg)

| Silent sensor | Rule |
|---|---|
| Lidar (1 s) or depth camera (1.5 s) | Stand still. The collision monitor stops the wheels by itself; the mission waits and then carries on |
| Camera (1.5 s) or IMU (0.5 s) | Go on at no more than 0.15 m/s |

A sensor counts as back after 2 s of steady data. A "stop" or "pause" given meanwhile is kept: the robot does not
carry on against it. New orders to drive are refused while it has to stand.

`ros2 run rover_benchmark sensor_check`, simulated, one run per state of the code: the robot is sent across the
hall, after some metres one sensor is silenced for 15 s, judged by the simulator's true speed and position.

| Sensor | Driven in the first 3 s | Driven after that, while silent | Fastest after 3 s | Arrived afterwards |
|---|---|---|---|---|
| Lidar | 0.57 m | 0.0 m | 0.0 m/s | yes |
| Depth camera | 0.78 m | 0.0 m | 0.0 m/s | yes |
| Camera | 1.16 m | 1.8 m | 0.15 m/s | yes |
| IMU | 0.83 m | 1.8 m | 0.15 m/s | yes |

Contacts: 0.

The silencing tool (`sensor_fail`) lowers the sensor's rate in the simulator instead of cutting it off. **A silenced
sensor is heard again only up to 25 s after `--back`**, because Gazebo has already planned its next update. That is why the curves stay flat for a while after the shaded time.

Still simple: only silence is noticed, not a sensor that delivers wrong or frozen data; wheel odometry is not
watched; the slow speed shares Nav2's speed limit with the slow zones, so a zone's limit may be lost until the
next time the robot enters it; docking, following and the arm were not tried.

## Calm driving: why the robot weaved, and what was measured

The global plans of the grid planner (Smac 2D) were pieces of 0, 45 and 22.5 degrees, also across open
floor. The controller followed them, so the robot drove waves. The planner is now Nav2's any-angle
Theta*; Smac 2D is only asked when Theta* finds nothing, for a goal too close to something.

![Driven paths before and after](images/smooth/before_after.jpg)

*The same four legs from the same start, simulated, seed 41.*

Measured with `ros2 run rover_benchmark smooth_check --seed N`: four legs (47 m), people walking, seeds
41, 42 and 43 declared before the runs, positions from the simulator. Means of the three runs.

| | `main` (da4c168), Smac 2D | wheels through `ros2_control`, Smac 2D | the same, Theta* |
|---|---|---|---|
| Changes of bending direction per metre | 0.40 | 0.35 | 0.22 |
| Degrees turned per metre | 24.4 | 22.2 | 16.3 |
| Offset from the plan in force, mean / 95th percentile | 4.3 / 12.0 cm | 4.5 / 13.4 cm | 2.2 / 5.5 cm |
| Time for the four legs | 101.7 s | 104.3 s | 99.2 s |
| Contacts | 0 | 0 | 0 |
| Closest to a person while moving | 0.67 m | 1.24 m | 1.24 m |

- One of the nine runs (Smac 2D, seed 42) crashed in the check itself, which could not handle a leg
  without a plan; the check was fixed and the run repeated.
- `nav_check`, three runs each: all passed. Smallest distance to anything per run: 0.17 to 0.26 m with
  Smac 2D, 0.30 m in each with Theta*. `nav_check --layout warehouse_large` and `follow_check --seed 41`,
  one run each: both passed with either planner.
- The counted driving runs were made before the fallback to Smac 2D was added. The planner log of the
  later checks showed no failed plan.
- What is left: the robot still bends where the lidar marks something, at the start of a leg that begins
  with a turn, and Theta*'s paths still have corners. Simulated only.

## Shortest round: how it works, and what was measured

![The same four places driven as spoken, 37.4 m, and in the order the robot chose, 27.5 m](images/quick-best-order/routes.jpg)

The speech parser marks a trip said with "in the best order" (or "the shortest way", "in any order").
`rover_order` asks Nav2's planner for the length of the way from the robot to each place and between the
places, tries every order (up to seven stops) and passes the trip on to the mission in the shortest one.
It does this only while the robot is not driving, because the planner would drop the navigation's own request.

Simulated, `ros2 run rover_benchmark order_check --seed 1`, 2 and 3: four places saved near the start, the same
trip as spoken and in the best order, distance by ground truth. As spoken 37.4 m each time; in the best order
26.9, 27.5 and 27.4 m, about a quarter less, in about 10 s less time. The robot had announced 27 m instead of 37.

Still simple: the gain depends entirely on how badly the trip was spoken. The way back is not counted. Lengths
are planned on the map as known then; unmapped ground counts as free. English only. Patrols keep their order.
Typed orders were used; the spoken phrase was not tried with the speech recogniser.

## Sweep an area: how it works, and what was measured

![Seen from above: the robot's true path in straight lanes, back and forth, over the floor it swept](images/quick-sweep/swept.jpg)

"The area" is a rectangle 4 m wide and 3 m deep in front of the sign of a place, squared to the walls in the
robot's map. Lanes lie 0.4 m apart or less and keep 0.35 m from everything the map does not show as free. The
robot drives to the start of a lane with the planner and along it with the controller alone, so that it stays
straight. It says at the end what share of the free floor its middle passed within half its width of, as its own
map and position have it. A "stop", or any other order to move, ends the sweep.

`ros2 run rover_benchmark sweep_check`, simulated, with walking people: go to the place, sweep, and judge by the
simulator's true building and the robot's true position.

| Place | Free floor | Swept, by ground truth | The robot's own figure | Time | Contacts |
|---|---|---|---|---|---|
| area B | 7.7 m² | 91 % | 91 % | 114 s | 0 |
| area A | 7.4 m² | 90 % | 87 % (2 drives did not get through) | 173 s | 0 |

One run each. A third run, at area B, after the newest work on the main line had been merged: 90 % of 7.4 m²,
149 s, the robot's own figure 89 %, no contact. An earlier version, with lanes at the angle the robot happened to face the sign and the planner
free to bend them, swept 77 % in 182 s.

Still simple: one rectangle before a sign, not a region you can draw; "swept" means the robot's width went over
it, there is no brush; a strip along walls stays because of the lanes' clearance; a lane that something blocks is
left out and counted in what the robot says, not tried again; the console has no coverage layer (press **Heat** to
see where the robot went); it was not tried in the large hall or between the racks.

## Bumped into something unseen: how it works, and what was measured

![Seen from above: the robot runs into a wall no sensor sees, twice, marks both spots and then drives round it](images/quick-bumper/bumper.jpg)

The wheels are told to drive and the lidar's picture does not change: the robot is pushing. `rover_bumper`
then says "stop" for it, backs a metre through the velocity smoother and the collision monitor, and adds a
keep-out zone of 0.5 m where it ran into something, so that the next route goes round. The picture of
standstill is the black box's (`rover_blackbox`).

Simulated, `ros2 run rover_benchmark bumper_check --seed 1`, 2 and 3, without people: three minutes of
exploring each, then a wall with a collision shape and no picture across the way to a place. No false alarm
while exploring. It stopped 1.0 to 1.2 s after touching. Sent again, it arrived in all three runs: once
straight away, twice after one more bump into another part of the wall.

Still simple: forwards only. It learns half a metre per bump, and the zones stay until "clear zones". The
wheels spin while it pushes, which confuses its position by some decimetres; the zone is placed from before
the push, but the map position afterwards can stay off. In development runs Nav2's controller sometimes gave
up beside a zone instead of going round. People walking into the robot, thin legs and a saved map were not tried.
