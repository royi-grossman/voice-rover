# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Heat map (first version) | Shows on the map where the robot has been and where the lidar saw something move, which in this warehouse is mostly people | Press **Heat** above the map, then say "explore" or "patrol" | ROS 2 node `rover_heatmap` (NumPy ray casting), canvas layer |
| Keep-out and slow zones (first version) | Rectangles drawn on the map that the robot plans around, or in which it drives at 40 % of its top speed | Press **Keep out** or **Slow**, then drag on the map | ROS 2 node `rover_zones`, Nav2 costmap filters |
| Mission history (first version) | Keeps every command and every mission with its route, duration and distance, and shows them on a page of the console | Give a few commands, then press **History** | ROS 2 node `rover_history`, SQLite |
| Inventory scan (first version) | Reads the labels on pallets and rack ends with the robot's camera while it drives, lists what stands where and exports CSV | Say "explore" or "patrol", then press **Stock** | ROS 2 node `rover_inventory`, AprilTags |
| "Where is the ...?" (first version) | Answers from the inventory, aloud and by circling the item on the map | Say "where are the gloves" after the robot has driven around | A voice command answered by `rover_inventory` |
| Diagnostics panel (first version) | Shows sensor rates, missing nodes, Nav2's own health report and the computer's load | Press **Health**; its dot shows the worst state | ROS 2 node `rover_diagnostics`, `diagnostic_updater` |
| Notifications (first version) | Posts to a webhook of your choice when a mission ends or fails, or the robot is stuck. Off unless you set an address | `ROVER_WEBHOOK_URL=https://your.server/hook make demo` | ROS 2 node `rover_notify`, HTTP POST with JSON |
| Scheduled orders (first version) | Carries out a spoken order at a set time, once or every day | Say "go to area A in two minutes" or "patrol every evening at eight" | ROS 2 node `rover_schedule`; the order is replayed as a command |
| Patrol photos (first version) | Photographs every place the robot arrives at and boxes what has appeared or gone since its last visit there | Patrol two places, change something in front of one, then press **Photos** | ROS 2 node `rover_nightwatch`, depth camera, NumPy, OpenCV |
| German (first version) | Takes spoken or typed commands in German and answers aloud in German. Off by default | `make demo GERMAN=1`, hold the talk button and say "Fahr zu Bereich A" | Parakeet TDT 0.6b v3 (CC BY 4.0) and the Piper voice thorsten (CC0); a small translation layer around the English parser |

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
is kept by Nav2's planner and controller: the last stretch onto the charger and the arm's last half metre to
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

![Diagnostics panel beside the console: all checks green with their rates](images/quick-diagnostics/console.jpg)

## Diagnostics: what was measured

Simulated: lidar 10 Hz, IMU 100 Hz, wheel odometry 28 Hz, fused odometry 30 Hz, camera 10 Hz. After the place
registry was killed the node list reported "missing: places". The node took about 19 % of one CPU core.

Still simple: there is no aggregator tree; a node counts as healthy when it exists; the list of expected nodes is
fixed and does not include the arm's; nothing is logged or announced.

![The test receiver printing two notifications: mission finished at area A, and robot stuck](images/quick-notify/received.jpg)

## Notifications: what was measured

Simulated, one run, received by the test receiver that comes with the package (`ros2 run rover_notify
webhook_receiver`, to be started in the same container, address `http://127.0.0.1:8765/`): "mission_finished" on
arrival at area A, and "robot_stuck" 65 s after an order to a robot whose speed limit had been set to zero. A
failed mission was covered by a unit test only. No real chat or mail service was tried.

Still simple: one address, no retries, no signature. "Stuck" means less than 0.3 m of movement in 60 s while
navigating or exploring, so a long wait behind a person counts too.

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
