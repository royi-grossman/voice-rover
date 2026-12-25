# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Inventory scan (first version) | Reads the labels on pallets and rack ends with the robot's camera while it drives, lists what stands where and exports CSV | Say "explore" or "patrol", then press **Stock** | ROS 2 node `rover_inventory`, AprilTags |
| "Where is the ...?" (first version) | Answers from the inventory, aloud and by circling the item on the map | Say "where are the gloves" after the robot has driven around | A voice command answered by `rover_inventory` |
| Diagnostics panel (first version) | Shows sensor rates, missing nodes, Nav2's own health report and the computer's load | Press **Health**; its dot shows the worst state | ROS 2 node `rover_diagnostics`, `diagnostic_updater` |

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
