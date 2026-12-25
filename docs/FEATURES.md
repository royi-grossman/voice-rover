# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Heat map (first version) | Shows on the map where the robot has been and where the lidar saw something move, which in this warehouse is mostly people | Press **Heat** above the map, then say "explore" or "patrol" | ROS 2 node `rover_heatmap` (NumPy ray casting), canvas layer |
| Keep-out and slow zones (first version) | Rectangles drawn on the map that the robot plans around, or in which it drives at 40 % of its top speed | Press **Keep out** or **Slow**, then drag on the map | ROS 2 node `rover_zones`, Nav2 costmap filters |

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
