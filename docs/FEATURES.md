# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Heat map (first version) | Shows on the map where the robot has been and where the lidar saw something move, which in this warehouse is mostly people | Press **Heat** above the map, then say "explore" or "patrol" | ROS 2 node `rover_heatmap` (NumPy ray casting), canvas layer |

![Heat map in the console: two orange bands where people walk, blue where the robot drove](images/quick-heatmap/console.jpg)

## Heat map: what was measured

Simulated, one run each, counted against the two walking routes of the world file, cells within 0.75 m:

- With the two walking people, explore and then patrol: 228 cells of movement, 97 % of the weight near a route.
- Without people, exploring for 7 minutes: 8 cells of movement, all false.

Still simple: it cannot tell a person from anything else that moves, somebody who stands still is soon forgotten,
the maps start empty at every launch, and cells are not moved when SLAM corrects the map. The node took about
15 % of one CPU core.
