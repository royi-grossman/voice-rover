# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Fallen things (first version) | Reports something that now stands on floor the robot has seen empty before, with a photo and its position | Let the robot patrol a way, put a carton on it, then press **Found** | ROS 2 node `rover_lookout`, depth camera, NumPy, OpenCV |

![The console lists a carton found on the floor: a photo with the carton boxed, and its distance from a place](images/quick-spill/console.jpg)

## Fallen things: how it decides, and what was measured

The floor is kept as a grid of 10 cm cells. The depth camera marks the cells where it sees bare floor. What
stands in a cell when it is first looked at belongs to the building. Something that appears later on floor
seen empty is reported once, after four looks. People the robot tracks are left out.

Simulated, plain world with walking people: a patrol between two places saved by a test tool, two rounds, then
a carton of 0.35 x 0.3 x 0.18 m (below the lidar's scan plane) put beside the way. In four runs it was reported
once each, about 0.2 m from its middle (the side facing the robot), and nothing was reported before it was put
there. Two explorations of 8 minutes with nothing added reported nothing. The node took about 8 % of one core.

Still simple: **flat spills are not seen**, only things at least 6 cm high. The robot must have seen that floor
empty earlier in the same run, within 3 m. Nothing is kept across restarts, the report does not disappear when
the thing is taken away, and there is no mark on the map. Not tried with the arm or in the detailed world.
