# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Mission history (first version) | Keeps every command and every mission with its route, duration and distance, and shows them on a page of the console | Give a few commands, then press **History** | ROS 2 node `rover_history`, SQLite |

![Mission history beside the console: a route drawn on the map above a list of missions](images/quick-history/console.jpg)

## Mission history: what was measured

Simulated: for three drives the recorded distance (from the robot's own odometry) was 16.3, 17.4 and 16.9 m,
against a true path of 15.9, 17.1 and 16.6 m.

The demo keeps the database in `out/history.db`, so it survives restarts.

Still simple: the page shows the 30 newest missions, without search or export. A pause counts into the duration.
Routes are drawn over the current map, and are not moved when SLAM corrects it. The database is never pruned.
