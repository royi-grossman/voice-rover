# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Diagnostics panel (first version) | Shows sensor rates, missing nodes, Nav2's own health report and the computer's load | Press **Health**; its dot shows the worst state | ROS 2 node `rover_diagnostics`, `diagnostic_updater` |

![Diagnostics panel beside the console: all checks green with their rates](images/quick-diagnostics/console.jpg)

## Diagnostics: what was measured

Simulated: lidar 10 Hz, IMU 100 Hz, wheel odometry 28 Hz, fused odometry 30 Hz, camera 10 Hz. After the place
registry was killed the node list reported "missing: places". The node took about 19 % of one CPU core.

Still simple: there is no aggregator tree; a node counts as healthy when it exists; the list of expected nodes is
fixed and does not include the arm's; nothing is logged or announced.
