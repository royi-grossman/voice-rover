# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Metrics and dashboard (first version) | Records distance, battery, missions and mission state over time and draws them in a ready dashboard | `docker compose --profile demo --profile metrics up`, then http://localhost:3000 | ROS 2 node `rover_metrics`, Prometheus, Grafana |

![Dashboard: distance driven, battery, missions, the mission state over time, speed and lidar rate](images/quick-metrics/dashboard.jpg)

## Metrics: what was measured

Simulated, one run of exploring and two drives: the dashboard showed 83 m driven and 2 succeeded missions. The
failed count is covered by unit tests only. The containers were started beside a robot container run by hand, not
through the `demo` service of compose.

Prometheus and Grafana are unmodified official images, downloaded only when the `metrics` profile is used.
Grafana is AGPL licensed; nothing of it is part of this repository. Both are reachable from this computer only.

Still simple: the history is lost when the Prometheus container is removed, there are no alerts, and rates are per
second of real time, so a simulator slower than real time shows the lidar below its 10 Hz.
