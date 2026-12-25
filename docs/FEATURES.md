# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Notifications (first version) | Posts to a webhook of your choice when a mission ends or fails, or the robot is stuck. Off unless you set an address | `ROVER_WEBHOOK_URL=https://your.server/hook make demo` | ROS 2 node `rover_notify`, HTTP POST with JSON |

![The test receiver printing two notifications: mission finished at area A, and robot stuck](images/quick-notify/received.jpg)

## Notifications: what was measured

Simulated, one run, received by the test receiver that comes with the package (`ros2 run rover_notify
webhook_receiver`, to be started in the same container, address `http://127.0.0.1:8765/`): "mission_finished" on
arrival at area A, and "robot_stuck" 65 s after an order to a robot whose speed limit had been set to zero. A
failed mission was covered by a unit test only. No real chat or mail service was tried.

Still simple: one address, no retries, no signature. "Stuck" means less than 0.3 m of movement in 60 s while
navigating or exploring, so a long wait behind a person counts too.
