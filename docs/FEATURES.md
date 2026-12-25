# Features

Small features on top of the core. All of them run in the simulator only. Start the demo with `make demo`
and open the console at http://localhost:8080.

| Feature | What it does | How to try it | Technology |
|---|---|---|---|
| Scheduled orders (first version) | Carries out a spoken order at a set time, once or every day | Say "go to area A in two minutes" or "patrol every evening at eight" | ROS 2 node `rover_schedule`; the order is replayed as a command |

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
