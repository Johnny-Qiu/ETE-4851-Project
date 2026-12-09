# J27 MPPI loop rate on the Pi 5 (2026-12-08, car disarmed, cameras/lidar unplugged: water damage)

| profile | seconds to active | average Hz | misses | peak CPU core % |
|---|---|---|---|---|
| tuned (1500x60) | 24.8 | 24.95 | 2 | 89.9 |
| light (800x45)  | 23.8 | 24.89 | 2 | 99.0 |
| heavy | not run (tuned failed) | | | |

Strict pass (>=24 Hz, 0 misses, active <60 s): none.
Both misses in both profiles occur right after "Failed to make progress" aborts (car disarmed, cannot move),
with "Waited 0.09-0.17 s for costmap update": costmap/replan stalls, not MPPI compute. Rate otherwise holds ~24.9 Hz.
