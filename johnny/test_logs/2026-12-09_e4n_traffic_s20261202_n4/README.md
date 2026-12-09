# E4N traffic: Event 4 Trader (simple follower) with two scripted traders + proposal blocks — seed 20261202, n=4

Second traffic seed after `../2026-12-09_e4n_traffic_s20261201_n4/` (0/4). Same stack. Source james/trader-sim
**822edab**. `trader_traffic.py --sim-host 192.168.1.215 --controller simple --n 4 --seed 20261202` (15:22-15:43).

**2/4 PASS**

| Run | Result | Outcome | Contact steps | Undock gate | Trades |
|---|---|---|---|---|---|
| 01 | PASS | exited, visited 4 | 0 | pass | 4 |
| 02 | fail | `yield to robot (UNDOCK)` | 7 | fail | 2 |
| 03 | fail | ended in `prestage` | 1 | fail | 0 |
| 04 | PASS | exited, visited 4 | 0 | pass | 4 |

Route-reverse and timing gates passed in all 4, and RTF was 0.989-1.000. The failures have not been analysed yet
(stopped to save credits). Next step: run `who_hit.py` / `trader_failure_gif.py` (in the seed 20261201 folder) on
runs 02 and 03. They are likely the same class as seed 20261201: the sim has no base_node LiDAR stop, so the car
drives into the scripted rival.
Traces: WSL `/opt/agv-lyrical/runs/event4_e4n_traffic_s20261202_n4`.
