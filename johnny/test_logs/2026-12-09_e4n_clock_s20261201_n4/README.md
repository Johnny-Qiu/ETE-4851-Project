# E4N realistic clock: base_node DriveModel on the sim bridge — seed 20261201, n=4 (TASKS James SECOND)

The CoppeliaSim base used to honour any /cmd_vel speed, so the 0.08 m/s dock/undock creeps ran literally (E4N 270 s).
The car's base_node cannot go that slow: `DriveModel.throttle_for` floors at `min_moving_throttle` 15 %, which is
`speed_for(0.15)` = **0.216 m/s on grass**. The bridge now does the same thing (commit 92272a8):
`vx -> speed_for(throttle_for(vx))`, with vy and wz scaled to keep the curvature, and |v| < 0.05 still means stop.
It runs after the LiDAR reflex clip, in the same order as base_node. There is no throttle ramp; the plant has its own.
Bridge param `drive_model_speed` (+ `drive_setup_file`); `event_match --drive-model` is **on by default for Trader**,
and `--no-drive-model` (event_match / event_benchmark / trader_traffic) gives the old clock. `result.json drive_model`.

Source james/trader-sim 92272a8 (= 3c9ccf2 + the clock), no traffic, same stack as `../2026-12-09_e4n_s20261201_n4/`
(old clock, same seed). `event4_trader_job.sh e4n_clock_s20261201_n4 --n 4 --seed 20261201`.

**4/4 PASS** (acceptance + policy-valid win, 16/16 trades + exit, 0 contacts, the timing and route-reverse gates pass).

| Run | Old clock total | **New clock total** | Beeps at (s) | Back-wall gaps (0.03-0.07) | Max departure reverse |
|---|---|---|---|---|---|
| 01 | 274.6 | **180.7** | 29.1 / 72.6 / 116.3 / 159.6 | 0.050 0.059 0.056 0.058 | 0.815 m |
| 02 | 272.9 | **179.1** | 27.6 / 71.2 / 114.6 / 157.8 | 0.044 0.052 0.044 0.058 | 0.818 m |
| 03 | 272.7 | **179.9** | 27.6 / 71.3 / 114.9 / 158.4 | 0.057 0.046 0.056 0.046 | 0.814 m |
| 04 | 271.6 | **180.0** | 28.3 / 71.5 / 115.0 / 158.4 | 0.056 0.057 0.049 0.060 | 0.822 m |

Mean seconds per state, old -> new: DOCK 52.4 -> **19.7**, UNDOCK 41.5 -> **16.0**, DEPART_TURN 33.8 -> **13.1**,
DEPART_ALIGN 17.5 -> 7.2, DEPART_PULL 15.7 -> 14.4, **GO_TO_POST 95.1 -> 94.2 (now 52 % of the heat)**, EXIT 7.1 -> 6.5.
Total 273.0 -> **180.7 s**. DOCK mean speed is 0.215 m/s, which is the floor.

- **The 270 s was the harness.** With the car's throttle floor the same heat takes 179-181 s, which matches trader2d
  (~175 s median) and confirms the throttle-floor hypothesis.
- **That is right at the 3:00 heat (180 s): 2 of 4 runs end 0.02-0.7 s over.** The score is time + penalties, so this
  costs almost nothing, but there is no margin. Docking at 0.216 m/s still lands 0.044-0.060 m from the back wall
  (inside 0.03-0.07; the old clock gave 0.058-0.066), so the faster creep does not cost beep validity in the sim.
- The next sink is GO_TO_POST, 94 s for 4 legs (~23.5 s per leg; prestage 2 m out + 0.8 rad heading). On the clock,
  the transit legs, not the docking, are what any lever should go after.
- Caveats: there is no throttle ramp (0.3 s 0->100 %) and no grass slip at launch, so the real car may be a few
  seconds slower. Truth localization + oracle tags.

`clock_compare.py OLD NEW` prints this table (`clock_compare.txt`). Traces: WSL `/opt/agv-lyrical/runs/event4_e4n_clock_s20261201_n4`.
