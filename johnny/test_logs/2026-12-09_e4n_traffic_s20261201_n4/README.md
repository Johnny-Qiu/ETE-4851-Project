# E4N traffic: Event 4 Trader (simple follower) with two scripted traders + proposal blocks — seed 20261201, n=4

Planner order b74b9d3 step 4 (second batch). Source james/trader-sim **8f0b26d** (sim/event3 merged, incl. worker 93's
03c3449 `trader_traffic.py --controller simple`). Same machine/stack as `../2026-12-09_e4n_s20261201_n4/` (Nav2 1.5.3,
oracle tags + truth localization, grass, one match at a time).

`trader_traffic.py --sim-host 192.168.1.215 --controller simple --n 4 --seed 20261201` (blocks `proposal`), with the
event4-trader install from `event4_trader_job.sh` sourced.

| Run | Result | Trades | Contact | What happened |
|---|---|---|---|---|
| trader_01_traffic | **LOSS** (prestage) | 0 | 2 steps at match 12.9 s | rear-ends the **rival** on the leg to the shared first post_3 |
| trader_02_traffic | **LOSS** (prestage) | 0 | 41 steps at match 5.8 s | rear-ends the **rival** on the leg to the shared first post_1 |
| trader_03_traffic | **LOSS** (`yield to robot (UNDOCK)`) | 2 (beeps 0.065 / 0.064 m from the back wall) | 41 steps at match 128.6 s | the scripted **counter** docks into post_1 while we are yielding there (we were at 0.11 m/s) |
| trader_04_traffic | **LOSS** (prestage) | 0 | 33 steps at match 11.3 s | runs side-by-side into the **rival** on the leg to the shared first post_2 |

All 4 runs valid on timing (RTF 1.00). Every run has a `failure.gif` (recorded poses + the traders' keyframes, around
the first contact). Contact partners from `who_hit.py` / the traders' keyframes (they use **referee time**, not sim time).

## New failure class (runs 1, 2, 4): we drive into the rival on the first leg

Just before contact the rival is **0.2–0.6 m ahead and 0.2–0.33 m to one side, heading the same way (within 5°) at
0.81 m/s**, while our car does ~1.0 m/s. In run 4 they are side by side. Our car catches up with a slower robot
heading to the same post and drives into it:
- the simple follower does not steer around robots, and the Trader does not yield in `GO_TO_POST`;
- on the real car `base_node`'s LiDAR safety stop/creep (J38) would brake, but **the sim does not run base_node**, so
  native E4N traffic runs have no safety layer at all (not checked: whether trader2d's `--traffic` mode models it).

So these losses mostly show a gap in the harness, not a trader.py bug. They do show that whenever we are faster
than a robot ahead on our route (here ~1.0 m/s vs the scripted 0.81 m/s), base_node's LiDAR stop is the only thing
between us and a contact on Friday.

Run 3 is a scripted-opponent artifact: the counter "never reacts to our car" and docks straight into a post we occupy.

Next options (planner's call): add a base_node-equivalent LiDAR stop to the native sim harness (sim only), or a
Trader-side "robot ahead on my route -> slow/hold" in GO_TO_POST; then rerun this batch.
Traces: WSL `/opt/agv-lyrical/runs/event4_e4n_traffic_s20261201_n4`.
