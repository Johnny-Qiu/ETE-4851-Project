# Event 4 Trader — full CoppeliaSim run, Nav2 1.5.3 (2026-12-09)

**Machine:** James's PC (Ryzen 5 5600X, 16 GB, Windows 11). CoppeliaSim Edu 4.10.0 headless on Windows
(port 23010) + `native_pacer.py`; ROS 2 Lyrical in WSL2 distro AGV-Lyrical (Ubuntu 26.04), `--sim-host 192.168.1.215`.

**Nav2 1.5.3, not 1.5.2.** The ROS apt repo only offers 1.5.3 now (build 2026-12-02). `pi_smoke` version gate
fails on that; with the gate relaxed, the audit is 367 PASS / 0 FAIL and the 20 s runtime check passes.
Running on 1.5.3 approved by James. Compare these numbers only against other 1.5.3 runs.

**Command:** `event_benchmark.py --sim-host 192.168.1.215 --roles trader --n 2 --seed 20261201`
(source: james/trader-sim 03351fb + the `trader_block_layout` launch-arg fix committed with this folder).

| Seed run | Valid (timing/delivery, RTF) | Time | Trades / contacts | Departures (≤0.85) | Extra route reverse by leg (≤1.60) | Max distance from next staging while reversing (≤1.10) | Gates |
|---|---|---|---|---|---|---|---|
| trader_01 | yes / yes, 1.00 | 303.5 s | 4 / 0 | 0.792–0.798 m | post_3 0.114 / post_1 0.121 / post_2 0.065 / post_4 0.003 | **2.21 / 2.00 / 1.86** m | **route_reverse FAIL** |
| trader_02 | yes / yes, 1.00 | 296.0 s | 4 / 0 | 0.795–0.796 m | post_3 0.008 / post_1 0.180 / post_2 0.000 / post_4 0.000 | **1.89 / 2.07** m | **route_reverse FAIL** |

Order visited: post_3 → post_1 → post_2 → post_4 → exit (both seeds). This differs from the S1 table in
TRADER_ROADMAP.md (->post_1/->post_2/->post_4), so check `scenarios.json` start poses before comparing
(seeds are shared across roles).

**Finding:** every leg's extra reverse distance is far under 1.60 m. Both seeds fail `route_reverse_passed` only
because the car reversed (>0.03 m/s) as far as 1.86–2.21 m from the next staging pose, outside the 1.10 m staging zone.

## Root cause of the staging-zone failures (analysis 2026-12-09, `tools/`)

`tools/reverse_episodes.py <seed dir>` reruns `undock_travel` on the trace (reproduces the stored distances exactly)
and splits the fast-reverse samples into episodes. `tools/plan_arrival.py <seed dir> <t>...` compares the Nav2 plan
with the car's track before an episode. Traces: `/opt/agv-lyrical/runs/trader_nav2-153_clean.8FLsOy` in WSL.

All 5 failing episodes (seed 1: after post_3 x2, post_1, post_2; seed 2: after post_3, post_1) look the same:
- ~20 s after the departure, state `GO_TO_POST` / `prestage`, 0.06–0.35 m from the **prestage goal**
  (= 2.0 m out from staging, `PRESTAGE_DISTANCE_M`). Short: 0.006–0.17 m at up to −0.41 m/s.
- MPPI commands the reverse (`nav_commands` vx < 0); the global plan has **0.0 m** of reverse.
- The plan ends in a minimum-radius hook into the prestage pose: ~93° of heading change in its last 0.64 m and
  ~145° in its last 1.5 m (≈ the 0.3965 m lock radius). MPPI lags it by 30–40°, so the car reaches the prestage
  **position** at +0.55 m/s, still turning, with heading 39–61° off the staging yaw.
- The Trader only switches to staging inside 0.6 m **and** heading ≤ 0.35 rad (20°) (`PRESTAGE_CAPTURE_M`,
  `PRESTAGE_HEADING_RAD`); Nav2's goal checker wants 0.1 rad. An Ackermann car can't turn on the spot, so MPPI
  shunts backwards to fix the yaw. Every episode ends at 17–19° heading error, i.e. right when capture fires.

So the S1 problem (MPPI shunting near staging after a fast, misaligned arrival) still exists. The prestage waypoint
moved it from staging to the prestage point, ~2 m out, which is outside the 1.10 m staging zone. The 2D sim
(trader2d realcar modes) also fails mostly on the `far` reverse gate, which looks like the same thing.

Fix directions (not tried yet; strategy/shared files, needs Johnny's OK before code freeze):
1. Don't require heading at the prestage: hand over to staging once inside the capture radius (or pass through the
   prestage), so the 2 m Dubins staging leg fixes the heading forward and any shunting happens inside 1.10 m.
2. Make the final approach to the prestage gentler (approach it with a larger planning radius, or add a point
   further out on the axis) so MPPI arrives aligned. Planner radius isn't allowed in tuning files
   (`parameters.py:46`), so this means a shared-file change.
3. Slow down for the final ~1 m before the prestage so MPPI can track the hook.
Screen these in trader2d first, then CoppeliaSim on 2+ seeds.

**Bug fixed to get here:** Lyrical's `ros2 launch` rejects empty arguments (`malformed launch argument
'trader_block_layout:='`), so every match died with "Nav2 launch exited before activation". `event_match.py` now
passes `trader_block_layout` only when the scenario sets a layout (launch default is already '').

Full traces (~15 MB per seed) are in WSL at `/opt/agv-lyrical/runs/trader_nav2-153_clean.8FLsOy`.
