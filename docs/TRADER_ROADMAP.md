# Event 4 Trading Post ("Trader") — roadmap and working agreement (macOS developer + Johnny's simulator)

Owner of the Trader logic: teammate #3 (Codex on a **MacBook**), branch `sim/trader`.
Project lead, integrator and **the only one who runs the simulator**: Johnny (Windows + WSL AGV-Lyrical).
Written 2026-12-03 by Claude Code at handoff from Johnny's Codex.

This file is the standing plan for many sessions. Read it at the start of **every** session. Work the first
unchecked session in section 8, tick it (`[x]` + commit hash + one-line result) when its exit check passes, and keep
going. **Do not stop to report to Johnny after a session**: the "Trader handoff" note (section 6) and this file are
the report. Contact him only for section 7 items. Simulator runs are requested through the board (section 5), not
by chat, and you keep working while they wait.

---

## 1. Project context

- Course ETE-4851, one autonomous ground vehicle, four events. Ownership:
  - Event 2 hill speed race: teammate #2.
  - Event 3 Evader + Hunter: Johnny, branch `sim/event3`.
  - **Event 4 Trading Post: you (logic, offline tests, analysis). Johnny runs the simulator for you.**
  - Real car (Pi 5 + STM32; `johnny/`, `robot_hardware`, `robot_bringup`, `robot_perception`): Johnny + Claude Code.
- Car: 4-wheel dual Ackermann (front and rear steering). Nav2 MPPI uses the built-in Ackermann model with the
  opposite-phase **equivalent minimum radius 0.3965098 m**, no crab. Speed caps 1.51 m/s grass / 1.67 m/s pavement.
  Steering rate J6 = 0.21 s (measured). Feedback/IMU 25 Hz, LiDAR 10 Hz, cameras 30 Hz, commands 25 Hz. No in-place
  rotation.
- Robot numbers come only from `johnny/config/robot_geometry.json` and `lidar_mount.json`. A `null` is unmeasured:
  keep it a named parameter and say so; never guess silently.
- Field: ±15.24 m square (`BOUND`), map origin at the centre. Four posts at (±7.76, ±7.76), openings facing outward
  along the diagonals. Pocket 0.4064 m wide x 0.2032 m deep. Staging pose ~0.8 m outside the opening, facing in.
  Exact values: `ros2_ws/src/robot_navigation/config/event_posts.json`.
- The simulator stack (CoppeliaSim + ROS 2 Lyrical + Nav2 1.5.2 in WSL2 Ubuntu 26.04) runs only on Johnny's
  Windows PC. **You cannot run it on macOS. Do not try to install ROS, Nav2, CoppeliaSim or Docker images of them.**

## 2. Event 4 rules and unknowns

From `docs/STRATEGY.md` section 2 (read it):
- Start at an assigned base. Visit all four posts. A trade = **at least two wheels inside the post's block edges,
  then the beep**. Finish when **one wheel breaks the outer boundary plane** while exiting.
- Score = elapsed time + unvisited posts x penalty. Heat 2 has **three robots** on the field.
- **Pending from organizers, do not invent:** base location, missed-post penalty, heat time limit (originally
  3 min), tag family/size/colours, blocked-post rules. `TradingPost(time_limit=None, missed_penalty=None)` stays unset
  unless Johnny provides values.
- A beep at an occupied post is an **attempt**, never a trade.

## 3. Trader software map

| Piece | File | Runs on Mac? |
|---|---|---|
| Strategy core (state machine, order planning) | `ros2_ws/src/robot_navigation/robot_navigation/trader.py` (`TradingPost`, `plan_posts`, `nearest_exit`) | **Yes**, pure Python |
| Departure policy (0.80 m target, 0.85 m bound, 1.60 m route allowance, 1.10 m staging zone) | `robot_navigation/trader_departure.py` | **Yes** |
| Shared types/geometry | `robot_navigation/event_common.py` (`Track`, `Observation`, `Decision`, `corners`, `exterior_gap`, `inside`, `wrap`) | Yes. **Shared with Event 3, don't change behaviour** |
| Vehicle model (same law the sim's Lua runs) | `robot_navigation/calibration.py` (`profile`, `Plant`) | **Yes**: closed-loop docking/departure tests |
| Audits used by the sim gates | `robot_navigation/simulation_fixtures.py` (`undock_travel`, `docking_restarts`) | **Yes** |
| Leg replay from a recorded match | `simulation/coppeliasim/runtime/replay_trader_leg.py` | **Yes**, on committed bundles (section 4) |
| ROS adapter | `robot_navigation/event_node.py` | No (needs rclpy). Read only. |
| Nav2 parameters | `robot_navigation/parameters.py`, `config/nav2_initial.yaml`, `config/mppi_tuned.json` | Tests yes; Nav2 no |
| Match runner and gates | `simulation/coppeliasim/runtime/event_match.py`, `event_benchmark.py`, `match_benchmark.py` | No (Johnny) |

State machine (`TradingPost.tick`): `GO_TO_POST` (Nav2 to the staging pose; global path Dubins `DockApproach` in sim,
local MPPI reversible; `staging_goal_checker`) -> `STAGE_STOP` (tag capture corridor) -> `DOCK` (direct
cubic-curvature servo at 0.08 m/s to 0.03–0.07 m from the back wall; `REALIGN` back to staging if lateral/yaw is
too large) -> `BEEP` (0.5 s, two wheels inside throughout) -> `UNDOCK` (straight reverse at 0.08 m/s to the
cutoff) -> `UNDOCK_STOP` -> `DEPART_TURN` (forward quarter turn) -> `DEPART_STOP` -> `DEPART_PULL` (0.70 m at
0.20 m/s) -> `DEPART_ALIGN` -> `DEPART_CLEAR_STOP` -> next post or `EXIT` (geofence off, nearest boundary, one wheel
across). An occupied post -> `REORDER` (moved to the end), or if it is the last one, `ATTEMPTED`. Order = the
cheapest of 24 permutations by **geometric** cost (`plan_posts`).

History (details in `docs/SHARED_NOTES.md`, search "Trader"):
- def913a/608cd11 fixed post_1 docking restarts.
- 5236204 (staging goals 0.25 m further out) was **rejected**: it failed both seeds.
- 0940e8d added the Dubins staging planner.
- 64b3e0d added `replay_trader_leg.py`.
- 37f49ff split `events.py`.
- 2026-12-03: both seeds re-run, with exported leg bundles (S1 below).

## 4. Your setup on macOS (S0)

```bash
git clone https://github.com/Johnny-Qiu/ETE-4851-Project && cd ETE-4851-Project
git config user.name "<you>"; git config user.email "<you>"
git fetch origin && git switch -c sim/trader origin/sim/dev && git push -u origin sim/trader
python3 -m venv .venv && source .venv/bin/activate      # Python 3.12+ (Johnny's runtime is 3.14)
pip install pytest pyyaml pillow
export PYTHONPATH="$PWD/ros2_ws/src/robot_navigation:$PWD/ros2_ws/src/robot_description"
python3 -m pytest -q ros2_ws/src/robot_navigation/test          # whole package; ROS-only tests skip themselves
```

Measured on Johnny's machine with plain Python and no ROS, 2026-12-03: every test file passes or skips. The
ROS-only files that skip are `test_bridge_stream`, `test_event_lifecycle` and `test_simulation_referee`.
Trader-relevant files that run: `test_trader_departure` (3), `test_calibration_events` (24, includes `Plant` +
`TradingPost` docking), `test_simulation_fixtures` (8), `test_match_benchmark` (4), `test_live_configuration` (5).
If yours differ, fix the environment first (section 7 if you can't).

Recorded legs you can replay offline (committed, ~0.3 MB each, gzip):
`simulation/coppeliasim/reports/trader_legs/dubins_20261203_seed{01,02}_{post_1,post_4}/`
```bash
python3 simulation/coppeliasim/runtime/replay_trader_leg.py simulation/coppeliasim/reports/trader_legs/dubins_20261203_seed01_post_4 --post post_4
```
Each bundle is the full `result.json` plus `trace.json.gz` cropped to the previous trade -> target trade ±5 s.
The trace holds `samples` (truth pose `t,x,y,yaw,v,w`), `plans` (Nav2 global paths) and `nav_commands` (MPPI
`vx`, ...). Times are ROS seconds; subtract `result.json` `referee.referee_start_s` to get match time. The bundles
were verified to replay identically to the full traces. Write your own analysis scripts against these (new
Trader-only files).

## 5. Getting simulator runs: the SIM REQUEST loop

You write code and offline tests. Johnny runs the simulator and pushes the results back to your branch.
1. Push a commit whose offline tests pass.
2. Add a row under **Open** in `docs/TASKS.md`, owner **Johnny**, then commit and push:
   `| Johnny | SIM REQUEST Trader <short name> | sim/trader <commit hash>; command: event_benchmark.py --roles trader --n 2 --seed 20261201 [--tuning-file ros2_ws/src/robot_navigation/config/mppi_trader.json]; compare against: <report>; export legs: post_4 (and any failing leg); expected: <what should change> |`
3. Keep working on offline tasks. Don't wait idle, and don't send more than one request per candidate.
4. Johnny runs it in AGV-Lyrical and pushes to `sim/trader`:
   - `simulation/coppeliasim/reports/trader_<name>_<date>.json` (benchmark `result.json`)
   - leg bundles under `reports/trader_legs/<name>_<date>_seedNN_<post>/`
   - a "Sim result" line in your request row (pass/fail per seed, route reverse by leg)
   He may batch several requests in one run session.
5. At the start of every session, `git pull origin sim/trader` (Johnny may have pushed results) and check your
   request rows. Analyse the results offline and decide the next step.

Johnny's side, for reference: isolated build at `/opt/agv-lyrical/trader`, worktree with `GIT_DIR`/`GIT_WORK_TREE`
exported. Each full Trader match is ~5 sim minutes; two seeds take ~12 min wall time.

## 6. Acceptance gates (never relax them; never rerun until green)

Computed by `event_match.py` from truth poses, with limits from `trader_departure.departure_policy`. You'll see them
in Johnny's reports and can recompute most offline with `simulation_fixtures.undock_travel`.

| Gate | Requirement | Result field |
|---|---|---|
| Trades | 4 valid trades (two wheels inside through the beep), then exit with one wheel across the boundary | `score.valid_trades`, `outcome` |
| Contacts | zero collision steps | `collision_steps` |
| Bounds | no premature exit / out of bounds | `out_of_bounds` |
| Departure | reverse + turn + pull within the **0.85 m** physical bound at each post | `undock_checks[*]`, `undock_passed` |
| Route reverse | additional reverse driving to the next staging pose **≤ 1.60 m** per leg | `undock_checks[*].additional_route_reverse_m`, `route_reverse_passed` |
| Staging zone | moving reverse > 0.03 m/s only within **1.10 m** of the next staging pose (or the exit) | `additional_route_reverse_max_target_distance_m` |
| Docking | zero `REALIGN` restarts | `transitions`, replay `docking_restarts` |
| Timing | sensor/command delivery and RTF ≈ 1 | `timing_passed`, `delivery_passed` |

A fix must clear a gate **with margin across seeds**. Passing once by millimetres is not a fix.

Workflow:
- **Start of session:** `git fetch origin`, `git merge origin/sim/dev` (project updates), `git pull origin sim/trader`
  (Johnny's sim results). Read this file, the newest "Trader handoff" at the end of `docs/SHARED_NOTES.md` (search
  from the bottom; don't read the whole file), and your rows in `docs/TASKS.md`.
- **Save rule:** commit and push after every step that passes its tests or produces a result.
- **Stopping, for any reason including credits:** append to the end of `docs/SHARED_NOTES.md`:
  ```
  ## YYYY-MM-DD — Trader handoff (S<n>)
  - Done: <what, commits>
  - Offline results: <tests, analysis numbers>
  - Sim requests: <open / returned, with result>
  - Half-done / next step: <exact next action>
  - Commands: <exact lines>
  - Uncommitted files: none (or list)   Unpushed commits: none (or hashes)
  - Needs Johnny: none (or the section 7 item)
  ```
  Then update your TASKS.md row, tick section 8, and push.
- **Integration is Johnny's.** Never merge into `sim/dev`, `sim/event3`, `johnny/dev` or `main`; never force-push.
  At a milestone:
  - With the GitHub CLI: `gh pr create --base sim/dev --head sim/trader`.
  - Without it: commit the PR text as `docs/trader_milestone_<A|B>.md` and mark your row
    **READY FOR JOHNNY: Milestone A (commit <hash>)**. Johnny opens
    `https://github.com/Johnny-Qiu/ETE-4851-Project/compare/sim/dev...sim/trader`.
  - The PR text contains: summary, gate table per seed versus the previous baseline, shared-file changes and why,
    real-car transfer risks.
  - Review comments come back in the PR (`gh pr view --comments`) or as notes in TASKS/SHARED_NOTES. They come
    first next session.
- **No GitHub plugin needed:** everything is plain `git` (and optionally `gh`). If `git push` fails:
  - Auth: the human signs in once (`git push` by hand, or `gh auth login`).
  - Sandbox/network: the human approves or allows network.
  - Non-fast-forward: `git pull origin sim/trader`, then push again; never force-push.
  - Never end a session with unpushed commits without listing them in the handoff.

## 7. When to contact Johnny (otherwise don't)

1. A gate can't be met without changing it, or a rule in `STRATEGY.md` looks wrong.
2. You need a behaviour change in a file you don't own or a shared file (section 10).
3. A real-car measurement is needed: add a **Waiting on Johnny** row in TASKS.md and continue with something else.
4. A session's exit check still fails after two full sessions plus two sim rounds: write up the options and stop
   that line.
5. A milestone is ready (section 6).
6. You want to make a new controller or strategy the default (section 9).
7. A SIM REQUEST has been open for more than 3 days.

## 8. Sessions

### [ ] S0 — Setup and offline baseline (no logic changes)
Setup per section 4. Claim your TASKS row. Full test suite green on the Mac. Replay all four committed leg bundles
and reproduce the numbers in S1. Read `trader.py`, `trader_departure.py`, `calibration.py` and
`simulation_fixtures.py` end to end. **Exit:** tests green; the four replays match S1; a handoff is written.

### [ ] S1 — Close the post_4 route-reverse gate (Milestone A)
**Status at handoff (2026-12-03, source 64b3e0d, oracle tags + truth localization, grass; Johnny's run
`/opt/agv-lyrical/runs/trader_dubins_full.3mXmZF`; report `reports/trader_dubins_staging_acceptance_20261203.json`).**
Order in both seeds: post_3 -> post_1 -> post_2 -> post_4 -> exit.

| Seed run | Result | Time | Trades / contacts / restarts | Departures (≤0.85) | Route reverse by leg (≤1.60): ->post_1 / ->post_2 / **->post_4** / ->exit |
|---|---|---|---|---|---|
| trader_01 | **FAIL** | 308.14 s | 4 / 0 / 0 | 0.796–0.797 m | 0.241 / 0.150 / **1.605** / 0 |
| trader_02 | PASS | 271.16 s | 4 / 0 / 0 | 0.794–0.799 m | 0.193 / 0.262 / 0.196 / 0 |

Previous controller (Reeds-Shepp staging): seed 1 post_4 1.824 m. The post_1 fix holds.

The post_4 leg replay (bundles above) pinpoints it:

| post_2 -> post_4 | Global plan reverse at entry | MPPI reverse-command runs | Route start -> capture | Heading ≤4 m from staging (staging yaw ≈ +0.785) | Plans |
|---|---|---|---|---|---|
| seed 1 (fail) | **0.000 m** | **18** | 57.2 s | **−1.794** rad, 0.99 m/s | 15 |
| seed 2 (pass) | 0.000 m | 2 | 22.6 s | −1.295 rad, 1.00 m/s | 13 |

So the Dubins global path has no reverse. The reverse comes from **MPPI shunting near staging**, when the car
arrives at full speed with a heading far from the staging yaw. That is an **arrival-geometry problem the Trader core
can shape**. Work in this order:
1. Offline analysis (new script, e.g. `simulation/coppeliasim/runtime/trader_leg_analysis.py`): from the bundles, plot
   or tabulate pose, heading error to staging yaw, distance to staging, MPPI `vx` and plan changes over time for
   both seeds. Find where each reverse run starts and what the plan looked like then.
2. Candidate A (core logic, fully testable on Mac): in `GO_TO_POST`, send a **pre-staging waypoint** before the staging
   goal. It is a pose on the staging axis further out (e.g. 1.5–2.5 m beyond the staging pose along `outward`, heading
   = staging yaw), with a speed limit for the final segment. Switch to the real staging goal once inside a capture
   radius with heading error below a threshold. All numbers are named parameters with the reason written next to
   them. Unit-test the state transitions and that `REORDER`/`ATTEMPTED`/occupied-post logic is unchanged.
3. Candidate B (tuning, needs sim): a Trader-only `config/mppi_trader.json` (copy `mppi_tuned.json`'s shape) that
   adds forward preference. The critic list today is `ConstraintCritic, CostCritic, GoalCritic, GoalAngleCritic,
   PathAlignCritic, PathFollowCritic, PathAngleCritic`, with no `PreferForwardCritic`. Check offline that
   `parameters.apply_tuning` accepts it (`test_live_configuration.py` pattern). If it doesn't, that's a section 10
   shared-file change.
4. One SIM REQUEST per candidate (A first). Compare against the table above.
5. Don't move staging goals out (5236204 was rejected). Don't change the 1.60 m gate.

**Exit:** Johnny's two-seed run passes every gate. post_4 route reverse well under 1.60 m in both seeds. Post_1 still
0 restarts. **Milestone A: PR into `sim/dev`.**

### [ ] S2 — Offline closed-loop harness for docking and departure
Build a pure-Python harness (new file, e.g. `robot_navigation/trader_offline.py`, plus `test/test_trader_offline.py`):
`calibration.Plant` (grass and pavement profiles) driven by `TradingPost.tick` for the **direct-velocity states**:
`STAGE_STOP`, `DOCK`, `BEEP`, `UNDOCK`, `DEPART_*`. Use synthetic tag observations computed from the post geometry
(`back_wall_distance_m`, `lateral_m`, `yaw_error_rad`, `lidar_clear`) at 30 Hz, and 25 Hz feedback.
Replace `GO_TO_POST` by placing the car at the staging pose with perturbations. Score every case with
`simulation_fixtures.undock_travel` / `docking_restarts` and the section 6 thresholds. Cover:
- lateral ±0.15 m, yaw ±0.18 rad and arrival speed 0–0.23 m/s at staging
- both drift signs
- next destination = each other post, and the exit
- tag dropouts of 0.1–0.5 s
This reproduces the 12 native probe cases in `reports/controlled_departure_native.json` offline and extends them
(Monte Carlo, fixed seed). **Exit:** harness committed; known-good cases pass; every failing case listed with its
inputs. Fix core bugs found, each with a unit test. Send a SIM REQUEST only for fixes that change sim behaviour.

### [ ] S3 — Core logic edge cases
Unit tests (and fixes) for:
- occupied next post -> `REORDER`; blocked > 5 s -> reorder
- last post occupied -> approach to 0.3 m, beep, `ATTEMPTED`, never credited
- explicit `time_limit`/`missed_penalty` skip logic
- a tag lost during `DOCK` -> `DOCK_WAIT_PERCEPTION`
- wheels leaving the pocket mid-beep -> `TRADE_INVALID`
- exit credited only when one wheel crosses the boundary
- a start pose anywhere on the field
- never revisiting a credited post
**Exit:** every listed behaviour covered by a test; bugs fixed; one SIM REQUEST if behaviour changed.

### [ ] S4 — Stretch: randomized field generator and opponents (code on Mac, runs by Johnny)
- Trader-only scenario generator (new `simulation/coppeliasim/runtime/trader_field.py`, own RNG, independent of
  `match_benchmark.scenarios()`: that shares one RNG with Event 3, so their changes would shift your seeds).
  - 3–8 cinder blocks (0.203 x 0.406 m footprint, 0.203 m tall).
  - Never in a post pocket, within the robot footprint of a staging pose, on a post-to-exit line, or within 0.5 m of
    the start.
  - Output scenario JSON. Pure-Python validity tests (no overlaps, constraints hold, deterministic per seed).
- Two scripted opponents. `simulation/coppeliasim/lua/opponent.lua` today is one kinematic waypoint follower that
  doesn't dock. Write a Trader opponent (new Lua file, or an extension behind a scenario flag so Event 3 behaviour is
  unchanged): each opponent follows its own post order at 0.6–1.2 m/s, docks and pauses at posts. At least one seed
  has an opponent occupying our next post, and one has an opponent crossing our path head-on. You can't run Lua: keep
  it small, mirror the existing file's API exactly, and add a Python reference of the same waypoint/pause schedule
  with tests.
- SIM REQUEST: Johnny wires the scenario into the scene and runs the **unchanged** Trader on 10 seeds as the failure
  baseline. **Exit:** generator + opponent + tests committed; the baseline failure list returned.

### [ ] S5 — Stretch: avoidance logic
- Blocks reach the robot only through LiDAR -> costmap (Johnny's sim). Never pass oracle block positions to the
  core. State in reports that the LiDAR can't see objects lower than ~7 in; blocks are 8 in, which is marginal.
- Opponents only through `Observation.tracks`.
- Pure-Python **track prediction** (constant velocity 1–2 s ahead) and **yield rule**: if a track's predicted path
  crosses ours within 1.5 s, lower the speed limit or wait (a new `Decision`), but don't race it. Both go in Trader
  files with unit tests.
- If a predicted-obstacle costmap layer is needed: write the prediction as pure Python (tested) and a thin ROS
  wrapper node marked "untested on Mac". Johnny tests the wrapper.
- SIM REQUEST on the S4 seeds. **Exit:** zero contacts on all S4 seeds, no S1–S3 regression.

### [ ] S6 — Stretch: route optimization
- Make `plan_posts` take an injectable cost function. Default = current geometry. Add a provider interface for Nav2
  path costs (`ComputePathToPose` / `ComputePathThroughPoses` on the live costmap, plus measured dock/undock time).
  Unit-test it with fake cost tables. Johnny implements/tests the ROS client side, or you write it as a thin wrapper
  marked untested.
- Re-rank when a post becomes occupied, a path is blocked > 5 s, or cost changes > 20 %. Never revisit a credited
  post or skip one silently (tests).
- Per-leg cruise/approach speed limits as named parameters (Trader config).
- SIM REQUEST. **Exit:** median time improves versus S5 with no new gate failures.

### [ ] S7 — Stretch acceptance (Milestone B)
SIM REQUEST for ≥ 10 randomized seeds versus the Milestone A baseline:
- zero contacts (blocks, posts, robots) and zero out of bounds
- all valid trades credited
- 0.85 m / 1.60 m gates pass
- median and worst total time
Every failed seed is reported with its leg bundle. **Milestone B: PR into `sim/dev`.**

## 9. Freedom to change the controller or strategy

You may replace any part of the Trader approach (approach shaping, docking servo, departure manoeuvre, order
strategy, Trader-only tuning) if it is **tested and better**:
- Offline first: unit tests, plus S2 harness cases where they apply. Then a SIM REQUEST A/B on the same seeds as the
  current baseline. Report both, including where the new one loses.
- Keep the old behaviour selectable (parameter/config) until Johnny accepts the new one in a PR.
- Explain the real-car transfer:
  - The DriveModel floors throttle at 15 %, so 0.08 m/s may physically be ~0.22 m/s on grass (unmeasured).
  - J6 is 0.21 s.
  - No in-place rotation.
  - Rear steering tightens turns, but MPPI models only the equivalent radius.

## 10. Ownership

- **May edit:** `trader.py`, `trader_departure.py`, Trader tests, new Trader-only files (analysis scripts,
  `trader_offline.py`, `trader_field.py`, a Trader opponent script, `config/mppi_trader.json`, prediction/yield
  modules), `runtime/trader_*`, `event_trader.json`, `replay_trader_leg.py`, `export_trader_leg.py`,
  `TRADER_DEPARTURE.md`, this file, your TASKS rows (including SIM REQUEST rows owned by Johnny that you create).
- **Do not edit:**
  - `evader.py`, `hunter.py`, Evader/Hunter scenarios/reports
  - Event 2 race/lane files
  - `robot_perception`, `robot_hardware`, `robot_bringup`, `johnny/`, `firmware/`
  - `config/mppi_tuned.json`, `nav2_*.yaml`, `robot_geometry.json`, `INTERFACES.md`
- **Shared, only when unavoidable:** `event_common.py`, `event_node.py`, `parameters.py`, `event_match.py`,
  `event_benchmark.py`, `match_benchmark.py`, `simulation_fixtures.py`, `calibration.py`, launch files,
  `opponent.lua`. Rules:
  - one small commit each
  - other roles' behaviour unchanged (full test suite green)
  - flag it in the SIM REQUEST, because Johnny must re-run Event 3 too
  - explain it in SHARED_NOTES and the PR
- Never delete files without asking Johnny. Sim results are sim results: never claim real-car performance.
