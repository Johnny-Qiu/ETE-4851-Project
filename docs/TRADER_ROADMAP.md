# Event 4 Trading Post ("Trader") — simulation roadmap and working agreement

Owner: teammate #3 (Codex), branch `sim/trader`. Project lead and integrator: **Johnny**.
Written 2026-12-03 by Claude Code at handoff from Johnny's Codex. This file is the standing plan for several sessions.
Read it at the start of **every** session. Work the first unchecked session in section 8, tick it (`[x]` + commit
hash + one-line result) when its exit check passes, and keep going. **Do not stop to report to Johnny after a
session**: the "Trader handoff" note (section 6) plus this file are the report. Contact him only for the cases in
section 7.

---

## 1. Project context (what you need, nothing more)

- Course ETE-4851, one autonomous ground vehicle, four events. Johnny leads and integrates. Ownership right now:
  - Event 2 hill speed race: teammate #2 (their own Codex), `johnny/race`, `race*.py`.
  - Event 3 Evader + Hunter: Johnny (Claude Code / his Codex), branch `sim/event3`.
  - **Event 4 Trading Post: you**, branch `sim/trader`.
  - Real car (Pi 5 + STM32, `johnny/`, `robot_hardware`, `robot_bringup`, `robot_perception`): Johnny + Claude Code.
- Car: 4-wheel dual Ackermann (front and rear steering). Nav2 MPPI uses the built-in Ackermann model with the
  opposite-phase **equivalent minimum radius 0.3965098 m**, no crab. Speed caps 1.51 m/s grass / 1.67 m/s pavement.
  Steering rate limit J6 = 0.21 s (measured). Feedback/IMU 25 Hz, LiDAR 10 Hz, cameras 30 Hz, commands 25 Hz.
- All robot numbers come only from `johnny/config/robot_geometry.json` and `lidar_mount.json`. A `null` there is
  unmeasured: keep it as a named parameter and say so; never guess one silently.
- Runtime: ROS 2 Lyrical + Nav2 1.5.2 in WSL2 distro **AGV-Lyrical** (Ubuntu 26.04, Python 3.14). CoppeliaSim Edu on
  Windows, dedicated port **23010**, driven through `native_pacer.py`. Never touch any other WSL distro (Johnny's
  machine also has AGV-Nav2, a protected Jazzy fallback).
- Field: ±15.24 m square (`BOUND`), map frame origin at centre. Four posts at (±7.76, ±7.76), each opening facing
  outward along the diagonal; pocket 0.4064 m wide x 0.2032 m deep; staging pose ~0.8 m outside the opening facing
  in. Exact values: `ros2_ws/src/robot_navigation/config/event_posts.json` (from STL, tag colours unassigned).

## 2. Event 4 rules and what is still unknown

From `docs/STRATEGY.md` section 2 (read it):
- Start at an assigned base. Visit all four posts. A trade = **at least two wheels inside the post's block edges, then
  the beep**. Finish when **one wheel breaks the outer boundary plane** while exiting.
- Score = elapsed time + unvisited posts x penalty. Heat 2 has **three robots** on the field.
- **Pending from organizers, do not invent**: base location, missed-post penalty, heat time limit (originally 3 min),
  tag family/size/colour assignment, blocked-post rules. The core supports explicit `time_limit` / `missed_penalty`
  but defaults to `None`; leave them unset unless Johnny gives values.
- A beep at an occupied post is an **attempt**, never a trade.

## 3. Current Trader software (as of `sim/dev` 9aeb2ab: 64b3e0d + events split)

| Piece | File | Notes |
|---|---|---|
| Strategy core (state machine) | `ros2_ws/src/robot_navigation/robot_navigation/trader.py` (`TradingPost`, `plan_posts`, `nearest_exit`) | ROS-free; `events.py` only re-exports it. Unit-test it directly. |
| Departure policy | `robot_navigation/trader_departure.py` | Derives 0.80 m reverse target, 0.85 m departure bound, 1.60 m route allowance, staging reverse zone from geometry. |
| Shared types/geometry | `robot_navigation/event_common.py` | `Track`, `Observation`, `Decision`, `corners`, `exterior_gap`, `inside`, `wrap`. **Shared with Event 3.** |
| ROS adapter | `robot_navigation/event_node.py` | Observations -> Nav2 goals / direct velocity; single `/cmd_vel` publisher at 25 Hz; planner selector (Trader only, sim only). Shared. |
| Nav2 params for events | `robot_navigation/parameters.py` `event_parameters(trader_staging=...)` | Adds `DockApproach` planner = GridBased with `motion_model_for_search: DUBIN` for Trader staging goals. |
| Sim inputs | `sim_game_inputs.py`, `simulation_fixtures.py` | Oracle tags (geometry gated by the real front scan), tracks, referee. |
| Match runner / gates | `simulation/coppeliasim/runtime/event_match.py`, `event_benchmark.py`, `match_benchmark.py` | Shared. Gates computed in `event_match.py` (section 5). |
| Leg replay | `simulation/coppeliasim/runtime/replay_trader_leg.py` | Reproduces one leg from a saved full-match trace (Nav2 plans + commands + poses). |
| Scenarios | `runtime/event_trader.json`, `trader_seed1_post1_approach.json`, `trader_seed1_post4_approach.json` | |
| Docs | `ros2_ws/src/robot_navigation/EVENTS.md`, `simulation/coppeliasim/TRADER_DEPARTURE.md` | |

State machine (`TradingPost.tick`): `GO_TO_POST` (Nav2 to staging, `staging_goal_checker`, stopped)
-> `STAGE_STOP` (capture corridor on the tag) -> `DOCK` (direct cubic-curvature servo at 0.08 m/s to 0.03–0.07 m
from the back wall; `REALIGN` back to staging if lateral/yaw too large) -> `BEEP` (0.5 s, two wheels inside throughout)
-> `UNDOCK` (straight reverse 0.08 m/s to cutoff) -> `UNDOCK_STOP` -> `DEPART_TURN` (forward quarter turn) ->
`DEPART_STOP` -> `DEPART_PULL` (0.70 m at 0.20 m/s) -> `DEPART_ALIGN` -> `DEPART_CLEAR_STOP` -> next post or `EXIT`
(geofence off, nearest boundary, one wheel across). Occupied post -> `REORDER` (move to end) or, if last, `ATTEMPTED`.
Order: all 24 permutations by geometric cost (`plan_posts`), not Nav2 path cost.

History worth knowing (details in `docs/SHARED_NOTES.md`, search "Trader"): def913a/608cd11 fixed post_1 docking
restarts; 5236204 (staging 0.25 m further out) was **rejected**, failing both seeds; 0940e8d added the Dubins
staging planner; 64b3e0d added `replay_trader_leg.py`, which reproduced seed 1's 1.8236 m post_4 route reverse exactly.

## 4. Environment setup on your machine (S0)

1. `git clone https://github.com/Johnny-Qiu/ETE-4851-Project`, `git switch -c sim/trader origin/sim/dev`, push.
   Set a local `git config user.name/user.email` (yours).
2. AGV-Lyrical: follow `simulation/coppeliasim/runtime/README.md` and `install_lyrical.sh`. Exact versions in
   `runtime/versions.py`. Then `bash simulation/coppeliasim/runtime/build.sh`.
3. CoppeliaSim Edu (version per `versions.py`) on Windows, headless, port 23010:
   `coppeliaSim.exe -h -GzmqRemoteApi.rpcPort=23010 -GwsRemoteApi.port=23060`.
   Native Windows Python with `simulation/coppeliasim/requirements.txt`, then
   `python simulation/coppeliasim/runtime/native_pacer.py --port 23010`. Stop the pacer when idle.
4. `--sim-host` = **your Windows LAN IP** (the WSL gateway address timed out on Johnny's machine). Open no firewall
   ports beyond what the README says.
5. Per-session build + tests in AGV-Lyrical, repo root:
   ```bash
   source /opt/agv-lyrical/environment.bash
   (cd ros2_ws && colcon --log-base /opt/agv-lyrical/colcon-log build --build-base /opt/agv-lyrical/build \
     --install-base /opt/agv-lyrical/install --packages-up-to robot_navigation --symlink-install)
   source /opt/agv-lyrical/install/setup.bash
   python3 -m pytest -q ros2_ws/src/robot_navigation/test          # full package: must stay green
   ```
6. Two-seed match (fresh output dir **every** run, never reuse):
   ```bash
   python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host <LAN_IP> --roles trader --n 2 \
     --seed 20261201 --output "$(mktemp -d /opt/agv-lyrical/runs/trader_<label>.XXXXXX)"
   ```
   One match at a time per simulator. Each full Trader match is ~4.5–5 sim minutes.

Pitfalls seen on Johnny's machine:
- Run `wsl.exe` from PowerShell. Git Bash rewrites `/mnt/...` and `$VAR`.
- `event_match.py` runs `git rev-parse HEAD`. In a `git worktree`, WSL git cannot read the Windows `.git` pointer:
  export `GIT_DIR=<main>/.git/worktrees/<name>` and `GIT_WORK_TREE=<worktree>` (Linux paths).
- WSL git sees every file as modified (mode/CRLF). Commit from one side only (Windows git or WSL git, not both).
- **Seeds are shared across roles.** `match_benchmark.scenarios()` draws Evader, then Hunter, then Trader from one
  RNG. If Event 3 changes its randomization, "trader seed 20261201" changes too. Before comparing, check that
  `scenarios.json` start poses match the baseline's. If they don't, say so and re-baseline. Never compare across
  different start poses. S4 adds a Trader-only generator to remove this coupling.

## 5. Acceptance gates (never relax, never rerun-until-green)

Computed by `event_match.py` from truth poses. Values derive from `trader_departure.departure_policy`.

| Gate | Requirement | Result field |
|---|---|---|
| Trades | 4 valid trades (two wheels inside through the beep), then exit by one wheel across the boundary | `score.valid_trades`, `outcome` |
| Contacts | zero collision steps with posts/robots/objects | `collision_steps` |
| Bounds | no premature exit / out of bounds | `out_of_bounds` |
| Departure | reverse + turn + pull per post within **0.85 m** physical path bound | `undock_checks[*]`, `undock_passed`, `maximum_departure_reverse_m` |
| Route reverse | additional reverse while driving to the next staging pose **≤ 1.60 m** per leg | `undock_checks[*].additional_route_reverse_m`, `route_reverse_passed` |
| Staging zone | moving reverse > 0.03 m/s only within **1.10 m** of the next staging pose (or exit) | `additional_route_reverse_max_target_distance_m` |
| Docking | zero `REALIGN` restarts (target; report every restart) | `transitions` |
| Timing | sensor rates and arrival p95 (wheel/IMU 80 ms, LiDAR 150 ms, cameras 70 ms, commands 80 ms), RTF ≈ 1 | `timing_passed`, `delivery_passed`, `real_time_factor` |

Report every run, passing or failing, with its run directory. Keep failing traces. A run that fails because of the
environment (timing, sensor queue overflow) is reported as such, the cause is fixed, and the run is repeated. It is
never just rerun until it passes.

## 6. Workflow: branches, commits, handoff, integration

- **Start of session:** `git fetch origin && git merge origin/sim/dev` into `sim/trader`. Read this file, the newest
  "Trader handoff" in `docs/SHARED_NOTES.md` (search from the bottom, do not read the whole file), your TASKS.md row.
- **Save rule:** commit + push after every passing step. Small commits, message says what and why.
- **Reports:** commit summaries (`result.json` of the benchmark, not `trace.json`) under
  `simulation/coppeliasim/reports/trader_<topic>_<yyyymmdd>.json`. Raw run dirs stay in `/opt/agv-lyrical/runs/`.
  Record their path in the handoff.
- **Stopping, for any reason incl. usage limits:** append to the end of `docs/SHARED_NOTES.md`:
  ```
  ## YYYY-MM-DD — Trader handoff (S<n>)
  - Done: <what, commits>
  - Measured: <per seed: trades, time, max departure, route reverse per post vs 1.60, restarts, contacts, timing>
  - Half-done / next step: <exact next action>
  - Commands: <exact build/test/run lines used>
  - Known failures + run dirs: <...>
  - Uncommitted files: none (or list)
  - Needs Johnny: none (or the section 7 item)
  ```
  Update your TASKS.md row (`In progress` notes), tick section 8, push.
- **Integration is Johnny's.** You never merge into `sim/dev`, `johnny/dev` or `main`, and never force-push shared
  branches. At each milestone, open a PR `sim/trader` -> `sim/dev` that contains:
  summary, gate table per seed versus the previous baseline, run dirs, list of shared-file changes with why, and
  real-car transfer risks. Johnny reviews, integrates with Event 3/race, and merges. Keep working on the next session
  while the PR waits. If he asks for changes, they come first.
- **Without a GitHub plugin/connector:** all of the above is plain `git` in the terminal. Only the PR step differs:
  1. If the GitHub CLI is installed and logged in (`gh auth status`):
     `gh pr create --base sim/dev --head sim/trader --title "Trader Milestone A: ..." --body-file <file>`.
     To read review comments: `gh pr view --comments`.
  2. Otherwise: push, write the PR text to `docs/trader_milestone_<A|B>.md` (commit + push), and add
     **"READY FOR JOHNNY: Milestone A (commit <hash>)"** to your TASKS.md row and the handoff. Johnny opens the PR from
     `https://github.com/Johnny-Qiu/ETE-4851-Project/compare/sim/dev...sim/trader` or reviews
     `git diff origin/sim/dev...origin/sim/trader` directly. His review comes back as notes in `docs/TASKS.md` or
     SHARED_NOTES. Check both at the start of each session.
- **If `git push` fails:** for an auth error, the human runs `git push` once to sign in (Git Credential Manager), or
  uses `gh auth login`. For a network/sandbox error, the human approves the command or allows network for the
  session. For a rejected (non-fast-forward) push, `git fetch && git merge origin/sim/trader` and push again; never
  force-push. Never stop with unpushed commits without saying so in the handoff (`Unpushed: <hashes>`).

## 7. When to contact Johnny (otherwise don't)

1. A gate cannot be met without changing the gate, or a rule in `STRATEGY.md` looks wrong.
2. A change is needed in a file you don't own, or a shared file, that would change Evader/Hunter/race behaviour.
3. A real-car measurement is needed (`null` geometry, low-speed behaviour): add a **Waiting on Johnny** row in
   TASKS.md with the task it unblocks, and continue with something else.
4. A session's exit check still fails after two full sessions: write up the options with evidence, stop that line.
5. A milestone PR is ready (section 6).
6. You want to replace the controller or strategy (section 9), before merging it as the default.

## 8. Sessions

### [ ] S0 — Environment and baseline reproduction (no code changes)
Setup per section 4. Full test suite green. One two-seed benchmark.
**Exit:** both seeds complete; per-seed numbers within run-to-run noise of the latest two-seed result in S1 below.
Compare trades, time used (±10 s), departure, route reverse per post, contacts. If they differ, record it before
touching code. Check RTF/timing first: a slower machine changes Nav2 behaviour.

### [ ] S1 — Close the post-4 route-reverse gate (Milestone A)
**Status at handoff (2026-12-03, source 64b3e0d, Dubins staging planner, oracle + truth localization, grass):**
report `simulation/coppeliasim/reports/trader_dubins_staging_acceptance_20261203.json`, raw runs on Johnny's
machine `/opt/agv-lyrical/runs/trader_dubins_full.3mXmZF`. Post order in both seeds: post_3 -> post_1 -> post_2 -> post_4 -> exit.

| Seed run | Result | Time | Trades | Contacts | Restarts | Departures (≤0.85) | Route reverse by leg (≤1.60): ->post_1 / ->post_2 / **->post_4** / ->exit |
|---|---|---|---|---|---|---|---|
| trader_01 | **FAIL** (route reverse) | 308.14 s | 4 | 0 | 0 | 0.796–0.797 m | 0.241 / 0.150 / **1.605** / 0.000 |
| trader_02 | PASS | 271.16 s | 4 | 0 | 0 | 0.794–0.799 m | 0.193 / 0.262 / 0.196 / 0.000 |

Previous baseline (def913a/608cd11 controller, Reeds-Shepp staging): seed 1 post_4 leg **1.824 m** (291.72 s), seed 2
passed (271.06 s). So the Dubins staging planner cut seed 1's post_4 reverse from 1.824 to 1.605 m, still **5 mm
over the limit**. Seed 1 got 16 s slower. The post_1 fix holds (0 restarts, 0.24/0.19 m approach reverse). The staging
reverse zone held (max 0.42 m from staging versus the 1.10 m limit). No Nav2 BackUp recovery ran. Seed 1's log shows two
controller "Failed to make progress" aborts (error 105). Whether they fall in the post_2 -> post_4 leg is not yet
established.

Where to start: the global path into post_4 is now forward-only, so the remaining reverse comes from **MPPI's
reversible local control** (and possibly from replans after the progress aborts). Suggested order:
1. `replay_trader_leg.py` on the new seed-1 trace for the post_2 -> post_4 leg. Time-stamp each reverse run against
   controller aborts and plans.
2. Candidates, one at a time, A/B on both seeds:
   - Trader-only MPPI tuning in `config/mppi_trader.json` (same shape as `mppi_tuned.json`, passed with
     `--tuning-file`). Today the critic list is `ConstraintCritic, CostCritic, GoalCritic, GoalAngleCritic,
     PathAlignCritic, PathFollowCritic, PathAngleCritic`, with **no `PreferForwardCritic`**. Try adding it or using
     `PathAngleCritic` forward-preference `mode`, keeping `vx_min` negative so local corrections remain possible.
     Check that `parameters.apply_tuning` can add a critic. If not, that is a shared-file change.
   - Progress-checker (`SimpleProgressChecker`, defaults) tolerances for Trader legs.
   - The departure pullout ending heading toward the next staging pose so MPPI does not need to back up.
   - Approaching post_4 from a wider arc.
3. Do not move staging goals further out (5236204 was rejected for that). Do not shrink the 1.60 m gate.
A 5 mm margin is noise-level: the fix must clear it with margin across S2 seeds, not just pass once.
**Exit:** both seeds pass every gate in section 5. Post_1 still credited with 0 restarts. Report committed as
`reports/trader_two_seed_acceptance_<date>.json`. **Milestone A: PR into `sim/dev`.**

### [ ] S2 — Repeatability on more start poses
Same code. `--n 4 --seed 20261201`, then `--n 2` with seeds 20261202 and 20261203 (check `scenarios.json` start
poses differ). Report the pass rate, time used (median/worst), max departure, and max route reverse per post. For any
failure, reproduce the leg with `replay_trader_leg.py`, fix it, add a unit/replay regression, then rerun **all** S2 runs.
**Exit:** all runs pass. Report committed.

### [ ] S3 — Real inputs instead of oracle (one at a time, each its own commit + two-seed run)
Today every run is `perception_mode=oracle`, oracle tags gated by the front scan, and truth localization.
1. **Tracker for robot tracks:** `event_match.py --perception-mode tracker` exists. Add a pass-through flag to
   `event_benchmark.py` (a shared-file change: default unchanged).
2. **Tags from the camera:** route sim camera images through the real tag detector, if `robot_perception` has one.
   You may not edit `robot_perception`. If it is missing or not good enough, add an Open TASKS row for Claude with the
   exact interface you need (the `tags` fields in `EVENTS.md`), and continue with (3).
3. **Localization:** EKF/odometry instead of truth pose, if the sim launch supports it (truth must never run beside
   the EKF).
**Exit:** two seeds pass all gates with each input switched on, or a written blocker per input.

### [ ] S4 — Stretch: randomized field (sim only, no avoidance changes yet)
- A Trader-only scenario generator (new file, e.g. `runtime/trader_field.py`) with its own RNG, so it doesn't depend
  on Event 3. 3–8 cinder blocks (0.203 x 0.406 m footprint, 0.203 m tall), never in a post pocket, on/within the
  robot footprint of a staging pose, on the exit line of the nearest edge to a post, or within 0.5 m of the start.
- Two scripted opponents. `lua/opponent.lua` today is one kinematic waypoint follower that doesn't dock. Extend it,
  or add a Trader opponent script, so that each opponent follows its own post order at 0.6–1.2 m/s, docks and pauses
  at posts. Require at least one seed with an opponent occupying our next post, and one with an opponent crossing our
  path head-on.
- Run the **unchanged** S1–S3 Trader on 10 seeds to get the failure baseline.
**Exit:** generator + opponent committed with tests; baseline failure list committed (failures expected).

### [ ] S5 — Stretch: avoidance
- Blocks only through LiDAR -> costmap, never oracle positions. State in the report that the LiDAR cannot see
  objects lower than ~7 in. Blocks are 8 in, which is marginal: report which blocks were actually seen.
- Opponents only from tracker observations.
- If no predicted-obstacle costmap layer exists, add one in `robot_navigation` that marks each moving track 1–2 s
  ahead.
- Yield rule: if a track's predicted path crosses ours within 1.5 s, slow down or wait; don't race it.
**Exit:** zero contacts on all S4 seeds, no S1–S3 regression.

### [ ] S6 — Stretch: route optimization
- Replace geometric `plan_posts` costs with Nav2 `ComputePathToPose` / `ComputePathThroughPoses` on the live
  costmap, plus measured dock/undock times.
- Re-rank remaining posts when a post becomes occupied, a path is blocked > 5 s, or cost changes > 20 %. Never revisit
  a credited post or skip one silently.
- Tune cruise/approach speed limits per leg in a new `config/mppi_trader.json` (never `mppi_tuned.json`).
**Exit:** median time improves versus S5 with no new gate failures.

### [ ] S7 — Stretch acceptance (Milestone B)
At least 10 randomized seeds versus the Milestone A baseline: zero contacts (blocks, posts, robots), zero out of
bounds, all valid trades credited, 0.85 m / 1.60 m gates, median and worst total time. Every failed seed reported
with its trace. **Milestone B: PR into `sim/dev`.**

## 9. Freedom to change the controller or strategy

You may replace any part of the Trader approach (docking servo, departure manoeuvre, staging planner, order
strategy, MPPI tuning for Trader) if it is **tested and better**. Conditions:
- Same gates, same seeds, A/B against the current baseline. Report both, including runs where the new approach
  loses.
- Keep the old behaviour selectable (a parameter or config file) until Johnny accepts the new one in a PR.
- Unit tests for the new logic in `trader.py`/new Trader files, plus at least one leg replay.
- Explain why it should transfer to the real car, or why it won't. Real-car constraints: the DriveModel floors
  throttle at 15 %, so a 0.08 m/s request may physically be ~0.22 m/s on grass (unmeasured). J6 is 0.21 s. There is
  no in-place rotation. Rear steering can tighten turns but MPPI models only the equivalent radius.
- Bigger changes (new planner plugin, new Nav2 layer, changing a shared file's behaviour) go in their own PR.

## 10. Ownership (strict)

- **May edit:** `trader.py`, `trader_departure.py`, Trader tests (`test_trader_*.py`, Trader cases you add),
  `runtime/trader_*` and `event_trader.json`, `TRADER_DEPARTURE.md`, this file, new Trader-only files (generators,
  opponent scripts, `config/mppi_trader.json`, a predicted-obstacle layer under `robot_navigation`).
- **Do not edit:** `evader.py`, `hunter.py`, Evader/Hunter scenarios/reports (Johnny, `sim/event3`); Event 2 race/lane
  files; `robot_perception`, `robot_hardware`, `robot_bringup`, `johnny/`, `firmware/`; `config/mppi_tuned.json`,
  `nav2_*.yaml`; `robot_geometry.json`, `INTERFACES.md` (ask Johnny).
- **Shared, only when unavoidable:** `event_common.py`, `event_node.py`, `parameters.py`, `event_match.py`,
  `event_benchmark.py`, `match_benchmark.py`, `acceptance.py`, launch files, `opponent.lua`. Use one small commit per
  change, keep other roles' behaviour unchanged (full `robot_navigation` test suite green), and explain it in
  SHARED_NOTES and the PR.
- Never delete files without asking Johnny. Sim results are sim results: never claim real-car performance.
