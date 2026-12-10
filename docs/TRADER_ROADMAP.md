# Event 4 Trading Post ("Trader") — roadmap and working agreement

**Event 4 lead: teammate #3**, working with Codex on an Apple-silicon MacBook (2022), branch `sim/trader`. You own
Event 4 end to end: strategy, Trader code, your own simulator runs, analysis and acceptance.
**Project lead and integrator: Johnny.** He merges your milestone PRs into `sim/dev` together with Event 2 and
Event 3.
Written 2026-12-03 by Claude Code for Johnny. Revised the same day after S0 stopped: it had assumed the simulator
needs a Windows PC. It now runs on the Mac (section 4B).

**2026-12-07: Johnny is developing the Trader too** (with Claude Code, on `sim/trader`), because teammate #3's
status is unknown. Teammate #3, when you're back: pull `sim/trader`, read section 8 "K1" and the newest "Trader"
note at the end of `docs/SHARED_NOTES.md`, and carry on from there. Nothing in S0–S7 was undone.

This file is the standing plan for many sessions. Read it at the start of **every** session. Work the first
unchecked session in section 8, tick it (`[x]` + commit hash + one-line result) when its exit check passes, and keep
going. **Do not stop to report to Johnny after a session**: the "Trader handoff" note (section 6) and this file are
the report. Contact him only for section 7 items.

---

## 1. Project context

- Course ETE-4851, one autonomous ground vehicle, four events. Ownership:
  - Event 2 hill speed race: teammate #2.
  - Event 3 Evader + Hunter: Johnny, branch `sim/event3`.
  - **Event 4 Trading Post: you.**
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
- Simulator stack:
  - CoppeliaSim **Edu 4.10** (Johnny's reference install), scene
    `simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt`, ZMQ remote API on port **23010** (and 23011).
  - `native_pacer.py` beside CoppeliaSim, which keeps it real time.
  - ROS 2 **Lyrical** + **Nav2 1.5.2** on **Ubuntu 26.04** (Python 3.14). Johnny runs this in WSL2; on your Mac it
    runs in a Linux VM.
  - The ROS side talks to CoppeliaSim over ZMQ (`--sim-host`). The sim scene file is loaded by path, from the
    simulator's side.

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

| Piece | File | Needs ROS/sim? |
|---|---|---|
| Strategy core (state machine, order planning) | `ros2_ws/src/robot_navigation/robot_navigation/trader.py` (`TradingPost`, `plan_posts`, `nearest_exit`) | No, pure Python |
| Departure policy (0.80 m target, 0.85 m bound, 1.60 m route allowance, 1.10 m staging zone) | `robot_navigation/trader_departure.py` | No |
| Shared types/geometry | `robot_navigation/event_common.py` | No. **Shared with Event 3: don't change behaviour** |
| Vehicle model (same law the sim's Lua runs) | `robot_navigation/calibration.py` (`profile`, `Plant`) | No |
| Audits used by the sim gates | `robot_navigation/simulation_fixtures.py` (`undock_travel`, `docking_restarts`) | No |
| Leg replay/export | `simulation/coppeliasim/runtime/replay_trader_leg.py`, `export_trader_leg.py` | No (export needs a full run directory) |
| ROS adapter | `robot_navigation/event_node.py` | ROS |
| Nav2 parameters | `robot_navigation/parameters.py`, `config/nav2_initial.yaml`, `config/mppi_tuned.json` | ROS to run |
| Match runner and gates | `simulation/coppeliasim/runtime/event_match.py`, `event_benchmark.py`, `match_benchmark.py` | ROS + sim |

State machine (`TradingPost.tick`):
1. `GO_TO_POST`: Nav2 to the staging pose. Global path is Dubins `DockApproach` in sim; local MPPI is reversible;
   uses `staging_goal_checker`.
2. `STAGE_STOP`: tag capture corridor.
3. `DOCK`: direct cubic-curvature servo at 0.08 m/s to 0.03–0.07 m from the back wall. `REALIGN` back to staging if
   lateral/yaw error is too large.
4. `BEEP`: 0.5 s, two wheels inside throughout.
5. `UNDOCK`: straight reverse at 0.08 m/s to the cutoff, then `UNDOCK_STOP`.
6. `DEPART_TURN` (forward quarter turn) -> `DEPART_STOP` -> `DEPART_PULL` (0.70 m at 0.20 m/s) -> `DEPART_ALIGN` ->
   `DEPART_CLEAR_STOP`.
7. Next post, or `EXIT`: geofence off, nearest boundary, one wheel across.

An occupied post -> `REORDER` (moved to the end), or if it is the last one, `ATTEMPTED`. Post order = the cheapest of
24 permutations by **geometric** cost (`plan_posts`).

History (details in `docs/SHARED_NOTES.md`, search "Trader"):
- def913a/608cd11 fixed post_1 docking restarts.
- 5236204 (staging goals 0.25 m further out) was **rejected**: it failed both seeds.
- 0940e8d added the Dubins staging planner.
- 64b3e0d added `replay_trader_leg.py`.
- 37f49ff split `events.py`.
- 2026-12-03: both seeds re-run, with exported leg bundles (S1).

## 4. Setup on the Mac

### 4A. Offline Python (always; minutes)
```bash
git clone https://github.com/Johnny-Qiu/ETE-4851-Project ~/ETE-4851-Project && cd ~/ETE-4851-Project
git config user.name "<you>"; git config user.email "<you>"
git fetch origin && git switch sim/trader          # already exists; create from origin/sim/dev only if missing
python3 -m venv .venv && source .venv/bin/activate   # Python 3.12+
pip install pytest pyyaml pillow
export PYTHONPATH="$PWD/ros2_ws/src/robot_navigation:$PWD/ros2_ws/src/robot_description"
python3 -m pytest -q ros2_ws/src/robot_navigation/test
```
Measured on Johnny's machine without ROS, 2026-12-03: **121 passed, 16 skipped**. The skips are the ROS-only files
`test_bridge_stream`, `test_event_lifecycle` and `test_simulation_referee`. Committed leg bundles replay offline:
```bash
python3 simulation/coppeliasim/runtime/replay_trader_leg.py simulation/coppeliasim/reports/event4/trader_legs/dubins_20261203_seed01_post_4 --post post_4
```

### 4B. Full simulator on the Mac (S0; expect 1–2 sessions)

The repo stays **one clone on macOS** (`~/ETE-4851-Project`). It is shared into an Ubuntu VM. CoppeliaSim and the
pacer run natively on macOS. ROS 2 + Nav2 run in the VM. Do all git commits on macOS, never inside the VM.

1. **Check the Mac.** In  -> About This Mac, record the chip and memory in the handoff. With 8 GB RAM, give the VM
   4 GB, close other apps, and expect timing trouble. With 16 GB or more, give the VM 8 GB and 4+ cores.
2. **CoppeliaSim on macOS.** Check Help -> About. It must be **4.10.x** (Johnny's version; the scene was saved in
   it). If it is older, install CoppeliaSim Edu 4.10 for macOS (Apple silicon) from coppeliarobotics.com alongside the
   class version. Start it for our runs with
   `/Applications/coppeliaSim.app/Contents/MacOS/coppeliaSim -h -GzmqRemoteApi.rpcPort=23010 -GwsRemoteApi.port=23060`
   (adjust the app path). If headless `-h` breaks camera rendering on macOS, run without `-h` and record that.
   On first launch, allow incoming connections in the macOS firewall prompt.
3. **Pacer on macOS:**
   `python3 -m venv ~/agv-pacer && ~/agv-pacer/bin/pip install -r simulation/coppeliasim/requirements.txt`, then
   `~/agv-pacer/bin/python simulation/coppeliasim/runtime/native_pacer.py --port 23010`. Stop it when idle.
4. **VM:** UTM (free, mac.getutm.app), *Virtualize* (not Emulate), **Ubuntu Server 26.04 ARM64** ISO, Shared Network.
   Add a **Shared Directory** = `~/ETE-4851-Project` (VirtioFS). In the VM:
   ```bash
   sudo mkdir -p /mnt/agv && sudo mount -t virtiofs share /mnt/agv     # add to /etc/fstab once it works
   git config --global --add safe.directory /mnt/agv                    # event_match.py runs git rev-parse
   ip route | grep default                                              # the gateway (usually 192.168.64.1) = the Mac = --sim-host
   ```
   Check the Mac is reachable on 23010 and 23011 from the VM, e.g.
   `python3 -c "import socket;[socket.create_connection(('<mac-ip>',p),3) for p in (23010,23011)];print('ok')"`
   with CoppeliaSim running.
5. **ROS stack in the VM** (dedicated VM only; the scripts refuse to run elsewhere without the flag):
   ```bash
   cd /mnt/agv
   sudo AGV_LYRICAL_VM=1 bash simulation/coppeliasim/runtime/install_lyrical.sh
   sudo AGV_LYRICAL_VM=1 bash simulation/coppeliasim/runtime/build.sh
   ```
   `install_lyrical.sh` accepts amd64 and arm64. If apt can't find a `ros-lyrical-*` package for arm64, record the
   exact error and fall back to section 5 (Johnny runs the sim) until it's solved. `build.sh` ends with a 20 s runtime
   smoke check.
6. **Every sim shell in the VM:**
   ```bash
   cd /mnt/agv
   source /opt/agv-lyrical/environment.bash
   source /opt/agv-lyrical/install/setup.bash
   export AGV_SIM_HOST_REPO=/Users/<you>/ETE-4851-Project   # repo root as macOS/CoppeliaSim sees it
   ```
   `AGV_SIM_HOST_REPO` tells `event_match.py` the scene's macOS path. Without it CoppeliaSim gets a VM path it can't
   open. Rebuild after source changes:
   `(cd ros2_ws && colcon --log-base /opt/agv-lyrical/colcon-log build --build-base /opt/agv-lyrical/build --install-base /opt/agv-lyrical/install --packages-up-to robot_navigation --symlink-install)`.
7. **Match runs** (one at a time; fresh output directory every run; ~5 sim min per full Trader match):
   ```bash
   python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host <mac-ip> --roles trader --n 2 \
     --seed 20261201 --output "$(mktemp -d /opt/agv-lyrical/runs/trader_<label>.XXXXXX)"
   python3 simulation/coppeliasim/runtime/export_trader_leg.py <run>/trader_01_seed20261201 --post post_4 --output <bundle_dir>
   ```
   Focused single-leg scenario: `event_match.py --scenario simulation/coppeliasim/runtime/trader_seed1_post4_approach.json
   --tuning-file ros2_ws/src/robot_navigation/config/mppi_tuned.json --sim-host <mac-ip> --output <fresh dir>`.
8. **Validity first.** A run with `timing_passed`/`delivery_passed` false, or `real_time_factor` well below 1, is
   invalid. The Mac is too slow or busy. Fix that (close apps, more VM cores, lower load) before judging Trader
   behaviour. If it can't be fixed, record it and use section 5 for acceptance runs.
9. **Your machine is a new baseline.** Different CPU/OS/sim build: reproduce the S1 table on your Mac before changing
   code. Compare your own before/after runs only.

Pitfalls Johnny hit on Windows:
- **Seeds are shared across roles.** `match_benchmark.scenarios()` draws Evader, Hunter, then Trader from one RNG, so
  Event 3 changes can shift "trader seed 20261201". Before comparing, check that `scenarios.json` start poses match.
- Never run two matches against one simulator.

## 5. Fallback: Johnny runs the simulator (SIM REQUEST)

Use this only while your own sim stack isn't working, or when Johnny's reference machine must confirm a milestone.
1. Push a commit whose offline tests pass.
2. Add a row under **Open** in `docs/TASKS.md`, owner **Johnny**, then commit and push:
   `| Johnny | SIM REQUEST Trader <short name> | sim/trader <hash>; command: event_benchmark.py --roles trader --n 2 --seed 20261201 [--tuning-file ...]; compare against: <report>; export legs: post_4 (+ failing legs); expected: <what should change> |`
3. Keep working; one request per candidate. Johnny pushes the report and leg bundles to `sim/trader` and adds a
   "Sim result" line to the row.
4. If a request is open more than 3 days, section 7.

## 6. Gates and workflow

Gates are computed by `event_match.py` from truth poses, with limits from `trader_departure.departure_policy`.
**Never relax them. Never rerun until green.**

| Gate | Requirement | Result field |
|---|---|---|
| Trades | 4 valid trades (two wheels inside through the beep), then exit with one wheel across the boundary | `score.valid_trades`, `outcome` |
| Contacts | zero collision steps | `collision_steps` |
| Bounds | no premature exit / out of bounds | `out_of_bounds` |
| Departure | reverse + turn + pull within the **0.85 m** physical bound at each post | `undock_checks[*]`, `undock_passed` |
| Route reverse | additional reverse driving to the next staging pose **≤ 1.60 m** per leg | `undock_checks[*].additional_route_reverse_m`, `route_reverse_passed` |
| Staging zone | moving reverse > 0.03 m/s only within **1.10 m** of the next staging pose (or the exit) | `additional_route_reverse_max_target_distance_m` |
| Docking | zero `REALIGN` restarts | `transitions`, replay `docking_restarts` |
| Timing | sensor/command delivery and RTF ≈ 1 | `timing_passed`, `delivery_passed`, `real_time_factor` |

- A fix must clear a gate **with margin across seeds**; millimetres once is not a fix.
- Keep failing runs and report them.
- A run that fails for environment reasons (timing, sensor queue) is reported as invalid, the cause is fixed, and
  it is repeated.

Workflow:
- **Start of session (on macOS):** `git fetch origin && git pull origin sim/trader && git merge origin/sim/dev`.
  Read this file, the newest "Trader handoff" at the end of `docs/SHARED_NOTES.md` (search from the bottom; don't
  read the whole file), and your rows in `docs/TASKS.md`.
- **Save rule:** commit and push after every step that passes its tests or produces a result.
- **Reports:**
  - Commit benchmark summaries as `simulation/coppeliasim/reports/event4/trader_<topic>_<yyyymmdd>.json` (the benchmark
    `result.json`).
  - Commit leg bundles under `reports/event4/trader_legs/` for every failing or interesting leg.
  - Never commit `trace.json` (17 MB) or whole run directories. Never open `trace.json` raw: use bundles and scripts.
- **Stopping, for any reason including credits:** append to the end of `docs/SHARED_NOTES.md`:
  ```
  ## YYYY-MM-DD — Trader handoff (S<n>)
  - Done: <what, commits>
  - Measured: <machine (chip/RAM, own Mac or Johnny's); per seed: valid?, trades, time, departures, route reverse by leg vs 1.60, restarts, contacts, RTF>
  - Sim setup state: <what works / what's broken in 4B, exact error>
  - Half-done / next step: <exact next action>
  - Commands: <exact lines>
  - Uncommitted files: none (or list)   Unpushed commits: none (or hashes)
  - Needs Johnny: none (or the section 7 item)
  ```
  Then update your TASKS.md row, tick section 8, and push.
- **Integration is Johnny's.** Never merge into `sim/dev`, `sim/event3`, `johnny/dev` or `main`; never force-push.
  At a milestone:
  - Open a PR `sim/trader` -> `sim/dev` with `gh pr create --base sim/dev --head sim/trader` if the GitHub CLI is set
    up.
  - Otherwise commit the PR text as `docs/trader_milestone_<A|B>.md` and mark your row
    **READY FOR JOHNNY: Milestone A (commit <hash>)**. Johnny opens
    `https://github.com/Johnny-Qiu/ETE-4851-Project/compare/sim/dev...sim/trader`.
  - PR text: summary, gate table per seed versus the previous baseline, which machine ran it, shared-file changes
    and why, real-car transfer risks.
  - Johnny may re-run milestone acceptance on his reference machine before merging. Review comments come back in the
    PR or as TASKS/SHARED_NOTES notes, and come first next session.
- **No GitHub plugin needed:** plain `git` (and optionally `gh`). If `git push` fails:
  - Auth: the human signs in once (`git push` by hand, or `gh auth login`).
  - Sandbox/network: the human approves or allows network for the session.
  - Non-fast-forward: `git pull origin sim/trader`, then push; never force-push.
  - Never end with unpushed commits without listing them in the handoff.

## 7. When to contact Johnny (otherwise don't)

1. A gate can't be met without changing it, or a rule in `STRATEGY.md` looks wrong.
2. You need a behaviour change in a file you don't own or a shared file (section 10).
3. A real-car measurement is needed: add a **Waiting on Johnny** row in TASKS.md and continue with something else.
4. A session's exit check still fails after two full sessions: write up the options with evidence and stop that
   line.
5. A milestone is ready (section 6).
6. You want to make a new controller or strategy the default (section 9).
7. The section 4B sim setup is still blocked after two sessions (switch to section 5 meanwhile), or a SIM REQUEST is
   open more than 3 days.

## 8. Sessions

### [ ] S0 — Environment and baseline
- 4A, then 4B. Record the machine (chip/RAM) and every setup problem with its fix in the handoff, so it is
  reproducible.
- Read `trader.py`, `trader_departure.py`, `calibration.py` and `simulation_fixtures.py` end to end.
- Replay the four committed leg bundles (they must match S1).
- Run one two-seed benchmark on your Mac and compare with S1.

**Exit:** offline tests green; bundles match; your own two-seed run is valid (timing passed), with numbers recorded
as **your Mac baseline**. If 4B is blocked: offline parts done, blocker written up, continue with S1 using section 5.

**Status 2026-12-03 (Teammate3):** offline parts done (Apple M1 Pro 16 GB, CoppeliaSim 4.10.0; 124 tests green;
all four bundles replay to the S1 table). 4B blocked: no Ubuntu ARM64 VM/ISO yet. Not ticked until a valid own run.

### [ ] S1 — Close the post_4 route-reverse gate (Milestone A)
**Johnny's reference result (2026-12-03, source 64b3e0d, oracle tags + truth localization, grass; report
`reports/event4/trader_dubins_staging_acceptance_20261203.json`).** Order in both seeds: post_3 -> post_1 -> post_2 ->
post_4 -> exit.

| Seed run | Result | Time | Trades / contacts / restarts | Departures (≤0.85) | Route reverse by leg (≤1.60): ->post_1 / ->post_2 / **->post_4** / ->exit |
|---|---|---|---|---|---|
| trader_01 | **FAIL** | 308.14 s | 4 / 0 / 0 | 0.796–0.797 m | 0.241 / 0.150 / **1.605** / 0 |
| trader_02 | PASS | 271.16 s | 4 / 0 / 0 | 0.794–0.799 m | 0.193 / 0.262 / 0.196 / 0 |

Previous controller (Reeds-Shepp staging): seed 1 post_4 1.824 m. The post_1 fix holds.

| post_2 -> post_4 | Global plan reverse at entry | MPPI reverse-command runs | Route start -> capture | Heading ≤4 m from staging (staging yaw ≈ +0.785) | Plans |
|---|---|---|---|---|---|
| seed 1 (fail) | **0.000 m** | **18** | 57.2 s | **−1.794** rad, 0.99 m/s | 15 |
| seed 2 (pass) | 0.000 m | 2 | 22.6 s | −1.295 rad, 1.00 m/s | 13 |

The Dubins global path has no reverse. The reverse comes from **MPPI shunting near staging**, after arriving at full
speed with a heading far from the staging yaw. That is an **arrival-geometry problem the Trader core can shape**.
1. Analysis (new script, e.g. `runtime/trader_leg_analysis.py`): from the bundles, tabulate over time the pose,
   heading error to staging yaw, distance to staging, MPPI `vx` and plan changes, for both seeds. Find where each
   reverse run starts.
2. Candidate A (core logic): in `GO_TO_POST`, send a **pre-staging waypoint** first. It is a pose on the staging
   axis further out (e.g. 1.5–2.5 m beyond staging along `outward`, heading = staging yaw), with a speed limit for
   the final segment. Switch to the staging goal inside a capture radius with heading error below a threshold.
   - All numbers are named parameters with their reason written next to them.
   - Unit-test the transitions, and that occupied-post/`REORDER`/`ATTEMPTED` logic is unchanged.
   - Run the focused post_4 scenario, then both seeds.
   - **Status 2026-12-03:** steps 1 and 2 done offline (dc0ea24, `runtime/trader_leg_analysis.py`,
     `reports/event4/trader_legs/s1_leg_analysis_20261203.txt`, `test/test_trader_prestage.py`). Sim result pending:
     SIM REQUEST "prestage-A" in TASKS.md.
3. Candidate B (tuning): a Trader-only `config/mppi_trader.json` (shape of `mppi_tuned.json`) adding forward
   preference.
   - Today's critics: `ConstraintCritic, CostCritic, GoalCritic, GoalAngleCritic, PathAlignCritic, PathFollowCritic,
     PathAngleCritic`. There is no `PreferForwardCritic`.
   - Check that `parameters.apply_tuning` accepts an added critic. If it doesn't, that's a section 10 shared-file
     change.
   - Pass it with `--tuning-file`.
4. Don't move staging goals out (5236204 was rejected). Don't change the 1.60 m gate.

**Exit:** both seeds pass every gate on your Mac with post_4 well under 1.60 m, then repeat at `--n 4`. Post_1
still 0 restarts. **Milestone A: PR into `sim/dev`.** Johnny confirms on his machine.

### [x] K1 — Known Event 4 blocks in the run path (Johnny + Claude Code, 2026-12-07; not a teammate session)
The proposed Event 4 layout (docs/RULES_CHANGES.md) puts a cinder block on each centerline, 29.5 ft out, between
neighbouring posts' staging poses. It is announced in advance like the Event 3 pinwheel, so the Trader may know
it. That is different from S5, where blocks are found only through the LiDAR.
- **2D sim** `simulation/trader2d/` (README there): the real `TradingPost` drives a full heat in ~6 s with oracle
  tags; the Nav2 stand-in comes from match2d. Contacts are split into *own* (Trader-driven: DOCK/UNDOCK/DEPART_*)
  and *routed* (Nav2 stand-in). Layouts: `proposal` (`config/event4_blocks.json`), `none`, and `loop`, a random
  stress layout near the loop with the docking lanes kept clear.
- **Trader** (`trader.py`, `obstacles=` boxes; event_node `trader_block_layout:=proposal`): the prestage waypoint
  is shortened (2.0 m down to 1.0 m in 0.25 m steps) until it and its run-in keep 0.30 m from every block, else
  the car goes direct to staging. The departure quarter-turn goes the other way when the sweep toward the next
  post comes within 0.15 m of a block; a flipped departure pulls straight (≤ 1 m more) until clear of the post,
  then Nav2 routes. The exit goes to the nearest boundary with a clear straight run. **With no obstacles nothing
  changes** (test_trader_obstacles.NoObstaclesUnchanged; 2D times identical).
- Result: proposal layout 20/20 before and after (gap ≥ 0.58 m: it was never in the way). Stress layout: own
  contacts 3/60 runs -> 0/60, held-out seeds 100–199 1/100 -> 0/100. Remaining routed contacts (6/100) are the stand-in
  planner's corner cutting: judge those in CoppeliaSim.
- **Native (2026-12-08, K2):** `trader_traffic.py` places the proposal blocks as scene covers. It runs
  `trader_block_layout:=proposal` with two scripted traders: 4 matches, 4/4 trades each, 0 block contacts.
- **Not done:** order costs (`plan_posts`) still ignore blocks (small detours, see S6).

### [ ] K2 — Other robots on the field doing the same challenge (Johnny + Claude Code, 2026-12-08)
Heat 2 has three robots. The other two are scripted "dumb" traders (fixed timetables; they never react):
- the **rival** follows our post order, faster;
- the **counter** runs our order reversed.

`simulation/coppeliasim/runtime/trader_traffic.py` builds them. They are moving respondable boxes in CoppeliaSim
(`lua/trader_opponent.lua`) and oracle tracks from `sim_game_inputs`, gated by 12 m range and line of sight.
`trader2d --traffic` uses the same keyframes.

Trader changes (`trader.py`, tests in `test/test_trader_traffic.py`):
- **Busy post:** wait up to `OCCUPIED_WAIT_S` = 25 s, then REORDER. A robot predicted to enter the lane within 8 s
  counts as busy. Before, the Trader reordered at once and docked at the rival's next post, which drove into us.
- **Where to wait:** in place if clear of the run-in (opening to staging + 2.5 m). Near staging, step off with a
  forward arc toward the side away from incoming robots; the car cannot pivot. Otherwise a Nav2 hold point 3.2 m
  out, facing the post.
- **Resume:** only after the lane has been free for 1 s.
- **Yield:** UNDOCK, the departure moves and the step-aside hold while the swept footprint would close within
  0.15 m of a robot.
- **Destination behind:** a pull-out whose next post is behind no longer parks in DEPART_WAIT_ROUTE forever, the
  native deadlock at post_4 in the first traffic match.

Native results: CoppeliaSim on the Windows host, seed 20261201 `--n 2`, `mppi_tuned.json`, oracle tags.

| Candidate | Match | Trades | Collisions | RTF | Gates failed |
|---|---|---|---|---|---|
| 52f848c + K1 (old) | 1 | 3 | 0 | 0.985 | stuck in DEPART_WAIT_ROUTE at post_4 |
| wait/yield (scratch 2fb7a9f) | 1 | 4 | 0 | 0.945 (invalid) | staging zone (0.17 m at 2.08 m) |
| wait/yield | 2 | 4 | 0 | 1.002 | staging zone (0.47 m at 2.31 m) |
| + step-aside, hysteresis (this commit) | 1 | 4 | 0 | 0.990 | staging zone (0.39 m at 1.91 m; 0.16 m at 2.07 m) |
| + step-aside, hysteresis | 2 | 4 | 0 | 1.000 | staging zone (0.46 m at 2.27 m; 0.10 m at 2.35 m) |

Undock passed in every valid match. Run dirs: `/opt/agv-lyrical/runs/trader_traffic_{v2,v3}.*` on Johnny's
AGV-Lyrical WSL.

**Open: the staging-zone gate.** Every remaining failure is Nav2/MPPI choosing to reverse about 2 m from staging:
- at the prestage point, which is the S1 / prestage-A problem (case 2 of the 2026-12-04 run);
- when resuming after a wait. A forward step-aside leaves the car facing away from the post, and MPPI backs up to
  turn round.

The Trader cannot fix this from its state machine. S1 candidate B (a forward-preference critic,
`config/mppi_trader.json`) is the next thing to try, and it would also cover the traffic cases. In 2D the
step-aside is not a measured gain (held-out 77/100 against 79/100), so dropping it is fine if B makes it
unnecessary.

**2026-12-09, simple controller on the real-car model (worker 55):** trader2d realcar, seeds 0-39, `--traffic`.
`car_creep` = goal_follower + base_node safety reflex + `safety_creep_mps` 0.10 (needed: without creep the reflex
stops every dock 0.12 m short, 0/40).

| Mode | 4 trades + exit | passed | median time | worst robot stop |
|---|---|---|---|---|
| car_creep, traffic | 38/40 | 35/40 | 201 s | WAIT_POST 21.2 s (designed); reflex <= 3.2 s per heat |
| car_creep, no traffic | 39/40 | 37/40 | 175 s | - |

The 2 traffic failures (seeds 1, 17) and the no-traffic one (20) are localization, not robots. A post fit during
DEPART_TURN shifts the pose 0.7-0.9 m, and the next leg runs into a centreline block; the reflex stops it there for
good. Traffic adds ~26 s, so no heat with traffic finishes inside 3:00. johnny/event4/test_logs/2026-12-09_dumb_robots/.

**Exit:** both native traffic matches pass every gate with valid timing, then `--n 4`.

### [ ] S2 — Repeatability and offline harness
- Runs on your Mac: `--n 4 --seed 20261201`, plus `--n 2` with seeds 20261202 and 20261203 (check that the start
  poses differ). Report the pass rate, median/worst time, max departure, and max route reverse per leg.
- For every failure, export the leg, find the cause, fix it with a test, and rerun **all** S2 runs.
- Pure-Python harness (e.g. `robot_navigation/trader_offline.py` + `test/test_trader_offline.py`):
  - `calibration.Plant` driven by `TradingPost.tick` for the direct-velocity states (`STAGE_STOP`, `DOCK`, `BEEP`,
    `UNDOCK`, `DEPART_*`).
  - Synthetic tag observations at 30 Hz.
  - Staging perturbations: lateral ±0.15 m, yaw ±0.18 rad, speed 0–0.23 m/s, both drift signs, every next
    destination, and tag dropouts of 0.1–0.5 s.
  - Scored with `simulation_fixtures` audits. It reproduces and extends `reports/controlled_departure_native.json`.

**Exit:** all runs pass; harness committed; reports committed.

### [ ] S3 — Real inputs and core edge cases
1. `--perception-mode tracker` for robot tracks: it exists in `event_match.py`. Add a pass-through flag in
   `event_benchmark.py`, a shared-file change with the default unchanged.
2. Camera tag detection instead of oracle tags, if `robot_perception` has a detector. You may not edit it: if it is
   missing or inadequate, add an Open TASKS row for Claude with the exact `tags` interface from `EVENTS.md`.
3. EKF/odometry localization instead of truth, if the sim launch supports it (never both at once).
4. Unit tests and fixes for core edge cases:
   - occupied next post -> `REORDER`; blocked > 5 s -> reorder
   - last post occupied -> approach to 0.3 m, beep, `ATTEMPTED`
   - explicit `time_limit`/`missed_penalty`
   - tag lost in `DOCK`
   - wheels leaving mid-beep -> `TRADE_INVALID`
   - exit credited only on a wheel crossing
   - any start pose
   - never revisiting a credited post

**Exit:** two seeds pass with each input switched on (or a written blocker per input); every edge case tested.

### [ ] S4 — Stretch: randomized field and opponents
- Trader-only generator (new `simulation/coppeliasim/runtime/trader_field.py`, own RNG):
  - 3–8 cinder blocks (0.203 x 0.406 m footprint, 0.203 m tall).
  - Never in a post pocket, within the robot footprint of a staging pose, on a post-to-exit line, or within 0.5 m of
    the start.
  - Deterministic per seed, with validity tests.
- Two scripted opponents. `simulation/coppeliasim/lua/opponent.lua` is one kinematic waypoint follower without
  docking. Add a Trader opponent (new Lua file, or an extension behind a scenario flag so Event 3 is unchanged): each
  opponent follows its own post order at 0.6–1.2 m/s, docks and pauses. At least one seed has an opponent occupying
  our next post, and one has an opponent crossing our path head-on.
- Wire both into scenario loading. Run the **unchanged** Trader on 10 seeds as the failure baseline.

**Exit:** generator + opponents + tests committed; baseline failure list with leg bundles.

### [ ] S5 — Stretch: avoidance
- Blocks only through LiDAR -> costmap, never oracle positions. State that the LiDAR can't see objects lower than
  ~7 in. Blocks are 8 in (marginal), so report which ones were seen.
- Opponents only through `Observation.tracks`.
- Track prediction (constant velocity 1–2 s ahead) and a yield rule (if a predicted path crosses ours within 1.5 s,
  lower the speed limit or wait). Pure Python with tests.
- A predicted-obstacle costmap layer in `robot_navigation` if needed.

- **E4N 2026-12-09 (native, simple follower, trader_traffic --n 4, seed 20261201): 0/4.** We rear-end a slower robot on
  our own route (rival 0.81 m/s vs our ~1.0 m/s, same heading) on the first leg in 3/4 runs; the sim has no base_node
  LiDAR stop. Run dirs + failure.gif: `johnny/test_logs/2026-12-09_e4n_traffic_s20261201_n4/` (james/trader-sim).

**Exit:** zero contacts on all S4 seeds, no S1–S3 regression.

### [ ] S6 — Stretch: route optimization
- An injectable cost function for `plan_posts`, with a provider using Nav2 `ComputePathToPose` /
  `ComputePathThroughPoses` on the live costmap plus measured dock/undock time.
- Re-rank when a post becomes occupied, a path is blocked > 5 s, or cost changes > 20 %. Never revisit a credited
  post or skip one silently.
- Per-leg cruise/approach speed limits in `config/mppi_trader.json`.

**Exit:** median time improves versus S5 with no new gate failures.

### [ ] S7 — Stretch acceptance (Milestone B)
At least 10 randomized seeds versus the Milestone A baseline:
- zero contacts (blocks, posts, robots) and zero out of bounds
- all valid trades credited
- 0.85 m / 1.60 m gates pass
- median and worst total time

Every failed seed is reported with its leg bundle. **Milestone B: PR into `sim/dev`.**

## 9. Freedom to change the controller or strategy

As Event 4 lead you may replace any part of the Trader approach if it is **tested and better**: approach shaping,
docking servo, departure manoeuvre, order strategy, Trader-only tuning, even a different Nav2 controller/planner
configuration for Trader.
- Unit tests, then A/B on the same seeds as the current baseline on the same machine. Report both, including where
  the new one loses.
- Keep the old behaviour selectable (parameter/config) until Johnny accepts the new one in a PR.
- Explain the real-car transfer:
  - The DriveModel floors throttle at 15 %, so 0.08 m/s may physically be ~0.22 m/s on grass (unmeasured).
  - J6 is 0.21 s.
  - No in-place rotation.
  - Rear steering tightens turns, but MPPI models only the equivalent radius.
- Changes that alter shared Nav2 behaviour for other events go in their own PR (section 10).

## 10. Ownership

- **May edit:** `trader.py`, `trader_departure.py`, Trader tests, new Trader-only files (analysis scripts,
  `trader_offline.py`, `trader_field.py`, a Trader opponent script, `config/mppi_trader.json`, prediction/yield
  modules), `runtime/trader_*`, `event_trader.json`, `replay_trader_leg.py`, `export_trader_leg.py`,
  `TRADER_DEPARTURE.md`, this file, your TASKS rows.
- **Do not edit:**
  - `evader.py`, `hunter.py`, Evader/Hunter scenarios/reports
  - Event 2 race/lane files
  - `robot_perception`, `robot_hardware`, `robot_bringup`, `johnny/`, `firmware/`
  - `config/mppi_tuned.json`, `nav2_*.yaml`, `robot_geometry.json`, `INTERFACES.md`
- **Shared, only when unavoidable:** `event_common.py`, `event_node.py`, `parameters.py`, `event_match.py`,
  `event_benchmark.py`, `match_benchmark.py`, `simulation_fixtures.py`, `calibration.py`, `acceptance.py`,
  `install_lyrical.sh`, `build.sh`, launch files, `opponent.lua`. Rules:
  - one small commit each
  - other roles' behaviour unchanged (full test suite green)
  - flag it in the PR, because Johnny must re-run Event 3 too
  - explain it in SHARED_NOTES
- **Mac setup fixes** (e.g. a path or flag the VM needs) are allowed in shared runtime files only behind an explicit
  opt-in (environment variable/flag), with Johnny's WSL default unchanged, like `AGV_LYRICAL_VM` and
  `AGV_SIM_HOST_REPO`.
- Never delete files without asking Johnny. Sim results are sim results: never claim real-car performance.
