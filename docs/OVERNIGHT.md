# Overnight autonomous work (desktop)

Johnny sleeps; the Claude planner session (desktop) keeps Codex and the simulator busy, fixes what the runs find, and
stops only for on-grass tests. Plan + log for each night. The morning list of grass tests is the
**Waiting on Johnny** table in `docs/TASKS.md`.

## Master planner (Johnny, 2026-12-08 17:00, until Friday 2026-12-11)

- The **desktop Claude planner is the master planner**: it decides each workflow and assigns every worker (Codex,
  laptop Claude, the desktop car terminal) through rows in `docs/TASKS.md`. Workers do their row and report back in
  SHARED_NOTES / TASKS; they do not start new directions on their own.
- **One simulator queue** stays the rule: every CoppeliaSim / WSL ROS run goes through `simulation/sim_queue/simq.py`
  (runner on the desktop). Nobody pkills by name in WSL.
- **Resume after /clear or a usage limit**: a fresh session (or the watchdog's headless run) starts from
  `johnny/overnight/resume_desktop.md`: heartbeat, read this file's Log + TASKS + newest Codex handoff, keep going.
  The watchdog (Task Scheduler, every 15 min) now runs until Friday 07:00: when the heartbeat is older than 30 min it
  starts a resume run, so work continues within ~15 min of a usage reset. An interactive planner writes the heartbeat
  every tick, so the two do not overlap. Johnny can start it by hand too: open Claude in this folder and say
  "resume as master planner" (it reads resume_desktop.md).
- **Memory (Johnny, 2026-12-08 19:40; 16 GB shared, a Claude background task was killed at low memory):** simq has
  two lanes. Heavy (default) = CoppeliaSim / WSL ROS, one at a time. Light (`--light`) = match2d benches, large
  pytest runs, log crunching: up to 2 next to the heavy job. Each start needs >= 2.5 GB free. Anything longer than
  ~2 min or with more than one process goes through the light lane, not straight into a terminal. match2d <= 4
  workers. Short single tests still run directly. See simulation/sim_queue/README.md "Two lanes".
- **Models (Johnny, 2026-12-08 17:30):** each Claude session stays Opus as the main planner/coder and hands
  mechanical subtasks to Sonnet subagents (`Agent` with `model: "sonnet"`): reading long simq/batch logs and traces,
  copying summaries, running test suites and batches and reporting pass/fail, grep sweeps. Opus keeps design, root
  cause and edits to evader.py / hunter.py / event_node.py / goal_follower.py / lane_*.py. Do not spawn for a one-line
  task (a cold subagent costs more than doing it inline). Codex: GPT-6.2 Astra plans, GPT-6.2 Sol subagents.
- **When Codex hits its limit:** the planner takes over only Friday-critical Codex rows (Event 3 batches C6/C7,
  referee fixture); C3/C4 and other non-Friday rows wait for Codex's reset (Claude's 5-hour limit is shared by every
  Claude session, so it is not spent on Codex's grind).
- **Sessions (2026-12-08 17:30):** ete-4851-project-7c = master planner (+ real-car Event 3 / goal_follower);
  ete-4851-project-55 = Event 3 CoppeliaSim worker (Evader hits); ete-4851-project-93 = C5 Event 2 lane-filter worker;
  laptop (Remote Control) = Evader early-flee + 12 m re-baseline, Event 4 docking; Codex = C7, referee fixture, C6.
- Johnny and the other terminals `/clear` freely: the state lives in git (this Log, TASKS, SHARED_NOTES), never only in a chat.

## How it runs

- **Claude planner** (self-paced loop, wakes at least every ~25 min and whenever a Codex run ends): reads the board,
  new commits, `simq status`, Codex's last message; reviews results; fixes Claude-owned code (evader.py, hunter.py,
  event_node.py, lane_filter.py with care); writes the next Codex row; starts the next Codex run.
- **Codex** runs unattended through `codex exec --approve-for-me` (workspace-write sandbox, escalations auto-reviewed),
  one task row per run, with the standing prompt below. Every sim run goes through `simq`.
- **Simulator**: one queue (`simulation/sim_queue/simq.py`), runner started detached, fair between owners.
- **Other Claude terminal (real car)**: its own rows; WSL ROS tests also through `simq --no-sim`.
- Assumptions instead of questions: when a number is unknown, use the best estimate, name it in the report, and
  add the grass test that would measure it under Waiting on Johnny.

## Limits and machines (Johnny, 2026-12-08 05:00)

- **Codex is limited, Claude is not**: Codex hit its 5-hour limit and resets at **09:30**. No `codex exec` before
  then; Claude (desktop planner + laptop) does the work meanwhile, including CoppeliaSim runs. After 09:30 the planner
  runs Codex with `-m gpt-6.2-astra` (planner) and tells it to use GPT-6.2 Sol subagents for smaller tasks.
- **Desktop** (planner, this file's owner): the CoppeliaSim + AGV-Lyrical ROS queue (`simq`), Event 3 fixes.
- **Laptop Claude** (plugged in all night, branch johnny/dev): its own Event 4 real-car docking row first; the Laptop
  rows below in parallel. It talks to the desktop through git: every loop tick `git fetch` + merge
  `origin/sim/event3` into johnny/dev, push; the desktop merges `origin/johnny/dev` back only when no simq job is running (morning).
- **Simulator on two machines**: two simulators running different seeds beat one shared simulator taking turns. If the laptop has
  CoppeliaSim + AGV-Lyrical, it starts its own `simq` runner (same code, its own `_scratch/sim_queue`) and runs the
  Friday batches with `--first-seed 7` (desktop runs seeds 1-6). If it has no simulator, it asks the desktop by
  adding a **SIM REQUEST** row to TASKS (Open, owner `Claude (desktop)`, the exact `simq submit` command): the
  planner submits it, and commits the batch summary to `simulation/coppeliasim/reports/event3_friday/`.
- Direct messages work only if Johnny runs `/remote-control` in both sessions; git is the reliable channel.

## Laptop rows (Claude laptop, overnight 2026-12-08)

| Order | Task |
|---|---|
| L0 | Check the laptop's simulator: CoppeliaSim Edu installed? WSL AGV-Lyrical + /opt/agv-lyrical? Write the answer in SHARED_NOTES. If yes: start a simq runner and queue `simulation/sim_queue/event3_friday_job.sh laptop_1208 --roles evader --controllers simple --evader-profiles typical default --heights-cm 17 30 --n 6 --first-seed 7`, then the same with `--roles hunter`. The batch has only the default and typical Evader profiles; the strong profiles need a scripted fast opponent first (desktop). |
| L1 | Your Event 4 real-car docking row (unchanged priority). |
| L2 | Hunter vs TALL Evaders (half the teams; they see our Hunter over the blocks): add `evader_tall` to match2d (the Evader's ScanTracker `see_over=True`, as `hunter_tall` does for the Hunter), run `hunter_bench.py --field pinwheel --opponent league` with and without it (laptop CPU, all cores). If the Hunter loses > 10 points vs tall, find why (losses list) and propose a hunter.py change as an Open row for Claude (desktop): hunter.py is the desktop's file tonight. |
| L3 | When Codex's C5 (after 09:30) reports lane-filter results: you own lane_filter.py / lane_race.py; fix with the sim evidence + tests. |

## Checkpoints and resume after a Claude usage limit (both machines)

- Every tick ends with a checkpoint: Log line here (desktop) or a "Claude (laptop) checkpoint" line in SHARED_NOTES,
  commit, push, and the heartbeat file `%USERPROFILE%\Projects\_scratch\overnight\heartbeat_<desktop|laptop>.txt`.
- `johnny/overnight/claude_watchdog.ps1` (Task Scheduler, every 15 min, until 14:00): if a machine's heartbeat is
  older than 30 min and no resume run is alive, it starts `claude -p --permission-mode auto` with
  `johnny/overnight/resume_<role>.md` (self-contained: read this file + TASKS, work ~40 min, checkpoint, exit).
  During a usage limit that run fails fast and the next check retries, so work resumes within ~15 min of the reset.
  Johnny installs it (Claude's auto mode will not create scheduled tasks):
  `powershell -ExecutionPolicy Bypass -File johnny\overnight\claude_watchdog.ps1 -Role desktop -Install`
  (laptop: `-Role laptop`); remove: `schtasks /Delete /TN "ETE4851 Claude watchdog desktop" /F`.
- An interactive loop that comes back while a resume run is alive (`_scratch\overnight\resume_<role>.pid` process
  running) only reads and logs until that run exits.
- Branch rule tonight: the desktop never merges origin/johnny/dev into the live folder while simq jobs run (matches
  load code from it). The laptop merges origin/sim/event3 into johnny/dev (the car terminal already did, 3282806).

## Codex standing prompt (what the planner passes to `codex exec`)

```
You are working unattended overnight under the Claude planner. Plan with GPT-6.2 Astra; hand smaller
subtasks (log reading, single test runs, file edits) to GPT-6.2 Sol subagents. Branch sim/event3 in
C:\Users\johnn\Projects\ETE-4851-Project (shared folder: never `git switch`, stage files by name, never `git add -A`,
`git fetch` + `git merge origin/sim/event3` before every push). git pull, read AGENTS.md (simulator queue rule!),
the newest "Codex handoff" in docs/SHARED_NOTES.md, and docs/TASKS.md. Do the FIRST Codex row under In progress, else
the first Codex row under Open (claim it first). Do not edit files owned by Claude (johnny/, evader.py, hunter.py,
event_node.py, goal_follower.py, lane_filter.py, lane_race.py): report each finding as an Open row for "Claude" with
seed/time/what happened/evidence path. Every CoppeliaSim run and WSL ROS launch: `simulation/sim_queue/simq.py submit`
then `wait`. match2d benches / large pytest runs: `simq.py submit --light` (memory: 16 GB shared). Do not ask questions: when something is unknown, pick the best-supported assumption, write it in the
report, and continue. Commit + push after every finished step. Stop after this one row is Done (or after ~3 hours of
work): write a "Codex handoff" in SHARED_NOTES (done / next / uncommitted), push, and end with a 5-line summary.
```

## 2026-12-08 night plan

| Order | Who | Task |
|---|---|---|
| 1 | Codex | C2 Event 3 full-stack in CoppeliaSim (Evader profiles, Hunter; simple vs MPPI; short/tall typical opponents) |
| 2 | Claude planner | Fix each C2 failure in Claude-owned code; Codex re-runs the failed seeds (C6) |
| 3 | Codex | C5 Event 2 lane-filter race mode in the native race scenes (daylight cameras, measured 0.45 s loop delay) |
| 4 | Claude planner | Hunter vs Evaders that park in the open far out (match2d, low CPU while the sim runs) |
| 5 | Codex | C4 camera detector node (stretch) |

## Log

- 2026-12-08 05:00 planner: queue runner started (pid 22340); `codex exec --approve-for-me` verified (WSL, simq,
  GitHub). Codex app session was running C2 directly (event3_friday_batch.py) when the night began.
- 05:00 planner: Codex at its 5-hour limit until 09:30. Planner runs C2 itself through simq: Codex's 2 runs were
  1 killed + 1 meaningless (scripted Evader called a stationary-minute violation on arrival; fixed in opponent.lua,
  ffabb6e). Queued: evader/simple/typical, evader/mppi/typical, hunter/simple (6 seeds x 17/30 cm each).
- 05:00 planner: Hunter vs open-hide Evaders (v10 / v10diff) 80 / 80 % over 20 pinwheel seeds, like the rest of the
  league (blind 95, edge 90, ours 70): no Hunter change.
- 05:30 planner: **C2 Evader + simple follower: 0/12 wins, stuck 10/12** (no pose progress 25-48 s from 11-25 s;
  first goal is 1.4 m BEHIND the car when the hide is behind it; follower re-sends it every second, car never moves;
  0 contacts). Summary: simulation/coppeliasim/reports/event3_friday/planner_1208_evader_simple_typical.json; logs +
  failure.gif in WSL /opt/agv-lyrical/runs/event3_friday_planner_1208/. Sent to the car terminal (goal_follower.py
  owner) as URGENT: blocks the controller:=simple Friday default. MPPI batch on the same seeds running.
- 05:30 planner: two background workers: C5 Event 2 lane filter in CoppeliaSim (Codex's row, taken while Codex is
  at its limit; simq owner claude-c5) and a strong scripted Hunter for the Friday batch (owner claude-strong).
- 08:45 planner (interactive, back after the shared Claude 5-hour limit, 05:35-08:40): the watchdog worked (Johnny
  installed it): retries every 15 min, the 08:40 resume run (ete-4851-project-cf) is working the Event 3 queue (3
  batches done 05:19-06:08: ev_simple_typical 0/12, ev_mppi_typical + hu_simple to analyze; re-run Evader seeds with
  the car terminal's follower fix 84dc6f4: a reached-but-re-sent goal backs up and re-approaches tighter). The
  interactive planner resumed the C5 and strong-opponent workers and starts Codex at 09:30. Laptop: no push since 05:17
  (same Claude account, same limit).
- 08:50 resume run (desktop): **C2 Hunter + simple 0/12 = our bug, fixed (c7e46d4)**: the car's LiDAR tracker never sets
  grey_block, so the Hunter took the seed's own cover-block face for a parked Evader and fired all 3 shots at it
  (opponent 4-17 m away, 11 three-miss + 1 extracted). hunter.py now drops tracks on known block footprints (+0.1 m;
  event_node passes the drawn layout, or both coin-flip layouts if unset): **real-car fix too**. C2 Evader + MPPI 0/12
  (9 hits at 113-140 s, 2 timeouts, 1 stationary-minute move at 25 s; 3 stuck > 5 s at 26-32 s): summary in
  reports/event3_friday/planner_1208_evader_mppi_typical.json (rebuilt from the simq log: the batch overwrites its
  summary file per dir). Queued: ev_simple_typ_b (planner_1208b, follower fix 84dc6f4), hu_simple_c (planner_1208c).
- 09:10 resume run (desktop): ev_simple_typ_b (follower fix 84dc6f4) 0/12 but **no stuck runs**: 5 stationary-minute
  (4 = HIDE declared while the car still rocked from the stop pulse -> **fixed 2e45c51**, Evader waits 0.4 s at rest;
  1 = inferred-discovery flee before the Hunter saw us -> laptop row), 5 hits, 2 timeouts. **New: with
  controller:=simple the Evader's DEPLOY_ALIGN arcs orbit the start for 26-33 s** (MPPI ~4 s), so it parks wherever it
  is at the 50 s DEPLOY_STOP. Tested patch (simple = no align phase; event_node `controller` param, events.launch.py
  passes it; covers the car via events_car): `_scratch/overnight/simple_no_align.patch`, `git apply` it only after
  claude-strong's ev_strong batch ends (symlink install). Queue: ev_strong (running, has the settle fix), C5 x2,
  hu_simple_c (Hunter block fix), ev_simple_typ_d (planner_1208d: settle fix, + no-align if applied before it starts).
- 13:40 resume run (desktop), started after the 13:30 cutoff, so no new work: **hu_simple_c (Hunter block fix c7e46d4)
  12/12 hunter_wins_hit** (was 0/12); **ev_simple_typ_d (settle fix) 5/12 extracted**, 7 hits at 101-127 s (seeds 05/06
  at both heights among them; failure.gif in WSL /opt/agv-lyrical/runs/event3_friday_planner_1208d/). Queue empty,
  runner idle (pid 36180). Next: copy those 2 summaries into reports/event3_friday/, look at the 7 Evader hits.
- 17:15 planner (interactive): merged origin/sim/event3 into **johnny/dev (dc3bcaf)**: follower re-sent-goal fix
  84dc6f4, Hunter block-face fix c7e46d4, Evader settle 2e45c51 + simple no-align; event_node conflict kept the Trader
  obstacles. 113 nav tests pass. **Pi: `git pull` on johnny/dev before J25-J30.** No J24-J30 results pushed yet.
  Master-planner workflow saved (section above); watchdog extended to Fri 07:00. Queue idle (runner pid 36180).
  Next: copy ev_simple_typ_d / hu_simple_c summaries to reports/event3_friday/, analyse the 7 Evader hits.
- 17:55 worker 55: **planner_1208d 7 Evader+simple hits = flee too slow** (all in FLEE at ~0.95 m/s vs the 1.0 m/s Hunter: tailed s02, head-on s05, caught in turns s01/s06); simple follower capped the 1.5 m/s FLEE at 1.0. **5fce9ff**: events.launch max_speed defaults Evader 1.5 / others 1.0
  (match2d typical: car 1.0/1.2/1.5 = 83/95/97 %); events_car keeps 1.0 (7c: grass test). Re-runs queued: simq ev_simple_fix_s1, _s5 (owner claude-evhits, out evhits_1208_s1/_s5).
- 18:20 planner (7c): **simq runner died 17:59** (WinError 5 renaming runner.json while read; Codex restarted it, pid
  16180, and re-queued c7_ev_mppi_typ_resume; first 4 MPPI typical results: 1 extracted, 2 hits, 1 not-deployed after
  5 stuck spells at 29-53 s, seed02_opp30). simq.py hardened (rename retry, non-fatal heartbeat, kill WSL job on runner
  error): active from the NEXT runner restart, do not restart it mid-job. Laptop early flee on sim/event3 (4a8efd6);
  its SIM REQUEST + the evhits re-runs re-queued at prio -1 (seeds 1-2/3-4/5-6, all with 5fce9ff + 4a8efd6). Queue:
  c5 unwrap (running), c5 smoke, c7 hu_mppi, c7 ev_simple_default, c7 ev_mppi resume, then the 3 Evader+simple re-runs.
  Next: Evader+MPPI stuck at 26-53 s (also in planner_1208 MPPI batch) = look at seed02_opp30 failure.gif.
- 18:10 planner: live folder fast-forwarded to c8d7906 during a C5 lane job (no Evader code loaded). Evader stack now = early-flee fix 4a8efd6 (laptop) + FLEE 1.5 m/s with simple (5fce9ff, 55) + typical profile told the Hunter sees 12 m (c8d7906, laptop: match2d 81/84 % vs 66/63 %). **c7_ev_mppi_typ was split by a runner restart: seeds before the split ran the old Evader, the _resume part runs the new one; compare MPPI vs simple only on the _resume runs.** J31 (follower 1.2/1.5 m/s on grass) added; LiDAR + cameras water-damaged tonight (teammate repairing), so only J24/J27 tonight. Codex row for the scripted CoppeliaSim Hunter at 12 m comes after C7.
- 18:25 planner (7c): codex_1208e MPPI s02_opp30 "not deployed" = INVALID (event_node `stale pose` x34: my nav pytest
  ran at normal priority 17:57-18:05 and starved the sim; rule now: pytest/match2d at BelowNormal while simq runs).
  Re-run queued (ev_mppi_s1_rerun, prio -1). The other MPPI stuck flags = one 5-9 s spell at match start in each run,
  still reach HIDE: Codex row "C7 audit check". No car-code change since the 17:52 dev merge: no Pi pull needed.
  Runner pid 16180 (old simq code; restart only when idle to load a9120fd). Queue: c5 unwrap (running, 50 % c0 left
  the road), c5 smoke, c7 hu_mppi, c7 ev_simple_default, c7 ev_mppi resume, then 4 Evader re-runs at prio -1.
  Next: read c7 hu_mppi + the Evader+simple re-runs (5fce9ff + 4a8efd6) -> Friday controller table with J27/J28.
- 19:15 C5 worker (ete-4851-project-93): **Event 2 lane filter in CoppeliaSim done for the sim's reach.** Control loop
  with lane truth at the measured 0.52 s cmd->wheel delay: |y| max 0.23 m (100 %) / 0.10 m (50 %), weave <= 5 deg, 0
  crossings; still calm at 0.60 s, unstable at 0.76 s. Lookahead stays 1.4 (1.7 = fallback launch arg
  `lane_lookahead_per_mps`). Rendered sim cameras are far worse than real daylight and not repeatable: not a camera
  test. Fix d80d434: lane-width unwrap (neighbour-lane frames correct the estimate; no re-lock one lane over).
  50 % sim runs never stop (drivetrain odometry under-reads downhill, known sim artifact). Friday parameters + J31
  in SHARED_NOTES / TASKS.
- 18:25 planner: **Evader never reached HIDE before 50 s in CoppeliaSim (all 12 planner_1208d runs, time_to_hide 50.6-50.8 s)**: re-sent reached goal -> follower backed up every ~4 s. Fixed both sides (e966c4f: Evader DEPLOY_SETTLE, 55; follower succeeds on a re-sent goal it sits on), live before c7_hu_mppi_typ. 55 (match2d split): FLEE 1.5 beats 1.2 (strong short 25 vs 14 %); deploy at 1.5 too would add ~20 pts short -> decided by J31. C5 done (93): lane filter calm at the measured 0.52 s delay, lane-width unwrap fix; daylight test = J32. 93 next: scripted CoppeliaSim opponents at 12 m (worktree; live after C7).
- 18:31 planner: 12 m scripted opponents (93, adf2adf) went live early with a routine merge, during c7_hu_mppi_typ. That batch imported event3_scenarios at start, so it stays 6 m. **Every Event 3 job that starts after 18:31 runs against 12 m opponents** (c7_ev_simple_default, c7_ev_mppi_typ_resume, the evhits/laptop/planner re-runs). Compare them with each other, not with the 6 m batches from this morning. (Log times 18:10/18:25 corrected; they were labelled 18:45/19:10 by mistake.)
- 19:14 planner: **Hunter = `controller:=simple` Friday** (same 6 m scripted Evader: simple 12/12 hits vs MPPI 5/12; J30 +
  NEXT_TESTS D2 say so; MPPI Hunter rows deferred). Codex's default-profile Evader 0/6 at 30 cm is not the car's profile
  (car = typical). But **typical loses too vs 12 m opponents** (codex_1208e MPPI s03 17/30): 11 m hide is inside the 12 m
  LiDAR and the hide-minute flee waits for 8 m (discover_range). match2d bench discover_range 11.5 running; TASKS row for
  hide radius. Queue: c7 ev_mppi_typ_s3 (running), evhits s1/s5 + laptop s3 (simple typical), mppi s1 rerun, hu_simple_12m.
- 19:43 planner: **Evader typical hides 12.5-13 m (0282747)**: CoppeliaSim MPPI typical s3-s6 vs 12 m opponents 1/8, all 8
  hides at 11-12 m = inside the opponent LiDAR, discovered 63-64 s; match2d 84.1 vs 82.5 % (p 0.71, discoveries 216->132);
  discover_range 11.5 not better. **johnny/dev merged (73a9ce6): Pi pull + build before J29.** J27 in: 24.9 Hz, misses
  only after disarmed aborts; Friday default simple for both roles. Queue: hu_simple_12m (running), another terminal's
  runner_reload_placeholder (prio 100, simq 1ff97ec self-reload), then ev_hide13_simple + ev_hide13_mppi (prio 1, seeds 1-6,
  = the decider for 0282747), then the 4 old prio -1 re-runs (now redundant: they load 0282747 too; cancel if still pending).
  Next: read planner_1208g (Hunter 12 m) + planner_1208h_hide13*; if hide13 is not better than 1/8 -> revert 0282747 on dev.
- 20:13 planner: **Plan change (Johnny): no grass tonight. NEW LiDAR + cameras are integrated Wed 12-09 morning, grass tests start right after. Johnny works through Thu late night.** Code freeze (logic) Thu 20:00, settings until the Thu night pack-up. New sensors = new driver/TF/scan checks + camera recalibration (Codex C9 -> J33). Codex resumes 22:53 with _scratch/overnight/codex_prompt_2253.txt: referee fixture, C8 Friday-stack batch, C9.
- 20:17 planner (7c) **checkpoint before /clear**: queue = ev_hide13_mppi running, then evhits s1/s5 + laptop s3 (simple typical, all fixes + hide 12.5-13 m = 6 seeds x 2 heights; read them together with planner_1208h hide13_simple to decide keep/revert 0282747); MPPI s1 rerun cancelled (MPPI not Friday). Codex: Johnny pastes codex_prompt_2253.txt in a NEW Codex chat at 22:53 (referee fixture, C8, C9). If Codex stops before C8 is done, the planner takes C8; C9 waits until Wed 07:00. Workers 55/93 idle after clear; laptop resumes Event 4 docking (prompt in johnny/overnight/RESUME_PROMPTS.md). Open for the next planner run: Hunter 3 escapes vs 12 m (planner_1208g hu_simple_12m: seeds 02 x2, 04_opp30) + seed03_opp17 contact; Johnny's sensor models (new LiDAR + cameras Wed morning) -> bring-up check script in johnny/diagnostics.
- 20:50 worker 55 (handover before /clear): done = 5fce9ff (Evader FLEE 1.5 with simple), e966c4f settle patch (time_to_hide was 50.6-50.8 s), 1359f93 match2d flee_max_speed split bench (FLEE 1.5 > 1.2 by 11 pts strong short).
  Open: evhits ev_simple_fix_s1/_s5 still queued (check time_to_hide << 50 s, wins/hits); ev_simple_settle not queued (planner decides); deploy speed waits on J31.
- 21:12 planner: **Pi static checks (James, f0af6f0) read: stacks healthy, thermal fine, no position drift; base_node crash on IMU jump (`.warn`) fixed by James (213fd84 on dev), cherry-picked to sim/event3.** Any car run before tonight's dev pull would have lost base_node within seconds of a heading jump -> J24 pull + build is mandatory before Wed grass. **Keep 0282747 (hide 12.5-13 m)**: simple typical vs 12 m opponents 10/12 (planner_1208h) + 9/12 (evhits s1/s5 4/4 3/4, laptop s3 2/4) = 19/24 vs 1/8 before; MPPI Evader 0/12 (not Friday). Queue idle. Next: Hunter 12 m escapes (planner_1208g), sensor bring-up check for Wed.
- 21:28 planner: **Keep 0282747 (Evader typical hides 12.5-13 m): simple + typical vs 12 m opponents 19/24** (planner_1208h_hide13 10/12, evhits s1 4/4, s5 3/4, laptop s3 2/4); MPPI Evader 0/12 (not Friday). Every simple loss = seed04 x4 (+ s05/30 once): hide (12.7,-0.9) seen at 12.0 m after 1 m of patrol, flee at ~5 m runs forward through the Hunter. Benches: bench_hide14 (13.5-14 m + max_escape 16.5), bench_esc165 (light lane). Hunter simple vs 12 m Evader 9/12: s02/30 = shots at ~1.0 m centre distance -> **hunter.py shot_back_m 0.07 default (laptop T2 hook, league 82.5 -> 84.7 %), live for hu_simple_s7**; s04/30 = GUARD faces away (laptop T3 row); s02/17 = 12.6 m hide never found. Timelines: simulation/coppeliasim/reports/event3_friday/timelines_1208/. Queue: ev_simple_s7 (seeds 7-10, running), hu_simple_s7 (seeds 7-10, shot_back 0.07). Laptop carries shot_back to johnny/dev with its routine sim/event3 merge (Pi pull before J30). Codex: C8 at 22:53 as planned (Johnny pastes the prompt).
- 21:30 planner: laptop was idle -> sent over Remote Control: T3 (Hunter GUARD outward, match2d twin + league) then T4 (Wed sensor bring-up script sensor_bringup.py + J34; switch to T4 by 23:30). Johnny bought the SAME LiDAR + camera models: C9 now checks the old J19 calibration first. Queue: ev_simple_s7 running, hu_simple_s7 + ev_simple_vs_strong pending.
- 21:35 planner: J31 hedge: event_match EVENT3_MAX_SPEED env; queued ev_simple_cap10 (Evader simple typical at the car's current 1.0 m/s cap, seeds 1-6 x 17/30) to compare with planner_1208h at 1.5. Codex auto-start scheduled 22:55 (_scratch/overnight/codex_start_2255.sh, skips if a Codex run is active). Log times 21:40/21:52 corrected to 21:12/21:30.
- 21:52 planner: Johnny runs J31 Wed. Tonight: queued ev_simple_cap12 (1.2 m/s) next to cap10 so every J31 outcome has CoppeliaSim data; worker 55 = J31 prep (goal_test weave/peak-speed SUMMARY, follower max_lat_accel 2.0 + match2d bench); NEXT_TESTS has the Wednesday order of the day (J24 -> J34 -> J33 -> J25/26 -> J31 -> J29/30 -> J32 by 14:30).
- 23:58 planner (resume after the 5-h limit, 21:55-23:40 lost): **Evader speed decides Friday: CoppeliaSim simple typical vs the 1.0 m/s 12 m Hunter, cap 1.5/1.2/1.0 = 10/7/0 of 12** (planner_1208h / 1208j_cap12 / 1208j_cap10); J29 now sets dashboard Max speed = highest J31 pass (default 1.0 loses). vs strong (1.35 m/s): 0/12. Hunter simple s7-10 6/8: both escapes = GUARD at 75 s too late (-> worker 93 bench guard 70/72 s). bench_hide14 / bench_esc165 neutral (seed04 -> laptop T5 flee away). Codex skipped C8 for C9 (C9 WIP uncommitted in live folder, still active 23:42): **planner runs C8** = simq c8_hu_simple (Hunter s1-6) + c8_ev_simple_s7 (Evader s7-12). 55 asked to finish J31 goal_test (uncommitted since 21:50). Next: read C8, queue twin re-runs of any new loss class.
- 23:58 worker 55: **J31 prep done.** (a) goal_test SUMMARY (max_speed / weave / peak EKF / past goal) + offline test, pushed 5acb80c. (b) follower max_lat_accel 2.0 + match2d twin + bench flag: c9d86b4 on local branch `j31-latcap`, NOT pushed (C8 heavy running; follower is symlink-loaded) -> planner cherry-picks between batches. match2d 1.5 m/s cap on vs off: typical 46/60 = 46/60, strong 29/60 vs 26/60 -> default 2.0 kept. Scratch copy used for (b): C:\Users\johnn\Projects\_scratch\j31_latcap (delete after landing).
- 00:12 planner: (23:58 entry was written at 23:48.) **C8 Hunter simple vs 12 m Evader (planner_1209a_hu, eb37ecd) 10/12**; SEARCH 63-75 s finds the Evader in 0/12 runs, every hit comes after GUARD at 75 s (worker 93 benches guard 70/72 s); losses = seed04 x2. 3 short-opponent hits flag contact with the Evader 0.4 s into the beep (-> worker 55 investigates; timeline pose looks inconsistent). **johnny/dev merged (eb0dcd4): J31 goal_test SUMMARY + lane.py calibrated mount; Pi J24 pull gets them.** Queue: c8_ev_simple_s7 running; then land 55's j31-latcap (max_lat_accel 2.0, local c9d86b4) and re-run Evader seeds 1-6 on it.
- 00:28 planner: **C8 done**: Hunter 10/12, Evader s7-12 9/12 (summaries in reports/event3_friday/planner_1209a_*). **Worker 93: Hunter misses = tracker max_range 8 m + min_points 3 (real car too; C1 ~0.72 deg)**, params added default-off (99e4533). Hunter contacts = scripted-opponent artifact (55, 9b62d43). Landed 55's follower max_lat_accel 2.0 (b1f8736). Queue (all on b1f8736): hu_trk12, ev_trk12, ev_latcap (baseline), hu_trk12_s8. **Next planner: if ev_latcap >= 9/12 merge sim/event3 -> johnny/dev before Johnny's 07:00 J24 pull; if trk12 helps both roles, set tracker max_range 12 default (+ 93's field gate) and add a grass J row.**
- 00:34 planner: **Codex is out of credits** (headless codex exec 00:30: "workspace is out of credits"). C9 (camera kit for J33, uncommitted since 23:06) handed to worker 55; Codex rows C3/C4/C6 are unowned until credits return. Next planner: merge 55's C9 + ev_latcap outcome into johnny/dev before 07:00.
- 01:15 planner: **Tracker 12 m: Hunter simple 12/12 (planner_1209b_hu_trk12) vs 10/12 at 8 m -> dashboard Hunter default `tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24` (setting "Hunter LiDAR tracker reach" 8|12, 161d13a/eac76dc); Evader stays 8 m** (ev_trk12 8/12: seed01 x2 lost as close chases, same path as ev_latcap's seed01 wins; flee waits for 8 m either way). Worker 93's field gate landed (default off, test_tracking 11/11). **J36 (grass, before J30) added; johnny/dev merged (40ba9bf): Pi J24 pull gets it.** Queue: ev_latcap running (s1-3 6/6 so far), hu_trk12_s8, hu_trk12_s10 (fresh seeds 10-15). Codex still out of credits.
- 01:24 planner: **ev_latcap (follower max_lat_accel 2.0, 8 m tracker) Evader simple typical 8/12**: seed04 x2 (known class) + seed05 x2 tagged at 74.4-74.9 s; the same code won seed05 at both heights in ev_trk12 -> run-to-run noise, **keep max_lat_accel 2.0** (real-car J31) and Evader 8 m tracker. Evader with b1f8736 over 24 runs 16/24 vs 17/20 before: watch it; laptop T5 (late flee from the 12.5-13 m hide at ~5 m) is the Evader lever. Queue: hu_trk12_s8 running, hu_trk12_s10 next.
- 01:27 planner: hu_trk12_s8 (seeds 8-9, 30 cm, 12 m tracker): both escapes again (80-81 s) = out of the front half-view, as worker 93's ray audit predicted (< 1 s gain); this class needs GUARD timing, not reach (93's guard 70/72 s bench was not significant). Queue: hu_trk12_s10 running, ev_latcap_s7 (Evader seeds 7-12 on b1f8736 vs C8's 9/12) next. **Next planner: read both; if Hunter s10-15 >= 10/12 keep the 12 m preset; Evader rate decides whether T5 gets more push.**
- 01:46 planner (end of this 40-min session): **Hunter simple + 12 m tracker on fresh seeds 10-15: 12/12 (planner_1209c_hu_trk12_s10; 4 other_contact flags = scripted-Evader artifact) -> keep the dashboard Hunter 12 m preset** (12 m total 24/26; the 2 misses = s08/s09 out-of-view class). Queue: ev_latcap_s7 (Evader seeds 7-12) running. Next: read it (C8 had 9/12 on these seeds); J24 at 07:00 pulls dev 40ba9bf; J36 before J30.
- 04:44 planner (resume after the 5-h limit, 02:06-04:40 lost): **ev_latcap_s7 Evader simple typical seeds 7-12: 10/12** (C8 9/12 on the same seeds; losses seed07 x2) -> Evader on b1f8736 over 36 runs 26/36. **Merged origin/johnny/dev into sim/event3 (f2db0b5; laptop follower axis back-up + tight re-approach only after SUCCEEDED cdb2d2c, Trader prestage 0.8, sensor_bringup, post_fit_check), tests 116 pass; johnny/dev fast-forwarded to it = what J24 pulls at 07:00.** Queue: ev_devmerge (Evader s1-6) + hu_devmerge (Hunter 12 m s1-6) = regression of the merged follower (compare 1208h 10/12 / ev_latcap 8/12; hu_trk12 12/12). Codex (credits back) started 04:52 on C4 (camera detector, sim prio -1); stale C7 row dropped, seam row parked until J22/J23. Next: read both batches; if the Evader drops below 8/12, revert cdb2d2c's axis back-up on dev before Johnny's J29.
- 05:10 planner (7c, interactive; the 04:40 watchdog run did the 04:52 tick): **Johnny is on the car from ~10:00 (not 07:00): J24 pull then.** MPPI answered: not worth daylight (Event 3 sim simple 12/12 vs MPPI 5/12 Hunter, Evader 0/12; Event 4 MPPI = the staging shunts); daylight goes to J31. Assigned (TASKS 0c47612, messaged): **93 = Pi pre-flight** (scratch worktree of johnny/dev, colcon build + headless start of every Friday launch, params vs J rows, report 08:30); **55 = dumb robots in our path** (trader2d car mode --traffic s0-39 + Evader FLEE with a parked Hunter, no deadlock > 15 s, report 09:30). Demo videos (match2d, Friday settings) rendering in the light lane -> simulation/match2d/videos/event3_friday_*.mp4 (render venv _scratch/venv-render; venv-sim has no matplotlib). Queue: ev_devmerge2 running, hu_devmerge2, Codex C4 x2.
- 05:25 planner: **Event 4 blocker (worker 55): with car.launch safety:=true (default) the base_node reflex stops the car ~0.12 m from the post back wall (margin 0.10 m) but the Trader beeps only at 0.03-0.07 m -> no dock can finish on the car** (trader2d car_safe_all s0: 0 trades). Also game_core blocked_for is hard-wired 0 (Trader reorder never fires). Decided: 55 adds base_node `safety_creep_mps` (default 0, Event 4 path 0.10) + wires blocked_for, tests + trader2d, then the traffic table; planner merges to johnny/dev before 10:00. J38 (grass dock, safety on; fallback safety:=false) added 4e39324.
- 05:12 planner: the 04:44 dev merge broke every CoppeliaSim launch (event_match passed an empty `trader_block_layout:=`; first ev_devmerge 0/12 runtime errors) -> fixed 9b190ee (sim harness only; car launch never passes it), dev fast-forwarded. **ev_devmerge2 (Evader simple typical s1-6 on the merged follower) 7/12** vs ev_latcap 8/12 on the same seeds: the follower's axis back-up never fires in Event 3 (only reversing = the same 3.7 s deploy back-out at ~4.5 s in every run, before and after), losses = seed04 x2 + seed05/17 (lost in both) + seed01/17, seed06/30 (swing seeds) -> noise, **cdb2d2c kept**. seed07 (ev_latcap_s7) = 2nd instance of the edge-hide forward-flee class, evidence on laptop T5. Queue: w93 pi_preflight running, then hu_devmerge2 (Hunter 12 m s1-6, compare hu_trk12 12/12), ev_s13 (Evader fresh seeds 13-18 = loss-class census for T5), Codex c4_opponent_capture (prio -1). Codex: C4 since 04:52. **Next planner: read hu_devmerge2 (< 10/12 -> check the follower back-up in Hunter runs with _scratch/overnight/tools/rev_times.py) and ev_s13; Johnny J24 pull at 07:00 gets 9b190ee.**
- 05:58 planner (7c): **johnny/dev = 4a01e6e (Pi pulls this at 10:00):** 55's base_node `safety_creep_mps` (default 0; Event 4 = `car.launch.py safety_creep_mps:=0.10`, no dashboard Trader path exists) + game_core blocked_for wired (Trader reorder now fires) + planner f91847e (base_node cleared 'Safety limit' never -> goal_follower StallBoost was off for the rest of any run after one clip, all events). 141 tests pass (hardware, bringup game, follower, evader, hunter, lifecycle). Live folder NOT fast-forwarded (behind; heavy Event 3 job loads it): ff between batches. **Event 4 gap: the Friday stack (controller:=simple) has never run in CoppeliaSim (event_match refuses simple for the Trader) -> E4N row for 93 after the pre-flight;** James = trader2d held-out seeds 100-199 on 4a01e6e. Event 3 sim is near done: what remains is real-car (J31 speed, J36, J29/J30).
- 06:20 planner: **93 pre-flight of dev 4a01e6e PASSES** (7b3f34b): clean build of the J24 packages, every Friday launch starts its nodes headless, params match (Evader 1.5, Hunter/Trader 1.0, tracker 12/2/15.24, lane lookahead 1.4); only open item = `gpioset` on the Pi (beeper) -> added to J24. 93 now on E4N (native Event 4 with controller:=simple).
- 06:40 planner: **55 traffic table (1dd0d17): robots never deadlock us** (car_creep with traffic 38/40 four trades + exit, 0 contacts; safety on without creep 0/40 = the J38 blocker, fixed by creep). Losses = localization (post-fit jump in DEPART_TURN -> block; DOCK_WAIT_PERCEPTION no timeout; sim localize ON vs launch post_localize:=false) -> laptop T1 (message sent 06:40, due 09:30). **Open for Johnny: Event 4 heat length + missed-post penalty** (traffic adds ~26 s; 0/40 traffic heats inside 3:00). 55 Event 3 parked-Hunter check queued (light lane waiting for memory).
- 07:05 planner: **Johnny: our LiDAR is low enough to see every robot; every other team's LiDAR is below the 8 in blocks.** Both already in the sims: our scan plane 0.1626 m since 805c0bf/36bd972 (12-08 04:46, scene verified on a 17 cm box), and the 17 cm CoppeliaSim opponents = short sensors (scan height 0.15 m). Evader simple typical on the Friday stack (hide13 onward): vs 17 cm 30/42, vs 30 cm 31/42 = height-neutral; match2d vs 12 m typical: open hide (v10) short 71 % vs cover hides (v8.2) ~55 % -> **keep the open 12.5-13 m hide, no code change.** Dashboard: Evader vs typical / strong_short only (J29 note). **Event 3 batches from now on: 17 cm opponents only** (30 cm no longer exists on the field; halves the batch time).
- 07:20 planner: **Cameras moved higher (Johnny).** Cameras are used only by Event 2 (lane.py); Event 3/4 car launches use no camera (C4 detector + fusion stay opt-in, not Friday). The J19 calibration (0.205 m lens height) is now wrong -> J33 is a refit with the measured lens heights (`--lens-height-m`), before J32. Not enabling camera fusion for Event 3: the bench gain vs typical was +2-3 pts and the detector has never run on the Pi.
- 07:40 planner: **Strong opponent = low LiDAR + high stereo camera (robot detection), fast (Johnny).** Our evidence: CoppeliaSim typical profile vs strong (1.35 m/s, sees over blocks) 0/12; match2d v10 strong tall 10 % without our cameras, 48 % with camera fusion (fusion not wired on the car, detector C4 not validated). Queued planner_1209e_strong (heavy, 3 Evader profiles vs strong at 30 cm, s1-6). 55 next: match2d per-sensor see_over + 'strong_hybrid' opponent + profile bench (report 10:30). Live folder ff'd to b776fc5 (heavy lane was idle).
- 07:50 planner: Johnny: **assume our car runs 1.5 m/s safely** (short grass, no slip; J31 becomes a confirmation). **Strong opponent: stereo camera fixed forward, LiDAR front 180 deg only** (rear blind; = match2d strong sensors, now with the LiDAR below the blocks). Sent to 55: opponent at 1.35 and 1.5 m/s, plus deploy 1.5 vs today's split (FLEE 1.5 / else 1.0) on strong_hybrid and typical -> planner decides Friday deploy speed; optional leave-when-it-faces-away variant.
- 08:10 planner: **55 Event 3 parked Hunter (7f14dd5): our Evader re-routes round a parked Hunter every time** (stand-in 120/120, real follower + reflex 116/120); the 4 losses = nose held 0.10 m off a POST by the reflex, forward-only re-plan, sits to 3:00. 55's fix `blocked_detour_s` (steered back-up round what the reflex holds us at) 120/120, Event 4 neutral. **Landed default OFF (08a7b2c, sim/event3 only; no launch arg, so not on the Pi path)**: it is an untested reversing behaviour on the real car for a ~3 % edge case, and on the Hunter it could back away from a stopped Evader. Friday: off unless Johnny has spare grass time after J29/J30 (then 55 adds an Evader-only launch arg + a 5 min post-approach check).
- 07:43 planner (clock check: the 07:05-08:10 entries above were written 06:29-07:07, labels ran ~1 h ahead): **CoppeliaSim Evader vs strong (1.35 m/s, sees over blocks) 0/18 for all 3 profiles** (planner_1209e_strong, 30 cm; tagged 68-76 s, typical lasts longest 72-84 s) -> Friday lever stays 55's match2d strong_hybrid / deploy-speed bench (due 10:30). Evader fresh seeds 13-18 8/12 (losses seed13 x2, seed16 x2), Hunter on dev merge 12/12 (hu_devmerge2); summaries committed. **Follower detour: launch arg `blocked_detour_s` (default 0) through nav2_initial/events/events_car + sim env EVENT3_BLOCKED_DETOUR (38e4557)**; queued A/B ev_detour_on / ev_detour_off (Evader simple typical s1-10, 17 cm) + hu_detour_on (Hunter 12 m s1-6). Codex restarted for C4 at 07:42 -> **out of credits again**; C4 WIP stays uncommitted (Codex's files). Next: read the A/B; if on >= off and Hunter >= 11/12, default `blocked_detour_s:=2.0` in events_car (car) + J row.
- 08:25 planner (7c): **Two planners overlapped again** (watchdog run 07:40 started while this interactive session skipped heartbeats 07:20-08:10; my fault). Reconciling its 07:55 plan: **the CoppeliaSim detour A/B cannot measure anything (no base_node in the sim -> no drive/status safety_stop -> blocked_detour never fires), so on == off.** Cancelled ev_detour_off + hu_detour_on; the running ev_detour_on (planner_1209f, typical 17 cm s1-10) = today's-stack baseline. **Detour stays OFF for Friday** (08:10 decision; launch arg 38e4557 kept at 0). **55 strong_hybrid (2a0732c): Evader vs = typical for every team** (J29 updated); deploy at 1.5 everywhere +18 matches pooled (p 0.044) -> 55 adds `evader_deploy_speed` (default 0) + CoppeliaSim paired run vs planner_1209f, then the planner flips the dashboard Evader preset. Heavy queue after that: 93's E4N.
- 07:51 planner (watchdog run, standing down): agree with 7c's 08:25 entry (written 07:49) - CoppeliaSim has no base_node safety stop, so the detour A/B measures nothing; my TASKS detour row removed, detour stays off. ev_detour_on (running) is 7c's baseline; this run touches nothing else. 7c remains the active planner.
- 08:10 (real clock; entries since ~06:40 were labelled ~15-20 min ahead) planner: **James's desktop had two Claude sessions on one CoppeliaSim** (his 8b auto-resumed from memory notes, overwrote his run script, restarted WSL; both 2-seed Trader runs failed on the empty trader_block_layout = already fixed in 9b190ee on sim/event3). Settled: keep James's original session, close 8b; one simulator owner per machine. **Sim split: Johnny's desktop = Event 3 + benches, James's desktop = Event 4 native (E4N batches) + trader2d;** 93 writes the E4N harness change + 2-seed smoke here, James runs it at scale (TASKS row). ev_detour_on finished 07:58 = today's-stack Evader baseline (planner_1209f, 17 cm s1-10); 55's ev_deploy15 running against it.
- 08:35 planner: **Evader deploy 1.5 FAILS in CoppeliaSim** (55, w55_1209_ev_deploy15 vs planner_1209f: 5/10 vs 7/10; hides 3-4 s earlier, but seed 8 at 1.4 m/s cut 0.3 m closer to the pinwheel block, clipped it, spun, stuck 30 s, seen parked at 63 s). **Friday: deploy stays 1.0, FLEE 1.5** (498a543 evader_deploy_speed stays 0; on the car events_car max_speed 1.0 would cap it anyway). 55: deploy 1.25 on the same seeds + audit block clearance at speed in every Friday Evader run (does FLEE at 1.5 also cut close?) by 10:00.
- 08:50 planner: 55 deploy 1.25 = 7/10, same seeds/outcomes as baseline, hides 1.6 s earlier, seed 8 block margin 0.35 -> 0.22 m -> **Friday deploy stays 1.0** (no gain, less margin on a laggier real car). **Clearance audit (7fba65b, 212 runs): FLEE at > 1.2 m/s never inside 0.15 m (min 0.17, p10 0.67 m) -> no follower change**; 2 slow-corner touches of post (-7.76, 7.76) seed 1/30 cm. 93's E4N smoke hit MSYS path conversion (REPO=/mnt/c -> C:/Program Files/Git/...), resubmitted. 55 next: event_run_report.py (car run logs -> J29/J30/J38/J31 report) + any missing logging merged before the 10:00 pull.
- 08:45 (real clock; the 08:35/08:50 labels above were ~15 min ahead) planner: **johnny/dev = sim/event3 = b83cb3d (Johnny pulls this at 10:00; git pull + colcon build of robot_navigation/robot_bringup/robot_perception as J24).** Includes: laptop T1 Event 4 (PERCEPTION_WAIT_S 6 s back-out/reorder/skip, PostLocalizer turn guard 0.2 rad/s default; **Event 4 needs `game_car.launch.py post_localize:=true`**: odometry-only 0/40 in trader2d, with it + guard 40/40 traffic s0-39), 55's game_go run log (~/logs/game_go_*.jsonl) + `johnny/diagnostics/event_run_report.py` (J29/J30/J38 PASS/FAIL page), Evader deploy_speed option (off), follower detour/back-up recoveries (off). 202 tests pass. Launch default post_localize stays false (game_car also serves other events; J38 sets it explicitly).
- 09:02 (real clock) planner: **E4N works natively (93: 1c848f6 / 03c3449): Trader + controller:=simple, seed 20261201 --n 2 = 4 trades + exit, 0 contacts, but 272-274 s** (trader2d car ~175 s) -> 93 breaks down the ~100 s gap per leg/state by 10:30; James's desktop runs `bash simulation/sim_queue/event4_trader_job.sh e4n_s20 --n 20 --seed 20261201` meanwhile. J38 NEXT_TESTS = full hand-started Event 4 stack incl. game_car post_localize:=true (55, 2f88b47). dev fast-forwarded to sim/event3 31e8505. **Evader s13/s16 losses = T5 class** (flee leg within 6-11 deg of the Hunter bearing): T5 flee-direction lever moved laptop -> 55 (default off, match2d twins + CoppeliaSim paired on seeds 4/7/13/16 + 4 wins); laptop back to Event 4 (grass result reading, Trader timing fixes if 93 finds them).
- 11:30 desktop planner (7c): **handover: the laptop session is master planner from now on** (Johnny at school ~12-19). Checkpoint in SHARED_NOTES "2026-12-09 11:30"; resume_desktop.md now says desktop resume runs do upkeep only. simq idle (runner 14944). 55 and 93 hit usage limits (T5 flee lever unbuilt -> unowned row; E4N timing partial). James's E4N: no traffic 14/14 (270-274 s each), traffic 0/4 (no reflex in the native harness).
- 11:35 desktop resume run (06, upkeep only; 5-h limit runs 09:40-11:10 all hit the limit): briefly queued ev_s19 / hu_s16 before 7c's handover note, **both cancelled unrun**; heavy + light queue empty, runner alive. For the laptop planner (James rerun2 deadlock): trader2d already has mode `car_detour` (car_creep_blk + follower blocked_detour_s 2.0) = ready A/B: `realcar.py --first-seed 100 --seeds 100 --workers 4 --modes car_creep_blk,car_detour`; it needs numpy (venv-sim has none: my light submit died on import, use agv-python or install numpy).
- 12:15 desktop resume run (upkeep only): runner 14944 alive, heavy codex c10 clear_off_v2 running + 3 pending (pi_preflight2, c10 traffic_off/on_v2), light t5_league running. Committed the 3 missing Event 3 summaries (planner_1209f_ev_detour_on 7/10, w55 deploy15 5/10, deploy125 7/10). **For the laptop planner:** car commit 26cc465 (J24/J34/J25/J26 done, J31 1.5 m/s turn FAILS at 0.37 m, 1.2 turn not done, E2 encoder fault -> E1-only odom, J39) is on johnny/dev only; not merged into the live folder while simq runs. J rows still list J24/J25/J26/J34 as waiting.
- 12:58 desktop resume run (upkeep only): runner 14944 alive, heavy + light idle, nothing pending; codex c10 *_v2 x4, claude-t5 twins/league (light), pi_preflight2 all finished. No new Event 3 batches (all summaries already in reports/event3_friday/). **For the laptop planner:** (1) T5 flee-direction row is "In progress, Claude desktop" but _scratch/t5_flee_away untouched since 11:57 and its bench jobs finished 12:10: check if that session stalled. (2) Optional SIM REQUEST row 27 (Hunter guard_outward) not queued: hunter.py has no event_node/launch param or EVENT3_* env for it, so it needs plumbing in event_node + event_match.py first (match2d shows no gain; your call). (3) No Codex run since 11:49 session; C4 WIP files still untracked in the live folder. Heavy lane free for whatever you assign.
- 13:52 desktop resume run (upkeep only): runner 14944 alive. **pf2 ev_fresh_s19 (planner_1209g_ev_s19, Evader simple typical s19-24, 17+30 cm, da99f03): 8/12** (losses s21/17, s23/17, s24/17, s24/30; 17 cm only 3/6), summary committed. hu_fresh_s19 pending, held by the RAM gate (2456 < 2500 MB free). No Codex started (upkeep only; laptop decides). Next: copy the Hunter summary when it lands.
- 14:12 desktop resume run (upkeep only): **pf2 hu_fresh_s19 (planner_1209g_hu_s19, Hunter simple s19-24, 17+30 cm): 10/12 hits** (escapes s22/30 at 84.3 s, s24/17 at 89.0 s; passes 6/12 = 3 other_contact flags (scripted-Evader artifact class) + 1 acceptance_gate reject on s24/30 despite a hit), summary committed. Tracker range is not in the summary JSON (check the pf2 submit line if it matters). Queue now empty, runner 14944 alive. **For the laptop planner:** heavy lane free; fresh-seed census so far Evader s19-24 8/12, Hunter s19-24 10/12.
- 14:55 desktop resume run (upkeep only): runner 14944 alive, heavy = laptop's claude-t5 t5_cop_a60_17 running + 4 t5_cop pending (RAM gate ~2.3 GB free); light idle. No unsummarised Event 3 batches (latest pf2 s19 Evader/Hunter already in reports/event3_friday/). Nothing assigned to desktop; no Codex started.
- 16:35 desktop resume run (upkeep only): runner 14944 alive, heavy + light idle, nothing pending. Laptop's t5_cop paired batch (flee_away_deg 0 / 60 / 45, Evader simple typical, seeds 1,3-4,7,13,15-17) finished 15:40; summary rebuilt from the simq logs: reports/event3_friday/t5_cop_flee_away_paired.json. **Wins base 4/12, a60 4/12, a45 6/12** (17 cm 4/8, 3/8, 4/8; 30 cm 0/4, 1/4, 2/4) = no significant lever; seed04 (all arms), seed07/13/16 mostly lost. No Codex started, no new queue work (laptop plans). Origin/sim/event3 has no push since 789a78c.
- 17:10 desktop resume run (upkeep only): runner 14944 alive, heavy + light idle, nothing pending; sim/event3 in sync with origin (no push since 8093e91), johnny/dev head cee2b25 not merged into live folder. No new J results, no unsummarised batches, no Codex started (last Codex session 11:49). Nothing assigned to desktop; laptop plans.
- 17:55 desktop resume run (upkeep only): runner 14944 alive, heavy idle; light = pf2 trader_block_risk + t2dyield must_complete running, 1 light pending (classify_goto). No unsummarised Event 3 batches, no new J results, no Codex started. origin/sim/event3 has 2 new laptop commits (fc964d5, 197771a) and johnny/dev f2ef84d (not merged into live folder; simq running; live folder has uncommitted trader2d WIP from the t2dyield jobs). Heavy lane free for laptop assignments.
