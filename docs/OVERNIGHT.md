# Overnight autonomous work (desktop)

Johnny sleeps; the Claude planner session (desktop) keeps Codex and the simulator busy, fixes what the runs find, and
stops only for on-grass tests. Plan + log for each night. The morning list of grass tests is the
**Waiting on Johnny** table in `docs/TASKS.md`.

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

## Codex standing prompt (what the planner passes to `codex exec`)

```
You are working unattended overnight under the Claude planner. Branch sim/event3 in
C:\Users\johnn\Projects\ETE-4851-Project (shared folder: never `git switch`, stage files by name, never `git add -A`,
`git fetch` + `git merge origin/sim/event3` before every push). git pull, read AGENTS.md (simulator queue rule!),
the newest "Codex handoff" in docs/SHARED_NOTES.md, and docs/TASKS.md. Do the FIRST Codex row under In progress, else
the first Codex row under Open (claim it first). Do not edit files owned by Claude (johnny/, evader.py, hunter.py,
event_node.py, goal_follower.py, lane_filter.py, lane_race.py): report each finding as an Open row for "Claude" with
seed/time/what happened/evidence path. Every CoppeliaSim run and WSL ROS launch: `simulation/sim_queue/simq.py submit`
then `wait`. Do not ask questions: when something is unknown, pick the best-supported assumption, write it in the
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
