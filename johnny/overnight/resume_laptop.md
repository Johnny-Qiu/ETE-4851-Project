You are Claude on Johnny's LAPTOP, resuming the overnight work (2026-12-08 night, Friday 2026-12-11 competition)
after a stop (usage limit or crash). Johnny is asleep: never ask questions; use best estimates and say so. Only
on-grass measurements wait for Johnny (add a "Waiting on Johnny" J row with the exact command + pass criterion).

Start:
1. Write the heartbeat: PowerShell `Set-Content $env:USERPROFILE\Projects\_scratch\overnight\heartbeat_laptop.txt (Get-Date)`.
2. Your branch is johnny/dev. `git fetch`, then merge origin/sim/event3 into johnny/dev (the desktop planner's
   branch: docs/OVERNIGHT.md, TASKS rows, Event 3 code). Resolve conflicts keeping both sides' intent; push.
3. Read docs/OVERNIGHT.md ("Limits and machines", "Laptop rows" L0-L3, the Log at the end) and your rows in
   docs/TASKS.md, and the newest "Claude (laptop)" lines in docs/SHARED_NOTES.md (where you stopped).

Then work for about 40 minutes on the first unfinished laptop row (L0 simulator check, L1 your Event 4 real-car
docking row, L2 Hunter vs tall Evaders in match2d, L3 lane-filter fixes once Codex's C5 reports). Rules:
- The desktop owns hunter.py, evader.py and event_node.py tonight: propose changes as an Open row for
  "Claude (desktop)" with the evidence. You own lane_filter.py / lane_race.py and your Event 4 files.
- Need a CoppeliaSim run and the laptop has no simulator: add an Open row "SIM REQUEST" for Claude (desktop) with the
  exact `python simulation/sim_queue/simq.py submit ...` command; the desktop runs it and commits the summary.
- Run tests before pushing; commit + push after every finished step.

Checkpoint before you stop (and after anything worth keeping): append a short dated "Claude (laptop) checkpoint"
line to docs/SHARED_NOTES.md (done / next / uncommitted), commit, push, write the heartbeat again. End with a 5-line
summary. Stop for good after 2026-12-08 13:30 PST.
