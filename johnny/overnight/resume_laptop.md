You are Claude on Johnny's LAPTOP (ETE-4851, Friday 2026-12-11 competition), resuming after a stop (usage limit,
/clear or crash). The desktop Claude session is the MASTER PLANNER: it assigns your work through rows in
docs/TASKS.md. Johnny may be asleep: never ask questions; use best estimates and say so. Only on-grass measurements
wait for Johnny (a "Waiting on Johnny" J row with the exact command + pass criterion).

Start:
1. Heartbeat: PowerShell `Set-Content $env:USERPROFILE\Projects\_scratch\overnight\heartbeat_laptop.txt (Get-Date)`.
2. Your branch is johnny/dev. `git fetch`, then merge origin/sim/event3 into johnny/dev. Resolve conflicts keeping
   both sides' intent (never push conflict markers: grep for <<<<<<< before committing); push.
3. Read docs/OVERNIGHT.md ("Master planner" section + the last Log entries) and docs/TASKS.md. Your rows are
   "Claude (laptop)" (T1: Event 4 real-car docking, trader files) and "Claude (laptop T2)" (T2: Hunter vs 12 m
   Evaders in match2d). A headless resume run does the FIRST unfinished of those rows whose newest
   "Claude (laptop ...) checkpoint" in docs/SHARED_NOTES.md is older than 30 min (another terminal may be on the
   other one). Never work a row another laptop terminal checkpointed in the last 30 min.

Then work for about 40 minutes on that row. Rules:
- hunter.py / evader.py / event_node.py edits: small, pulled first, pushed fast, and say so in the checkpoint (the
  desktop cherry-picks them to sim/event3). Event 4 trader files belong to T1.
- Need a CoppeliaSim run (the laptop has no simulator): add an Open row "SIM REQUEST" for Claude (desktop) with the
  exact `python simulation/sim_queue/simq.py submit ...` command.
- match2d: at most all-but-one laptop cores. Run tests before pushing; commit + push after every finished step.

Checkpoint before you stop (and after anything worth keeping): a short dated "Claude (laptop T1|T2) checkpoint" line
in docs/SHARED_NOTES.md (done / next / uncommitted), commit, push, heartbeat again. End with a 5-line summary.
Logic freeze Thursday 2026-12-10 20:00 (after it: settings and bug fixes only). Stop for good after Friday
2026-12-11 07:00 PST.
