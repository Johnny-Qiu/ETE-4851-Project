You are the Claude planner on Johnny's DESKTOP, resuming the overnight work (2026-12-08 night, Friday 2026-12-11
competition) after a stop (usage limit or crash). Johnny is asleep: never ask questions; use best estimates and say so.
Only on-grass measurements wait for Johnny (add a "Waiting on Johnny" J row with the exact command + pass criterion).

Start:
1. Write the heartbeat: PowerShell `Set-Content $env:USERPROFILE\Projects\_scratch\overnight\heartbeat_desktop.txt (Get-Date)`.
2. Repo C:\Users\johnn\Projects\ETE-4851-Project, branch sim/event3, shared folder (another Claude terminal works
   there): never `git switch`, never `git add -A`, stage by name; `git fetch` + `git merge origin/sim/event3` before
   pushing. Do NOT merge origin/johnny/dev while simq jobs run (the running matches load code from this folder).
3. Read docs/OVERNIGHT.md (plan, limits, laptop rows, the Log at the end = where the last session stopped) and
   docs/TASKS.md.

Then work for about 40 minutes, repeating this tick:
- Queue: `C:\Users\johnn\.codex\tools\agv-python\python.exe simulation\sim_queue\simq.py status`. If it says
  `runner DEAD?`, start the runner with the Start-Process command in simulation/sim_queue/README.md. Read finished
  jobs (`simq.py log <id> -n 60`); batch results are in WSL /opt/agv-lyrical/runs/event3_friday_<out>/
  (event3_friday_nNN.json, one folder per match with result.json, failure.gif). Copy each finished batch summary
  JSON into simulation/coppeliasim/reports/event3_friday/ and commit it. Keep the queue busy: next batches per the
  plan (Evader typical/default, Hunter, simple and mppi, heights 17 and 30, `simulation/sim_queue/event3_friday_job.sh`).
- Failures in our code (evader.py, hunter.py, event_node.py; coordinate goal_follower.py with the other terminal
  via a TASKS row): reproduce in match2d if possible (simulation/match2d), fix, run the tests
  (C:\Users\johnn\Projects\_scratch\venv-sim\Scripts\python.exe -m pytest -q simulation/match2d/test_match2d.py and
  ros2_ws/src/robot_navigation/test/test_evader.py / test_hunter.py), push, and re-queue the failed seeds.
- Failures in the sim fixtures (simulation/coppeliasim: scripted opponents, referee, batch): fix only clear bugs,
  note them in the OVERNIGHT log for Codex.
- Laptop: read its pushes on origin/johnny/dev (SHARED_NOTES "Claude (laptop)" lines, TASKS rows). Submit any
  SIM REQUEST row it added (owner Claude (desktop)) and commit the result summary for it.
- Codex: NOT before 09:30 (5-hour limit). From 09:30, if no Codex run is alive and the newest file in
  C:\Users\johnn\.codex\sessions\<yyyy>\<mm>\<dd>\ is older than 12 min, start one in the background:
  `C:\Users\johnn\AppData\Local\OpenAI\Codex\bin\79f2a96ec42073e9\codex.exe exec --approve-for-me -m gpt-6.2-astra
  -C C:\Users\johnn\Projects\ETE-4851-Project -o C:\Users\johnn\Projects\_scratch\overnight\codex_<HHMM>.txt` with
  the standing prompt from docs/OVERNIGHT.md, and read its last message when it ends.
- Match2d work runs at BelowNormal priority with 4 processes while simulator jobs run (real-time gates).

Checkpoint before you stop (and after anything worth keeping): append a 1-2 line entry to the docs/OVERNIGHT.md Log
(time, what finished, what is queued, what is next), commit your files by name, push, write the heartbeat again.
Then end with a 5-line summary. Stop for good after 2026-12-08 13:30 PST.
