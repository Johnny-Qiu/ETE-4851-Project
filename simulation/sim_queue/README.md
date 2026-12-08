# simq: one queue for CoppeliaSim and WSL ROS runs (desktop)

The desktop has one CoppeliaSim (port 23010 + native pacer) and one AGV-Lyrical WSL. Two runs at once break
the real-time gates or kill each other (2026-12-08: a broad `pkill` in one session killed Codex's match).
So every CoppeliaSim run and every WSL ROS launch goes through this queue, and one runner runs them one at a time.

## Submit / watch (any agent, any Python 3, Windows or WSL)

```
python simulation/sim_queue/simq.py submit --owner codex --name c2_batch --timeout 7200 \
    --wsl "source /opt/agv-lyrical/environment.bash && python3 simulation/coppeliasim/runtime/event3_friday_batch.py ..."
python simulation/sim_queue/simq.py submit --owner claude-car --name smoke --no-sim --timeout 600 --wsl "..."
python simulation/sim_queue/simq.py status
python simulation/sim_queue/simq.py wait <id>      # exit code = the job's; prints the log tail
python simulation/sim_queue/simq.py log <id> -n 200
python simulation/sim_queue/simq.py cancel <id>
```

- `--wsl CMD` runs in AGV-Lyrical from `/mnt/c/Users/johnn/Projects/ETE-4851-Project`; `--win CMD` runs in cmd.exe
  from the repo. Source your own ROS environment in the command. Long commands: put them in a script and submit
  `bash path/to/script.sh`.
- `--no-sim` = does not need CoppeliaSim (a ROS smoke test); it still waits its turn, because WSL ROS is shared too.
- `--timeout` seconds (default 2700). A batch of matches can be one job: give it a long timeout.
- `--priority 1` jumps the line (use sparingly). Otherwise the owner served least recently goes next, then the
  oldest job, so a long list from one owner cannot starve the others.
- Write results into the repo yourself (reports, clips); the queue keeps only logs.

## What the runner does

- Before a sim job: CoppeliaSim answers on 23010 and is stopped (started headless if it is not up), and
  `native_pacer.py` is running (started if not). After the job the simulation is stopped again.
- Every job runs with `SIMQ_JOB=<id>` in its environment. At the end (or on timeout / cancel) it kills exactly
  the WSL processes carrying that variable, nothing else; Windows jobs are killed by process tree.
- It does not start a job while ROS processes it did not start are running in WSL, or while the simulation runs
  outside a job (someone is using it by hand): it waits and says so in `status`.

## Running the runner (once per boot)

Queue files: `C:\Users\johnn\Projects\_scratch\sim_queue\` (pending / running / done / logs, runner.log). Not in git.

```powershell
Start-Process -WindowStyle Hidden -FilePath C:\Users\johnn\.codex\tools\agv-python\python.exe `
  -ArgumentList 'simulation\sim_queue\simq.py','run' -WorkingDirectory C:\Users\johnn\Projects\ETE-4851-Project `
  -RedirectStandardOutput C:\Users\johnn\Projects\_scratch\sim_queue\runner.out `
  -RedirectStandardError C:\Users\johnn\Projects\_scratch\sim_queue\runner.err
```

The runner needs `coppeliasim_zmqremoteapi_client` (Codex's agv-python has it). A second `run` refuses to start
while one is alive. `status` says `runner DEAD?` if its heartbeat is older than 90 s; start it again (jobs that were
running are marked `interrupted`, their WSL processes killed).
