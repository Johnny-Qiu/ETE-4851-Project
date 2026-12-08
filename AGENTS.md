# Instructions for coding agents (Codex)

Autonomous ground vehicle: 4-wheel, dual Ackermann (front and rear steering) robot, Raspberry Pi 5 + STM32 Nucleo,
ROS 2 Lyrical, Nav2 with MPPI. Simulation runs in **CoppeliaSim** (required by the course).

Two agents work on this repo at the same time: **you (Codex) own the simulation and navigation side**, Claude Code owns
the real car. Before any task:

0. `git pull` so you are working on the latest repo (Claude Code pushes real-car results and notes there), then
   `git status`: if a previous session left uncommitted work, read the latest "Codex handoff" note in
   `docs/SHARED_NOTES.md`, finish or commit that work first.
   If the user's prompt names a different branch than `sim/dev`, ask which one to use before committing.
1. Read `INTERFACES.md` — frames, topics, `/cmd_vel` meaning, timing, and who owns which folder. Sim must match it.
2. Read the newest sections of `docs/SHARED_NOTES.md` (bottom of the file) — decisions and measured results.
3. Use robot numbers only from `johnny/config/robot_geometry.json` and `johnny/config/lidar_mount.json`.
   If a value is `null`, keep it as a clearly named parameter and say it is unmeasured. Never guess one silently.
4. Read `docs/TASKS.md` (task board) and follow its rules: claim your task (move it to In progress, push) before
   working, edit only your own rows, add requests for Claude Code as Open rows, move finished tasks to Done.
   "Do the top open Codex task" means the first Codex row under Open.

Rules:
- Work on branch `sim/dev`. Edit only your folders: `simulation/coppeliasim/`, `ros2_ws/src/robot_navigation/`,
  `ros2_ws/src/robot_description/`. Do not edit `johnny/` or the other `ros2_ws/src/` packages.
- Changes to `INTERFACES.md` or `robot_geometry.json`: separate commit, and explain why in `docs/SHARED_NOTES.md`.
- Usage limits: save as you go, do not stop early. Commit AND push after every finished step (tests passing), so a
  limit only costs the step in progress. Before a long step, and whenever you stop, append a short "Codex handoff"
  to `docs/SHARED_NOTES.md`: in progress / next step / uncommitted files. A new session starts from that note,
  not from re-reading the whole repo.
- After each work session, append a short dated section to the end of `docs/SHARED_NOTES.md`: what changed, what was measured
  in sim, open questions for the real-car side.
- Nav2 MPPI's built-in Ackermann model is front-steer only with a minimum turning radius; this car can also turn
  tighter (opposite-phase) and crab (same-phase). Say which model and radius you used.
- Real car timing (FW9): commands 25 Hz, encoder/IMU feedback 25 Hz, LiDAR 10 Hz; publish sim odometry/IMU at 25 Hz.
- State which Nav2 version parameters are for, and flag anything that may not transfer from sim to the real car.
- Do not delete files without asking the user.
- **Desktop simulator queue (from 2026-12-08):** every CoppeliaSim run and every ROS launch in WSL AGV-Lyrical goes
  through `simulation/sim_queue/simq.py` (README there): `submit`, then `wait`. Never start CoppeliaSim, the pacer
  or `ros2 launch` in WSL directly, and never `pkill` by name: the runner starts the sim, runs one job at a time
  and kills only its own job's processes. A batch of matches can be one job with a long `--timeout`.
- **Friday 2026-12-11 / overnight work:** the branch for Events 3 is `sim/event3` in the shared folder (two Claude
  sessions work there too): never `git switch`, stage files by name, `git fetch` + `git merge origin/sim/event3`
  before pushing. The Claude planner session writes your next tasks as Codex rows in `docs/TASKS.md`.
