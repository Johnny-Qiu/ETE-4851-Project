# Event 4 (Trading Post / Trader): index

Everything Event 4 lives here or is listed here (reorganised 2026-12-09 from johnny/test_logs, johnny/diagnostics and
simulation/coppeliasim/reports). Plan and history: `docs/TRADER_ROADMAP.md`; live status: `docs/TASKS.md` and the newest
Event 4 sections of `docs/SHARED_NOTES.md`.

## In this folder
- `post_fit_check.py` (+ `test_post_fit_check.py`): J37 post-fit check on the car (Pi) or replay of saved scans (laptop).
- `test_logs/` (Event 4 test data; new Event 4 logs go here as `test_logs/YYYY-MM-DD_<short-name>/`):
  - `2026-12-08_event4_realcar/`: trader2d realcar sweeps (LiDAR post fit, prestage heading, stall floor, fresh seeds
    40-79) and `tools/` (gates*.py, rev_trace*.py, gates_blocked.py = follower blocked recovery wrapper).
  - `2026-12-09_dumb_robots/`: traffic table (rival + counter robots), safety creep finding. Its Event 3 half (parked
    Hunter) uses `simulation/match2d/parked_hunter.py`.
  - `2026-12-09_event4_localization/`: PostLocalizer turn guard 0.2 rad/s, PERCEPTION_WAIT_S, post_localize:=true.
  - `2026-12-09_e4n_timing/`: native CoppeliaSim 272 s vs trader2d ~172 s breakdown (legs.py, dock.py).
  - `2026-12-10_known_post_occupancy/`: occupied_posts never set on the car (tracker known_post circle); fix
    `post_occupied_outward_m` (fe4fa5e, default off) + Friday-line bench with the car's rule (parked: 12/20 never exit).

## Elsewhere (code jobs import: not moved, keep the paths)
- Trader: `ros2_ws/src/robot_navigation/robot_navigation/trader.py`, `trader_departure.py`, tests `test_trader_*.py`,
  `config/event_posts.json`, `config/event4_blocks.json`.
- Post fit / localization: `ros2_ws/src/robot_perception/robot_perception/post_fit.py`; real-car glue
  `robot_bringup/game_adapter.py`, `game_core.py`, `launch/game_car.launch.py` (Event 4: `post_localize:=true`).
- 2D sim: `simulation/trader2d/` (trader2d.py, realcar.py).
- CoppeliaSim native (E4N): `simulation/coppeliasim/runtime/trader_*.py`, `lua/trader_opponent.lua`,
  `TRADER_DEPARTURE.md`; reports in `simulation/coppeliasim/reports/event4/` (acceptance JSONs, leg bundles `trader_legs/`).
- Shared by Events 3 and 4: `johnny/event3/game_go.py`, `johnny/diagnostics/event_run_report.py`.
