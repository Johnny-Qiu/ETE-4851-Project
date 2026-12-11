# Hunter / Evader speed benches, 2026-12-10/11 (Claude Code desktop, worker 93)

match2d, paired seeds, pinwheel blocks (coin flip per seed), 12 m LiDAR, random Hunter spawn heading, camera gate off,
clutter filter off, default Hunter (hunter.py unchanged; controller = match2d GoalFollower on the 4WS car).

- `hunter_speed_bench.py` (our Hunter: 1.2 vs 1.6 vs 1.6 with `grip_accel` 2.1), `readout.py`, `hunter.jsonl`, `hunter_readout.txt`.
  Seeds 7000-7059 per cell. Cells: friday17 / friday30 (CoppeliaSim scripted Evader twins), typical (our Evader logic,
  diff drive 1.0 m/s, open hides), strong_short / strong_tall (strong Evader profile, diff drive 1.35 m/s, 17 / 30 cm).
- `RANGE_LIM=hunter` (hunter_lim5.jsonl): the Hunter's LiDAR returns of the Evader are dropped beyond 5 m within
  +-15 deg of the nose, 8 m at >= 60 deg, linear in between (posts/blocks unaffected).
- `evader_lim.py`: hybrid_bench.py with OUR Evader's LiDAR limited the same way.
