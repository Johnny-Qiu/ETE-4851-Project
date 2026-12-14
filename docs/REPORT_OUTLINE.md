# Senior project report: outline and where the material is

A skeleton for the ETE 4851 autonomous ground vehicle report (2nd place, 2026-12-11). Each section lists the repo
material to draw from. Figures marked [fig] already exist.

1. **Introduction**: the competition (5 events, `Fall 2026 AV Competition rules Version 3.pdf`), team, result.
2. **Vehicle**: 4-wheel steer chassis (both axles, crab), drive, Pi 5 + STM32, sensors; `johnny/config/*.json`,
   `docs/STRATEGY.md` section 0, `hardware/mechanical/`.
3. **Software architecture**: ROS 2 Lyrical stack (base_node, EKF, tracker, game adapter, event runner, Nav2 /
   simple follower), run files; `ros2_ws/src/*`, `docs/FRIDAY_CARD.md`, `docs/COMPETITION_2026-12-11.md` section 1.
4. **Simulation-driven development**: match2d / trader2d / CoppeliaSim, paired A/B benches; `simulation/*/README.md`,
   `docs/SHARED_NOTES.md` (sim entries), `simulation/match2d/videos/` [fig].
5. **Event by event**: strategy, final setup, result.
   - Race: lane filter, single-axle steering, odometry calibration; `johnny/test_logs/2026-12-11_race_final/`,
     timelines `0854_race_best`, `1210_race_heat`.
   - Hunter / Evader: tracker, shot ladder, Evader timeline; figures `1335_evader.png`, `1357_hunter.png` [fig].
   - Trader: post fit, blind dock, near beep; figures `1055_trader_blind_dock_beep.png`, `1438_trader.png` [fig].
6. **Engineering problems and fixes** (the strongest section): `docs/COMPETITION_2026-12-11.md` sections 3 and 8;
   grass filter video + still `johnny/test_logs/2026-12-11_competition_day/media/` [fig]; battery on the IMU; Pi
   power; block-map margin; GO guard.
7. **Testing method**: grass test cards (`docs/NEXT_TESTS.md`, `docs/EVENING_TESTS_2026-12-10.md`), run logs + timelines
   (`johnny/diagnostics/heat_timeline.py`, `heat_plot.py`, `day_runs_index.py`).
8. **Results and evaluation**: `RUNS.md` (53 runs, 8 heats), per-heat timelines.
9. **Lessons and future work**: `docs/COMPETITION_2026-12-11.md` section 4 (E2 encoder, tag docking, suspension/LiDAR
   mount, camera exposure, Hunter extraction logic, re-check pose at GO).
Appendix: bag archive (`data/2026-12-11_competition_archive/`, USB), replay instructions (section 7 of the record).
