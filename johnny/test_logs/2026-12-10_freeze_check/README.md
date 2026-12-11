# Freeze check of origin/johnny/dev 730cbf0 (2026-12-10 evening, planner Job A)

These are the Claude Code desktop results. The check ran on a clean `git archive` of 730cbf0 in `_scratch/freeze/src`, with its own colcon install base (/opt/agv-lyrical/freeze-check) and ROS domain 89.

- `freeze.sh` (simq 1210-203531, `launch_and_colcon.log`): build OK.
  - `colcon test` ran setup.py unittest: 0 tests, rc 5. This shows nothing, so the suites were rerun with pytest.
  - Headless launch of all 12 FRIDAY_CARD.md lines, with the same method as the 09:12 check: **every line starts**.
  - The only process deaths are the same as at 09:12:
    - no STLink serial port (base_node);
    - no gpiod (beeper);
    - ExternalShutdownException / -6 at the SIGINT that ends each line's test.
- `pytests.sh` (simq 1210-204105): pytest of each package on the freeze build:

| Package | Result | Failures |
|---|---|---|
| robot_hardware | 52 passed | - |
| robot_bringup | 14 passed | - |
| robot_navigation | 7 failed / 418 passed; after 34881e4: **6 failed** / 419 | see below |
| robot_perception | 9 failed / 77 passed | see below |

Failures. All of them are tests that run only under ROS/Linux; none are launch or runtime errors:
- test_event_lifecycle nav_allowed stub had no allow_crab_nav (crab glue 247aa6e, mine). **Fixed** in 34881e4 (test only).
- test_heading_race::test_real_base_blends_trim...: the BaseNode stub has `cmd=(v, wz)`, but base_node has used `(v, vy, wz)` since e213684 (crab steering). The test is stale; the race code is untouched.
- test_simulation_referee (3 tests): the SimpleNamespace stub has no `.friday` attribute since 0e279fc (seeded Friday fields, sim_game_inputs). This is a sim-only node, not on the car.
- J33 camera refit (d66598d front, 86ec715 rear): tests that pin the J19 calibration now fail:
  - test_camera_geometry (front/rear subtests, J19 height/intrinsics);
  - test_calibrate_lane_camera j19 tape centres (1.01/2.04 vs 0.993/1.975 m);
  - test_field_lane (3 recorded-frame cases + occluded rear);
  - test_tile_seams (dark tape among seams, rear low-contrast, J21 frames).

  These replay J19/J21 recorded frames through today's refit. Either the tests need the refit's expected values, or the refit changes what the lane detector reports on those frames. **Race code: planner/owner decides.**
