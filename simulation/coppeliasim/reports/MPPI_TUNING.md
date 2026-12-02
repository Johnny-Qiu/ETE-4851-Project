# MPPI simulation tuning — 2026-12-01

Nav2 1.5.2, stock Ackermann model with opposite-phase-equivalent radius 0.3965097842 m; crab disabled. The physical plant reads J6 centre-to-lock 0.21 s from robot_geometry.json and enforces the derived steering rate. MPPI az_max is an approximation, not an exact steering-rate constraint.

Selected profile: `ros2_ws/src/robot_navigation/config/mppi_tuned.json`. Native-paced, truth-localized Windows CoppeliaSim + AGV-Lyrical. Two repeats of each case on each surface; **28/28 PASS**, zero contact steps. Raw metrics and complete candidate values: `mppi_stopped_matrix.json`. Earlier failed candidates are retained in the other mppi_* reports.

| Surface | Passed | Resting goal error max (m / rad) | Obstacle clearance min (m) | RTF range | Command wall-gap p95 max (s) |
|---|---:|---:|---:|---:|---:|
| grass | 14/14 | 0.0937 / 0.0164 | 0.3110 | 0.9859–1.0050 | 0.0685 |
| pavement | 14/14 | 0.0898 / 0.0578 | 0.3103 | 0.9604–1.0131 | 0.0718 |

Cases: 7 m straight, signed 3 m reverse, offset turn, unknown box/full-speed avoidance, U-post staging, full-lock circle and coast. Goal success requires Nav2 success, then final resting pose <0.12 m/rad and speed <0.02 m/s after 0.8 s zero commands. Staging is an ordinary navigation goal; it does not establish successful pocket docking.

The selected candidate uses a 2.4 s horizon (60 × 0.04 s), 1500 samples, vx/wz noise 0.5/0.4, gamma 0.005, PathAlign weight 30, PathFollow weight 7.5 and planner reverse penalty 1.1. Source-derived symmetric speed caps remain 1.51 m/s grass / 1.67 m/s pavement. StoppedGoalChecker uses continuous XY checks, 0.10 m/rad tolerance and 0.05 stopped-speed thresholds. The separate event staging checker is tighter and still needs physical event validation.

Wheel/IMU 25 Hz, LiDAR 10 Hz and both cameras 30 Hz passed stamped-rate and wall-arrival gates; callbacks 20 ms, Newton dynamics 5 ms. Command-gap p95 is a delivery metric, not a direct MPPI CPU execution-time measurement. Nav2 ROS-clock deadline warnings remain in the JSON; inf-Hz warnings under discrete /clock do not measure wall CPU time.

Limits: two repeats at fixed starts, one obstacle layout, ideal truth localization and ideal IMU proxy. This is simulation controller selection, not a real-car safety or competition-win claim. Real EKF, loaded steering, camera perception, full event matches and randomized opponents remain separate tasks.
