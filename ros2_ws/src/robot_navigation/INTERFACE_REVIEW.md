# sim/dev review against INTERFACES.md — 2026-11-30

Scope: all simulation/navigation/description changes since origin/johnny/dev,
including the lock calculator. Static review and offline tests; no hardware
access, motor commands, Pi connection, or MPPI tuning. Target is the confirmed
Ubuntu 26.04 arm64 / ROS 2 Lyrical / Nav2 1.5.2.

## Findings fixed before merge

1. Cached TwistStamped commands retained their arrival time but discarded their
   original ROS stamp. A nearly expired command could therefore remain active for
   another arrival lease. The bridge now checks both original simulation-stamp
   age and monotonic arrival age on every tick, each limited to 0.5 seconds.
   Future-dated commands wait until simulation time catches up.
2. camera_front/rear had optical-axis transforms despite the shared REP-103 link
   convention. The description now keeps camera_front/rear as x-forward/y-left/
   z-up links and adds camera_front_optical / camera_rear_optical children.
   Image and CameraInfo headers use those optical children. The composed optical
   transform exactly preserves each existing simulated camera pose and pixels.

## Contract checks

| Contract | Reviewed result |
|---|---|
| Shared robot facts | Only johnny/config/robot_geometry.json is read; wheelbase 0.225 m, track 0.195 m, diameter 0.108 m; no physical lock inserted. |
| Lock source | steering_lock_angle_deg remains null; production Nav2 render/launch stay gated. URDF uses zero-range inspection steering. |
| Steering command | TwistStamped /cmd_vel; linear.x is speed, angular.z produces opposite-phase steering with L/2 equivalence; crab and spin-in-place are rejected. |
| Watchdog | Original stamp and arrival lease are bounded; nonfinite motion values rejected. |
| Feedback timing | Native wheel/IMU telemetry 10 Hz; command application 50 Hz. Truth-mode filtered odometry uses a 20 Hz deadline accumulator. |
| TF ownership | Default bridge publishes no odom TF or filtered pose; external EKF owns those. Explicit truth mode is a bringup substitute and must not run with EKF/localization. |
| base_link | Ground-plane projection at the car centre, not the elevated chassis origin. |
| LiDAR | Frame laser; shared ground-referenced x/y/z, upside-down roll and calibrated yaw. Scan 10 Hz, 12 m max, car-front-only sector. Unobserved rear rays are NaN and cannot clear a costmap. |
| IMU | Frame imu_link at 10 Hz, synthetic sensor orientation; no new hardware Euler/firmware remap. Acceleration absent flag is set. |
| Cameras | /camera_wide/front/image_raw and rear counterpart; upright bgr8 640x360, saved default 30 fps; matching CameraInfo and optical TF children. QA's 5 fps override is explicitly separate. |
| Navigation odometry | Nav2 uses /odometry/filtered; raw /wheel/odometry uses odom/base_link and encoder-derived twist. |
| Branch ownership | Simulation, description, navigation and requested scripts changed; shared JSON migration was a separate commit with notes; no hardware code or INTERFACES.md edited. |
| Calculator | Uses outer-front-wheel track CENTRE diameter. Front-only rear-axle radius, vehicle-centre path radius and opposite-phase Nav2 radius are labelled separately; --write changes only the angle value. |

## Validation and remaining limits

24 offline unit tests and 14 existing contracts pass; shell syntax and diff
whitespace checks pass. Calculator tests include both angle/radius directions,
both modes, independent outer-wheel geometry, invalid inputs, read-only default
and temporary-file --write behavior. Camera tests verify composed TF geometry;
watchdog tests cover old stamps, stalled simulation time, future stamps and
expired wall leases. All tests are local; no new physical measurement was made.

No unresolved static interface mismatch was found after the fixes above.
This is not Lyrical runtime acceptance: the Pi smoke script still needs running
on the Pi, and intentionally keeps controllers unconfigured. Cross-machine DDS,
live ROS topic rates/latency, actual servo response, tire slip and camera
calibration remain unverified. Synthetic IMU/mass distribution/grass friction are
not physical calibration. The old event 3/4 game logic has not been ported to the
Lyrical foundation. Camera fore/aft poses, intrinsics and raw IMU extrinsics remain
provisional; hardware camera publishers must use their matching optical TF frames
when that part of the interface is brought up. No hardware-side files were changed.

Merge recommendation: merge the initial simulation/configuration foundation with
these explicit runtime/calibration limits; do not present it as competition-ready
autonomy or bypass the unmeasured-lock gate.