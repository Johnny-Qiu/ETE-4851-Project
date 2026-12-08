# Interfaces: simulation ⇄ real car

The simulation (CoppeliaSim) and the real car must look identical to the navigation stack.
If both sides publish and accept exactly what is listed here, Nav2/MPPI settings tuned in sim run on the car unchanged.
Change this file only on purpose, in its own commit, and log the change in `docs/SHARED_NOTES.md` — both sides depend on it.

ROS 2 **Lyrical** (`/opt/ros/lyrical`). SI units, REP-103 axes (x forward, y left, z up), REP-105 frames.

## Robot facts

Single source: `johnny/config/robot_geometry.json` (wheel diameter 0.108 m, mass 3.9 kg, top speed 1.67 m/s pavement, 1.51 m/s wet grass, ...).
Drive motors: Pololu 37D 24V **10:1 with encoders**, with axle reduction. Use the measured **5,783 counts/m**; do not derive odometry from gearing or the unconfirmed tire diameter.
Event 1 (Tug of War) only swaps in 50:1 motors without encoders; no autonomy code runs in that configuration.
`null` there = not measured yet; do not invent a value — leave a clearly named parameter and say so.
LiDAR pose: `johnny/config/lidar_mount.json` (read by `johnny/lidar_mount.py`).

## Frames (TF)

| Frame | Parent | Published by | Notes |
|---|---|---|---|
| `map` | — | SLAM / localization | |
| `odom` | `map` | SLAM / localization | |
| `base_link` | `odom` | EKF (`robot_localization`) | car's geometric centre, on the ground plane projection |
| `laser` | `base_link` | static TF (`johnny/start_lidar_tf.sh`) | x 0.1397, z 0.1626 (6.4 in, lowered 1 in 2026-12-08); LiDAR is upside down (roll 180°); yaw from the box test |
| `imu_link` | `base_link` | static TF | BNO055 upside down; FW9 remap 0x24/0x05 flashed |
| `camera_front`, `camera_rear` | `base_link` | static TF | poses not measured yet |

Sim must use the same frame names and the same `base_link → laser` transform (including the upside-down roll).

## Topics

| Topic | Type | Direction | Rate (real car) | Notes |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | sensor → stack | 10 Hz | frame `laser`, RPLIDAR C1, 12 m max, front use only |
| `/imu/data` | `sensor_msgs/Imu` | sensor → stack | 25 Hz | frame `imu_link`; use magnetometer-free relative yaw/rate once available; FW9 NDOF heading is unsuitable |
| `/wheel/odometry` | `nav_msgs/Odometry` | base → EKF | 25 Hz | frame `odom`, child `base_link`; vx, vy from encoders |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF → Nav2 | 20 Hz | Nav2 `odom_topic` |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Nav2 → base | 25 Hz command intake | see command meaning below |
| `/camera_wide/front/image_raw` | `sensor_msgs/Image` (bgr8) | sensor → perception | 30 Hz | 640×360, upright (already rotated) |
| `/camera_wide/rear/image_raw` | `sensor_msgs/Image` (bgr8) | sensor → perception | 30 Hz | same; `/compressed` variants also exist |
| `/drive/status` | `std_msgs/String` | base → anyone | — | human-readable state |
| `/race/lane` | `std_msgs/String` (JSON) | lane detector → race_runner | camera rate (~30 Hz) | Event 2; fields below. Real car: Claude's detector. Sim: Codex publishes it from ground truth |
| `/drive/steer_mode` | `std_msgs/String` | race_runner → base | on change, reliable/volatile (re-send at ≥ 1 Hz while racing) | `"4ws"` (default), `"front"`, `"rear"`; see below |

### `/cmd_vel` meaning (dual Ackermann, 4-wheel steering)

- `twist.linear.x` — forward speed, m/s (negative = reverse). Clamp to measured top speed.
- `twist.angular.z` — yaw rate, rad/s. The base turns it into **opposite-phase** front/rear steering
  (tight turns); it must respect the measured minimum turning radius.
- `twist.linear.y` — sideways speed for **same-phase (crab)** steering. Reserved: 0 unless a crab mode
  is explicitly enabled. Nav2 MPPI's built-in Ackermann model never sets it.
- No fresh command for 0.5 s → base releases throttle; physical coast-down follows (this is not instantaneous zero velocity).

### `/race/lane` (Event 2 lane follower, agreed 2026-12-01)

JSON: `{"stamp": float (ROS time, s), "camera": "front"|"rear", "lateral_offset_m": float, "heading_err_rad": float,
"lane_width_m": float, "confidence": 0-1, "tape_distance_m": float|null}`.
- `lateral_offset_m`: + = car LEFT of the lane centre. `heading_err_rad`: + = car pointing LEFT of the lane direction.
  Both in the car's direction of travel: on the reverse leg the rear camera reports them as seen driving backwards.
- `tape_distance_m`: ground distance from the camera to the black turnaround/start tape, null when not seen.
- `confidence` < 0.5 = treat as lane lost. Lane width is 1.524 m (60 in concrete tiles).

### `/drive/steer_mode`

- `"4ws"` (default, Nav2): opposite-phase front/rear as above.
- `"front"`: `angular.z` steers the front axle only, rear held centred (minimum radius doubles to L/tan(lock)).
- `"rear"`: rear axle only, front held centred (Event 2 reverse leg).
- Base keeps the last mode; resets to `"4ws"` on restart and on disarm.
- Implemented in base_node (Claude, 2026-12-01): single-axle yaw rate = v tan(delta)/L, so the same `angular.z` gives
  the same turn in every mode; the lock is per axle, so single-axle minimum radius = L/tan(lock) ≈ 0.79 m.
  `/drive/status` reports `steer_mode`. On the real car `/race/lane` comes from `robot_perception lane_node`.

## Timing the sim must reproduce

FW9 commands are applied at **25 Hz** (every 40 ms); encoder/IMU feedback arrives at **25 Hz**. Sending commands at 50 Hz drops bytes. LiDAR remains **10 Hz**. Physics stepping and wall-clock pacing are independent of these sensor schedules: changing command rate must not slow simulation time.
Sim should publish `/wheel/odometry` and `/imu/data` at the real rate, not the physics rate, or the tuning will
not transfer.

## Ownership (who edits what)

| Area | Owner | Branch |
|---|---|---|
| `simulation/coppeliasim/`, `ros2_ws/src/robot_navigation/` (Nav2/MPPI params, BT, costmaps) | Codex (ChatGPT) | `sim/dev` |
| `ros2_ws/src/robot_description/` (URDF from `robot_geometry.json`) | Codex | `sim/dev` |
| `johnny/`, `ros2_ws/src/robot_hardware/`, `robot_bringup/`, `robot_localization/` (EKF), `robot_perception/` | Claude Code | `johnny/dev` |
| `INTERFACES.md`, `johnny/config/robot_geometry.json` | shared — change only with a note in `docs/SHARED_NOTES.md` | either |
| `docs/SHARED_NOTES.md` | shared log, append only | either |

Need something in the other side's area? Write the request in `docs/SHARED_NOTES.md` instead of editing their files.

Measured turning-circle-equivalent opposite-phase axle lock is 15.84 degrees; derive minimum centre turning radius as L/(2*tan(lock)) (approximately 0.396 m). Individual knuckle angles have not been measured. The sim converts this virtual axle angle into inner/outer angles at the CAD steering pivots and ideal per-wheel rolling speeds; URDF joint bounds use the derived inner angle, not a second measured lock. Crab is disabled. Steering centre-to-lock time J6 is measured at 0.21 s (75.43 deg/s equivalent axle angle), read from robot_geometry.json; up to 0.06 s command/servo-frame latency is separate. Nav2 1.5.2 built-in Ackermann exposes radius only; the sim plant enforces the measured steering rate. Pavement/grass calibration samples and their source are in robot_geometry.json. Retained CAD tire diameter is unconfirmed.
