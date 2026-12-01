# Interfaces: simulation ⇄ real car

The simulation (CoppeliaSim) and the real car must look identical to the navigation stack.
If both sides publish and accept exactly what is listed here, Nav2/MPPI settings tuned in sim run on the car unchanged.
Change this file only on purpose, in its own commit, and log the change in `docs/SHARED_NOTES.md` — both sides depend on it.

ROS 2 **Lyrical** (`/opt/ros/lyrical`). SI units, REP-103 axes (x forward, y left, z up), REP-105 frames.

## Robot facts

Single source: `johnny/config/robot_geometry.json` (wheel diameter 0.108 m, mass 3.9 kg, top speed ~1.64 m/s, ...).
Drive motors: Pololu 37D 24V **10:1 with encoders**, 640 counts per wheel revolution (x4), ~1,886 counts/m nominal.
Event 1 (Tug of War) only swaps in 50:1 motors without encoders; no autonomy code runs in that configuration.
`null` there = not measured yet; do not invent a value — leave a clearly named parameter and say so.
LiDAR pose: `johnny/config/lidar_mount.json` (read by `johnny/lidar_mount.py`).

## Frames (TF)

| Frame | Parent | Published by | Notes |
|---|---|---|---|
| `map` | — | SLAM / localization | |
| `odom` | `map` | SLAM / localization | |
| `base_link` | `odom` | EKF (`robot_localization`) | car's geometric centre, on the ground plane projection |
| `laser` | `base_link` | static TF (`johnny/start_lidar_tf.sh`) | x 0.1397, z 0.188; LiDAR is upside down (roll 180°); yaw from the box test |
| `imu_link` | `base_link` | static TF | BNO055 upside down; firmware remap pending |
| `camera_front`, `camera_rear` | `base_link` | static TF | poses not measured yet |

Sim must use the same frame names and the same `base_link → laser` transform (including the upside-down roll).

## Topics

| Topic | Type | Direction | Rate (real car) | Notes |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | sensor → stack | 10 Hz | frame `laser`, RPLIDAR C1, 12 m max, front use only |
| `/imu/data` | `sensor_msgs/Imu` | sensor → stack | 10 Hz (25 Hz planned) | frame `imu_link`; yaw used, not accel |
| `/wheel/odometry` | `nav_msgs/Odometry` | base → EKF | 10 Hz (25 Hz planned) | frame `odom`, child `base_link`; vx, vy from encoders |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF → Nav2 | 20 Hz | Nav2 `odom_topic` |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Nav2 → base | ≤ 50 Hz | see command meaning below |
| `/camera_wide/front/image_raw` | `sensor_msgs/Image` (bgr8) | sensor → perception | 30 Hz | 640×360, upright (already rotated) |
| `/camera_wide/rear/image_raw` | `sensor_msgs/Image` (bgr8) | sensor → perception | 30 Hz | same; `/compressed` variants also exist |
| `/drive/status` | `std_msgs/String` | base → anyone | — | human-readable state |

### `/cmd_vel` meaning (dual Ackermann, 4-wheel steering)

- `twist.linear.x` — forward speed, m/s (negative = reverse). Clamp to measured top speed.
- `twist.angular.z` — yaw rate, rad/s. The base turns it into **opposite-phase** front/rear steering
  (tight turns); it must respect the measured minimum turning radius.
- `twist.linear.y` — sideways speed for **same-phase (crab)** steering. Reserved: 0 unless a crab mode
  is explicitly enabled. Nav2 MPPI's built-in Ackermann model never sets it.
- No command for 0.5 s → base stops the motors.

## Timing the sim must reproduce

Commands are applied at 50 Hz, but encoder/IMU feedback arrives at **10 Hz** (25 Hz after a firmware change).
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
