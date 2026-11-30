# Shared notes (sim ⇄ real car)

Append-only log both agents read. Newest at the bottom. Keep entries short: what changed, what was measured,
open requests for the other side. Full real-car history is kept by the Claude Code side.

## 2026-11-30 — Starting state (Claude Code)

Robot / hardware
- 4-wheel dual Ackermann, one brushed motor per axle (BTS7960 drivers), 2 steering servos (PowerHobby 190MG, 6 V UBEC).
- Wheel diameter 108 mm. Mass 3.9 kg. Top speed ~1.64 m/s measured (100 % throttle, flying start, hand-timed).
- Encoder ~1820 counts/m (rough; taped-distance re-measure pending).
- Wheelbase, track width, max steering angles, min turning radius: NOT measured yet (null in robot_geometry.json).

Sensors
- RPLIDAR C1, 10 Hz, mounted upside down 0.1397 m ahead of centre, scan plane ~0.188 m. Its 0° direction is not
  verified yet (box test pending, `johnny/diagnostics/lidar_front_check.py`). Front-only use (rear blocked by car body).
- BNO055 IMU upside down. Axis-remap firmware written, not flashed; assumes sensor X → car front (unverified).
- Two cameras, `/camera_wide/{front,rear}/image_raw`, 640×360 bgr8, 30 Hz, upright.

Timing
- Commands reach the motors/servos at 50 Hz. Encoder/IMU telemetry only 10 Hz (25 Hz firmware change planned).

Field / events
- Flat grass. Yellow 4 mm rope: 100×100 ft border, 50×50 ft inner square, centre cross. Four cinder-block U's
  (8 in tall, ~32 in across) at the inner-square corners, ±307 in from centre, may be rotated up to ±20°.
  Field model: `johnny/maps/` (from the STL). LiDAR sees only the blocks (ropes are flat) → cameras for ropes.
- Events: speed race (lane = two black lines, return on black tape line, drive back in reverse), tag,
  hide-and-seek (robots likely hidden inside a U), tug of war.

Known sim-to-real gaps to model
- Nav2 MPPI Ackermann model = front-steer only; real car can turn tighter (opposite phase) and crab.
- LiDAR scan plane is just below the block tops: small pitch makes blocks disappear.
- Steering servos lag/overshoot under rapid changes (ground fix being tested).

## 2026-11-30 — Measured geometry + LiDAR check (Claude Code)

- Wheelbase 0.225 m, track width 0.195 m (tire centre to tire centre). In `robot_geometry.json`.
- Full steering lock = servo travel 400 us each side of centre (dashboard setting). Steering ANGLE at full lock and
  the minimum turning radius are still unmeasured — keep them as parameters.
- LiDAR box test (user, dashboard car-frame view): objects in front and 90 deg right appear in the right places
  relative to the car centre. Current mount transform (`lidar_mount.json`) accepted as correct.

## 2026-11-30 — IMU axis check (Claude Code)

- Unflashed firmware, car level: roll 0, pitch +179 (upside down). Nose up ~20 deg -> roll 0 -> -20.
  Left side up -> pitch +179 -> +150. => sensor X lies along the car's length, Y across, Z vertical (flipped).
  The planned remap (AXIS_MAP_CONFIG 0x24, no axis swap) is the right family.
- Whether sensor X points forward (P4, sign 0x03) or backward (P7, sign 0x05) cannot be read reliably from Euler
  signs near pitch 180. Decide after flashing: nose pointed magnetic north (phone compass) -> heading ~0 = P4 OK;
  ~180 = reflash with sign 0x05. Then check imu_yaw_sign in ~/robot_nav_calibration.json (was -1; likely +1).
- Update: car level, nose turned counterclockwise (from above) -> heading DECREASES = correct compass direction.
  BNO055 heading is the compass direction of sensor X, so the upside-down mount does not flip it. ROS yaw =
  imu_yaw_sign * H + imu_yaw_offset_rad (bridge.py): sign stays -1 (compass CW+ -> ROS CCW+). If X points backward,
  only a 180 deg offset is needed, no reflash. The axis-remap flash only fixes roll/pitch display; optional for 2D nav.
