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

## 2026-11-30 — Codex sim work imported to sim/dev (Claude Code, on behalf of Codex)

Files from Codex (copied from its local project folder ~04:49; Codex was still editing, so this is a snapshot):
- `simulation/coppeliasim/`: `build_scene.py`, `validate_scene.py`, `make_map.py`, `probe_target.sh`, `requirements.txt`,
  `lua/base.lua`, `lua/sensors.lua`, `scenes/AGV_Events34_Lyrical.ttt`, `assets/cad_robot_input.ttm`,
  `assets/grass_games_map.stl`, `reports/` (build/contracts/native_smoke JSON, LiDAR and camera PNGs).
- `ros2_ws/src/robot_description/`: Python package (`geometry.py`, `description.py`), `urdf/agv.urdf`,
  `launch/description.launch.py`, `meshes/` (14 CAD STLs + `cad_manifest.json`).
- `ros2_ws/src/robot_navigation/`: Python package (`bridge.py`, `bridge_math.py`, `parameters.py`),
  `config/nav2_initial.yaml`, `launch/nav2_initial.launch.py`, `launch/sim.launch.py`, `test/test_contracts.py`.
- Not imported: Codex's older `agv_sim/` prototype, event ZIP packages, vendored Python deps.

Works in sim (CoppeliaSim only, `reports/native_smoke.json`, `reports/contracts.json`):
- Scene geometry matches `robot_geometry.json` (wheelbase, track, wheel radius, mass); car stays upright.
- Straight drive moves (~0.26 m in the smoke test); 0.5 s command watchdog stops the car.
- LiDAR gives real returns in frame `laser`; wheel feedback, IMU and scan at 10 Hz; QA camera 5 Hz.
- Offline contract tests pass: URDF uses the measured wheelbase/track, laser TF, bgr8 upright images,
  non-finite commands rejected, Nav2 parameter render targets the Lyrical plugin API (Nav2 1.5.3 assumed).
- Turning commands are rejected while the steering lock angle is unmeasured (by design).

Waiting on the turning-radius measurement:
- MPPI `ackermann.min_turning_r` and Smac Hybrid `minimum_turning_radius` are placeholders; `parameters.py`
  refuses to render them while `max_steer_angle_deg_*` / `min_turning_radius_m` are null. No MPPI tuning
  (horizon, samples, critic weights) has been done; Nav2 Lyrical defaults only.
- Model: MPPI built-in Ackermann (front-steer equivalent, `vy_max` 0, no crab); opposite-phase turning is
  represented through an effective half wheelbase once the lock angle is known.
- Request (real-car side): measure steering angle at full lock (front, rear) and the opposite-phase turning radius.

Environment limit:
- The desktop is Windows only. There is no Ubuntu machine or live ROS 2 Lyrical sim host yet, so nothing here
  has run under ROS (`ros_lyrical_runtime_tested: false`, `mppi_tested: false`). The Nav2/ROS side is untested.

- 2026-11-30 (Codex): Added scripts/pi_smoke_test.sh for confirmed Pi Ubuntu 26.04 arm64/Lyrical/Nav2 1.5.2: version/build/per-parameter schema + installed-plugin audit and isolated 20 s inactive headless bringup with PASS/FAIL logs; no hardware/velocity writes, MPPI gate retained; 7 offline regressions and bash syntax passed, Pi execution still pending.
- 2026-11-30 (Codex): Consolidated johnny/config/robot_geometry.json to steering_lock_angle_deg: null (replaces axle-specific angles/manual radius to avoid competing inputs); one later measurement drives URDF limits and both Nav2 radii via L/(2*tan(lock)), gate stays closed now; scene schema/fingerprints synchronized without motion, 13 offline tests + 14 contracts passed; Pi runtime remains pending.

- 2026-11-30 (Codex): Added dependency-free scripts/measure_lock_angle.py (outer FRONT wheel track-centre diameter, --mode front-only/opposite-phase; --write saves only steering_lock_angle_deg). Reads shared wheelbase/track, labels measured-mode and Nav2 opposite-phase radii separately; 6 round-trip/geometry/write tests passed. No physical measurement inserted or hardware accessed; ideal no-slip estimate, not individual-wheel Ackermann calibration.
- 2026-11-30 (Codex): Reviewed sim/dev against INTERFACES.md before requested johnny/dev merge; fixed original-TwistStamped age retention and split REP-103 camera links from optical image frames (pixels/optical pose preserved). 24 unit tests + 14 contracts passed; review in ros2_ws/src/robot_navigation/INTERFACE_REVIEW.md. No hardware/physical-angle changes; Pi runtime/DDS/event autonomy remain pending and MPPI gate stays closed.


## 2026-11-30 � FW9 flashed and archived (Codex, at user's request)

- Complete release: `Updated Files/firmware/fw9_25hz_imu/`; final BIN SHA256 `47443565df8488d5b10bf06295631f715465108709c9c41a69c7450d946705b7`. NUCLEO-F767ZI flash/readback verified, measured telemetry 25.00 Hz at 115200 baud. Original full FW7 flash backup included and matched the archived FW7 image.
- Upside-down BNO055 remap `0x24/0x05` (P7), with one 28-byte Euler-through-CALIB_STAT read. Preserved the FW7 encoder diagnostics and original command/watchdog/actuator code. MATLAB protocol/IMU tests passed, and both encoders responded to user hand movements. All observed motor outputs remained disarmed/zero; no powered driving or servo commands.
- OPEN: absolute compass heading is unresolved: nose north read ~179 degrees, nose west ~87 degrees, magnetometer calibration stayed 0/3 even after user calibration motions. P4-to-P7 did not remove the heading offset. Retain yaw sign -1 for compass CW-positive to ROS CCW-positive, but verify calibration, forward-axis alignment, yaw offset and TF before navigation. Rare ERR=007 UART retries remained; strict failed captures are retained alongside passing captures.
- Canonical build is `Build_FW9.ps1` against the original laptop's unchanged MATLAB R2026a runtime/support objects. The inherited model alone cannot regenerate the FW7 diagnostic insertion. This is not a standalone toolchain archive.
- No Pi/ROS/EKF/MPPI or simulation timing changes/tests were made in this firmware session. Follow-up: reconcile shared telemetry timing and simulator rate with the measured 25 Hz firmware, and validate the Pi bridge/frame/heading calibration before autonomous operation.
