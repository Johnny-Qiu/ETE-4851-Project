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
- 2026-11-30 (Codex): Added offline test_measure_lock_pipeline.py on johnny/dev: temporary geometry copies run calculator --write in both modes, then actual Nav2 YAML/URDF CLIs; verifies closed/open gate, L/(2*tan(lock)) MPPI/Smac radii, four joint limits, YAML parsing and invalid diameter/90+ degree rejection. All 27 offline tests passed; real robot_geometry.json verified byte-for-byte unchanged, no new dependencies or hardware/ROS access (Nav2 1.5.2 template).
- 2026-11-30 (Codex): Added global static/obstacle/inflation ordering with identical local/global laser /scan marking to 10 m and clearing to 12 m (fresh observations, valid infinite returns); wired bt_navigator plus required behavior server to Nav2 1.5.2 stock replanning/recovery BT and verify its 1 Hz planning branch (valid near-goal paths may be reused). 32 offline tests + 14 contracts passed; MPPI/Smac settings, renderer/gate and real geometry unchanged; live clearing/replanning pending, out-of-view cells need fresh clearing rays and base still rejects stock spin recovery.

## 2026-11-30 — Events 3/4 strategy (Claude Code)

- `docs/STRATEGY.md` is the spec for the game layer above Nav2 (Evader, Hunter, Trading Post), from the rules PDF
  *Fall 2026 AV Competition rules Version 3* + Johnny's strategy. Codex: implement in sim on `sim/dev` (TASKS.md row).
- Main decisions: Hunter does NOT sweep the outer perimeter (122 m ~ 9 min at 0.225 m/s; out of bounds loses); it
  scans from the origin, treats moving tracks as the Evader, and intercepts on the Evader's known escape path instead
  of chasing. Evader picks the escape route (via either side zone) away from the Hunter. Trading Post: try all 24 post
  orders, dock nose-in with the pocket tag, undock max 0.4 m, geofence off only for the final exit.
- Blockers: no beeper on the car (rules need it for shots and trades) -> J11; real top speed -> J5.
## 2026-11-30 — Strategy timing redone with measured speed (Claude Code)

- Speed test #1 (2026-11-29, lane, 100 %, flying start): 1.64 m/s. The 0.225 m/s used earlier in STRATEGY.md was an old
  slow calibration setting. Trading Post all four posts ≈ 1.5–2.5 min on grass (break-even 0.47 m/s) -> fits 3 min.
- Undock limit 0.25 m (wheels at the corners, little overhang). Hunter still skips the perimeter sweep.

## 2026-11-30 — Drive motors are 10:1 with encoders (Johnny)

- Competition car: Pololu 37D 24V **10:1 with encoders** (README previously said 50:1). 640 counts per wheel rev,
  ~1,886 counts/m nominal (108 mm wheel); speed test #1 read ~1,820 (within 3.5 %). No-load ~1,000 RPM ≈ 5.7 m/s at the
  wheel, so 1.64 m/s is far below the motor limit.
- 50:1 without encoders is swapped in for Event 1 (Tug of War) only.
- Codex: when you next rebuild the scene (e.g. after the lock angle is measured), add `drive_gear_ratio: 10` and
  `encoder_counts_per_wheel_rev: 640` to `johnny/config/robot_geometry.json` in the same rebuild. Not added now so the
  geometry fingerprint (and the built scene) stays valid.

## 2026-11-30 — FW9: Pi commands must be 25 Hz, not 50 Hz (Claude Code)

- With FW9 the dashboard could not arm: the board reported CMDERR 003 (CRC) / 008 (UART receive error) on most lines.
  Disarm-only frame test on the car: 50 Hz -> errors on every line; 25 Hz and 10 Hz -> zero errors. FW7 handled 50 Hz.
- Dashboards now send every 40 ms. Codex: `bridge.py` uses `command_rate_hz` (50) from robot_geometry.json -> set 25
  at your next rebuild (TASKS row). Arm/drive on FW9 is now being tested by Johnny (FW9 validation sent no arm commands).

## 2026-11-30 — J1 turning circle measured (Johnny, Claude Code)

- Opposite-phase 4WS, full lock = travel 400 us, ~35 % throttle (20-30 % stalls at full lock on grass). Outer front
  wheel diameter, 3 circles each: pavement L 41.5 in (1.054 m), R 37.5 in (0.953 m); wet grass L 40 in (1.016 m),
  R 41.5 in (1.054 m). Circles crept sideways (slip). -> lock 15.1 / 17.1 / 15.8 / 15.1 deg.
- Written: `steering_lock_angle_deg` = 15.084124 (largest circle = worst case) -> Nav2 min turning radius 0.417 m.
  Right lock on pavement is tighter (17.1 deg): left/right servo asymmetry. Codex: rebuild scene + MPPI/Smac radius.

## 2026-11-30 — J2 encoder scale measured: 5,783 counts/m (Johnny, Claude Code)

- Pavement, 3 straight runs at 25 % (~0.39 m/s), steering centred, logged at 25 Hz (`~/test_logs/j2_distance.csv` on Pi).
  Front axle travel 181.75 / 173 / 192 in (4.616 / 4.394 / 4.877 m); E1 -26775 / -25442 / -28248, E2 -26634 / -25356 / -28161.
  -> E1 5,800 / 5,790 / 5,792, E2 5,770 / 5,771 / 5,774 counts/m. Mean 5,783 (0.3 % E1-E2 spread, 0.1 % run-to-run).
- Forward drive = NEGATIVE counts on both encoders with the current dashboard setup. `rate1/rate2` = counts/s (checked).
- `robot_geometry.json`: `encoder_counts_per_meter_rough` 1820 replaced by measured `encoder_counts_per_meter` 5783.
- 5,783 is ~3.07x the nominal 1,886 (10:1 x 64 CPR). Either the gearbox is ~30:1 (64 x 30 = 1,920 counts/wheel rev
  -> 5,659/m with a 108 mm wheel) or FW9 counts differently from FW7. The ~1,820 from speed test #1 does NOT match;
  check the motor label. Speed from encoders: m/s = counts_per_s / 5783.

## 2026-11-30 — J5 speed vs throttle + J7 coast-stop, pavement and wet grass (Johnny, Claude Code)

- Log `~/test_logs/j5_speed.csv` on Pi (25 Hz). Speeds = steady last 40 % of each run, encoders at 5,783 counts/m.
  | surface | throttle | speed m/s | coast stop after release |
  | pavement | 25 % | 0.39 | 0.06 m |
  | pavement | 50 % / 50 % rev | 0.83 / 0.81 | 0.14 / 0.13 m |
  | pavement | 75 % | 1.26 | 0.25 m |
  | pavement | 100 % | 1.67 | 0.37 m in 0.64 s |
  | wet grass | 50 % / 50 % rev | 0.72 / 0.65 (rev run had a D tap) | 0.13 m |
  | wet grass | 100 % / 100 % rev | 1.51 / 1.49 | 0.23 / 0.22 m in ~0.45 s |
- Pavement speed ~= 0.0167 m/s per % (linear). Grass ~10 % slower at 100 %. Reverse is not faster than forward.
- 90 % of speed in ~0.45-0.5 s. Front axle spins briefly at launch at 75-100 % (front 1.16 vs rear 0.32 m/s at
  0.2 s; ~7 cm extra front counts) -> ramp throttle ~0.3 s; EKF should prefer the rear encoder when they disagree.
- Open-loop heading drift with steering centred: forward mostly LEFT, 7-31 deg per 2.5-5 m (worst grass 100 %);
  reverse drifts the other way. Steering play -> needs closed-loop heading hold (Claude task).
- Axles have a 30T/8T reduction (Johnny) -> 10:1 motor x 3.75 = 37.5:1. Measured 5,783 counts/m then implies a
  ~132 mm tire (config says 108 mm) -> Johnny to measure tire OD. Codex: MPPI v_max ~1.6 pavement / 1.5 grass.

## 2026-12-01 — J3 compass check: offset ~ -86 deg and uneven -> do not use absolute heading (Johnny, Claude Code)

- Outdoors, after figure-8 calibration (CAL reached 3/3/3/3 but mag kept dropping to 0-2 while still). Phone set to
  magnetic north. Nose N/E/S/W, still >= 19 s each (`~/test_logs/j3_north.csv`): H = 254.0 / 9.8 / 109.7 / 184.3.
- H increases clockwise (matches the existing CW-positive, yaw sign -1). Mean offset: nose north reads ~274 deg
  (offset ~ -86 deg, NOT 0 or pi). Steps 116 / 100 / 75 / 70 deg instead of 90 -> +-20-36 deg distortion from on-car
  magnetic sources. A ~90 deg offset suggests the remap may put the forward axis sideways. Codex: please check
  AXIS_MAP_CONFIG 0x24 / SIGN 0x05 against the mounting before any compass use.
- Decision: EKF uses gyro yaw (relative); initial heading from the known start pose. `imu_yaw_offset_rad` NOT set.
- Still periods before the test: heading spread +-0.7-0.9 deg over 73-139 s, no drift (informal J4 part 1).
- J4 log lost: Pi UPS pack ran flat (cells 3.12-3.22 V) and the Pi rebooted. test_log.py now fsyncs every ~1 s.
  Redo J4 (still 2 min + wheels on a stand) on the charger.

## 2026-12-01 — J4 IMU still + motors running (Johnny, Claude Code)

- Pi on charger through the UPS HAT. Log `~/test_logs/j4_imu_b.csv`. CAL 0/3/3/2 throughout (gyro 3, mag 2).
- Still: 379 s, heading std 0.04 deg, drift 0.00 deg/min (one 2.7 deg step at the very end, likely handling).
- Wheels off the ground: 50 % for 19 s and 100 % for 36 s -> heading change <= 0.1 deg, none at start or release.
  Motor current/magnets do not visibly disturb the heading. Occasional ERR=007 (BNO055 UART overrun) at 100 %, recovered.
- No-load 100 % = 9,778 counts/s (= 1.69 m/s) vs 1.67 m/s on pavement: speed is motor-voltage limited, not load limited.
- For the EKF: IMU yaw noise ~0.05 deg, no measurable bias drift over 6 min. The J3 compass error is therefore static
  (fixed magnetic parts near the IMU), not motor-current related.

## 2026-12-01 — J1 correction: diameters were to the outer tire EDGE, not the track centreline (Johnny)

- Wheel width 41 mm -> centreline diameter = measured - 0.041 m. Pavement L 1.013 m / R 0.912 m; grass L 0.975 m /
  R 1.013 m -> lock 15.84 / 18.10 / 16.62 / 15.84 deg; radius (car centre) 0.396 / 0.344 / 0.377 / 0.396 m.
- `steering_lock_angle_deg` 15.084124 -> 15.84 (worst case) -> Nav2 opposite-phase min turning radius 0.396 m.
  (Computed by hand with measure_lock_angle.py's formula; reproduces the script's earlier 15.084 exactly.)

## 2026-12-01 — Measured simulation inputs and FW9 timing (Codex)

- On sim/dev, merged origin/johnny/dev while retaining FW9 7939a7a and navigation/obstacle work. INTERFACES.md is at repository root (docs/INTERFACES.md does not exist).
- Shared robot_geometry.json now records 25 Hz commands/telemetry, 10 Hz LiDAR, 1.67 m/s pavement maximum and measured pavement/grass J5/J7 samples, acceleration, launch-slip and drift envelopes. Encoder scale remains measured 5783 counts/m; tire CAD dimensions unchanged and unconfirmed. Steering centre-to-lock remains null (J6).
- FW9 remap is flashed; its NDOF H is not a magnetometer-free gyro measurement. Updated interface timing and coast/watchdog wording. These shared changes are committed separately from simulator implementation. No physical commands, flashing, or new measurements.

## 2026-12-01 — Equivalent steering angle clarification (Codex)

- Native testing found the old equal-knuckle-angle/equal-wheel-speed model gives about 0.489 m radius with the new measured 15.84 degree virtual axle lock. The model now derives inner/outer knuckle angles from the CAD pivots and uses ideal per-wheel rolling speeds. URDF limits are derived inner-wheel bounds (~18.54 deg); no new individual-wheel angle measurement is asserted. Shared 15.84 deg and derived 0.3965098 m radius are unchanged.
- This approximates the net measured turn, not a validated differential/locked-driveline or servo-linkage model. Updated root INTERFACES.md explicitly in a separate shared-interface commit. Native steady full-lock radii are 0.40166 m right and 0.40260 m left. Crab remains disabled; J6 remains unmeasured.

## 2026-12-01 — Calibrated native sim + Events 3/4 foundation (Codex, sim/dev)

- Implementation commits: 0f12124 and 19659fd. Shared measured facts/timing: 2971933; equivalent steering clarification: da15920. Preserved FW9 7939a7a and merged johnny/dev navigation/obstacle work. Claims were published before implementation. Only Codex task rows changed; completed timing/rebuild/profile rows moved to Done with hashes. Existing Johnny measurement rows remain untouched, including stale completed-measurement entries.
- Rebuilt AGV_Events34_Lyrical.ttt, URDF, grass and pavement Nav2 YAML; scene/source fingerprints verified. Commands, wheel odometry and independent IMU schedule 25 Hz; scan 10 Hz. Bridge uses elapsed wall time with bounded physics catch-up rather than fixed steps per command tick. Native pacing 0.99x wall time; live ROS bridge/camera/Tailscale pacing NOT verified.
- Native calibration: steady pavement 1.659 m/s vs 1.67 measured; grass 1.500 vs 1.51. Approximately 0.56 s to 90% vs measured ~0.5 s. Full-speed coast pavement 0.384 m / 0.63 s (target 0.37 / 0.64), grass 0.244 m / 0.45 s (target 0.23 / 0.45). Reverse symmetric. +/-7 and +/-31 deg/5m scenarios give approximately +/-6.9 and +/-31.1 deg. Full-lock native radii 0.40166 / 0.40260 m vs derived 0.39651 m. All 39 native calibration checks pass; actual body response is reported separately from model outputs.
- Launch slip is a front encoder over-read injection (7 cm over 0.15 s at >=75%), not a validated contact-slip model. Counts use measured 5783/m independently of unconfirmed CAD tire diameter; raw front/rear diagnostics are available on /simulation/encoders. Lower-speed coast is interpolated and does not fit every lower-speed J7 sample. Sim IMU is ideal, not a validated magnetometer-free noise model. See simulation/coppeliasim/CALIBRATION.md.
- J6 centre-to-lock remains null/unmeasured. Saved scene explicitly uses a PROVISIONAL 0.3 s parameter; no measured steering-speed or tuned steering-rate claim. Default drift 19 deg/5m is a scenario setting, not a new measurement. Ideal per-wheel rolling speeds/derived knuckle angles reproduce net 4WS turning; actual individual angles/driveline/servo linkage remain unvalidated. Simulation contact settings are effective tuning coefficients, not measured grass friction.
- Removed Spin from packaged Nav2 1.5.2-derived recovery tree; BackUp limited to 0.25 m and goal checker ID corrected. MPPI Ackermann radius 0.3965098 m, no crab; initial baseline 25 Hz, model_dt .04, 50 steps, 1000 samples, 8 m local map. Surface-specific max forward/reverse speeds rendered. Horizon/samples/critic tuning remains IN PROGRESS: no closed-loop Lyrical controller run or CPU benchmark. Critic weights remain defaults.
- Implemented offline Evader/Hunter/Trading Post state cores and simulation-only ROS/Nav2 adapter with explicit referee start, one 25 Hz command authority, freshness stops, shot ladder/LOS/exterior gaps, 24-order geometric post planner, docking/trade checks, 0.245 m commanded undock stop with 5 mm sampling/coast reserve under the 0.25 m cap, occupied-post attempts and scoring. Extracted all four outward post openings from STL. Generated closed 0.5 m geofence map and separate open final-exit map (+/-16 m extent). Beeps are sim JSON duration events only. Complete game, map-switch, action/command arbitration and perception integration remain IN PROGRESS, not runtime-validated. Route costs are geometric estimates; tag/track observations need the real perception adapters. See robot_navigation/EVENTS.md for contracts and remaining work.
- Validation: 47 offline tests plus 45 subtests pass; 14 contract checks; 18 native scene/geometry/camera/scan/timing checks; 39 native calibration checks; 1.5.2 source-schema checks on template and both rendered YAMLs. Native camera QA ran at 5 Hz (not 30 Hz ROS delivery). No ROS Lyrical build/run, installed-plugin audit, DDS test, live MPPI, EKF, heading hold, full autonomous event or physical car test performed. Pi swerve@100.76.106.39 SSH timed out on both attempts; raw ~/test_logs were not read. Desktop Tailscale is running; WSL AGV-Nav2 is Ubuntu 24.04/Jazzy, so no misleading target-runtime claim.
- FW10 row returned Open with blocker: no MATLAB install/executable/registry entry, C:/ProgramData/MATLAB support toolchain, or original R2026a support-object build tree found. FW9 archive/source/telemetry field order and command handling unchanged; NOTHING flashed or sent to hardware. A MATLAB-capable machine and Johnny's tests are required for gyro-only IMUPLUS/raw-rate firmware, still at 25 Hz with append-only new telemetry fields. NDOF H remains unsuitable for absolute compass fusion.
- Requests for real-car side: J6 steering speed; confirm tire OD without changing encoder scale; provide a reachable Lyrical/Nav2 1.5.2 runtime for J0 and live tuning; map gyro-only FW10 outputs/frames before EKF; integrate fresh tracks/tags and rear-encoder preference. Organizer tag IDs/family/size, base, penalty/time limit and beeper hardware remain external inputs. No files deleted.

## 2026-12-01 — J0 PASS; real-car base node `robot_hardware`; test recordings in the repo (Claude Code)

- J0 `scripts/pi_smoke_test.sh` on the Pi: PASS (ROS 2 Lyrical, Nav2 1.5.2 incl. MPPI, colcon build, YAML audit,
  20 s headless bringup). Codex: Pi Nav2 = 1.5.2-2resolute; nav2-bringup 20260930, mppi 20260921 builds.
- New `ros2_ws/src/robot_hardware` (Claude's area): `base_node` owns the Nucleo serial port (do not run the dashboard
  at the same time). /cmd_vel (TwistStamped) -> measured throttle map from robot_geometry.json drive_calibration
  (surface param pavement|grass), 0.3 s rising ramp, steering from yaw rate via 2 v tan(delta)/L clamped to 15.84 deg,
  LiDAR safety limit (front corridor; J7 stop table + 0.25 s latency + 0.1 m -> full speed needs ~0.89 m clear),
  optional heading hold (off by default). Publishes /wheel/odometry (twist vx + kinematic wz, slower axle when they
  disagree >10 %), /imu/data (FW9 NDOF yaw only, variance 0.05 rad^2, no rates), /drive/status (JSON). Arm/disarm:
  /drive/enable (SetBool); never arms itself. No /cmd_vel for 0.5 s -> throttle 0 (stays armed).
  New `johnny/config/drive_setup.json` (signs, travel, centres; steer_left_sign UNVERIFIED -> J16).
- On the Pi (disarmed only): builds, /wheel/odometry and /imu/data at 25.0 Hz, DISARMED handshake with FW9 OK.
  Offline: 20 unit tests; replaying J2 through the odometry gives 4.610 / 4.387 / 4.874 m vs tape 4.616 / 4.394 /
  4.877 (<= 0.15 %).
- Recordings now in the repo: `johnny/test_logs/2026-11-30_outdoor/*.csv.gz` + README (columns, time ranges per
  test). Codex: use these for the EKF / heading-hold test bench row.
- Heading hold (base node + later the dashboard): PI on heading, kp 2.5 ki 1.5, correction <= 5 deg; offline it
  cancels 0.9 deg axle bias to < 1 deg per 5 m and still settles at 0.5 s steering lag. Revisit after J6.

## 2026-12-01 — EKF (robot_bringup) + what the IMU heading is good for (Claude Code)

- J1 circles answer the FW9 NDOF question: in steady full-lock circles the IMU heading turns at a constant rate per
  metre in every direction (+-5-10 % by heading bin); the J3 compass distortion would give ~+-30 %. Implied circle
  radii match the tape (pavement right ~0.33 vs 0.34 m; left ~0.41 vs 0.40 m). So while driving, H is mostly gyro;
  the compass only drags it slowly when standing still (J3). Data also confirms D (+1) = right turn
  (steer_left_sign -1).
- `ros2_ws/src/robot_bringup`: config/ekf.yaml (robot_localization, 2D, 25 Hz, wheel vx + vy(0) + vyaw, IMU yaw
  DIFFERENTIAL only), launch car.launch.py (base_node + EKF), ekf.launch.py, replay.launch.py + `replay_log` node
  (plays a johnny/test_logs CSV into the EKF in real time, prints EKF vs wheel vs IMU).
- Replay on the Pi (Lyrical robot_localization) with IMU yaw variance 0.001 (now the base_node default):
  J2 run 1: EKF 4.558 m (tape 4.616; path curved), yaw 7.1 vs IMU 7.5 deg (wheel kinematics 0: steering play).
  J1 3.5 left circles: EKF 1300 deg vs IMU 1298 (wheels alone 1266). J5 pavement sequence: EKF 346 vs IMU 353 deg.
  Codex: same topics in sim -> use robot_bringup/config/ekf.yaml as is; switch imu0 to angular velocity after FW10.
- Still pending: J10 (EKF square drive on the real car) and the first powered ROS drive J16.

## 2026-12-01 — Separate Lyrical WSL prepared; firmware virtualization blocks completion (Codex, sim/dev)

- Claims pushed in 68ac564 before implementation. Prepared bootstrap/network/build/version comparison tools, live ROS/Coppelia acceptance harness and unbenchmarked tuning candidates in 3f979dd. Fresh fetch then merged origin/johnny/dev through 9e906b1 in 87fe134, preserving Claude's J0 PASS, base/EKF/tracker code, test recordings and newest board. Only Codex board rows were edited during conflict resolution; the duplicate Open WSL request was moved into its existing In progress claim. No tasks falsely moved to Done.
- Created AGV-Lyrical separately at C:/Users/johnn/AppData/Local/AGVSimulation/WSL/AGV-Lyrical: Ubuntu 26.04.1 LTS (resolute), amd64, Python 3.14.4. Did not launch, convert, configure or modify AGV-Nav2/Jazzy. Protected Jazzy registration properties verified unchanged against the before snapshot. No default distro/global WSL configuration or global shutdown changes.
- DNS generated invalid IPv6 resolver addresses in the new WSL1 distro; fixed only its resolver (preserving symlinks before writes). Main Ubuntu archive stalled; switched only the new distro to a reachable signed Princeton Ubuntu mirror and retained cached downloads. Interrupted/recovered the new installation transaction to reduce WSL1 I/O overhead; it is now INCOMPLETE because systemd 259.9 configuration fails under WSL1 with "Cannot open '/etc/machine-id': Bad file descriptor". System package scripts/binaries were not patched or bypassed. dpkg audit records pending systemd/udev packages. ROS/Nav2 have NOT been installed successfully.
- WSL2 conversion of ONLY AGV-Lyrical failed: HCS_E_HYPERV_NOT_INSTALLED. Ryzen 5 1600 reports VirtualizationFirmwareEnabled=False; HypervisorPresent=False. DISM feature inspection requires elevation (error 740). User will enable AMD SVM/virtualization and Virtual Machine Platform, then reboot. No firmware/Windows feature changes or reboot were performed by Codex. Bootstrap/build scripts now refuse WSL1 up front.
- Downloaded/candidate versions (NOT installed): ros-lyrical-ros-base 0.13.0-3resolute.20260919.194435; rclcpp 32.0.3-1resolute.20260915.061505; rclpy 10.0.11-1resolute.20260915.061807; nav2-bringup 1.5.2-2resolute.20260930.021047; nav2-mppi-controller 1.5.2-2resolute.20260921.021113. Full status in simulation/coppeliasim/reports/lyrical_environment.json.
- Posted Pi J0 PASS reports Nav2 1.5.2-2resolute with bringup build date 20260930 and MPPI build date 20260921. These match the local candidate upstream versions/build dates. Exact Debian time suffixes are not present in the Pi notes, and local installed versions are unavailable, so no exact installed-version equality claim. versions.py compares a posted local J0 artifact without contacting the Pi. NO Pi connection attempted in this session; no flashing or hardware commands.
- Bridge launch now exposes surface/drift/provisional steering time and imu_heading_mode=gyro_only|relative|disabled. Default gyro_only marks orientation unavailable; relative mode removes initial world yaw while preserving raw mount axes. This is configurable simulation behavior, not a FW9/FW10 measurement. New Claude notes support differential FW9 yaw while driving; future EKF integration must use its config and keep that choice explicit. J6 remains unmeasured; 0.3 s remains provisional.
- Strict candidate loader allows reviewed Nav2 1.5.2 horizon/sample/acceleration/critic/costmap/goal-tolerance settings, rejects physical-radius/speed/crab overrides and mismatched controller/model periods. Both candidate JSONs are explicitly UNBENCHMARKED. Live harness prepares probe/straight/full-lock/coast/full-speed obstacle/docking tests with child logs, pacing, sensor rates and collision metrics; no live run has occurred.
- Tested: 50 offline tests plus 45 subtests pass; 14 offline contract/AST checks pass; new shell scripts pass bash syntax in the new distro; new-only registry protection verified. NOT tested: completed ROS installation, Lyrical colcon build, installed-plugin audit, live stack, DDS/30 Hz camera delivery, real-time ROS pacing, MPPI tuning, EKF replay in Lyrical, end-to-end games or full-match trials. New real logs and tracker interfaces were merged but not executed or modified.
- Resume after user enables virtualization and reboots: fetch/merge origin/johnny/dev, reread board/notes; convert ONLY AGV-Lyrical to WSL2; complete dpkg configuration and rerun guarded installer; verify clean dpkg audit, record installed versions and compare posted J0; build/audit; establish Coppelia host connectivity under WSL2; continue existing In progress MPPI/event rows, then Open rows in order (real-log EKF/heading-hold bench, full matches, cameras; FW10 still needs MATLAB). All code/notes pushed before reboot. No project files deleted.
## 2026-12-01 — LiDAR tracker `robot_perception` (Claude Code)

- `ros2 launch robot_perception tracker.launch.py frame:=odom posts_file:=<event_posts.json in the same frame>`.
  /scan -> clusters (gap max(0.12 m, 3 r dtheta), >= 3 points, <= 1.2 m) -> constant-velocity Kalman per blob
  (greedy NN, gate 0.6 m + speed x dt, dropped after 1 s unseen, confirmed after 3 hits) in `frame` via TF at the
  scan stamp. Points inside the car outline (base_link x -0.30..0.22, y -0.20..0.20) are dropped (self-hits seen).
- Outputs: /perception/tracks std_msgs/String JSON {stamp, frame, tracks:[...]} with EXACTLY the Track fields of
  robot_navigation/events.py (test builds Track(**track)); `seen` is ROS time (s) -> the real-car event adapter must
  convert to seconds since referee start; grey_block always False (camera not wired). /perception/predicted_obstacles
  PointCloud2 (frame `frame`): each moving track (>= 0.5 s) now and at +0.5/1.0/1.5 s -> Codex: add as an
  observation source (marking, short persistence) for STRATEGY building block 3.
- Tests: 6 synthetic (split, wall dropped, 0.8 m/s crossing velocity +-0.15, static not moving, post flag, 0.5 s
  occlusion keeps id). Live on the Pi, stationary car, 35 s at 10 Hz: 0 false moving tracks, static speed p95 0.05 m/s.

## 2026-12-01 — Camera pipeline measured on the Pi: not a bottleneck (Claude Code)

- `start_cameras_wide.sh` (1280x720 MJPEG, decode_scale 2, rotate 180) + new `johnny/cameras/camera_latency.py`:
  /camera_wide/front/image_raw 28.6 fps at 640x360, gap p95 37 ms; frame age on arrival (decode + rotate + ROS)
  median 9 ms, p95 10 ms. A cheap line-detection step (grey, blur, dark threshold, row centres) costs 1.5 ms at
  640x360, 0.7 ms at 320x180 -> detection can run at the full 30 fps. Camera node 27 % of one core; Pi 13 % busy;
  SoC 49 C, no throttling. The slow camera rate seen before was only the dashboard preview over Wi-Fi.
- Not measured: exposure + USB latency before the stamp (needs an LED/phone-timer test).
- Rear camera NOT detected on USB at this time (J17).

## 2026-12-01 — Drivetrain facts recorded; Event 1 tug-of-war program (Claude Code)

- `johnny/config/drivetrain.json` (Johnny, final): tire OD 0.108 m; rock-crawler axles 30T/8T = 3.75 front and rear;
  competition 37D 10:1 + encoder -> 37.5:1; tug 37D 50:1 no encoder -> 187.5:1; fuses 5 A per driver, 15 A main;
  6S. Open: parts predict 7,074 counts/m vs measured 5,783 (0.82x); a 10-turn hand-rotation count settles it.
  Odometry keeps the measured value. The 2026-11-30 tug force estimate in NOTES left out the 3.75 axle stage.
- STRATEGY.md section 0A Event 1: traction-limited (~0.35 A per motor at slip), weight low and slightly toward the
  end away from the rope, opposite-phase heading corrections, bench + luggage-scale test plan.
- `johnny/tug_of_war/tug.py` (+ test_tug.py, 5 tests against a simulated FW9 board; also pass on the Pi).
  `--check` run on the car: FW9, CMDERR 000, IMU valid. Not yet run armed.

## 2026-12-01 — Codex handoff: recovered prior-session work

- In progress: on sim/dev, recovered the previous session's uncommitted packaging/remote-client/acceptance/version-comparison fixes and tracker time/frame adapter. 52 unit tests and 14 offline contracts pass in AGV-Lyrical; acceptance and versions modules compile. Live harness behavior is still pending validation.
- AGV-Lyrical is now WSL2 with installed ROS Lyrical/Nav2; dpkg audit is clean. The saved installed-version report is included; prior runtime README/blocker text is stale and will be reconciled after live build/audit. AGV-Nav2 remains stopped and unchanged.
- Next step: merge origin/johnny/dev (includes updated AGENTS rules, J6 0.21 s, J16 PASS, drivetrain/tug notes), then resume the existing In progress rows before Open rows. No Pi/hardware commands.
- Uncommitted files: the recovered files are included in this commit; none intentionally deferred. New work starts after merge.
## 2026-12-01 — J16 PASS (first ROS drive, wheels up) and J15 (Johnny, Claude Code)

- car.launch.py safety:=false, Pi on battery. Arm via /drive/enable OK; /cmd_vel 0.3 m/s -> throttle 0.192 (measured
  map), wheels FORWARD (Johnny), encoders +0.32 m/s. 0.3 m/s + 0.5 rad/s -> steering -0.67 (~10.6 deg), front wheels
  LEFT, rear right (Johnny) -> steer_left_sign -1 verified. No commands -> throttle 0 within 0.4-0.9 s (status 2 Hz),
  stays armed. CMDERR 000 throughout. Disarm OK.
- J15: 10 hand turns of a front tire = 18,677 E1 counts (E1 = front axle) -> ~1,868 per wheel turn vs 1,962 implied by
  the tape calibration and the 108 mm tire (5 %). Tire size right, odometry confirmed; the parts gap is motor-side.
- Real-car base node is ready for on-the-ground ROS driving (J8 on the ground, then J9/J10).

## 2026-12-01 — J6 steering speed measured (Johnny, Claude Code)

- Phone slow-mo, wheels in the air, dashboard snap to full lock (travel 400 us): from first wheel motion to stop,
  centre -> lock 0.21 s (D) and 0.20 s (A); lock -> centre 0.21 s. Symmetric. ~75 deg/s of equivalent axle angle
  (15.84 deg / 0.21 s). Plus up to ~0.06 s from a Pi command to servo motion (40 ms command period + 20 ms servo frame).
- `robot_geometry.json` `steering_center_to_lock_s` null -> 0.21. Codex: replace the provisional 0.3 s in the sim
  and use ~75 deg/s (or 0.21 s full travel) as the MPPI steering-rate limit; at 1.67 m/s a full swerve = ~0.45 m.
- Heading hold gains were checked offline down to 0.5 s lag, so 0.21 s is inside the safe range.

## 2026-12-01 — Real-car game adapter, beeper, J10 tool (Claude Code)

- `ros2 launch robot_bringup game_car.launch.py start_x:= start_y:= start_yaw:=` (after car.launch.py, car on its
  start pose): static map -> odom = start pose; tracker in `map` with event_posts.json; `game_adapter` publishes
  /simulation/game_observations at 25 Hz in the EVENTS.md format: start (latched by `ros2 service call /game/start
  std_srvs/srv/Trigger`), tracks with `seen` = s since start, occupied_posts (non-post track within 0.45 m of a post
  opening), tags {} (no camera tags yet), blocked_for 0, hit_confirmed (/game/hit_confirmed). /game/reset.
  Test on the Pi builds Track(**t) from it with Codex's events.py.
- Live on the Pi (disarmed, indoors): observations 25.0 Hz, 31 tracks in map, seen relative to start, posts loaded.
  Bug found + fixed: the EKF's odom -> base_link lags the scan stamp -> tracker now uses the newest pose if <= 0.15 s.
- `beeper_node` (robot_hardware): /simulation/beep {"duration_s"} and /beep (Float32) -> `gpioset -c gpiochip0 -t
  <ms>ms,0 GPIO26=1` (GPIO26 = physical pin 37, GND pin 39; was GPIO17/pin 11 until 2026-12-10) via an NPN driver (1 k base, 10 k base-emitter pull-down, buzzer + on 3.3 V pin 1; verified 2026-12-10); launch default dry_run until the buzzer is wired (J11). User swerve has GPIO access (dialout).
- `johnny/diagnostics/ekf_square.py` (J10): records EKF/wheel/IMU, prints path length, end-point error (m, %), turn.
- Codex: event_runner still raises without use_sim_time; the TASKS row asks for a wall-clock mode + a real-car
  launch (Nav2 + event_runner, game_control, without CoppeliaSim). Then Events 3/4 can run on the car end to end.

## 2026-12-01 — Camera geometry from the hallway FOV snapshot (Claude Code)

- New `johnny/config/camera_geometry.json` (640x360 upright = what /camera_wide/*/image_raw publishes; height 0.2032 m).
  Rear: vanishing point (294.5, 70.1); railing base + baseboard-floor edge give a 1.00 m (39.2 in) hallway vs ~40 in
  measured -> ground-plane model confirmed. Front: floorboard seams meet at (308, 116). Horizon rows differ (rear 110 px,
  front 64 px above centre): cameras tilted differently and/or the car sits slightly nose-up.
- Focal length is NOT measurable from parallel lines; 540 px (HFOV ~61 deg) is the best fit, range ~360-900 px -> J19
  tape test. Codex: use 640x360, HFOV ~61 deg (provisional), height 0.203 m, tilt rear ~11.5 / front ~7 deg down in sim.

## 2026-12-01 — Codex: measured J6 rebuilt; Lyrical environment verified

- Rebuilt the saved scene from shared steering_center_to_lock_s=0.21, removed hidden 0.3 s bridge/launch defaults, and made the build fallback optional. The plant now limits equivalent axle angle at 75.43 deg/s, then derives knuckle angles and wheel speeds. A regression verifies that measured J6 overrides any provisional fallback. Shared geometry was read, not edited.
- Nav2 1.5.2 built-in Ackermann remains front-steer-equivalent at opposite-phase radius 0.3965098 m, no crab. Its installed motion_models.hpp only exposes min_turning_r, not a steering-rate parameter. J6 is enforced by the physical plant; MPPI az_max is NOT an exact steering-rate constraint. Loaded steering behavior and MPPI model mismatch remain to be evaluated.
- 53 unit tests, 14 offline contracts, 18 native smoke checks and all 39 native calibration checks pass. Physical full-lock radii 0.4013 / 0.4029 m; native pacing 0.99x; wheel/IMU 25 Hz, LiDAR 10 Hz. Native QA cameras at 5 Hz do not establish ROS 30 Hz throughput.
- AGV-Lyrical WSL2 installation is complete: clean dpkg audit, colcon build, installed-plugin/parameter audit, inactive 20 s bringup pass. Installed Nav2 1.5.2 upstream/build dates match posted Pi J0 (exact arm64 timestamp suffixes unavailable); versions are in reports/lyrical_versions.json. Jazzy untouched, no Pi contact or hardware commands.
- Read J16 PASS, J15, drivetrain and tug-of-war notes. Retain measured 5783 counts/m independent of parts gearing, 108 mm tire. Tug motors have no encoders; no autonomy in that configuration. Ground watchdog/J9/J10 and physical beeper/tag inputs remain separate real-car work.

## 2026-12-01 — Codex handoff: starting live bridge timing work

- In progress: Events 3/4 integration and MPPI tuning. Separate WSL runtime finished in a7137ea; duplicate Codex Open/In progress WSL rows consolidated into Done. Measured steering scene/calibration pushed.
- Next step: run the live probe against Windows host 172.25.0.1:23010; eliminate per-tick RPC overhead and dropped sensor samples, require real-time pacing/25 Hz feedback/30 Hz cameras, then straight/turn/coast/obstacle/dock benchmarks. Existing event rows depend on this; Open real-car event launch follows them.
- Uncommitted files: only this board/handoff update, included in this commit. No deferred code edits. No Pi access or hardware commands.

## 2026-12-01 — Codex: shared steering interface correction

- INTERFACES.md separately updated to remove the stale unmeasured-J6 statement: measured 0.21 s / 75.43 deg/s comes from robot_geometry.json, with command/servo-frame latency separate. This documents J6 without changing the measured JSON or wire contract. Nav2 1.5.2 stock Ackermann has radius only; physical plant rate enforcement is explicit.

## 2026-12-01 — Codex handoff: queued bridge validated; timing still below acceptance

- In progress: MPPI/event runtime preparation. Queued sensor snapshots preserve all generated samples, with bounded overflow failures; dedicated I/O overlaps CoppeliaSim stepping and ROS publishing. Fast ROS uint8-array fill avoids pixel-by-pixel setter validation. JPEG transport (lossy, requested quality 90) feeds upright 640x360 bgr8 topics; PNG encoding was too expensive. Native LiDAR QA drawings are skipped in ROS mode only. SIGINT now finishes the in-flight request and stops cleanly.
- Tested: 55 unit tests (incl. runtime batch ordering/worker-error propagation), 14 contracts, 18 native smoke checks pass. Live Nav2 activation and 25 Hz wheel/IMU, 10 Hz LiDAR, 30 Hz front/rear camera delivery verified. Best 10 ms full-stack probe: 0.912x real time, so strict timing acceptance FAILS. Native real-time scheduling was slower and reverted. Failed timing trials are retained in reports/live_timing_history.json; early success flags predate strict timing gates. No tuned-MPPI/event completion claim.
- Next step: test 20 ms simulation callback interval with the same Newton dynamics substeps, rerun profile/radius/rate checks, then straight/circle/coast/obstacle/docking and candidate tuning. Resume the existing In progress rows before Open rows. Use Windows LAN host 192.168.86.53:23010; WSL gateway 172.25.0.1 timed out. No firewall changes, Pi access or hardware commands.
- Uncommitted files: this checkpoint includes bridge/sensors, tests, scene/build report, timing scripts/reports, native QA reports and these notes; none intentionally deferred.

## 2026-12-01 — Codex handoff: live timing PASS; starting controller cases

- Finished step: full Lyrical/Nav2 timing probe PASS at 0.99396x (overall 0.99954x), wheel/IMU 25 Hz, LiDAR 10 Hz, front/rear bgr8 cameras 29.99 Hz. reports/live_probe.json records applied/read-back 20 ms callbacks and unchanged 5 ms Newton dynamics. Replaced the inherited CAD PhysicsSetup's hidden 10 ms startup override with owned lua/physics.lua; saved scene and builder agree. Source geometry/J6 0.21 s unchanged.
- 39 native calibration checks and 18 native smoke checks pass at the new interval: full-lock radii ~0.4040 / 0.4004 m vs 0.39651 m parameter; coast, acceleration and drift within recorded tolerances. Corrected slip integration to exactly 0.07 m across the 0.15 s window even at 20 ms callbacks. Existing 55 unit tests and 14 contracts passed in the preceding checkpoint; changed Python modules compile.
- In progress / next step: MPPI straight/reverse/offset/obstacle/dock cases on both surfaces, compare horizon/sample/critic candidates and repeat the winner; then live Events 3/4 integration and state-machine rows, followed by Open rows in board order. Harness now gates final position/yaw at 0.12 m/rad and reports path error and controller deadline warnings. Truth localization remains explicit; no EKF/game completion claim yet.
- Uncommitted files: all timing/scene/calibration/harness changes and reports are included in this commit; none deferred. No Pi contact or hardware commands. Use 192.168.86.53:23010 from AGV-Lyrical; Jazzy remains untouched.

## 2026-12-01 — Codex handoff: first MPPI comparisons saved

- Finished comparison step (reports/mppi_initial_comparison.json): baseline grass straight reached Nav2 success but final error 0.182 m -> event accuracy FAIL; peak 0.485 m/s. Responsive candidate PASS: 0.0678 m / 0.0055 rad, path error p95 0.0363 m, peak 0.517 m/s, ~1.0x pacing. Fast candidate reaches 1.489 m/s but overshoots laterally and times out -> REJECTED, not a selected tuning.
- Harness now reads back activated controller speed/radius/horizon/samples/std/gamma/prune/tolerances and rejects speed/radius mismatch. Reviewed added tuning knobs against official Nav2 1.5.2 optimizer, feasible_path_handler and PathFollowCritic declarations; source links are in the schema. Candidate render/audit/cap-preservation tests pass on both surfaces; harness/benchmark modules compile. Resumable sequential benchmark driver saves every trial.
- Deadline warning counts are retained. Official controller_server.cpp measures cycle_duration with ROS now(), so warnings reporting inf Hz under discretized /clock are not wall-clock compute-time measurements. Command wall-gap p95 is now recorded separately; no claim that warning counts prove CPU overrun or that compute-time tuning is finished.
- In progress: fast_track straight trial (higher path alignment weight, yaw acceleration 8 instead of 3.5; candidate only). Next: inspect its result at /opt/agv-lyrical/runs/fast_track_grass_straight, then reverse/offset/obstacle/dock on both surfaces, compare dense as needed, repeat the best. All candidate parameters remain explicit; measured caps/radius/J6 and crab-disabled model are retained. Event integration and all Open tasks remain after the existing rows.
- Uncommitted files: candidate/schema/harness/benchmark code, board and initial comparison report included in this commit; running trial logs live only in AGV-Lyrical. No Pi/hardware access. Done history trimmed to 10 per board rules; full history remains in git/shared notes.

## 2026-12-01 — Codex handoff: fast tracking candidate passes; starting both-surface matrix

- fast_track grass straight PASS: peak 1.5081 m/s, 7 m goal in 6.84 simulated seconds, final error 0.0441 m / 0.0386 rad, path error p95 0.1132 m, 1.0054x pacing. reports/mppi_fast_track_straight.json. Higher path alignment weight and az_max=8 fix this case; it is still a candidate, not selected production tuning. Nav2 stock Ackermann, radius 0.39651 m, no crab; measured J6 0.21 s remains physically enforced.
- Added latched /simulation/contacts telemetry from every physics callback, respondable robot shapes versus other respondable shapes excluding FlatGrass. Collision query collections override geometric-query flags; native negative/positive tests pass (clear 0, overlapping fixture 1 then 6). Reports/contacts.json; fixture is not saved. Goal harness now requires fresh collision telemetry and zero collision steps for every case. Bridge stream regressions and Python compilation pass; native smoke passed with the new telemetry.
- In progress / next step: run runtime/benchmark.py --variants fast_track --surfaces grass pavement --cases straight reverse offset obstacle dock circle coast --stop-on-failure, logs under /opt/agv-lyrical/runs/mppi_track_matrix, summary reports/mppi_track_matrix.json. Stop at first failure to inspect/tune; preserve every result. Repeat the eventual selected configuration. Then complete live Events 3/4 / state-machine integration before Open rows.
- Uncommitted files: this commit includes collision telemetry/tests/report, updated scene hash, harness and fast-track result; no code deferred. A benchmark has not yet started. No hardware/Pi access; AGV-Nav2 unchanged.

## 2026-12-01 — Codex handoff: control-clock delivery corrected; rerun matrix with native pacer

- fast_track's first matrix repeat timed out despite stamped rates/average pacing: command gap p95 159 ms. Preserved in reports/mppi_track_matrix.json. This invalidates any production-selection claim from the earlier single pass.
- One physics step per exchange and /clock publishing in the I/O worker (independent of image conversion) gave zero deadline warnings, 61.8 ms command-gap p95 and 2.4 cm final error; WSL round-trip overhead then limited pacing to 0.85x. reports/clock_isolated_straight.json.
- Added runtime/native_pacer.py beside Windows CoppeliaSim: no new listener or hardware interfaces, waits for an explicit fresh run request and matching geometry fingerprint, owns only local stepping. A native-paced straight PASS: 1.016x, 1.495 m/s, 6.1 cm, zero collision steps; command gap p95 65 ms, wheel/IMU 67 ms, cameras 44 ms, LiDAR 112 ms. reports/native_paced_straight.json. Latest helper uses bounded sleeps and signal-aware cleanup. Expired request + mismatched geometry guard tests pass; all 55 unit tests pass and Python modules compile.
- Harness now gates wall arrival gaps in addition to rates/RTF; repeat results under the tighter gates. Native pacer is running in this session (Windows Python, port 23010, waiting idle). From WSL use --native-pacer; ordinary single-host bridge mode remains available. No Pi access, firewall changes or hardware commands.
- In progress / next step: native-paced fast_track matrix grass/pavement: straight, reverse, offset, obstacle, dock, circle, coast; stop on first failure and tune, then repeat the winner. Existing Event integration rows precede Open rows. Use a new reports/mppi_native_matrix.json, logs /opt/agv-lyrical/runs/mppi_native_matrix, preserving prior failures.
- Uncommitted files: this commit includes clock/pacer, gates, tests, scene-independent failure/success reports and docs; nothing deferred. Native helper process/log is local runtime state, not a repository edit.

## 2026-12-01 — Codex handoff: physical reverse bug fixed and signed calibration PASS

- Found a simulator API bug, not a real-car or ROS sign change: Lua sim.setJointTargetForce(..., positive_force) defaults signedValue=true and overwrote negative wheel velocity direction. A native diagnostic confirmed command/model -0.4 but +0.497 m physical displacement. reports/reverse_native_diagnostic.json is PRE-FIX evidence.
- Wheel force now explicitly uses signedValue=false (magnitude cap). Saved scene and builder source agree. All 55 native calibration checks pass, now including signed physical speed/displacement AND signed wheel feedback on all eight speed runs. Reverse full speeds -1.6634 m/s pavement and -1.5001 m/s grass; displacements -3.774 / -3.404 m, wheel feedback negative. Coast/radius/drift/timing/slip checks remain passing. Earlier magnitude-only reverse results are superseded; no hardware values/commands changed.
- In progress / next step: rerun the Nav2 reverse goal using candidate_reversible.json with --native-pacer. Its planner uses reverse_penalty=1.1 (default 2 can prefer a turnaround); the new trace confirmed a straight 3 m reverse plan, but the old physics drove forward. Then resume all other cases on both surfaces, repeats, Event integration and Open rows.
- Uncommitted tuning work remains intentionally separate from this completed physical fix: robot_navigation/{nav2_schema_152.py,parameters.py}, test_live_configuration.py, runtime/{acceptance.py,candidate_reversible.json}, reports/mppi_native_matrix.json. Candidate render/audit/radius-cap and invalid-penalty tests pass; live reverse validation is pending this fix. Native pacer remains idle/available, no Pi/hardware access.

## 2026-12-01 — Codex handoff: Nav2 reverse goal PASS after physical fix

- Finished step: native-paced 3 m reverse goal PASS with candidate_reversible: final 0.0376 m / 0.00357 rad, 4.60 sim s, 1.005 m/s peak REVERSE, effectively zero forward speed, zero contacts and zero deadline warnings. 1.0065x pacing; delivery/arrival-gap gates pass. Trace confirms a straight reverse plan. reports/reverse_goal_fixed.json.
- Added reviewed planner reverse_penalty tuning (>=1 required; 1.1 in this candidate), preserving the measured planner/controller radius and speed caps. This preference is a tuning choice; the physical signed-force bug was the reason commanded reverse failed to move backward. Do not attribute the old reverse failures solely to the planner. Candidate render/audit/cap tests pass on both surfaces; invalid <1 penalty is rejected.
- Harness records planned path poses, initial direction/length, signed peak forward/reverse speeds, and requires actual negative motion for its reverse case. Prior failed native matrix is retained with its old scene hash.
- In progress / next: finish obstacle, offset, staging/dock, physical circle/coast and both-surface/repeat matrix on the fixed scene with native pacing. Check coast measurement reference against actual actuator release before interpreting a failure. Then Event integration and Open rows in order. Default built-in Ackermann, opposite-phase equivalent radius 0.39651 m, no crab, J6 0.21 s remain unchanged.
- Uncommitted files: tuning/schema/harness, native-matrix history and reverse-goal report included in this commit; none deferred. Native pacer stays idle, no Pi/hardware access.

## 2026-12-01 — Codex handoff: event lifecycle regressions fixed; grass matrix reaches coast check

- Finished event-adapter step: terminal NavigateToPose results release command authority and permit retry; accepting a new goal discards the old command. Referee start:false cancels/stops, rebuilds the strategy core and requires a new explicit boolean start. Pending map responses authorize only their originally requested geofence mode; a cached mode cannot bypass an opposite in-flight load. Five targeted lifecycle/reset/map-race regressions pass. No full-game completion claim yet.
- Fixed-scene native-paced candidate_reversible grass matrix: straight, reverse, offset turn, unknown-box/full-speed obstacle, post staging and full-lock circle PASS with timing/delivery gates and zero collision steps. Coast case FAIL: command/last-pose reference reports 0.338 m vs native calibration ~0.251 m; instrument the actual actuator-release pose/time before interpreting this as a plant error. Failed result is preserved in reports/mppi_fixed_matrix.json; pavement and repeats remain pending.
- Next: correct/verify coast measurement reference, complete both-surface matrix and repeats, then full event integration (including stricter staging precision, goal-checker selector wiring and perception fixtures). Open tasks follow existing In progress rows.
- Uncommitted: reports/mppi_fixed_matrix.json is the running comparison artifact; event_node.py and test_event_lifecycle.py are included in this commit. Native pacer idle/available; no hardware or Pi access.

## 2026-12-01 — Codex handoff: coast reference corrected and PASS

- Coast discrepancy was a measurement-reference issue: the last ROS pose plus command time included delivery/actuation delay. Base telemetry now latches the actual zero-command actuator-release pose/time/speed. The harness reports command-to-stop distance separately from physical coast and validates both coast distance and time.
- Live grass coast PASS: physical 0.2192 m / 0.420 s (J7 reference 0.23 m / 0.45 s); command-to-stop 0.3676 m includes 0.080 s actuator-release latency plus pose sampling. Timing/delivery gates pass, zero collision steps. reports/coast_actuator_reference.json. No physical calibration constants changed; new Lua fields are diagnostic only.
- All 60 unit tests and 14 contract/AST checks pass. The six earlier fixed-scene grass cases remain PASS; the old coast failure is retained in reports/mppi_fixed_matrix.json. Next: a fresh native-paced matrix on both surfaces with the corrected measurement, then repeats/selection and full event integration. Keep strict staging precision and selector wiring on the event integration checklist.
- Uncommitted files: coast diagnostic/harness, scene hash, reports and this note included in this commit; none deferred. Native pacer remains idle, no hardware/Pi access.

## 2026-12-01 — Codex handoff: recovered matrix and referee geometry fixtures

- Recovered both-surface candidate_reversible matrix in reports/mppi_verified_matrix.json: all seven grass cases and pavement straight/reverse/offset PASS. Pavement obstacle clears at full speed with zero contacts and 0.290 m minimum clearance, but times out at 0.0905 m error outside the controller's 0.08 m tolerance. This is a failed candidate result, not selected production tuning. Pavement dock/circle/coast and repeats remain pending.
- Finished pure simulation referee geometry helpers: explicit scripted trajectory/time, labelled oracle tag geometry gated by actual front scan agreement, exterior-gap shot range and U-wall line of sight. Three targeted unit tests pass. These helpers do not claim camera detection or a completed game integration.
- In progress / next: test Nav2 1.5.2 StoppedGoalChecker and score final resting pose after zero-command settling; preserve the external 0.12 m/rad gate. Then finish both-surface matrix/repeats and live Event integration before Open rows. Shared measured J6 remains 0.21 s.
- Uncommitted runtime prototypes intentionally remain: robot_navigation/sim_game_inputs.py and lua/opponent.lua. They are not wired into launch or the bridge referee protocol and have not been live-tested. Native pacer remains idle/available; no Pi or hardware access.
## 2026-12-01 — j4c IMU turn-hold test; Event 2 race contract (Johnny, Claude Code)

- `johnny/test_logs/j4c_turn_hold.csv`, disarmed, indoors, FW9: hold 137 s, then three 90 deg hand turns with ~2 min
  holds (the 4th turn was after the logger stopped). Turns read 91.8 / 89.7 / 90.5 deg. Drift per hold 0.00 / -0.49 /
  +0.07 / 0.00 deg, wobble <= +-0.9 deg, no direction. -> NDOF does not pull the heading toward the distorted compass
  when stopped at a new heading. CAL 0/3/0/0 throughout (mag uncalibrated = normal state; avoid the figure-8 before
  runs). Decision: FW10 IMU part dropped; J13 only for the servo snap if it remains after J12.
- J17 done: rear camera visible in the dashboard.
- Event 2: `/race/lane` and `/drive/steer_mode` contracts added to INTERFACES.md. Codex (sim/dev): race course in sim +
  `race_runner` (new Open rows). Claude (johnny/dev): real lane/tape detector + steer_mode in base_node.

## 2026-12-01 — Event 2 lane detector + steer modes (Claude Code)

- `robot_perception/lane.py` + `lane_node` (`ros2 launch robot_perception lane.launch.py debug:=true`): front and
  rear cameras -> `/race/lane` per frame (INTERFACES.md fields). Dark pixels (vs a +-30-row 75th-percentile
  background) mapped to the ground with camera_geometry.json; lane direction = the angle that makes them form sharp
  lateral peaks; strongest peak each side = lines; dark band across the lane interior = tape. One line only ->
  confidence 0.55 using the known 1.524 m width; best fit at the +-26 deg search limit -> lost (indoor frames).
  Debug overlays on /race/lane_debug/<cam>/compressed. Offline: `johnny/cameras/lane_check.py --camera front x.jpg`.
- Synthetic tests (8): offset +-0.4 m within 4 cm, heading within 1.2 deg, tape 0.6-3 m within ~5-14 cm, one-line
  mode, rear camera; 6-7 ms/frame on the laptop. NOT yet run on the Pi (Pi unreachable after commit) or real lanes.
- Focal length matters for Codex's brake point: lateral offset is independent of it, but tape distance and heading
  scale with it (true 900 px vs config 540 -> tape at 1.5 m reads 0.86 m). J19 before trusting tape_distance_m.
- base_node: `/drive/steer_mode` "4ws" | "front" | "rear" (String, reliable). Single-axle yaw rate = v tan(d)/L, so
  the same angular.z gives the same turn in every mode; single-axle min radius ~0.79 m. Resets to 4ws on disarm.
  `/drive/status` has steer_mode. Codex: race_runner should re-send the mode >= 1 Hz while racing.

## 2026-12-01 — Codex: merged latest real-car results

- Merged origin/johnny/dev through 5834fcf, preserving both sides of the append-only shared notes and removing leftover merge marker text. Incoming Event 2 lane/steering contracts, j4c no-compass-pull result and new race priorities are retained. No Codex edits to real-car source. Existing In progress controller/event rows continue before the newly ordered Open rows.
- Uncommitted simulation game-input/opponent prototypes remain explicitly deferred until live integration; stopped-goal validation is next.

## 2026-12-01 — Codex handoff: stopped-goal obstacle PASS; starting repeated matrix

- Nav2 1.5.2 candidate_stopped uses the installed StoppedGoalChecker, stateful=false (continuous position check), 0.10 m/rad goal tolerance and 0.05 m/s / rad/s stopped thresholds. Reviewed declarations in upstream 1.5.2 simple_goal_checker.cpp and stopped_goal_checker.cpp; schema and runtime parameter readback cover these fields. Candidate selection cannot override measured speed/radius or enable crab.
- Pavement obstacle PASS: resting error 0.0142 m / 0.0197 rad after 0.8 s zero commands, negligible final speed, 12.80 sim s, zero collision steps, 0.379 m minimum clearance, peak 1.684 m/s physical speed with command cap 1.67. RTF 1.0008; arrival/delivery gates PASS. reports/mppi_stopped_obstacle.json. One pass is not repeatability evidence.
- Harness now records action-completion pose/speed separately and scores final resting pose and speed. External 0.12 m/rad gates are unchanged; this closes the old transient-success measurement gap. All 63 navigation unit tests pass; harness compiles.
- In progress / next: repeat all seven cases on grass/pavement with candidate_stopped and native pacing, stop on first failure. Then select only with adequate matrix evidence and finish live event integration. Shared J6 0.21 s, stock Ackermann equivalent radius 0.39651 m, no crab. Real-car transfer is unvalidated.
- Uncommitted runtime prototypes remain sim_game_inputs.py and lua/opponent.lua; not wired or live-tested. Native pacer remains idle/available; no Pi/hardware access.

## 2026-12-01 — Codex: cover classification reaches Evader core

- Evader now excludes explicitly classified grey cover blocks from hunter threats. The ROS adapter rebuilds its core at explicit referee start using that observation's cover centres, in addition to post centres; reset still requires a new start. This prevents a static cover fixture triggering flight during the stationary minute.
- 17 calibration/event rule tests and five adapter lifecycle tests pass, including cover-versus-hunter behavior. Live event validation remains pending. Repeated stopped-goal MPPI matrix is running independently; its profile/bridge/scene are unchanged by this step.
- In progress / next: inspect the repeated matrix, then connect and exercise the simulation referee/opponent prototypes and match harness. Uncommitted prototypes remain sim_game_inputs.py and lua/opponent.lua, plus the active matrix JSON as results arrive. No hardware/Pi access.

## 2026-12-01 — Codex handoff: independent simulation referee scoring tested

- Added simulation_game_inputs with explicit /game/start and /game/reset services, labelled oracle/tracker observations and a separate geometry referee. Shot acceptance uses exterior gap, U-wall line of sight and the full beep duration; trades require wheels in the pocket throughout the beep and no new contacts. Stale pose cannot award a beep. Oracle tags require actual front LiDAR range agreement and are not image detections.
- Four scoring regressions PASS (range/duration, continuous pocket occupancy, contact invalidation, stale pose); a real Lyrical node constructor smoke PASS confirms four source-derived posts and no automatic start. std_srvs dependency and entry point are included. End-to-end match behavior is still unvalidated and not a finished TASKS row.
- In progress: repeated stopped-goal matrix has six passing trials so far (both grass straight/reverse/offset runs). Next: finish matrix, connect bridge referee protocol, native-test opponent motion, then run the prepared match harness before selecting event behavior.
- Uncommitted preparation remains events.launch.py tuning passthrough, runtime/event_match.py and event_*.json scenarios, runtime/check_opponent.py, lua/opponent.lua and active reports/mppi_stopped_matrix.json. These have not been live-tested and are intentionally separate. Native pacer is in use by the matrix; no Pi/hardware access.

## 2026-12-01 — Codex handoff: event staging and selector wiring ready for live validation

- Event-only Nav2 rendering adds a separate StoppedGoalChecker for staging (0.025 m, 0.04 rad, stopped 0.02 m/s and 0.04 rad/s). Trading Post handoff requires pose within 0.04 m / 0.05 rad AND low measured odometry speed; approach slows inside 0.5 m. Other navigation benchmark parameters are unchanged. These tolerances are controller choices, not new measured robot numbers.
- Event BT rendering now passes selected goal/progress/path-handler IDs to FollowPath; installed Lyrical 1.5.2 header/XML confirms these port names. The adapter publishes the checker selector with transient-local QoS. Events launch passes the explicit candidate tuning file through.
- Found another integration gap: the adapter needs a fresh complete global grid for line of sight, while Nav2 defaults to 1 Hz incremental publication. Event-only parameters request complete grids at 5 Hz; exact names/defaults reviewed in upstream 1.5.2 costmap_2d_ros.cpp. No ordinary-navigation matrix changes.
- All 70 unit tests PASS; installed Lyrical event BT rendering/selector smoke PASS; launch/harness compilation PASS. Precision docking and map-delivery behavior still require live validation. Repeated stopped-goal matrix is running (11 passes so far, no failures).
- Next: finish the matrix, connect bridge referee protocol, native-check the scripted opponent, then run event_match per role. Uncommitted: lua/opponent.lua, runtime/{event_match.py,event_*.json,check_opponent.py}, active reports/mppi_stopped_matrix.json. No Pi/hardware access.

## 2026-12-01 — Codex handoff: repeated grass matrix 14/14 PASS

- Finished grass half of candidate_stopped matrix: two repeats each straight/reverse/offset/unknown-box obstacle/post staging/circle/coast, all 14 PASS. Resting goal error 0.0244–0.0937 m, yaw error <=0.0164 rad. Command gap p95 <=0.0685 s; case RTF 0.9859–1.0050; arrival/rate/contact gates all PASS with zero collision steps. Current partial reports/mppi_stopped_matrix.json is checkpointed; pavement half is running. Staging here is a normal navigation goal, not a completed tag dock.
- Added and tested a pure referee-authority lease helper: only boolean true plus finite source time authorizes a scripted opponent, expires after 0.3 s wall time even if /clock stalls; malformed/future/stale inputs remain inactive. Six targeted interface regressions PASS. Bridge connection remains pending until the matrix completes, preserving the running transport configuration.
- In progress / next: finish pavement repeats and select only after inspecting all results; connect bridge referee protocol, native-check opponent trajectory/reset, then execute per-role event matches and tune physical staging/docking as needed. Open tasks follow existing In progress rows, with newly merged Event 2 race rows first.
- Uncommitted: lua/opponent.lua and runtime/{event_match.py,event_*.json,check_opponent.py}; matrix JSON will change as remaining runs complete. Native pacer is in use; no Pi/hardware access.


## 2026-12-01 — Codex handoff: measured camera mounts and tire-edge brake geometry

- Johnny requested lens X=+0.165 m front / -0.110 m rear, centreline, 8 in high. Shared camera_geometry.json supplies height 0.2032 m, horizons 116/70 and provisional focal 540 px: pitch 6.759/11.514 deg and HFOV 61.301 deg. Builder reads that file plus simulation/coppeliasim/config/camera_mounts.json; no 10/70 projection fallback remains. Saved AGV scene, CAD manifest and URDF agree. Shared johnny files and hardware-owned packages were not edited.
- Johnny explicitly resolved the conflicting rear measurement: use -0.11 m lens and actual tire edge (about 5.5 cm gap), discard the stated 22 cm gap. Shared wheel geometry gives rear gap 0.0565 m; original portable CAD mesh gives 0.0589405 m. Front gap is 0 from the direct lens/front-edge measurement; portable CAD outline differs by about 4 mm, recorded rather than rescaling the car.
- Brake helper robot_navigation/race_braking.py compares lens tape distance <= stopping distance + lens-to-edge gap (+ optional margin). Equivalently edge distance = tape distance - gap. Adding gap to the measured distance would brake too late. The Event 2 race_runner does not exist yet and remains Open: integrate this helper there. Portable manual model exposes the same pure calculator; no automatic braking/tape detector was added or claimed.
- Native AGV camera-only patch verified all non-camera poses and all shape mass/static/respondable settings unchanged. Native portable model: all 181 forward rays still clear at shared LiDAR xyz (0.1397,0,0.188); camera targets at 1/2 m agree with pinhole image rows within 1 px; both 640x360 feeds, IMU, sensor API and calculator pass. Camera report records old/new scene hashes; historical plant/Nav2 reports retain their original hashes.
- Unit suite: 78 collected, 67 PASS, 11 environment-dependent skips on Windows. All 7 camera/brake regressions pass. Builder and patch helper compile. No full Nav2 matrix, ROS deployment, hardware commands or physical brake validation; focal/J19 remains provisional.
- Follow-up for Claude (camera helper only): lane.py ground_to_pixel appears to use the opposite pitch sign from ground_points. For positive down pitch, an exact inverse uses zc=X*cos(pitch)+height*sin(pitch), yc=height*cos(pitch)-X*sin(pitch); current helper uses minus/plus respectively. Native rendered markers support the former. Detector ground_points was not changed; please add an inverse round-trip test before relying on synthetic projection fixtures.
- In progress / next: finish saving portable file copies and source checkpoint, then mark only this narrow camera-correction row Done. Existing camera field-rendering/Event 2/full-game tasks remain unchanged.
- Uncommitted: camera loader/config/builder/patch helper, generated AGV scene/manifest/URDF, race_braking helper, tests, camera reports, CAMERAS.md and this note.

## 2026-12-01 — Codex: cover also occludes referee shots; merge checks PASS

- Simulation referee shot line of sight now includes explicit scenario cover polygons as well as U-post walls. A within-range target behind a cover cannot receive a valid hit through that cover. Seven simulation geometry/referee tests PASS. This changes the fixture referee, not the controller/plant or the running matrix.
- Read-only verification of merged real-car code: all 26 robot_hardware tests and all 14 robot_perception tests PASS in AGV-Lyrical, including new steering modes/lane detection. No edits in those packages, no hardware access.
- Matrix continues: 19 passing trials so far (all grass repeats, both pavement straight/reverse and first pavement offset). Remaining pavement repeats and live event validation are pending. Uncommitted opponent/match preparation and active matrix report remain as listed above.

## 2026-12-01 — Codex handoff: MPPI repeated matrix 28/28 PASS; simulation profile selected

- All 28 native-paced truth-localized trials PASS: two repeats of seven cases on both surfaces, identical scene/geometry fingerprints throughout, zero collision steps. Resting goal error <=0.0937 m / 0.0578 rad; obstacle minimum clearance >=0.310 m. RTF 0.9604–1.0131, command gap p95 <=0.0719 s; rate/arrival gates PASS. Physical circles 0.3981–0.4000 m. Grass coast ~0.2192 m / 0.420 s; pavement ~0.3605 m / 0.600 s. Complete evidence in reports/mppi_stopped_matrix.json and reports/MPPI_TUNING.md.
- Selected config/mppi_tuned.json as the Nav2/events launch default, preserving source speed/radius caps, stock Ackermann equivalent model, no crab, J6 0.21 s. Ordinary goal checker is stopped/continuous-XY at 0.10 m/rad. Harness explicitly passes an empty tuning_file for its historical baseline, so comparisons keep their meaning. Event staging remains separately tighter and pending live validation.
- All 71 navigation unit tests, 14 offline contracts and selected-profile schema/cap/fingerprint checks PASS. Updated stale runtime/event documentation. Two fixed-start repeats are controller-selection evidence, not a randomized/full-game, real-EKF or real-car claim. Arrival gaps are delivery evidence, not direct MPPI CPU timings.
- In progress / next: connect the simulation referee lease to the bridge, native-check scripted opponent start/route/reset, then run event_match for Evader/Hunter/Trading Post and resolve physical integration failures. Mark the MPPI row Done with this selection commit. The concurrent camera-mount claim from origin/sim/dev was merged without code conflicts; leave that work to its active chat.
- Uncommitted: lua/opponent.lua and runtime/{event_match.py,event_*.json,check_opponent.py}. Matrix results are now complete and included. Native pacer is idle/available; no Pi/hardware access.

## 2026-12-01 — Codex handoff: native opponent/referee protocol PASS; starting event matches

- Bridge now consumes the explicit /simulation/referee heartbeat and sends its bounded authority through the existing batched RPC; no new listener. Missing, malformed or stale (>0.3 s wall) authority hides the scripted opponent. Scene sensor Lua writes SIM_REFEREE; physical plant/geometry parameters are unchanged. Saved scene hash updated separately from historical matrix evidence.
- Scripted kinematic opponent (not another real-car plant): 42 native checks PASS for inactive-before-start, all route samples/velocities/headings against the pure trajectory fixture, and reset hiding. reports/opponent_native.json. All 18 native smoke checks PASS after protocol update, measured J6 still 0.21 s; two bridge stream and six interface/lease tests PASS. Navigation package rebuild PASS.
- MPPI row moved to Done at selection commit bc6806c. Event integration/state-machine rows remain In progress. Next: run runtime/event_match.py with event_evader.json, event_hunter.json and event_trader.json against the stopped scene/native pacer. These runs must verify prestart stop, referee outcomes, contacts/boundaries and sensor delivery; strict staging and complete tag docking are not yet validated.
- Uncommitted: only runtime/event_match.py and event_*.json scenarios, intentionally awaiting live exercise. Opponent/protocol/native reports and board update are included here. Native pacer is idle/available; no Pi/hardware access.
- Camera correction completion: source/model patch is 429a5fc; unit and native camera/brake checks complete, portable files saved locally. This narrow camera-correction task is done; future race_runner integration, J19 and full ROS/event validation remain separate. Other concurrent sim/dev work was merged without changing its files.

## 2026-12-01 — Codex handoff: camera/protocol merge verified; first live Evader loses

- Merged the concurrent camera correction through 63b1a57. Binary scene resolved by preserving its measured camera configuration and reinserting current owned sensor Lua for the referee protocol; updated build hash. J6 0.21 s and 20 ms callbacks read back unchanged. All 78 Lyrical navigation unit tests and 18 native scene checks PASS after combining changes. Both camera and MPPI Done rows and append-only notes retained.
- First live Evader integration completed honestly as timeout_hunter_wins at 180 s. Prestart stop PASS, DEPLOY -> HIDE at 32.46 s -> FLEE at 66.12 s; zero collisions, no out-of-bounds, no confirmed hit, RTF 0.9917 and sensor/delivery gates PASS. Scripted hunter parks on fixed extraction endpoint (-0.3,-0.3); strategy remains at the side-zone crossing instead of selecting a clear point farther along the opposite-zone boundary. This is a strategy failure, not a transport failure. Local logs /opt/agv-lyrical/runs/event_evader_initial; report/harness will be checkpointed with the next step.
- In progress / next: preserve this failed result; add alternative opposite-zone escape targets and a regression for a hunter blocking the origin; require measured stop before Evader's stationary timer starts. Then rerun Evader, Hunter and Trading Post live matches with the combined scene. No completed event claim.
- Uncommitted: runtime/{event_match.py,event_*.json} and reports/event_evader_initial.json. Native pacer is idle/available; no Pi/hardware access.
## 2026-12-01 — Latest real-car runtime verification (Claude Code)

- Pi (same day, evening): lane_node live on both cameras: 28.7-29.9 Hz each, frame age 22 ms, ~80 % of one core
  (first version was 10 Hz / 212 ms: real frames have far more dark pixels than synthetic ones). Wheels-up steer
  mode check through base_node (safety off, no LiDAR): front mode front 1180/1820 us, rear 1500; rear mode (reverse)
  rear 1180/1820, front 1500; single-axle steering = 2x the 4ws value for the same yaw rate (0.801 vs 0.405);
  disarm -> 4ws. /drive/status now has `pulses` (S1/S2 readback).

## 2026-12-01 — Codex handoff: Evader clear-crossing regression fixed; rerunning live

- Live measurement harness and first Evader loss are pushed in ae8bbe1. Escape selection now considers explicit 0.3/1.5 m offsets into the opposite zone instead of always requesting the occupied (-0.3,-0.3) goal; ranks predicted hunter clearance, then shorter travel to break ties. This is strategy tuning, not a new robot measurement. A hunter parked on the old goal must leave the chosen target >1 m clear in the regression.
- Evader's stationary timer now starts only with low measured linear/angular speed, matching the rule rather than counting coast as stationary time. All 20 calibration/event rule tests PASS, including these two regressions. Live rerun is pending; no successful extraction claim yet.
- Latest origin/johnny/dev through 9beaebd merged: Pi lane delivery 28.7–29.9 Hz, 22 ms frame age and wheels-up axle-mode readback noted. All 26 hardware and 14 perception tests PASS after merge; no Codex edits or hardware access.
- In progress / next: rerun event_evader.json with the combined measured-camera/referee scene, then Hunter and full four-post Trader. Uncommitted: only this strategy/test/board/note step, included here. Native pacer idle/available.

## 2026-12-01 — Codex: event shutdown keeps ROS context alive for final stop

- First match cleanup exposed event_runner publishing its final stop after the default SIGINT handler invalidated its ROS context. Event runner and simulation inputs now use bounded spin loops and explicit signal flags; final stop/cancel or referee inactive is published before node/context destruction. Watchdog/referee leases remain separate protections.
- Actual installed event_runner and simulation input processes both PASS SIGINT/exit-zero tests in isolated ROS domain 117 (no simulator or hardware command connection). The initial test invocation used python -m on event_node, which only defines its entry point; corrected to the installed executable before judging cleanup.
- Evader clear-crossing rerun is active on the combined scene, HIDE at 32.90 s after measured stop, FLEE at 66.12 s. Outcome remains pending. Next: inspect result, then Hunter and Trader live matches. No uncommitted files intentionally deferred by this cleanup step; live rerun result will be exported after completion.

## 2026-12-01 — Codex handoff: live Evader extraction PASS; starting Hunter

- Evader clear-crossing rerun PASS on combined measured-camera/referee scene: HIDE 32.90 s, FLEE 66.12 s, extracted 106.86 s (observed transition 106.96 s). Final truth pose (-0.0895,-1.5384), opposite recorded hide zone, zero collisions, no out-of-bounds or valid hit. RTF 0.9985; 25/25/10/30/30 Hz and arrival gates PASS. reports/event_evader_crossing.json; initial timeout remains in event_evader_initial.json. This is one labelled oracle scenario, not real perception or randomized win-rate evidence.
- Harness now additionally checks extraction from recorded HIDE and final truth-pose signs instead of trusting the result string alone. The saved success report explicitly labels that additional check as post-run replay; it does not invent a live referee field. Scene hash differs from the original failed trial because the intervening camera-only correction was merged; Nav2/plant dimensions and oracle scenario remain unchanged.
- In progress / next: Hunter stationary-then-fleeing opponent shot test, then four-post Trader with actual LiDAR-gated oracle tag fixture, precise stopped staging, independent trade occupancy/contact checks and exit map transition. Event rows remain In progress until these are validated.
- Uncommitted: this harness/report/board/note step included here; nothing intentionally deferred. Native pacer idle/available, no Pi/hardware access.

## 2026-12-01 — Codex handoff: Hunter shot valid; post-round fixture contact corrected

- First live Hunter produced one 0.5 s shot at 92.10 s, actual exterior gap 0.4078 m and clear LOS; referee confirms at 92.60, core DONE at 92.70. Acceptance correctly FAILS with 39 contact callbacks because scripted opponent continues driving after round end. Trace proves first contact at 92.80, after hit confirmation/DONE; do not describe it as a clean collision-free run. reports/event_hunter_initial.json preserves the failure. Timing/delivery passed; event_runner now exits cleanly.
- Referee now sends a bounded stop_s at hit/end, freezing the kinematic opponent at its current route position rather than driving through the stopped winner. Oracle observations match the frozen pose/zero velocity. Fresh authority is still required; malformed stop timestamps cannot extend the lease. All 52 native opponent lifecycle/route/freeze checks PASS; seven simulation referee/geometry and six interface regressions PASS.
- Also observed stationary-target plans requesting the occupied target centre and failing before the target flees. Next: change Hunter goals to a footprint-derived stand-off point inside valid shot range, hold through the beep/confirmation window, add regressions, then rerun Hunter with the corrected round-end fixture. Trader still pending.
- Prepared harness parameter readback includes staging plugin/list/tolerances and asserts the Trader's precise checker; ordinary acceptance still uses the same default key set. Compilation PASS; live readback will be exercised next. No code intentionally deferred by this step, no Pi/hardware access; native pacer idle.

## 2026-12-01 — Codex handoff: Hunter stand-off/shot-wait regressions PASS

- Hunter now approaches a footprint-derived stand-off point rather than the occupied detected centre, addressing the live stationary-target planning failures. The 0.25 m desired exterior gap is a strategy choice inside shot range. Runtime own footprint/LOS exclusion dimensions now come from the same source/CAD wheel-sweep footprint as Nav2 and the simulation referee; approximate core defaults remain only for explicit offline fixtures.
- After requesting a shot, Hunter holds zero through the full 0.5 s beep plus two source feedback periods, including if the target temporarily disappears. Gap history continues updating while holding; shot-count/closing/spacing regressions stay valid.
- All 22 calibration/event rule tests and five adapter lifecycle tests PASS. Next: rerun event_hunter.json with stand-off/hold and the round-end opponent freeze, require valid referee shot and zero contacts including settling; then full Trader. Live Hunter success is not yet claimed.
- Uncommitted: this core/adapter/test/note step included here, none deferred. Native pacer idle/available; no hardware/Pi access.

## 2026-12-01 — Codex: line-of-sight inflation classification fixed

- Adapter comment intended inflation not to occlude optical LOS, but cost>=99 rejected Nav2's inscribed inflation band. Reviewed upstream Nav2 1.5.2 costmap_2d_publisher.cpp: cost 253 maps to OccupancyGrid 99 (inscribed), 254 maps to 100 (lethal). LOS now rejects unknown/lethal cells outside endpoint footprints and permits the inflation-only band. Physical U walls still occlude.
- Six adapter lifecycle/LOS regressions PASS, including an otherwise clear ray through 99 and blocked rays through 100/-1. This does not change planner/controller obstacle costs or collision avoidance.
- Hunter stand-off run is already active using its initially loaded adapter (before this LOS-only correction). Inspect/save it honestly, then validate the final adapter in the subsequent live scenario/repeat. Trader remains pending. No uncommitted files deferred by this step; no Pi/hardware access.

## 2026-12-01 — Codex handoff: stand-off reached; old LOS delayed shot until collision risk

- Preserved reports/event_hunter_standoff.json: reaches the clear stand-off point near (1.568,1.581), but the pre-fix inflation-as-wall LOS delays shooting until opponent starts at 90 s. Shot at 90.42 s is only 0.0684 m exterior gap; 37 collision callbacks -> FAIL despite confirmed hit. Do not conflate this with the earlier post-round-only contact: this run is too late to shoot safely. Timing/delivery pass and precise staging/plugin readback now live-verified.
- Final LOS-corrected Hunter rerun is active under /opt/agv-lyrical/runs/event_hunter_los, loading ac04bfe. Next: require a valid early shot against the stationary opponent with zero contacts through settling; then four-post Trader. Earlier failures remain retained. No code changes in this checkpoint; no Pi/hardware access.

## 2026-12-01 — Codex handoff: live Hunter PASS; Trader next

- Final Hunter PASS: one 0.5 s beep at 72.20 s, actual exterior gap 0.3758 m with clear line of sight; confirmed hit and DONE at ~72.8 s, before scripted opponent starts fleeing at 90 s. Zero contact steps through settling, no out-of-bounds; RTF 1.00025, 25/25/10/30/30 Hz and delivery gates PASS. reports/event_hunter_los.json. Referee stopped opponent in place; adapter/launch cleanup clean.
- All 83 navigation unit tests PASS. Scene still combined camera/referee version, geometry/J6 unchanged. These are one Evader and one Hunter oracle scenario, not randomized win-rate or real perception evidence.
- Trace exposes brief SEARCH blips while oracle tracks are otherwise fresh: adapter starts its relative clock on receipt, later than the referee's source start, so newly received seen timestamps can appear slightly in the future. Next: carry the optional source referee start timestamp, keep backward-compatible fallback, add regression, then run full Trader (precise staging/tag/LiDAR, continuous trade, reverse cap and exit map). Event rows remain In progress.
- Uncommitted: this report/board/note checkpoint included here; none deferred. Native pacer idle/available, no Pi/hardware access.

## 2026-12-01 — Codex handoff: source referee timestamp aligned; starting full Trader

- Observation contract adds optional referee_start_s (absolute ROS-clock seconds at explicit start). Event adapter uses it to compute relative game time, so tracks/tags with seen relative to the source referee no longer appear a frame in the future due to receipt delay. Missing field retains backward compatibility. Non-finite/boolean/negative or >0.05 s future stamps cannot start the mission; explicit reset remains required.
- Simulation fixture publishes the exact source stamp. Seven adapter lifecycle/time/LOS and four referee tests PASS. Added a Claude Open request to include this optional field in the real game_adapter; no edits to hardware-owned packages.
- Next: full event_trader.json run, verify precise checker readback, actual LiDAR-gated oracle tag approach, wheels-in-pocket continuous beep, contact-free short undock and exit map transition. Analyze physical reverse distance from recorded truth trace before accepting the 0.25 m cap. Evader/Hunter success reports remain preserved; randomized/real perception work remains separate.
- Uncommitted: this timestamp/docs/test step included here, none deferred. Native pacer idle/available; no Pi/hardware access.

## 2026-12-01 — Codex handoff: Trader two trades; staging delay and reverse-cap failure exposed

- First full Trader trial FAILS at 450 s with only post_3/post_1 traded, zero collisions and passing timing/delivery. First staging took 86.9 s, second 112 s; 0.025 m target precision repeatedly entered progress recovery. Actual tag/LiDAR approach and continuous wheels-in-pocket beeps worked at both posts. reports/event4/event_trader_initial.json preserves this timeout.
- Measured direct undock already reaches ~0.252 m from a 0.245 m feedback cutoff. Whole truth-trace departure replay exposes the larger problem: Nav2 continues reversing after handoff, total 0.8193 / 0.9545 m before 5 cm continuous forward travel. These violate the current 0.25 m policy; do not accept a short direct-command phase as proof of the physical cap. Post-run source start stamp was read live from SIM_REFEREE (23.899999999 s) and is explicitly labelled in the report.
- Prepared correction: stopped staging at 0.10 m / 0.06 rad and a bounded outer tag-servo capture region; tighter lateral/yaw bounds still apply before entering the pocket. Direct reverse cutoff now 0.235 m (15 mm pose/delivery/coast reserve). New independent undock validator measures actual reverse path, includes coast/curves and rejects further Nav2 reversal. New runs record source revision/hashes and referee epoch. These changes alone do not solve the extra-reverse departure geometry.
- 23 calibration/event, four live-configuration and four fixture tests PASS; harness compiles. Next: native forward-only departure probe using measured radius/source geometry and physical contacts. User clarification pending: STRATEGY says '0.25 m (tune), never more'; is that a hard course rule or a strategy target? Keep strict validation until clarified. No permission to silently relax it is inferred.
- Uncommitted: this code/report/docs step included here; none intentionally deferred. Event rows remain In progress. Native pacer idle/available; no Pi/hardware access.

## 2026-12-01 — Codex handoff: native departure clearance diagnostic complete

- Tested slow (0.08 m/s), full-lock forward quarter-turns from explicit reverse-clearance offsets after a 0.05 m nose-gap dock. Both directions contact the actual U post after 0.235, 0.35 and 0.50 m offsets; both directions clear after 0.65 m. Native J6 0.21 s and source radius 0.39651 m, ideal zero-drift grass case. reports/post_departure_probe.json records actual first-contact pose/yaw and complete sampled traces.
- This is a fixed-start maneuver diagnostic, not a global proof that every possible departure fails below 0.65 m. Offsets are teleported test poses; no reverse motion or new cap was authorized/implemented by this probe. Saved scene restored, no model/geometry edits.
- User clarification remains pending on whether the strategy's 0.25 m reverse bound is a hard course rule or a retunable strategy target. Keep the physical cap validator strict. Next independent work: rerun complete Trader with faster stopped staging/tag capture and record all four trades/exit if possible; a cap violation will still FAIL acceptance. Use the result to make the departure choice concrete. No Pi/hardware access.
- Uncommitted: this diagnostic/report/note step included here; none deferred. Native pacer idle/available.

## 2026-12-01 — Codex handoff: claiming top Open race-course task during Trader wait

- Existing event rows retained In progress: Evader and Hunter live PASS; optimized Trader capture run active. Reverse-bound clarification remains pending; no relaxation is inferred. Native clearance probe is pushed in 5cd977e.
- Claimed the first Open Codex row, Event 2 race course/ground-truth lane/steer-mode plant support, for the 2026-12-02 field session. Independent source preparation proceeds while the event run finishes; do not mutate its active scene. Lane width 1.524 m is supplied; course length and grade must be explicit scenario parameters, not claimed measurements. Use merged measured lens poses and shared provisional focal/horizons.
- Next: source-only course generator and steering-mode math/tests, then native course validation after the event simulator becomes idle. Race runner remains the next Open task and is not yet claimed.
- Uncommitted: only this claim/note, included here. No hardware/Pi access.

## 2026-12-01 — Codex handoff: Trader four trades/exit measured; reverse policy still FAIL

- Optimized Trader capture run completed four independent valid trades and exit in 235.9 s (DONE observed 236.0), zero contacts/out-of-bounds and passing timing/delivery. Actual tag/LiDAR capture, continuous wheels-in-pocket beeps and exit map transition now exercised. reports/event4/event_trader_capture.json includes source revision/hashes and configured checker readback. Oracle tags/truth localization are explicit; no real perception claim.
- Acceptance remains FAIL: physical whole-departure reverse distances 0.7683 / 0.8442 / 0.8086 / 3.1302 m (last is exit planning), all over the current 0.25 m bound. Direct cutoff reserve alone cannot prevent subsequent Nav2 reverse plans. The independent validator catches the issue; no gate was relaxed. User question on hard rule versus strategy target remains pending.
- Course/event task rows remain distinct: event rows await that departure decision; top Open Event 2 course is claimed and in source preparation. Next native race-side step: validate front/rear/4ws steering modes with measured J6/radii, then generate parameterized lane course. Do not edit hardware-owned packages.
- Uncommitted preparation: robot_navigation/bridge.py and lua/base.lua steering-mode changes, not yet embedded or native-tested. All other code/reports in this checkpoint are pushed. Native pacer idle/available; no Pi/hardware access.

## 2026-12-01 — Codex handoff: race steering modes and lane-truth math PASS

- Sim bridge now honours existing /drive/steer_mode front/rear/4ws contract. Each axle's equivalent angle slews independently at source J6 0.21 s; inactive axle centres, single-axle longitudinal minimum radius doubles. Default remains opposite-phase 4ws, crab disabled. Native physical centre radii: 4ws ~0.401 m, front ~0.817 m, rear ~0.803 m, reverse/rear ~0.806 m; locked-axle, signed reverse and zero-contact checks PASS. Single-axle theoretical centre radius is ~0.801 m (includes L/2 side-velocity offset), not exactly L/tan(lock).
- Preserved the calibrated default 4ws encoder-yaw estimator exactly; generalized fit is used for single-axle modes. Initial diagnostics paired stale 25 Hz feedback with fresh physics, then revealed kinematic wheel-yaw ripple (~0.078 rad/s peak, identical to legacy). Required validation now pairs same-stamp snapshots, gates mean error <0.04 rad/s and default-estimator parity; peaks and the failed diagnostic reports remain visible. Final mean errors 0.029/0.011/0.013/0.008 rad/s. Raw wheel odometry keeps the real-car vy=0 approximation; truth reports actual single-axle side velocity (~0.055 m/s at vx~0.4).
- All original 55 native calibration checks PASS after embedding source changes: signed speeds, accel/coast, drift envelope, full-lock radii, 0.99x native pacing; measured J6 unchanged. All 90 Lyrical navigation tests PASS. reports/steering_modes.json and calibration.json; prior diagnostic attempts retained separately.
- Added pure course/lane-truth math with actual measured camera extrinsics/provisional FOV, correct front/rear sign conventions, tape distance along lane, and visibility gates (including tape below camera view). Optional race truth is generated from same-time native camera/base matrices, disabled by default. Race surface aliases can be excluded from contact telemetry without changing default Events exclusions. Native race-scene/render/topic validation remains next.
- Uncommitted: simulation/coppeliasim/build_race_course.py only, prepared but not yet executed. This step includes bridge/Lua/math/tests/native reports and updated default-scene script hash. Native pacer idle; Trader reverse-bound clarification still pending. No Pi/hardware access.

## 2026-12-01 — Codex handoff: race-course foundation PASS; race runner next

- Built separate AGV_Race_QA.ttt with 1.524 m lanes, concrete tile relief, black start/turn tape and continuous incline. Required length/grade arguments; saved 6 m / 5 degree scenario is explicitly QA, not a field measurement. Original Events field preserved. Measured camera mounts and provisional shared projection retained.
- Native race checks PASS (stable surface, actual grade, tape/line visibility, 29.87 Hz matched matrices, no false ground contacts). Upright camera PNGs visually inspected. Live ROS probe PASS: both lane streams 30 Hz, 100% same-frame camera pairing, wall gap p95 ~41 ms, wheel/IMU25/LiDAR10/cameras30, RTF1.0049, all steering mode readbacks correct, zero contacts. Rest settling 0.26 mm / 0.00072 rad; no drive command. Initial exact-float/pure-instantaneous-yaw probe criteria were corrected and failed report retained.
- Corrected truth twist rotation for pitched/rolled base_link instead of a yaw-only approximation; seven interface tests and the live probe PASS. Physics/wheel odometry and other mode behavior unchanged. Native/course/probe/detector reports under reports/race_*. RACE.md documents reproduction and limits.
- Read-only real LaneDetector on rendered PNGs: front falsely reports tile joint at 0.95 m versus actual tape 3.83 m; rear error ~0.09 m. Lane offset/heading checks pass; perception tape test explicitly FAILS in race_camera_detector.json. Thin seams retained, no edits to Claude's perception package. Added Claude Open request with concrete fixture.
- Next: mark course row Done at this commit and claim next Open race_runner row. Implement camera-contract state machine plus wheel-feedback tape tracking through near-camera blind range; wall-clock launch with no simulator, simulation truth benchmark, lane-loss stop. Trader all-four-trades/exit is measured but reverse-bound policy remains unresolved; keep its strict failure visible. No Pi/hardware access.
- Uncommitted: course builder/scene/reports/probe/validation/docs and truth-frame correction included in this step; none intentionally deferred. Native pacer idle/available.

## 2026-12-01 — Codex handoff: race runner claimed

- Course foundation pushed as 5153040 and marked Done. Merged johnny/dev through 1d67fb9, retaining Claude's fallback takeover request and all newer Codex requests. sim/dev clean before this claim.
- Claimed next Open race_runner: source-derived J6/J7, explicit start/reset, lane/odometry leases, near-camera tape tracking, full-speed front uphill/rear reverse, offline tests and independent truth-scored simulator report. Real-car launch uses wall clock and no simulator; hardware testing remains Johnny's task.
- Next: pure state machine and regression tests, ROS adapter/launch, live QA course run and lane-loss injection. Trader reverse-cap clarification remains unanswered; strict 0.25 m failure retained. Uncommitted: only this claim/note, included here. Native pacer idle/available, no Pi access.

## 2026-12-01 — Codex handoff: race core and wall-clock launch PASS

- Added explicit-start/reset race_runner and standalone race.launch.py, default use_sim_time=false, no simulator/base/arming launched. Front-only full-speed uphill, J7 coast trigger targeting 0.10 m overshoot, measured-stop/plane-crossing turnaround, rear-only full reverse and finish coast. Commands/mode refresh at 25 Hz on a steady timer; stale source OR wall receipt lane/wheel feedback produces zero/straight.
- Tape planes are latched from camera observations and tracked with wheel feedback through actual near-camera blindness. Explicit course length/staging gap provide a 0.75 m plausibility gate against unrelated tile joints; missing expected tape stops before the expected line. This is not a fix or validation of the real detector. Shared J6 0.21 s wins; no provisional 0.3 s.
- All 100 navigation unit tests PASS; Lyrical package build PASS. Installed-launch localhost domain 117 test PASS without /clock: default wall clock, explicit stationary start, lane loss, wheel loss, recovery, reset revocation and clean SIGINT. reports/race_wallclock_probe.json. No base/hardware node connected.
- Next long step: live QA course harness with independent truth plane/lane/contact scoring, then drift/offset and lane-loss tests. Race task remains In progress until that report; physical incline and real perception transfer unvalidated. Uncommitted: this tested source/report/note step included here, none deferred. Native pacer idle/available; Trader policy question still pending.

## 2026-12-01 — Codex handoff: full-speed race PASS; broader matrix active

- First complete race reached DONE/in lane/zero contacts but independent scoring caught a finish declaration ~4 cm early. Retained race_initial.json. Added two-feedback-period finish travel reserve, front preselection at IDLE and two-period rear-mode lead before reverse. Independent truth finish time is separate from the controller estimate.
- Corrected centred 6 m / 5 degree full-speed oracle run PASS: truth finish 8.54 s, max centre deviation 0.0382 m (outer swept edge 0.1817 m vs lane halfwidth 0.762), turnaround stopped overshoot 0.1795 m, finish request 0.1017 m past plane, final coast 0.6300 m. Zero contacts, stopped before reverse, actual front/rear readbacks, source sensor rates PASS, RTF0.9883. reports/race_full_centre.json. No real perception/physical hill-load claim.
- All 100 tests and repeated installed-launch wall-clock probe PASS after changes. RACE.md gives launch/start/reset/staging commands and limits. New harness adds arrival gates and independent full 3D truth/footprint/plane metrics. Race benchmark is now active under /opt/agv-lyrical/runs/race_matrix_v1 (quarter/half/three-quarter/full/offset +/-31deg drift/dropout), log adjacent .log. Native pacer in use; do not change scene while active.
- Next: inspect/checkpoint matrix, correct genuine failures without weakening gates; then finish race row and continue next Open real-car event launch. Trader reverse cap still strict/unresolved. Uncommitted: this tested controller/harness/report/doc step included here; matrix output still in WSL, not yet exported. No Pi/hardware access.

## 2026-12-01 — Codex handoff: tire-plane checker uses actual CAD sweep

- First matrix quarter-speed case reached DONE, zero contacts/in lane, physical nominal finish crossing 13 mm; fixed 25 mm worst-spindle subtraction rejected its independent bound. Preserved race_matrix_v1.json as FAIL. This is an overly conservative checker bound, not evidence that the tire failed to cross.
- Replaced guessed fixed spindle reserve with actual source track/kingpin offset, derived inner-knuckle limit and full 3D body-axis projections. Pure bound is independently checked against explicit disk supports at 101 steering angles x two sides x three headings. Four race geometry tests PASS. Gate still requires guaranteed tire-plane crossing; no physical tolerance relaxed and controller unchanged.
- Repeating all cases under race_matrix_v2 (new output, old failure retained); native pacer actively used. Next: inspect matrix and finish race row only with passing independent/timing/dropout checks. Uncommitted: this helper/test/harness/retained-report/note step included here; active v2 results remain in WSL. No Pi/hardware access.

## 2026-12-01 — Codex handoff: real-car event launch claimed during race matrix

- Race matrix v2 quarter-speed PASS, half-speed active; controller/plant untouched while it runs. All 101 navigation tests PASS after CAD-plane checker regression.
- Claimed next Open event_runner wall-clock/real-car launch. Work is independent of active race processes: remove simulation-time-only adapter guard, propagate clock choice through event/Nav2 launch, add no-Coppelia real-car launcher and localhost no-/clock integration checks. Existing topic names/game_control authority remain.
- Next: validate parameter readback and zero prestart command authority without hardware; continue race matrix checkpoints. Trader cap remains unresolved/strict. Uncommitted: only this claim/note, included here; no other deferred files. No Pi/hardware access.

## 2026-12-01 — Codex handoff: race task complete, 7/7 QA matrix PASS

- Final race matrix PASS 7/7: 25/50/75/100% speed, +/-0.25 m and +/-8 degree starts with +/-31 deg/5m drift, and 0.8 s lane dropout. Each passes independent true tire-plane crossings, conservative full wheel-sweep lane containment, zero contacts, stopped-before-reverse, actual mode readbacks, 25/25/10/30/30 Hz, wall arrival gates and RTF0.9888–1.0007. reports/race_matrix.json; complete table/reproduction in RACE.md. All 101 unit tests PASS.
- Truth finish times 29.84/15.70/10.86/8.46/8.40/8.44/9.16 s respectively. Maximum centre deviation 0.3034 m; turn stopped overshoot 0.0229–0.1931 m; finish zero-request overshoot 0.0215–0.1445 m; final coast overshoot up to0.6731 m. Dropout explicitly stops straight then resumes. One repeat per fixed scenario; no real-camera/hardware or physical hill-load claim. Race row moved Done, code 35189ac plus this report.
- In progress next: wall-clock event launch probe running isolated domain117 without simulator, synthetic stationary TF/odom/scan, no hardware. Source changes are event_node.py, events.launch.py, events_car.launch.py and runtime/events_wallclock_probe.py, not yet committed/tested. Keep separate from this finished race-results step. Native race matrix finished; pacer idle/available.
- Remaining event reverse policy remains strict/unanswered. Next board row after real-car launch is EKF/heading replay bench using checked-in real logs. No Pi access.

## 2026-12-01 — Codex handoff: wall-clock real-car event launch PASS

- event_runner now accepts use_sim_time=false; existing events.launch.py retains true default but propagates a typed clock argument through all Nav2/costmap/event nodes. New events_car.launch.py fixes wall clock and game_control=true, launches Nav2 + event_runner only. Existing topic names preserved; no base, localization, CoppeliaSim, synthetic referee or arming/start launched.
- Event safety timer now runs steadily at25Hz in either clock mode, so wall leases still release command authority when /clock stalls. Mission/source timestamps remain selected ROS clock. No state-machine/planner tuning changes.
- Installed car launch PASS in isolated domain117 with synthetic stationary TF/odom/clear scan and no /clock: all five Nav2 lifecycle nodes active, all nine clock parameters false, /nav2/cmd_vel remapped, event_runner sole /cmd_vel publisher, zero before explicit start, fresh Nav2 forwarding after start, heartbeat-loss zero/straight, reset revocation and clean exit. reports/events_wallclock_probe.json. All 101 unit tests PASS; package rebuild PASS.
- EVENTS.md documents exact launch paths/command authority and real tag/Trader reverse-cap limits. No hardware/Pi connection occurred; this is host-side integration validation. Next: mark launch row Done and claim next Open EKF/heading replay bench; race7/7 results pushed ab0a530. Uncommitted: this tested launch/adapter/probe/report/docs step included here; none deferred. Native pacer idle/available.

## 2026-12-01 — Codex handoff: EKF/heading replay bench claimed

- Wall-clock event launch pushed79c24df and moved Done. Claimed next Open Codex EKF/heading-hold replay and sim bench. Read-only real-car sources/configs/logs, edits only navigation/simulation/docs. No hardware access.
- Next: inspect real estimator/heading-hold APIs and logged columns, build deterministic replay without inventing missing gyro/ground truth, then native drift/launch-slip closed-loop tests and report what can/cannot be validated. Native pacer idle/available. Trader0.25m policy remains strict/unanswered.
- Uncommitted: only this claim/note included here, none deferred.

## 2026-12-01 — Codex handoff: native heading-hold limits measured; EKF replay active

- Native bench uses actual read-only robot_hardware HeadingHold/DriveModel, source J6=.21s, +/-31deg/5m drift, forward/reverse, hold on/off, 5m powered travel then coast. All8 execution cases finite/stopped/zero-contact/source-timed with full0.07m front launch slip. Full-speed-step stress intentionally excludes base_node's optional0.3s throttle ramp, no calibrated IMU noise (truth relative yaw + constant first-j4c heading offset).
- Hold reduces final lateral drift1.57m ->~0.181m, final yaw~34deg ->~2.4deg. Powered release yaw~0.66deg; centring steering/reset on zero adds coast yaw. Four hold cases FAIL explicit QA quality targets<0.12m lateral/<2deg stopped; report success=false, execution_success=true. No gates relaxed, no controller edits; Claude request added. reports/heading_bench.json. Initial diagnostic report retained separately: encoder export sign was inverted and corrected before EKF inputs (native counts already FW9-negative forward).
- Actual WheelOdometry slip rejection cuts mean-encoder launch bias by0.0350m and matches rear travel in all directions (five slip samples); independent truth retained. Native CSV/truth inputs at C:/Users/johnn/.codex/tools/agv-heading-bench-v2; regenerate with native Python runtime/heading_bench.py --output DIR (returns1 for retained quality failure). Saved Events scene restored; pacer idle.
- Long EKF replay active in AGV-Lyrical/domain118, /opt/agv-lyrical/runs/ekf_replay_v1; log adjacent.log. Timestamp-preserving10x /clock drives installed robot_localization with unmodified real EKF config and Replay.publish. Three taped J2s and J1 circle PASS so far; full j4c then8 synthetic CSVs next. No hardware source changes/connections. Uncommitted: runtime/ekf_replay_bench.py only, active/partially validated; native bench/report/request/note included here.

## 2026-12-01 — Codex handoff: EKF/heading bench complete, 13/13 replay PASS

- Reused read-only robot_bringup.Replay.publish and installed robot_localization, unchanged real EKF config. Timestamp-preserving10x replay in localhost domain118: three J2 taped windows, J1 circle, full540s j4c, eight native forward/reverse +/-drift hold/baseline CSVs all PASS. Actual parameter readbacks confirm25Hz/two-dimensional/differential IMU. reports/ekf_replay.json, EKF_HEADING_BENCH.md reproduction/limits; full local traces /opt/agv-lyrical/runs/ekf_replay_v1.
- J2 endpoint distances4.6048/4.3809/4.8682m vs tape4.616/4.394/4.877m, <=1.4cm differences. No lateral tape truth (estimated y0.619/0.704/0.863m cannot be independently accepted). J1 EKF933.91deg vs IMU934.00, wheels908.99. j4c stationary position0.1mm; EKF263.50deg vs IMU272.00,8.5deg/3.1% undercount within5% gate. Real J10 pose validation remains pending.
- Eight native synthetic EKF errors0.00027–0.02595m (gate0.15m/3deg), all finite/nonnegative covariance and complete outputs. Existing slip rejection removes0.0350m mean-encoder launch bias, matches rear travel; common slip not tested. Heading-hold native quality remains FAIL (~0.181m/~2.4deg stopped vs explicit0.12m/2deg targets), while execution is valid; Claude request retained. No source/controller/config edits outside Codex ownership.
- Bench task is complete as test infrastructure/evidence, not a claim that heading-hold quality or field EKF pose is solved. Next: mark bench Done and claim randomized full-match row; N=2 per role initially with fixed seed and independently labelled scores/strict Trader cap. Native pacer idle/available; no Pi/hardware access. Uncommitted: this tested replay/report/docs step included here, none deferred.

## 2026-12-01 — Codex handoff: randomized full-match report claimed

- EKF bench pushed9431bc2, moved Done with explicit heading-quality failures preserved. Claimed next Open randomized Events3/4 task, initial N=2 per role, deterministic seed20261201, randomized small start offsets/yaw plus opponent/cover variation. Each run native-paced with oracle observations/truth localization; report outcomes, valid shot/trade counts, time, OOB, contacts and strict policy validity separately. No point formula invented while organizer scoring is unknown.
- MPPI selection remains config/mppi_tuned.json (bc6806c,28/28), Nav2 1.5.2 opposite-phase-equivalentR0.39651m, no crab; sourceJ6 .21s. Trader whole-departure0.25m cap remains strict pending clarification, so objective completion alone cannot be a valid-policy win.
- Build: wsl -d AGV-Lyrical -- bash -lc 'source /opt/agv-lyrical/environment.bash; source /opt/agv-lyrical/install/setup.bash; cd /mnt/c/Users/johnn/Projects/ETE-4851-Project/ros2_ws; colcon --log-base /opt/agv-lyrical/colcon-log build --build-base /opt/agv-lyrical/build --install-base /opt/agv-lyrical/install --packages-select robot_navigation --symlink-install'. Tests: same sources, repo root, python3 -m unittest discover -s ros2_ws/src/robot_navigation/test (101 PASS last full run).
- Next: deterministic scenario generator/batch scorer, then six sequential complete runs with checkpoint after each. Native pacer PID1740 idle/available at Windows23010, simulator PID21868 stopped; no scene mutation during runs. Uncommitted: only this claim/note included here. No hardware/Pi access.

## 2026-12-01 — Codex handoff: six randomized matches ready/running

- Added deterministic seed20261201 generator, N=2 per role, own startx/y +/-0.25m and yaw +/-pi, cover/opponent position/timing variation. QA distributions are explicit, not claimed course rules. Added outcome aggregation tests: Trader objective completion cannot hide reverse-cap failure; missing referee cannot award a policy-valid win; seed replay leaves baselines unchanged. All104 navigation tests PASS.
- Batch checkpoints after every result, retains losses/failures, reports actual trade/hit/extraction counts, elapsed time, collisions/OOB, timing/delivery and strict policy validity. Point formula remains null/unconfirmed. New source is match_benchmark.py, test_match_benchmark.py and runtime/event_benchmark.py. No event/controller/plant changes.
- Run in repo root after sourcing environment/install: python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host192.168.86.53 --output /opt/agv-lyrical/runs/events_randomized_v1 --n2 --seed20261201 (CLI spaces required between flag and value: --sim-host 192.168.86.53, --n 2, --seed 20261201). Adjacent.log captures batch progress; per-scenario match.log plus bridge/events/input logs and trace.json stay in WSL. Native pacer will be actively used; never mutate scene during batch.
- In progress next: complete all6 and export final report, analyze failures honestly. Existing fixed Hunter/Evader PASS and Trader4trades/exit but0.25m capFAIL remain known baselines, selectedMPPI bc6806c. No uncommitted work deferred by this generator/scoring step. No Pi/hardware access.

## 2026-12-01 — Codex handoff: camera/field audit claimed during match batch

- Claimed next Open camera/field rendering row. Measured mount/camera work429a5fc and black-tape race course5153040 already cover much of it; source/contract audit proceeds independently. Native field rope visibility evidence only after the six-match batch finishes and the dedicated simulator stops. Never mutate the active match scene.
- Batch remains events_randomized_v1, seed20261201, N2/role. Actual command: python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 --output /opt/agv-lyrical/runs/events_randomized_v1 --n 2 --seed 20261201. Previous note's compact flags are expanded here for direct copy. Native pacer actively used; no Pi/hardware access.
- Next: read existing camera/native reports and field rope geometry, add a bounded reusable validation if evidence is missing; preserve provisional J19 intrinsics and explicit real-detector tile-joint failure. Uncommitted: only this claim/note included here.

## 2026-12-01 — Codex handoff: randomized reverse-blind failure, opt-in candidate ready

- First4 randomized baseline outcomes: Evader1 collides with its cover at5.98s (32 latched contact steps), Evader2 extracts111.04s/zero contacts, Hunter1/2 valid hits89.26/87.80s/zero contacts. All timing/delivery PASS, no OOB. Failed Evader begins facing southwest and Nav2 reverses northeast into cover behind front-only LiDAR; retained event_evader_random_reverse.json. Two Trader runs remain active; native scene must not change.
- Prepared explicit forward_only QA option, defaultfalse everywhere: source-reviewed Smac DUBIN (installed Lyrical header lists DUBIN), MPPI vx_min0, no BackUp action/tree recovery, final event command authority rejects reverse in this mode. Measured speed/radius and validated baseline unchanged; Trader rejects this unvalidated departure mode. No default selection or hardware recommendation yet.
- All107 navigation tests PASS, including no mutation of baseline limits, no reverse recovery/retained1Hz planner, final reverse/crab/nonfinite command rejection. Harness --forward-only verifies actual planner/controller readback. Existing live batch uses explicit/defaultfalse; later baseline processes retain the same numerical profile even though optional-path source hashes differ.
- Next after baseline stops: run failed Evader fixture with --forward-only, require zero contacts and independent extraction before considering selection; then finish camera rope native audit. Uncommitted native preparation remains simulation/coppeliasim/validate_field_cameras.py (compiles, not yet executed); optional forward-only source/tests/failed report/note included here. No Pi/hardware access.

## 2026-12-01 — Codex handoff: field camera/rope native audit PASS

- Used separate temporary headless CoppeliaSim PID26116 on23011/23061, leaving active matches onPID21868/23010 unchanged. Current Events scene camera/rope audit14/14 PASS: actual source mounts/projection/resolution, both square/centre-line meshes nonrespondable, front/rear1m rope visible across640 columns at projected rows218/173, no fixture contacts, saved scene unchanged. Upright PNGs visually inspected; reports/field_cameras/, CAMERAS.md.
- Imported mesh OBB axes differ from shape axes; validator transforms actual mesh vertices instead of misreading OBB coordinates. Outer extent15.244m/top.012, inner7.620m/top.006 including2mm lift are supplied-asset/scenario values, not new measurements. Yellow visual colour/grass appearance need J14, provisional focal/FOV need J19. Black race-tape proof already7/7; real detector false tile tape remains FAIL/requested. No model/physics/geometry file changed.
- Camera/field rendering implementation is complete with those explicit calibration/appearance limits. Next: move row Done, keep23011 briefly for isolated native forward-only Evader regression/domain119 with its own pacer; shut down temporary processes after tests. Baseline randomized batch has both Hunters/Evader2 PASS, Evader1 reverse-cover collision, Trader1 progressing/finishing with current strict cap expectedFAIL; final two Trader outcomes still inspect before reporting.
- Uncommitted: this tested validator/report/PNGs/doc/note step included here; none deferred. No Pi/hardware access. Main native pacer1740 remains used by baseline; temporary QA instance26116 currently stopped.

## 2026-12-01 — Codex handoff: full baseline complete; concurrent-load failures retained

- Baseline six outcomes complete: Evader1 cover collision5.98s, Evader2 extraction111.04s, Hunters valid-hit89.26/87.80s, Traders4 valid trades+exit288.66/229.48s, both zero contacts/OOB but strict reverse capFAIL (max6.7201/3.3649m). reports/events_randomized_v1.json includes all losses/source hashes. Small N, no points invented. Trader2 timing alsoFAIL under simultaneous second renderer.
- Opt-in forward-only Evader1 candidate FAILS: never commands motion, misses55s deployment, zero contacts, actualDUBIN/vx_min0 verified; RTF0.8565 fails too under concurrent native rendering. Preserved event_evader_forward_only_initial.json. Not selected. Concurrent rendering was too expensive for the timing gate; all further live runs serial. Stopped temporary QA pacer17688 and simulator26116 only after stopped-state verification, original21868/1740 retained.
- Serial Trader2 rerun now /opt/agv-lyrical/runs/event_trader_random_serial (same scenario/profile) to isolate timing; do not change main scene. Next independent source work: guarded initial Evader forward arc + measured stop before planner handoff, because a backwards-facing start is unsafe with front-only LiDAR and a cold forward-only optimizer stalls. Require current free swept map before any arc, then native-test serially. Optional candidate remains unselected pending evidence.
- Pending user factual clarification reissued: hard course reverse limit versus retunable strategy target; no answer/relaxation inferred. Uncommitted: retained baseline/candidate reports included in this checkpoint; no source deferred.107 tests PASS last full run. No Pi/hardware access.

## 2026-12-01 — Codex handoff: forward-only deployment waypoint preparation tested

- Optional Evader forward-only candidate now inserts short forward-arc Nav2 goals when the starting nose points more than90deg away from the hide. Radius1.5x source turning radius, at most90deg per waypoint,0.4m/s limit; measured position/yaw AND stopped feedback required before next goal/hide handoff. Goal direction becomes within45deg before normal deployment. These are controller choices; no new measured robot values.
- Arc motion stays inside Nav2 global/local planning and footprint collision checks; no direct blind velocity bypass or spin. This refines the earlier planned swept-map guard by using the existing planner/controller rather than creating a second motion authority. Feature only enabled with explicit forward_only; validated baseline/Trader remain unchanged.
- All108 navigation tests PASS, including initially forward arc geometry, no direct velocity, moving-at-goal cannot advance, bounded stopped handoff and55s deadline. Harness now records upstream Nav2 vx/vy/wz as well as final accepted commands to diagnose any future zero-output deadlock; forward authority independently checked. Next: serial native Evader rerun after current Trader2 timing repeat stops, not concurrently.
- Current live run remains /opt/agv-lyrical/runs/event_trader_random_serial, source profile unchanged. Original simulator21868/main pacer1740 only; temporary26116/17688 stopped. Uncommitted: this tested optional-core/adapter/test/diagnostic/note step included here, none deferred. No hardware/Pi access.

## 2026-12-01 — Codex handoff: randomized evaluation complete; waypoint Evader test active

- N2/role report complete: Hunter2/2 policy-valid hits (89.26/87.80s), Evader1/2 extraction (111.04s; other reverse-cover collision5.98s), Trader4 trades+exit2/2 (288.66/210.00s), but0/2 strict reverse-policy wins. All final-selected runs timing/deliveryPASS/noOOB; only failed Evader collides. reports/events_randomized.json plus EVENT_MATCH_BENCHMARK.md; original concurrent-load failure retained events_randomized_v1.json. Organizer points remain null, achievements/policy separately reported.
- Repeated only timing-invalid Trader2, identical scenario/tuning/controller readback; serialRTF1.00008, zero contacts, four valid trades/exit, maxreverse2.6303m stillFAIL. event_trader_random_serial.json. First Tradermax6.7201m, policy question unanswered. Full-match report row moved Done, keep last10 Done rows; older Lyrical completion history retained in shared notes.
- Serial Evader1 optional waypoint candidate is active /opt/agv-lyrical/runs/event_evader_forward_waypoints (original23010/pacer1740 only). It now moves: DEPLOY_ALIGN -> DEPLOY at6.94s, pose(0.456,-0.831,0.332), unlike previous zero-motion stall. Outcome/extraction/contacts/timing pending; do not select yet. Next: inspect it, then second Evader start if it passes. Defaultgeneral/Trader profiles unchanged; no direct arc bypass. All108 tests PASS.
- Uncommitted: final report/serial result/doc/board/note step included here, none deferred. Temporary simulator26116 and pacer17688 are stopped. No Pi/hardware access.

## 2026-12-01 — Codex handoff: forward waypoint motion works; straight final approach under test

- Serial forward waypoint candidate moves, actual upstream/final vx0..1m/s, vy0, negative final commands blocked; timing/deliveryPASS (RTF1.00005), zero contacts. It reaches hide position but stalls with~25deg heading error, misses55s deployment. Preserved event_evader_waypoints_initial.json; no selection/arrival tolerance relaxation.
- Optional core now stages2x source turning-radius beyond the hide, then drives the final leg in the required facing direction. Broader0.6rad intermediate heading capture is allowed only at measured rest; original final0.15m/0.15rad/low-speed HIDE gate unchanged. All motion remains Nav2 planned/footprint-checked; no direct arc command. Defaultbaseline/Trader remain unchanged.
- Three candidate regressions PASS, full108 suite running/expected unchanged; native serial candidate currently /opt/agv-lyrical/runs/event_evader_forward_approach, original23010/1740 only. Next: inspect native result, then test second randomized Evader start only if it passes. Code/report/note included in this checkpoint; no other uncommitted work deferred. No Pi/hardware access; Trader policy clarification pending.

## 2026-12-01 — Codex handoff: intermediate capture tuned; final hide gate unchanged

- Full108 suite PASS after previous step. Serial staging candidate reaches the approach point without contacts but stalls~52deg off its intermediate desired heading and misses55s. Timing/deliveryPASS. Retained event_evader_approach_initial.json. Candidate remains unselected.
- Intermediate capture is now within60deg at measured rest, followed by a0.4m/s final approach over2x source turning radius. These are strategy controller settings, not acceptance thresholds: required final HIDE position0.15m/yaw0.15rad/low measured speeds and55s deadline remain unchanged. New regression exercises a0.9rad intermediate arrival and final speed limit.
- Next serial test: same failed Evader1, --forward-only, output /opt/agv-lyrical/runs/event_evader_forward_capture. Original23010/1740 only; no concurrent renderer or hardware/Pi access. Code/test/failed report/note included here, no other deferred files.

## 2026-12-01 — Codex handoff: alignment-only candidate retains validated reverse capability

- Latest forward-only capture test also misses55s, zero contacts/timingPASS: intermediate capture completes20.6s, then final curved path stalls~0.7m from hide. Retained event_evader_capture_initial.json. All forward-only variants remain opt-in/unselected; final hide/deadline gates unchanged.
- Narrower align_deployment option now uses planner-checked initial arc goals to face the front LiDAR toward cover, then returns to the validated REEDS_SHEPP/MPPI profile with reverse available for final pose adjustment. No extra far approach stage unless forward_only is explicitly selected. Initial alignment goals stay near the clear central start; normal Nav2 observes/maps cover before continuing. Deployment limit0.4m/s; no direct blind velocity bypass.
- Four candidate regressions PASS. Current serial native test: event_evader_align_baseline with --align-deployment, same failed Evader1, output /opt/agv-lyrical/runs/event_evader_align_baseline, original23010/1740 only. Harness verifies actual REEDS_SHEPP and negative vx_min retained. If it passes, test second randomized start before selecting. Defaults unchanged until native evidence. Uncommitted: this optional-source/test/retained-report/note step included here, none deferred. No Pi/hardware access.

## 2026-12-01 — Codex handoff: aligned baseline reaches HIDE; normal cruise restored for next test

- All109 navigation tests PASS. Alignment-only native test reaches HIDE at50.94s with original strict pose/stopped checks, FLEE65.58s, no contacts so far; final extraction pending. It used the0.4m/s final limit inherited from the forward-only experiment, leaving little deployment margin.
- Corrected scope:0.4m/s final approach is now only for straight_approach/forward-only QA. Alignment-only returns to the original validated navigation cruise after its0.4m/s initial arc goals. Baseline without alignment still unchanged. Regression asserts normal cruise is not overridden. This is the next probe version, not silently relabelled as the active run.
- Next: save current outcome then serially run Evader1/2 with --align-deployment at normal cruise, fresh output directories. Select only after complete contact-free extraction/timing passes. Current domain/default23010/main pacer1740 only; no Pi/hardware access. Code/test/note included here, no other deferred source.

## 2026-12-01 — Codex handoff: user confirms Trader reverse target is retunable

- Explicit user clarification:0.25m is a "Retunable strategy target", not a hard competition rule. This resolves the previous blocker. Historical strict0.25m FAIL reports remain unchanged. Next Trader step is a source-derived clearance target and controlled forward departure, not accepting arbitrary multi-metre Nav2 reversal.
- Plan: derive reverse clearance from source turning radius, CAD swept footprint, U-pocket/nose gap and worst measured drift, then validate native quarter-turn clearance before full matches. Initial diagnostic indicates~0.70m target/~0.75m audit bound with stopped handoff/controlled quarter-turn; these are candidate strategy values pending tests, not new measurements. Whole-trace audit must include the turn and any initial Nav2 reversal; report additional route reversal separately.
- Evader alignment-only normal-cruise case1 PASS: extraction/zero contacts/timing/delivery, RTF0.99176; HIDE40.22s versus prior slow50.94s. reports/event_evader_align_1.json; slow successful diagnostic separatelyevent_evader_align_slow.json. Second randomized Evader alignment test active /opt/agv-lyrical/runs/event_evader_align_cruise_2, original23010/1740 only. Do not change scene while active.
- Next: finish second Evader proof/selection, prepare Trader policy/helper/unit audit and native drift-envelope departure probe, then complete controlled Trader live test. All109 tests PASS last full run. Uncommitted: successful Evader reports + this note included here; no deferred source. No Pi/hardware access.

## 2026-12-02 — Codex handoff: Evader selected; retuned controlled Trader ready for full match

- Both normal-cruise sensor-facing Evader cases PASS independent extraction/zero contacts/timing/delivery: reports/event_evader_align_1.json and _2.json. Selected align_deployment by default (only Evader uses it), validated REEDS_SHEPP/MPPI retained. --no-align-deployment reproduces old baseline; forward_only remains unselected QA. Second case HIDE35.24s/FLEE66.86s; first HIDE40.22s/FLEE65.56s. Native current source radius0.39651m/J6.21 unchanged.
- User-authorized Trader strategy retuning implemented: source/CAD/U-pocket/drift-derived0.80m target,0.785m projected cutoff,0.85m independent path bound. Reverse-stop-forward quarter-turn-stop before next Nav2 goal; direction toward next staging/exit. Stopped holds include measuredJ6.21 plus two feedback periods. Explicit4ws refresh25Hz from event_runner. No geometry/interface/hardware-owned source edit.
- All112 navigation tests PASS; additional stopped-hold source-J6 test PASS. Native post departure12/12 PASS at0.80m with both turn signs, +/-31deg/5m drift and dock yaw-0.12/0/+0.12,0.03m nose gap. Initial reverse pose analytically propagated/teleported; actual reverse still needs full ROS run. reports/post_departure_retuned_probe.json; TRADER_DEPARTURE.md formula/limits/reproduction.
- Audit now waits for actual quarter-turn+measured stop, then5cm forward handoff; catches added Nav2 reverse after the turn and separately reports all later route reverse until next trade/end. Initial additional-route strategy target0.30m is evaluated explicitly. Old0.25m failures remain historical, not reclassified. Asked Claude via board to update STRATEGY "never more" wording after validation.
- Next long step: complete event_trader_controlled match with actual oracle tags/LiDAR/trade/pocket/contact/0.85m+route audit, then repeat a randomized Trader start if it passes. Source/native proof/report/Evader selection/board/note included in this checkpoint, nothing deferred. Original simulator21868 stopped, main pacer1740 idle/available; temporary helpers stopped. No Pi/hardware access.

## 2026-12-02 — Codex handoff: controlled Trader nearing exit; audit reference corrected

- Controlled full match has four valid beeps and completed all reverse/stop/turn/stop departures without a latched contact so far; EXIT at251.40s. Final independent path/route/timing result pending. Active output /opt/agv-lyrical/runs/event_trader_controlled; original23010/1740 only, no scene mutation.
- Strengthened turn audit: reference the measured stopped reverse-end heading rather than dock/beep heading, because legitimate reverse drift must not count against the quarter-turn angle. Regression applies0.12rad reverse yaw drift then true90deg turn; all6 fixture tests PASS. Current running harness loaded the earlier conservative audit; its source hash/results remain labelled, next run uses corrected reference.
- Added role-subset batch support while preserving identical fixed-seed scenarios, so the two original randomized Trader cases can repeat with controlled departure without rerunning unchanged Hunter/Evader. Scoring still distinguishes route-reverse target failure from objective completion. Next: inspect first result then run --roles trader --n2 serially in fresh output.
- Real transfer finding from read-only actual DriveModel: request0.08 ->15% minimum duty ->table-predicted0.216m/s grass/0.234 pavement. Native low-speed velocity realization is not that hardware feed-forward floor; no low-duty measurement invented. Added Claude request and TRADER_DEPARTURE note. Real closed-loop speed/calibration needed before using these slow maneuvers on car.
- Uncommitted: audit/test/subset/request/doc/note step included here; no unrelated files deferred. No hardware/Pi access. Latest full112 suite PASS before new audit/subset tests, targeted fixture6 PASS.

## 2026-12-01 — Codex handoff: isolated forward-only regression starting

- Camera/field row moved Done at1c5adb3; all10 latest Done rows retained. Updated obsolete FW10 Open wording: IMU part superseded by j4c decision, conditional servo-only J12/J13 still requires unavailable MATLAB machine. No firmware edit/flash.
- Keep baseline batch on original simulator21868/23010 and native pacer1740. Reuse isolated temporary instance26116/23011 with a separate native_pacer --port23011 and ROS_DOMAIN_ID119 for failed Evader1 forward-only regression. This changes neither baseline scene nor numerical configuration. Record both runs' timing honestly under concurrent load.
- Regression command after sources/exportROS_DOMAIN_ID=119: python3 simulation/coppeliasim/runtime/event_match.py --sim-host 192.168.86.53 --port 23011 --scenario /opt/agv-lyrical/runs/events_randomized_v1/evader_01_seed20261201/scenario.json --output /opt/agv-lyrical/runs/event_evader_forward_only --tuning-file /mnt/c/Users/johnn/Projects/ETE-4851-Project/ros2_ws/src/robot_navigation/config/mppi_tuned.json --forward-only. Require actual DUBIN/vx_min0 readback, extraction and zero contacts before selection. Default remainsfalse.
- Next: inspect/export both Trader baseline outcomes and candidate outcome, complete randomized report; shut down temporary instance/pacer and main pacer when idle before stopping. Current code/tests all pushed,107 unit tests PASS. Uncommitted: only this board/note included here; none deferred. No hardware/Pi access.
## 2026-12-02 — Camera mounts measured (Johnny)

- camera_geometry.json: height 0.205 m (was 0.2032); front lens x +0.17 m, at the front edge (lens_to_edge 0);
  rear lens x -0.11 m, 0.055 m inside the rear edge (corrected same day from 0.22). Both on the centreline. Edges = tire line. Front camera may move
  back 1-2 cm later. Codex: use these for the sim cameras (replace the +-0.11 m placeholders) and tilt/HFOV from the
  same file (front ~7 / rear ~11.5 deg down, HFOV ~61 provisional until J19), not build_scene's 10 / 70 deg.
  Brake point: the car's edge reaches the tape at tape_distance_m - lens_to_edge_m (rear leg: 0.055 m earlier).

## 2026-12-02 — FRONT = LiDAR end; cameras relabelled; dashboard uses drive_setup.json; J19 front (Johnny, Claude Code)

- Johnny: the car's front is the LiDAR end (base_link +x). The dashboard default motors (+1/-1) drove toward the
  other end, so Johnny flipped them by hand every session and used the "rear" camera as the front view. ROS
  (drive_setup.json motor1 -1 / motor2 +1) already drives toward the LiDAR.
- Fixed: camera devices swapped in start_cameras_wide.sh, start_cameras_fast.sh, drive_dashboard.py, snapshot_sizes.py:
  /camera_wide/front = Apr_21_2023 device (LiDAR end), /camera_wide/rear = Sep_8_2023. camera_geometry.json front/rear
  blocks swapped with their devices. Dashboard now starts from johnny/config/drive_setup.json (motors, servo signs,
  travel 400, centres) instead of the wasd_demo defaults; Setup panel still overrides per session.
- J19 front camera (car on the floor, h 0.205, tape centres 1.00/2.00 m from the lens): focal 499 px (HFOV 65.3),
  tilt 10.7 deg down, horizon row 85 (lane vanishing point ~82 agrees; hallway's 70 superseded). Rear J19 pending.
  Codex: sim front camera tilt 10.7 deg / HFOV 65.3; rear ~7 deg (horizon row 116) until its J19.
- Open: the mock lane lines measured 1.25-1.32 m apart vs 1.524 intended (independent of focal) -> tape spacing to
  be re-measured. Steer mode "front" = servo S1: which physical end S1 is has NOT been checked since the relabel.
- Lane detector: heading search now scores the best left + right line peaks (not overall sharpness); overlay
  projection sign fixed (ground_to_pixel).
- Same day: lanes re-measured exactly 60 in (tape centres, Johnny). With square pixels the lane read 1.33-1.36 m at
  1.3-1.8 m -> the N60's 1280x720 pixels are not square: focal_x_px 440, focal (vertical) 499 (HFOV ~72 deg).
  camera_geometry.json has both; Codex: sim cameras HFOV ~72 deg, VFOV from 499 px. Lane detector: heading score =
  best left+right line PAIR one lane width apart (+-10 cm), search +-15.5 deg. Front J19 frame now: width 1.512 m,
  conf 0.98, offset +0.05 m, heading -0.2 deg, tape (strip at 1.00 m centre) 0.92 m (~5 cm short of its near edge).
  Rear camera facing the room: no lane (correct).
- S1 servo-only check run twice (second time with servo power): S1 1740/1260/1740, S2 1500, motors 0. Result (Johnny
  watching): S1 turns the PHYSICAL REAR (non-LiDAR) axle.
- Decision (Johnny, 2026-12-02): Event 2 must cross BOTH lines (turnaround and return); overshoot is preferred to
  stopping short. Codex race_runner: aim for ~0.2 m past the line's far edge (not "just cross"); the detector reads
  the tape ~5 cm early, and the tape leaves the front camera's view ~0.35 m ahead of the lens, so the last part is
  encoder dead-reckoning. Camera stays 1280x720 wide: the non-square pixels are calibrated (fx 440 / fy 499), nothing lost.
- S1 = physical rear -> drive_setup.json `s1_axle: "rear"`; base_node maps /drive/steer_mode "front" (LiDAR end) to
  servo S2 and "rear" to S1 (protocol.servo_mode). 4ws unchanged (yaw sign verified by J16/J1). Board channels
  (S1/E1, probably motor1) follow the old orientation: E1 'front axle' in J5/J15 notes = physical rear, so J5's launch
  slip was the physical rear axle. Dashboard Setup 'front servo' = S1 = physical rear (label not changed).
- J19 rear (Johnny, same day): rear lens 1.00/2.00 m -> vertical focal 499 px, horizontal 438 px (same as the front),
  tilt 7.46 deg, horizon row 114 (hallway 116). camera_geometry.json rear updated. Lane detector on the rear mock-lane
  frame: conf 0.999, width 1.524, offset +0.04 m, heading -1.8 deg, tape 0.92 m. Both cameras read the strip at 1.00 m
  (centre) as 0.92 m: a consistent ~5 cm early on the near edge -> brake slightly early; overshoot target covers it.
  S1 mapping confirmed by Johnny: physical "front" steer mode turns the LiDAR-end wheels.
- J12 clarified (Johnny): the servo that shifted right at full speed is the physical FRONT (LiDAR end) = board S2.

## 2026-12-02 — Codex handoff: Trader pullout checkpoint synced, randomized acceptance next

- Recovered and pushed c2bf608 after 10 focused fixture/departure tests passed. Its saved native probe has 12/12 passing physical reverse/turn/pull/align cases. Retained the previous full match (four trades, exit, zero contacts) as a route-gate failure and the stricter replay of that match as a failure. The new candidate still needs live ROS acceptance.
- Merged origin/johnny/dev through d22994f in 1551151, preserving both append-only notes and the J19 board result. No interface change. Both Events 3/4 rows were already claimed. Next: run the two original seeded Trader starts serially on the dedicated Windows simulator at port 23010. Nav2 1.5.2, MPPI bc6806c, equivalent opposite-phase radius 0.39651 m, steering settle source J6 0.21 s, truth localization and LiDAR-gated oracle tags. J19 source now provides the oracle FOV. Rendered camera calibration is tracked separately from this oracle run.
- Build in AGV-Lyrical: from repo root, run `bash simulation/coppeliasim/runtime/build.sh`. Windows pacer: `& "$env:USERPROFILE/.codex/tools/agv-python/python.exe" simulation/coppeliasim/runtime/native_pacer.py --port 23010`. In AGV-Lyrical from repo root: `source /opt/agv-lyrical/environment.bash && source /opt/agv-lyrical/install/setup.bash && python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 --roles trader --n 2 --seed 20261201 --output /opt/agv-lyrical/runs/trader_pullout_20261202`. Use a fresh output name for a new run. No uncommitted files.

## 2026-12-02 — Codex handoff — Trader live acceptance failing

- **Trader is half-done and remains In progress.** Both seeded ROS runs recorded four valid trades, zero contacts, zero out-of-bounds events, and passing sensor timing and delivery. All eight controlled departures passed the independent 0.85 m bound (0.795–0.800 m; unrounded values in the report). Seed 1 timed out before exit after entering EXIT at 433.64 s. Seed 2 exited at 377.04 s. Both failed the 1.60 m cumulative route-reverse limit. Seed 1 accumulated 4.95 m approaching post 1 and 6.27 m approaching post 4. Seed 2 accumulated 5.14 m approaching post 1. Moving reverse on those legs stayed within 0.61 m of staging. Nav2 progress failures and repeated dock realignments are visible in the logs.
- Result and board update are in e511787. The report is `simulation/coppeliasim/reports/event4/trader_pullout_20261202.json`. The two runs have identical scene and recorded source hashes. Per-seed `scenario.json`, `trace.json`, `events.log`, `bridge.log` and `match.log` are retained at `/opt/agv-lyrical/runs/trader_pullout_20261202/trader_0{1,2}_seed20261201/`. Next Trader step is a short post-1 staging/realignment reproduction from the recorded approach. Keep the stopped docking entry and 0.85 m departure check, and test reduced staging retries before rerunning full matches.
- **Evader next:** The selected sensor-facing alignment and REEDS_SHEPP/MPPI approach passed both oracle seeds (`reports/event_evader_align_1.json` and `event_evader_align_2.json`). Keep that baseline and check whether fresh tracked cover/opponent inputs preserve clean hide, discovery and opposite-zone extraction when the perception inputs are available. The opt-in forward-only variant remains unselected.
- **Hunter next:** Both seeded oracle matches passed, with the stationary-target stand-off and valid-beep hold already tested. Use a moving-target fixture before shot confirmation to exercise intercept, closing-gap and occlusion handling. Run the tracker comparison when the ROS tracker is available. Neither state machine was run or changed in this session.
- **Camera and test scope:** The regression now checks the J19 0.205 m height, 499 px vertical focal length, 85/114 px horizon rows, and front/rear pitch near 10.7°/7.5°. The saved scene and bridge still need the J19 mount and horizontal projection update. The Trader runs used the merged oracle FOV, truth localization and scan-gated oracle tags. The test did not validate rendered camera calibration, real tag detection, localization or low-duty transfer. AGV-Lyrical built `robot_navigation` successfully. Full navigation suite: 116 passed and 47 subtests passed. MPPI remains the bc6806c candidate (prior 28/28), Nav2 1.5.2 Ackermann with 0.39651 m equivalent opposite-phase radius, J6 0.21 s, and 25 Hz command/feedback.
- **State at stop:** All work committed and pushed. Dedicated CoppeliaSim at 23010 remains available. This session's pacer stopped after the batch. No Pi access or firmware flashing.

In AGV-Lyrical from the repo root, build and run the navigation tests:

```bash
source /opt/agv-lyrical/environment.bash
(cd ros2_ws && colcon --log-base /opt/agv-lyrical/colcon-log build --build-base /opt/agv-lyrical/build --install-base /opt/agv-lyrical/install --packages-select robot_navigation --symlink-install --event-handlers console_direct+)
source /opt/agv-lyrical/install/setup.bash
python3 -m pytest -q ros2_ws/src/robot_navigation/test
python3 -m pytest -q ros2_ws/src/robot_navigation/test/test_camera_geometry.py ros2_ws/src/robot_navigation/test/test_simulation_fixtures.py ros2_ws/src/robot_navigation/test/test_trader_departure.py
```

For live runs, open the dedicated Windows CoppeliaSim at port 23010 and leave it stopped. From the repo root in Windows PowerShell, start the pacer:

```powershell
& "$env:USERPROFILE/.codex/tools/agv-python/python.exe" simulation/coppeliasim/runtime/native_pacer.py --port 23010
```

From the sourced AGV-Lyrical shell, reproduce the Trader acceptance batch with a fresh output directory:

```bash
python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 --roles trader --n 2 --seed 20261201 --output "$(mktemp -d /opt/agv-lyrical/runs/trader_pullout_recheck.XXXXXX)"
```

When resuming Evader and Hunter, replay their seeded oracle baselines with:

```bash
python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 --roles evader hunter --n 2 --seed 20261201 --output "$(mktemp -d /opt/agv-lyrical/runs/evader_hunter_recheck.XXXXXX)"
```

## 2026-12-02 — Codex handoff — sync and task availability, 07:52 Pacific

- **Done.** Verified the clean `sim/dev` checkout at `4a7c352` against both remote branches. The merge and push were already current. The prior session updated both claimed Events rows in `e511787` at 07:47 Pacific. This session skipped those rows under the recent-push rule. No code, configuration, or board edits. No tests or matches run this session.
- **Half-done.** The Trader results in the preceding handoff still apply. Both seeds completed four trades with zero contacts. Eight departures met the 0.85 m bound. Both seeds failed the 1.60 m staging reverse limit and seed 1 also missed the exit deadline. The Open FW10/J13 task depends on a persistent servo snap after J12. The board still lists J12 as waiting on Johnny. MATLAB R2026a was unavailable in the checked Windows installation path and MATLAB was absent from PATH.
- **Next.** Resume Trader from the saved seed-1 post-1 approach. Record the staging, stopped docking and realignment transitions before changing them. First reproduce the repeated reverse near staging, then check the fix against the same approach. Keep the selected MPPI candidate `bc6806c` and the departure bound. The preceding handoff contains the trace locations, live pacer command, and full-match command for later acceptance.

Build and run the existing focused Trader regression from the repo root in AGV-Lyrical:

```bash
source /opt/agv-lyrical/environment.bash
(cd ros2_ws && colcon --log-base /opt/agv-lyrical/colcon-log build --build-base /opt/agv-lyrical/build --install-base /opt/agv-lyrical/install --packages-select robot_navigation --symlink-install --event-handlers console_direct+)
source /opt/agv-lyrical/install/setup.bash
python3 -m pytest -q ros2_ws/src/robot_navigation/test/test_trader_departure.py
```

## 2026-12-02 — Codex handoff and Trader transition plan before implementation

The existing Events rows are claimed on sim/dev. Johnny clarified that a completed Codex handoff releases the row. Replayed seed 1 post_1 (second trade, northeast) from the saved truth samples aligned to referee_start_s=24.32. Between the post_3 departure and first DOCK, negative speed below -0.015 m/s integrated to 4.29 m. DOCK at 153.54 s returned REALIGN at 156.20 s, then DOCK at 159.34 s returned REALIGN at 162.38 s. Successful DOCK began at 165.60 s. The independent route audit measured 4.945 m overall. At the first rejected pose the heading was 0.154 rad off the post axis while the robot was still well outside the mouth. The old fixed outer yaw cutoff was 0.15 rad, including when steering toward the centreline.

Plan: GO_TO_POST keeps Nav2 for transit. Where the car has already reached a recoverable outer approach with fresh tag/scan agreement, capture it once and command a stop instead of repeatedly reversing to meet a single staging pose. Recheck stopped linear and angular speed and approach geometry before DOCK. DOCK should steer a forward curve that removes lateral error and straightens before pocket entry. A useful corrective heading outside the mouth may exceed the previous fixed outer cutoff. Keep the tight inner alignment gate, missing-perception stop, two-wheel check, continuous beep, and independent 0.85 m departure gate. If geometry becomes unrecoverable return to staging. Test the measured failed inputs, both offset signs, stopped entry and loss of observations. Compare the same short native or ROS post_1 approach before launching serial full matches. Keep existing MPPI bc6806c and measured geometry/J6.

## 2026-12-02 — Codex handoff — first post replay passes, full Trader runs next

Committed def913a. Same recorded 153.54 s post_1 DOCK pose, independent ROS/referee and native plant, fresh controller, at rest. Original core returned REALIGN twice. Candidate recorded one credited trade at 10.80 s and zero REALIGN or contacts. Both runs passed timing/delivery. Ten focused tests passed. No full match result yet. Report: simulation/coppeliasim/reports/event4/trader_seed1_post1_replay.json. No Pi or firmware work. Staging on the incoming leg is still a separate full-match gate.

From the AGV-Lyrical repo root, source /opt/agv-lyrical/environment.bash then /opt/agv-lyrical/install/setup.bash. With the Windows native pacer on 23010, run:

```bash
python3 simulation/coppeliasim/runtime/event_match.py --sim-host 192.168.86.53 --tuning-file ros2_ws/src/robot_navigation/config/mppi_tuned.json --scenario simulation/coppeliasim/runtime/trader_seed1_post1_approach.json --output "$(mktemp -d /opt/agv-lyrical/runs/post1.XXXXXX)"
python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 --roles trader --n 2 --seed 20261201 --output /opt/agv-lyrical/runs/trader_staging_20261202/full
```

## 2026-12-02 — Trader post_4 staging follow-up plan

The first full seed with def913a credited all four trades, exited in 291.72 s, and passed all controlled departures. Approach reverse into post_1 fell to 0.623 m. The approach into post_4 still used 1.824 m against 1.60 m, with zero REALIGN decisions. From the recorded post_4 approach at 220.90 s, the centre was laterally displaced by -0.168 m with +0.311 rad heading error, already moving toward the centreline. GO_TO_POST continued reversing because the capture gate treated an inward heading like an outward heading.

Transition refinement: allow STAGE_STOP for a larger heading error only when it closes the observed offset. Estimate the residual offset over the remaining outer approach while unwinding the heading. Keep the original stopped handoff, tag/scan requirement and inner pocket gates. Restart from the observed post_4 pose in a short ROS run and require a credited first trade without restaging. A fresh full seed is necessary to assess the incoming route. Do not change the reverse budgets.

## 2026-12-02 — Trader post_4 replay outcome and revised transition plan

Seed 2 passed all gates at 271.06 s with the original def913a capture. The short post_4 inward-capture experiment failed: from the 220.90 s pose it drove for 1.52 s, then correctly stopped for missing tag/scan agreement. No confirmed trade at the 23 s fixture timeout. Discard the wider capture candidate. Keep the tested def913a corridor and the perception stop. Instead, aim Nav2 a tunable 0.25 m farther out along the opening normal. This gives the servo more room to straighten and preserves the original staging reference in the independent reverse audit. Keep the original pose as a valid stopped handoff. Replay the post_4 transit from its 205 s pose, then check full match acceptance only if the short case passes.

## 2026-12-02 — Codex handoff — post_4 transit replay passes, final seeds next

5236204 aims Nav2 0.25 m farther out. Both transit replays started at rest from the same seed-1 205 s pose. The original capture used 0.991 m of reverse and the new staging goal used 0.605 m. Both earned a valid trade without realignment, contact or timing failures. A cold restart did not reproduce the full leg's 1.824 m, so keep the full incoming-leg gate. The report trader_seed1_post4_replay.json also retains the earlier failed inward-capture experiment. Eleven focused tests passed. Exact short test: use the event_match.py command above with trader_seed1_post4_approach.json. Next: repeat the two full original Trader seeds with the same command and output directory /opt/agv-lyrical/runs/trader_staging_20261202/final. No full result yet for 5236204.


## 2026-12-02 — Codex handoff: Event 2 refresh claimed after sync

- Pulled sim/dev through 08b53f5 and merged origin/johnny/dev d22994f (already an ancestor). The requested Event 2 rows were already Done at 5153040/35189ac, with a retained 7/7 truth-scored QA matrix. Reopened only these two Codex rows for the newest measured-camera and crossing requirements; existing work and failed historical reports stay intact.
- Latest shared decision supersedes STRATEGY 0B's older 0.10 m target: aim about 0.20 m beyond each tape far edge. Current race core still targets 0.10 m at turn. J19 camera source now has height 0.205 m, fx 440/fy 499, front lens X 0.17 m, horizons 85/114; scene camera loader/mounts still retain earlier assumptions.
- Next: implement camera projection/mount refresh and configurable far-edge crossing, focused offline regressions, then isolated native CoppeliaSim runs with source timing and independent lane/crossing checks. Preserve the user's open Ramp.ttt scene. WSL executable currently reports not installed; verify runtime availability before claiming any new ROS launch/run result. No Pi/hardware work.
- Uncommitted: only this claim and board update, included in the claim commit.


## 2026-12-02 — Codex handoff: Event 2 measured-camera/crossing implementation passes first native run

- Updated camera loader, saved Events/race scenes, camera-only manifest/URDF transforms and bridge projection for J19 height 0.205 m, front X +0.170 m, rear -0.110 m, horizons 85/114, fx 440/fy 499. Native square-pixel images receive a centred affine crop/resample; ROS CameraInfo and ground-truth visibility use distinct focal lengths. The patch audit confirms all non-camera poses/masses/static/respondable settings unchanged. No shared johnny or hardware-owned source edited.
- Race core now tracks the tape FAR edge. Ground truth reports the near edge, matching the latest detector notes; runner adds configured tape width (default 0.05 m) and measured early-distance correction (default 0.05 m). Both legs target 0.20 m beyond the far edge. A stopped-short run creeps in the current travel direction, then stops before reverse/DONE. Simulation oracle sets distance bias correction to zero unless an equal observation bias is injected. These parameters are exposed in the wall-clock-default real-car launch.
- Fresh tests: 107 passed, 15 ROS-dependent skips, 47 subtests passed. Native graded-course audit 14/14 passed, lane stream 29.866 Hz, zero contacts; both calibrated images inspected. First native full-speed 6 m/5 deg run passed independent 3D tire-plane, footprint, mode, stop and source-rate gates: finish crossing 8.56 sim s, max centre deviation 0.03863 m, turn/final-rest FAR-edge overshoot 0.18199/0.18381 m, zero contacts.
- New race_native.py uses production pure core plus actual Lua dynamics/queued sensors, with optional wall pacing; it does not test ROS transport/launch or real image perception. This Windows host reports WSL not installed; no fresh ROS runtime result claimed. Initial RTF 0.294 under full native image rendering is too slow for wall-time transfer validation. Existing 7/7 ROS results remain labelled historical.
- In progress: eight-case native matrix (25/50/75/full, offset +/-0.25 m with +/-8 deg and measured extreme drift, lane dropout, 5 cm early tape bias). Next inspect results, finish rendered-ray check/docs and complete only the two Event 2 rows. User's open Ramp.ttt is untouched; separate hidden CoppeliaSim 23010 used. No Pi/firmware/hardware actions.
- Uncommitted: camera/race implementation, regression tests, saved camera/race assets and native evidence; checkpointed with this note. The active native_matrix.json is deliberately not committed until the batch finishes.


## 2026-12-02 — Codex handoff: Event 2 refresh complete, native 8/8 PASS

- Implementation committed/pushed e57e54f. Completed both claimed Event 2 refresh rows using existing course/runner implementations (5153040/35189ac) plus J19 camera/projection and latest 0.20 m far-edge crossing behavior. Both rows return to Done referencing e57e54f. No Events 3/4 rows or hardware-owned source changed.
- Final focused/current suite: 107 passed, 15 ROS-runtime-dependent skips, 47 subtests passed. Four actual rendered camera-ray checks passed, maximum error 0.5955 px. Native course audit 14/14 passed, no contacts; calibrated front/rear PNGs inspected. Projection marker objects were temporary and never saved. All modified-package/simulator Python sources parse.
- Native 6 m/5 degree matrix 8/8 PASS, including 25/50/75/full speed, +/-0.25 m offsets with +/-8 degree yaw and +/-31 deg/5 m drift, 0.8 s lane dropout/recovery, and injected 0.05 m early tape reading with matching correction. Source timing: wheel/IMU 25 Hz, scan 10 Hz, camera/lane ~30 Hz. Independent full-3D tire-plane and swept-footprint checks, stopped-before-reverse, actual steering modes and zero contacts passed every case.

| Case | Finish crossing (sim s) | Max centre deviation (m) | Turn far-edge overshoot (m) | Finish/DONE far-edge overshoot (m) |
|---|---:|---:|---:|---:|
| quarter | 30.70 | 0.0055 | 0.1783 | 0.1753 |
| half | 16.90 | 0.0090 | 0.1769 | 0.1767 |
| three_quarter | 14.16 | 0.0213 | 0.1740 | 0.1734 |
| full_centre | 8.56 | 0.0386 | 0.1820 | 0.1838 |
| full_left | 8.56 | 0.3029 | 0.1833 | 0.1876 |
| full_right | 9.20 | 0.3035 | 0.1826 | 0.1853 |
| lane_dropout | 13.06 | 0.0393 | 0.1811 | 0.1862 |
| early_tape_bias | 8.56 | 0.0386 | 0.1820 | 0.1838 |

- Matrix file: simulation/coppeliasim/reports/race_j19/native_matrix.json. Hashes identify production core, geometry helper, Lua source, harness and saved scene. Finish time uses the independent conservative tire crossing; overshoot columns are nominal straight-envelope distances past the FAR tape edge, turn at RETURN and finish at DONE. Physical residual speed at some stopped-threshold samples is <0.04 m/s, so these endpoint distances are not a separate full-rest audit. Worst centre deviation 0.30346 m; all complete swept footprints remain inside the 0.762 m lane halfwidth.
- Limits: ROS/WSL is unavailable on this host (wsl.exe reports not installed), so no fresh installed-launch/DDS run claimed. The prior seven ROS races and wall-clock launch probe remain historical evidence, not validation of the new source. Fresh native batch RTF 0.472-0.739: physics/sensor scheduling passes, real-time throughput does not meet the old near-real-time gate. No physical incline-load/coast or real-image detector acceptance. Source J7 flat-surface empirical law, J6 0.21 s, front/rear single-axle ~0.801 m centre radius; no Nav2/MPPI or crab in these race runs. No Pi/firmware/hardware access.
- Next field/runtime work: measure course length/grade/tape width; confirm J19 early near-edge bias, J12 physical-front S2 steering, J8 watchdog and J20 lane/tape performance; rebuild/recheck ROS launch and rate/delivery in AGV-Lyrical/Pi before transfer. Real-car launch defaults use_sim_time=false, explicit /race/start, no automatic arming. Override default tape width with actual measurement; unbiased ground-truth runs require tape_distance_bias_m=0.0. Exact native/ROS reproduction and current parameter meanings are appended to RACE.md.
- User's open Ramp.ttt was preserved. Dedicated hidden simulator only; temporary runtime is shut down after validation. No uncommitted implementation remains after the evidence/board commit.


## 2026-12-02 — Codex handoff: visible Event 2 demonstration and local replay

- User requested to see the race running. Pulled sim/dev (already current), opened a separate visible CoppeliaSim instance on 23010 and demonstrated the production Race core at 50% speed on the saved 6 m/5 degree QA course. Front-steer uphill, stopped top crossing, rear-steer reverse return and bottom stop completed; native checks PASS, truth finish 16.90 sim s, maximum centre deviation 0.00904 m, zero contacts. No Nav2/MPPI or physical-car control.
- A second passing run added only a temporary tracking vision sensor in a local demo-scene copy and captured 192 native rendered frames into the local race_replay.gif. This replay is rendered inside CoppeliaSim and excludes other desktop windows. Demo/replay files are under the main workspace outputs/race_live_demo, outside this Git checkout; no source or production scene changed. User's original Ramp.ttt remains open separately. Visible demo instance remains open and stopped for inspection. No Pi access or hardware action.
- No implementation/test changes. Existing Event 2 Done rows stay Done. Only this demonstration note committed/pushed; no uncommitted code.


## 2026-12-02 — Codex handoff: full-speed demo with continuous reversal request

- User requested 100% speed without the turnaround pause. Explained that reverse motion still passes through zero velocity. Created a LOCAL SIMULATION-ONLY ContinuousRace subclass in the main workspace outputs/race_live_demo; production Race, launch and car source remain unchanged. It holds uphill speed until the configured far-edge crossing target, then selects rear steering and immediately requests negative speed if fresh front/rear lane and wheel data are available. No stationary-confirmation/creep/steering-lead wait at that transition. Other stale-input and final-finish behaviors are inherited.
- Four local policy checks passed: continue uphill through the baseline braking point, immediate negative command while feedback is still positive, missing rear lane stops, and stale feedback stops. Visible native 6 m/5 degree run completed in 8.10 sim s, max centre deviation 0.03842 m, zero contacts, lane containment and both far-edge crossings pass. Reversal command was issued with +1.670 m/s measured speed; native samples decelerated +0.953 -> -0.034 -> -0.628 m/s without a stationary dwell. This signed-reversal transient uses the existing empirical simulator response and has not been measured on the physical drivetrain.
- Preserved full_speed_baseline_checks.json rather than reclassifying the production stopped-before-reverse requirement as passed. Local variant report excludes that requirement and the old stop-at-RETURN endpoint target, and explicitly checks immediate reverse command instead. Production eight-case acceptance is unchanged; no physical race-readiness claim. Native tracking-camera replay is race_full_speed.gif (100 frames, 100 ms/frame), local outputs only. User's original Ramp.ttt remains separate. No Pi/hardware actions; only this note committed.

## 2026-12-02 — Claude: Event 2 real-car demo today (field numbers + launch)

- Field (Johnny): 19 square tiles, 59.5-60 in each (lane 1.511-1.524 m), 10 ft (3.05 m) rise -> course ~28.84 m
  start->turnaround if the tapes sit at the ends of the 19 tiles; grade ~6.0 deg. Not yet tape-measured.
- Real car: `ros2 launch robot_bringup race_car.launch.py course_length_m:=28.84 speed_fraction:=0.25` = base_node
  with LiDAR safety OFF (reverse cap 0.4 m/s and the slope reads as an obstacle) + lane_node + race_runner.
  `johnny/race/race_go.py --check` (live readout, never arms) / no flag = arm, /race/start, 25 Hz CSV, disarm.
  Pi startup check: race_runner IDLE/front, base disarmed, safety False. No driving yet.
- Real-car risks for Codex's core: lane_width gate +-0.05 m vs the detector's smoothed width; tape plane gate 0.75 m
  over ~25 m of wheel odometry (3 % drift uses it all); creep 0.15 m/s uphill; no active brake downhill.


## 2026-12-02 — Codex handoff: publish full-speed demo in existing Event 2 folder

- User explicitly requested pushing the full-speed no-dwell simulation under the existing Event 2 folder and confirmed johnny/race; no new folder. This destination is explicitly authorized despite the usual johnny ownership boundary. Existing hardware race_go.py will not be edited.
- Merged origin/johnny/dev 7333652, resolving append-only notes by retaining both tails and retaining the incoming Claude real-car row plus new 28.84 m/6 degree Open request. That separate real-course task is not claimed by this packaging request.
- Claimed publishing the portable simulation controller, replay runner/checks, scene, GIF and result directly in johnny/race. Remove local absolute paths, verify offline and against the published scene, document simulation-only reversal behavior and existing baseline gate differences, then push sim/dev. No new directories, Pi access or hardware commands.


## 2026-12-02 — Codex handoff: Event 2 full-speed demo packaged in johnny/race

- Added the user-requested full-speed continuous-reversal simulation directly to the existing johnny/race folder: Event2_Speed_Demo.ttt, sim_speed_demo.py, sim_continuous_reverse.py, test_sim_continuous_reverse.py, event2_full_speed.gif, event2_full_speed_result.json and SIM_SPEED_DEMO.md. No new directory. User confirmed this destination; race_go.py and production race/launch source were not edited.
- Removed machine-specific paths from the runnable package. Script resolves the repository from its own location, loads the supplied scene on a stopped dedicated CoppeliaSim port (23010 default), and writes the replay/result alongside itself. It creates no output directories, launches no ROS/Pi process and includes explicit simulation-only policy documentation.
- Four offline policy tests PASS. Fresh packaged 100% run PASS on 6 m/5 degree QA scene: independent return crossing 8.10 sim s, max centre deviation 0.03836 m, zero contacts, lane/crossing/mode/source-rate gates pass and immediate reverse command proven while feedback is positive. Preserved original stopped-policy acceptance as a nested report with its intentional failure instead of claiming baseline compliance. GIF frame count/100 ms playback and report source/scene hashes checked. Physical drivetrain reversal, real image detection, ROS transport and longer field course remain unvalidated.
- Next: use johnny/race/SIM_SPEED_DEMO.md to replay from a clone. Existing 28.84 m/6 degree Open request is separate and untouched. No uncommitted implementation after publishing; no Pi/hardware/firmware action.

- Publishing completion: implementation ec4bc46 pushed to sim/dev, task moved to Done. Four offline checks and packaged native run passed; 96 replay frames verified. Files are all directly under the already-existing johnny/race directory. Only the older Codex MPPI board row was trimmed to maintain the ten-row limit; historical results remain in this log.

## 2026-12-02 — Claude: Event 2 first real-car runs (blind: IMU heading hold + wheel odometry, 43b673d)

- Camera lane following failed at night: tile seams too faint (confidence 0 front even at dark_ratio 0.85-0.93);
  exposure 25 ms / gain 80 image is bright enough, contrast is the problem. Retry seams in daylight or tape lines.
- johnny/race/blind_race.py, base.launch safety:=false heading_hold:=true, course 28.96 m (1140 in, measured), aim
  +0.4 m past tape. 50 %: up 0.70 m/s 42.5 s, coast 0.20 m, down 0.90 m/s, finish 75.8 s. 100 %: up ~1.51 m/s
  20.2 s, coast 0.43 m from 1.53 m/s, down ~1.76 m/s, finish 37.8 s, rolled 0.47 m past start. Both completed.
- Reverse leg: heading hold limit-cycles (steering +-0.06-0.09, ~3.3 s period); Johnny saw rightward drift + weave
  near the end. Up leg: slow +-0.045 wander. Pending: Johnny's tape measurement of the turnaround overshoot.

## 2026-12-03 — Claude (with James): Event 1 tug — rear servo locked, new hitch, sim results

- tug.py: the rear servo must not move during the tug (team decision). `--steer-mode front` is now the default
  (rear held at rear_center_us), `--steer-mode 4ws` restores both axles. Set every frame because Control.stop() on
  any disarm/link fault resets the steer mode to 4ws and tug.py re-arms mid-pull. test_tug.py: 7/7 (rear stays
  centred incl. after a fault re-arm; 4ws still opposite phase). `--check` on the car: FW9, CMDERR 000. Not armed.
- Hitch (built): hole on the plate centreline 1.5 in from the plate rear edge (plate 4.5 in up); a 6.2 mm bolt hangs
  down from it (16 mm washer + nut), rope sits on the bolt 88 mm above the ground. Bolt grade not yet confirmed.
- CoppeliaSim tug scene (two Swerve V3 cars, outside the repo for now; SIMULATION ONLY): rope at 114 mm (straight in
  the plate) unloads the front axle to ~3 % of the weight at the ~46 N pull and heading error grows to 33-64 deg;
  at 88 mm the front keeps ~14 % (lift-off ~62 N) and heading error is 3-6 deg typical. Front-only steering held
  heading as well as 4ws (12 deg off-axis opponent: 4.0 vs 3.3 deg) and better against a +1 kg opponent drifting
  sideways (35 vs 65 deg, both stalemates). Sim caveats: +x-side bias in mirror matches; Bullet friction is
  slip-speed dependent (anchored pull ~30/38/46 N at 50/75/100 % duty), so compare J18 scale readings per duty.
- Seen on the car 2026-12-03: CMDERR 008 on ~half the telemetry lines with nothing sending (cleared after the USB
  re-enumerated); later IMU CAL 0/3/0/0 with H exactly 180.0 - check heading responds before a pull.

## 2026-12-03 — Claude (with James): Event 1 real-car practice pulls + high_school_demo.py

- 7 pulls, 100 % for 5 s, rope on the 6.2 mm bolt (88 mm), heading hold on, 5 s countdown. Logs:
  ~/test_logs/tug_20261203_2320..2327*.csv on the Pi. Rear servo stayed at 1500 us on every frame in front mode.
- Front-only (x5): heading swung LEFT at pull start every time, max 8 / 12 / 17 / 63 / 82 deg; front steering
  pinned at the 8 deg limit most of each pull. Run 3 jumped 82 deg in 0.2 s while throttle was still ramping
  (physically implausible) with a CAL change -> likely magnetometer disturbance from motor current (H is NDOF,
  mag-fused); other runs built up over ~1 s (possibly real yaw). Not separated yet: needs an eyewitness / chalk
  line and a --no-hold run.
- Rear-only (`--steer-mode rear`, x2, front at 1500 us every frame): max 2.3 deg (steering <= 20 % of limit),
  then 37 deg (steering pinned) -> large run-to-run spread; no conclusion on front vs rear yet.
- tug.py bug (not fixed): --countdown sleeps / the Enter prompt blocks without sending frames, so the board's
  250 ms command timeout disarms it (CMDERR 002) and tug.py re-arms at the start of the pull (~0.16 s lost).
- high_school_demo.py = tug.py with demo defaults: 100 % for 5 s after a 5 s countdown, rear steers, front centred.

## 2026-12-04 — Johnny/Claude: Event 1 hitch lowered to 2.75 in, chassis-mounted

- Hitch rebuilt: the rope point is now **2.75 in (~70 mm) above the ground, mounted to the chassis**. It replaces the
  6.2 mm bolt hanging under the plate (88 mm, 2026-12-03). Exact position along the car (relative to the rope-side
  axle) is not recorded yet.
- What this changes (scaled from the 2026-12-03 sim, not re-simulated): pitch load transfer is T·h/L with L =
  0.225 m, so at the same pull the front axle loses ~20 % less load than at 88 mm (46 N pull: ~14 N instead of
  ~18 N). Front lift-off pull scales from ~62 N to roughly 62 × 88/70 ≈ 78 N (assuming the same car weight;
  batteries/motors added since will move it). Expect a little less heading swing than the 88 mm practice pulls.
- Practice-pull logs ~/test_logs/tug_20261203_* were all at 88 mm: do not mix them with new pulls when choosing
  duty/ballast (J18). The CoppeliaSim tug scene (outside the repo) still has the rope at 88/114 mm.
## 2026-12-02 — Codex handoff: Event 2 real tile seams

- Claimed the lane detector task with explicit Johnny authorization to edit robot_perception. No J21 frames are in origin/johnny/dev at 77a3d5d. The Windows Tailscale client is on cpp.edu and SSH to the robot has not connected. Asked Johnny to sign in and stage the stationary car with cameras running. Prepare and test a local-contrast approach offline while waiting. Real-frame acceptance, exposure selection and Pi timing remain pending.

## 2026-12-02 — Codex handoff: tile seam candidate, J21 capture pending

- Added opt-in tile seam detection to robot_perception. The original dark-line path remains the default. When enabled and no strong dark pair is present, the detector samples a compact ground grid, looks for a narrow valley darker than both concrete shoulders, and requires a pair with sustained longitudinal support. The original dark evidence still supplies tape candidates. The /race/lane contract is unchanged.
- Windows synthetic acceptance: 17 tests passed, 21 subtests passed, one J21 real-frame test skipped for lack of images. Verified centre/0.30 m left and signed heading on both camera projections, rejection of faint transverse joints, and detection of dark tape at 3 m. The profiling tool and frame-regression logic were also exercised with a temporary synthetic batch. Host CPU means were 3.60 ms front / 2.99 ms rear (p95 5.70 / 4.60 ms); no physical Pi or ROS publish-rate result.
- Current reproducible commands from the repo root: `J21_FRAMES=/path/to/dated/batch python3 -m pytest -q ros2_ws/src/robot_perception/test/test_tile_seams.py` (explicit missing path fails), then `python3 ros2_ws/src/robot_perception/test/profile_j21.py /path/to/dated/batch` on the Pi. The profiler compares luma at fixed fitted seam positions across exposures for each pose/camera, records clipping and mean/p95 detector time. For an observation-only live run with cameras publishing, use `ros2 launch robot_perception lane.launch.py tile_seams:=true` and measure /race/lane publish rate per camera before enabling for racing.
- J21 capture remains at current origin/johnny/dev 77a3d5d with no published frame files. The Windows Tailscale client remains on cpp.edu with no matching swerve peer. Awaiting Johnny's sign-in and stationary course staging, or an existing frame location. Exposure/gain selection, real-frame acceptance, and Pi >=25 Hz validation remain pending. Board row stays In progress. No Pi or vehicle commands ran.

## 2026-12-02 — Codex handoff: J21 captured, real seam checkpoint and Pi timing

- SSH over Tailscale succeeded. Captured all five stationary positions, both cameras and five exposure/gain settings (50 upright 640x360 PNGs) in johnny/race/frames/20261202. Capture commit ccf291156274b4bae231b892b29146d11dbb01ff was pushed to johnny/dev and merged into sim/dev. No vehicle movement or arming commands ran.
- Johnny confirmed no tape was used. All 50 frames are therefore negative tape examples; real tape-distance acceptance remains pending. Added image-space local ridge/line pairing with a vanishing-point pitch adjustment for the faint longitudinal seams, plus two-sided dark-band tape confirmation. tile_seams remains opt-in and the JSON contract is unchanged. Width uses the known 1.524 m lane constraint, not an independent width measurement. The left-0.30 m regression allows 0.10 m error; this is preliminary calibration, not precise field localization.
- Latest offline run: 18 tests and 22 subtests passed, including existing synthetic coverage and real-frame pose checks. The faster ridge threshold detects 44/50 captured images and reports zero false tape detections. The previous threshold detected 49/50 but was slower. Tests currently require a common usable exposure setting across the required poses, not success on every captured image.
- Timed the isolated candidate on the physical Pi using profile_j21.py --repeat 6: front mean 21.916 ms / p95 29.259 ms; rear mean 38.393 ms / p95 57.553 ms; combined detector-only throughput 33.163 frames/s. Previous threshold: 21.161 frames/s. These are offline detector timings, not live ROS delivery rates or 25 Hz for each of two cameras. Candidate staged only under /tmp; live robot package unchanged.
- Exposure sweeps show very small luma differences and intermittent seam contrast. Do not claim a calibrated best exposure from this batch; verify controls actually take effect with the streaming camera before selecting a setting. Current capture script restores exposure 250/gain 80.
- Next: improve missed-frame robustness, verify camera controls and live per-camera /race/lane rate, and collect an actual measured tape example. Task stays In progress. Checkpoint includes lane.py, test_tile_seams.py and profile_j21.py; unrelated local Event2_Speed_Demo.ttt modification is left untouched.

## 2026-12-02 — Codex handoff: all J21 frames detected, faster Pi line search

- Pulled sim/dev and merged origin/johnny/dev: both already current. The only prior uncommitted file is the unrelated Event2_Speed_Demo.ttt binary; preserved without staging because its changed content has not been validated.
- Retain 3-level local ridge contrast and use one-degree Hough voting with continuous endpoint slopes. This avoids the 4-level threshold's fragmented seams and halves the expensive angle search. All 50 saved images now have usable lane confidence and zero false tape reports. Stronger regression checks every dated frame, all known front start/left/mid offsets within 0.10 m, and width in 1.47–1.57 m. Width remains constrained by known lane geometry. Future batches are no longer automatically labelled tape-free.
- Entire perception offline suite: 18 passed, 72 subtests passed. Isolated physical Pi timing, 10 repeats over 50 BGR 640x360 frames: front mean 16.874 ms / p95 22.271 ms; rear mean 24.930 ms / p95 35.253 ms; aggregate 47.843 detector frames/s. Full frame/contrast results and source SHA256 saved in simulation/coppeliasim/reports/j21_detector_pi.json. No live package replacement or actuator commands.
- Read-only live camera inspection: both nodes running, no base_node/race_runner/lane_node present. Current V4L2 readback on both cameras is manual exposure 6500, gain 100, brightness 255, different from the earlier capture sweep. These current values do not establish what controls applied during capture. No exposure/gain recommendation is validated yet.
- Next: isolated observation-only DDS delivery check, camera-control investigation and a labelled actual tape capture. Keep seam row In progress; actual tape and exposure acceptance are still outstanding. Then continue the remaining Codex rows in board order.

## 2026-12-02 — Codex handoff: live bench failure retained; Events next

- 43156e5 pushed the tested all-frame detector step. Ran a temporary staged LaneNode with its sole output remapped to /j21_probe/lane, alongside a separate DDS subscriber for a 15 s measured window after 3 s warmup. No vehicle/base/race process started or live package replaced. Probe processes exited afterward.
- Raw front/rear arrivals 28.13/26.67 Hz, processed output 9.8/9.8 Hz. Mean image-stamp-to-observer age 265.8/239.0 ms, p95 391.8/312.6 ms. Usable confidence on 147/147 front and 123/147 rear outputs. Read-only snapshots showed a bright indoor WORKBENCH with cables/laptop, not the ramp: these usable detections are false lanes. Preserve failure in reports/j21_live_bench_probe.json; this is not ramp live validation. Offline 47.84 FPS does not imply a live 25 Hz guarantee in arbitrary views.
- Seam row remains In progress with J22 for actual ramp delivery, verified capture controls and measured real tape. Johnny asked whether outside is needed: only for physical course-camera acceptance; simulation can continue indoors. Do not drive with this opt-in detector based on the current evidence.
- Reviewed remaining In progress Events rows against newest detailed notes: board was stale. Inward capture was rejected; current 5236204 farther-out staging passed the short post_4 transit replay, but full two original Trader seeds remain pending. WSL currently reports not installed and the old .codex/tools/agv-python runtime is absent. No fresh ROS full-match result can be claimed. Next perform the independent moving-target Hunter policy fixture and available native work, then the top Open course row. Uncommitted demo scene remains untouched.

## 2026-12-02 — Codex handoff: moving Hunter policy passes; long race claimed

- Added two temporal moving-target fixtures: lead a crossing target, reject stale observations, and exercise the three-shot closing-gap ladder at 25 Hz through occlusion and a temporary track dropout. Independent aligned-rectangle gaps check firing distance, shot spacing, stopped beep hold and absence of fabricated hit confirmation. No production Hunter behavior changed. These are policy fixtures, not moving-opponent Nav2/physical validation.
- Full current navigation suite: 109 passed, 15 ROS-dependent skipped, 47 subtests passed. Full two-seed Trader acceptance of 5236204 and tracked-input Evader/Hunter trials still require the missing AGV-Lyrical runtime; keep both Events rows In progress.
- Claimed next Open Codex row: native 28.84 m / 6 degree Event 2 at 25/50/100 percent. Latest physical note says measured 28.96 m, so retain the explicitly requested 28.84 m as the test scenario and label it. Report grade geometry separately from the flat-surface empirical motor/coast model: current sim cannot establish uphill 15-percent-duty stall or real downhill coast. Next start a dedicated hidden simulator and extend the native harness timeout/telemetry as needed for the longer course. Prior unrelated demo binary remains uncommitted and untouched.

## 2026-12-02 — Codex handoff: long-course timeout fixed before native batch

- The requested 28.84 m quarter-speed round trip has an ideal lower bound of 138.16 s at 0.4175 m/s, exceeding the core's fixed 120 s timeout. Added explicit positive finite race_timeout_s to Race, race_node and the standalone wall-clock-default robot_navigation/race.launch.py. Default remains 120 s; the upcoming long-course test explicitly selects 240 s. No real-car bringup/hardware source edited or deployed.
- Focused race suite: 13 passed, including default timeout, longer bounded timeout and invalid values. A separate hidden simulator was started on 23010 and built a new 28.84 m / 6 degree scene from the saved calibrated Events source. Scene/report are not yet validated or committed; next add sampled coast/creep audit and run 25/50/100 percent native cases. Physical incline-load/stall/minimum-duty remain unmeasured. Uncommitted long-course scene/build report plus unrelated pre-existing demo binary remain on disk while the timeout step is committed.

## 2026-12-02 — Codex handoff: coast audit tested; native long-course batch running

- cd42d77 pushed the bounded timeout change. Extended native harness with explicit timeout/case selection, independent command-tick sampled initial coast versus creep summary, and continued zero commands after DONE until physical truth speed <0.005 m/s for a final settling observation. Source hashes include the pure audit helper. Reports identify flat-surface empirical target limits and do not claim real incline stall/braking validation.
- Full navigation suite: 112 passed, 15 ROS-dependent skipped, 47 subtests passed. New audit fixtures cover both travel signs, separating coast from creep and reporting unobserved rest as null. Node/launch/native harness parse checks pass.
- Native three-case batch is running on dedicated hidden CoppeliaSim 23010, with rendered images and ground-truth lane observations, using `python simulation/coppeliasim/runtime/race_native.py --scene simulation/coppeliasim/scenes/AGV_Race_28m84_6deg.ttt --case quarter,half,full_centre --timeout-s 240 --unpaced --output simulation/coppeliasim/reports/race_28m84_native.json`. Do not launch concurrent scene-changing work. Scene/build/native report remain uncommitted until checked. Original user demo modification remains untouched.
- Claimed final Open Codex row (FW10 request status) for docs-only reconciliation while native batch runs: Johnny's latest Done row explicitly closes J12/J13 after no launch servo shift. No firmware change/build/flash is called for by that result. Next close the stale conditional request with this evidence, then inspect and publish native results.

## 2026-12-02 — Codex handoff: operator-assisted stationary ramp tests expose offset/glare failures

- Johnny took the disarmed car outside, centered it facing uphill and confirmed both green overlays followed the intended tile seams. Seven-second read-only sample: 25/25 usable per camera; median front +0.0461 m / -1.65 deg, rear +0.0035 m / +1.12 deg. The first estimated left move was NOT measured (operator clarified), so it is not a 0.30 m calibration label.
- At operator-confirmed measured 0.30 m left of lane center: front 25/26 usable, median +0.2257 m; rear 26/26 usable, median -0.2190 m (reverse-travel sign). Both under-read about 7–8 cm. At measured 0.30 m right, direct headlights produced a false near-center front estimate and rear dropout. After glare cleared: only 17/25 usable on each stream; front median -0.0813 m versus expected -0.30 m; rear partly occluded by the vehicle behind, with intermittent wrong-side estimates. User was told the detector is not driving-ready and can bring the robot inside. No movement/arming/actuator publisher ran; users positioned the car by hand.
- Saved ten raw snapshots and field_labels.json directly in existing johnny/race/frames/20261202; five seven-second summaries with operator labels/control readback are reports/j21_field_*.json. No new Event 2 folder. Snapshot labels distinguish estimated movement, measured movement, glare and occlusion. Original fifty exposure sweeps are unchanged. Controls were only read: manual/6500/gain100/brightness255, with effective shutter still unverified.
- Added a fail-closed 2-percent saturation gate over the expected ground ROI, clearing stale debug state. Both saved headlight snapshots now return confidence zero offline. This is a clipping guard, not general obstacle/ground segmentation. The original dark detector remains default; tile_seams stays opt-in. LaneNode now keeps the latest image (depth 1) to avoid processing a backlog. Multi-threaded and separate-process experiments did not meet 25 Hz per camera; their architecture changes were discarded from the default launch/node. Reproducible isolated DDS replay tool profile_j21_delivery.py retains a --separate-cameras comparison; its output is remapped, non-actuating, and requires a nonzero ROS domain.
- Perception suite: 28 passed, 72 subtests passed, ONE explicit strict expected failure for the measured-right front offset. That known failure must be fixed and the marker removed before completing the seam task. Do not describe this as full field acceptance. Three failed replay experiments are retained in reports/j21_replay_delivery*.json; all are distinct from the earlier detector-only 47.84 FPS result. Current final combined-node replay is being checked separately.
- Native initial quarter-speed run timed out near the top without entering TURN. An audit-only duplicate command-row bug then prevented half/full report serialization; fixed by recording each command once with its truth fields. Rerun full-speed native course passed and half-speed run produced a valid failure report. A short-stall diagnostic quarter replay is running to capture tape/odometry reasons. Native scene/report files will be committed after review. Current navigation suite remains 112 passed / 15 ROS skips / 47 subtests.
- FW10 status row closed with d67416d evidence: Johnny's existing Done decision says J12/J13 servo-snap firmware is not needed. No build/flash. Historical oldest Codex Done row trimmed to keep ten; its results remain in this log. Remaining work: right-offset reliability, glare/occlusion robustness, actual tape and effective exposure, live delivery, and missing ROS full Trader acceptance. Pre-existing Event2_Speed_Demo.ttt modification remains untouched.

## 2026-12-02 — Codex handoff: long-course native results published; current field checkpoint

- 1317bb5 pushed the operator-labelled raw field captures, clipping guard, latest-image QoS, reproducible DDS replay tool, passing regressions and explicit known right-offset failure. No default multi-thread/process architecture change remains. Final staged combined-node replay at 30 Hz input each: front 21.00 / rear 19.15 Hz, all delivered recorded frames usable, no tape reports, age p95 57.39 / 73.98 ms. This is about 40.15 frames/s aggregate but FAILS 25 Hz per camera. Saved j21_replay_delivery_final_combined.json identifies the final source hashes. Temporary Pi observer/replay processes are gone; live packages/camera settings were not replaced.
- Finished requested native 28.84 m / 6 degree matrix with 240 s explicit timeout. Full speed PASS: independent finish 39.30 sim s, max deviation 0.03943 m, turn/settled-finish nominal far-edge overshoot 0.17674/0.18002 m, final truth speed 0.000072 m/s. Half speed FAIL: crosses return at 73.70 sim s, max deviation 0.00908 m, turn 0.16386 m, then lane-loss stop 0.76710 m past start without FINISH/DONE. Quarter FAIL: no TURN/return, max deviation 0.00540 m, stopped near top at conservative tire far-edge overshoot 0.559 m. Initial 240 s timeout report and later 15 s no-progress diagnostic are both preserved.
- Quarter diagnostic: controller estimate 27.6436 m vs truth 29.2720 m, 87 rejected tape readings. Half terminal estimate 4.8852 m vs truth -0.6256 m, 133 rejected tape readings. Full speed rejected zero. Retained all 0.75 m tape plausibility/lane/stop/crossing gates and the 3 m rendered course margin. Added Claude review request for physical incline/encoder implications; simulator wheel-versus-ground travel also needs diagnosis. Do not extrapolate a full-speed pass to general hill readiness.
- Sampled uphill initial coast: half 0.13409 m, full 0.42734 m; subsequent 0.15 m/s creep requests were 5 pulses/0.56 command s and 10 pulses/1.16 command s. Full downhill FINISH initial coast 0.39033 m, no creep. Current flat-calibrated wheel velocity servo cannot establish real incline stall, minimum-duty realization or freewheel stopping; no physical motor test performed. All native cases had zero contacts, lane-contained swept footprints and 25 Hz feedback / 10 Hz scan / ~30 Hz camera/lane source timing. Unpaced RTF below one; no new ROS matrix result.
- Detailed definitions, limits and reproduction commands appended to simulation/coppeliasim/RACE.md. Scene/build/full/half/quarter diagnostic hashes checked against their actual files; native report source hashes match the current harness/core/audit. Fixed the report serialization bug before valid half/full reruns. Navigation: 112 passed, 15 ROS-dependent skipped, 47 subtests. Perception: 28 passed, 1 strict known expected failure, 72 subtests. Parse checks pass. Next publish this evidence, then move the run/report row to Done with the evidence commit hash; the failed behaviors stay open in notes/review request.
- Next seam work is offline on the measured-right front failure and intermittent rear/occlusion false pairs, then repeat delivery and effective exposure/tape checks. User has been told the captures are saved and can bring the robot inside. Do not request another trip outside until software is ready. Events rows still need AGV-Lyrical full original Trader seeds for 5236204 plus tracked-input checks; WSL is not installed here. No code or hardware action can substitute for those missing validations. The only unrelated local file to preserve is johnny/race/Event2_Speed_Demo.ttt.

## 2026-12-02 — Codex handoff: saved at stop

- Evidence/implementation 542e5ad pushed to sim/dev. Moved the requested long-course run/report row to Done with that hash; this means the requested investigation is complete, NOT that the two failed scenarios are fixed. FW10 status is Done. Trimmed the oldest remaining Codex Done rendering-audit row to keep ten; all historical evidence stays in this log.
- Current source verification: navigation 112 passed / 15 ROS skips / 47 subtests; perception 28 passed / 1 strict known expected failure / 72 subtests. Valid native full run passes all gates; low-speed failures, field offset/glare/occlusion observations and sub-25-Hz per-camera replay are preserved, not waived.
- Next action: reproduce `test_field_lane.py::test_measured_right_offset_regression_still_requires_a_fix` on saved clear-right front image; inspect line pairing/geometry rather than applying an arbitrary offset gain. Keep centered/left and original J21 tests, both no-false-tape/glare guards, JSON contract and opt-in default. Improve delivery with profile_j21_delivery.py in isolated ROS domain 117 before another physical request. User is done outside for now. Actual measured tape/effective shutter and ROS full-game acceptance still pending.
- Temporary Pi probes are stopped; live packages and camera controls unchanged. Closed only this session's dedicated, stopped hidden CoppeliaSim process 3452 after all reports were saved. No physical drive/arm/firmware commands. All task work is committed; only the unrelated pre-existing johnny/race/Event2_Speed_Demo.ttt edit remains unstaged and preserved.

## 2026-12-02 — Codex handoff: real bounded camera checks; teammate baseline identification pending

- User explicitly requested real-car 50-percent camera steering, confirmed a local motor-power cutoff and supervision. Performed THREE bounded forward checks using a temporary /tmp wrapper around current production Race core and tile-seam detector. Each capped the request at 0.835 m/s, command distance 0.5 m and motion time 1.5 s; no reverse/full-course attempt. Real base used front steering, heading_hold=false and LiDAR safety=false on the user-described clear test course. The physical power cutoff/camera/Pi power was not operated. Wrapper always sends software zero/disarm at termination.
- First check stopped after a low-confidence frame: 15 command samples, last sample at 0.602 s / 0.18888 m integrated wheel distance / 0.67460 m/s wheel speed. This wrapper initially stopped on one bad frame, stricter than the production 0.2 s accepted-lane lease. Second check used the normal accepted-lane lease but the wrapper's 0.15 m / 8 degree error guard; stopped on that guard, integrated distance after settling observation 0.32608 m, peak recorded wheel speed 0.52864 m/s. Operator reported it stayed straight. A separate attempt did not arm because drive-status discovery had not completed; readiness now waits boundedly rather than assuming three seconds suffices.
- At user request, third short check widened only wrapper error margins to 0.25 m / 12 degrees with 0.12 s confirmation, retaining 0.2 s accepted-camera and 0.15 s wheel freshness stops. It ended on the combined stale-camera-or-wheel guard (the log does not distinguish which), integrated distance after observation 0.30343 m, peak recorded wheel speed 0.50118 m/s. All three runs acknowledged disarm. Initial post-release wheel samples showed small signed motion/slip; a later independent check after the first run read zero speed/disarmed. No camera-ground-truth path or full physical finish time measured.
- Full audit, all command/lane rows, unchanged source snapshots for each wrapper variant, source hashes and failed no-motion attempt saved in simulation/coppeliasim/reports/camera_real_bounded_trials_20261202.json. Local and Pi bound/freshness/error self-checks passed before execution. Audit validation confirms three executed checks, all disarm acknowledgements and request caps. This is experimental bounded real hardware evidence, not the standard camera-race launcher or acceptance of a complete race.
- User clarified teammate had verified the 0.30 m reference placements. Keep existing measured-left/right labels; do not downgrade them based on the intervening ambiguous "estimated" comment. No offset gain or calibration was changed.
- User reports a teammate previously completed a full CAMERA-controlled run and asks to reproduce that exact setup. Do not assume it was blind. Fetched all GitHub branches: johnny/dev remains ccf2911, Pi checkout ccf2911, only untracked servo_grass.csv there. Camera launcher race_car.launch.py and race_go.py are present (2857302). Published full-run notes and available completed Pi summaries are blind_20261202_175657.json (75.79 s) and blind_20261202_180010.json (37.82 s). All available race_*_check.csv logs stayed IDLE/blank with no course travel; no completed camera-run file found. Other remote branches contain no newer race implementation. This does not exclude another/unpushed teammate version. Requested its exact command/file/commit/link before substituting further controllers.
- Current physical state: every trial disarmed; this session's base_node was then shut down cleanly through its normal zero/disarm shutdown. No trial/drive process remains from this session, physical power untouched. All temporary trial code was staged under /tmp; installed robot packages/repo source unchanged. Preserve unrelated local Event2_Speed_Demo.ttt edit. Next: identify teammate's successful camera baseline from requested input and compare its actual settings/control/stop logic; do not claim these custom short checks reproduced it. Task remains In progress.

## 2026-12-02 — Codex handoff: published camera baseline checked, exact teammate version unresolved

- Bounded trial audit pushed as 8ac3588. User does not know the teammate's command/file, only that Claude ran it successfully with cameras. Preserve that report as unresolved evidence; do not repeatedly assume the user means blind_race.py. Examined all remote heads (johnny/dev ccf2911, sim/dev, main, older claude/project-thread branch), Pi test summaries, all saved race_*_check.csv state/distance columns, ROS camera-race launch logs and relevant home/tmp scripts. No available completed camera-run record or alternate working camera script found. No accessible Claude project history exists on this Pi or a matching local Windows project folder. The teammate may have used another/unpushed configuration; its identity remains missing.
- All historical saved camera check rows were IDLE/blank with effectively zero travel. Available completed 75.79/37.82 s summaries are explicitly blind_20261202_175657/180010.json, but these do not disprove another teammate run. The published camera setup is race_car.launch.py plus race_go.py (2857302); it differs from the custom short wrapper. Keep that distinction clear to the user.
- Started the UNCHANGED installed published camera stack, course 28.96 / fraction 0.5 / debug false, DISARMED, and ran race_go.py --check under a 10 s timeout. Terminal consistently showed front/rear confidence 0.00 despite arriving image/lane messages at approximately 25–30 Hz, zero wheel velocity, IDLE and disarmed. A current front snapshot confirms the camera still views the ramp/faint tile seams. The cameras are producing images; the old published lane detector is not recognizing them in this configuration. This check did not enable the staged opt-in detector and did not arm/move the car.
- The timeout/interrupt left that latest check CSV empty, so no CSV sample count or complete recording is claimed. Observations are from the actual terminal readout and snapshot. Saved scope/limitations in reports/camera_baseline_identification_20261202.json and camera_published_front_20261202.png. Then stopped only our published-stack launch through normal shutdown; base/race exited, lane_node emitted a shutdown-time callback conversion exception. Physical camera/Pi/motor cutoff switches untouched.
- User was told there is no need to remain outside while baseline identification continues. Do not ask for another outdoor session or run a different full controller under the claim it reproduces the teammate setup. Need the actual command/configuration or Claude history from the teammate's machine to settle that provenance; current evidence supports only the checks above. Real-camera row stays In progress, all physical drive processes from this session stopped/disarmed. No installed files or real-car source changed. Unrelated Event2_Speed_Demo.ttt modification remains preserved.

## 2026-12-03 — Codex handoff for stationary ramp camera calibration

- Johnny requested remote camera calibration and notification when outdoor help is needed. Pi regained Tailscale connectivity after Johnny confirmed SSH. Started only the two wide camera streams. Neither drive nor race program was started.
- Both N60s report a hardware gain range of 0–100. The earlier capture script requested 150 and 255 without checking the result, so those filename labels do not establish actual gain. Added `ros2_ws/src/robot_perception/test/calibrate_ramp_cameras.py` for stationary image bursts, control readback and restoration, signed measured lane offsets, and optional per-camera tape distances measured to the near edge from each lens. Only camera topics are subscribed.
- Indoor readback succeeded at 100/30, 250/30, repeated 100/30, 250/80 and 330/80, with fixed brightness 128. Both cameras restored the same manual 100/30 settings verified at the start. The repeated 100/30 luma changed from 89 to 15 front and 116 to 59 rear, so the indoor reference was unstable and no exposure recommendation follows. Summary in `simulation/coppeliasim/reports/j22_indoor_controls_20261203.json`.
- Perception suite remains 28 passed, 72 subtests passed and one expected right-offset failure. Calibration scoring exercised with synthetic correct, wrong and missing evidence. Candidate line-filter variants that improved the single right-offset image regressed other saved captures and were not selected. Next obtain stationary centered ramp captures with one or two across-lane black tape strips at independently measured distances, then verify plus/minus 0.30 m on the same straight lane section. Camera controls and real tape distance remain open until measured under field conditions.

## 2026-12-03 — Codex handoff for live daylight ramp results

- Johnny staged the centered stationary car with no tape, then measured the centerline 46 cm from the right seam. With a 1.524 m lane, that is approximately 0.302 m right of center. No drive process was launched. Restarted camera publishers after they disconnected during the move to the ramp. The temporary publishers from this session were stopped after the captures.
- Centered exposure sweep: 202 samples total across both cameras and all five settings. Each camera/setting passed the 90-percent gate within 0.10 m of center. Median front offsets were +0.063 to +0.068 m, rear -0.023 to -0.021 m in reverse-travel sign. All samples were usable and none reported tape. Repeated 100/30 settings yielded ground medians 125 and 126 front, 128 and 130 rear. All settings fell within those same measured ranges. All requested controls read back and the sweep restored manual 100/30 and brightness 128. Use 100/30 as the tested daylight setting for this surface. The near-identical luma does not establish effective shutter timing or night performance.
- At the measured right offset, front median -0.229 m and 20/21 within 0.10 m of target, so the front passed this daylight check. Rear median +0.264 m, but only 10/19 within tolerance. Usable rear results ranged +0.012 to +0.301 m. A saved Pi snapshot shows a manhole and an uneven seam through the rear view, but cannot establish the cause of each jump. No tape reported on either camera at this position. Full evidence in reports/j22_ramp_centre_20261203.json and reports/j22_ramp_right_20261203.json. The prior night right-offset failure still applies.
- User was released from outdoor testing. Keep the seam row in progress for rear stability, night exposure and measured tape distance. Replay of likely alternate pairs or a fresh rear burst with independently marked seams would help isolate the jumps. Future complete real-tape check requires a black strip and distance from the lens to the edge facing that camera. No stored geometry or production lane-detector changes were made.

## 2026-12-03 — Codex handoff — Trader post_1 realignment fixed, post_4 navigation still open

- **Done.** Retained the stopped staging handoff and forward docking controller from def913a in 608cd11. The saved seed-1 post_1 replay reproduced two docking restarts on the old controller and zero on the fix. On the refreshed camera scene, the latest replay credited the trade at 10.80 s, with zero restarts, approach reverse, or contacts. The replay checker now detects a return to staging even when the one-tick REALIGN message falls between status samples. See simulation/coppeliasim/reports/event4/trader_seed1_post1_replay.json.
- **Full matches.** The retained controller completed four trades and exited on both original seeds, in 291.72 s and 271.06 s. Zero contacts, out-of-bounds events or docking restarts. All eight departures satisfied 0.85 m. Seed 1 used 0.623 m approaching post_1 (previously 4.945 m), but used 1.824 m approaching post_4 against 1.60 m. Seed 2 passed all gates. Raw data: /opt/agv-lyrical/runs/trader_staging_20261202/full. Report: trader_staging_first_acceptance.json.
- **Rejected experiment.** Moving every staging goal 0.25 m outward (5236204) improved the short post_4 transit, but failed both full seeds. Seed 1 used 3.239 m approaching post_1 and restarted docking once. Seed 2 moved in reverse 14.643 m from the target staging point, beyond the permitted zone. Both completed four trades and exited, with zero contacts. Raw data under the sibling final directory; report trader_offset_staging_acceptance.json. The branch uses the original staging goal again.
- **Current scene verification.** Two initial runs with the refreshed J19 camera scene stopped before the event because the sensor publication queue filled. 45dbad1 applies the centered axis-aligned calibration crop with Pillow's bicubic resize. An isolated 640 x 360 test measured about 1.9 ms/image versus 17.1 ms for the general affine call. The live post_1 replay passed at 30 Hz front/rear, 25 Hz wheel/IMU, 10 Hz scan, RTF 0.984 and passing delivery. The navigation package built; 11 targeted event/fixture tests passed and 8 camera tests plus 2 subtests passed. Only the short replay ran on the refreshed scene. Full-match results above used the recorded earlier scene. Oracle tags were gated by simulated LiDAR with truth localization. No real perception, hardware or firmware tests. No Pi access. The session's local pacer was stopped.
- **Half-done / next.** Both combined Events rows stay In progress. For Trader, isolate the incoming Nav2 shunting before the first post_4 DOCK, between the second-to-last departure and the stage stop at 235.40 s in full/trader_01_seed20261201. The cold-start 205 s transit used only 0.991 m with the retained controller and does not reproduce the full excess. Preserve incoming heading, velocity and planner history when reproducing it. Keep the stopped docking entry, both reverse gates, MPPI bc6806c, Nav2 1.5.2 equivalent opposite-phase radius 0.39651 m and J6 0.21 s. No Hunter or Evader changes in this work.

From the repo root in AGV-Lyrical:

```bash
source /opt/agv-lyrical/environment.bash
(cd ros2_ws && colcon --log-base /opt/agv-lyrical/colcon-log build --build-base /opt/agv-lyrical/build --install-base /opt/agv-lyrical/install --packages-select robot_navigation --symlink-install --event-handlers console_direct+)
source /opt/agv-lyrical/install/setup.bash
python3 -m pytest -q ros2_ws/src/robot_navigation/test/test_simulation_fixtures.py ros2_ws/src/robot_navigation/test/test_calibration_events.py ros2_ws/src/robot_navigation/test/test_trader_departure.py -k 'staging or tag_servo or trade or corrective or docking or occupied or restart'
python3 -m pytest -q ros2_ws/src/robot_navigation/test/test_camera_geometry.py
```

With the dedicated Windows simulator stopped on port 23010, start the pacer from Windows PowerShell at the repo root:

```powershell
& "$env:USERPROFILE/.codex/tools/agv-python/python.exe" simulation/coppeliasim/runtime/native_pacer.py --port 23010
```

In the sourced AGV-Lyrical shell, use a fresh output directory for each run:

```bash
python3 simulation/coppeliasim/runtime/event_match.py --sim-host 192.168.86.53 --scenario simulation/coppeliasim/runtime/trader_seed1_post1_approach.json --tuning-file ros2_ws/src/robot_navigation/config/mppi_tuned.json --output "$(mktemp -d /opt/agv-lyrical/runs/post1.XXXXXX)"
python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 --roles trader --n 2 --seed 20261201 --output "$(mktemp -d /opt/agv-lyrical/runs/trader_acceptance.XXXXXX)"
```

## 2026-12-03 — Codex handoff and Trader post_4 transition plan

- Resumed both existing claimed Events rows. Replayed the original saved seed-1 full trace through the independent undock/route auditor with its recorded referee epoch, beeps, physical poses and velocities. Post_2 to post_4 exactly reproduces 1.8236090727 m route reverse, all within 0.358 m of staging, in addition to its 0.797929 m departure. At 205 s the incoming pose was (-8.447154,-4.719885,-1.481734), v=1.000201 m/s, yaw rate=0.253782 rad/s. Between GO_TO_POST at 192.06 s and capture at 235.40 s the saved Nav2 history has 14 plans and 1077 controller commands, including 340 below -0.03 m/s across 12 runs. The 204.46 s Reeds-Shepp path itself contains 0.312 m of reverse and no new path is recorded until 232.42 s. A separate live baseline is running from the original match start with one uninterrupted Nav2 process across all prior legs. Its timings may differ from the recording.
- Before implementation: for simulated Trader GO_TO_POST/REALIGN, select a Dubins global path to the existing oriented staging goal. Preserve reversible MPPI for local correction, the stopped STAGE_STOP to DOCK handoff, direct controlled reverse after a credited trade, and the normal planner for EXIT. Test planner selection and unchanged geometry/limits, replay the known post_1 docking regression, then run both original full seeds serially. Preserve failures and assess actual pose-trace reverse, restarts and forward progress.

## 2026-12-03 — Trader handoff (Claude Code for Johnny; Codex stopped at its usage limit)

- **Ownership change (Johnny).** Event 4 Trader -> teammate #3's Codex on `sim/trader`. Event 3 Evader/Hunter ->
  Johnny on `sim/event3`. Event 2 race -> teammate #2. Johnny integrates all PRs into `sim/dev`. Standing plan for
  the Trader: `docs/TRADER_ROADMAP.md` (sessions S0–S7, gates, workflow, when to contact Johnny).
- **Code layout.** `events.py` was split (37f49ff, bodies unchanged): `event_common.py` (shared types/geometry),
  `evader.py`, `hunter.py`, `trader.py`. `events.py` only re-exports, so every existing import works. Full
  `robot_navigation` suite 128 passed + 47 subtests before and after. `sim/dev` fast-forwarded to 9aeb2ab.
- **Measured: both full Trader seeds on 64b3e0d** (Dubins `DockApproach` staging planner, MPPI REEDS_SHEPP default,
  oracle tags + truth localization, grass). Report `simulation/coppeliasim/reports/event4/trader_dubins_staging_acceptance_20261203.json`.
  Raw runs `/opt/agv-lyrical/runs/trader_dubins_full.3mXmZF` (Johnny's machine). Order post_3 -> post_1 -> post_2 -> post_4 -> exit.
  - Seed run 1: FAIL. 308.14 s, 4 trades, 0 contacts, 0 restarts, departures 0.796–0.797 m. Route reverse by leg
    0.241 / 0.150 / **1.605 (into post_4, limit 1.60)** / 0. Staging-zone max 0.42 m (limit 1.10).
  - Seed run 2: PASS. 271.16 s, 4 trades, 0 contacts, 0 restarts, departures 0.794–0.799 m, route reverse
    0.193 / 0.262 / 0.196 / 0.
  - Post_1 fix holds in both (0 restarts). The Dubins planner reduced seed 1's post_4 leg from 1.824 m to 1.605 m.
    No Nav2 BackUp recovery ran. Seed 1 shows two controller "Failed to make progress" aborts. Whether they fall in
    the post_4 leg has not been checked.
- **Next (roadmap S1):** replay the seed-1 post_2 -> post_4 leg with `replay_trader_leg.py` and attribute each
  reverse run. Then A/B Trader-only MPPI tuning (`config/mppi_trader.json`, e.g. add `PreferForwardCritic`, which is
  not in the critic list today), progress-checker tolerances, or departure heading. Do not move staging goals out
  (5236204 rejected). Do not change the 1.60 m gate.
- **Commands used.** Isolated build so the shared install stayed untouched:
  `colcon --log-base /opt/agv-lyrical/trader/colcon-log build --build-base /opt/agv-lyrical/trader/build --install-base /opt/agv-lyrical/trader/install --packages-up-to robot_navigation --symlink-install`,
  then `event_benchmark.py --sim-host 192.168.86.53 --roles trader --n 2 --seed 20261201 --output "$(mktemp -d /opt/agv-lyrical/runs/trader_dubins_full.XXXXXX)"`.
  In a git worktree, export `GIT_DIR`/`GIT_WORK_TREE` (Linux paths) or `event_match.py`'s `git rev-parse` fails.
- **Event 3 baseline on the same day** (Johnny, isolated build, seed 20261201 n=2): evader_01 FAIL (hit at 73.7 s),
  evader_02 PASS (extracted 105.1 s), hunter_01 FAIL (valid hit, 18 collision steps), hunter_02 PASS.
- Uncommitted files: none.

## 2026-12-03 — Trader handoff (S0)
- Done: created `sim/trader` from `origin/sim/dev` e2f5b16 (no code changes); claimed the Trader row in TASKS.md (In progress).
- Measured: nothing yet. The machine used for this session is a Mac (Apple silicon, arm64, macOS) with no WSL, ROS 2, Docker or
  Nav2, so `install_lyrical.sh` (requires WSL2 AGV-Lyrical, Ubuntu 26.04 amd64) cannot run there. S0 moves to a Windows PC with WSL2.
- Half-done / next step: on the Windows PC, roadmap section 4 steps 1–6 (clone, `git switch sim/trader`, AGV-Lyrical install,
  build, full `robot_navigation` tests, CoppeliaSim on port 23010 + `native_pacer.py`, two-seed benchmark `--seed 20261201 --n 2`),
  then compare with the S1 table (seed 1: 308.14 s, post_4 route reverse 1.605 m; seed 2: 271.16 s PASS).
- Commands: none run against the simulator yet.
- Known failures + run dirs: none.
- Uncommitted files: none.
- Needs Johnny: none (environment move only).

## 2026-12-03 — Codex handoff for Event 2 real-car race with camera correction

- Claimed and pushed the requested row on sim/dev after pulling and merging origin/johnny/dev. The real-car launch accepts opt-in `heading_fallback:=true` and `tile_seams:=true`. Existing `race_go.py --check` and interactive arm/start/logger entry points still work. A healthy armed FW9 base reporting blended heading hold in 4WS is required to start the new policy. Lost wheel/IMU feedback or a lost/disarmed base latches a zero-command fault.
- Odometry controls the race. The same base PI heading loop used in the blind runner stays active under bounded camera trim. Confidence below 0.5, expired data, or implausible geometry removes trim without reducing speed. Moderate smoothed lane-width variation is accepted. Tape observations require three consistent reports from the active camera within a 6%-of-course window (minimum 0.75 m), then freeze at release if tape is explicitly enabled. Tape is logging-only by default pending measured tape evidence. Sim race defaults are unchanged.
- Uphill coast estimate uses 0.43 m at 1.53 m/s, scaled by squared speed. A stopped-short approach uses one 0.50 m/s creep request from the blind runner, capped by the requested speed and guarded by wheel progress. Reverse waits for rest. Downhill release uses zero throttle with an estimated 0.47 m coast from the logged 1.76 m/s return. Launch command, control assumptions, and logger instructions are in the Real-car section of `simulation/coppeliasim/RACE.md`.
- Windows navigation/hardware/perception suite: 176 passed, 15 skipped and one expected field failure before adding the ROS-only base-blending test. Pi temporary colcon build completed all five packages. Focused Pi suite: 43 passed and one skipped because the staged checkout excluded the dashboard protocol copy. The actual base drive method retained the same heading reference after adding and removing camera steering. On ROS domain 119 with remapped actuator output and synthetic inputs, the installed race runner rejected a disarmed start, ran with no camera, added a fresh trim, maintained speed after low confidence, and faulted on stale IMU. No physical drive or live package installation took place. Field acceptance of trim gains and downhill coast is pending.

## 2026-12-03 — Codex handoff for heading hold reverse limit cycle

- Read the original Pi `blind_20261202_180010.csv`. The 430 DOWN rows had median speed −1.764 m/s, normalized steering −0.097 to +0.061 and dominant period 3.68 s after excluding the first second. UP was −0.046 to +0.042. The heading column was empty. Saved source-log SHA256 in `simulation/coppeliasim/reports/heading_reverse_20261203.json`.
- Reverse PI gains 1.25/0.55 with 0.75 integral limit. Forward gains/limit remain 2.5/1.5/0.4. The opt-in hold target survives stops while the correction and accumulator go to zero. New arm, disarm, steering-mode change and invalid heading clear the reference. The existing launch enables retention for `heading_fallback:=true`; standalone base can opt in with `heading_hold_keep_target:=true`. Signed yaw recovery across ±180° and legacy recapture are tested.
- Actual code and measured geometry in a reproducible 25 Hz 4WS plant with J6=0.21 s and 0.06 s latency. Timing-only model did not weave. An explicitly fitted stress model with extra unmeasured effective lag/soft response produced 0.16179 steering peak-to-peak and 3.50 s period at −1.67 m/s with legacy gains. New gains gave 0.000995 and peak yaw 0.13° after 8 s. At logged −1.764 m/s, fitted swing reduced from 0.16152 to 0.000975. All 108 varied tuned stress cases were below 0.02 past 12 s. Worst lateral displacement was still 1.30 m at 20 s. The plant fit is a stress reproduction of the observed steering signature. The actual source of the weave and on-ramp lane containment remain unverified.
- Navigation and hardware suite: 150 passed, 16 skipped, 47 subtests. Focused Pi isolated workspace: 32 passed and one dashboard-copy skip, launch argument check and synthetic ROS start/trim/fallback/fault smoke passed. No physical run or installation to the car. Report, exact reproduction command and limitations in `simulation/coppeliasim/EKF_HEADING_BENCH.md`. Existing demo scene local edit left unstaged.

## 2026-12-03 — Johnny's Event 2 camera and heading-hold session

The native comparison used an isolated 28.96 m,
6.0° scene has faint longitudinal seams and black end tapes. The native
runner uses the real tile-seam detector on calibrated JPEGs, hybrid race
core, real wheel odometry and heading hold, with the scoring truth kept
out of the controller. Both speed cases start 1° off aim and drop the
camera stream for one second on the intended return leg. Focused offline
tests passed (77 passed, 1 skipped, 1 known field xfail, 72 subtests).
Both native cases failed an acceptance check. The results below govern use
of these commands. The immediate Pi step is the disarmed check.

These are Pi commands for a supervised session. Build from one `sim/dev`
revision in an isolated checkout. The base and camera detector load their
default measurements from the primary Pi checkout's `johnny/config`.
Verify those files agree before using the same setup on the course.

```bash
cd "$HOME/ETE-4851-Project"
git fetch origin sim/dev
git worktree add --detach "$HOME/ete4851-race-simdev" origin/sim/dev
cd "$HOME/ete4851-race-simdev"
diff -qr "$HOME/ETE-4851-Project/johnny/config" johnny/config
source /opt/ros/lyrical/setup.bash
colcon build --base-paths ros2_ws/src --symlink-install --packages-select \
  robot_description robot_hardware robot_perception robot_navigation robot_bringup
source install/setup.bash
```

Stop the dashboard and any previous drive launch before opening the
serial port. Leave an already-working wide camera publisher running.
If it isn't running, start only the cameras in their own terminal:

```bash
cd "$HOME/ete4851-race-simdev"
EXPOSURE=100 GAIN=30 BRIGHTNESS=128 bash johnny/cameras/start_cameras_wide.sh
```

The exposure is the tested daylight setting. Place the front tire edge
at the start line with the robot centered and pointing straight uphill.
Keep the local motor cutoff ready. The existing race launch runs with
LiDAR safety disabled for this course. The 28.96 m length is measured.
The nominal 0.05 m tape width and camera tape distance still need field
verification, so tape remains observation-only.

**1. Disarmed check.** Start the half-speed configuration in its own terminal:

```bash
cd "$HOME/ete4851-race-simdev"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 \
  speed_fraction:=0.5 heading_fallback:=true tile_seams:=true \
  target_overshoot_m:=0.4 use_confirmed_tape:=false debug:=false \
  config_dir:="$PWD/johnny/config" \
  camera_mounts_file:="$PWD/simulation/coppeliasim/config/camera_mounts.json"
```

In a second terminal run the read-only camera and wheel check:

```bash
cd "$HOME/ete4851-race-simdev"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
python3 johnny/race/race_go.py --check
```

Verify `IDLE`, `disarmed`, fresh wheel/IMU feedback and plausible camera
offset and heading signs. Stop the logger with Ctrl+C after the check.

**2. Half-speed track run.** Hold this powered run while investigating the
simulated finish-stop failure. First check wheel-distance agreement and
downhill stopping on the actual course. After resolving the finish
discrepancy and passing the course checks, use the existing launcher and
run this in the same logger terminal:

```bash
python3 johnny/race/race_go.py --timeout 90
```

Review the log and observe that both tapes were crossed, the car stopped
before reversing, stayed in the lane, and came to rest at the finish.
Save the CSV/JSON from `~/test_logs`.

**3. Full-speed track run.** Advance only once the half-speed track run and
the full-speed sim checks pass. Stop the half-speed launch with Ctrl+C
before starting the new one. Restage the car and repeat `--check` before
arming:

```bash
ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 \
  speed_fraction:=1.0 heading_fallback:=true tile_seams:=true \
  target_overshoot_m:=0.4 use_confirmed_tape:=false debug:=false \
  config_dir:="$PWD/johnny/config" \
  camera_mounts_file:="$PWD/simulation/coppeliasim/config/camera_mounts.json"
```

In the logger terminal:

```bash
python3 johnny/race/race_go.py --check
# Ctrl+C to close the readout after checking the disarmed state.
python3 johnny/race/race_go.py --timeout 90
```

## 2026-12-03 — Codex handoff for native rendered-camera race and connector recheck

Both CoppeliaSim runs used the Prompt 2 hybrid controller, Prompt 3
reverse heading gains, 1.524 m lanes, 28.96 m length and a 6.0° grade.
Each started 1.003° left of the course axis. The Prompt 1 seam detector
processed both rendered camera feeds with the production projection. The
runner kept simulator truth out of the controller and used it for scoring.
Tape feedback stayed in observation mode. The harness exercised the
production control classes directly; ROS transport and real-car braking
were outside this sim check.

| Speed | Bottom tape crossing from start | Maximum center offset | Turnaround stopped overrun | Finish stopped overrun | Result |
|---|---:|---:|---:|---:|---|
| 50% | 71.16 s | 0.546 m | 0.168 m | Unavailable | Stayed within the lane but drove beyond the 3 m bottom runout and fell. |
| 100% | 36.60 s | 0.671 m | 0.292 m | 0.228 m | Stopped at the bottom; the swept body extended 0.049 m across a lane seam. |

The overrun distances use the far edge of each tape and the corresponding
tire edge at rest. At full speed, the controller declared Done at 37.48 s
from start and the scorer confirmed the body was settled by 37.86 s.
The maximum swept lateral reach was 0.688 m at half speed and 0.811 m at
full speed against a 0.762 m half-lane. Both runs had zero non-road
collision steps.

Both feeds were intentionally withheld for one second during the return
(52.02–53.02 s at 50% and 26.01–27.01 s at 100%). Each case dropped 30
frames per camera and logged 19 heading-only control ticks at the normal
reverse request after the lane lease expired. Camera trim was active on
199 moving ticks at half speed and 75 at full speed. The camera stream
offered valid lane estimates on 180 front / 326 rear of 2,665 processed
frames per camera at half speed and 77 front / 142 rear of 1,124 at full
speed.

At half speed, wheel odometry still indicated roughly 5 m remaining near
the bottom crossing. The simulated car was still commanding reverse
when it left the road. The initial report treated a zero-speed value after
the fall as a stop. The finish audit now requires an on-road stop and
preserves the off-road projection separately. The existing recording
provides longitudinal/lateral endpoint evidence; future runs also record
the road-normal height. The plant uses a flat-calibrated drivetrain on
the 6° road, so this result alone cannot establish the physical car's
encoder error or stopping distance.

From the repository root with a stopped CoppeliaSim instance listening on
ZMQ port 23010 and the project's Python simulation dependencies installed:

```powershell
python simulation/coppeliasim/runtime/race_heading_native.py `
  --scene simulation/coppeliasim/scenes/AGV_Race_28m96_6deg_Seams.ttt `
  --output simulation/coppeliasim/reports/race_28m96_rendered_hybrid.json
```

A failed case makes the command exit 1 and retain its measurements in the
JSON. The archived result contains both cases.

After Johnny reseated the camera connectors, the Pi enumerated both
NexiGo devices. A stationary check using only the camera publishers on an
isolated ROS domain received upright 640×360 images. It measured 151
front frames at 19.42 Hz and 150 rear frames at 19.38 Hz. Both publishers
also logged about 18–21 FPS and zero malformed frames. Readback was manual
exposure 100, gain 30 and brightness 128. The tile-seam detector reported
confidence at least 0.5 on all 25 sampled frames per camera. Median offsets
were −0.021 m front and +0.108 m rear in their travel frames. No measured
pose or tape was established for this recheck. The connectors restored
usable images; delivery was below the 25 Hz target. Camera-only processes
were stopped after the probe. No base or race process was started.

The sim verification and command handoff are complete. The next field
step is the disarmed check above. Resolve the half-speed distance/stop
discrepancy and full-speed lane excursion before the corresponding powered
test. The seam detector row remains in progress for its field calibration and
rate work. The pre-existing local demo scene edit remains unstaged.

## 2026-12-03 — Codex handoff for supervised 50% Event 2 ramp run

- Johnny confirmed the course and runout were clear and watched beside the bottom tape with the motor cutoff. Ran once at 50% on the 28.96 m course using the hybrid 4WS controller, the reverse heading gains, tile-seam steering, and observation-only tape handling. The isolated Pi build's controller, detector, launch and logger sources matched `sim/dev` at 7608e86. The first start attempt stayed disarmed because logger discovery lagged. The retry waited for live drive, race and camera data in the logger before using the standard arm/start calls.
- Wheel odometry put the finish crossing at **68.65 s**. Coast began at 37.66 s uphill, reverse began at 38.70 s after stopping, and downhill coast began at 68.57 s. The controller reported `DONE` at 69.42 s with zero wheel speed and then acknowledged disarm. Median wheel speeds were 0.784 m/s uphill and 0.983 m/s downhill, with a peak of 1.09 m/s. Logger wheel distance read +0.191 m at rest relative to its start.
- Johnny observed that the car actually stopped **about 1 in (2.5 cm) short of the bottom tape** and crossed the right lane line slightly before correcting on the descent. The software reported a finish, but this run missed the physical finish and lane-containment criteria. Physical turnaround overrun was not measured. The 0.760 m peak camera offset is an estimate from a feed that intermittently changed seam pairs; it is not a physical measurement of the excursion.
- Camera steering was active in 838 uphill and 660 return logger samples. Heading-only fallback was active in 93 uphill and 78 return samples. That is about 90% camera-assisted among the 1,669 moving control-state samples. The preflight observed around 11–13 Hz per camera with the full stack loaded, below the 25 Hz target.
- Pi logs: `~/test_logs/race_20261203_143739.csv` and `~/test_logs/race_20261203_143739.json`. CSV SHA-256 `5d16a69af6448aa5639fafb256978ccff18e8390e323f170b6a5cf6522adc6d5`. The temporary launch and camera processes stopped. Recheck the physical finish reference and right-seam tracking before the next speed increase. No controller changes were made. The existing local demo scene edit remains unstaged.

## 2026-12-03 — Codex handoff for the second 50% Event 2 ramp run

- Johnny restaged the car and confirmed the clear lane and runout and the cutoff at the bottom. Repeated the 50% run with the same 28.96 m hybrid controller, reverse heading gains, tile-seam detector, and observation-only tape handling. No controller changes between runs.
- Wheel odometry estimated the finish at 68.65 s again. Uphill coast began at 37.55 s, reverse at 38.60 s, and finish coast at 68.52 s. The logger recorded `DONE` at 69.33 s at zero wheel speed, then confirmed disarm. Peak wheel speed was 1.16 m/s. The stopped logger distance was +0.211 m relative to start versus +0.191 m on run 1.
- Camera correction was active in 924 of 929 uphill driving samples and 721 of 740 return driving samples (98.6% combined, versus 89.8% on run 1). The peak absolute lane estimate dropped from 0.760 m to 0.510 m. The 95th percentile of the confidence-qualified offset fell from 0.585 to 0.114 m uphill and from 0.569 to 0.224 m on the return. Camera offsets and the wheel-based finish are estimates. Johnny observed the car stay inside its lane for the full run, with some side-to-side oscillation on the descent. It stopped about 3 in (7.6 cm) short of the bottom tape, versus about 1 in short on run 1. The trackside observation confirms the lane result and a physical finish miss despite the `DONE` status.
- Pi logs: `~/test_logs/race_20261203_144138.csv` and `~/test_logs/race_20261203_144138.json`. CSV SHA-256 `6e0f60e42c631194b514ebaea8f9b0e400ecdad989a2bcde437937084de9a5c6`. Temporary drive, race and camera processes stopped. The pre-existing local demo scene edit remains unstaged.

## 2026-12-03 — Codex handoff for supervised 100% Event 2 ramp run

- Johnny restaged the car and confirmed that the course, adjacent lanes and runout were clear and the cutoff was at the bottom. Ran the same 28.96 m hybrid 4WS setup as the two 50% runs, changing only the speed fraction to 1.0. Tile-seam camera steering was active, with wheel odometry controlling the stops. No code or calibration changes were made.
- Coast began at 17.75 s uphill, reverse began at 18.91 s after stopping, and downhill coast began at 33.98 s. The controller came nearly to rest and then used its existing 0.50 m/s reverse creep request. It estimated finish crossing at 35.53 s, released after creep at 35.71 s, reported `DONE` at 36.48 s, and acknowledged disarm. Median wheel speed was 1.66 m/s uphill and 1.92 m/s downhill, with a 2.20 m/s peak.
- Camera steering was active in 430 of 439 uphill driving samples and 288 of 371 full-speed return driving samples (88.6% together). Peak confidence-qualified camera offset estimates were 0.206 m uphill and 0.708 m downhill. These estimates cannot establish physical lane containment. Johnny observed clean uphill tracking, a larger lane excursion on the descent than in the half-speed trial, and a stop slightly short of the bottom tape. No measured tape gap was available. The physical finish and lane-containment criteria were missed despite the controller reporting `DONE`.
- Pi logs: `~/test_logs/race_20261203_144501.csv` and `~/test_logs/race_20261203_144501.json`. CSV SHA-256 `68eee77b080125bd52c2f6d80b98ddf9f2dc1e18bc1df20a68565dbe6c88788c`. The temporary launch and camera processes stopped. The pre-existing local demo scene edit remains unstaged.

## 2026-12-03 — Trader handoff addendum: macOS developer, offline leg bundles

- Teammate #3 works on a MacBook: no ROS/Nav2/CoppeliaSim. `docs/TRADER_ROADMAP.md` was rewritten for that.
  The Trader core, departure policy, `calibration.Plant`, the audits and `replay_trader_leg.py` are pure Python.
  Simulator runs go through **SIM REQUEST** rows for Johnny (roadmap section 5), and Johnny pushes the reports and
  leg bundles back to `sim/trader`.
- Without ROS sourced (plain Python + pytest/pyyaml/pillow), the whole `robot_navigation` suite passes or skips. Only
  `test_bridge_stream`, `test_event_lifecycle` and `test_simulation_referee` skip.
- New `simulation/coppeliasim/runtime/export_trader_leg.py` crops a full match to one leg (`result.json` plus
  `trace.json.gz`). `replay_trader_leg.py` now reads either a plain or a gzip trace. Four bundles were committed under
  `simulation/coppeliasim/reports/event4/trader_legs/` (seed 1/2, post_1/post_4). Each replays identically to its full trace.
- Post_4 leg: the Dubins global plan had 0 m reverse in both seeds. Seed 1 arrived ≤4 m from staging at heading
  −1.794 rad (staging yaw +0.785) at 0.99 m/s. MPPI then issued 18 reverse runs, and route start -> capture took 57.2 s.
  Seed 2 arrived at −1.295 rad: 2 reverse runs, 22.6 s. The roadmap's next step is arrival shaping (pre-staging
  waypoint) in `trader.py`, then a Trader-only forward-preference MPPI candidate.

## 2026-12-03 — Trader: the simulator runs on the Mac (correction to the S0 handoff)

- **Correction (Johnny):** there is no Windows PC for the Trader. The S0 handoff on `sim/trader` (5f1e925, "S0 moves
  to a Windows PC with WSL2") is superseded. Teammate #3 leads Event 4 on a 2022 Apple-silicon MacBook and runs the
  simulator there: CoppeliaSim 4.10 natively on macOS, ROS 2 Lyrical + Nav2 in an Ubuntu 26.04 ARM64 UTM VM, and
  one repo clone on macOS shared into the VM. Full steps: `docs/TRADER_ROADMAP.md` section 4B. S0 restarts there.
- **Opt-in portability changes** (Johnny's WSL default unchanged; verified in AGV-Lyrical: both guards pass by
  default, the VM flag is refused inside WSL, and the default scene path is unchanged):
  - `install_lyrical.sh` / `build.sh`: `AGV_LYRICAL_VM=1` allows a dedicated non-WSL Ubuntu 26.04 VM. Architecture
    amd64 or arm64.
  - `acceptance.windows_path` (used by `event_match.py`): `AGV_SIM_HOST_REPO=<repo root as the simulator host sees
    it>` remaps scene paths for a non-Windows simulator host.
- Not yet verified on a Mac: arm64 availability of every `ros-lyrical-*` package in `install_lyrical.sh`, CoppeliaSim
  headless camera rendering on macOS, and real-time timing gates in a VM. The roadmap says to record each one and use
  the SIM REQUEST fallback (section 5) if it is blocked.

## 2026-12-04 — Codex handoff (Evader + Trader prestage-A)

- Trader request complete on `sim/trader` in `52f848c` (tested `58b01a3`, candidate `dc0ea24`). Both cases made four trades and exited with zero contacts and restarts. Case 1 passed in 290.40 s. Case 2 failed the staging-zone reverse rule in 290.44 s. The report, post_4 bundles and exact build/run commands are on that branch. View them with `git show 52f848c:simulation/coppeliasim/reports/event4/trader_prestage_a_acceptance_20261204.md` and `git show 52f848c:docs/SHARED_NOTES.md | tail -n 43`. Teammate #3 owns follow-up. Run directory `/opt/agv-lyrical/runs/trader_prestage_a.4HTYZH`. First launch stopped before simulation in `/opt/agv-lyrical/runs/trader_prestage_a.8dDICZ` because WSL Git needed native worktree paths.
- Evader temporarily assigned to Codex at `cc8dbba`. Next action is to rebuild into `/opt/agv-lyrical/event3`, reproduce both Evader cases and inspect the final ten seconds of case 1 before choosing a fix. Remaining work covers hiding and extraction, event scoring and tracked-input trials. Hunter remains with Claude.

## 2026-12-04 — Claude: Hunter parked-target and line-of-sight fix (Event 3)

- **Cause (hunter_01/02 seed 20261201, run event3_baseline.CFWMp2):** both seeds reached stand-off ~0.19 m from the
  parked Evader at ~82 s and held fire ~5 s, firing only when the scripted Evader started moving (hunter_01: it then
  drove into the stopped Hunter, 18 collision steps). Replaying the recorded approach through the Hunter core with
  clear sight fires at 81.68 s (gap 0.397 m), so `EventNode.los` rejected the shot. Likely mechanism (costmap not
  recorded in the trace): the LiDAR return on the target's face marks a cell reaching up to one cell diagonal outside
  its rectangle, so the target occluded itself.
- **Fix a3750d6:** `los` endpoint footprints get a one-cell-diagonal margin (resolution*sqrt 2). `hunter.py`: for the
  first shot only, a steady gap on a stationary target (<= 0.05 m/s) counts as closing; ladder shots 2-3 still need
  closing. Tests: `test_line_of_sight_ignores_the_targets_own_marked_outline`,
  `test_parked_target_in_range_is_shot_without_waiting_for_it_to_move`. Suite 138 passed, 1 skipped.
- **Sim (isolated /opt/agv-lyrical/event3, oracle, truth localization, grass; run hunter_los_fix.nQPUNP):**
  hunter_01 PASS valid hit 75.42 s gap 0.389 m, 0 contacts (was hit 88.74 s, 18 contacts, FAIL);
  hunter_02 PASS valid hit 70.16 s gap 0.387 m, 0 contacts (was 87.26 s). Both shots fired on the approach,
  before the scripted Evader moved.
- **Open for Hunter:** only the parked-then-flee-toward-origin scripted opponent is tested. Next: an opponent that flees
  away from the Hunter (tests intercept + ladder), an Evader hidden behind a cover (search), tracker perception mode
  instead of oracle, and the real-car `los` cost: the margin also hides a genuine obstacle within ~7 cm of either body.
- Ownership: Evader = Johnny's laptop session, Hunter = Claude (desktop), both on sim/event3. Pull before pushing.
## 2026-12-04 — Claude: Hunter vs a fleeing Evader (Event 3)

- **New timed scenarios** `simulation/coppeliasim/runtime/hunter_flee_{side_slow,side_fast,mirror_fast}.json`: Evader hides
  deep in a zone (±4,4), flees at 66 s through a side zone to the diagonally opposite zone (0.5 / 0.8 / 0.8 m/s).
  Run with `event_match.py --scenario <file> --tuning-file ros2_ws/src/robot_navigation/config/mppi_tuned.json`.
- **Before (a3750d6):** 0/3. The linear lead trailed the Evader around its corner, and every goal change makes
  `event_node` cancel, zero and replan (≈1 s at zero velocity each), so a goal that follows the target crawled ~0.3 m/s.
- **575e7ea + this commit (`hunter.py` only):** cut-off at the Evader's safe-zone crossing (x=0 and/or y=0), first point
  on its straight path we reach first (0.6 m/s effective + 1 s replan, strategy tunables), else guard the crossing;
  sideways motion counts, only targets clearly moving away are led. Goal hysteresis 0.4 m (cut-off: position only).
  Cut-off goals arrive along the travel direction, not turned toward the Evader.
- **Sim (oracle, truth localization, grass, /opt/agv-lyrical/event3; runs hunter_flee.0DSiQi, hunter_regress.VnAEic):**
  side_slow PASS (hit 83.6 s, 0.39 m), side_fast PASS (77.8 s, 0.42 m, last-chance rung), mirror_fast **FAIL**
  (extracted 78.0 s), regression seeds PASS (68.8 s, 66.2 s; were 75.4 / 70.2 s), 0 contacts throughout.
- **mirror_fast cause:** the Evader slides sideways along y=4 at 0.8 m/s, so the cut-off point slides with it: 7 goal
  changes in 12 s, each ≈1 s at zero velocity (e.g. 70.2-71.3 s, 73.4-74.4 s), plus MPPI reverse shunts on the >90°
  turn from the Hunter's east-facing start. Fix options: (a) `event_node` preempts the active NavigateToPose goal
  instead of cancel+zero+resend (shared with Evader; Trader on sim/trader has its own copy, so a merge conflict), or
  (b) Hunter-only: a minimum hold time per goal / aim at the predicted crossing instead of the current one.- **Goal hold + predicted sideways crossing (this commit):** goals held >= 2 s unless they jump > 1.5 m; a mostly
  sideways Evader (> 60° off its entry direction) is cut off at the crossing predicted for when we arrive.
  Sim (runs hunter_flee.9pA6v6, hunter_regress.PL0GtW): side_slow PASS (82.2 s), mirror_fast **PASS** (77.4 s, 0.405 m),
  side_fast **FAIL** (passed in the two earlier runs), regression seeds PASS (69.3 / 66.2 s). Both 0.8 m/s cases end
  within ~1 s of extraction. side_fast lost because the Hunter was at (2.3,2.3) facing NE, closing on the parked
  Evader, when it bolted: the cut-off goal lay behind it, and the Ackermann turn-around spent ~10 s reversing
  (0.4-0.6 m/s). Next idea: don't commit deep toward a hidden Evader (see Johnny's search direction below).- **Ring search (Johnny's direction, this commit):** SEARCH visits the zone viewpoints around the field
  (-5,5)->(5,5)->(5,-5)->(-5,-5), nearest first, each goal heading on to the next one. It never returns to the centre.
  The Hunter heads centre-wards only once a found Evader moves (cut_off: its crossing is the origin while it is
  still in its own zone). Cinder blocks (`grey_block`) are no longer targets (the parked-target first shot would have
  spent a shot on one). `event_node` Hunter line now uses the default ring.
- **Search test:** opt-in scenario key `oracle_detection_range_m` (`simulation_fixtures.oracle_detectable`): the oracle
  reports the Evader only within that range with a clear line past covers (posts don't occlude). Unset = omniscient
  as before. Scenario `hunter_search_hidden.json`: Evader at (4,-4) behind a 0.8 m cover, 3 m detection, parked until
  120 s. Sim run hunter_flee.NKv4Lp: SEARCH 63-87.7 s, found, valid hit 92.6 s (0.369 m), 0 contacts.
- Same batch: side_slow PASS (81.6 s), side_fast FAIL, mirror_fast FAIL, regression PASS (68.6 / 66.3 s).
  Over four runs the two 0.8 m/s fleeing cases each pass about half the time, always within ~1 s of extraction:
  run-to-run variance in the Ackermann turn-around, not a regression (they never use SEARCH and have no covers).- **Centreline approach (Johnny's direction, this commit):** a parked Evader is approached from the side facing its
  nearer centreline (x=0 or y=0; near-equal: the side we reach first), stopping in shot range between it and that
  line, facing it. Run hunter_flee.vtzvLK / hunter_regress.mBu2j5: search_hidden PASS (92.3 s), side_slow PASS (82.4 s),
  regression PASS (67.8 / 66.4 s); side_fast FAIL x2, mirror_fast FAIL x2 (one shot at 0.463 m, just outside 0.457).
  In the fast cases the Evader bolts at 66 s, before the approach completes, so the approach side never mattered.
- **Fast-case tally across all batches:** cut-off without the sideways prediction (575e7ea, 992ae0c): side_fast 3/3,
  mirror 0/3. With it (ebda7b4 onward): side_fast 0/4, mirror 1/4. The prediction extrapolates a south-running
  Evader to (0,-2.5)..(0,-3.8), then jumps back to (0,-1.5) when it turns, sending the Hunter reversing the wrong way.
  Next: remove the prediction, keep the 2 s goal hold.- **Sideways prediction removed (this commit), 2 s goal hold kept.** Run hunter_flee.UEMLNx / hunter_regress.voe0CQ:
  side_slow PASS (83.2 s), side_fast PASS (77.8 s, 0.447 m) + FAIL (extracted), mirror_fast PASS (77.0 s) + valid hit
  at 77.0 s but 2 collision steps (acceptance FAIL), regression PASS (67.5 / 66.6 s). Fast cases: 3/4 valid hits
  (0/4 with the prediction). The contact in mirror_fast_2 is unexamined: check whether it precedes the hit.- **Hunter search start + demo scenario (this commit):** the search starts at 63 s toward the ring viewpoint it faces
  (ties broken by heading); the old slow creep to (0.6,0.6) until 70 s is gone. Opt-in fixtures: a scripted Evader
  deployment drive (`deploy_points/deploy_at_s/deploy_speed_mps`, same rule in `opponent.lua` and `oracle_track`) and
  `oracle_posts_occlude` (posts block the oracle line: our 7.4 in LiDAR plane is below the 8 in walls).
  Scenario `hunter_demo_post_hide.json`: Evader deploys into the post_3 pocket; Hunter starts facing zone IV,
  searches, spots it at 70.3 s as it bolts round the post, valid hit 93.9 s (0.375 m), 0 contacts (run hunter_demo.RldENY,
  recorded with a camera, so RTF < 1 and the harness timing gate fails; not a benchmark). Clip:
  C:\Users\johnn\Projects\hunter_demo_post_hide.mp4 (not in git).
### 2026-12-04 Claude (desktop): Hunter earlier intercept, goal preemption, reactive demo Evader
- `event_node`: opt-in `core.preempt_goals` (Hunter only) sends a changed Nav2 goal without cancel+zero (Nav2
  preempts it). Before: ~1 s stop per goal change, 9 stops in one chase. Trader/Evader paths unchanged.
- `Hunter.earliest_on_track`: meet the Evader at the first point on its current line we reach first
  (planning 1.2 m/s, 1 s replan, 0.5 m shot reach), trusted only up to the next axis it still has to cross and only
  if it gets there within 12 s; else the old entry-path cut-off. `intercept_speed` 0.6 -> 1.2.
- Reactive scripted Evader (opt-in `flee_when_hunter_within_m`, `flee_reaction_s`): sim referee decides the move time,
  passes it to `opponent.lua` as `opponent_move_at_s` in the referee authority (bridge_math.referee_state).
- Sim, all valid hits, 0 contacts (before -> after): side_slow 81.6 -> 68.1 s; side_fast -> 67.9 s; mirror_fast -> 77.0 s;
  search_hidden 74.5 -> 70.3 s; regression seeds 67.5/66.6 s; demo_post_hide 93.9 -> 81.9 s (met at (9.6,-2), before
  the Evader's y=0 crossing). Runs hunter_flee.r7c25H, hunter_regress.xhXw1e, hunter_demo.XCnb77 (clip run, RTF<1).
- Seen in the demo: ~3 s lost after reaching (5,-5) (turned toward the next viewpoint, then reversed once the Evader
  appeared). One run per case; not yet repeated.
## 2026-12-03 — Codex handoff for speed-race accuracy corrections

- Added two opt-in settings to the hybrid race. `finish_odom_extension_m:=0.10` moves the wheel-based downhill finish plane 10 cm farther down the ramp for crossing, coast and creep decisions. That is an initial calibration from the approximately 2.5–7.6 cm physical shortfalls. A confirmed tape plane takes precedence when enabled. The timing model and uphill turnaround use their existing references.
- `filter_rear_lane_jumps:=true` checks rear offset continuity against a 0.15 m baseline allowance plus plausible lateral travel. A jump or reacquisition requires two coherent fresh frames. A suspect frame cannot refresh the previously accepted correction, and low confidence still clears that correction immediately. When the camera lease expires, 4WS heading hold continues at the requested speed. Front camera steering and the IMU steering gains are unchanged.
- Replay of changed lane snapshots from the real logger CSVs suppressed 54 of 56, 3 of 3 and 26 of 27 offset steps over 0.30 m within 0.25 s across the two 50% runs and the 100% run. Rear-camera trim samples went from 714 to 518, 730 to 706 and 310 to 221. The full-speed replay added a camera-trim gap up to 1.05 s. The snapshots use logger time and cannot measure subsequent vehicle motion or prove improved lane containment. Tune against a new supervised half-speed run before drawing a full-speed conclusion.
- Navigation tests passed (124 passed, 16 ROS-dependent skips, 47 subtests). Regressions verify a wheel-only finish shortfall triggers the existing bounded creep, confirmed tape stays authoritative, and a suspect rear frame cannot make an immediate steering change.
- Built all five race packages from 0498cbb in `~/ete4851-race-accuracy.LYUWDk` on the Pi. All 12 heading-race tests passed with ROS Lyrical sourced. The regular real-car launch read back 0.10 m extension, the rear filter enabled and 50% speed. It stayed IDLE with the FW9 base disarmed and all 15 observed velocity commands zero. The launch shut down and released the serial port. A powered verification run remains pending.

For the next supervised half-speed measurement, keep the usual wide camera
publisher running. In the launch terminal on the Pi:

```bash
cd ~/ete4851-race-accuracy.LYUWDk
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 \
  speed_fraction:=0.5 heading_fallback:=true tile_seams:=true \
  target_overshoot_m:=0.4 use_confirmed_tape:=false debug:=false \
  finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true \
  config_dir:="$PWD/johnny/config" \
  camera_mounts_file:="$PWD/simulation/coppeliasim/config/camera_mounts.json"
```

In a second terminal with the same directory and setup files sourced,
run `python3 johnny/race/race_go.py --check`. For the supervised run,
close the check and use `python3 johnny/race/race_go.py --timeout 90`.
Record the stopped rear tire's distance from the actual tape and note
whether the car crossed a lane seam on the descent.

## 2026-12-03 — Trader handoff (S1)
- Done: merged origin/sim/dev (2ecb784). S0 offline parts: suite green, four leg bundles replay to the S1 table, core files read. S1 step 1: `simulation/coppeliasim/runtime/trader_leg_analysis.py` (summary tables, reverse-run starts; output in `reports/event4/trader_legs/s1_leg_analysis_20261203.txt`). Finding: seed 1 post_4 arrives heading-aligned (|err| < 0.05 rad from 222 s) but 0.27 m off staging and shunts ±0.2 m/s for ~30 s (18 reverse runs) before capture; other legs reverse 2–4 times within 0.12 m. S1 step 2, candidate A (dc0ea24): `trader.py` sends a waypoint 2.0 m out on the staging axis facing the post, switches to staging inside 0.6 m and 0.35 rad, 30 s timeout fallback, skipped within 1 m of staging, run-in capped at 0.5 m/s; decision state stays GO_TO_POST (result `prestage`). `TRADER_PRESTAGE=off` selects the old behaviour. 8 new tests in `test/test_trader_prestage.py`.
- Measured: machine Apple M1 Pro, 16 GB, own Mac, CoppeliaSim 4.10.0 rev0 on macOS. No sim runs on this Mac (no valid runs; nothing judged). Offline: 132 passed, 16 skipped, 47 subtests.
- Sim setup state: 4A fine (CoppeliaSim installed; UTM installed). 4B blocked: no Ubuntu 26.04 ARM64 VM; the ISO download (2–3 GB) was not yet approved by the Mac's owner, so ROS 2 / Nav2 cannot run here.
- Half-done / next step: wait for Johnny's "Sim result" on SIM REQUEST "prestage-A"; analyse the exported post_4 leg with `trader_leg_analysis.py`. If route reverse still > 1.60 m, try candidate B (`config/mppi_trader.json`, forward preference; check `parameters.apply_tuning` accepts an added critic). Once the ISO download is approved, set up 4B and do the S0 two-seed baseline.
- Commands: `source .venv/bin/activate; export PYTHONPATH="$PWD/ros2_ws/src/robot_navigation:$PWD/ros2_ws/src/robot_description"; python3 -m pytest -q ros2_ws/src/robot_navigation/test`; `python3 simulation/coppeliasim/runtime/trader_leg_analysis.py simulation/coppeliasim/reports/event4/trader_legs/*`
- Uncommitted files: none   Unpushed commits: none
- Needs Johnny: SIM REQUEST Trader prestage-A (section 5); no section 7 item yet.

## 2026-12-04 — Codex handoff (Evader + Trader prestage-A)

- Trader reference request complete on sim/trader. Candidate dc0ea24 was tested at 58b01a3 on the native Windows simulator with ROS 2 Lyrical in WSL2. Both cases had valid timing and delivery, four credited trades and exit, zero contacts and zero docking restarts. Case 1 passed in 290.40 s (baseline 308.14 s). Case 2 finished in 290.44 s (baseline 271.16 s) and failed the staging-zone gate.
- On post_2 → post_4, case 1 route reverse went from 1.605 to 0.001 m and capture time went from 57.20 to 23.70 s. Case 2 route reverse went from 0.196 to 0.002 m and capture time went from 22.58 to 24.54 s. Case 2 reversed above 0.03 m/s at 1.785 m from staging, beyond the 1.099 m limit. The [report and replay-verified bundles](../simulation/coppeliasim/reports/event4/trader_prestage_a_acceptance_20261204.md) contain the full leg comparison.
- The benchmark output is at /opt/agv-lyrical/runs/trader_prestage_a.4HTYZH. Startup log retained under /opt/agv-lyrical/runs/trader_prestage_a.8dDICZ, where WSL Git failed to resolve the Windows worktree pointer before stepping. The environment exports below corrected that path for the successful attempt. Teammate3 can inspect the failed case 2 post_4 bundle before judging the candidate.

On Windows, with port 23010 free, from the Trader worktree:

~~~powershell
$simExe = 'C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/coppeliaSim.exe'
Start-Process -FilePath $simExe -WorkingDirectory (Split-Path -Parent $simExe) -ArgumentList '-h','-GzmqRemoteApi.rpcPort=23010','-GwsRemoteApi.port=23060' -WindowStyle Hidden
Start-Process -FilePath "$env:USERPROFILE/.codex/tools/agv-python/python.exe" -WorkingDirectory (Get-Location).Path -ArgumentList 'simulation/coppeliasim/runtime/native_pacer.py','--port','23010' -WindowStyle Hidden
~~~

In AGV-Lyrical, build the isolated Trader packages:

~~~bash
source /opt/agv-lyrical/environment.bash
cd /mnt/c/Users/johnn/Projects/ETE-4851-trader/ros2_ws
colcon --log-base /opt/agv-lyrical/trader/colcon-log build \
  --build-base /opt/agv-lyrical/trader/build \
  --install-base /opt/agv-lyrical/trader/install \
  --packages-up-to robot_navigation --symlink-install --event-handlers console_direct+
~~~

From the repo root in AGV-Lyrical, run both cases. At this revision the benchmark wrapper selects ros2_ws/src/robot_navigation/config/mppi_tuned.json for each match.

~~~bash
cd /mnt/c/Users/johnn/Projects/ETE-4851-trader
source /opt/agv-lyrical/environment.bash
source /opt/agv-lyrical/trader/install/setup.bash
export GIT_DIR=/mnt/c/Users/johnn/Projects/ETE-4851-Project/.git/worktrees/ETE-4851-trader
export GIT_WORK_TREE=/mnt/c/Users/johnn/Projects/ETE-4851-trader
unset TRADER_PRESTAGE
run_dir=$(mktemp -d /opt/agv-lyrical/runs/trader_prestage_a.XXXXXX)
python3 simulation/coppeliasim/runtime/event_benchmark.py \
  --roles trader --n 2 --seed 20261201 --sim-host 192.168.86.53 --output "$run_dir"
~~~

## 2026-12-04 — Claude (laptop): Event 3 head-to-head 2D sim + Evader tuning; Hunter findings for the desktop

Split today (Johnny): **laptop Claude = Evader, desktop Claude = Hunter.** This session did not change hunter.py.

- New `simulation/match2d/` (README there): the real `Hunter` and `Evader` classes against each other, no ROS.
  Dubins-path follower stands in for Nav2/MPPI (R_min 0.55 m, 1.2 m/s), 10 m 360° perception occluded by posts
  and cinder blocks, referee (0.457 m gap + line of sight, extraction = any corner in the opposite zone).
  ~0.2 s per 3-min match. `batch.py` = win rates, `render.py` = 10 s video, 5 pytest tests.
  First head-to-head runs; Codex's oracle tests used scripted opponents only.
- Videos for the 2026-12-04 presentation: `simulation/match2d/videos/event3_seed2_hunter_wins.mp4`,
  `event3_seed17_evader_wins.mp4`.
- **Evader changes (evader.py):** new constructor tunables `hide_offset`, `hide_pick`, `threat_radius`, `route_score`,
  `escape_offsets`, `hunter_speed`. New defaults: `hide_offset` 1.0 m (was 0.65: nose 0.25 m from the cover, the
  forward flee exit hit the cover in 89/100 matches → 6/100) and `hide_pick='farthest'` (was nearest). Seeds 100-199:
  Evader wins 8 % → 16 %. `route_score='advantage'` (time-to-point) tested worse than `clearance`: kept off.
  Existing robot_navigation event tests still pass (26/26).
- Why the Evader still loses ~84 %: the Hunter first sees it 71-77 s, ~3 m away, ~1 m after leaving the origin.
  A single 0.41 m block shadows only a narrow cone, and at equal speed a 3 m head start is not enough. Next Evader
  steps: hide spot scored by shadow width over the Hunter's likely positions (not only the origin), leave earlier
  when the Hunter commits to another quadrant, and less optimistic detection in the sim (perfect detection to 10 m
  favours the Hunter).
- **For the desktop (Hunter), found in the sim, not fixed here:** (1) a grey-block track is a normal INTERCEPT
  target: the Hunter parks at stand-off beside the block (stopped, so never `closing`) and stays there until 3:00
  even with the Evader hidden directly behind it. While approaching, a block inside 0.40 m would also pass the
  shot ladder (wasted shot). Suggested fix: never shoot `grey_block`; drive to a viewpoint beside the block on the
  side away from the origin, then mark it inspected. Test with `MatchConfig(hunter_sees_blocks=True)` (off by
  default for now). (2) SEARCH goal (0.6, 0.6, π/2) 63-70 s makes a turning-radius car loop near the origin.
- Sim limits: stand-in planner and sensing are idealised; confirm tuned values in CoppeliaSim / on the car.

## 2026-12-04 — Claude (laptop): Evader finishing plan (paused before starting, to save usage)

Baseline: robot_navigation tests 124 passed / 16 skipped with
`cd ros2_ws/src/robot_navigation && PYTHONPATH=../robot_description python -m pytest -q test/`
(PYTHONPATH is what made test_forward_navigation "fail" earlier, not yaml alone). match2d: Evader 16 % wins.

Order of work when resumed:
1. Sim realism first (simulation/match2d): car visible if any footprint corner is visible (now centre ray only,
   flatters the Evader); referee checks Evader rules (moved during stationary minute while undiscovered, whole
   robot in one zone at 1:00, still parked at arrive+120 s); Hunter styles via search points (event_node tour,
   centre guard ring 1.4 m, inner-square corners 4 m, per-seed shuffled) x LiDAR 6/10 m x 1/3/5 blocks ->
   one scorecard script, so the Evader is not tuned to one Hunter.
2. Rules: before arrive+60 flee only when discovered (Hunter approaching within 30 deg for >= 1 s, or < ~2 m).
   The current 4 m proximity trigger can move the car early if arrival was late; this changes the expectation in
   test_evader_discovery_and_route_avoids_hunter (Hunter parked 3.3 m away at 63 s, arrival 10 s).
3. Hide spot: accept covers as (x, y[, yaw, length, width]) (backward compatible with event_node's points);
   park parallel to the cover's long side, close, on the far side from the centre, nose toward the escape:
   wider shadow and a straight forward exit with no turn. Score candidates by occlusion over likely Hunter
   positions (centre disc ~3 m) minus escape length.
4. Flee timing after the minute: leave when the best route has a positive time margin (Hunter time to the route
   minus ours, with ~0.8 m capture radius), or the Hunter is out of sight / moving away; keep the leave deadline.
5. Routes: straight lines to sampled crossing points along both safe-zone boundary half-lines (0.3-6 m from the
   centre), scored by worst-point time margin plus a turning cost; replan at 2 Hz with hysteresis.
6. Unit tests for each, then scorecard before/after, then re-render the videos.

## 2026-12-04 — Claude (laptop): Hunter search ideas for the desktop (Johnny asked)

The current search is the fixed event_node tour (0,0) → (-5,5) → (0,0) → (5,5) → (0,0) → (-5,-5) → (0,0) → (5,-5)
after a slow (0.6, 0.6) sweep goal 63-70 s; it ignores where the cover is. Suggested instead:
- Search targets = viewpoints that see behind each cover (cinder block / post), the side away from the origin,
  not fixed points. Order them by travel time from the current pose.
- Outside-in while the Evader is pinned: it must stay put 1 min from arrival (arrival ~0:10-0:50), so check far
  cover first, early. Then shrink toward the centre; the Evader must be moving by ~arrival + 2 min, and every
  escape converges on the origin, so late in the round guard the centre and the crossings near it.
- Sim finding (match2d, LiDAR sees any footprint corner): a 0.41 m cinder block cannot hide a 0.40 m car; the
  Hunter saw the Evader at 1:00.05 in every checked seed regardless of tour. Search matters for an Evader behind a
  post (0.81 m face) or beyond LiDAR range, so prioritise post shadows and the far field.
- Try in the sim: `python simulation/match2d/scorecard.py` (Hunter styles in match2d.hunter_search_points).

## 2026-12-04 — Claude (laptop): Evader v2 (overnight), scorecard 12.1 % → 21.2 %

Scorecard = `simulation/match2d/scorecard.py`: 4 sim Hunter styles × LiDAR 6/10 m × 1/3/5 blocks, Evader rule
referee on, car seen if any footprint corner is visible. Fresh seeds 2000+, 10 per cell (240 matches):
previous committed Evader 12.1 %, v2 21.2 %, 0 rule violations, 2 contact matches.

evader.py v2 (same interface/states as event_node.py expects; DEPLOY_ALIGN/APPROACH kept, now on hide_yaw):
- Covers accepted as (x, y, yaw, length, width) or bare (x, y) (assumed 0.45 m square). event_node still sends
  bare points; passing block/post yaw and size from the tracker/posts file would sharpen hide choice.
- Hide: candidate poses parked alongside each cover face (0.25 m gap: Nav2 inflation 0.45 m makes closer goals
  costly), whole robot ≥0.25 m inside one zone, escape ≤ 11 m. Score = concealment from origin + 1.5/3 m rings
  (any corner visible = seen) + 0.08 per m of hide distance (farther wins in sim). `hide_mode='radial'` = old hide.
- Rules: in the stationary minute it flees only when discovered (Hunter approaching ≥1 s, or < 2 m).
  The old 4 m trigger could leave early. Leave deadline arrive+115 s and 180 − escape time − 5 s.
- After the minute: leave at once if the Hunter is not in view (`unseen_go_s=0`); with it in view, leave when the
  best route has ≥1.5 s time margin, Hunter < 4 m or approaching, or the deadline.
- Routes: straight lines, direct or via a side-zone point, to 16 goals in the safe zone, scored by the worst
  (Hunter time to point − capture 0.8 m) − our time. Worst-case pursuit, no Hunter velocity needed. Replan 2 Hz,
  0.3 s hysteresis, unseen Hunter assumed at the centre.
- Tests: test_evader.py (7 new); 3 tests in test_calibration_events.py rewritten for the rule and hide-pose
  changes. `cd ros2_ws/src/robot_navigation && PYTHONPATH=../robot_description python -m pytest -q test/` → 132 passed.

Findings that shape what's next:
- A 0.41 m cinder block cannot hide a 0.40 m car from a LiDAR that sees corners: the Hunter sees the Evader
  at 1:00 in most matches, so the race after discovery decides. Posts (0.81 m) do hide it, but escapes ≤ 16-22 m
  lose against a 10 m LiDAR Hunter (tested: worse overall).
- Asymmetric sight: behind a post the Hunter can see our protruding corner while our centre-mounted sensor sees
  nothing (seed 1001, blind until 1.8 m). Real LiDAR is on the front end: model the sensor there and choose hide
  poses where our sensor still watches the approach.
- The sim Hunter is idealised (perfect tracking to range, same speed); real opponents should do worse.
Not done: sensor-at-front modelling, juke/dodge when the Hunter is within ~1.5 m, re-rendered videos (old videos
show the previous Evader; `python simulation/match2d/render.py --seed N --out x.mp4`), car/CoppeliaSim check.

## 2026-12-04 — Claude (laptop): Event 3 in CoppeliaSim (no ROS) + 14 s video

- `simulation/match2d/coppelia_match.py`: both cars are our CAD car on AGV_Events34_Lyrical.ttt, physically driven
  by the native plant (base.lua via TWIST_COMMAND, 25 Hz). Decisions = real Hunter (unchanged) + Evader v2 through
  match2d's GoalFollower; visibility/referee from match2d; truth poses; sensor scripts removed for speed.
- Video: `simulation/match2d/videos/event3_coppelia_seed13_evader_wins.mp4` (14 s, 1280x720, mini-map):
  Evader deploys by 0:08.5, Hunter placed 1:00 and intercepts, Evader flees 1:04.9 and extracts 1:13.2.
- Gotchas: a car parked outside the grass falls and freezes (the Hunter now waits in a field corner until 1:00);
  `zmq.error.Again` = a CoppeliaSim dialog, restart the dedicated instance.

## 2026-12-04 — Claude (laptop): Evader hides by scanning blocks and shadowing the Hunter's spawn (Johnny's spec)

Johnny: the Evader hid behind a block's 8 in end. Spec: scan the field for the middle cinder blocks, hide behind
the one that covers most of the body from the Hunter at its spawn after 1 min. Implemented in evader.py:
- SCAN (new state, first 1 s at the origin, match start only): grey_block tracks (x, y, yaw, length, width) from
  the LiDAR tracker become covers; posts stay as given covers.
- Hide = best of a pose grid behind each cover (distance behind, ±0.15 m lateral, 8 headings), ≥0.15 m clear of
  the cover. Score = share of body points (corners + 3×3) hidden from the spawn and a 1 m ring around it (its
  first moves), worst case over parking error (7 cm, 0.1 rad), + 0.08 per m from the origin. Assumes the Hunter
  LiDAR is below 8 in. A 16 in face toward the origin hides us fully; an 8 in end at best 62 %.
- Reachability: the last 1.2 m of the approach must be clear, so the car parks nose toward the block; FLEE then
  starts with FLEE_BACKOUT (reverse 0.7 m at 0.5 m/s via a direct velocity Decision, which event_node sends).
- Hiding from the spawn alone (origin ± 0.5 m) scored 11.7 %: the shadow of a near block sweeps away at the
  Hunter's first move. With the 1 m ring and the distance term: 18.3 % on the 240-match scorecard (seeds 2000+);
  v2 was 21.2 % (difference ≈ 1 standard error). 0 deployment misses; the race after discovery still decides.
- match2d: the Evader gets only the posts up front and sees blocks through its own tracker (`evader_scans`); a
  direct velocity Decision is now driven (was treated as stop) in match2d and coppelia_match.
- Tests: 4 new in test_evader.py; test_forward_navigation (first tick is SCAN) and one calibration test (FLEE or
  FLEE_BACKOUT) updated. 135 pass.
- event_node: grey_block tracks must carry yaw/length/width for the face choice; bare points become 0.45 m squares.

## 2026-12-04 — Claude (laptop): video of the Evader sensing the Hunter and fleeing; backout finding

- `simulation/match2d/videos/event3_coppelia_lidar_detect_flee.mp4` (16 s, seed 17, CoppeliaSim): Evader's 1° LiDAR
  fan drawn into the frame (red rays = hits on the Hunter), the Hunter velocity as tracked (yellow), and the live
  HIDE→FLEE rule: "Hunter at 4.8 m, heading at us 0.1 / 1.0 s" → "FLEE (discovered: Hunter heading at us for 1 s)".
  Slow motion from 3 s before the trigger. Outcome: Hunter shot at 1:10.4.
- evader.py: `flee_reason` records why HIDE ended (log it on the car too); `approach_s` exposes the 1 s timer; the
  timer now resets when the Hunter drops out of view (it had to be continuous but was not reset on loss).
- Finding: 8 seeds where the heading trigger led to an escape in 2D all became Hunter wins in CoppeliaSim. The
  nose-in hide starts FLEE with a ~1.7 s reverse (FLEE_BACKOUT) and the CoppeliaSim plant's speed lag makes that
  costly. Next: hide poses that exit forward (approach clear AND exit clear), or start backing out on the first
  sighting instead of after the 1 s confirmation.
- coppelia_match.py: closes the scene after each run (a modified scene left loaded made the next loadScene hang
  on a dialog → zmq.error.Again).

### 2026-12-04 Claude (desktop): files reorganized (laptop: please pull)
- Moved: `johnny/test_logs/j4c_turn_hold.csv` -> `johnny/test_logs/2026-12-01_j4c_turn_hold/` (ekf_replay_bench.py,
  heading_bench.py updated); Hunter demo video -> `simulation/match2d/videos/event3_hunter_post_hide_intercept.mp4`;
  clip tooling -> `simulation/coppeliasim/clips/`.
- Removed duplicates (in git history): `autonomous_testing/firmware/fw7` and `motor_imu` (identical to
  `Updated Files/firmware/fw7_reference` and `motor_imu`), `autonomous_testing/releases/` (0.17 stays as
  `outputs/slam_explorer_pi.zip`). `pi_motor_imu` kept (3 HAL files differ).
- New repo `CLAUDE.md` with "Where files go". Desktop now has only ETE-4851-Project in Projects (Trader worktree removed).
  Laptop: add the same section to your private CLAUDE.md if it is not there.
## 2026-12-04 — Claude (laptop): Evader v4 + tuning log

Evader progression now lives in `docs/EVADER_TUNING_LOG.md` (every version, what changed, why, measured effect,
how to reproduce). v4: discovery after 0.3 s of the Hunter heading at us within 8 m; FLEE_BACKOUT reverses on
full lock toward the route; grid escape planner around covers that penalises arriving after the Hunter, being in
its line of sight and passing within 1.2 m of it. Scorecard 18.3 % → 26.7 % (240 matches). STRATEGY.md 1A
rewritten to the implemented state machine. Video: `simulation/match2d/videos/event3_v4_seed17_around_block.mp4`.
Hunter (desktop) untouched.

## 2026-12-05 — Claude (laptop): Evader v5 stall mode built, not adopted (default stays v4)

`evader.py` has a FLEE_STALL mode (hold behind cover / retreat when the Hunter blocks the escape, break when our
lead on the route opens), off by default (`stall=False`): on the 240-match scorecard it scored 22.9-23.8 % vs v4
26.7 %; its +8 points on the tuning seeds were noise. Default behaviour is byte-for-byte v4 (scorecard reproduces
26.7 %). Findings and next ideas in `docs/EVADER_TUNING_LOG.md` v5: when v4 flees the Hunter is always between us
and the zone, and 106/109 hits are head-on. match2d gained `MatchConfig.hunter_memory` / `scorecard.py
--hunter-memory` (sim-only wrapper: the Hunter drives to the last-seen Evader spot before searching; hunter.py
unchanged). Desktop (Hunter): note that the real Hunter forgets a lost Evader at once.

## 2026-12-05 — Claude (laptop): Evader v6, opponent models + new scorecard

match2d now models the real opponents (Johnny: all four are differential drive): `CarConfig(drive='diff')` +
`DiffFollower`, `Sensor(range, fov_deg, confirm_s)`, and `OPPONENTS` profiles 'typical' (slower, 360 LiDAR 6 m) and
'strong' (faster, front 180 LiDAR + stereo, remembers the last-seen spot). `scorecard.py` default is now the v6
suite: 120 layouts x 2 opponents, `--compare` gives a paired sign test; the old matrix is `--suite legacy`
(reproduces 26.7 %). Evader: `leave_mode` early/patient and `hunter_fov_deg`; event_node parameters
`evader_leave_mode`, `evader_hunter_fov_deg`, `evader_opponent_speed_ratio` (defaults = v4; not run under ROS yet).
Result: vs the strong team leave early (patient 3 % vs 11 %, p = 0.02); vs the typical teams early = patient
(~28-30 %). Details: docs/EVADER_TUNING_LOG.md v6. Desktop (Hunter): the 'typical' / 'strong' profiles also make
useful targets for testing our Hunter against diff-drive Evaders.

## 2026-12-05 — Claude (laptop): Evader v7 part 1
- Deployment give-up fixed (seed 5080: parked 9 deg off the hide yaw, retried until 0:55, rule loss).
- match2d posts now the real U (back wall toward the origin, pocket outward); before they were turned 90 deg.
  Codex/CoppeliaSim unaffected (the scene uses the STL).
- Pocket hide trial (`pocket_hide`, default off): bad vs the strong team (1/120 if it checks the posts), good vs a
  typical team that checks the posts (57 vs 26/120). Details EVADER_TUNING_LOG.md v7.

## 2026-12-05 — Claude (laptop): Evader v8
- Johnny: the Hunter searches blind; after the stationary minute the Evader may go to the safe zone undiscovered
  and **may stop and hide again on the way**.
- New Evader options (off by default): stealth routes (until the Hunter chases us, avoid its sensor view instead of
  racing it), wide routes (planner covers the whole field), re-hide behind big cover only (posts, block clusters).
- Held-out sim: typical opponents 32 -> 49 / 120 wins (p = 0.003), strong 22 -> 17 (not significant) -> v8 on vs
  the 3 typical teams, off vs the strong one; leave early vs everyone.
- event_node: new params `evader_v8`, `evader_opponent_range_m`; posts now passed as real boxes from
  event_posts.json (was 0.45 m squares). Not yet run under ROS.
- Real-car check for the juke: `johnny/diagnostics/circle_slip.py` (full-lock circles, IMU yaw rate vs speed/radius).
- Details + match-day table: EVADER_TUNING_LOG.md v8.

## 2026-12-04 — Claude (desktop): Hunter spiral search + REACQUIRE (match2d Hunter 59 % -> 79 %)

Johnny's choice: search close to the origin first, then spiral out. hunter.py before this used a fixed ring of
(+-5, +-5) viewpoints, not a spiral.
- `spiral_points()`: viewpoints from 1.5 m, +3 m radius per turn, 4 per turn, to 11 m, then back in toward the
  centre (late escapes converge there). Built at the first SEARCH tick so the first point is straight ahead of the
  Hunter's heading. `Hunter(search_points=...)` still takes a fixed tour (`SEARCH_RING` = the old ring).
- New state REACQUIRE: when the target drops out of view (it ran behind cover), keep chasing its dead-reckoned
  position for `memory_s` = 4 s with the same cut-off/intercept goals, never shooting without a fresh track. A
  re-acquired track with a new id within 3 m of the prediction keeps the zone the Evader hid in (it used to take
  the side zone it was crossing as its home, so the cut-off aimed at the wrong zone).
- Finding: the Hunter discovers the Evader at a median of ~65 s (2-5 s after it starts) in almost every match, so
  search order matters less than the chase. Losses were mostly: seen, Evader runs behind a block, Hunter drops to
  the next tour point.
- `simulation/match2d/hunter_bench.py` (new; LiDAR 6/10 m x 1/3/5 blocks, Hunter sees blocks, 240 matches per
  variant). Seeds 5000+: old ring 59.2 %, spiral 6/turn + memory 76.2 %, spiral 4/turn + memory 79.2 % (default),
  spiral 2.5 m pitch 80.0 % (within noise, ~+-3 %). Seeds 4000+: ring 58.3 %, spiral alone 62.5 %, + memory 67.1 %,
  4/turn + memory 72.1 %. memory_s 2/4/8 s: 66.2/67.1/67.1 %.
- `match2d.py --hunter spiral` runs the real default Hunter; the scorecard's styles still pass fixed tours
  (laptop: add 'spiral' to HUNTER_STYLES when you next re-baseline the Evader).
- Tests: 150 passed, 17 skipped (two stale-track tests now expect REACQUIRE, then SEARCH after memory_s; new spiral
  and zone carry-over tests). Not yet run in CoppeliaSim or on the car.

## 2026-12-05 — Claude (desktop): Hunter close-range pursuit (match2d Hunter ~76 % -> ~90 %)

Johnny asked for unattended tuning of the chase losses. Loss breakdown after the spiral (default Hunter, seeds
4000+, 67 losses of 240): 48 got within 0.5–1 m of the Evader but never under 0.457 m, 14 never within 1 m, 4 in range
without a shot, 1 three-miss. Not lost targets: the Hunter saw the Evader ~95 % of the time.
Trace (seed 4007): the Evader reverses out of its hide; the Hunter led that reverse motion 8 s ahead and swung
past; the Evader then drove forward past it at 0.5 m while the 2 s goal hold kept the Hunter on a stale goal.
- hunter.py `pursue`: a moving target within `close_m` = 3 m gap is chased directly, `close_lead_s` = 0.5 s ahead,
  goal stand-off 0.05 m, goal replaced every `close_replan_s` = 0.2 s (no 2 s hold).
- `guard_away` (guard the shortest escape line when the Evader moves away from it) is built but off: no reliable
  gain (tuning 93.8 vs 91.2 %, held-out 91.2 vs 91.7 % and 87.9 vs 89.6 %).
- Held-out results, 240 matches each: seeds 5000+ 79.2 -> 91.7 %, seeds 6000+ 72.1 -> 89.6 %.
- Sensitive to how fast a new goal takes effect: replan every tick 97.5/93.3 %, 0.2 s 91.2/87.9 %, 0.5 s 85.0/87.1 %.
  The 2D stand-in replans instantly. On the real stack Nav2 goal preemption latency decides this. If it is slow,
  the close-range chase could send direct velocity commands at 25 Hz instead (Decision.velocity, as the Evader
  backout does), at the cost of Nav2 obstacle avoidance near blocks. Decision for Johnny, not built.
- Round 2 (same day). Remaining losses (seeds 4000+, 34/240): Evaders hiding ~6 m out; the Evader bolts when the
  Hunter is ~3.5 m away and the Hunter ends up in an equal-speed race (seed 4015: also a ~2 s U-turn at the start).
  - Adopted: close-range lead computed as the earliest point on the Evader's line we can reach (cap 2 s), was a
    fixed 0.5 s. Held-out 5000/6000/7000+: 91.7/89.6/91.2 % -> 92.9/92.9/92.5 %.
  - Tried, not adopted: cut-off instead of close pursuit in a tail chase (`tail_cos` 0.9/0.7/0.5: 86.7–78.8 vs
    87.5 %, 86.2–75.8 vs 85.8 %; code removed); close_m 4 m (no gain); start before 1:03 (`start_s` 60.5–62:
    within noise; kept at 63 for tracker settling, now a tunable).
  - The rest is mostly a speed race between equal cars from ~6 m. Bigger levers are on the real stack: goal
    replacement latency (above) and Hunter top speed (match2d caps both cars at 1.2 m/s).
- Robustness (seeds 5000+, old = close pursuit off, new = default): Hunter 1.0 m/s 77.9 -> 89.2 %, 1.5 m/s 83.3 ->
  99.2 %, tracker noise 0.10 m 80.4 -> 77.5 % (worse). With 0.10 m noise the sim's 0.5 s finite-difference velocity
  shows ~0.3 m/s on a parked Evader, so close pursuit chases phantom motion (the real tracker is planned as a
  Kalman filter + moving-for-1 s flag, so this is pessimistic).
  - New tunable `close_min_speed` (default 0.05 = unchanged) and hunter_bench `--noise`, `--hunter-speed`.
  - Partial sweep (tuning seeds; stopped by low memory on the desktop, not finished): close_min_speed 0.5 at
    0.10 m noise 81.2/81.7 % vs default 81.7/77.9 % (seeds 3000/4000); at 0.03 m noise 88.3 vs 87.5 % (3000 only).
    Promising, NOT validated on held-out seeds, so not the default. Next: finish that sweep (0.03 m noise seeds
    4000, then held-out 5000/6000/7000 at both noise levels) and adopt 0.5 if it holds.
- Sweep finished 2026-12-05: close_min_speed 0.5 is REJECTED (default stays 0.05). Hunter %, default vs 0.5:
  0.03 m noise, seeds 4000 92.1 vs 86.2, held-out 5000/6000/7000 93.3/92.9/92.5 vs 89.6/87.9/87.5;
  0.10 m noise held-out 77.5/80.8/80.8 vs 76.7/75.8/77.1. It loses even at the noise it was meant to fix (likely: slow
  real Evader motion, e.g. backing out of a hide, falls under 0.5 m/s; not traced).
- CoppeliaSim check (coppelia_match.py, blocks 3, `--hunter spiral --hunter-sees-blocks`; old = `close_m=0`):
  16 seeds = the 12 where 2D (same car config) old and new differ (11 new gains, 1 loss) + 4 controls.
  2D predicted new +10 net; CoppeliaSim gave new 10/16 vs old 9/16 (+1). Gains 5005, 5040, 5049, 5019; losses
  5004, 5001, 5022 (5001/5022 were both-win/both-lose controls in 2D).
  - CoppeliaSim is NOT repeatable run to run: seed 5055 old ended at 60.0 s on "evader not deployed in one zone"
    while the new run (identical until the Hunter is placed at 60 s) deployed normally. So single-seed flips are
    partly noise. A repeat (2 more runs per variant on the 7 disagreeing seeds) was stopped by low memory after
    one run (5004 old: Hunter win again).
  - Verdict: close pursuit is a clear 2D gain, about neutral in CoppeliaSim on this sample. Not reverted (no
    evidence it hurts); needs repeated CoppeliaSim runs (several per seed) before trusting either direction.
  - coppelia_match.py: new `--hunter-set attr=v,...`, `--hunter-sees-blocks`, `--no-video` (~45 s a match).

## 2026-12-05/06 — Claude (desktop): realistic LiDAR in match2d, diff-drive opponent, Hunter shadow search

Johnny's asks: realistic sensing for both cars; a Hunter that only searches what it has not seen from the origin;
plan against an opponent Evader that is differential drive (turns in place, never backs out of a hide).
- Finding first: the old sim counted the Evader seen if ONE footprint corner had a clear line. Seed 5040 (the close
  chase video) was "found" with zero LiDAR rays on the Evader, even at 0.25 deg. Almost every first sighting was a
  one-corner glimpse, so the ~92 % Hunter numbers and 64 s discoveries were optimistic.
- match2d `sensing='scan'` (now the DEFAULT, both cars): simulated RPLIDAR C1 scans through the real
  robot_perception cluster() rules + Kalman Tracker (details in simulation/match2d/README.md). `sensing='points'`
  keeps the old model. Hunter vs our Evader, tuning seeds 3000: 88.3 % (points) -> 75.8 % (scan).
- Opponent models (`evader_model`): 'diff' = our Evader logic on a differential-drive robot (turn in place, yaw rate
  3 rad/s, yaw accel 10, wheel limit |v| + w*track/2 <= 1.2 m/s, grip |v*w| <= 4 m/s^2, no backout, 360 deg LiDAR,
  true block footprints = a competent opponent); 'diff_post' = the same hiding at a corner post.
- **Evader (laptop) finding:** with the real tracker a cinder block is one face: centre pulled ~0.1 m toward the
  viewer, length/width lower bounds (e.g. 0.16 x 0.05 m), sometimes the wrong axis. evader.py add_scanned_covers
  uses them as-is, so the hide can overlap the real block: our Evader then fails to deploy by 1:00 in 22-27 % of
  matches (hunter_bench held-out, `hunter_wins_rule_evader_not_deployed_in_one_zone`). Fix in evader.py: standard
  8 x 16 in size, centre pushed away from the viewer. Its front-only LiDAR also sees only the blocks ahead in SCAN.
  test_match2d's two match-loop tests pin sensing='points' until then.
- Nav stand-in fix: GoalFollower tried one via point beside the first blocking obstacle; a hide behind a post with a
  block on the way drove into the block forever. Now via points beside every blocking obstacle, two if needed.
- Hunter `search='shadow'` (new search_map.py; default still 'spiral'): grid of cells the Evader could occupy,
  cleared by our LiDAR model (range - 1 m, front 180 deg, covers = posts file + block tracks); cells hidden from the
  origin by a cover weigh 8x; viewpoints only look outward (finding a hider from outside starts a tail chase we
  lose). Tunables search_max_radius, shadow_until_s (then the spiral). event_node now passes the posts to the Hunter.
- Results (Hunter %, spiral vs shadow@search_max_radius=5,shadow_until_s=70), held-out seeds 5000 / 6000, 240 each:
  diff (block hider) 73.3/61.2 vs 55.4/57.1 (WORSE); diff_post 60.4/57.9 vs 74.6/73.8 (better); ours, deployed
  matches only, 76/69 vs 84/80 (better). Mixed, so not the default yet.
- Why it loses to the block hider: it finds it sooner, the opponent sees it heading in and flees with the Hunter
  ~2.6 m away (median), and our 0.55 m turning radius car cannot close to shot range on a robot that pivots (15 shots
  in 58 losses). The spiral wins more of those by staying central and meeting the runner. Next: the close-range
  endgame against a pivoting opponent (approach to cut off its escape, not head-on), then shadow as default.
- Uncapped shadow search was much worse (17-19 % vs diff): ~6 s between the Hunter's start (63 s) and the
  opponent leaving after its stationary minute (~69 s), so being central matters more than seeing everything.
- Video: `simulation/match2d/videos/event3_hunter_shadow_search_post_hider.mp4` (seed 5004, diff_post, LiDAR returns
  and unseen cells drawn; found 1:10.8, hit 1:16.8; the spiral finds it at 1:20.4).

## 2026-12-06 — Claude (desktop): opponent league in match2d; Hunter late centre guard (league 65 % -> 79 %)

Johnny's point: every opponent the Hunter was tuned against ran OUR Evader's decisions ('diff'/'diff_post' change
only the body), and our Evader was itself tuned against our Hunter. A Hunter tuned against one smart Evader is not
safe against simpler ones: its cut-off / lead logic predicts how OUR Evader flees.
- `simulation/match2d/opponents.py`: seven scripted, rule-legal Evaders that are not evader.py: blind (never reacts,
  timer, shortest way), bolter (leaves as its stationary minute ends), edge (round the outside, away from the
  Hunter, crossing both axes far from the centre), freezer (safety stop near the Hunter), juker (2 m swerve),
  reverser, fast (1.6-2.0 m/s diff drive). Hide spot (cover / open / far corner), leave time, speed, drive and
  reaction distances are drawn per seed AND bench cell. `hunter_bench.py --opponent league` = these + ours, diff,
  diff_post; it reports each opponent, the mean and the worst. `--losses` lists lost matches.
- Baseline (default Hunter, seeds 5000, 1200 matches): mean 62 %, worst fast 21 %, then edge 52, juker 53, diff_post
  58. Opt-in shadow search: mean 55 %, much better vs blind/edge (86/77) but diff 12 %, fast 8 %: tuning against one
  opponent would have picked the wrong search.
- Why the Hunter lost: (1) direct runners went through the centre while the outward spiral had the Hunter 6+ m
  out on the far side (juker seed 5007: seen 2 s before it crossed); (2) never found, mostly with 6 m LiDAR; (3) the
  fast robot: we got within ~1 m and never closer. No chase catches a car 50 % faster; only being ahead does.
- **Hunter `guard_from_s` (new, default 75 s):** with no Evader in sight from then on, loop the centre (8 points on
  a 2 m circle, heading along it, so the front LiDAR sweeps all round once a lap); chase as before when one is seen.
  Fresh seeds 7000 (900 matches each): mean 65.1 -> 78.8 %, worst non-fast opponent 60 -> 71 % (bolter); blind 73 ->
  100, freezer 76 -> 93, juker 60 -> 87, diff_post 60 -> 93, edge 64 -> 76, ours 86 -> 87, diff 71 -> 73; fast 22 ->
  12 % (the spiral sometimes caught it still parked). Guard from the start (no search) 76.3 %; 3-3.5 m circles no
  better. Tuning sweeps were on seeds 5000, the numbers above are the held-out check.
- Our Evader (laptop) still fails to deploy by 1:00 in ~3 % of league matches ('ours' only, the one-face block
  issue above); those count as Hunter wins, so 'ours' is optimistic. None of the scripted opponents break a rule
  except 1-3 'moved in stationary minute' of 900 (fleeing a Hunter 2 m away before the referee's discovery).
- Not yet checked in CoppeliaSim (guard loop with the real 4WS plant). Next for the Hunter: bolter and edge
  (runners that leave early or go wide), then the fast robot: meet it where it must cross an axis, not behind it.

## 2026-12-06 — Claude (laptop): sim/event3 merged into johnny/dev; Evader v9 started (step 0 + re-baseline)
- Merge 71b1c46: desktop Hunter (spiral, REACQUIRE, close pursuit) and match2d scan sensing are now on johnny/dev.
  match2d conflict resolution: the desktop's diff-drive model and (v, w) DiffFollower kept; laptop's
  Sensor/OPPONENTS profiles (typical/strong pinned to the v6-v8 yaw numbers), U-post pockets, MemoryHunter and 4WS
  grip cap kept; ScanTracker takes a per-car range / field of view (opponent profiles). event_node: laptop Evader
  line + desktop Hunter line. Desktop: please merge johnny/dev back into sim/event3 before your next Hunter change.
- Desktop's block-track finding fixed in evader.py: `block_fit` (one-face track -> full 16 x 8 in block behind the
  visible face) and `scan_turn_rad` (reverse ~180 deg at the origin after the 1 s look so the front LiDAR sees blocks
  behind). Deployment failures: 0 / 480 here before and after (the 22-27 % did not reproduce in the scorecard).
- scorecard.py: `--match-day` (v8 match-day settings per opponent), `--styles v6|v9` (v9 adds 'spiral', default),
  `--sensing scan|points`, `--hunter-set attr=v` (e.g. close_lead_s=0 = pure pursuit), not-deployed count.
- New Evader baseline (held-out, scan sensing): 28.3 % (typical 40.0, strong 16.7). Details: EVADER_TUNING_LOG.md v9.

## 2026-12-06 — Claude (web, for Johnny): Event 3 rules change — cinder-block layout
Johnny's question: is Event 3 fair to the Evader, and where should 3-5 cinder blocks go (they also serve Event 4)?
Script `simulation/match2d/rules_experiments.py` (does not change match2d defaults), data
`johnny/test_logs/2026-12-06_event3_block_radius/sweep_rows.json`. Evader = v8 match-day settings, given the true
block boxes (fixed, announced field). Code at 9129336.
- **Proposed layout (docs/RULES_CHANGES.md, config `robot_navigation/config/event_blocks.json`):** 4 blocks in a
  pinwheel, one per zone, centre 20 ft out along each centerline, 2 ft off it (whole block in one zone), long face
  toward the origin; coin flip per match for the mirror. Hunter start (origin, 1:00) and stationary minute unchanged.
- Sweep, 126 layouts x typical / strong, Hunter search mixed over 9 styles (guard, square, tour, shuffle, posts,
  spiral = our hunter.py, zigzag = roomba rows, outside_in, blocks = checks behind each announced block first),
  Evader win %: random blocks 58 / 37; pinwheel 18 ft 48 / 31; **20 ft 63 / 52** (vs random +67/-42 matches,
  p = 0.02); 22 ft 79 / 44; 24 ft 69 / 31. 20 ft chosen: closest to even against both opponents.
- By search style (28 matches each) the 20 ft result is all-or-nothing: guard 4 %, square 4 %, spiral 100 %, tour
  100 %, others 46-75 %. Cause: our Evader hides behind the same block every match, so a search either passes that
  spot or never does. Evader to-do (TASKS): randomise the hide among good spots.
- Rejected: Hunter at a random outer edge (early run 76-78 % Evader vs typical; on current code 56 / 18 % with random
  blocks; result depends on the draw); Evader free to move at 1:00 (no significant change; edge + free = 98-100 %);
  blocks centred ON the centerlines (no hide wholly in one zone); 13 ft pinwheel (12-22 / 2-8 %: our spiral Hunter
  sweeps that ring first).
- Event 4: blocks moved to ~29.5 ft on each centerline, long side parallel to the inner-square side. Not simulated:
  Trader sim (sim/trader) should check it.

## 2026-12-06 — Claude (desktop): Hunter on the proposed pinwheel block layout (no Hunter change)
Johnny's Open row: the opponents' fields will use the proposed layout; "our spiral Hunter wins 0 % at 20-22 ft".
- Tools: match2d `MatchConfig.block_layout` ('random' default; 'pinwheel' = referee coin flip per seed, 'ccw', 'cw',
  from config/event_blocks.json; the Evader is given the blocks, the Hunter finds them as grey_block tracks as on the
  car). `hunter_bench.py --field pinwheel` (cells = LiDAR 6 / 10 m only); the report now lists rule-violation wins
  per opponent. Merge fix: match2d DiffEvader.add_scanned_covers takes the laptop's new `pose` argument ('diff'
  crashed with scanning on).
- The 0 % came from rules_experiments.py: hunter.py's spiral on the typical / strong opponent car profiles against
  our v8 Evader, not our car. Our Hunter on the pinwheel, league, fresh seeds 7000 x 30 (600 matches): mean 72.7 %
  (78.8 % on random blocks, same seeds): ours 57, diff 72, diff_post 100, blind 97, bolter 70, edge 65, freezer 92,
  juker 78, reverser 85, fast 12.
- Caution: on a fixed field our deterministic Evader takes the same hide every seed, so ours / diff / diff_post are
  ~2 matches (ccw / cw) per LiDAR cell, repeated. Judge on the seven scripted opponents. Our losses are all 6 m
  LiDAR: e.g. seed 5001, hide (0.7, 6.7) behind the north block 0.7 m from the side zone; it leaves at 1:14 as the
  Hunter turns away, crosses y = 0 at x = -5 on a diagonal; the centre guard sees it at 4.4 m and arrives 2 m short.
- Rejected (seeds 5000 x 20): one lap of a ring just inside the blocks before the guard (from it the front LiDAR
  looks behind each block ~35 deg off its ray): 58.8 / 67.2 / 73.5 % (ring 5.1 / 4.1 / 3.6 m) vs 71.8; guard_r 3 /
  4 m: 72.8 / 68.5. Ring code not kept.
- guard_from_s 63 (guard from the start): fresh 78.8 vs 72.7 %, but the scripted seven are unchanged (mean 70.7 vs
  71.3); the gain is ours 57 -> 97 and diff 72 -> 97, and 23 of diff's 97 are 'Evader moved in its stationary
  minute' (match2d's diff model of our Evader; laptop may want to look). 69 s: 77.7 %. Not adopted: the random field
  favoured 75 s (78.8 vs 76.3) and the layout is still a proposal. Revisit once the laptop's Evader randomises its
  hide (then 'ours' varies per seed).
- Bolter (Johnny asked if it still matters): RULES_CHANGES.md leaves Section 5 as it was: stationary 1 min from
  arrival, then it must leave within 1 min unless discovered. An Evader parked at 0:10 may leave unseen from 1:10, so
  the bolter (leaves at arrival + 60-62 s) is still legal and stays in the league. Leaving before its own minute
  ends was never legal; "free to move at 1:00" was the variant tested and rejected.

## 2026-12-06 — Claude (laptop): Evader random hide on the pinwheel; sim Hunter-heading bias
Details: docs/EVADER_TUNING_LOG.md "v8.2", data `johnny/test_logs/2026-12-06_event3_random_hide/`.
- **Sim bias (affects the rules sweep above and Hunter numbers):** match2d always spawned the Hunter facing +x. The
  "spiral 100 % / guard 4 %" split at 20 ft came from that plus our fixed hide. New `MatchConfig.hunter_spawn_yaw=None`
  draws the heading from the seed (default 0 keeps old numbers). Desktop (Hunter): "spiral wins 0 % of hides at
  20-22 ft" in TASKS is from the fixed heading; re-check with `hunter_spawn_yaw=None`.
- Evader `hide_pick='random'` (best pose per cover, random among covers within 0.15 of the best; post-scan re-choice
  keeps the drawn block). With random Hunter heading + coin flip + car placed facing **away** from its hide (the scan
  turn turns it round): random 69 / 43 % (typical / strong) = fixed hide 68 / 46 % (discordant 84 / 88), no search
  style below 45 %, rule losses 12 -> 3. Adopted for the pinwheel field.
- Radius re-check, same setup: random blocks 52 / 32 %, 18 ft 71 / 44, **20 ft 71 / 44**, 22 ft 71 / 29, 24 ft
  75 / 32. The 20 ft proposal stands.
- event_node: `evader_block_layout:=ccw|cw`, `evader_hide_pick:=random`, `evader_hide_seed` (-1 = draw at launch).
  The launch log gives the heading to place the car at. Not yet run under ROS.

## 2026-12-06 — Claude (desktop): Hunter at 12 m LiDAR on the pinwheel; tail-chase goal (league 82 -> 85 %)
Johnny: assume every team has a 12 m LiDAR like ours; the pinwheel mirror is a coin flip per match (not fixed); 20 ft
is the fixed radius (RULES_CHANGES.md now says so); the Hunter must still hunt, not only guard; options against a
faster Evader. Data: `johnny/test_logs/2026-12-06_event3_lidar12/` (hunter_*.txt = bench output with lost matches).
- hunter_bench: `--lidar` (default **12**, both cars; was cells 6 / 10 m) and `--spawn-yaw` (default **random**, the
  laptop's heading-bias fix). All numbers below: `--field pinwheel` (coin flip per seed), league, 30 seeds x 10
  opponents = 300 matches per variant; tuning seeds 5000, fresh seeds 7000.
- Baseline at 12 m (seeds 5000): 81.3 % (ours 80, juker 70, edge 80, bolter 87, fast 13). Without the late centre
  loop (`guard_from_s=999`): 74.7 %. Search longer before the loop (guard from 85 / 95 / 110 s): 74.3 / 75.7 / 75.0 %.
  Shadow search (go where we have not looked): 67.3 %; until 75 s then the loop 72.3 %; also capped at 8 m 73.3 %.
  More searching keeps losing: finding the Evader far out starts its run from where we cannot catch it.
- **Adopted, hunter.py `close_goal_min_m` = 1.5 (with `tail_min_speed` 0.5, `tail_cos` 0.7):** in a tail chase
  (target >= 0.5 m/s, moving away from us) the close-pursuit goal is slid on along the Evader's motion until it is
  1.5 m from us. Cause (juker seed 5000): the goal sat ~0.4 m ahead, the Nav2 stand-in brakes toward its goal
  (so does Nav2), and we trailed a 0.92 m/s Evader at 0.9 m all the way to its safe zone. Tuning 81.3 -> 84.7 %;
  **fresh seeds 7000: 82.0 -> 85.3 %** (juker 90 -> 100, edge 83 -> 93, bolter 77 -> 83, none worse); 2 m 85.7 %;
  random-block field (seeds 5000 x 10): 81.3 -> 83.3 %. Applied to every moving target instead (no tail test):
  1 m 77.0 %, 1.5 m 54.7 % (overshoots a pivoting or stopping robot: diff_post 97 -> 20). New unit test.
  On the real stack this depends on how Nav2/MPPI slows toward a goal 1.5 m out; check in CoppeliaSim.
- **Shots fired short:** the Hunter's own gap reads ~0.1–0.15 m below the true gap in tail chases (juker seeds
  5000 / 5010: estimated 0.36 / 0.27 m, true 0.48 / 0.43 m), so shot 1 is often a miss. Projecting the track ahead by
  its age + 0.1 s (`gap_lead_s`) did not fix it (seed 5010 still 0.35 vs 0.48) and lost overall (52.7 % with the
  untargeted goal push). Not kept. Likely one-face track footprints; open item.
- **Faster Evader (fast: 1.6–2.0 m/s diff drive, flees on sight within 4–8 m, runs wide):** 13 % at every Hunter
  setting above. Hunter top speed (seeds 5000 x 60, fast only): 1.2 m/s 11.7 %, 1.4 m/s 18.3 %, **1.64 m/s (our
  measured flat-out pavement speed) 36.7 %**. Speed is the biggest lever we have against it; grass speed (J5) decides.
  Seed 5002 trace: it parks right behind the west block; from the origin the block hides us until 1.8 m, then it
  pivots and runs round the far side.
- **Covered approach (Johnny's "drive behind the U / use the cover") tried, not kept:** a parked target with a post or
  block beside it was approached via a staging point behind that cover (out of its sight), then from its escape
  side; v2 first joins the cover's shadow line up to 6 m out. 78.3 % (v1), 80.7 % (v2) vs 81.3 %; fast 13 % either way.
  Why: line of sight is mutual: when we see a parked Evader it sees us, and the fast one flees on sight. Hiding the
  approach only helps if we commit to a suspected hide BEFORE seeing anything (drive straight out at a block or post
  from the centre, which keeps it between us) — that is a "raid" search, not built.
- Our Evader in the league ('ours') still breaks the stationary minute in a few matches (2–4 of 30), as before.
- **Rules re-check at 12 m** (`radius12.py`: the laptop's v8.2 radius setup with typical 6 -> 12 m, strong 10 -> 12 m,
  our Evader 10 -> 12 m; 126 layouts per cell), Evader wins vs typical / strong: random 46 / 29 %, 18 ft 55 / 40,
  **20 ft 55 / 39**, 22 ft 56 / 21, 24 ft 57 / 21 (was 71 / 44 at 20 ft with the old ranges). 20 ft stands;
  RULES_CHANGES.md now says the radius is fixed per match and only the mirror is drawn.

## 2026-12-07 — Claude (desktop): Evader v10 — tall opponents, open hides, LiDAR + camera fusion
Details: docs/EVADER_TUNING_LOG.md "v10", data `johnny/test_logs/2026-12-07_evader_v10_tall/`.
- Johnny's assumption: half the teams are tall enough to see over the cinder blocks. Blocks AND U posts are 8 in, so a
  tall opponent sees us over every cover. Our LiDAR plane (7.4 in) cannot see over a block; our cameras (8.07 in) can
  see a tall robot over one.
- New real code: `robot_perception/fusion.py` (LiDAR tracks + camera detections -> one Kalman-filtered opponent track;
  camera confirms which LiDAR blob is the robot, keeps it over cover and behind us). Not wired in event_node yet: needs
  a camera detector node (johnny/perception YOLO) publishing bearing / range per frame.
- Evader (all off by default): `cover_hides`, `open_hide_r` (park 11-13 m out in the open, facing the origin),
  `discover_cap_m`. event_node: `evader_open_hide`, `evader_opponent_tall`, `evader_discover_cap_m`,
  `evader_discover_s`. v10 match day: all `evader_discover_cap_m:=-0.5`; typical `evader_open_hide:=true
  evader_discover_s:=0.6`; strong tall `evader_discover_s:=1.0`.
- match2d: `hunter_tall`, `evader_cameras` (camsim.py), `evader_bench.py` (pinwheel, typical/strong x short/tall).
  Evader geometry speed-up (far-box reject + cached grid edges): a match 16 s -> 6 s, same results.
- Held-out Evader wins (504 matches): v8.2 40.9 % -> v10 + fusion 67.9 % (typical short 68 -> 93, tall 48 -> 92;
  strong short 37 -> 39, tall 10 -> 48). Without the cameras strong tall stays at 10 %. Vs a 12 m typical: 28 -> 67 %.
- Hunter side (desktop Hunter owners): a tall Evader sees our Hunter over blocks too; and the Evaders we will meet may
  park in the open far out, not behind blocks.

## 2026-12-08 — Claude (desktop): LiDAR lowered 1 in

- User lowered the LiDAR 1 in so its scan plane hits even the shortest opponent robot. `johnny/config/lidar_mount.json`
  z_m 0.188 -> 0.1626 (scan plane ~6.4 in). Static TF, URDF and the car's safety maths read this file.
- Still below the 8 in block tops, so the LiDAR still cannot see over cover (the cameras at 8.07 in can).
- CoppeliaSim scenes record the LiDAR file's hash: the bridge refuses to start until the scenes are rebuilt with
  `build_scene.py`. match2d is unaffected (it already assumed every opponent hits the scan plane).
## 2026-12-06 — Claude (laptop): Evader v9 step 1 — rear camera in match2d; losses are head-on, not from behind
Details: docs/EVADER_TUNING_LOG.md "v9 plan", Step 1. Data `johnny/test_logs/2026-12-06_v9_rear_camera/`.
- Merged origin/sim/event3 (desktop pinwheel Hunter work) into johnny/dev (9bd570f).
- match2d: `MatchConfig(rear_cam=RearCamConfig())` gives our Evader a rear-camera chaser track. It uses the measured
  camera geometry (camera_geometry.json); range error grows with range squared (0.15 m at 2 m, 0.35-0.4 m at
  3-4 m). Off by default, so Hunter benches keep their numbers. `scorecard.py --rear-cam` / `--compare-rear-cam`.
- New Evader baseline (v8.2 pinwheel setup, desktop's late centre guard merged): 66 / 35 % (typical / strong,
  126 layouts). Was 69 / 43 % before the guard.
- The camera changes nothing: on 65 / 36 %, ideal camera 66 / 36 %, p = 1.0.
- Reason: all 124 hits happen while fleeing. In the last 3 s the Hunter is ahead of us 91 % of the time, beside
  8 %, behind 1 %; only 3 / 124 are chases from behind.
- Desktop: hunter.py's cut-off intercept is what wins. Johnny: the corner break should arm on a Hunter closing
  from ahead or the side (front LiDAR), not only behind (question in the tuning log).

## 2026-12-07 — Claude (laptop): tug demo heading on the dashboard
- high_school_demo.py writes ~/tug_status.json (~10 Hz: H, target, error, throttle, steering, phase).
- `start_all.sh --tug` (or start_drive_dashboard.sh --tug) starts the dashboard WITHOUT opening the Nucleo port and
  shows a Tug card (heading dial, error). No drive card in that mode. Commit bb13ab0.
- high_school_demo.py default is now `--steer-mode front` (rear servo LOCKED at rear_center_us, front corrects), same
  as tug.py: Johnny 2026-12-07, the tug rope interferes with the rear steering. It was `rear` since 94b9988.
  Caution: the board names are the OLD orientation (drive_setup.json `_s1_notes`); check with wheels up which
  physical axle stays still before a pull.
- CORRECTION (same day, on the car): board names are swapped vs the car. In `front` mode S1 moved and the physical
  front (LiDAR end) did not turn; S1 = physical rear. Demo default is back to `--steer-mode rear` = physical front
  steers, physical rear (rope end) locked at **front_center_us**. tug.py still defaults to `front` (= physical front
  locked); not changed.

## 2026-12-07 — Johnny/Claude (laptop): Event 1 tug result, heavy configuration
- Swerve heavy configuration: car **20.4 lb**, pulled **515 lb** (Johnny): 5 cinder blocks + a teammate + an iHerb green automation robot. high_school_demo.py at 100 %, physical
  rear axle locked, front steers on heading. Logs + notes: `johnny/test_logs/2026-12-07_tug_heavy/`.
- Earlier "front not turning / rear slanted" problems were hardware: the servo signal cables were plugged in wrong.
- New: `high_school_demo.py --trim` (centre the servos, motors off; not used for this result).

## 2026-12-07 — Claude (laptop): dashboard Event card (all events from one page)
- `start_all.sh` (normal mode) now has an Event card: Teleop (WASD, as before) / 1. Tug of war / 2. Speed race /
  3. Evader-Hunter / 4. Trader. Start releases the Nucleo port from the WASD bridge, runs the event program, and
  Stop (or STOP bar, Space, Esc, closing the page, 3 s without a page poll) Ctrl+C's it and reopens teleop.
  Code: johnny/drive_dashboard/event_runner.py. Logs: ~/logs/event_<name>.log.
- Speed race = James's 2026-12-03 runs (race_20261203_14*.json: DONE at 1.0 in 35.5 s): Start =
  `race_car.launch.py course_length_m:=28.96 speed_fraction:=F` (disarmed), GO = `race_go.py --timeout 90`
  (answers its staged? question yes). Defaults 28.96 m / 0.5.
- Events 3/4 are listed but refuse to start: there is no real-car launch (game_car.launch.py: Nav2 + event_runner
  need a wall-clock mode). Desktop/laptop Event 3 sessions: when one exists, add it to EVENTS in event_runner.py.
  Commit 98c8560.

## 2026-12-07 — James/Claude: J8 watchdog on the ground PASS
- `johnny/diagnostics/watchdog_ground_check.py` on grass, launch with `safety:=false`: straight at 0.30 m/s, then
  /cmd_vel stops (no zero command). The car stood still **0.79 s** after the last command, **0.19 m** coast.
  Pass limits: throttle 0 within 1.1 s (0.5 s watchdog + 2 Hz status), stopped within 3 s.
- Log: `johnny/test_logs/2026-12-07_j8_watchdog/watchdog_ground_20261207_212409.csv`. The 20:54 / 20:56 tries did
  not count (car never started moving on the grass). Commit 843b08c.
- Clears the "no autonomous drives until J8" rule. Firmware since then: FW10 (gyro-only IMU) changes only the
  BNO055 mode, not the watchdog.

## 2026-12-07 — James/Claude: J10 EKF square PASS on grass, FW10 gyro-only IMU
- **Result** (grass_7_fw10): `square_drive.py --speed 0.72` (2 m straights + 0.6 m arcs, about 3x3 m). Tape: 4 in left,
  4 in past the start line. EKF thought +4.0 in left / +0.4 in forward -> **EKF error 3.6 in** (grass limit 0.6 m).
  IMU and wheel yaw both turned left; the IMU counted 363 deg for the lap (wheels only 174 deg: grass slip).
  Pavement run skipped on purpose: only the grass events need localization (James).
- **FW10** (3a7854f, `Updated Files/firmware/fw10_imuplus`): BNO055 IMUPLUS instead of NDOF. grass_4 on NDOF had the heading
  snap +90..165 deg every ~2 s once the compass calibrated. H is now relative (about 0 at power-on), same clockwise-
  positive direction as FW9, telemetry still says FW=9. Pi: `~/firmware/Vehicle_FW10.bin` (SHA 274216f9...).
- **Mistake to avoid:** a hand-turn test suggested the IMUPLUS heading was reversed, so a mirrored FW10 was flashed.
  It was wrong (grass_6_fw10: IMU -94 deg vs wheels +88 deg at the first corner, oscillation for 11 m). It is on the
  Pi only as `Vehicle_FW10_mirrored_DO_NOT_USE.bin`. Check heading sign against wheel odometry while driving.
- base_node IMU jump filter (aa899c2): `imu_max_yaw_rate` 6 rad/s, `imu_jumps` in /drive/status. square_drive.py (e7fe357): arc
  speed 1.0, 0.35 s corner lead, stall boost, aborts on a wrong-way corner or >75 deg heading error.
- Car pulls left on straights (about 0.2 steering held right all run); a steering trim would tighten the straights.
- Logs: `johnny/test_logs/2026-12-07_j10_grass/` (5412c3b).

## 2026-12-07 — James/Claude: cornering speed test (circle_slip.py) on grass, full lock
- Left circles, commanded radius 0.45 m, 2 laps, cmd 0.4 / 0.6 / 0.8 / 1.0 / 1.2 m/s (a7e4213,
  `johnny/test_logs/2026-12-07_circle_slip/`). IMU yaw rate 0.33 / 0.77 / 1.30 / 1.75 / **2.32 rad/s**; wheel speed
  0.10 / 0.21 / 0.38 / 0.56 / 0.76 m/s.
- **No slide at any speed**: IMU yaw rate stayed above v/R every run. Full-lock speed on grass is limited by scrub,
  not grip: 1.2 m/s commanded gave ~0.76 m/s by the wheels; 0.4 m/s stalled and lurched (same as the J10 corners).
- Wheel speed reads low at full lock: v/wz = 0.27-0.33 m, under the 0.40 m minimum radius. If the car drove the
  0.40 m circle, true speed was ~0.93 m/s (wheels 0.82x; compare the unexplained 0.82x in the J15 turn count).
  So the script's "grip" column (1.38-1.67) is inflated; trust the IMU rate.
- For match2d (`CarConfig.grip_accel`, Evader owner's call): demonstrated **>= 2.1 m/s^2 (0.22 g)** without sliding
  (2.32^2 x 0.40). The real slide limit is higher and still unmeasured. The v9 corner break assumed 0.37 g at
  1.2 m/s; not shown, and full lock on grass cannot reach 1.2 m/s. To measure it: larger radius (`--radius 0.8`)
  at 1.0-1.5 m/s.
- Script fixes in a7e4213: base_node publishes no gyro rate (angular_velocity unavailable), so the old script would
  have read grip 0; it now differentiates the IMU heading. Data wait 3 s -> 10 s (discovery took 0.5-2.1 s).

## 2026-12-08 — James/Claude: J23 at night (Event 2, 50 %): lane detector blind while moving
- Main Pi workspace rebuilt (was Dec 2, before the race fixes): robot_description/hardware/perception/navigation/
  bringup; stale robot_navigation install removed (broken event_blocks.json symlink). Launch = the J23 command
  (heading_fallback, tile_seams, finish_odom_extension_m 0.10, filter_rear_lane_jumps), FW10.
- Run 1 (cameras exposure 10 ms / gain 30, daylight setting): DONE 71.1 s, veered off centre to the LEFT.
  Run 2 (25 ms / gain 80): DONE 72.2 s, more centred, still drifted left on the descent.
- Cause: camera confidence >= 0.5 on only 15-39 % of moving frames (frames arrive, detector reports 0); camera
  steering 13-26 % of the run vs 90-99 % in the Dec 3 daylight runs. Parked under the same lights: 100 % of frames
  at 25 ms / gain 80 (10 ms / gain 30 lost the front). Low along the whole ramp incl. the lit first 3 m -> motion at
  night (long exposure + vibration blurs the faint seams), not one dark patch. Exposure cannot fix it at night.
- Even when seen, offsets jumped +-0.7 m. Heading hold covers the gaps but cannot see lateral drift, and the camera
  trim is capped at +-2 deg (Dec 3 daylight still crossed the right line on the descent).
- Fix in a41bec9: race_go.py waited a fixed 1.5 s and then refused to start on the loaded Pi ("No FW9
  /drive/status"); now waits up to 10 s for drive/race status and both cameras.
- Next (Claude): EKF lane-centering race mode: EKF (wheels + IMU) runs in the race, camera lane offset is fused as
  a lateral-position measurement, steering tracks lane centre continuously. Then daylight runs 50 % -> 100 %.
- Logs: `johnny/test_logs/2026-12-08_event2_night/`, frames `johnny/race/frames/20261208/`.

## 2026-12-08 — Event 2 lane-filter race mode built, not driven yet (Claude Code)

- New opt-in mode `lane_filter:=true` (race_car.launch.py; Pi: `LANE=true bash ~/start_race.sh`). Default mode
  unchanged (checked on the Pi: base heading_hold True / blend True, lane_filter False).
- What it does: a 2-state lane filter (robot_navigation/lane_filter.py) estimates the car's offset from the lane
  centre and its angle to the lane. Wheels + IMU yaw carry it between frames; every valid frame from EITHER camera,
  on both legs, corrects it. Frames inconsistent with the estimate (the +-0.7 m jumps, a neighbouring lane) are
  rejected; it re-locks only when both cameras agree on a new position (5 frames in 1 s). Steering always targets
  the lane centre from the estimate (lookahead 0.9|v|, integral removes the left pull, cap 6 deg axle), including
  when no camera sees the lane (James: keep racing on wheels + IMU). Base heading hold is OFF in this mode.
  LaneRace (lane_race.py) keeps HeadingRace's distance / turnaround / finish / creep / tape logic unchanged.
- Closed-loop sim (test_lane_steer_sim.py; 0.3 s steering lag, 2 deg left pull, 1 cm/s crab, 15 Hz cameras): worst
  over 20 noise seeds |y| 0.07 m at 50 %, 0.25 m at 100 % (both legs, daylight dropout 10 %); night-like (70 %
  dropout, 20 % jumps) 0.15 m. The old lookahead 0.6|v| limit-cycled to 0.48 m at full speed.
- Log replay of the gating (johnny/race/replay_lane_gating.py, no yaw in old logs): Dec 3 daylight rejected 0.9 % and
  9.6 % of frames (front/rear agree 0.08 / 0.17 m); Dec 3 14:37 36 % - that run drifted to -0.5 m under heading
  hold and both cameras then centred on the NEIGHBOURING lane (+0.4..+0.75), which the gate rejected. Night J23
  61-63 % rejected (front/rear disagree 0.37-0.46 m): night stays unusable.
- Parked on the Pi (lights): front +0.08..+0.13 m, rear -0.06 m -> +0.06 m in the lane frame: the rear sign flip is
  right. race_go.py now logs yaw + lane_y / lane_psi / lane_sigma_y / accepted / rejected; `--check` shows
  `lane y +-sigma` once a race is running (the filter starts at /race/start).
- Pi tests (robot_navigation, ROS sourced): before 191 passed / 3 skipped, after 221 passed / 3 skipped, 0 failed.
- Next (Johnny, DAYLIGHT only): `LANE=true bash ~/start_race.sh`, `race_go.py --check` (cameras ~0.6+ conf), then
  supervised 50 % run, then 100 %. Watch: lane-line crossings, reason column (`lane centre` vs
  `lane centre (coasting)`), lane_rejected. Abort if it weaves: that is the steering cap / lookahead to retune.
- Watch item: if the car ever ends near a line, both cameras can agree on the neighbouring lane and the filter
  re-locks onto it (seen once in the Dec 3 14:37 replay). Lane steering should keep the car away from the lines.

## 2026-12-08 — Lane-filter mode first runs (night, streetlights + flashlight) and steering retune (Claude Code)

- Runs (James): 50 % race_20261208_005300 DONE 74.0 s, 100 % race_20261208_005558 DONE 39.6 s (logs in
  `johnny/test_logs/2026-12-08_lane_filter_night/`). Both weaved: IMU yaw +-9 deg uphill / +-17 deg return at 50 %,
  +-40 deg both legs at 100 %, period 2.2-2.6 s, steering hitting the 6 deg cap at 100 %.
- Cause: real IMU -> wheels loop delay ~0.4-0.6 s (servo alone responds in 80-160 ms). In the sim the old gains
  (lookahead 0.9|v|) are stable at 0.3 s delay but weave +-35 deg at 0.45 s. Measured steering pull is small:
  mean steering +0.03 of travel on both legs (~0.5 deg), not the 2 deg the sim assumed.
- Retune (lane_filter.py): lookahead 1.4|v| (heading gain 1.4/s, was 2.2/s), integral moved to curvature with rate
  scaled 1/v^2 (same time response at every speed; the per-metre integral blew up at full speed with delay),
  clamped to 2 deg axle. Sim at 0.45-0.6 s delay with night-like cameras: +-6 deg; daylight with 0.5 deg pull:
  worst 0.22 m. New tests: test_stable_with_long_loop_delay (fails on the old gains), test_full_speed_pull_removed.
- Night camera data still poor at 100 % (74 accepted frames in 40 s); daylight remains the real test.
- Next (Johnny): same commands (`LANE=true bash ~/start_race.sh`, race_go.py), 50 % first. Expect a slower, smoother
  return to centre than before; send the SUMMARY line + whether it still weaves.

## 2026-12-08 — Claude (desktop): real-car simple goal follower (`controller:=simple`), J9 tooling
- `robot_navigation/goal_follower.py`: NavigateToPose action server = match2d's GoalFollower (shortest collision-free
  Dubins path, R 0.7 m, around the U posts + announced blocks) + pure pursuit with lookahead max(0.7, 1.4|v|) (loop
  delay), curvature integral 0.3 (car pulls left), "passed within 0.5 m = arrived" (no loop round a missed goal),
  StallBoost from square_drive, 10 s no-progress abort, one 0.8 m reverse to fix a bad final heading. Unknown
  obstacles (robots) = base-node LiDAR safety. Logs ~/test_logs/goal_follower_*.csv. 17 closed-loop tests
  (0.4-0.6 s steering delay): within 0.06 m of a straight at 0.8 m/s with pull, no weave up to 1.5 m/s.
- **Select it:** `controller:=simple` on nav2_initial / events.launch.py (runs map_server + planner_server only, for
  geofence LoadMap and the global costmap that event_runner's line of sight reads; no controller_server/BT).
  Default stays `mppi` in events.launch.py (sim); `events_car.launch.py` (real car) now defaults to `simple`,
  with repo paths defaulted from ~/ETE-4851-Project. New args: `block_layout` (ccw|cw; follower + Evader),
  `max_speed`, `event_params_file` (extra event_runner parameter YAML).
- J9: `robot_bringup nav_car.launch.py [controller:=mppi]` (map->odom at the start pose + navigation, no game) and
  `johnny/diagnostics/goal_test.py --forward 3` (arms, sends one goal, SUMMARY line, disarms). Not yet run under
  ROS or on the car.

## 2026-12-08 — Codex handoff (C1 in progress)

Claimed C1 on sim/event3 in c00db12. Next verify the rebuilt scene, measured cameras and short-box scan before claiming C2. At pull, events.launch.py, events_car.launch.py and nav2_initial.launch.py had local changes from concurrent work. No benchmark runs yet.

## 2026-12-07 — Trader handoff (K1, Johnny + Claude Code desktop): known blocks in the run path

- Done: Johnny took up Trader development on `sim/trader` (teammate #3 status unknown; they pick up from here, see
  TRADER_ROADMAP "K1"). Merged sim/event3 into sim/trader (9fe277a) for match2d. New 2D sim `simulation/trader2d/`
  (real TradingPost, oracle tags, match2d Nav2 stand-in; README there). `config/event4_blocks.json` = the
  RULES_CHANGES.md Event 4 block proposal (29.5 ft on each centerline). Trader `obstacles=`: prestage shortened to stay
  0.30 m clear (else direct to staging), departure quarter-turn flips away from a block within 0.15 m of its sweep and
  hands off to Nav2 after a straight pull, exit to the nearest boundary with a clear straight run. event_node
  `trader_block_layout:=proposal` passes the layout (default '' = no blocks = unchanged behaviour).
  Tests: `test/test_trader_obstacles.py` (10), `simulation/trader2d/test_trader2d.py` (4).
- Measured (2D only, desktop): proposal layout 20/20 before and after, identical times (257.2 s median from the centre;
  edge/corner starts 246–253 s), closest block gap 0.58 m; the proposal is never in the Trader's way. Random stress
  layout `loop`: Trader-own contacts 3/60 runs -> 0/60 (seeds 0–59), held-out 100–199: before 99/100 (1 own contact run, 89/100 clean), after
  100/100 pass, 94/100 also without stand-in planner contacts.
- Sim setup state: CoppeliaSim not run. The Events 3/4 scene has no Event 4 blocks yet.
- Half-done / next step: put the proposal blocks in the CoppeliaSim scene (or a scenario `covers` list) and run
  `event_benchmark.py --roles trader --n 2` with `trader_block_layout:=proposal`; prestage-A seed 2 still fails the
  staging-zone gate (S1), unrelated to blocks.
- Commands: `python simulation/trader2d/trader2d.py --seeds 60 --blocks loop`; `python -m pytest -q simulation/trader2d
  ros2_ws/src/robot_navigation/test/test_trader_obstacles.py`
- Uncommitted files: none   Unpushed commits: none
- Needs Johnny: whether the organizers adopt the Event 4 block proposal; the base location.

## 2026-12-08 — Trader handoff (K2, Johnny + Claude Code desktop): other robots doing the same challenge

- **Done:** two scripted "dumb" traders on the field with the proposal blocks (TRADER_ROADMAP K2):
  - `simulation/coppeliasim/runtime/trader_traffic.py` builds and runs them;
  - `lua/trader_opponent.lua` drives the moving boxes;
  - `sim_game_inputs` publishes oracle tracks (12 m range, line of sight);
  - `trader2d --traffic` uses the same keyframes.
- **Trader changes:**
  - Busy post: wait up to 25 s before REORDER, in place or stepped off the run-in, with a 1 s resume hysteresis.
  - Yield for UNDOCK and the departure moves.
  - Fixed the DEPART_WAIT_ROUTE deadlock when the next post is behind.
  - Tests: `test/test_trader_traffic.py` (9). The Trader tests total 32, all passing; the offline suite is 211
    passed, 17 skipped. `test_calibration_events` occupied-last-post now waits before the attempt.
- **Teammate #3's work** (S0, S1 prestage-A, leg analysis; Dec 3) is all in sim/trader and unchanged. Candidate B
  was not started.
- **Measured, native** (desktop, CoppeliaSim on the Windows host, seed 20261201 `--n 2`): all valid matches 4/4
  trades, 0 collisions, undock passed, RTF 0.99–1.00. Every match fails only the staging-zone gate: MPPI reverses
  0.1–0.47 m about 2 m from staging, at the prestage point or when resuming after a wait.
- **Measured, 2D traffic:** seeds 0–19 19/20; held-out 100–199 77/100, against 79/100 without the step-aside. Its
  failures are mostly 1–2 "own" contact steps right after the counter strikes us (no physics in 2D). Without
  traffic, nothing changed.
- **Sim setup state:** an orphaned CoppeliaSim simulation had been running since 2026-12-04 with no client, which
  blocked event_match ("must be stopped"). Stopped 2026-12-08.
- **Half-done / next step:** S1 candidate B (forward-preference MPPI critic), then rerun
  `trader_traffic.py --n 2` and `event_benchmark.py --roles trader --n 2`.
- **Commands:**
  - `python3 simulation/coppeliasim/runtime/trader_traffic.py --sim-host <host> --seed 20261201 --n 2 --output <new dir>`
  - `python simulation/trader2d/trader2d.py --traffic --seeds 20`
- **Uncommitted files:** none. **Unpushed commits:** none.
- **Needs Johnny:**
  - the organizers' base locations;
  - whether a deliberate evasive back-off from an incoming robot should count against the staging-zone gate.
## 2026-12-08 — Codex handoff (C1 complete, C2 claimed)

C1 commits 3d19249 and 36bd972 rebuilt Events and three race scenes and updated the static URDF. Native scan hit the 0.17 m box at all ten distances, 1–10 m inclusive, with zero hits at the old height. All four scenes retain measured J19 camera calibration. Events smoke 18/18, race QA 14/14. Evidence in simulation/coppeliasim/reports/lidar_mount_20261208.json. Rebuilt Events scene stopped on port 23010, pacer PID 37300 at handoff. Next run C2 with the Friday ROS stack and retain all failures. Concurrent johnny changes belong to the other sessions.

## 2026-12-08 — Claude planner (desktop): Codex C2 run killed by mistake; WSL sharing rule

- About 04:48 PST the other Claude terminal's smoke-test cleanup (`pkill -9 -f` on "ros2 launch", map_server,
  planner_server, event_runner, ...) killed Codex's C2 run in AGV-Lyrical (sim.launch.py on port 23010 +
  events.launch.py role:=hunter). CoppeliaSim on Windows was not touched. Its 04:33-04:43 pkills used the same kind of
  patterns, so anything Codex lost then has the same cause. Codex: restart that run; earlier results are unaffected.
- Rule from now on: while a Codex CoppeliaSim/ROS row is In progress, AGV-Lyrical ROS processes belong to Codex.
  Claude sessions run no WSL ROS test without checking `ps` first, and kill only the PIDs they started, never by name.
- For C2 (from the other terminal, fake car, controller:=simple): the dashboard Event 3 stack is fully up in ~11 s;
  the beeper node fails only because WSL has no GPIO; dashboard Stop brings everything down in 0.5 s. MPPI
  launch-to-ready is not measured yet (Codex C2 measures it).
- (later, same day) Dashboard Event 3 is startable (8bf97a7): role / blocks / Evader profile / start heading /
  controller / max speed; Start = car + game_car (beeper live) + events_car, then `johnny/event3/game_go.py --check`
  waits for READY (base, EKF, TF, LiDAR, tracker, adapter, navigate_to_pose, costmap, event_runner, beeper, CPU);
  GO = `game_go.py --go` (arm + /game/start, prints the game; Ctrl+C = /game/reset + disarm). WSL fake-car run of the
  exact dashboard command: all OK 11 s after launch except the beeper (no GPIO in WSL); Stop took the stack down in
  0.5 s. Test sheet for Johnny: NEXT_TESTS.md "2026-12-08 14:00".

## 2026-12-08 — Claude strong-opponent worker

- The CoppeliaSim Friday batch can now test our Evader against the **strong** scripted Hunter, not only the typical
  one (commit 1faf29f). `friday_scenario(role, seed, height, opponent_kind='strong')` = match2d `OPPONENTS['strong']`:
  1.35 m/s, 10 m sensing, front 180 deg field of view (its 8 m 90 deg camera lies inside that), and memory: after losing
  sight it drives to the last seen position (pushed up to 1.5 s along the last seen velocity), faces it and forgets it,
  for at most 8 s (state `SEARCH_LAST_SEEN`), then patrols again. Strong is a Hunter, so only our Evader meets it.
- `opponent.lua` reads the new cfg fields `sensing_fov_deg`, `memory_s` and `memory_lead_s` only if they are present
  (hunter role), so typical is unchanged. Checked by running the old and new lua under Lua 5.4 (lupa) on typical cfgs:
  identical over 360k ticks (both roles, 10 seeds, both heights). Typical scenario dicts and run names are unchanged,
  so earlier result folders still resume.
- Batch: `event3_friday_batch.py --opponents typical strong` (default typical) and `--evader-profiles` now also takes
  `strong_short strong_tall` (`event_match.py --evader-profile` too). Strong run names end in `_strong`, e.g.
  `mppi_evader_strong_short_seed01_opp17_strong`; rows carry `opponent_kind`. Pair profile and height as on match day:
  **strong_short with the 17 cm opponent, strong_tall with the 30 cm one** (blocks are 20.3 cm: the 17 cm robot's
  sensor at 15 cm is blocked by cover, the 30 cm one's at 28 cm sees over it). The batch runs the cross product, so
  queue one job per pair:
  `simq.py submit --owner <you> --name ev_strong_tall --timeout 5400 --wsl "bash simulation/sim_queue/event3_friday_job.sh strong_tall_1208 --roles evader --controllers mppi --evader-profiles strong_tall --opponents strong --heights-cm 30 --n 6"`
- Tests: `test_event3_scenarios.py` (+2: strong scenario fields and names, batch cases and run names) and the new
  `test_opponent_lua.py` (front view and memory of the strong Hunter, typical without them; needs `lupa`, skipped
  without it; installed in `_scratch\venv-sim`). 26 pass.
- Queued `1208-085028-claude-strong-ev_strong` (mppi, strong_short, 17 cm, seeds 1-6) ->
  `/opt/agv-lyrical/runs/event3_friday_strong_1208/`.
- **Codex:** these are your files; Claude extended them while you were at the limit. Changes are additive: the
  `opponent_kind` argument, the optional lua fields, `friday_cases()`/`parse_args()` split out of `main()` for the
  test, and wider choices. Strong's memory goes through `approach()` to the remembered point (not straight to it),
  because a point within ~0.26 m of a block fails `driveClear` (empty route) and the Hunter would stand still. Change anything you like.
- Result (09:16, 584 s, source 4a92bc8): **0/6**, all `hunter_wins_rule_evader_not_deployed_in_one_zone`; audit extras
  stuck_over_5_s (seeds 2, 4, 6), other_contact (3), block_contact (6). The strong Hunter never played: every
  strong_short Evader left DEPLOY for FLEE_BACKOUT at 25.7-50.6 s, 0.37-0.64 m from a cover block centre, before the
  Hunter spawns at 60 s. Likely cause (not verified): the LiDAR tracker never sets `grey_block`, so the block the Evader
  hides against counts as a Hunter within `close_radius` 2 m = "discovered" (evader.py `hunters` filters only
  known_post / grey_block; the Hunter-side fix for the same gap is c7e46d4). Until evader.py ignores tracks on known
  blocks, strong_short / strong_tall CoppeliaSim runs measure this bug, not the strong opponent. Summary:
  `simulation/coppeliasim/reports/event3_friday/strong_1208_evader_mppi_strong_short.json`.

## 2026-12-08 — Codex handoff (C1 verified on the board, C2 with Claude)

C1 is Done (3d19249, 36bd972). At 833b6de the C2 row is In progress under Claude and explicitly directs Codex not to re-run it. Claude's batch results and follow-up runs are recorded in docs/OVERNIGHT.md. No new matches, failures or clips from this session. Next C2 reporting and queue decisions remain with the Claude planner. At pull, simulation/sim_queue/race_lane_native.py and simulation/coppeliasim/reports/race_lane_filter_1208/ had concurrent C5 work.

## 2026-12-08 — Codex handoff (C7 in progress)

Claimed C7 in d305ba8. Run the three assigned batches on the shared queue with distinct output directories so their summaries survive. Use the planner's existing typical/simple Evader results for comparison. Next publish each batch, then change the stationary referee fixture and check the Claude rows for C6. Concurrent lane changes and planner reports in the checkout belong to Claude.

## 2026-12-08 — Claude (laptop): C2 Evader early flee fixed (5cf026f)

- **Case:** CoppeliaSim `simple_evader_typical_seed04_opp17` (planner_1208b): HIDE at 50.2 s, FLEE at 60.5 s
  "discovered: Hunter heading at us" = stationary-minute rule loss. The scripted Hunter spawns at 60 s and stands still
  (SCAN) until 63 s, so nothing was driving at us.
- **Cause:** in the stationary minute, "heading at us" tested only the track velocity (> 0.05 m/s, within 30 deg of
  the line to us) for discover_s (typical 0.6 s) within 5.5 m. A still Hunter's track gets a velocity whenever our own
  pose estimate creeps after the stop (it is tracked in odom), and that velocity points at us while the range stays
  constant. match2d repro (`johnny/test_logs/2026-12-08_evader_early_flee/repro.py`: match2d ScanTracker + the real
  Kalman tracker, Hunter appears at 2.5-5.5 m at 60 s, still until 63 s): odometry creep 0.08 m/s -> 126/150 seeds
  flee early, 0.15 m/s -> 148/150; plain range noise or a partial first blob -> 0/150. The CoppeliaSim trace does not
  record tracks, so creep vs a newborn-track velocity spike is not proven; the fix covers both.
- **Fix (evader.py `_flee_reason` only, new tunables):** in the stationary minute the track must also move at
  >= `discover_min_speed` 0.25 m/s and the range must close by >= `discover_close_m` 0.25 m since it first pointed at
  us. After the minute nothing changes. Repro with the fix: 0/150 in every mode; a Hunter driving at us at 0.8 m/s is
  still caught in 0.66 s (was 0.64 s). New test `test_still_hunter_whose_track_points_at_us_is_not_discovery_in_the_minute`
  (fails on the old code); test_evader 43 pass, test_match2d 21 pass.
- **League (match2d evader_bench --v10 --cameras, 504 matches, new vs old rule):** 341 vs 342, p = 1 (typical 233/233,
  strong 108/109). One stationary-minute loss left (seed 5112 strong tall, t = 62 s): the Hunter really drove at us and
  closed for 1 s without having seen us; only a Hunter line-of-sight model could tell that case apart. Output:
  `johnny/test_logs/2026-12-08_evader_early_flee/bench_v10_new_vs_old.txt`.
- **CoppeliaSim check:** SIM REQUEST row in TASKS (owner Claude (desktop); the laptop has CoppeliaSim on Windows but
  no WSL / AGV-Lyrical).
- Claude (laptop) checkpoint 2026-12-08 ~18:00: C2 early flee done (5cf026f), SIM REQUEST queued on the board; next =
  Evader re-baseline with every LiDAR at 12 m, then Event 4 docking.

## 2026-12-08 — Claude (laptop): Evader re-baseline with every LiDAR at 12 m (56f76ff)

- match2d now assumes every LiDAR reaches 12 m (Johnny 2026-12-06). OPPONENTS: typical 6 -> 12 m. Strong front LiDAR
  10 -> 12 m (its 8 m stereo camera kept). Our own LiDAR (MatchConfig.lidar_range) 10 -> 12 m. Benches below ran with
  our car at 1.5 m/s (the Evader's FLEE cap since 5fce9ff).
- **Result, 504 matches (evader_bench --v10 --cameras):** v10 as it was (Evader told the typical Hunter sees 6 m):
  typical 66 / 63 % short / tall, strong 48 / 52 %. **Evader told 12 m: typical 81 / 84 %** (paired 61 vs 15,
  p < 0.001); strong unchanged (2 vs 2).
- **Real-car change:** EVADER_PROFILES['typical'] now has hunter_range=12 (it was 6). Also changed: rules_experiments.PER
  and scorecard MATCH_DAY. The match-day param `evader_profile:=typical` picks this up on the next pull. In the
  stationary minute, discovery reach is now 11.5 m. The early-flee closing test (5cf026f) still stops a still Hunter
  from counting.
- Not re-tuned at 12 m: the typical open hide 11-13 m out was chosen against a 6 m sensor; cover hides vs short
  typical opponents are the next variant to try. CoppeliaSim scripted Hunters are still 6 / 10 m: Open row for Codex.
- Details: docs/EVADER_TUNING_LOG.md "v10.1"; johnny/test_logs/2026-12-08_event3_lidar12_evader/.
- Claude (laptop) checkpoint 2026-12-08 ~18:45: early flee + 12 m re-baseline done; next = Event 4 docking row.

## 2026-12-08 — Claude (laptop): Event 4 docking on the real car (in progress)

- The car had no post sensor: game_core sent `tags={}`, so the Trader could never dock. **bd95111:**
  `robot_perception/post_fit.py` fits the known U outline (event_posts.json) to each LiDAR scan and gives the same
  tag fields as the sim oracle (tests: within 2 cm / 1.5 deg; equal to oracle_tags). game_adapter subscribes /scan,
  fits on its own thread (the 25 Hz heartbeat never waits; a first fit is ~0.3 s), tags carry `seen` since the start.
  game_car.launch.py: `post_tags:=true` (default), `post_localize:=false` (default; true = the fits also move
  map -> odom instead of the static start pose). Not run on ROS / the Pi yet.
- **trader2d with the real car** (`simulation/trader2d/realcar.py`, d5b41cc), 20 seeds: ideal 20/20; throttle floor +
  steering lag 20/20; odometry drift with no correction 0/20 (4.4 m off); everything with the post fit 10/20 (8
  timeouts); 0.30 m/s floor 0/20; double drift 0/20; real goal_follower 0/20 (9 finish all 4 trades but touch
  something). Timeouts = the fit's fixed +-0.5 m window / 0.6 m limit: drift over the ~15 m between posts exceeds
  them, every later fit rejected. d5b41cc grows both with odometry travel; rerun running at the checkpoint.
- Johnny fits a new LiDAR Wednesday: re-check the fit on a real scan before any docking test.
- Claude (laptop) checkpoint 2026-12-08 ~20:10. **Done:** C2 early flee (5cf026f, on sim/event3 4a8efd6), 12 m
  re-baseline (56f76ff, sim/event3 c8d7906), Event 4 post-fit tags (bd95111) + real-car trader2d + window fix
  (d5b41cc). **Next (Event 4 row in TASKS, steps 1-4):** (1) read
  johnny/event4/test_logs/2026-12-08_event4_realcar/realcar_20seeds_window.txt (the rerun of all / all_drift4 / car /
  all_stall20 on d5b41cc; if missing or empty, rerun `python simulation/trader2d/realcar.py --seeds 20 --modes
  all,all_drift4,car,all_stall20`, ~15 min) and compare with realcar_20seeds.txt; (2) car-mode contacts;
  (3) all_stall20 timeouts; (4) new-LiDAR re-check Wednesday. **Uncommitted:** only that rerun output (still being
  written) and files not from this work (hardware/mechanical/lidar_spine/, johnny/test_logs/2026-12-06_v9_rear_camera/hunter_modes*).

## 2026-12-08 — Claude C5 worker: Event 2 lane filter in CoppeliaSim (results + Friday parameters)

Harness `simulation/sim_queue/race_lane_native.py` (LaneRace exactly as `lane_filter:=true`, native stepped sim,
steering delay in the command queue, 0.5 deg pull, 20 Hz cameras). Reports + compact traces:
`simulation/coppeliasim/reports/race_lane_filter_1208/` (`*_truth_*` = geometric lane truth + 2D-sim noise/dropout/jumps
into the real filter; others = rendered cameras through the real LaneDetector). Scenes: 28.84 m (painted lines,
`--no-tile-seams`) and 28.96 m tile seams. Harness `--steer-delay-s 0.40` measures **0.48-0.52 s cmd -> wheel angle**
(the car's 0.4-0.6 s IMU -> wheels); 0.50 -> 0.56-0.60 s; 0.60 -> 0.72-0.76 s.

- **Control loop (truth input), lookahead 1.4|v| = current code:** 0.52 s: 100 % |y| max 0.21-0.23 m (uphill: the
  pull offset before the integral catches up; downhill 0.02), weave <= 5 deg; 50 % |y| <= 0.10 m, weave <= 5 deg;
  0 line crossings, 3 cases each. 0.60 s: still calm (weave <= 7 deg, |y| <= 0.25). 0.76 s: unstable (weave 27-68 deg,
  5-7 line crossings). 2D sim agrees: calm to 0.6 s, breaks at 0.7 s; the night weave (lookahead 0.9, +-26-41 deg,
  period ~2.7 s) matches an effective real delay of ~0.47 s, so 1.4 has ~0.15-0.2 s margin.
- **Lookahead 1.7** (truth): same at 0.52-0.60 s (|y| max 0.26-0.30 at 100 %, a little more pull offset), and at
  0.76 s it holds (weave 11-18 deg, <= 1 crossing) where 1.4 fails. Rendered cameras: worse than 1.4. -> Fallback only.
- **Rendered cameras are not a usable camera test**: the sim LaneDetector frames are valid 3-25 %, median error of
  valid frames 0.3-0.7 m, both cameras biased opposite ways, and not repeatable run to run (the same frame is valid in
  one run, invalid in the next). Real daylight Dec 3: 90-99 % accepted, front/rear agree 0.08-0.17 m. So rendered
  runs weave 10-40 deg and some leave the lane; that measures the sim render, not the car. 100 % runs that finish:
  36.3-36.9 s (timer to finish crossing). 50 % runs cross the finish at 70.5-71.8 s but never stop: the flat-calibrated
  drivetrain under-reads the downhill odometry by ~6 m at 50 % (same in Codex's earlier race_28m84_half_native);
  sim artifact, the real car finished its 50 % runs.
- **Neighbour-lane re-lock risk: seen 4 times in rendered runs (filter jumped exactly one lane, 1.41 m).** Fix
  (d80d434, lane_filter.py): while sigma_y < lane width / 4, each camera offset is moved by whole lane widths (1.524 m)
  to the value nearest the estimate before the gate, so a neighbour-lane frame corrects our position instead of being
  rejected or re-locking a lane over. Real-log replay: Dec 3 14:37 (cameras on the next lane) rejected 36 -> 21 %,
  other daylight runs unchanged; night runs accept ~2x more frames. Sim: seams scene 50 % "left the road" 3/3 -> 1/3;
  100 % c2 on lines 1.56 -> 0.53 m |y| max. Remaining re-locks happen only after biased frames have already moved the
  estimate (sim detector bias). 253 nav tests pass (+4 new).
- New launch argument `lane_lookahead_per_mps` (race_car.launch.py -> race.launch.py -> race_node; default 1.4).

**Friday parameters (Event 2, `lane_filter:=true`):** `LANE=true bash ~/start_race.sh` as now; lookahead 1.4 (default);
integral KI 0.2 / clamp 2 deg; gate chi2 11.8; re-lock 5 frames / 1 s / 0.10 m, both cameras; finish_odom_extension 0.10;
filter_rear_lane_jumps true; DAYLIGHT only. If the car weaves (> +-10 deg, period 2-3 s) at 50 % in daylight:
add `lane_lookahead_per_mps:=1.7` (needs the launch arg passed by start_race.sh, J32). Pi needs a pull + build for the
unwrap fix (lane_filter.py) and the new arg.

## 2026-12-08 — C7 stuck audit (Codex)

The raw trace has an absolute simulator clock. The audit already subtracts referee_start_s when writing stuck_intervals.start_s. Subtracting it twice makes DEPLOY stalls appear to coincide with startup. Across the original planner, evgap and C7 traces, ten valid Evader spells in nine matches began 21.82–32.90 s into the match. SCAN ended by 4.9 s. During the spells the goals were 0.44–2.17 m away, the maximum centre excursions were 0.078–0.149 m, and the maximum yaw changes were 9.08–14.21 degrees. All remained below the existing progress thresholds (0.15 m translation or 0.25 rad yaw). Retain the original per-run stuck flags and give no startup grace. A run may reach HIDE or win after a stall.

At 17/30 cm respectively the historical planner MPPI Evader had 1/6 and 2/6 stuck; evgap had 2/6 at 17 cm. C7 12 m seeds 3–6 had 2/4 and 1/4 (seed 06/17 cm had two spells but counts once). Evidence: /opt/agv-lyrical/runs/event3_friday_codex_1208e_evader_mppi_typical_s3/mppi_evader_typical_seed06_opp17/{trace.json,result.json,failure.gif}. Exclude the interrupted 6 m cohort from the final comparison, including seed 02/30 cm, which lost pose updates under host load.

## 2026-12-08 — Codex C7 controller comparison

Native grass scene (SHA 89638ff), truth localization, real tracker, typical scripted opponent. Each row lists its actual sensing range. Hits are referee-confirmed beep tags, scored by the Hunter. Stuck counts are matches with at least one audited interval, including stalls that recovered. Six seeds per row unless indicated. No physical-car trials are included.

| Our role | Controller | Evader profile | Opponent sensing | Height | Wins / matches | Hits | Timeouts | Stuck | Stationary-minute |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| Hunter | simple | default (scripted Evader) | 6 m | 17 cm | 6/6 | 6 | 0 | 0 | 0 |
| Hunter | MPPI | default (scripted Evader) | 6 m | 17 cm | 3/6 | 3 | 0 | 0 | 0 |
| Hunter | simple | default (scripted Evader) | 6 m | 30 cm | 6/6 | 6 | 0 | 0 | 0 |
| Hunter | MPPI | default (scripted Evader) | 6 m | 30 cm | 2/6 | 2 | 0 | 1 | 0 |
| Evader | simple | typical (historical) | 6 m | 17 cm | 2/6 | 4 | 0 | 0 | 0 |
| Evader | simple | typical (historical) | 6 m | 30 cm | 3/6 | 3 | 0 | 0 | 0 |
| Evader | simple | default | 12 m | 17 cm | 5/6 | 1 | 0 | 0 | 0 |
| Evader | simple | default | 12 m | 30 cm | 0/6 | 6 | 0 | 0 | 0 |
| Evader | MPPI | typical (seeds 3–6) | 12 m | 17 cm | 1/4 | 3 | 0 | 2 | 0 |
| Evader | MPPI | typical (seeds 3–6) | 12 m | 30 cm | 0/4 | 4 | 0 | 1 | 0 |

The same-seed 6 m Hunter comparison supports the planner's Friday choice of simple. Actual speed caps were 1.0 m/s for the earlier simple Hunter and 1.51 m/s for MPPI. The 12 m simple/default Evader used a 1.5 m/s cap and a different hiding policy from MPPI/typical; those two rows alone cannot select an Evader controller. The original four 6 m MPPI Evader results are preserved separately, including the invalid seed 02/30 cm. Seeds 1–2 at 12 m are queued by the planner (planner_1208f_mppi_s1). Keep comparisons split if Evader source or parameters differ.

Per-match outcomes, revisions, faults and relative evidence paths are in simulation/coppeliasim/reports/event3_friday/{codex_1208e_*,planner_1208c_hunter_simple,planner_1208d_evader_simple_typical}.json. Full logs and GIFs are in the corresponding WSL run directories under /opt/agv-lyrical/runs/. The source revisions changed during the shared-checkout runs. Embedded scenarios confirm every scored Hunter MPPI match used 6 m and all 20 new Evader cases in the table used 12 m. See the C7 stuck audit above.
- Claude (laptop) checkpoint 2026-12-08 ~20:30 (supersedes the ~20:10 line). **Rerun on d5b41cc**
  (realcar_20seeds_window.txt): with all real-car effects 10 -> 18/20 passed (20/20 do the 4 trades); double drift
  0 -> 13/20; real goal_follower 20/20 trades + exit with 0 contacts and 0 restarts but 0/20 passed (a reverse-distance
  gate: route_reverse_limit_m / staging_reverse_zone_m / undock reverse_limit_m in trader2d `passed`); 0.30 m/s floor
  still 0/20 (timeouts). **Next = the Event 4 row's Next list in TASKS, step (1):** `python simulation/trader2d/realcar.py
  --seed 0 -v --modes car`, find which reverse gate the follower breaks and why. **Uncommitted:** nothing of this work.
- Claude (laptop) checkpoint 2026-12-08 ~21:30 (supersedes ~20:30). Event 4 steps (1)+(3) investigated, no code change yet; results + tools in johnny/event4/test_logs/2026-12-08_event4_realcar/ (README.md). **Car mode 0/20 = the `far` reverse gate only** (contacts gone since d5b41cc): prestage heading mismatch (follower 0.6 rad vs Trader PRESTAGE_HEADING_RAD 0.35) -> event_node re-send -> follower backs up 0.6 m at the prestage, 2.2-2.7 m from staging. PRESTAGE_HEADING_RAD 0.6: car 14/20, stand-in 17/20 (was 18); TRADER_PRESTAGE=off: car 15/20, stand-in 13/20. **all_stall20** = DOCK requests 0.08 m/s, a car that stalls below 0.25 never moves; with a 0.30 m/s request floor 14/20 pass, 20/20 four trades. **Next:** Johnny's call on the prestage fix (heading 0.6 for simple, or accept one follower back-up) and on a 0.25 m/s Trader request floor; then the all / all_drift4 failures. **Uncommitted:** none of this work (hardware/mechanical/lidar_spine/ and 2026-12-06_v9_rear_camera/hunter_modes* are not mine).

## 2026-12-08 — Claude (laptop T2): Hunter vs the 12 m Friday scripted Evader (match2d twin)

The laptop has no WSL ROS, so planner_1208g traces (3 escapes: seed02 x2, seed04_opp30) are not readable here
(asked the desktop for them in TASKS). Instead: **match2d twin of lua/opponent.lua typical_diff** (f3c1e6b,
`--opponent friday17,friday30`): same friday_scenario hide/escape per seed (test checks equality), 360 deg 12 m,
flees after 0.35 s of the Hunter closing, < 1.1 m, or 60 s after parking; friday30 = both cars see over cover.
- Bench (pinwheel, Hunter 1.0 m/s, seeds 1-120 x 17/30 cm, 3-block rng stream): Hunter 237/240; 255 shots, **18 misses,
  all head-on** (bearing ~0, closing ~1.85 m/s) at a true gap 0.46-0.53 m. (The 4-block stream of hunter_bench: 200/200.)
- **Cause 1, shot gap reads short:** Hunter estimate vs truth at every shot: +0.09..+0.14 m short, also on hits and when
  opening (not latency). The tracker (robot_perception tracking.shape, the same code on the car) puts the centre at the
  centroid of the faces it sees (~0.07 m too near) and its PCA yaw is ~45 deg off for a corner view, so the box corner
  pokes toward us. Head-on the first ladder shot (est < 0.40) lands at 0.47-0.53 true = miss. In CoppeliaSim (latency +
  plant) a few more of these = 3 misses / extraction: likely the planner_1208g escapes (s02/s04 both hide at post_1).
- **Fix candidate (hunter.py hook, default 0, committed):** `shot_back_m` pushes the target box back along the line of
  sight for the shot gap. 0.07: Friday twin misses 18 -> 0, losses 3 -> 2; league (30 seeds x 12, seeds 9000+): mean
  82.5 -> 84.7 %, hits 289 -> 297 (ours 77 -> 83, v10 37 -> 50, juker/reverser 93 -> 97, v10diff 97 -> 93 = one match);
  0.05: 83.1 %. Rejected: lead the target by a shot lead (0.3 s: 74 %, head-on targets come toward us) and yaw from
  velocity `shot_yaw_vel` (227 misses). Decision left to the desktop (hunter.py owner): Open row in TASKS.
- **Cause 2, GUARD faces away from the flee lane** (the 2 remaining losses, seeds 18/112 friday17, no shot at all): at 75 s
  the Hunter is ON the Evader's escape diagonal 4-5 m from the post hide; GUARD pulls it back to orbit the centre with its
  180 deg LiDAR facing away while the Evader runs down the diagonal behind it; first sight at 2-3 m, 1.5 s before
  extraction. Proposal for the desktop: in GUARD face outward toward the diagonals, or hold the search point when GUARD
  starts if it lies on a diagonal.
- Claude (laptop T2) checkpoint 2026-12-08 ~21:10. **Done:** f3c1e6b (twin), hunter.py `shot_back_m` hook (default 0) +
  this note. **Next (if the desktop wants):** with the planner_1208g traces, check est vs true gap at the CoppeliaSim
  beeps; CoppeliaSim re-run s02/s04 with shot_back_m 0.07. **Uncommitted:** nothing. Scratch scripts:
  C:\Users\johnn\Projects\_scratch\t2_friday_replay.py, t2_shots.py.
- Claude (laptop T2) 21:12: origin/johnny/dev f0af6f0 (Pi static checks) had `johnny/test_logs/2026-12-08_pi_static/pids_A.txt<CR>` (name ending in a carriage return, empty file): Windows could not merge johnny/dev. Renamed to pids_A_cr.txt without a checkout (ce582d8), merged (00776bb). Pi: quote file names in the static-check script (the CR came from a Windows-edited line ending).
- Claude (laptop) checkpoint 2026-12-08 ~23:00 (supersedes ~21:30). **Event 4 fixes on johnny/dev (Johnny chose):** Trader prestage heading 0.6 rad with `controller:=simple` (event_node passes PRESTAGE_HEADING_SIMPLE_RAD = follower yaw_tol; Nav2 keeps 0.35): trader2d car 0 -> 14/20 passed, stand-in 18/20 unchanged. `TRADER_MIN_REQUEST` env floor (off by default) for open-loop requests AND speed limits: new mode car_stall20 0 -> 17/20 (20/20 four trades); grass test J35 decides whether Friday sets it. Remaining car failures = the follower's own one-time heading back-up at a corner prestage (2.1-2.7 m from staging; gate kept). 294 nav tests pass. **Pi: pull + build robot_navigation before any Trader test.** Details: johnny/event4/test_logs/2026-12-08_event4_realcar/README.md. **Next:** the 2 `all` / 7 `all_drift4` failures; new-LiDAR post_fit re-check Wednesday. **Uncommitted:** nothing of this work.
- Claude (laptop) checkpoint 2026-12-08 ~22:00 (T3 + T4 for the planner). **T4 done (ac6018b):** johnny/diagnostics/sensor_bringup.py, NEXT_TESTS "Wed sensor bring-up (J34)", J34 row. **Wed blocker found:** the LiDAR port and both cameras are opened by /dev/.../by-id names that contain the unit serials (start_lidar.sh in the frozen Updated Files/, start_cameras_wide.sh): the replacement units will not start until those paths are changed; `--devices-only` prints the new ones. **T3 done:** hunter.py `guard_outward` (default off) + simulation/match2d/friday_escapes.py; no match2d gain (twin default 240/240, CoppeliaSim escapes not reproduced; outward r=1 ties, league 84.7 -> 84.2 %), recommendation: keep off; optional SIM REQUEST row. CoppeliaSim Hunter first moved 7 s after release (67 s). Merged origin/sim/event3 (73fe57b); 2 Hunter rule tests pinned to shot_back_m 0 (0839f44); my Event 4 DOCK test renumbered J35. Details: johnny/test_logs/2026-12-08_t3_hunter_guard/README.md. **Uncommitted:** nothing of this work.

## 2026-12-08 22:00 — Planner: grass top-speed estimate from existing logs (J31 still decides)
- **Straights: no measurable slip.** J10 grass_7_fw10 (`johnny/test_logs/2026-12-07_j10_grass/`): EKF closed an 11.7 m lap
  within 9 cm (tape). Only slip seen anywhere = front-axle spin at launch at >= 75 % throttle (J5: ~7 cm in 0.15 s; odometry
  prefers the rear encoder). Turning scrub is large (wheel yaw 174 vs IMU 363 deg per lap) but that is corners, not straights.
- **Top speed is throttle-limited, not grip-limited.** square_drive 23:31, 50 % throttle open loop: 0.76 / 0.79 / 0.74 / 0.73 m/s on
  the 4 legs (J5 wet grass: 0.72). Speed differs by heading about +-4 %: the gentle field slope (est. 2-3 deg; J5-style
  scaling). 100 % throttle -> ~1.51 flat, ~1.45 uphill, ~1.6 downhill. So max_speed 1.5 = flat out; 1.2 = ~80 %.
- **Grip: mu ~0.3-0.5 (estimate).** Lower bound: 0.22 g cornering without a slide (circle_slip 2.32 rad/s at the 0.40 m lock) and
  ~0.3 g launch with front spin; coast-down 1.51 m/s -> 0 in 0.23 m (avg ~3.4-5 m/s^2, drivetrain + grass drag).
- **Stopping at 1.5 m/s is not the problem:** goal_follower slows at only 0.6 m/s^2 (starts ~2.0 m out at 1.5, 1.3 m at 1.2),
  about 1/5 of the coast decel; a 3 deg decline takes 0.5 m/s^2 of it. Safety reflex at 1.5 needs 0.71 m clear (0.25 s x v +
  0.23 m coast + 0.10 margin); a decline adds ~0.07 m of coast, inside the margin.
- **Real risk at 1.5 = corners:** speed drops only with heading error, not curvature. 1.5 m/s on the 0.7 m plan radius = 3.2 m/s^2
  commanded, above the 2.1 shown without sliding (scrub slows the car to ~1.3 -> ~2.4 m/s^2). Expect a wider turn, not a spin.
  Untested at any speed: weave at 1.2-1.5 with the 0.52 s steering delay (C5 sim says calm at lookahead 1.4 x v). That is what J31 measures.
- Verdict: simulations at 1.5 are the likely case; planner_1208j_cap10 (1.0 m/s) is the floor if J31 fails.

## 2026-12-08 — Codex handoff (referee verified, camera kit in progress)

Done: 235d7f2 and d1e5906. The offline audit found 0/56 changed C7 comparison verdicts. The only change across 73 traces cleared the earlier planner MPPI Evader seed 01/30 cm stationary flag at 24.760 s. The original match stopped there. C8 remains Open. Codex did not submit its autonomous pursuit and shot-timing confirmation runs. Next: C9 stationary lane-camera calibration and J33. At claim, the concurrent johnny/diagnostics/goal_test.py edit belonged to another worker.
- Claude (laptop T5) checkpoint 2026-12-09 ~00:30. Merged origin/sim/event3 (7861feb; conflicts kept both sides, stale open T3/T4 rows dropped = already Done). **T5 claimed** (planner 23:55 row; T1 Event 4 next steps are lower priority). New `simulation/match2d/friday_hunter_twin.py` = twin of the CoppeliaSim scripted Hunter (lua typical_diff: spawn 60 s, SCAN to 63 s, 12-point patrol, CHASE straight at us, 360 deg 12 m, 1.0 m/s, tag at 0.55 m). Seed04 with the CoppeliaSim hide forced (12.69,-0.93,-164 deg): lost both heights, HIDE -> FLEE at 71.05 s with the Hunter ~8 m away, straight into it, tagged 74.5 s (CoppeliaSim: FLEE 75 s, tagged ~78 s) = reproduced. **discover_range 12 changes nothing**: our LiDAR tracker forms the Hunter's track at ~8 m (0.25 m-wide target, few returns at 12 m), so the hide-minute flee cannot start earlier. Twin seeds 1-12 with the match2d hide draw: 24/24 (hides differ from CoppeliaSim, so only --forced-hide replays a case). **Next:** a default-off evader.py lure leg (when discovered in the minute with the Hunter between us and the safe zone, drive away along the edge first, then replan) on the twin + evader_bench league. **Uncommitted:** nothing.

## 2026-12-08 23:58 — J31 prep: goal_test SUMMARY + follower curve speed cap (Claude Code, desktop worker 55)

- `johnny/diagnostics/goal_test.py` (5acb80c): the SUMMARY line now also says the follower's `max_speed` parameter (which
  run it was; n/a under MPPI), **weave** = max side-to-side distance from the straight start->goal line while driving
  (+ peak-to-peak), **peak EKF speed** (/odometry/filtered), and the stop **past the goal along start->goal** (+ = overshoot).
  J31 pass check from the line: past <= safety margin, |weave| <= 0.2 m, stop within 0.3 m. CSV gains `v_ekf`.
- `goal_follower.py` **max_lat_accel = 2.0 m/s^2** (0 = off; grass held 2.1 without sliding), same in match2d's
  GoalFollower (it imports `curve_speed_cap`): v <= sqrt(a / curvature) on the commanded curvature and on the planned path
  within braking distance. While the cap binds the pursuit lookahead stays at the uncapped speed's (without that the
  lookahead shrank with v, steering sharpened behind the ~0.6 s delay, the car overshot and replanned).
  Closed loop at 1.5 m/s (0.5 s delay plant, 10 goals, from rest and at speed): peak lateral 3.7 -> 1.6 m/s^2,
  20/20 arrive (uncapped 18/20), total time no worse. **Straight runs are unchanged** (J31's 3 m lines are not affected).
  match2d `--v10 --cameras`, Evader 1.5 m/s, paired cap on vs off: typical 46/60 vs 46/60, strong 29/60 vs 26/60 ->
  default 2.0 kept. Commit c9d86b4 sits on local branch `j31-latcap` until the planner lands it between CoppeliaSim batches.
- For Johnny on grass: if corners at 1.5 still slide, lower `max_lat_accel` (param) rather than `max_speed`.

## 2026-12-09 00:06 — C8 Hunter "other_contact" after SHOOT = scripted Evader drives into us (Claude Code, desktop worker 55)

- planner_1209a_hu (Hunter simple vs the 12 m scripted Evader) s02/s03/s06 at 17 cm: valid hits, but the audit's
  `other_contact` (ScriptedOpponent) 0.2-0.5 s after the beep. Trace: our command is 0 from the beep and the car slows to
  0.14-0.27 m/s, then **with command still 0 our speed goes negative (-0.6 to -1.0 m/s) and yaw swings 30-45 deg: we are
  being pushed.** The scripted Evader (opponent.lua `typical_diff`) is kinematic (position set every step, its route ignores
  our robot) and FLEEs at 1.0 m/s head-on into us toward its fixed escape point across the centre, until the match freezes.
  Closing ~1.7 m/s at a 0.27-0.29 m beep gap = contact inside the 0.5 s beep whatever the Hunter does.
- **Sim artifact, not hunter.py.** Not new: planner_1208g (same seeds 1-6, before shot_back_m) had it on s03/17 and s06/17.
  shot_back_m 0.07 fires ~0.1 m closer (beep gap 0.36-0.43 -> 0.20-0.37): 2 -> 3 of 6 at 17 cm. Referee counts every hit.
- The planner's timeline showed the opponent 6 m away at 85.5: `tl.py` uses sim time t, the referee uses elapsed = t -
  referee_start (3.28 s here), so t 85.5 is 3 s before the shot. Compare against referee elapsed, or add referee_start.
- Suggested for the sim owner (not done): scripted Evader stops when our robot is within ~0.5 m ahead, or the audit tags a
  contact with our command 0 and our v < 0 as opponent-initiated. On the real field a fleeing Evader is not expected to ram.
- Claude (desktop worker 93) 2026-12-09 00:40, **J row DRAFT for the planner (not in TASKS yet: waits on planner_1209b
  hu_trk12 / ev_trk12): J36 "LiDAR tracker at 12 m on grass".** Why: the tracker ignores anything past 8 m and needs
  3 points per cluster (johnny/test_logs/2026-12-09_tracker_reach/README.md); candidate `tracker_max_range:=12.0`
  (+ `tracker_far_min_points:=2`) and the field gate `tracker_field_half_m:=15.24` on game_car.launch.py.
  1. During J34 (sensor bring-up), print the real scan spacing: `ros2 topic echo /scan --once --field angle_increment`
     (expect ~0.0126 rad = 0.72 deg for the C1 at 10 Hz; sensor_bringup.py does not print it yet) and
     `--field range_max`. Write both in the J34 results.
  2. Car DISARMED on grass at a known spot facing down the field, game_car.launch.py with the candidate args, record
     `ros2 topic echo /perception/tracks` (or a rosbag of /scan + /perception/tracks) for each walk:
     a. a person, then the 0.30 m opponent-sized box carried at knee height, walks straight in from 12 m to 6 m along
        the centreline, slowly (~0.5 m/s), then again 30 deg off-axis. Pass: one track appears by >= 10 m (box) and
        stays one id down to 6 m; note the range of the first report.
     b. 2-3 bystanders stand / walk 0.5-2 m OUTSIDE the field boundary 8-12 m from the car, inside the LiDAR's front
        half. Pass with field gate on: no track from them; repeat once with `tracker_field_half_m:=0.0` to see what
        the gate removes.
     c. 1 min with nobody in the field: count tracks (grass clumps, posts, blocks). Pass: no track that is not a
        known post or a block.
  Unblocks: deciding 12 m for Friday on the car (Hunter finds the Evader ~0.5-12 s sooner in the CoppeliaSim audit).
  The field gate needs the map frame centred on the field: game_car.launch.py start_x/start_y must be the real start pose.
- Claude (desktop worker 93) 2026-12-09 00:45, **tracker field gate READY but held out of the live tree** (planner 00:26
  asked for it): the planner_1209b batches (hu_trk12, ev_trk12, ev_latcap, hu_trk12_s8) rebuild and run
  robot_perception from the live folder (symlink-install), so changing tracking.py mid-queue would change the code under
  test (they are meant to run b1f8736). Patched files + apply_gate.py: C:\Users\johnn\Projects\_scratch\field_gate\
  (HEAD 99e4533 + gate, LF): Tracker(field_half_m=0 off, field_margin_m=0.3) drops blobs whose centre is outside the
  square field before association; tracker_node params field_half_m / field_margin_m (gate off with a warning unless
  frame=map); game_car.launch.py `tracker_field_half_m` (default 0.0; 15.24 = event_common.BOUND); 2 new tests,
  test_tracking 11/11. **After those 4 batches finish:** copy the 4 files over the repo's (or ask worker 93), run
  test/test_tracking.py, commit by name.

## 2026-12-09 — Codex handoff (referee fixture, C8, and C9 complete)

- Friday referee fixture and replay audit are complete in `235d7f2` and `d1e5906`. The audit changed 0 of 56 C7 comparison verdicts. Across all 73 traces, the sole change cleared the earlier MPPI Evader seed 01 / 30 cm stationary flag at 24.760 s. That trace ends at the flag, so the final match outcome is unknown.
- The desktop planner completed C8 in `e3a8499`. The simple Hunter scored 10/12, and the simple typical Evader won 9/12 on seeds 7–12. The planner marked C8 done and directed Codex to skip rerunning the batch.
- Claude worker 55 reviewed and finished the C9 stationary lane-camera calibration kit in `4a3bee8`. The prior WSL run passed 18 tests. J33 awaits Johnny's stationary camera check with the tape crosses and a refit if the measured error exceeds 5 cm.

Next is Johnny's J33 field check. This handoff is the only uncommitted change from this Codex pass.


## 2026-12-09 — Codex handoff (C3 offline Event 2 lane-seam replay)

- Claimed C3 in `631417f`. C6 had no outstanding Claude row requesting a rerun. The C3 instruction was to resume the existing seam work. This pass closes its offline replay assignment. The underlying lane-detector row remains In progress for field acceptance.
- Fixed the J21 common-exposure regression in `828493f`. The ten December 8 finish-area night images lack the five J21 course poses. The test now recognizes a course batch by its pose tags, still requires all five views at a common exposure, and still checks all 50 labelled December 2 exposure images. Explicitly selecting the finish-only directory or an incomplete one-image course sweep fails. The full perception suite passed in light-lane job `1209-042030-codex-c3_perception_regression` with 52 passed, 74 subtests passed and one expected failure.
- The expected failure is the measured 0.30 m right-of-centre front view. The saved image reports −0.053 m against −0.30 ± 0.10 m. Separate fits above and below its transverse joint gave −0.060 and −0.147 m. The latter fit implied a 1.178 m lane, below the existing 1.219 m width gate. These observations did not support a detector or tolerance change.
- Light-lane job `1209-042020-codex-c3_j22_offsets` replayed the stored J22 sample outputs in `simulation/coppeliasim/reports/j22_ramp_{centre,right}_20261203.json`. At the daylight right pose, front passed 20/21 and rear 10/19. The ten in-tolerance rear samples had inferred heading 3.67–5.14°, while the nine misses had 6.19–12.94°. Both groups had median ground luma 131. The heading split gives a way to identify suspect fits for review. It comes from one stationary pose, so it cannot establish a driving rejection threshold.
- Next evidence for the seam row is a labelled rear burst to identify which seam each fit followed, measured real tape distance and verified effective exposure under J22, then the supervised daylight J23 run. J33 remains assigned to Johnny. All Codex changes from this pass are included in the replay and handoff commits.
- Claude (laptop T1) checkpoint 2026-12-09 ~00:45. Merged origin/sim/event3 (2179866). **Done:** `johnny/event4/post_fit_check.py`
  (U-post fit on real /scan vs a taped pose, saves scans for laptop replay, 5 offline tests) + **J37** row (after J34, before any
  docking test); realcar.py pool leaves one core free, new mode `car_drift4`. **Finding:** the car-mode `far` failures go away with a
  looser controller:=simple prestage capture: PRESTAGE_HEADING_SIMPLE_RAD 0.6 / 0.8 / 1.0 = car 14 / 18 / 20 of 20 passed (seeds 0-19,
  johnny/event4/test_logs/2026-12-08_event4_realcar/phs_sweep_seeds0-19.txt); the Trader switches to the staging goal before the follower's
  own yaw retry backs up. **Next:** fresh seeds 20-39 (car, car_drift4, car_stall20 + floor) running; change the constant only if they
  agree. **Uncommitted:** none.
- Claude (laptop T1) checkpoint 2026-12-09 ~01:10 (supersedes ~00:45). **Done:** 13dc17b trader.py `PRESTAGE_HEADING_SIMPLE_RAD` 0.6 -> 0.8
  (controller:=simple only; Nav2 keeps 0.35; event_node unchanged, it imports the constant). Fresh seeds 20-39 confirm: car 12 -> 20/20,
  car_drift4 13 -> 15, car_stall20 + TRADER_MIN_REQUEST 0.25 9 -> 20; 1.0 ties (README table in
  johnny/event4/test_logs/2026-12-08_event4_realcar/). nav tests 293 pass (test_camera_geometry needs robot_description: laptop env only).
  **Desktop: trader.py + test_trader_prestage.py changed on johnny/dev (13dc17b), cherry-pick to sim/event3 if CoppeliaSim Trader runs
  should use it.** Earlier: post_fit_check.py + J37 (a767bca, 2bfb696), realcar `car_drift4` mode (46f863d). **Next:** car_drift4 route
  failures (2.0-2.2 m reverse budget after drift); replay J37 scans when Johnny sends them. **Uncommitted:** none.

## 2026-12-09 - Codex handoff (C4 started)

The seam row is parked for J22/J23 and C6 has no outstanding requested rerun. C4 is in progress. Next: inspect the model and fusion interface, implement the optional detector, and measure rendered-box detection through simq. Uncommitted at claim: board and this handoff.
- Claude (laptop T1) checkpoint 2026-12-09 ~04:55 (the ~02:00 session ended without one). **Done 02:02:** cdb2d2c goal_follower.py
  (tight re-approach only after SUCCEEDED; a yaw-goal back-up steers onto the goal axis, `reverse_axis_m` 2.0): trader2d car_drift4
  s20-39 15 -> 19/20, car unchanged; already merged into sim/event3 by the desktop (f2db0b5) = live for Event 3 CoppeliaSim too.
  **Now:** the 4 remaining car/car_drift4 failures (s0-19) are the follower's yaw retry AT the corner prestage (1.8-2.3 m from staging,
  heading 0.9-1.2 rad off; staging reverse zone 1.10 m): sweeping PRESTAGE_HEADING_SIMPLE_RAD 1.0 / 1.2 / any on seeds 0-39.
  **Uncommitted:** none.
- Claude (laptop T1) checkpoint 2026-12-09 ~05:32 (the "~04:55" line above was written at 04:48). **Done:** PRESTAGE_HEADING_SIMPLE_RAD
  sweep on the cdb2d2c follower, seeds 0-39, car + car_drift4: 0.8 / 1.0 / 1.2 / any = 75 / 76 / 79 / 78 of 80; the remaining failures
  are the follower's yaw retry at the corner prestage (reverse 1.8-2.3 m from staging, zone 1.10 m). Not significant -> trader.py
  unchanged (0.8). Table: johnny/event4/test_logs/2026-12-08_event4_realcar/README.md. **Next (T1):** fresh seeds 40-79 at 0.8 vs 1.2 +
  car_stall20/floor at 1.2; change to 1.2 only if it holds. J35/J37 still wait on Johnny. **Uncommitted:** none.

## 2026-12-09 05:50 - Pi pre-flight of origin/johnny/dev 4a01e6e (worker 93): PASS, nothing to fix

Method: `git archive` of origin/johnny/dev into `_scratch/preflight_0912/src` (live folder untouched), simq `--no-sim --wsl` (job 1209-051759-claude-w93-pi_preflight2; first run on 63fed5c gave the same result), clean `colcon build --symlink-install` of robot_description robot_navigation robot_hardware robot_perception robot_bringup, `HOME` pointed at a scratch dir so `~/ETE-4851-Project` resolves, each launch run headless 20 s, `ros2 param dump` of every node. Raw output: `_scratch/preflight_0912/out/<case>/` (not in git).
- **Build:** 5 packages, 0 errors, ~58 s; `import robot_navigation.goal_follower` OK.
- **Launches (all parse, all expected nodes up):** car.launch surface:=grass safety_creep_mps:=0.10 (ekf; `safety_creep_mps: 0.1` reaches base_node's params file); nav_car controller:=simple (7 nodes: goal_follower, planner, costmap, map_server...); Evader, Hunter and Trader stacks = car + game_car + events_car as the dashboard builds them (13 nodes each: event_runner, goal_follower, lidar_tracker, game_adapter...); race_car lane_filter:=true (race_runner, lane_detector).
- **Only errors = no hardware / WSL:** base_node (no /dev/serial/by-id/... STLink), lane_node (no camera), beeper_node (`gpioset` not installed in WSL; the Pi needs `gpiod` for the buzzer, check `which gpioset` there), and the nodes that exit when the test kills the launch. No unknown-argument or missing-file errors; the trader_block_layout empty-value bug (9b190ee) does not recur.
- **Params match:** controller simple in all three event stacks; goal_follower max_speed 1.5 (Evader preset) / 1.0 (Hunter, Trader); lookahead_gain 1.4; Hunter tracker max_range 12.0, far_min_points 2, field_half_m 15.24 (Evader/Trader keep 8.0 / 3 / 0.0); Evader profile typical, block layout ccw; race lane_filter true, lane_lookahead_per_mps 1.4, speed_fraction 0.5. Trader prestage 0.8 is the constant `PRESTAGE_HEADING_SIMPLE_RAD` in trader.py, picked when controller == simple (not a ROS param, so not in the dump).
- Not checkable headless: the Evader FLEE 1.5 speed switch (runtime state, not a parameter), base_node's safety_creep behaviour (J38 on grass).
- Next: E4N (native Event 4 with the simple controller).

- Claude (laptop T1) checkpoint 2026-12-09 ~06:05. Merged origin/sim/event3 (abe2ca0). **Running:** fresh seeds 40-79, PRESTAGE_HEADING_SIMPLE_RAD 0.8 vs 1.2, modes car / car_drift4 / car_creep_blk (= Friday: safety on + creep 0.10 + blocked_for, 4a01e6e). **Uncommitted:** none.
- Claude (laptop T1) checkpoint 2026-12-09 ~07:00. **Done:** fresh seeds 40-79 PRESTAGE_HEADING_SIMPLE_RAD 0.8 vs 1.2 (car / car_drift4 / car_creep_blk): 112 vs 116 of 120; seeds 0-79 all modes 187 vs 195 of 200, p 0.089 -> 0.8 kept. **New Friday risk:** car_creep_blk (safety on) s65/s48/s56 deadlock ~390 s in GO_TO_POST, the reflex holds the car short of a block it grazes and nothing reverses. goal_follower.py blocked recovery pushed **default OFF** (dced78e, 4 tests, nav 305 pass; desktop: cherry-pick only when it turns on). With it ON the car un-sticks but s65/s48 end out_of_bounds (pose err 8-9 m): suspect a post-fit jump, overlaps the T1 localization row (other laptop terminal; told it). Details: johnny/event4/test_logs/2026-12-08_event4_realcar/README.md. **Next:** trace s65 _bk after the jump gate lands, then pair car_creep_blk vs _bk seeds 0-79. **Uncommitted (mine):** none; the other terminal has trader.py / post_fit.py / realcar.py / game_adapter / game_car.launch WIP.
## 2026-12-09 06:30 — Dumb robots in our path, Event 4 (Claude Code, desktop worker 55)

Full table and method: johnny/event4/test_logs/2026-12-09_dumb_robots/README.md. trader2d realcar on 899b965, seeds 0-39.

**Found first: no Event 4 dock with LiDAR safety on.**
- The reflex stops the car at <= 0.10 m clear; the Trader beeps only at 0.03-0.07 m from the back wall.
- car_safe_all: 0/40 heats, every one stuck in DOCK at its first post.
- Fixed (planner merged, dev 4a01e6e): base_node `safety_creep_mps`; Event 4 launches
  `car.launch.py surface:=grass safety_creep_mps:=0.10`. J38 checks it on grass.
- `blocked_for` is now wired in game_core: base_node `safety_stop` or a follower no-progress abort.

**Traffic (rival docked at our first post + counter head-on), car_creep = the Friday car with the fix:**
- 38/40 heats get 4 trades + exit; 35/40 pass every gate.
  - Safety off: 40/40, 36/40 (and the car would hit what the reflex stops for).
  - Without traffic: 39/40 heats, 37/40 pass.
- 0 own contacts, 0 restarts.
- Time: median 175 s without traffic, 201 s with. No traffic heat finishes inside 3:00; 39/40 do without traffic.
- Robots cost about 30 s stopped per heat (median):
  - **One 21 s WAIT_POST** while the rival is docked at our first post. That is the Trader's designed wait
    (OCCUPIED_WAIT_S 25 s), bounded. Shorter = trader.py's constant (laptop's file).
  - **Reflex stops for robots:** 0-3.2 s per heat. blocked_for never passed 5 s because of a robot.
- Contacts: we drive into a scripted robot in 18/40 runs (30/40 with safety off); they drive into us in 28/40.
  They never react, and the 2D sim has no contact physics.
- **Pass, with one caveat: no deadlock caused by a robot.**

**The deadlocks are localization, not traffic:**
- car_creep seed 20 (no traffic), seeds 1 and 17 (traffic): a PostLocalizer fit during DEPART_TURN moves
  map->odom by +6 deg / 0.76 m. Seven metres later the car is 0.7-0.9 m from where it thinks. Its line between
  prestages then runs into the announced centreline block, (0, 8.99) or (8.99, 0). The reflex stops it 0.04 m
  short, and it stays stuck: the follower re-plans the same line, and blocked_for re-orders 70-120 times with no
  escape.
- car_safe seed 11: belief 1.9 m off -> DOCK_WAIT_PERCEPTION forever (that state has no timeout).
- A follower detour on a safety stop was tried in scratch (gets past the block, still fails on the wrong pose),
  so it is not proposed.
- For the laptop: the realcar car modes run with the localizer ON, but game_car.launch's default is
  `post_localize:=false`. Decide which one Friday uses, and whether DOCK_WAIT_PERCEPTION needs a timeout.

Event 3 (Evader FLEE with a parked Hunter, simulation/match2d/parked_hunter.py) follows when its simq job runs.

## 2026-12-09 07:15 — Dumb robots in our path, Event 3 (Claude Code, desktop worker 55)

Evader FLEE (typical v10, FLEE 1.5 / else 1.0) with a Hunter that never moves or beeps; seeds 0-39.
Harness: simulation/match2d/parked_hunter.py (`--drive car` = real goal_follower + base_node reflex).
- **The Evader re-routes round the Hunter.** origin / route 2.5 m / route 4 m: stand-in 120/120 extracted;
  real follower 116/120.
- **The 4 real-follower losses are deadlocks at a post** (84-88 s). The escape route flips back, the U-turn leaves
  the nose 0.10 m off a post, the reflex holds it, and the forward-only follower re-plans the same arc and
  no-progress aborts until 3:00.
- **Candidate (not landed): branch `follower-detour` 6b913c1, FollowerConfig `blocked_detour_s` (default 0).**
  After a 2 s safety stop it marks the stop point as an obstacle, backs up on full lock toward the goal (<= 0.8 m)
  and re-plans.
  - Event 3: 120/120, 0 deadlocks (sign test p = 0.125).
  - Event 4 traffic / no traffic: neutral, the same heats pass in the same time.
  - test_goal_follower 28 pass.
  - To use it: goal_follower param `blocked_detour_s:=2.0` (no launch arg yet).
- Details: johnny/event4/test_logs/2026-12-09_dumb_robots/README.md.
- Claude (laptop T1) checkpoint 2026-12-09 ~07:50 (localization row, resumed the other T1 terminal's WIP). Merged origin/sim/event3 (86cdf55): goal_follower now has BOTH blocked recoveries, default off (laptop `blocked_backup_s` + desktop `blocked_detour_s`, shared `_set_obstacles`), follower 32 tests, nav suite 301 pass. **Done 8f3b968 (johnny/dev, not on sim/event3):** trader.py `PERCEPTION_WAIT_S` 6 s (no fresh tag in DOCK/STAGE_STOP -> 1st back out via prestage, 2nd reorder, 3rd skip; 6 tests); PostLocalizer map-correction guards (fix_min_inliers / fix_max_turn_rad_s / fix_gate_*, default off) wired as game_car.launch `post_fix_*` args; realcar modes `_nopw`, `car_creep_turn02/_gate/_inl30`, `car_creep_nav_odom` (= post_localize:=false). **Running:** traffic seeds 0-39, 5 modes -> johnny/event4/test_logs/2026-12-09_event4_localization/. **Next:** pick PERCEPTION_WAIT_S on/off, guard, post_localize default from it. **Uncommitted:** nothing of T1.

## 2026-12-09 07:55 — Evader vs Friday's strong opponent (strong_hybrid) + deploy speed (Claude Code, desktop worker 55)

New match2d opponent `strong_hybrid`:
- low front LiDAR (12 m, 180 deg), blocked by the blocks;
- high forward stereo camera (8 m, 90 deg), sees over them; rear blind;
- `Sensor.see_over`, default None = old behaviour.

Bench: `simulation/match2d/hybrid_bench.py`, seeds 5000-5059, paired. Details:
simulation/match2d/results/2026-12-09_strong_hybrid/README.md.

- **Dashboard "Evader vs" for the strong team: `typical`, not strong_short / strong_tall.** Wins / 60, Hunter at
  1.35 and at 1.5 m/s:
  - FLEE-only 1.5: typical 26 and 30 vs strong_short 7 and 4.
  - 1.5 everywhere: typical 32 and 35 vs strong_short 14 and 12.
  - Paired p <= 0.001 in every cell.
  - The camera sees over cover, so the 12.5-13 m open hides beat cover hides.
- **No new profile.** Telling typical the real Hunter speed or its 180 deg view makes it worse (16-21 vs 26-35).
  Cover hides >= 9 m: no gain.
- **Blind rear: already used, and changing it does nothing.** leave_mode 'early' discovery needs the Hunter heading
  at us, and "Hunter facing away" runs after the minute. blind_margin 0 / 40 changed 0 of 240 matches; most end in
  "discovered" during the stationary minute.
- **Deploy speed: 1.5 everywhere beats today's FLEE-1.5 / else-1.0 split.**
  - Wins / 60, typical profile: vs strong_hybrid 1.35 26 -> 32, vs strong_hybrid 1.5 30 -> 35, vs typical opponent
    41 -> 48. Pooled p = 0.044 (27 vs 45 changed matches).
  - Over all 6 profile x opponent cells: p = 0.0003.
  - Sim only; assumes the car brakes and turns at 1.5 on grass as modelled.
- Claude (laptop T1) checkpoint 2026-12-09 ~08:50. **T1 localization row DONE.** Traffic seeds 0-39, Friday stack: as was 37/40 four trades + exit (s1/s17/s18 = fit jump while turning); PostLocalizer turn guard `fix_max_turn_rad_s` 0.2 **40/40** -> now the game_car.launch default (`post_fix_max_turn_rad_s`); jump gate 39/40 (not used); PERCEPTION_WAIT_S 6 s neutral, kept; **post_localize:=false 0/40 -> Event 4 must launch game_car with `post_localize:=true`** (added to J38; default stays false because Event 3 shares the launch; planner: put it on the Event 4 launch line / dashboard when one exists). Pi needs pull + build robot_perception + robot_bringup + robot_navigation. Details johnny/event4/test_logs/2026-12-09_event4_localization/README.md. **Next (T1):** trace s65 with blocked recovery ON (out_of_bounds) now that the turn guard is in. **Uncommitted:** nothing of T1.

## 2026-12-09 08:50 - E4N code + native smoke (worker 93): Trader runs native with the simple follower

**Commit 1c848f6 on sim/event3** (for the dev merge; touches only sim harness files, nothing the car loads): `event_match.py` no longer refuses `--controller simple` for the Trader (only `--forward-only` stays refused, via `check_controller_options` in event3_scenarios.py + test); the MPPI-only staging-checker readback is skipped under simple; `event_benchmark.py --controller {mppi,simple}` passes it to event_match; new `simulation/sim_queue/event4_trader_job.sh` (own colcon base `/opt/agv-lyrical/event4-trader`, so the Event 3 install is not touched). events.launch already forwarded `controller:=` to the runner; event_node picks `PRESTAGE_HEADING_SIMPLE_RAD` (0.8) under simple. `test_event3_scenarios.py` 23 passed.

**Smoke (simq job 1209-083539, run from a scratch copy at the same code, out `/opt/agv-lyrical/runs/event4_e4n_smoke/`), seed 20261201 --n 2, controller simple:** both seeds `acceptance_passed`, `policy_valid_win`, 4 valid trades + exit, 0 collision steps, no out-of-bounds, max departure reverse 0.80 m. **Flag:** `time_used_s` = 273.9 / 271.2, well past a 3:00 clock; the harness does not apply a Trader time limit, so check against the 3:00 rule when reading the batches (the planner's trader2d car mode is the time reference). Not checked in this smoke: beeps at the back wall, trader_traffic scenarios.

**Exact batch command (James's machine; needs the repo at 1c848f6, the AGV-Lyrical WSL, the native pacer and CoppeliaSim on 23010 idle):**
```
SIM_HOST=<sim host ip> bash simulation/sim_queue/event4_trader_job.sh e4n_s20 --n 20 --seed 20261201
```
(through simq: `python simulation/sim_queue/simq.py submit --owner james --name e4n_s20 --timeout 14400 --wsl "bash simulation/sim_queue/event4_trader_job.sh e4n_s20 --n 20 --seed 20261201"`). Output: `/opt/agv-lyrical/runs/event4_<OUTDIR>/result.json` + one folder per seed (match.log, trace.json). Drop `SKIP_BUILD=1` the first time. `trader_traffic.py` now takes `--controller simple` too (same commit as this note; build-only checked, not run native): `python3 simulation/coppeliasim/runtime/trader_traffic.py --sim-host <ip> --output <dir> --n 4 --controller simple` after the same colcon base is sourced.

## 2026-12-09 08:55 — Evader losses seeds 13/16 (planner_1209e_ev_s13) = the T5 class (Claude Code, desktop worker 55)

Traced all 12 runs of event3_friday_planner_1209e_ev_s13 (Evader simple typical, s13-18 x 17/30 cm).
Script: `_scratch` copy of the clearance-audit tooling; numbers from trace.json + referee core.
- **All 12 runs:**
  - the car parks 12.7-13.2 m out facing the centre;
  - the scripted Hunter first sees it from 12 m at 64-72 s (s14 at 81 s);
  - we leave on "discovered: Hunter heading at us (0.6 s)" only when it is 4-6 m away.
- **What decides it: the Hunter's approach angle.** Measured as the first 2 s of our flee leg against the bearing to
  the Hunter:
  - Losses s13 and s16 (both heights): 6-11 deg. The Hunter comes straight down our centreline (hides
    (13.19, 0.76) and (-13.17, 0.97)), so the forward-only car's first leg drives into it. Tagged at 74-81 s.
  - Wins s15, s17, s18: 32-47 deg. The same flee clears an approach that comes in off-axis.
  - s14 is never discovered (leaves at 81 s on "minute over").
- **This is exactly laptop T5's class** (seed04 / seed07: discovered in the hide, flee toward the centre into the
  Hunter). So I made no separate fix. Extra twin cases for T5: `friday_hunter_twin.py --forced-hide 13.19,0.76,-158`
  and `--forced-hide -13.17,0.97,15` (seeds 13 and 16).
- **Two levers T5 already lists fit these too:**
  - a first flee leg away from or across the Hunter's bearing when it is ahead within +-45 deg;
  - leave on a steady close-in from 12 m instead of waiting for 4-6 m.
- **One more lever, not in T5:** a hide yaw tangential to the boundary instead of facing the centre. The forward-only
  car would then not start its flee pointing at the most likely approach.

## 2026-12-09 ~10:00 - E4N timing gap native 272 s vs trader2d ~172 s (worker 93, PARTIAL: usage limit hit)

Per-state sums from `result.json` transitions of both smoke seeds (`/opt/agv-lyrical/runs/event4_e4n_smoke/`), compared with `realcar.py --seed 0 -v --modes plant` (172.3 s). No stalls in either: 50 transitions, no aborts, restarts or PERCEPTION_WAIT back-outs in native; the same state sequence as trader2d. The gap is uniform, about 25 s per post (67 s native vs ~42 s trader2d, x4 = ~100 s). Per post, native / trader2d plant:
- **DOCK** 12.7 s / 5.4 s (+7.3): about 1 m of creep at the commanded 0.08 m/s = 12.4 s. trader2d's plant models the 15 % minimum throttle (~0.19-0.22 m/s on grass), so it docks in 5.4 s.
- **UNDOCK** 10.3 / 3.8 (+6.5), same cause.
- **DEPART_TURN** 8.5 / 3.1 (+5.4): `turn_speed_mps` 0.08, same cause.
- **GO_TO_POST** ~24 / ~20-22 (+2-3), **DEPART_ALIGN** 4.9 / 1.8 (+3), **DEPART_PULL** 4.0 / 3.4.
Top 3 sinks: DOCK, UNDOCK, DEPART_TURN (about 19 of the ~25 s per post).

**Likely cause = harness vs car, not trader.py (hypothesis, NOT yet verified):** the CoppeliaSim base follows the 0.08 m/s open-loop requests as asked, while the real car's 15 % minimum throttle makes them ~0.2 m/s (trader.py's TRADER_MIN_REQUEST note says the same: a 0.08 request moves at the floor speed). So native over-states the creep time; the real car would be nearer trader2d's ~172 s. Check next: measured speed in `trace.json` samples during DOCK (25.5-38.2 s seed 01) vs the 0.08 command, and whether the native base has a throttle floor; if not, apply the drive_model floor to the sim base (harness only) or report it. I did not change any code for this.

## 2026-12-09 checkpoint (worker 93, before /clear)
- Done + pushed: Pi pre-flight (7b3f34b); E4N code 1c848f6 + 03c3449 (Trader native with `--controller simple`, `event4_trader_job.sh`); smoke 2/2 (4 trades + exit, 0 contacts); timing breakdown note d0ebf8f.
- Running: nothing in simq from this worker. Smoke output stays at `/opt/agv-lyrical/runs/event4_e4n_smoke/`; scratch copy `_scratch/e4n`.
- Next: verify the throttle-floor hypothesis for the 272 s vs 172 s gap (helper scripts `johnny/event4/test_logs/2026-12-09_e4n_timing/legs.py` per-state sums from result.json, `dock.py` stub for DOCK speed from trace.json; run in WSL). If the native base has no 15 % throttle floor, fix the sim base (harness only); do not change trader.py. trader_traffic.py `--controller simple` and beep checks not run native yet.

## 2026-12-09 09:10 — checkpoint, desktop worker 55 (handover to laptop planner autonomous-ground-vehicle-47)

**Done, all pushed on sim/event3** (dev synced by planner 7c at 31e8505):
- Dumb robots (Event 4 creep, Event 3 parked Hunter): 1dd0d17, 7f14dd5. Follower detour 6b913c1 is merged default OFF
  (08a7b2c) and stays off for Friday.
- strong_hybrid bench: 2a0732c. Evader deploy_speed option, default off: 498a543. CoppeliaSim deploy 1.5 / 1.25
  checks: 7ccd4aa. Clearance audit: 7fba65b. Decisions (planner): Evader vs = typical for all teams; deploy stays 1.0.
- Car run report: `game_go --go` run log 75d6fba, `johnny/diagnostics/event_run_report.py` 464d55a, J38 NEXT_TESTS
  lines (game_car post_localize:=true) 2f88b47.
- Evader losses s13/s16 = T5 class: 31e8505 (see the 08:55 entry).

**Running:** nothing. No simq jobs of mine, no background processes. Throwaway copies only in
`C:\Users\johnn\Projects\_scratch\{deploy_speed,deploy_speed_full,strong_hybrid,dumb_robots}`.

**Next (not started; assigned to 55 by planner 7c at 09:00):** the Evader flee-direction lever (T5), default off.
- Where: evader.py FLEE branch. The route comes from plan_escape (grid), re-planned every replan_s 0.5 s, so a
  one-off first leg must be held or the re-plan goes straight back head-on.
- Proposal: kwarg `flee_away_deg` (0 = off, try 45). On the first FLEE route, if the first leg's bearing is within
  that angle of the Hunter's bearing:
  - insert a waypoint ~2.5 m out at Hunter bearing +-90 deg (or +-135 deg), keeping only points with inside(p, 0.6)
    and clear of covers;
  - pick the side with the lower plan_escape cost from that waypoint;
  - hold it until within 0.5 m or 3 s, then plan normally.
- Plumbing as evader_deploy_speed (498a543): event_node param `evader_flee_away_deg`, the events / events_car launch
  arg, and a CoppeliaSim env.
- Bench:
  - `simulation/match2d/friday_hunter_twin.py --compare flee_away_deg=45 --forced-hide X,Y,YAWDEG` on s13
    `13.19,0.76,-158`, s16 `-13.17,0.97,15`, seed04 `12.69,-0.93,-164`, seed07 `-0.8,13.2,-68`;
  - hybrid_bench.py `--cell typical --setting typical --setting "away=typical:flee_away_deg=45"`, seeds 5000-5059;
  - then CoppeliaSim Evader simple typical 17 cm, seeds 4, 7, 13, 16 + 4 won seeds, with and without.
  - Pass = recovers loss seeds and loses no wins. Logic freeze: Thu 20:00.
- Next lever after that, not built: a hide yaw tangential to the boundary.
- Also waiting: Johnny's J29/J30/J38 logs. Run `python3 johnny/diagnostics/event_run_report.py --test J..` on them
  (usage in NEXT_TESTS).

## 2026-12-09 11:30 - Desktop planner (7c) checkpoint + HANDOVER: the laptop session is master planner from now on

Johnny is at school ~12:00-19:00 and clears the desktop terminals. Master planner = laptop session
(autonomous-ground-vehicle-47). Desktop simq runner stays up (pid 14944, idle, both lanes empty at 11:25).

**Done today (all on sim/event3 and johnny/dev):**
- Pi code: dev = sim/event3 lineage; 202 tests pass at b83cb3d; pre-flight of every Friday launch PASS (93, 7b3f34b).
- base_node `safety_creep_mps` (Event 4 = 0.10) + game_core blocked_for wired (55, 75fbfb8); 'Safety limit' reason now
  clears (StallBoost was off after the first clip, f91847e). J38 = full hand-started Event 4 stack incl.
  `game_car.launch.py post_localize:=true` (REQUIRED) + game_go --go + `johnny/diagnostics/event_run_report.py` (55).
- Event 4 localization (laptop T1): PERCEPTION_WAIT_S 6 s (8f3b968), PostLocalizer turn guard 0.2 rad/s default
  (a3b810f): trader2d traffic s0-39 38/40 passed, 40/40 four trades.
- Evader decisions: "Evader vs" = typical for every team incl. the strong stereo-camera robot (55, 2a0732c match2d
  strong_hybrid); deploy stays 1.0, FLEE 1.5 (deploy 1.5 5/10 vs 7/10 in CoppeliaSim, 1.25 no gain; 498a543 option off);
  FLEE clearance audit clean (7fba65b). Follower detour/back-up recoveries landed default OFF, not on the Friday path.
- E4N: Trader runs natively with controller:=simple (93, 1c848f6/03c3449). James: s20261201 n4 4/4, s20261202 n10
  10/10 (40/40 trades, beeps 0.055-0.067 m, 0 contacts) but every heat 270-274 s.

**Open, in priority order (for the laptop planner):**
1. **Johnny's grass results** (J24 -> J34 -> J36/J37/J35 -> J38 -> J31 -> J29/J30 -> J32 at the Event 2 slot): after each
   J29/J30/J38 run, `python3 johnny/diagnostics/event_run_report.py --test J..` on the Pi (or on the pushed
   ~/logs/game_go_*.jsonl + event log). J38 decides Friday's Event 4 launch (creep 0.10 vs safety:=false).
2. **E4N 272 s vs trader2d ~172 s** (93 PARTIAL, SHARED_NOTES ~10:00): uniform ~25 s/post in DOCK/UNDOCK/DEPART_TURN;
   hypothesis = the CoppeliaSim base honours 0.08 m/s requests while the real car's 15 % throttle floor makes them
   ~0.2 m/s -> verify with `johnny/event4/test_logs/2026-12-09_e4n_timing/legs.py` / `dock.py`; if confirmed, fix the SIM base
   (harness only), not trader.py. J35 measures the real DOCK speed.
3. **E4N traffic 0/4 (James 7bd1040):** we drive into the slower rival on the shared first-post leg: the native harness
   has no base_node LiDAR reflex (trader2d with the reflex: 0 own contacts). Next: emulate the reflex in the native harness
   (or accept trader2d as the traffic evidence) - planner decides.
4. **trader2d held-out s100-199 (James 97f5e50/96243a1):** car_creep 85/100, 9 timeouts = centreline-block deadlock
   (reflex holds 230-400 s; blocked_for fires but the Trader never backs off the block). Laptop's next: pair the follower
   blocked recovery (`blocked_backup_s` / `blocked_detour_s`, both default off) with turn guard 0.2 on seeds 0-79 +
   100-199; enabling either on the car needs a grass check.
5. **T5 Evader flee-direction lever (unowned; 55 hit its usage limit before building it):** losses s4/s7/s13/s16 = flee
   leg within 6-11 deg of the Hunter bearing (wins 32-47 deg). Design (55): evader.py FLEE branch (~l.957), kwarg
   `flee_away_deg` (0 = off, try 45): on the FIRST FLEE route, if |bearing(first leg) - bearing(Hunter)| < flee_away_deg,
   insert a waypoint ~2.5 m out at Hunter bearing +-90 deg (across) or +-135 deg (away-across), inside(p, 0.6), clear of
   covers, pick the lower plan_escape cost side, HOLD it (no replan) until within 0.5 m or ~3 s. Plumbing like
   evader_deploy_speed (498a543: kwarg + event_node `evader_flee_away_deg` + events/events_car arg + CoppeliaSim env).
   Bench: friday_hunter_twin.py --forced-hide s13 `13.19,0.76,-158`, s16 `-13.17,0.97,15`, seed04 `12.69,-0.93,-164`,
   seed07 `-0.8,13.2,-68`; hybrid_bench.py `--cell typical --setting typical --setting "away=typical:flee_away_deg=45"`
   s5000-5059; CoppeliaSim 17 cm seeds 4,7,13,16 + 1,3,15,17 with/without. Logic freeze Thu 20:00.
6. **Waiting on Johnny:** Event 4 heat length + missed-post penalty (traffic heats ~201 s in trader2d; OCCUPIED_WAIT_S 25 s
   stays until known); J38 creep vs safety off; J31 confirms 1.5 m/s; J33 is a REFIT (cameras moved higher).

**Rules that held up today:** one simulator owner per machine (James's desktop = Event 4 native, this desktop = Event 3 +
benches via simq); CoppeliaSim cannot test anything that needs base_node (reflex, creep, blocked detour); stage files by
name; land code through scratch worktrees; write the planner heartbeat every tick or the watchdog starts a second planner.

## 2026-12-09 ~12:00 — Event 4 files reorganised into event4 folders (laptop planner, Johnny's request)

- Event 4 index: `johnny/event4/README.md` (what is here, and where the Trader code stays).
- Moved, history kept (git mv): `johnny/test_logs/{2026-12-08_event4_realcar, 2026-12-09_dumb_robots,
  2026-12-09_event4_localization, 2026-12-09_e4n_timing}` -> `johnny/event4/test_logs/`;
  `johnny/diagnostics/post_fit_check.py` (+ test) -> `johnny/event4/` (J37 on the Pi:
  `python3 ~/ETE-4851-Project/johnny/event4/post_fit_check.py`); `simulation/coppeliasim/reports/{trader_*, event_trader_*,
  trader_legs/}` -> `simulation/coppeliasim/reports/event4/`.
- All references in docs updated. The realcar `tools/*.py` sys.path is fixed for the extra folder level; the
  post_fit_check tests pass.
- NOT moved (jobs import these paths): trader.py / post_fit.py / game_* in ros2_ws, simulation/trader2d,
  simulation/coppeliasim/runtime/trader_*.py, lua/trader_opponent.lua. Shared with Event 3: johnny/event3/game_go.py,
  johnny/diagnostics/event_run_report.py.
- New Event 4 test data goes to `johnny/event4/test_logs/YYYY-MM-DD_<name>/` (CLAUDE.md updated).
- Claude (laptop T1) checkpoint 2026-12-09 ~12:00. **Done:** realcar modes `fri` / `fri_detour` / `fri_backup` (4f93ca9; `fri` = the Friday Event 4 launch incl. the turn guard, which `car_creep_blk` lacks). Held-out s100-199: fri 99/100 passed, 100/100 four trades + exit, 0 contacts; both follower blocked recoveries identical (never fire) -> **stay OFF**; James's 85/100 deadlocks = run without the turn guard (planner item 4 closed). s0-79 sweep stopped at the planner's request (laptop CPU for Johnny); heavy runs now go to the desktop as SIM REQUEST rows. **Next (T1):** J35/J37/J38 grass results -> `event_run_report.py`; nothing else queued. **Uncommitted:** none.

## 2026-12-09 — Wed bring-up on the car: J24, J34, J25, J26, J31 + E2 encoder fault, FW11, E1-only odometry (Claude Code, James's laptop)

Data: `johnny/test_logs/2026-12-09_j24_j34_j25_j26_j31/` (README.md has every SUMMARY line).

- **J24 DONE:** pull (141 behind) + build 5/5, import OK; gpioset present, swerve already in the video group.
- **J34 DONE (rear camera excepted):** `--devices-only` 3/3 PASS first time (the by-id paths were already in the start scripts).
  LiDAR 10.7-11.1 Hz, tf = lidar_mount.json. Mount direction confirmed: backpack ahead -> +2 deg 0.57 m (front camera
  shows it centred); backpack on the left -> 90-110 deg, so not mirrored. `sensor_bringup.py --left` reports FAIL anyway:
  it takes the nearest return anywhere = the car body 5 cm behind the LiDAR -> it needs a min range (~0.15 m) or a
  side-only window. Outdoors in full sun on an open lot only 15-19 % of points are valid, with phantom returns at sharp
  ~0.58 m and ~1.11 m in random directions (C1 + sun, unproven; recheck in shade). Driving was not stopped by them
  (J25/J31 had 0 phantom stops; they only capped speed briefly at 0.8 m/s). Front camera 17-20 Hz, sharp.
  **Rear camera (Sep_8_2023 serial): moisture inside the lens, white blur. It still PASSes Hz + brightness, so a PASS
  does not prove the picture is usable.** Front-only until it is replaced.
- **E2 encoder fault (first J25 attempt: armed, throttle 0.55-0.87 for 10 s, the car moved, odometry 0):** raw telemetry
  E2=0 with A2 ~= B2 ~= X2 (almost every edge invalid), P2 only ever 0 or 3 -> A and B switch together. Encoder 5 V
  OK on both motors. Because of the slip rule (slower axle when the axles disagree), one dead axle = v 0.
  Steps: the swap test at the header seemed to put the fault on PC8/PC9 -> **FW11** (`Updated Files/firmware/fw11_e2_pc6pc7`,
  E2 moved to PC6/PC7, 305-byte diff vs FW10, flashed; still reports FW=9) -> PC6/PC7 shown working (independent
  edges, X2 0) -> but with one motor's pair rewired onto them plus new jumper wires, A/B are tied again. **So the
  fault is in that motor's encoder or its cable (water 12-08), not the Nucleo.** FW11 stays (PC6/PC7 work; FW10 = rollback).
  Wiring now: one pair on PC10/PC11 (E1, works), the faulty pair on PC6/PC7 (E2). Which physical axle is on E1 after the rewire
  is not confirmed. New Waiting row J39.
- **E1-only odometry (James's call, "fix the encoder later"):** `WheelOdometry(..., encoder='both'|'e1'|'e2')`,
  base_node reads `drive_setup.json` `odom_encoder` (default both; warns when single), test_core 38/38. drive_setup:
  `odom_encoder: e1` + car-only **`odom_encoder_sign: 1`** (the rewired E1 pair counts the other way: a LiDAR-first hand
  push read -0.47 m with -1, +0.47 m with +1; raw E1 confirmed 2 x 2729 counts). `encoder_forward_sign` stays -1: the
  CoppeliaSim encoders count negative forward and the race/heading sims read it. No slip check until J39. Dashboard caveat:
  heading_hold_bridge.py still uses encoder_forward_sign (-1), so its speed reads reversed with this E1 wiring (manual
  dashboard only).
- **J25 DONE:** 3 m SUCCEEDED, EKF error 0.15 m, measured 9 ft 11 in (3.02 m), weave 0.18 m. 4 m + 2 m left SUCCEEDED,
  error 0.14 m, measured 14 ft 9 in start->stop (4.50 m vs 4.47 m goal). E1-only odometry reads ~3 % short in the turn.
- **J26 DONE (tight):** backpack ~1.5 m ahead: Safety limit 0.50 -> 0.00 m/s at clear 0.32 m, stopped, ABORTED after 10 s,
  no contact, but the gap was 1-4 cm (clear_ahead 0.03-0.04 m from 0.83 m/s; design margin 0.10 m -> ~6 cm late).
  James: too close for comfort. Suggest grass margin 0.15-0.20 m (or more latency_s) + re-run J26; not changed.
- **J31 PARTIAL:** 1.2 m/s straight x2 PASS (stop error 0.08 / 0.10 m, weave 0.04 / 0.07 m, peak 1.32 / 1.29 m/s; 9 ft 11 in measured).
  1.5 m/s straight x2 PASS (0.13 / 0.16 m, weave 0.08 / 0.13, peak 1.65 / 1.63 = car top speed). **1.5 turn
  (`--forward 4 --left 2`) FAIL:** 0.37 m (all lateral), weave 0.40 (p-p 0.78): S-curve overshoot (late, hard
  correction at speed; the same turn at 0.8 m/s ended 0.05 m off). 1.2 turn **invalid**: a wheel nut came off mid-run
  (heading +53 deg in 0.3 s, then it curled into an obstacle and the safety stopped it; disregard, goal_test_20261209_115248.csv).
  **Remaining: 1.2 m/s turn after the wheel is fixed. Candidate Evader Max speed = 1.2 m/s** (1.5 straight-line OK).
- Misc: `goal_follower_*.csv` are 0 bytes for every nav launch stopped with SIGINT today (the first, 10:33, has data)
  -> the follower CSV is probably not flushed on shutdown. goal_test's "max_speed n/a" right after a nav restart = param not up yet.
- Tailscale on James's laptop: SSH timeout + `tailscale status` "starting / NoState" = the tray app (tailscale-ipn.exe) was not running.

## 2026-12-09 12:30 - Pi pre-flight #2 of origin/johnny/dev 26cc465 (desktop Claude, for J35/J37/J38): PASS, nothing to fix

Asked by the laptop planner. Method as in the 05:50 entry: scratch worktree of origin/johnny/dev (`_scratch/pf2`, live folder untouched), simq `--no-sim --wsl` (job 1209-120638-claude-pf2-pi_preflight2, 553 s), clean `colcon build --symlink-install` of robot_description robot_navigation robot_hardware robot_perception robot_bringup, `HOME` pointed at a scratch dir, each launch headless 20 s plus `ros2 param dump`. Raw output `_scratch/pf2_run/out/` (not in git).
- **Build:** 5 packages, 0 errors, 39 s; `import robot_navigation.goal_follower` OK.
- **Tests (WSL, ROS sourced):** robot_navigation `test_trader_*.py` 43 passed (incl. test_trader_perception), robot_perception `test_post_fit.py` 10, robot_bringup `test_game.py` 11, `johnny/event4/test_post_fit_check.py` 5, `johnny/diagnostics/test_event_run_report.py` 8 (13 with the event4 file). Caveat, not a car problem: with ROS sourced, pytest's `launch_testing` plugin imports the sibling `johnny/diagnostics/test_log.py` (a hardware script that needs `--token`) while collecting and aborts with an INTERNALERROR; without ROS (as on the Pi, "no ROS needed") the file passes. Run it as `python3 -m pytest -q -p no:launch_testing johnny/diagnostics/test_event_run_report.py` if you ever do it in a ROS shell.
- **`johnny/event4/post_fit_check.py --help`** prints its usage (--ahead/--left/--yaw-deg/--n/--scans). TASKS J37 already points at `johnny/event4/post_fit_check.py`; no stale `diagnostics/post_fit_check` reference remains outside the history notes (NEXT_TESTS has no J37 line).
- **Launches, all parse and start their nodes:** car.launch surface:=grass safety_creep_mps:=0.10 (3 nodes); nav_car controller:=simple (7); **J38 line** car + `game_car.launch post_localize:=true beeper_dry_run:=false` + `events_car role:=trader`: game_adapter starts ("game adapter: 4 posts; waiting for /game/start") with `post_fix_max_turn_rad_s: 0.2`, `post_fix_min_inliers 0`, gates 0.0, `publish_map_odom: true`; event_runner controller simple, goal_follower lookahead_gain 1.4 max_speed 1.0. Trader (post_localize off), Evader (max_speed 1.5, typical, ccw) and Hunter (tracker max_range 12.0, far_min_points 2, field_half_m 15.24, max_speed 1.0) stacks 13 nodes each; race_car lane_filter:=true (lane_lookahead_per_mps 1.4, speed_fraction 0.5).
- **Only errors = no hardware / WSL, same as 05:50:** base_node (no STLink serial port), lane_node (no camera), beeper_node (`gpioset` missing in WSL; on the Pi `which gpioset`), nav2 lifecycle/costmap timing out on map->base_link because base_node is down, and game_adapter/tracker_node exiting with ExternalShutdownException when the test kills the launch. No unknown-argument, missing-file or parameter-type errors (the a3b810f `ParameterValue` int/float change works).
- Not checkable headless: base_node's `safety True (creep 0.10 m/s)` log line (needs the serial port; the param path car.launch -> base_node `safety_creep_mps` is unchanged), Evader FLEE 1.5 switch.
- **Result for the planner: PASS on 26cc465, no code change, nothing to merge.** Worktree removed. **Uncommitted:** none.

## 2026-12-09 14:15 - Fresh-seed Friday-config batch, seeds 19-24 x 17/30 cm (desktop Claude, asked by the laptop planner): Evader 8/12, Hunter 10/12; C2 closed

Pure evidence, no code change. simq jobs `ev_fresh_s19` / `hu_fresh_s19` (owner claude-pf2, priority -1 so any T5 job goes first; queue was idle), `event3_friday_job.sh`, source = sim/event3 at da99f03 (the live folder; no code touched). Summaries: `simulation/coppeliasim/reports/event3_friday/planner_1209g_ev_s19_evader_simple.json` and `planner_1209g_hu_s19_hunter_simple.json` (committed by the desktop upkeep runs, f82067b and b96d94c). Opponent = scripted typical, 12 m, pinwheel, random start heading; Evader `controller:=simple`, profile typical; Hunter `controller:=simple` with `--tracker-param max_range:=12.0 far_min_points:=2 far_range:=8.0`. Win rate = referee result (the same `wins` the earlier tables use); 95 % = Wilson.

| Role | Fresh s19-24 | Earlier batches, same config | Pooled |
|---|---|---|---|
| Evader simple typical | **8/12 = 67 % [39, 86]** | 50/72 = 69 % [58, 79] (1209a_ev_s7 9, b_latcap 8, b_trk12 8, c_latcap_s7 10, d_devmerge2 7, e_s13 8 of 12 each) | 58/84 = 69 % [59, 78] |
| Hunter simple, tracker 12 m | **10/12 = 83 % [55, 95]** | 36/36 = 100 % [90, 100] (1209b s1-6, c s10-15, d_devmerge2 s1-6); incl. hu_trk12_s8 (s8-9 at 30 cm, 0/2): 36/38 = 95 % [83, 99] | 46/50 = 92 % [81, 97] |

- **Evader: inside the old band** (the fresh interval contains the 69 % pool). All 4 losses are the known hide-radius class: the hides are 12.7-13.3 m out (s21 (-0.9,-12.7), s23 (0.8,13.3), s24 (-13.3,-0.8) x2) and the scripted Hunter sees us at 12.0 m before the flee waits for 8 m; hit at 80-96 s. Same hide radius won s19 (12.8 m) and s22 (12.7 m), so it is the seed04 class T5 targets, not a new class. No contacts, no stuck, no stationary-minute violation in any of the 12.
- **Hunter: 2 escapes, both the known late-guard class** (s22/30 extracted at 84.3 s, s24/17 at 89.0 s): SEARCH 63-75 s found nothing, GUARD at 75 s, INTERCEPT 80.5 / 81.5 s, REACQUIRE bounces, extracted before the shot finished (s22/30 had SHOOT at 83.9 s). 10/12 equals the old 8 m tracker result (10/12) on a different seed set; the earlier 36/36 looks lucky rather than the true rate. Flags on the 10 wins are the known scripted-Evader artifacts (3x `other_contact` with ScriptedOpponent, 1x `acceptance_gate` as in planner_1209b_hu_trk12); `delivery_passed` true.
- **Verdict:** the Friday config holds at roughly Evader 70 % / Hunter 90 % against the 12 m scripted opponent. No new failure class, so no new TASKS row. C2 (Friday full-stack Event 3 in CoppeliaSim) is covered by 1209a-1209g (about 175 matches, simple controller) and is closed.
- Also this session: `johnny/diagnostics/test_log.py` made import-safe (da99f03 sim/event3, b9249a1 johnny/dev): a ROS-sourced pytest now collects johnny/diagnostics (48 passed, test_event_run_report 8). A conftest `collect_ignore` did not work: the launch_testing plugin imports sibling files itself and only catches `Exception`, argparse's `SystemExit` got through. **Uncommitted:** none.

## 2026-12-09 14:40 - Hunter late-guard escape class: analysis, no lever accepted (desktop Claude, asked by the laptop planner)

**Result: no default-off lever was built or promoted; nothing changed in hunter.py.** Reason below; the only code change is `--processes` in `simulation/match2d/friday_escapes.py` (light-lane worker cap).

1. **The match2d twin cannot rank any lever (saturated).** `friday_escapes.py --bench 100` (seeds 1-100 x friday17/30, pinwheel, random yaw, Hunter 1.0 m/s, 12 m LiDAR), 200 matches per variant, Hunter first move at 67 / 72 / 76 s: default 200/200 at every start time; `ring` (+-5,+-5 search) 195/200 at 67 s (worse) and 200/200 later; `guard_from_s` 60 / 65 / 70 all 200/200. Zero losses leave no paired difference to test, so the p < 0.1 rule cannot be met by anything. The twin hits at 70-82 s; CoppeliaSim hits at 79.6-85.8 s and loses 2/12, so the twin is 3-10 s too generous (what is missing is not the first-move lag alone: 76 s start is still 200/200).
2. **What the 12 CoppeliaSim traces of planner_1209g_hu_s19 say** (sim t, referee elapsed = t - 3.3 s): the scripted Evader parks at the corner hide (r 12.2-13.4 m: (-9.5,-9.5), (9.4,9.5), (9.0,-9.0), (8.6,-8.6), (-9.0,-9.0)), then **flees on its own 60 s timer at sim 73-77 s**, whatever our Hunter does. Our Hunter sits at the origin until ~63-66 s, spirals about 2 m, and **first INTERCEPTs at sim 71.6-81.5 s, in 11/12 runs after the Evader is already running**; it never finds the Evader first. Closest approach after the flee starts: 10 wins at 0.29-0.50 m (the beep needs the gap), s22/30 escape 0.59 m (SHOOT at 83.9 then 84.7 s, shot gap missed, extracted 84.3 s), s24/17 escape 1.83 m (INTERCEPT 81.5, REACQUIRE bounces at 82.3-84.8 s: track lost on the run-in, extracted 89.0 s). So the escapes are margin losses at the end of the run, not a search problem.
3. **Why the two levers named by the planner are unlikely to help:** an earlier GUARD (60/65/70 s) changes nothing in match2d and in CoppeliaSim the Hunter is already waiting at the centre when the Evader arrives (GUARD from 75 s, Evader arrives 80-88 s). A raid toward the hide ring would meet the Evader's own "Hunter closing" trigger and make it run earlier, from where we are not (the twin's `ring` variant, the nearest thing, was the only one to lose matches).
4. **Statistics of a CoppeliaSim A/B:** base escape rate is about 10 % (2/12 here, 2/12 in 1209a at 8 m, 0/36 earlier). A paired 24 + 24 run (seeds 19-24 + 7-12 x 17/30) expects 2-3 escapes in the baseline arm; even 3 -> 0 gives McNemar p about 0.25. Detecting 10 % -> 3 % needs about 100 matches per arm (about 3.5 h per arm on this simulator). Not worth it before the Thursday 20:00 freeze for a lever with no mechanism behind it.
5. **If someone wants to attack the margin** (the real cause): (a) the run-in track loss in s24/17 (REACQUIRE x3 with the Evader 5-9 m out): tracker `far_min_points 2` + 12 m at r > 8 m (`far_range 8.0`) means tracks flicker; (b) a stationary head-on wait at the centre on the known flee diagonal (the hide is seen at 12 m only after it moves, so the diagonal is known by ~76 s) instead of INTERCEPT motion; both need CoppeliaSim-only tests (match2d is saturated). Not started.
- **Uncommitted:** none.

## 2026-12-09 15:05 - Friday match-day runbook (desktop Claude, asked by the laptop planner)

`docs/FRIDAY_RUNBOOK.md`: pre-heat, Events 1-4 start/GO/stop (dashboard card or the hand-typed lines; Event 4 = the J38 line, not on the dashboard), Friday defaults with the file each value comes from, the pending grass-test decisions with their fallbacks (J31, J32, J35, J36, J37, J38), and log locations + `event_run_report.py` commands. `johnny/diagnostics/test_friday_runbook.py` (5 tests, no ROS) fails if a runbook `ros2 launch` argument or script option no longer exists, or if a quoted constant (PERCEPTION_WAIT_S 6, OCCUPIED_WAIT_S 25, prestage 0.8, turn guard 0.2, creep default 0.0, post_localize default false, dashboard Hunter tracker args) differs from the code. Things the runbook surfaces for Johnny: the dashboard race card does NOT pass `lane_filter` (the lane-filter race is hand-typed), the dashboard Evader Max speed defaults to 1.0 (J31 decides 1.5), and J37 has no coded fallback if the post fit fails. **Uncommitted:** none.

## 2026-12-09 15:35 - Dashboard: race Lane filter + Evader max speed defaults (runbook findings 1 and 2; desktop Claude)

`johnny/drive_dashboard/event_runner.py` (+ test_event_runner.py; the page builds its inputs from EVENTS, no page change):
- **Race card:** new setting `lane_filter` (true/false, default **true** = the C5 Friday mode, SHARED_NOTES "Claude C5 worker: Event 2 lane filter in CoppeliaSim", d80d434). true launches `race_car.launch.py course_length_m:=28.96 speed_fraction:=0.5 lane_filter:=true finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4` (the C5 "Friday parameters"; the last is the launch default, passed so the log shows it); false = the old 12-03 command. race_go.py unchanged. Daylight only; J32 is the grass/daylight check.
- **Event 3 Max speed:** default 0 = the role's sim default, which is what CoppeliaSim ran (event_match.py passes no max_speed, so events.launch.py `follower_max_speed` gives the Evader 1.5 = its FLEE cap; `evader_deploy_speed` stays 0 = drive to the hide at 1.0; Hunter 1.0). So the dashboard Evader now sends `max_speed:=1.5` (was 1.0 = 0/12 in sim), Hunter `max_speed:=1`. A number 0.3-1.6 still overrides it (type 1.2 if J31 passes only 1.2). Deploy 1.5 failed in sim (5/10, w55), so deploy was deliberately not raised.
- Runbook + `test_friday_runbook.py` read the new defaults: the by-hand race line must equal what the race card launches, and the Evader/Hunter `max_speed` in the runbook must equal what the dashboard sends. 43 tests pass (drive_dashboard 28 + runbook 7 + event_run_report 8). Finding 4 (Event 4 start pose) left for Johnny. **Uncommitted:** none.

## 2026-12-09 16:00 - Dashboard card "4. Trader (J38 pending)" is startable (desktop Claude, asked by the laptop planner)

`johnny/drive_dashboard/event_runner.py` EVENTS['trader'] (ready=True; the NOT_ON_CAR refusal is gone). Start brings up the J38 stack DISARMED and runs `game_go.py --check --wait 150`; GO = `game_go.py --go`; Stop = SIGINT (reset + disarm) exactly as Event 3; log `~/logs/event_trader.log`. Lines: `car.launch.py surface:=grass safety_creep_mps:=0.10`, `game_car.launch.py start_x:= start_y:= start_yaw:= post_localize:=true beeper_dry_run:=false`, `events_car.launch.py role:=trader controller:=simple`. Settings: start x / y / heading (0, 0, 0; labelled "confirm with Johnny"), LiDAR safety `creep` (default) or `off` (= `car.launch.py ... safety:=false`, the J38 fallback). Label says "J38 pending". **No block-layout setting:** `events_car.launch.py` does not declare `trader_block_layout` (only events.launch.py does), and J38 runs the Trader without known blocks; adding it needs an events_car change, not done. Page: the GO confirmation now reads "EVENT 3/4". Tests: test_event_runner (30; card lines, safety off, bad settings, start/go/stop flow) and `test_friday_runbook.py` (8; each launch line the card sends has an identical line in the runbook, by-hand backup kept; mutated once, fails). **Uncommitted:** none.

## 2026-12-09 16:25 - Trader card: known-blocks layout setting + events_car `trader_block_layout` (desktop Claude, asked by the laptop planner)

`events_car.launch.py` now declares `trader_block_layout` (default '' = none known = today's car behaviour) and passes it on to events.launch.py, which already set the event_runner parameter. The Trader card has a setting "Known blocks layout" (`none` default, `proposal` = config/event4_blocks.json, the only layout); `proposal` adds `trader_block_layout:=proposal` to the Trader line. Runbook section 4: "set it to the organisers' announced layout if it matches one" + the by-hand line + the evidence: every trader2d run behind the Event 4 numbers knew the proposal blocks (trader2d.py defaults `blocks='proposal'`, `tell_trader_blocks=True`): traffic s0-39 38/40 (TRADER_ROADMAP car_creep) and held-out s100-199 99/100 (`fri`, 2026-12-09_event4_localization). **No run measured the blind (no blocks) case on this stack, and none a different layout** (only test_trader2d's own `loop` blind seed-14 check). Tests: test_event_runner (30), test_friday_runbook (9: arg declared + passed through, card choices = event4_blocks.json layouts, card line == runbook line, evidence cited and true in trader2d.py). **Uncommitted:** none.

## 2026-12-09 17:40 — T5 Evader flee_away_deg: CLOSED, default stays off (Claude Code, desktop)

- **What it does** (d776ec0, on sim/event3, default 0 = off):
  - On the first flee route, if the first leg points within `flee_away_deg` of the Hunter's bearing, the Evader first
    drives to a side waypoint 2.5 m out, at the Hunter bearing ±90° or ±135°.
  - The waypoint must pass `inside(p, 0.6)` and be clear of covers; the side with the lower `plan_escape` cost wins.
  - It is held until within 0.5 m or 3 s.
  - Settings: event_node `evader_flee_away_deg`, the events / events_car launch arg, CoppeliaSim env
    `EVENT3_EVADER_FLEE_AWAY_DEG`.
  - Tests: test_evader `EvaderFleeAway` (5) and test_events_launch (1).
- **match2d:**
  - `friday_hunter_twin.py --forced-hide`, 17 and 30 cm: s4 and s13 go from 0/2 to 2/2 at 30, 45 and 60. s7 and s16
    already win 2/2 in the twin and still do.
  - hybrid_bench typical, s5000-5059: base 41/60, away30 45 (0 vs 4, p 0.125), away45 46 (1 vs 6, p 0.125),
    away60 47 (1 vs 7, p 0.070).
- **CoppeliaSim paired** (Evader simple typical, same code, arms differ only in the env; summary
  `simulation/coppeliasim/reports/event3_friday/t5_cop_flee_away_paired.json`):

  | Arm | 17 cm (s1 3 4 7 13 15 16 17) | 30 cm (s4 7 13 16) | Total |
  |---|---|---|---|
  | base | 4/8 (W W L L L W L W) | 0/4 | 4/12 |
  | 60 | 3/8 (s17 lost) | 1/4 (s13 won) | 4/12 |
  | 45 | 4/8 (same as base) | 2/4 (s7, s13 won) | 6/12 |

  - Not significant: 45 against base = 2 better, 0 worse.
  - Seed04 was tagged 3.3-4.7 s after FLEE in every arm.
  - In CoppeliaSim the flee starts with the Hunter closer than in the twin (we leave on "heading at us" at about
    4-6 m), so a 2.5 m side leg at 1.5 m/s has no time to work.
  - Not verified: whether the side leg fired in each CoppeliaSim run (event_node logs the profile before it adds
    flee_away_deg, and there is no FLEE_AWAY log line).
- **Decision (planner 17:25): keep it off.** Not on Friday's path.
- **Only in scratch, not committed:** `C:\Users\johnn\Projects\_scratch\t5_flee_away\` (the bench wrapper scripts
  `cop_arm.sh`, `run_twins.sh` and `run_league.sh`, plus the bench logs).
- **Levers still open for this loss class, not built:**
  - leave on a steady close-in from 12 m;
  - a hide yaw tangential to the boundary.

## 2026-12-09 18:10 — E4N native traffic failures classified; base_node reflex added to the sim harness (Claude Code, desktop)

**Data:**
- origin/james/trader-sim 27fc311:
  - `johnny/test_logs/2026-12-09_e4n_traffic_s20261201_n4` (0/4);
  - `johnny/test_logs/2026-12-09_e4n_traffic_s20261202_n4` (2/4).
- The traces (trace.json) are only on James's desktop, so I worked from result.json: our final_pose at the referee's
  end time against each scripted trader's keyframes. A contact ends the match, so final_pose is ~0.7 s after the
  first contact.
- Tool: `who_hit_final.py` on claude/e4n-creep, in the s20261202 folder. For s20261201, James's who_hit.py (with
  trace) says the same.

| Run | Outcome | Partner at the end (ahead / side, m; its speed) | Class |
|---|---|---|---|
| s01 r1 | prestage, 2 steps, 12.9 s | rival, rear-ended on the shared first leg (James: 0.2-0.6 m ahead, same heading, 0.81 vs our ~1.0 m/s) | **(a)** |
| s01 r2 | prestage, 41 steps, 5.8 s | rival +0.24 ahead / -0.19 side, same heading, 0.81 m/s | **(a)** |
| s01 r4 | prestage, 33 steps, 11.3 s | rival alongside (+0.01 / +0.27), converging at 0.70 m/s, heading -62° vs ours | (a)/(c): side-by-side; the front corridor (±0.17 m) sees it late or not at all |
| s01 r3 | YIELD (UNDOCK), 41 steps, 128.6 s | counter 0.33 m BEHIND us, docking at 0.12 m/s; we are stopped, yielding | **(c)**: the scripted counter never reacts |
| s02 r2 | YIELD (UNDOCK), 7 steps, 131.2 s | counter 0.33 m BEHIND us at 0.12 m/s; same as s01 r3 | **(c)** |
| s02 r3 | prestage, 1 step, 2.4 s | rival started 1.5 m away ON our first leg (-1.06, 1.06); we overtake it at 1.0 vs 0.59 m/s and clip it (-0.22 / -0.38 at the end) | **(a)**, borderline: a 0.38 m centre offset is at the corridor edge |

- **Main cause: (a)**, the sim has no base_node reflex. 3 clear + 1 partial of 6.
  - The car's `robot_hardware.safety.SafetyReflex` stops forward motion for anything in a ±0.17 m corridor ahead of
    the bumper (J7 stopping table + 0.25 s latency + 0.10 m margin; creep 0.10 m/s down to 0.02 m).
  - It would have braked for a slower robot ahead on the first leg.
- **(c) twice:** the scripted counter drives into us from behind while we yield beside the post. The reflex is
  front-only and cannot help.
  - A real counter robot would have its own sensors.
  - Possible (b) follow-up, not a fix now: we yield in the post's approach lane, where an incoming docker must pass.
- **No trader.py change** (b is not the main cause; logic freeze Thu 20:00).

**Done (branch `claude/e4n-creep` off james/trader-sim, c46a971 + 6346644, pushed; NOT run in CoppeliaSim here):**
- `bridge.py`:
  - params `safety_reflex` (default false) and `safety_creep_mps`.
  - Uses the same SafetyReflex class and laser-frame mount as base_node.
  - Clips vx each tick from the published /scan (reverse cap 0.4, stale scan = no forward motion).
  - /drive/status gets `safety_stop` / `clear_ahead`, as on the car.
- Launch and harness options:
  - `sim.launch.py` launch args;
  - `event_match.py --base-safety-creep MPS` (omitted = off, unchanged; result.json `base_safety`);
  - `trader_traffic.py` **on by default at 0.10** (`--no-base-safety` = the old runs);
  - `event4_trader_job.sh` also builds robot_hardware.
- Tests: `test_bridge_reflex.py` (4) checks the mount against base_node's rule, creep passes at dock speed, fast
  requests stop, the reverse cap and stale scans. The build-only dry run of trader_traffic matches.
- **Gap left:** `sim_game_inputs` still sends `blocked_for = 0`. On the car, game_core turns reflex stops into
  blocked_for, and the Trader skips a post after 5 s. So sim deadlocks behind a stopped robot can run longer than on
  the car.

**Next (James, TASKS Open row):**
- Merge `origin/claude/e4n-creep` into james/trader-sim, rebuild with event4_trader_job.sh, then re-run traffic
  seeds 20261201 and 20261202 with n=4.
- Expect the rear-end class to go and the counter-from-behind class to stay.

## 2026-12-09 18:40 - Plan change (Johnny, via the laptop planner): freeze moved to Fri 07:00; Friday-only; strong stereo robot first

- **Code/logic freeze: Fri 2026-12-11 07:00** (was Thu 20:00). Competition Fri 10:00. Johnny may test through the night. Anything not on Friday's launch lines is out (C4 as a stretch task cancelled, 588c2b2).
- **Main opponent: the tall strong robot with the stereo camera** (low front LiDAR + high stereo that sees over blocks = match2d `strong_hybrid`). Rank work by what it changes against this robot.
- **Camera fusion is back in scope (Johnny: "48 % over 10 % is worth the push"), gated on the number:** hybrid_bench.py runs with our cameras ON by default, so the 26-35/60 for typical vs strong_hybrid already includes fusion. The laptop is benching typical vs strong_hybrid tall (1.35 / 1.5 m/s, s5000-5059) cameras on vs off; the result decides the go/no-go (SHARED_NOTES to follow).
- Johnny's Event 4 asks: (2) pass a slower rival instead of creeping behind it (options: a lateral pass lever or a small sampled-arc planner with predicted rivals, NOT the Event 3 Nav2 MPPI); (3) a busy post is skipped and revisited, and **all trades must be done before exiting** (today: the last post ends in `blocked_attempt_not_trade`, and the 3rd perception timeout skips a post for good).

## 2026-12-09 19:10 - Camera fusion vs the strong stereo robot: no gain in match2d -> not on the car Friday (laptop planner)

`hybrid_bench.py --seeds 60 --first-seed 5000 --cell strong_hybrid:1.35:tall --cell strong_hybrid:1.5:tall --setting typical --deploy split`, with and without `--no-cameras` (the bench default is cameras ON, so the 26-35/60 in the 07:55 section already included fusion):

| Opponent (tall) | typical, cameras ON | typical, cameras OFF |
|---|---|---|
| strong_hybrid 1.35 m/s | 27/60 | 28/60 |
| strong_hybrid 1.5 m/s | 30/60 | 28/60 |
| total | 57/120 (48 %) | 56/120 (47 %) |

The HIDE outcome counts are identical (discovered 42/46, minute over 18/14): the stereo robot finds our open hide either way, and seeing it earlier does not change the flee. The old "strong tall 10 -> 48 % with cameras" was the strong_tall profile against the older strong model, a cell the Friday setup does not use (typical beats strong_tall vs strong_hybrid, p <= 0.001). **Decision: camera detector/fusion stays off the car for Friday.** Files: simulation/match2d/results/2026-12-09_strong_hybrid/typical_tall_cameras_{on,off}.txt.

## 2026-12-09 20:15 - Crab (same-phase) steering on the car, default off (laptop planner, Johnny's Event 4 passing ask)

The Pi computes each servo pulse itself (protocol.Control.pulses), so crab needs no firmware change.
- `base_node` param / `car.launch.py` arg **`allow_crab`** (default **false** = linear.y ignored, identical behaviour). With it on, `/cmd_vel` linear.y != 0 in steer mode 4ws steers the axles separately: `DriveModel.axle_angles(v, vy, wz)` (axles at +-L/2: tan front = (vy + wz L/2)/v, tan rear = (vy - wz L/2)/v, each clamped to the 15.84 deg lock). wz = 0 is pure crab: heading constant, travel at most 15.8 deg off it (0.28 m sideways per m forward; a 0.6 m sidestep costs about 2.1 m). Throttle is for the path speed hypot(v, vy); heading hold is skipped while crabbing.
- `Control.steer_channels(s1, s2)` (per-channel values; steer() and stop() clear it). Physical -> channel mapping follows drive_setup `s1_axle` (S1 = physical rear today).
- Odometry: slip angle from the S1/S2 readback (`axle_values_from_pulses`, `DriveModel.slip_angle`), x/y integrate along heading + beta, `/wheel/odometry` twist now carries vy (the EKF already fuses vy). Only with allow_crab.
- Safety reflex: the corridor is checked along the travel direction (points turned by beta, box seen from that side); beta = 0 is the old rule exactly.
- Tests: robot_hardware 43 (5 new: angles, pulse round trip incl. s1_axle, mode hold, crab odometry, reflex direction); drive_dashboard + runbook 39 pass. `johnny/diagnostics/crab_test.py` (--air direction check, drive test with odometry/EKF report). **J40** for Johnny tonight.
- For the passing planner (fuzzy-dahl): command crab as cmd_vel (v, vy, 0) with base_node allow_crab:=true; mixed (v, vy, wz) also works. Not yet in the CoppeliaSim bridge or the Event 4 launch line.

- Claude (laptop T1) checkpoint 2026-12-09 ~18:30 (resume run, asked by the laptop planner). **Merged** origin/sim/event3 into johnny/dev (62b95b6; TASKS / SHARED_NOTES / events_car.launch conflicts kept both sides; test_events_launch 5 pass). **Reviewed crab e213684, no logic bug found:** (1) S1 = physical rear mapping is consistent in base_node (s1, s2 = pr, pf) and axle_values_from_pulses (returns ch2, ch1), round-trip test uses the real drive_setup.json (s1_axle rear); the physical channel direction still needs J40 --air. (2) Reverse crab: v -0.5, vy +0.1 -> wheels -11.3 deg (point right), rolls back-left; odometry dx -0.49, dy +0.098 and twist signs correct; reflex uses the reverse cap (beta 0). (3) allow_crab false: clear_along(0) = the old corridor, odometry beta 0.0, twist vy 0.0; the only difference was the cmd clamp v*max/|v| (1 ulp off max_speed in ~5 % of over-limit commands) -> **fixed: vy == 0 uses the old clamp exactly** (base_node, robot_hardware 43 pass). (4) crab_test.py is safe (asks before arming, disarms in finally, zero cmd while waiting for answers), but **J40 lacked the start step**: added `NO_DASHBOARD=1 start_all.sh` first (without the LiDAR the stale-scan reflex blocks all forward motion and --air would look like a failure; the dashboard holds the Nucleo port). Real-config numbers: 0.6 m/s at 15 deg -> both axles 14.9 deg, values -0.943 / +0.943. **Next:** J40 on the car. **Uncommitted:** none (the planner's untracked lidar_spine/ + hunter_modes files untouched).

## 2026-12-09 21:10 - Event 3 camera gate (LiDAR + camera with confidence), default off (laptop planner, Johnny's design)

Johnny 19:20: fuse LiDAR and cameras with confidence levels. A camera box the LiDAR does not see is false in the open (open grass, people around, bushes far). Trust it more when a cinder block stands in front of it. A still object behind a block top = a robot. (match2d says fusion adds nothing to the Evader vs strong_hybrid (19:10); Johnny chose to build it anyway. It matters most for our Hunter, whose 0.163 m LiDAR cannot see a robot behind an 8 in block.)

New `robot_perception/camera_gate.py` (`CameraGate`, pure Python, 7 tests):
- **LiDAR-confirmed box (high):** nothing is added, the LiDAR track already goes to the event code.
- **Open line of sight, no LiDAR (medium):** dropped (`open_dropped` count).
- **Ray crosses a known block/post before the box (high):** after 2 consistent frames within 0.5 s, track `cam_occluded` at the camera estimate.
- **Still robot behind a block (high, better range):** >= 4 occluded rays over >= 0.3 m of our lens travel whose least-squares crossing misses by < 0.12 m rms and lies within 1 m behind that block -> track `cam_hidden_<n>` there (v = 0). A far tree (parallel bearings) and a walking person (no common crossing) do not pass (tested).
- Tracks are held 1 s and kept >= 0.25 m off the block face, so the Hunter/Evader block filter (0.1 m margin) does not drop them as a block face.

Wiring: `GameCore.camera_gate` / `add_camera` / `pose` (camera tracks joined to the LiDAR tracks before `seen` goes relative; robot_bringup test_game +1). `game_adapter` params `camera_gate` (false), `camera_blocks_file`, `camera_block_layout` ('' = both coin-flip layouts) + the U posts as occluders; it subscribes to /perception/camera_detections and logs `camera gate counts` every 5 s. `game_car.launch.py` args `camera_gate camera_weights camera_block_layout camera_target_height_m (0.30) camera_confidence (0.25)`. With camera_gate:=true it also starts `opponent_detector_node`. The range of a box whose base is hidden comes from its top and the assumed height; the crossing fixes the range of a still robot.

**Missing before it can run:** the YOLO weights (opp4_n640, desktop `_scratch/robot_detect`) exported for the Pi (NCNN) and copied there; ultralytics on the Pi (unchecked, the Pi was offline at 21:00). The detector was never tested in daylight or on a real robot through our own camera. J41 (Thu early morning, daylight) checks speed and false alarms. Not on the dashboard until J41 passes.
## 2026-12-09 20:30 - Trader block risk sweep: blind / wrong layout lose nothing (desktop Claude)

trader2d realcar `fri`, seeds 0-39, traffic on+off, arms a (proposal told) / b (blind) / c (proposal moved 2 m in, rotated 45 deg, Trader told proposal) / d (same, blind): **no difference in any arm** (4 trades + exit 40/40, 0 own contacts, 0 timeouts, p = 1.0); traffic-on `passed` 38/40 vs 37/40 for rot45 (routed contacts 7 vs 10, the dumb traders). Blocks 6-9 m out never touch the Trader's prestage/departure logic. Open: a block beside a post (only the stress `loop` seed 14 shows the blind hit). Runbook section 4: pick `none` when the layout is not proposal/unknown. New: trader2d `event4_blocks('proposal@in2'|'@rot45')` transforms and `TraderConfig.told_blocks`, realcar `--told/--blind` (defaults unchanged); data in johnny/test_logs/2026-12-09_trader2d_block_risk/. No TASKS row: no loss class. Codex C11 NOT launched by me (peer-relayed approval is not Johnny's; see my message).

## 2026-12-09 22:30 - PLAN OF RECORD for Friday + James brief (laptop planner)

**Event:** Fri 2026-12-11, 10:00. **Freeze: Fri 07:00.** Only work the car uses Friday. **Main opponent:** the tall strong robot with a stereo camera (low 12 m / 180 deg LiDAR that blocks stop + high 8 m / 90 deg stereo that sees over them, rear blind = match2d `strong_hybrid`). **Priority (Johnny):** Event 4 Trader tuning > Event 3 evasion.

**Who does what now**
| Who | Work | Where it reports |
|---|---|---|
| functional-hollerith (Johnny's desktop) | Trader: must_complete bench, GO_TO_POST contact split, `TRADER_WAIT_ESTIMATE` (fixed 25 s wait -> wait only if the rival's remaining trade, about 12.5 s, is cheaper than reordering), `TRADER_LAST_POST_RACE` (beat a slow rival into the last post, dock right after one leaves), then the yield-lane lever. All default off until benched. | SHARED_NOTES + TASKS |
| fuzzy-dahl (Johnny's desktop) | Passing planner `pass_planner.py` (sampled arcs: opposite-phase, front-only, crab), fixing the seed-1 post pin + tracker-like noise, then the paired trader2d bench. Codex C11 (strong opponent in CoppeliaSim) waits for Johnny's own OK in that session. | same |
| **James (his desktop, Event 4 native CoppeliaSim)** | TASKS rows in order: FIRST merge `origin/claude/e4n-creep` + re-run E4N traffic 20261201/20261202 n=4; SECOND realistic sim clock (DriveModel throttle floor in the bridge, times vs 3:00); THIRD native runs of every trader2d lever that passes; FOURTH the passing planner natively (crab in the CoppeliaSim plant). | push to james/trader-sim, johnny/test_logs/2026-12-09_e4n_<name>/ |
| Laptop planner | camera gate, crab steering, board, Johnny's tests | - |
| Next free terminal | Hunter-with-camera match2d bench (is the camera worth it?), Evader evasion vs strong_hybrid | TASKS Open |

**Decisions so far (Johnny 2026-12-09)**
- Camera fusion (`camera_gate.py`): LiDAR + camera together = sure. A camera-only box inside LiDAR range with an open line of sight = a false alarm, dropped. **Beyond LiDAR range = medium** (`cam_far`: the Hunter drives toward it and the LiDAR confirms it on the way in). Behind a known block/post = high (`cam_occluded`; a still robot triangulated behind a block = `cam_hidden`). **Two robots seen in the play area = low**: camera tracks are dropped for 1 s and only the LiDAR is used (only one other robot is on the field in Event 3). Boxes outside the 100 x 100 ft area are ignored. Default off; J41 (daylight Thu morning: speed + false alarms) decides; weights in johnny/perception/weights/opp4_n640 (640 and 320 NCNN; desktop 4 fps / 10 fps).
- Crab steering on the car (`allow_crab`, default off; J40 tonight). The steering travel is ALREADY 400 us each side (drive_setup travel_us 400 = full lock). The 15.84 deg lock is the worst of 4 turning-circle fits (15.8-18.1 deg), so the real wheel angle at 400 us may be larger; J40 --air measures it. Passing rule (Johnny): crab only as far as needed (rival's LiDAR width + clearance), keep full forward speed, crab back to the path only once the LiDAR (front 180 deg) has the rival behind our rear axle and the camera (rear) or the track prediction shows the return side clear.
- Docking stays **head-in** (LiDAR U-post fit, the only tested way; there is no camera tag detector). Reverse-in would need a new rear-camera docking path that is untested before the freeze. The weak part of head-in is the blind reverse-out: handled by the yield/undock levers + the rear camera as a later option.
- Known blocks layout: `none` unless the organisers' layout is exactly the proposal (fuzzy-dahl block-risk sweep: blind = no loss, 8374bf2). Tell the planner if a block is announced next to a post.
- Event 3: Evader profile `typical` vs every team (strong stereo included); Hunter simple + 12 m tracker; Evader max speed 1.5 (dashboard).

**James quick start:** `git fetch && git merge origin/johnny/dev` (the plan, the crab code a7eeceb/e213684, the camera gate), read this section + the newest SHARED_NOTES, take the TASKS rows marked James FIRST..FOURTH in order, claim each (In progress) before starting, write results to SHARED_NOTES. Simulator rule on your desktop: one session owns CoppeliaSim, never two matches on one simulator.

## 2026-12-09 evening — J31 done (Friday max speed 1.2), J29 Evader PASS, two car-only bugs fixed

- J31: the 1.2 m/s turn passes (0.19 m, no overshoot); 1.5 failed the turn earlier. **Event 3 Max speed = 1.2.**
- J29: dashboard Evader READY in 3 s, drove 13 m to its hide, parked 0.21 m from it. Details:
  `johnny/test_logs/2026-12-09_j31turn_j29_evader/README.md`.
- **Fixed `johnny/drive_dashboard/event_runner.py`:** the Event 3 card could never start on the car (only the first
  background launch got the sourced workspace). Anyone who builds a bash line from ROS_SETUP: it now ends in `; `.
- **Fixed `game_go.py`, `race_go.py`, `goal_test.py`:** Ctrl+C / dashboard Stop did not reach the disarm call
  (rclpy's SIGINT handler kills the context first). New drive scripts: init with
  `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` and disarm in `finally`.
- **LiDAR sees the grass ~2.5-2.8 m ahead** wherever the car is (clear_ahead and a phantom Hunter for the Evader;
  the J36 near clutter). Check the LiDAR mount is level (phone level on its top) before J30.

## 2026-12-09 19:45 — J30 Hunter FAIL on grass: ground clutter + no target stickiness (car, Claude Code)

- Hunter (simple, 12 m tracker, max 1.2) sat its 60 s correctly, then **changed goal 336 times in 63 s** chasing a ring
  of static false tracks 3-7 m out (15-20 with nobody in the field; LiDAR is level), 30 m zig-zag, 0 shots.
- Same clutter at J36 (car still) and as the J29 Evader's phantom "Hunter" 2.7 m ahead. Not in CoppeliaSim (flat ground).
- Two HIGH Open rows in TASKS for Friday: **Hunter target stickiness** (`hunter.py`) and **Tracker ground-clutter
  filter** (`robot_perception`). The 8 m reach fallback does not fix it. Logs: `johnny/test_logs/2026-12-09_j30_hunter_ground_clutter/`.
- The Stop fix (SIGINT, a236ed4) worked on the car: game reset + `disarm: (True, 'Disarmed')`.
- Note for the plan of record: it says Evader max speed 1.5, but J31 shows 1.5 fails the turn; Friday = **1.2**.

## 2026-12-09 19:50 — J35 dock speed on grass: breakaway ~21 % throttle; Friday TRADER_MIN_REQUEST=0.30 (car, Claude Code)

- 15 % (0.08 m/s request) and 17.4 % (0.25) stall on grass; 20.8 % (0.30) moves by itself at ~0.15 m/s.
- **The planned fallback `TRADER_MIN_REQUEST=0.25` would stall the Trader while docking: use 0.30** in the Friday
  Event 4 launch. Or raise drive_setup `min_moving_throttle` to ~0.21 (all slow moves, Event 2 tiles too: decide).
- Logs: `johnny/test_logs/2026-12-09_j35_dock_speed/`.

## 2026-12-09 20:15 — J40 crab on the car: wheels/displacement PASS, open-loop heading FAIL (car, Claude Code)

- allow_crab works: all four wheels same way (air), sideways displacement matches (1.0 m/s: 19 in measured, 0.53 m
  wheel odom, 0.54 m expected). Wheel odometry vy is good.
- **Open-loop crab turns the car left 3.5-44 deg** over ~4 m (EKF, confirmed by Johnny on the 44 deg run).
  **Passing planner (James / fuzzy-dahl): close the heading loop during crab** (wz from EKF yaw error); do not crab open-loop.
- IMU/EKF heading verified on the car tonight (3 m goal re-run: -9 deg end heading matched by eye).
- `crab_test.py`: same SIGINT/disarm fix as game_go (rclpy.init(signal_handler_options=SignalHandlerOptions.NO)).
- `ros2 bag record` on the Pi ignores SIGINT from a non-tty setsid launch: stop it with SIGTERM (and never `pkill -f` a
  pattern that is also in your own ssh command line).

## 2026-12-09 19:45 — Trader must_complete + OCCUPIED_WAIT_S 0 / 8 / 25 (trader2d, Claude Code, desktop)

**Setup:**
- realcar mode `fri` = the Friday Event 4 stack: car_creep 0.10 + blocked_for + PostLocalizer turn guard 0.2.
- `--traffic` (scripted rival + counter), proposal blocks, seeds 0-39 + 100-139 (80), paired.
- simq 1209-174216.
- Bench scripts and per-run JSON: `C:\Users\johnn\Projects\_scratch\t2d_yield\out\must_complete.json`.

| OCCUPIED_WAIT_S | must_complete | 4 trades | passed | timeouts | other | runs with any contact | median time |
|---|---|---|---|---|---|---|---|
| 0 | off / on | 51/80 | 13 | 22 | 7 out of bounds | 73 | 276 s |
| 8 | off / on | 75/80 | 71 | 5 | - | 35 | 264 s |
| **25 (today)** | off / on | **80/80** | **78** | **0** | - | 35 | **201 s** |

- **Keep 25 s.** Shorter fixed waits lose trades and time out. This is the line-68 effect: skipping ahead puts us at
  the post the rival goes to next, and the two keep meeting.
  - At 0 s the Trader reorders on every busy flag: 22 heats time out at 450 s and 7 leave the field.
  - B (wait_estimate) is the smarter version: give up only when waiting costs more than reordering. Bench running.
- **must_complete never fired**: identical rows on and off, because no heat ended in ATTEMPTED or a perception
  skip.
  - The mode is ready (TRADER_MUST_COMPLETE=1, default off; 4 tests).
  - Johnny withdrew the rule (planner 19:25), so it stays off. Code lands with B/C/D, default off.
- Trader time: the scripted rival / E4N counter needs ~12.5 s per trade (staging -> 0.81 m in at 0.12 m/s = 6.7 s,
  beep 1.5 s, out at 0.25 m/s = 3.2 s, ~1 s pivot). B uses this as OTHER_TRADE_S.

## 2026-12-09 20:15 — B wait_estimate FAILS: keep the fixed 25 s wait (trader2d, Claude Code, desktop)

**What it does** (TRADER_WAIT_ESTIMATE=1 / kwarg wait_estimate, default off; 5 tests): wait for a busy post only
while the expected wait is below the extra cost of reordering. Never past occupied_wait_s.
- Expected wait:
  - a robot in the lane: OTHER_TRADE_S 12.5 minus its time there;
  - one approaching: its distance to the opening / its speed + 12.5;
  - plus RESUME_CLEAR_S.
- Reorder cost: plan_posts' travel model, this post moved to the end against done now.

Same setup as 19:45 (fri, traffic, s0-39 + s100-139, paired); simq 1209-180520.

| Arm | 4 trades | passed | timeouts | out of bounds | runs with contact | median time |
|---|---|---|---|---|---|---|
| fixed 25 s (today) | **80/80** | **78** | **0** | 0 | 35 | **201 s** |
| fixed 8 s | 75 | 71 | 5 | 0 | 35 | 264 s |
| fixed 0 s | 51 | 13 | 22 | 7 | 73 | 276 s |
| estimate, cap 25 s | 62 | 43 | 13 | 5 | 77 | 278 s |
| estimate, cap 8 s | 60 | 42 | 15 | 5 | 77 | 282 s |

- **Why it fails:** the travel-only reorder cost is a few seconds, so the estimate gives up almost at once and the
  Trader behaves like the 0 s wait. The model leaves out the real cost of reordering: the rival leaves our post for
  the post we skip to (line-68 comment), and we meet it again.
- **Johnny's "25 s is too long":** in this traffic the 25 s rarely runs out. The median heat is 201 s with 4/4
  trades; shorter waits lose trades and time out.
- If a shorter wait is still wanted, the only safe version adds a "meet it again" penalty of about one rival trade
  to the reorder cost, which ends up close to the fixed wait. Not built, planner's call.
- **Recommendation: keep OCCUPIED_WAIT_S 25 s; leave wait_estimate off.** The code lands default off with C/D.

## 2026-12-09 20:40 — GO_TO_POST 'struck' contacts split by cause (Trader overtake baseline, Claude Code, desktop)

Source: trader2d `fri` baseline (traffic, s0-39 + s100-139). The 25 GO_TO_POST/prestage 'struck' contacts (24 runs),
each classified by its first-contact geometry. Seed lists and per-contact geometry:
`simulation/trader2d/seed_lists/goto_struck_fri_2026-12-09.json`. Re-run one with
`realcar.run_one((seed, 'fri', 'proposal', True))`.

| Class | Contacts | Seeds |
|---|---|---|
| (1) we drive into a slower or stopped rival ahead | **0** | - |
| (2) the rival drives into us | 5 | 6, 27 (side by side off the start, both ~1 m/s); 102, 118, 139 (touching at the start, both still) |
| (3) crossing / head-on | **20** | 1, 3, 8, 11, 14, 15, 24, 25, 33, 34, 102, 104, 107, 113, 115, 124, 127, 134, 135, 138 |

- **Class 3 is all one case:** the counter, at 108-116 s, coming the other way (headings 177-180 deg apart), both
  ~0.55 m/s, passing 0.23-0.28 m off centre. A head-on pass that is not wide enough, on the run to the next
  prestage.
- **No contact in this baseline needs an overtake.** For Johnny's overtake planner (Q2) these seeds are the "do no
  harm" check, not the gain. A planner that also widens head-on passes would remove 20 of the 25.
  - Note: scripted rivals never react, so in a real match the other robot also steers away. These counts overstate
    class 3.
- Class 2 at the start (t < 4 s) is the start layout. Not a driving fix.

## 2026-12-09 21:05 — C last_post_race: never fires; D wait_clear 3.0 m: PASSES (trader2d, Claude Code, desktop)

All four Trader levers are now on sim/event3, **default OFF** (trader.py + 4 test files; 347 tests pass):
`must_complete` (TRADER_MUST_COMPLETE), `wait_estimate` (TRADER_WAIT_ESTIMATE), `last_post_race`
(TRADER_LAST_POST_RACE) and `wait_clear_m` (TRADER_WAIT_CLEAR=<m>). Same setup as 19:45 (fri, traffic,
s0-39 + s100-139, paired).

**C last_post_race** (race a slower robot for the last post when we reach staging ≥3 s ahead of it): identical to the
baseline on every seed. In this traffic the last post is never contested when we arrive, so there are no extra
contacts to split into "a reacting rival would avoid it" or not. Leave it off; a real test needs a scenario
where the rival heads for our last post.

**D wait_clear_m** (yield-lane class). While a robot is in our post's pocket or lane, do not wait within X m of
staging (that is its way out); wait at hold_pose (HOLD_OUT_M) instead. simq 1209-200937.

| Arm | 4 trades | passed | timeouts | runs struck | struck in YIELD | struck in GO_TO_POST | median time |
|---|---|---|---|---|---|---|---|
| fri (today) | 80/80 | 78 | 0 | 35 | 22 | 25 | 201.0 s |
| **wait_clear 3.0 m** | **80/80** | **80** | **0** | **16** | **2** | 15 | **200.8 s** |
| wait_clear 4.0 m | 80/80 | 78 | 0 | 28 | 4 | 25 | 201.2 s |

- **3.0 m:** 24 runs lose all struck contacts and 5 gain one (19, 30, 31, 117, 125); paired sign test p = 0.0006.
- No run loses a trade or a pass. Mean time +0.1 s.
- 4.0 m is worse: the hold point is farther out, and 2 runs (29, 32) drop a pass.
- **Proposal: TRADER_WAIT_CLEAR=3.0 for Friday.** Meets the bar (fewer contacts, no fewer trades, no timeouts,
  p < 0.1). The planner and Johnny decide; default stays off.
- Car check: J row (car test of wait_clear) in TASKS.
- Caveat: the scripted rivals never react. On the car, the rival's reversing exit is what this lever protects
  against (E4N s20261201 r3 / s20261202 r2 were this case).

## 2026-12-09 - Codex handoff (C11 claim)

In progress on sim/event3. Next implement the hybrid opponent and measure Friday settings in both roles. Uncommitted at claim: board and handoff, plus unrelated shared-folder work.

## 2026-12-09 22:10 — Ground clutter: tracker filter built (default OFF); target stickiness does not help (Claude Code, laptop T2)

**Code (9bfdd23, johnny/dev; desktop: cherry-pick to sim/event3, it touches hunter.py):**
- `robot_perception/tracking.py` `ClutterFilter`. Ground returns come as chains of separate blobs; a robot stands
  alone. Tracks in a chain of 3 or more objects (steps of at most 1.3 m) are hidden and their place is marked for 3 s.
  Away from marks (3 m) a track shows at once; near them it shows after 1 s in the clear, then stays shown for 15 s
  inside clutter, also under a new id. Track fields are unchanged; predicted_obstacles is not filtered.
- Switches: tracker_node `clutter_filter`, game_car `tracker_clutter_filter`, dashboard "Hunter ground-clutter filter".
- `hunter.py` `target_hold_s` / `jump_hold_s` / `cut_min_speed`: all default to today's behaviour.
- The desktop WIP filter (6f3a208) was not used: its background rule hides an Evader that is parked in view while the
  background is learned, until it moves 0.3 m.

**J36 replay (real grass, car still; `replay_clutter.py`):** 5-90 s, nobody in the field: 11.8 -> 0 false tracks per
scan. Person at 3.6-9.2 m: 324 of 366 scans with a track kept. The misses are the first second or so after they leave
the 10 m clutter arc. The filter was tuned on this same recording.

**match2d with simulated clutter** (`simulation/match2d/clutter_bench.py`, 12 blobs 3-7 m ahead, pinwheel field, 12 m
LiDAR, opponents v10 + ours + diff, Hunter wins out of 60, paired):

| Clutter | Seeds | today | filter (keep 15 s) | p |
|---|---|---|---|---|
| none | 5000-5019 | 43 | 43 (same result in every match) | - |
| rides with the car | 5000-5019 (used for tuning) | 16 | 19 | 0.71 |
| rides with the car | 6000-6019 | 8 | 14 | 0.24 |
| fixed on the field | 6000-6019 | 4 | 11 | 0.09 |

- The bench reproduces J30: 3.7 goal changes/s today. With the filter 1.7-2.9/s, false tracks 12-16 -> 0.6-2.1 per scan.
- **The filter does not solve it.** 44 vs 28 of 180 is better but not proven, and far below clean ground (43 of 60).
  Robots that first appear inside the clutter are still hidden at first.
- The clutter shape is a guess from one J30 snapshot. Nobody has recorded a scan with the car driving on this grass.
- Target holding without the filter: 12 vs 16 of 60; with the goal-jump and cut-off settings 2 vs 16 (p 0.001). Keep off.
- The (0,0) goals in J30 are `cut_off`: noise gives a phantom a velocity, and the entry to its safe zone is the origin.

**Recommendation:** J36 (c) with the filter on (disarmed), then J30 with it on and a /scan bag. Turn it on for Friday only
if both pass. Raw numbers: `johnny/test_logs/2026-12-09_j30_hunter_ground_clutter/` (clutter_bench_s6000.txt,
j36_filter_replay.txt). Tests: perception tracking + camera gate, robot_bringup, robot_navigation (352) and match2d (24)
pass. `test_event3_every_background_program_gets_the_workspace` (dashboard) fails on the Windows laptop, before this
change too.

- Claude (laptop T2) checkpoint 2026-12-09 ~22:10. **Done:** the two J30 rows as above (9bfdd23), origin/sim/event3 merged (922459a). **Edited:** hunter.py (new settings, defaults = today). **Next:** SIM REQUEST hu_clutter_cf; J36 (c) + J30 re-run; with the driving /scan bag, re-tune ClutterFilter on real data. **Uncommitted:** none of mine (lidar_spine/ and hunter_modes* are not mine).

## 2026-12-09 22:40 - hu_clutter_cf: Hunter with the clutter filter ON in CoppeliaSim (desktop Claude, laptop T2 request)

`laptop_1209_hu_cf` (simq 1209-221217, Hunter simple, 17 and 30 cm, seeds 1-6, tracker max_range 12, far_min_points 2, field_half_m 15.24, clutter_filter:=true, code = sim/event3 with cherry-pick 9bfdd23): **12/12 Hunter wins, but only 9/12 by a hit** (3 by the stationary-minute rule: seed 1 opp17, seed 3 opp17 and opp30; the filter-off baseline planner_1209b_hu_trk12 was 12/12 `hunter_wins_hit`). So the stated bar "hits >= 11/12" is NOT met (9/12); wins are 12/12.
No real robot was lost as a total (no `evader_wins_*`), 4 runs carry the other_contact flag after the hit (baseline 5/12). Seeds 1 and 3 are the ones to look at: the Hunter did not hit and the Evader eventually moved inside the stationary minute, i.e. the Hunter spent the minute without closing: possible track dropped as clutter near a block (CoppeliaSim's tracker does not know the blocks). Raw per-run lines: `simq.py log 1209-221217-claude-laptop-hu_clutter_cf`; no summary json was written to reports/. Not reproduced with the filter off on the same seeds (planner_1209b may differ in seeds); a clutter_filter:=false rerun of seeds 1 and 3 would settle it.

## 2026-12-09 22:52 — hu_clutter_cf 9/12: the clutter filter is probably not the cause (Claude Code, laptop T2)

Three of the 12 CoppeliaSim runs with the filter on ended by the stationary-minute rule instead of a hit.

**match2d copy of that batch** (`simulation/match2d/clutter_twin.py`: same hides, start headings and tracker settings, no
clutter), filter off and on:

| Cases | Hits, off | Hits, on | Same result and end time | Scans where the filter hid the Evader |
|---|---|---|---|---|
| the 12 CoppeliaSim cases | 12 | 12 | 12/12 | 0 of 768 |
| seeds 1-60, 17 and 30 cm | 120 | 120 | 120/120 | 0 of 7477 |

**The verdict should not depend on our Hunter.** By the code, the scripted Evader leaves its hide early only when it also
reports a discovery, and a reported discovery cancels the rule. No earlier Hunter batch in reports/event3_friday ended this way.

**A harness fault that gives this verdict:** the bridge drops the referee authority after 0.3 s (wall time) without a
referee message (`bridge_math.referee_state`). `opponent.lua` then restarts the scripted Evader at its start point, and
FridayReferee calls that a move in the stationary minute. I fed such a jump to FridayReferee and got this verdict.
Two light jobs and Codex were running next to the batch.

**Not proven:** the traces are on the desktop. `check_hu_cf.py` (2026-12-09_j30_hunter_ground_clutter) reads them and
prints RESET if the Evader was restarted; the TASKS row has the command and a re-run of seeds 1-3 with the filter on and off.
Until then the formal result stays 9/12 hits, below the bar of 11.

- If RESET shows: for whoever owns opponent.lua (Codex, C11 in progress), hold the Evader in place on an authority gap
  instead of restarting it. C11 runs can be hit by the same fault. I did not edit the file.
- The filter stays OFF by default. J36 (c), then J30 on grass still decide Friday.

- Claude (laptop T2) checkpoint 2026-12-09 ~22:52. **Done:** merged origin/sim/event3 (e5b3943), clutter_twin.py, check_hu_cf.py, the analysis above. **Edited:** no car code (hunter.py / evader.py / event_node.py untouched). **Next:** desktop runs the TASKS row; J36 (c) + J30 on grass; re-tune ClutterFilter on the driving /scan bag. **Uncommitted:** none of mine (lidar_spine/ and hunter_modes* are not mine).

## 2026-12-09 23:00 — Evader discover_range 11.5: no gain, stays 8 m (Claude Code, laptop T2)

Last open part of the "Evader typical vs the 12 m opponent" row. The planner's 2026-12-08 bench ran at 1.0 m/s by mistake; this one
uses the car's speeds (FLEE 1.5 m/s, the rest 1.0) and today's typical profile. match2d, seeds 5000-5119, paired:

| Opponent | 8 m (today) | 11.5 m | only 8 m wins / only 11.5 m wins | p |
|---|---|---|---|---|
| typical, short | 87/120 | 91/120 | 8 / 12 | 0.50 |
| typical, tall | 88/120 | 89/120 | 9 / 10 | 1.00 |

With 11.5 m one match at each height is lost by moving in the stationary minute; with 8 m none. Row closed, no code change.
`cd simulation/match2d; python hybrid_bench.py --seeds 120 --first-seed 5000 --processes 7 --cell typical --cell typical::tall --setting typical --setting "dr115=typical:discover_range=11.5" --deploy split`

- Claude (laptop T2) checkpoint 2026-12-09 ~23:00 (supersedes 22:52). **Done:** hu_clutter_cf analysis (8d3aefe), discover_range row closed. **Edited:** no car code. **Next:** desktop runs check_hu_cf.py and the seeds 1-3 re-run (TASKS row); J36 (c) + J30 on grass. No other laptop T1/T2 row can move without those. **Uncommitted:** none of mine.

## 2026-12-09 23:10 - hu_clutter_cf paired check: filter off on seeds 1 and 3 (desktop Claude)

Same tracker params, `clutter_filter:=false`, seeds 1-3 x 17/30 cm (simq 1209-224621): **seed 1 opp17, seed 1 opp30, seed 3 opp17 = hunter_wins_hit at ~92 s; seed 3 opp30 = evader_wins_extracted**; with the filter ON the same seeds ended at 25-26 s as hunter_wins_rule_evader_moved_in_stationary_minute (seed 1 opp30 a hit). Tracker traces (johnny/test_logs/2026-12-09_hu_clutter_cf/): the first long gap in the track of the Evader begins at 16-18 s with the Evader **7.5-8.6 m from the nearest block**, and tracked fraction is similar in both arms (0.17-0.26 vs 0.08-0.56, the Evader hides): **no sign that the filter drops a robot beside a block**. The earlier finish with the filter on is the Hunter approaching differently so the scripted Evader moves inside its stationary minute (a rule win); with it off the same seeds took the full ~90 s and one lost. Caveat: n=4 paired runs, chaotic divergence, so this shows no harm, not a gain. Raw per-run lines are in the README folder.

## 2026-12-09 23:35 - Is the camera worth it for our Hunter? (match2d, desktop Claude)

200 paired seeds (9000-9199), LiDAR 12 m, pinwheel blocks, our Evader logic (typical profile), **tall** Evader (shows over the cover) arm added: cameras off 91/200 wins, cam12 91/200, cam8 91/200: 0 gained, 0 lost, p = 1.0 (typical Evader the same: 91 / 91 / 86 of 190). **No camera track is ever added in any of the 600 runs** (gate counts: lidar 1003, open_dropped 1113, occluded 46, hidden 0): at 1 Hz per camera, 12 m, 20 % misses, the Hunter rarely keeps an Evader hiding behind a block in view long enough for CameraGate's confirmation. So the pass bar (p < 0.05 better) is not met: **no camera_gate:=true for the Friday Hunter on this evidence** (it is also harmless in the sim). Not run: the scripted strong_hybrid Evader (match2d has strong_hybrid only as an opponent Hunter; the 'tall' arm is our Evader with evader_tall). Code: cherry-picked hollerith's 9c9575a (MatchConfig.hunter_cameras, default off); bench + results in johnny/test_logs/2026-12-09_hunter_cam/.

## 2026-12-10 02:00 — Friday dock fix: (c) grass throttle floor 0.21 wins; (a) creep 0.30 is out; heat time is the cost (trader2d, desktop Claude)

**Problem (found 00:10):** TRADER_MIN_REQUEST=0.30 with car.launch `safety_creep_mps:=0.10` stops every dock 0.13-0.16 m
short of the 0.03-0.07 m beep window. base_node's reflex creeps only requests <= creep_mps (robot_hardware/safety.py:95);
MIN_REQUEST lifts the 0.08 dock request to 0.30. trader2d `fri` + 0.30: stuck in DOCK until the timeout, 0 trades.

**Options benched.** trader2d realcar `fri` + wait_clear 3.0 (the Friday default), fri traffic s0-39 + s100-139, plus no
traffic on s200-239; simq 1209-224043.
- **(a):** creep 0.30 + MIN_REQUEST 0.30.
- **(c):** no MIN_REQUEST and a grass throttle floor. The dock asks 0.08, the reflex creeps it, and the car moves at the
  floor speed. Floor speeds tested: J35 measured ~0.15 m/s at 20.8 %; 0.216 = the old sim model; 0.30 = a fast-surface
  worst case.
- `_pb1` = predictive beep (default off, not landed).
- Stop gap = the closest back-wall gap during the beep.

Traffic, 80 runs per arm:

| Arm | Dock stop gap: median / min | Docks < 0.035 m (of ~320) | 4 trades (end) | 4 trades by 180 s | Struck runs | Median time |
|---|---|---|---|---|---|---|
| (a) creep 0.30 | 0.028 / 0.018 | 245 | 79 | 78 | 58 | 186 s |
| **(c) floor 0.15 m/s (0.21 on grass, J35)** | **0.054 / 0.049** | **0** | **80** | **0** (3/run) | **11** | 222 s |
| (c) floor 0.216 | 0.043 / 0.035 | 0 | 80 | 36 | 30 | 200 s |
| (c) floor 0.30 | 0.028 / 0.018 | 236 | 78 | 77 | 60 | 187 s |
| (c) floor 0.30 + predictive beep 0.01 s | 0.058 / 0.027 | 11 (39 > 0.07) | 78 | 78 | 65 | 186 s |

No traffic: every (c) arm and (a) got 4/4 trades by 180 s in all 40 runs. Stop gaps were the same as with traffic:
- (a) 0.028 / 0.019 (123 of 160 docks < 0.035 m);
- floor 0.15: 0.053 / 0.049 (0);
- floor 0.216: 0.042 / 0.035 (0).

**Conclusions:**
- **(a) is out.** Most docks end at ~2-3 cm, James's contact case. Its creep also lets 0.30 requests through to 0.00 m from
  rivals.
- **(c) with 0.21 on grass (87253bc, already live) is right for the dock:** every beep at 0.049-0.07 m, no contacts.
- **The cost is time, and it is the car's, not (c)'s:**
  - J35 shows the real car makes ~0.15 m/s at the 20.8 % floor whatever the request (0.30 under MIN_REQUEST too).
  - With traffic waits, the 4th trade then lands after 180 s in this model (3 trades by 180 s in 80/80).
  - Faster slow-moves (floor 0.216 or more) get the 4th trade sooner, but the beep gaps shrink: at 0.30 they need the
    predictive beep, and that bench still leaves 4 docks < 0.03 m.
  - Hold 0.21 for the dock; the heat time is a separate question for the planner (e.g. a DOCK-only floor of 0.21 with
    faster non-dock slow moves).
- The bench measures the beep gap from the true pose. The real tag noise is not modelled.
- Car check: J45 (TASKS).

## 2026-12-10 04:30 - Crab dodge v5 wired on the car (default off; Friday line ON), J42b written (desktop Claude)

Johnny 04:00 / 04:15: the Friday Trader crab-dodges (1) a slower robot ahead going our way and (2) an oncoming robot; the
car holds its heading in crab on grass. The launch-arg default stays false: it is the kill switch.

**Path to the base:**
- goal_follower (`crab_dodge` param) runs `pass_planner.CrabDodge`:
  - settings `FRIDAY_V5`, the same dict as trader2d `fri_pass_v5` (a test keeps the two in step);
  - inputs: `/perception/tracks` within 6 m, dropped when older than 0.5 s; size floor 0.45 x 0.30 m, because the LiDAR
    sees one side only.
- `cmd_vel` gains `linear.y`. event_runner's `allow_crab_nav` lets `linear.y` through, at most the 15.84 deg lock.
  Before this change it dropped every nav command with `linear.y` != 0.
- base_node `allow_crab:=true` with crab_hold (2.0 / 0.6) keeps the heading.

**Gates:**
- Same as trader2d: v5 strict trigger, crab only, never before 20 s, 3.5 m from post openings, open ground 0.35 m, end
  clear 0.25 m, latch 5 s after a reflex stop or 1.5 s of no progress.
- Stricter than trader2d: never within 3.5 m of ANY staging point (the car does not know the next one) or 0.75 m of any
  docking lane.
- The 20 s clock starts at the heat's first goal and resets after 10 s without goals.

**Launch:**
- `events_car.launch.py role:=trader trader_crab_dodge:=true`, threaded through events -> nav2_initial (goal_follower
  `crab_dodge`) and event_runner (`allow_crab_nav`). Trader + `controller:=simple` only; with mppi it raises.
- Dashboard Trader card: setting "Crab dodge", default `on` (adds `allow_crab:=true` + `trader_crab_dodge:=true`); `off` =
  kill switch.
- FRIDAY_RUNBOOK section 4: by-hand lines and a paragraph. test_friday_runbook checks card = runbook.

**Checks:**
- Tests: pytest test_pass_planner (+6 CrabDodge), test_events_launch (+2), test_goal_follower 32, test_friday_runbook
  (+1), test_trader2d sync: all pass.
- Headless launch (WSL, simq 1210-034917, no car):
  - `:=true`: goal_follower crab_dodge True, event_runner allow_crab_nav True, tracks subscribed;
  - default: all three off;
  - no tracebacks.
- Not yet: a native or trader2d run of the car glue itself. trader2d runs the planner through realcar's own glue,
  which is the same logic.

**Gate values:** a do-no-harm verdict on 1210-032213 (relaxed 0.35 / 0.25 m vs v4 gates) comes from
functional-hollerith. If it says v4 gates, change `FRIDAY_V5` open_ground_m / end_clear_m (one line; the trader2d sync test
will then flag realcar `_V5`).

**Car check:** J42b in NEXT_TESTS (overtake a slow walker, an oncoming walker, and a standing walker that must not be
dodged; ~15 min).

## 2026-12-09 23:55 - Hunter cameras rerun with camera_gate confirm_s 2.5 s (desktop Claude)

After the laptop's fix (42390b3: a 1 Hz detector can never confirm inside 0.5 s) the gate now adds tracks: cam12, 200 paired seeds 9000-9199, tall and typical Evader: **93/200 vs 91/200 off, gained 2, lost 0, p = 0.50 (both)**. Gate counts (tall): lidar 1007, open_dropped 879, occluded 42, far 237, hidden 0, two_robots 0; 63 ticks added a camera track, in only 7 of 200 runs (typical: 54 ticks, 6 runs). So the camera finally does something, but in 3 % of matches, and 2 extra wins is far from p < 0.05: **camera stays off for the Friday Hunter** (planner's rule). Files only from johnny/dev (camera_gate.py + test), data in johnny/test_logs/2026-12-09_hunter_cam/.

## 2026-12-10 03:45 - Desktop Claude checkpoint: crab v5 bench, Evader vs strong_hybrid, J40c, Codex C11

**Crab dodge v5** (Johnny's scope: full-lock crab only for (1) a slower robot ahead going the same way, (2) an oncoming robot): `pass_planner.py` PassConfig `strict_trigger` (same-direction closing > 0.15 m/s or oncoming time-to-contact < 4 s, inside a 0.8 m path corridor; stationary robots excluded), `min_start_t` 20 s, `no_go_post_m` 3.5 m from every post opening AND staging point, 1.2 m rival gap, `hold_in_base` (planner sends wz = 0, the plant's `RealCarConfig.crab_hold = (kp 2, cap 0.6 rad/s)` = base_node crab_hold 0d6a6ad), v4 rejoin / hold / latch rules kept, **relaxed gates for v5: open_ground_m 0.35 and end_clear_m 0.25** (with the v4 0.8 / 0.5 the planner never started on the head-on seeds: they happen at y of about 9.6 with a block 0.6 m off the path). Bench: **simq 1210-032213-claude-pf2-pass_v5_bench**, trader2d `fri` + traffic, TRADER_WAIT_CLEAR=3.0 in every arm, seeds 0-39 + 100-139, arms off / v5 (hold, no drift) / v5d (hold + J40 drift 5-20 deg per 4 m) / v5dn (drift, no hold); output johnny/test_logs/2026-12-09_pass_planner/summary_v5.txt (+ results_v5.json), reported as ALL / GAIN SET (head-on seed list, simulation/trader2d/seed_lists/goto_struck_fri_2026-12-09.json) / DO-NO-HARM. Pass = fewer contacts, no trade lost, no time cost. **Not finished at this checkpoint.** Spot check of 12 seeds: with wait_clear on the baseline is already clean on most gain seeds (routed contacts only on seeds 11 and 9). Earlier v4 (crab-first, drift-free, 0-39): routed 7 -> 1 but 3 timeouts and +20 s; with drift 30/40, so the planner stays OFF unless v5 clears the bar. Planner OFF for Friday, J42 cancelled.
**J40c** (johnny/dev bc9ff35): `car.launch.py` args `crab_hold_kp` / `crab_hold_max` (defaults 2.0 / 0.6 = base_node) + the KP 1 / 2 / 3 x 1.0 / 1.2 m/s tuning sheet in TASKS.
**Evader vs strong_hybrid tall** (hybrid_bench, s5000-5059 and fresh s6000-6059, split deploy 1.5 FLEE): today's typical profile wins 27/60 (1.35 m/s) and 30/60 (1.5) on s5000, 35/60 and 37/60 on s6000. Levers (a)/(b) as camera-cone exposure in the escape planner (`hunter_cam_range_m` 8 / 10, `hunter_cam_fov_deg` 90 / 120, default off, evader.py): **identical results in every cell, 0/0 pairs, p = 1.0** (the loss is "discovered in HIDE, then hit": the flee plan is not what decides it). Profile comparison on s6000: **typical beats strong_short (24 vs 9, p = 0.014; 23 vs 6, p = 0.002) and strong_tall at 1.5 m/s (22 vs 9, p = 0.029; at 1.35 19 vs 13, p = 0.38)**, i.e. against this robot the open-hide typical profile is still the best of the three dashboard profiles. Lever (c) (late juke) not built; (d) skipped (crab not an Evader tool). Files: johnny/test_logs/2026-12-09_evader_vs_strong/.
**Hunter cameras:** +2/-0 (p 0.5) after the confirm_s fix: camera stays off. **Clutter filter:** safe to enable per the paired runs (SHARED_NOTES 23:10). **Codex C11:** ended out of credits, nothing committed; left unowned (not Friday work).

## 2026-12-10 04:00 - Strategy change (Johnny): crab dodge ON for the Friday Trader (laptop planner)
- Johnny (before his usage ran out, confirmed 04:00): the Trader uses the crab dodge on Friday, because the sims favour it when passing a slower robot going our way and when avoiding a head-on with an oncoming robot. Scope = pass_planner v5 (6a8d75e): full-lock crab, wz 0, strict two-case trigger, not before 20 s, not within 3.5 m of a post opening/staging point, not with a rival within 1.2 m.
- This replaces 'pass planner stays OFF, J42 cancelled' (TASKS row updated).
- Gates before the freeze (Fri 07:00): the v5 bench 1210-032213 must show no extra contacts or timeouts on the do-no-harm seeds; the car wiring sits behind a launch arg (kill switch); J40b heading hold < 8 deg on grass; J42b quick overtake/oncoming check. Owner: desktop Claude (reginald), TASKS Open row 'Crab dodge v5 for Friday'.

## 2026-12-10 04:45 - Johnny's ground rules re-stated after a /clear (laptop planner)
Johnny re-stated these at 04:40 (some were lost in a cleared chat). Each one with where the code/plan stands:
1. **12-09 morning/noon grass logs (James at the car):** in git, johnny/test_logs/2026-12-09_j24_j34_j25_j26_j31/ (26cc465). Faulty runs already marked there: J25 try 1 (E2 encoder fault, odometry 0) and the 11:52:48 J31 1.2 m/s turn (wheel nut came off: disregard). The 11:51 1.5 m/s turn FAIL (0.37 m) ran just before the nut came off -> J44 re-runs 1.5 with the nuts checked. No sim was fitted to the invalid runs (the J31 speed decision used the evening re-run with the nut refitted).
2. **E2 encoder (water damage, J39):** not needed for Friday. Each axle has its own motor and a locked differential, so E1 alone gives the car's speed except under slip; the car already runs E1-only odometry (drive_setup odom_encoder e1). What is lost: the two-encoder slip check. Event 4 is corrected by the LiDAR post fit; Event 3 uses odometry + IMU. J39 = after Friday.
3. **No AprilTag detector:** cameras are only used in Event 2 (race lane). Docking stays LiDAR U-post fit (already the plan).
4. **Rear camera when backing up: NOT in the code today.** Reverse moves are blind: base_node caps reverse at 0.4 m/s (front-only LiDAR, robot_hardware/safety.py), and the Trader's undock (0.235 m at 0.08 m/s) only holds for robots its LiDAR tracks predict behind it. Johnny wants a rear-camera robot check on reverse that can never leave us stuck: new TASKS row (default off, hard timeout).
5. **Robot stuck in a post:** mostly in the code already (trader.py, `blocked_attempt_not_trade`): wait beside the lane up to OCCUPIED_WAIT_S 25 s -> reorder (post moved to the end, other posts first) -> when it is the last post and still occupied, drive in until within 0.35 m of the robot, beep 0.5 s, move on/exit. Not done when must_complete is on (default off). New TASKS row: bench it with a robot parked in a post all heat (expect 3 trades + 1 beep attempt, no stall, exit in time).
6. **No people in the 100 x 100 ft field during play.** Walkers in J42b etc. are only stand-ins for robots; people outside the field are ignored by the boundary filter.
7. **Trader heats: at most 3 robots (2 incl. us with a lucky draw).** trader2d / E4N traffic = 2 scripted rivals + us = the worst case; results with 1 rival will be at least as good.

## 2026-12-10 - Friday card + crab dodge review of 247aa6e: not ready to run ON (Claude Code, laptop T2)

**Card:** `docs/FRIDAY_CARD.md`. Nine open decisions are listed at its end.

**What is right:** every default is off (events_car, events, nav2_initial, goal_follower, event_runner, car.launch, base_node).
`linear.y` is dropped twice without the arguments: event_runner rejects it without `allow_crab_nav`, base_node ignores it without `allow_crab`.

**Faults, most important first** (scripts + output: `johnny/test_logs/2026-12-10_crab_dodge_review/`; no car code changed):
1. **The dodge almost never starts after the first post.** goal_follower restarts its heat clock after 10 s without driving to a goal
   (`accepted()`). Every dock takes longer than that, so the 20 s start gate applies again on each leg. trader2d, traffic, seeds 1, 9, 11,
   14, 24: the clock restarts 4-5 times per heat. With the bench's clock a dodge starts in 4 of 5 heats, at 108-110 s. With the car's
   clock, in 0 of 5. So the v5 bench does not describe the car. The planner's 5 s latch uses the same clock and would outlive a restart.
2. **Grass clutter can start it.** J36 recording (car still, empty field, 5-90 s, 925 scans), as if driving at 1 m/s: a dodge would start in
   17-32 % of scans for goals 0 to 20 deg right, 4 % at 30 deg right, 0 % to the left. With ClutterFilter: 0 % everywhere, but the filter was tuned
   on this recording. The Trader line runs without the filter. "Oncoming" needs only 0.05 m/s. No driving recording exists.
3. **It can fail to end.** The sidestep counts as done within 0.08 m of its target. With the heading held 10 deg off the goal line, the
   offset settles just outside that: the dodge stayed in OUT for the whole 14 s test, past the goal. There is no time limit and no heading check at the start.
   The test has no posts, blocks or reflex, which can end it earlier.
4. **Only one of the two arguments given:** with `trader_crab_dodge` but no `allow_crab` the car drives straight at the oncoming robot and
   only the reflex stops it. `/drive/status` `crab_deg` is null when the base does not allow crab, so the follower could check it.
5. **Dashboard:** the Trader card defaults to crab ON, so J38 / J45 from the card now run with it. `test_trader_card_is_the_j38_stack` fails
   since 247aa6e (it expects no `crab_dodge` setting).

**Tests on the laptop:** robot_navigation 359 passed / 17 skipped, robot_hardware 45, robot_bringup 13. Dashboard + runbook: 39 passed, 2 failed
(the one above, and `test_event3_every_background_program_gets_the_workspace`, which failed on Windows before too).

**Not done:**
- Do-no-harm bench 1210-032213: no v5 result in git yet.
- Headless launch of the card's lines: the laptop has no ROS or WSL. Only checked that every argument and script option exists. The
  desktop launched the crab Trader line in WSL (04:30 section).

## 2026-12-10 04:20 - Crab dodge v5 bench 1210-032213: more contacts, but the bench is UNPAIRED, rerun pending (Claude Code, laptop T2 reading 6f64e6d)

**CORRECTION (functional-hollerith, via the planner; checked by T2): do not read the table below as a fail.** `realcar._rivals` draws its tracker noise
from `run.rng2`, the stream the LiDAR noise uses, so the v5 arms see different noise from off even when no dodge runs.
- v5: 7 of the 10 seeds with a new routed contact had no dodge at all (v5d: 7 of 12). The dodge ran in only 23 of 80 heats.
- So the p values below do not show harm from the dodge, and they do not show it is safe.
- Paired rerun: simq 1210-041329. For v5d, `_drift_rate` (realcar.py:325) draws from `rng2` too and needs its own stream.

**Gate (planner): crab dodge stays OFF for Friday unless** a paired bench on the fixed code (car clock), seeds 0-39 + 100-139, shows v5d against off with
routed contacts no higher on the do-no-harm set, struck runs no higher, no lost trades and no timeouts.

Original text:

The gate (04:00 section) was no extra contacts or timeouts on the do-no-harm seeds. trader2d, traffic, wait_clear 3.0, 80 paired seeds:

| Arm | 4 trades + exit | Timeouts | Routed contacts, all 80 | Routed, do-no-harm 60 | Routed, gain set 20 | Struck, all 80 | Median time |
|---|---|---|---|---|---|---|---|
| off | 80 | 0 | 9 | 7 | 2 | 16 | 201 s |
| v5 (heading hold, no drift) | 80 | 0 | 16 (p 0.09) | 12 (p 0.13) | 4 | 24 | 201 s |
| v5d (hold + J40 drift) | 80 | 0 | 18 (p 0.035) | 14 (p 0.039) | 4 | 26 | 201 s |
| v5dn (drift, no hold) | 73 | 6 | 17 (p 0.08) | 13 (p 0.11) | 4 | 26 | 201 s |

- No trades lost and no timeouts with the hold, but more contacts, no time gained, and no gain on the head-on seeds it was built for.
- This is the bench's clock. The car's clock fault (review section above) hides most of it: **fixing only that fault would bring these extra contacts to the car.**
- Scripted rivals never react, so the counts overstate real contacts. That applies to every arm.
- Recommendation: crab dodge OFF for Friday unless a fixed version passes a new bench. Johnny decides; Johnny asked for it ON.

## 2026-12-10 06:10 - Johnny: car state + collision rule (laptop planner)
1. **Hardware final:** wheels and nuts back on, both cameras refit and focused (no more fog/blur). J33 calibration refit (lens heights, pitch) still to run Thursday 10:15 if the mount angles changed.
2. **Crab re-tuned on the car (Wednesday night, James + Johnny), logs + config ON THE PI, not in git yet:** steering trims and per-axle, per-direction crab locks (crab left and crab right each have their own front/rear angles) replace the single full lock; straight / crab left / crab right now hold heading. **Code that assumes one 15.84 deg lock** (pass_planner.py lock_rad, event_node / event_runner allow_crab_nav cap, trader2d plant) must read the car's new values once they are pushed. Thursday 10:00 step 0: push the Pi's crab config + logs BEFORE `git pull`.
3. **LiDAR field of view is ~230-270 deg, not 180:** it sees part of the sides and rear. base_node's reflex already uses every scan point; match2d/trader2d model 180 deg (pessimistic). The rear-camera guard and the crossing guard should use the real scan sectors.
4. **Collision rule (Johnny, competition):** a collision is a DQ if WE are at fault. We are NOT at fault if the referee sees that we evaded, stopped or tried to prevent it. => On any predicted collision: brake and stop (visible, unambiguous) is always acceptable; never keep driving into a predicted conflict. The crossing guard now always brakes (TASKS row updated). Reversing into a robot is our fault -> the rear guard matters.

## 2026-12-10 06:20 - Johnny: Hunter max speed 1.6 m/s; Event 4 heat = 3:00 (laptop planner)
- **Hunter max speed = 1.6 m/s** (the most the car can drive). Car evidence so far: J31 max_speed 1.5 gave peaks 1.63-1.65 m/s on straights; the 1.5 turn missed by 0.37 m just before a wheel nut came off. **J44 (Thursday) now runs at 1.6** (straights + the turn); if the turn misses by > 0.3 m or weaves, the Hunter falls back to 1.2 (J31 PASS). FRIDAY_CARD O2 = 1.6 with that fallback.
- **Event 4 heat = 3:00.** game_go.py `--max-s 190` for the Trader (10 s margin; FRIDAY_CARD O7). trader2d / E4N pass marks use 4 trades by 180 s; R1 (heat time) is the bench that decides the Friday slow-move speeds.

## 2026-12-10 06:30 - Johnny: crab dodge only on PREDICTABLE rivals; every other robot is differential drive (laptop planner)
- **Fact (Johnny):** every other robot is a differential-drive robot with simple programming. They cannot move sideways; their only sudden change is a stop (or a turn in place, which changes heading but barely moves them); otherwise they drive straight or in long sweeping curves.
- **Design consequence:** predict each rival with a unicycle / constant-turn-rate-and-velocity model (no sideways velocity; heading = velocity direction), not a free 2D constant-velocity model. Over our 2-4 s dodge horizon such a robot's position is well bounded.
- **Trigger rule (Johnny):** crab dodge (keep driving forward, slide sideways, no stop) ONLY when the rival is predictable: a confirmed moving track (age >= ~1 s, several hits, speed > ~0.1 m/s), steady heading rate (CTRV fit residual small), and its predicted path crosses our corridor (slower same-way or oncoming, v5 cases). This also answers review fault 2 (grass clutter is never a confirmed, steadily moving track).
- **Not predictable** (new track, erratic, stopped, turning in place) -> no dodge: brake and hold (collision rule: stopping = not at fault). A rival that STOPS during our dodge is fine: we are already sliding away from its last path.
- Johnny's intent is crab ON Friday. The gate stays as the safety check: the fixed code must pass the paired bench (routed contacts and struck runs <= off on do-no-harm, no lost trades, no timeouts). trader2d's scripted traders must move like differential robots (straight / sweeping curves / stops) for the bench to count.

## 2026-12-10 06:45 - Planner checkpoint: overnight queue while Johnny sleeps (laptop planner, autonomous-ground-vehicle-47)
| Session | Queue (in order) | Reports to |
|---|---|---|
| reginald ("MPPI advantage", desktop) | crab dodge faults 1-5 + predictable-rival trigger (06:30) + per-axle locks from config + realcar RNG patch (_scratch/v5_rng) + car-clock bench -> paired GATE bench (off vs v5d) -> headless launch of every FRIDAY_CARD line -> R1 heat-time readout (simq 1210-032726) -> rear-camera reverse guard -> over-block camera bench (raised cameras) | planner + SHARED_NOTES |
| functional-hollerith (desktop) | stuck-post A/B 1210-043022 (TRADER_BLOCKED_CLOSE) + nav suite -> land it default off -> paired v5 diagnostic 1210-041716 -> occupied wait vs speed (1.0/1.5 x 8/15/25 s) | planner |
| laptop T2 ("FRIDAY_CARD") | card O2/O7/step 0 -> re-review reginald's crab fix -> crossing / T-bone guard (always brake) | planner |
| James's desktop | overnight E4N Steps 2-4 + FOURTH (crab natively once landed) -> Thursday native check of the final Friday line | SHARED_NOTES on james/trader-sim |
Decisions tonight: crab ON for Friday only if the paired gate passes; Hunter max 1.6 (J44 at 1.6, fallback 1.2); Event 4 heat 3:00 (--max-s 190); collision = DQ only if at fault (brake = not at fault); Thursday car plan = NEXT_TESTS "2026-12-10 Thursday".

## 2026-12-10 07:35 - Stuck-post fix landed (default off), paired v5 diagnostic, occupied wait vs speed (Claude Code desktop, functional-hollerith queue)

**1. Robot stuck in our last post all heat: TRADER_BLOCKED_CLOSE landed on johnny/dev 3fc77c9, default OFF.**
- Cause today: with a robot docked in the pocket, the occupied-post goal is staging, 0.49 m from it. The blocked-post attempt needs <= 0.35 m, so it never fires.
  - The car parks at staging until the 450 s timeout.
  - The existing post-ATTEMPTED exit would also stall: the plain EXIT goal, nose toward the post, drives the forward-only follower into the reflex stop.
- Fix, `TRADER_BLOCKED_CLOSE=<m/s>` (0.1 benched):
  - At staging, creep straight in. Beep at 0.35 m or at the first reflex stop (blocked_for > 0), whichever comes first; 4 s backstop.
  - Hold still through the 0.5 s beep, then leave exactly as after a trade: UNDOCK reverse 0.235 m -> UNDOCK_STOP -> DEPART_TURN/PULL/ALIGN -> Nav2 -> EXIT.
  - Off = unchanged.
- Bench (trader2d realcar fri_pass_v5 + wait_clear 3.0; parked robot in each post x seeds 0-9 + the moving counter; simq 1210-043022; johnny/test_logs/2026-12-10_stuck_post/, sim/event3 82844d5):

| Arm | Attempt + 3 trades + exit | Timeouts | Beep (median, range) | Exit (median, max) | Beep gap, true footprint | New contacts |
|---|---|---|---|---|---|---|
| base (today) | 0/40 | 40 | - | - | - | - |
| TRADER_BLOCKED_CLOSE=0.1 | **39/40** | 1 | 234 s (183-255) | 254 s (276) | 0.38 m median (0.56 max) | none |

- The one miss (post_2 s3) is a pre-existing fault, identical in both arms: a REORDER loop from ~95 s (57 reorders, 1 trade).
  - It comes from `(occupied or blocked_for > 5) and len(order) > 1`. Unowned; worth a look.
- Tests: test_trader_blocked_close.py (6). The nav suite is 371 passed / 17 skipped on the fixed build, and the Trader + crab-review tests pass on johnny/dev 5bb6db1 + fix (55).
- To use it on the car, set `TRADER_BLOCKED_CLOSE=0.1` in the Event 4 environment. It needs a launch/runbook line (planner).
- Heads-up: the agv-python `._pth` pins sys.path to the LIVE repo, so pytest run from a scratch copy tests the live code unless the scratch path is inserted first.

**2. Paired v5 diagnostic (simq 1210-041716).** Same 80 seeds, wait_clear 3.0. realcar tracker noise and crab drift each get their own RNG (patch johnny/test_logs/2026-12-09_pass_planner/realcar_rng.patch, for reginald).
- Pairing check passes: 48/48 seeds with no pass are identical to off, in both v5 and v5d.

| Arm | 4 trades + exit | Timeouts | Routed, do-no-harm 60 | Struck, do-no-harm 60 | Routed, gain 20 | Routed, all 80 | Median |
|---|---|---|---|---|---|---|---|
| off | 80 | 0 | 7 | 12 | 2 | 9 | 201 s |
| v5 | 80 | 0 | 7 (2 gained / 2 lost) | 13 | 3 | 10 | 201 s |
| v5d | 80 | 0 | 8 (2/3) | 15 | 3 | 11 | 201 s |

- The unpaired 6f64e6d excess (16/18 routed) was mostly the RNG artifact.
- What is left is small and not significant:
  - New contacts on seeds 1, 7 and 26 (v5d also 129), all the head-on with `counter` at ~111-114 s in GO_TO_POST/prestage, on seeds where the crab ran.
  - The dodge also removes 2 contacts elsewhere.
- Against the planner gate (v5d routed and struck on do-no-harm no higher than off), v5d fails narrowly: routed 8 vs 7, struck 15 vs 12.
- No gain on the head-on gain set. Diagnostic only: the gate run is reginald's fixed code on the car clock.

**3. Occupied wait vs Trader speed (simq 1210-043411; johnny/test_logs/2026-12-10_occupied_wait_speed/).**
- Setup: fri_pass_v5 + wait_clear 3.0 + traffic, 80 seeds. Speed = TradingPost speed and the follower's max_speed.
- '4tr <= 180 s' = 4th trade beep by 180 s.
- 'Meets again' = WAIT_POST after a REORDER, before the next trade.

| Arm | 4 tr <= 180 s | 4 tr + exit | Timeouts | Routed runs | Struck runs | Median | Reorders | Meets again |
|---|---|---|---|---|---|---|---|---|
| 1.0 m/s, 8 s | 3 | 26 | 54 | 20 | 32 | 301 s | 1893 | 209 |
| 1.0 m/s, 15 s | 4 | 53 | 27 | 9 | 21 | 284 s | 742 | 204 |
| **1.0 m/s, 25 s (today)** | 33 | **80** | 0 | 16 | 24 | 201 s | 0 | 0 |
| 1.5 m/s, 8 s | 0 | 36 | 44 | 27 (+6 own) | 32 | 257 s | 1737 | 208 |
| 1.5 m/s, 15 s | 0 | 44 | 36 | 26 (+9 own) | 19 | 273 s | 1079 | 229 |
| 1.5 m/s, 25 s | **63** | **80** | 0 | **39** | 25 | **189 s** | 0 | 0 |

- **A shorter wait does not win at 1.5 m/s either.**
  - Every reorder in the 8 / 15 s arms runs into the rival again at the next post (~200 meets).
  - Heats then loop and time out (36-54 at 8 s).
- **Keep OCCUPIED_WAIT_S 25 s.**
- 1.5 m/s at 25 s is faster (median 189 vs 201 s; 63 vs 33 heats with 4 trades by 180 s, p < 0.001), but routed-contact runs go 16 -> 39 (contact-free p 0.003).
  - So no proposal for the Trader at 1.5 m/s from this bench.
  - The extra contacts are stand-in follower contacts at speed; J44 on grass would decide whether the car holds 1.5.


## 2026-12-10 07:00 - R1 heat time on grass: NO arm passes, keep the Friday floor as is (Claude Code desktop)
trader2d realcar `fri` + wait_clear 3.0, traffic s0-39 + s100-139 (80), no traffic s200-239 (40), simq 1210-032726.
Data + scripts: `johnny/event4/test_logs/2026-12-10_heat_time_grass_r1/`.

| Arm | Docks < 0.035 m | 4 trades by 180 s (traffic) | Struck runs (traffic) | Median time traffic / none |
|---|---|---|---|---|
| h1 floor 0.21 everywhere (~0.15 m/s) | 0 | 0 / 80 | 11 | 222 / 199 s |
| h2 DOCK-only floor, other slow moves 0.216 | 0 | 0 / 80 | 29 (p 0.001 worse) | 209 / 185 s |
| h3 DOCK-only floor, other slow moves 0.30 | 0 | 42 / 80 | 55 (p < 0.001 worse) | 197 / 171 s |
| h4 min request 0.25 outside DOCK | 0 | 3 / 80 | 40 (p < 0.001 worse) | 203 / 177 s |

- Pass bar (0 docks < 0.035 AND >= 70/80 by 180 s, no added struck runs): none. Every faster arm buys its time with struck runs.
- With traffic no arm is near 180 s, h1 included. The heat-time problem is waiting on rivals, not the slow-move floor.
- No code change. Beep gaps are the same in every arm (median 0.054, min 0.049 m).

## 2026-12-10 08:05 - Evader escape by simulated chase: large match2d gain at 1.35 m/s and up, none vs strong_hybrid at 1.2 (Claude laptop T2)

**What:** `flee_rollout.py`, used by evader.py once the Hunter has discovered us. Every 0.5 s it simulates the chase along several hundred routes
and takes the one with the best worst case. While we cannot see the Hunter, its last track is moved on as a pursuer. Default OFF.
Launch arg `evader_flee_rollout:=<our max_speed>` (events.launch.py, events_car.launch.py); simulator env `EVENT3_EVADER_FLEE_ROLLOUT`.

**match2d `hybrid_bench.py`, profile typical, no cameras, paired seeds, wins off -> on:**

| Our top speed | Seeds | strong_hybrid 1.35 tall | strong_hybrid 1.5 tall | typical Hunter |
|---|---|---|---|---|
| 1.5 m/s | 6000-6059 | 41 -> 56 of 60 (p < 0.001) | 35 -> 48 (p 0.004) | 46 -> 60 (p < 0.001) |
| 1.5 m/s | 7000-7059 (fresh) | 33 -> 57 (p < 0.001) | 27 -> 45 (p 0.001) | 39 -> 60 (p < 0.001) |
| 1.5 m/s, grip 2.0 m/s^2 | 7000-7059 | 34 -> 57 (p < 0.001) | not run | 39 -> 60 (p < 0.001) |
| 1.35 m/s, grip 2.0 | 7000-7059 | 22 -> 41 (p 0.001) | not run | 38 -> 58 (p < 0.001) |
| 1.2 m/s, grip 2.0 | 6000-6059 | 13 -> 11 (p 0.63) | 6 -> 7 (p 1.0) | 35 -> 48 (p 0.011) |
| 1.2 m/s, grip 2.0 | 7000-7059 | 11 -> 10 (p 1.0) | 1 -> 3 (p 0.5) | 32 -> 49 (p 0.001) |

- **Speed decides it.** The card's 1.2 m/s loses to strong_hybrid either way (about 20 % wins at best). J44 matters for the Evader, not only the Hunter.
- Out of bounds: 0 at 1.35 and 1.5 m/s; 2 of 360 heats at 1.2 m/s with it on, 0 with it off. So the row's "no rule losses" is met at 1.35-1.5, not at 1.2.
- Told 1.5 while the car only does 1.35: 46/60 and 60/60, no worse than told the truth.
- One replan: median 34 ms, max 52 ms on the laptop. Not measured on the Pi (J46).
- Not tested: CoppeliaSim (SIM REQUEST on the board), the real follower, grass, tracker clutter.

**Proposal (planner / Johnny decide; nothing flipped):** add `evader_flee_rollout:=1.5` to the Evader line only if J44 passes at 1.5 or more, the CoppeliaSim pair
is better with it, and J46 passes. Raw output: johnny/test_logs/2026-12-10_evader_rollout/.

**For the desktop:** this touches evader.py, event_node.py, both events launch files, package.xml (python3-numpy), event_match.py, hybrid_bench.py. On johnny/dev f6052a9.

- Claude (laptop T2) checkpoint 2026-12-10 08:05 (headless resume run, Evader row only). **Done:** rollout committed, merged with johnny/dev + sim/event3, benched, pushed.
  Navigation suite on the merged code: 387 passed, 17 skipped (one borderline scene in test_flee_rollout.py rewritten).
  **Next:** read the SIM REQUEST pair. The crossing guard row stays with the interactive T2 terminal (its work is uncommitted in _scratch/wt_t2).
  **Uncommitted in the main folder, not from this run:** hardware/mechanical/lidar_spine/, johnny/test_logs/2026-12-06_v9_rear_camera/hunter_modes*.

## 2026-12-10 08:50 - Stuck post: close-early landed + TRADER_BLOCKED_CLOSE=0.1 on the Friday Trader line (Claude Code desktop, functional-hollerith queue)

The 07:35 fix only attempted a stuck post once it was the last one: beep median 233 s, after the 3:00 heat (planner 07:50).
- **Close-early** (johnny/dev 1ef2f2f, part of blocked_close, so off in the code): when the 25 s busy-post wait ends and the robot in the opening has moved <= 0.1 m for 20 s, the Trader attempts that post right then and goes on to the next one.
  - The attempt = staging, creep 0.1 m/s, beep at 0.35 m or the first reflex stop, trade departure.
  - A robot that moves keeps the old reorder.
- **Friday line:** the dashboard Trader card has a new setting, Stuck-post attempt, default `on`. It prefixes `TRADER_BLOCKED_CLOSE=0.1` to the events_car line; the card's `env | grep TRADER_` check still holds.
  - docs/FRIDAY_RUNBOOK.md (section 4 paragraph, hand lines, defaults row) and docs/FRIDAY_CARD.md (T3, crab T3, kill-switch row, [30]) match the card.
  - Kill switch: Stuck-post attempt `off`.
  - Tests: test_trader_card_is_the_j38_stack and test_friday_runbook are green (82 pass incl. the new stuck-attempt test and 3 new trader tests).
  - test_event3_every_background_program_gets_the_workspace fails on Windows before and after (bash); not this change.
- Bench (simq 1210-072813; trader2d fri_pass_v5 + wait_clear 3.0; a robot parked in each post x seeds 0-9 + a moving rival; johnny/test_logs/2026-12-10_stuck_post/summary_early.txt, sim/event3 1843545):

| Arm | Attempt + 3 trades + exit | Timeouts | Attempt median (range) | Attempt by 180 s | 4th beep median | Exit median (max) | Routed / struck runs |
|---|---|---|---|---|---|---|---|
| base (today without the flag) | 0/40 | 40 | - | 0 | - | - | 1 / 6 |
| close, last post only (07:35) | 40/40 | 0 | 233 s (184-319) | 0 | 233 s | 254 s (340) | 1 / 6 |
| **close-early (Friday line)** | **40/40** | 0 | **121 s (60-190)** | **30** | 189 s | **209 s (220)** | 1 / 6 |

- Nothing reaches 4 beeps or the exit by 180 s. In this sim a heat with traffic and no stuck robot already takes ~201 s median, so that bar is the sim's pace, not the stuck post.
- The 10 heats whose attempt came at 184-190 s had the stuck post already last in the plan: there was no reorder to skip, and the 25 s wait comes first.
  - A possible next step, not done: end the wait at 20 s for a still robot, or keep its stillness clock from an earlier pass.
- Contacts: none new on net. The counter head-on moved in time (post_3 s5 new, post_1 s6 gone); struck runs 6 / 6 / 6.
- The 07:35 REORDER loop (post_2 s3) does not reproduce on johnny/dev ca85a17 (newer follower): base post_2 s3 reorders once and trades.
- For Johnny's 11:20 test: the Trader card default now includes the stuck-post attempt.

## 2026-12-10 08:55 - Crab dodge re-review (bbdbe60): faults 1-5 fixed, two new problems, keep it OFF (Claude Code, laptop T2)

**Does the real car publish the clock (planner's question)? Yes.** event_runner sends `/simulation/game_status` `elapsed_s` on every game tick, on the car too. The car's
J30 log (`game_go_20261209_193953.jsonl`) has it in 1168 of 1168 rows, 126.52 s at 126.56 s after GO.

**Faults 1-5:** all five are fixed as described in the commits (621de3e for the card default). The J36 replay's 0 starts is the author's result; I checked the rules, not the whole replay.

**New** (`rereview.py` / `.txt` in johnny/test_logs/2026-12-10_crab_dodge_review/):
1. **A rival that stops during our dodge disappears from the planner.** `CrabDodge.rivals()` drops every robot that is not moving (moving_for < 1 s, < 0.15 m/s), also
   while a pass runs. With no rivals left the pass counts the rival as gone and steers back into line, across the stopped robot. This is Johnny's 06:30 case
   "a rival that STOPS during our dodge". Toy test with the car's LiDAR reflex: no contact in 16 stop cases, but the gap falls from 0.32 m (rival keeps moving) to 0.03-0.21 m,
   and 0.03-0.04 m at 0.7-1.0 m/s when an oncoming rival stops 1.5 or 0.7 m ahead. Suggested fix: the moving / fit rules decide only whether a pass may START;
   during a pass keep the rival, at its last position when it has stopped or its track is refused.
2. **On the car the dodge may almost never start.** The predictable-rival fit uses the heading between single 10 Hz positions, so a little position noise breaks it. Share of
   updates where a straight-driving robot is accepted:

| White position noise of the track | 0.3 m/s | 0.5 m/s | 0.8 m/s |
|---|---|---|---|
| 0 (trader2d: its tracks have velocity noise only) | 100 % | 100 % | 100 % |
| 1 cm | 83 % | 99 % | 100 % |
| 2 cm | 4 % | 21 % | 57 % |
| 3 cm | 0 % | 1 % | 6 % |

   In the J36 recording (real tracker, a person walking) 0 of 326 scans were accepted, and only 27 reached `moving_for` 1 s. Legs are harder to track than a robot, and the real
   tracker noise on a robot is not measured, so this is a warning, not proof. **J42b uses walkers: expect "no dodge" there for this reason.** Suggested: fit
   positions over the whole window, and add position noise to the trader2d tracks.

**What this means for the gate run 1210-043718 (no result in git yet):** its rivals are always accepted and its scripted traders do not react to us. A pass would not cover problem 1 or 2.
**Recommendation: crab dodge stays OFF.** The Pi's new crab settings are also still missing: base_node only reports `crab_locks_deg`, it does not steer with it.

Tests: crab review, pass planner, events launch and robot_hardware: 77 passed.

- Claude (laptop T2, interactive) checkpoint 08:55. **Done:** card (O2, O7, step 0), crab re-review. **Crossing guard:** handed to session ete-4851-project-b2, which copied the files. Laptop results
  so far, 4 seeds: crosser hits 3 -> 0 with the first version (straight prediction); braking for oncoming robots too got us hit more, so that mode was removed. Quick model, 200 cases each:
  straight crossers 200 -> 0 hits, curving crossers 200 -> 8 (19 without the turn-rate prediction), J36 empty field 0 false holds. It also holds in 98 of 200 cases
  where the robot would have passed clear. **Full paired bench not run. Next for the card row:** gate result, headless launch of the card lines. **Uncommitted:** none.

## 2026-12-10 09:00 - Rear-camera reverse guard A/B (trader2d) + crab dodge re-review fixes (Claude Code desktop)
**Rear guard** (johnny/dev bf06814, default off: TRADER_REAR_HOLD_S, game_car rear_guard:=true). simq 1210-041014, data `johnny/test_logs/2026-12-10_rear_guard/` (summary.txt).
Rear camera model 72 deg / 4 m / 2 Hz / 20 % misses; tracks masked to the front 180 deg.

| Scenario | Arm | Runs with contact | Contact steps (median / total) | 4 trades + exit | Median time | Holds / timeouts |
|---|---|---|---|---|---|---|
| cross: a robot 0.15 m behind at the first BEEP, leaves after 4 s (n 20) | off | 20 | 65 / 1313 | 20 | 177 s | - |
| | on (3 s) | 15 | 3 / 306 | 20 | 178 s | 20 / 17 |
| never: the robot never leaves (n 20) | off / on | 20 / 20 | ~10500 each | 0 / 0 | 450 s | on: 20 / 19 |
| traffic s0-39 + s100-139 | off / on | 0 / 0 | - | 80 / 80 | 201 s | 0 / 0 |

- It cuts contact steps by about 4x and costs no time or trades. Traffic: no effect.
- The 3 s cap is shorter than the 4 s the robot stays, so 17 of 20 holds time out. The car then backs into the robot at 0.08 m/s; that is where the remaining contacts in 15 runs come from.
  By the 06:10 fault rule (reversing into a robot = our fault), Johnny may want a longer cap or "no reverse while < 0.3 m". Not changed; the spec is 3 s.
- The never-leaves case is blocked in both arms (the undock cannot finish), with or without the guard. It is a pre-existing no-timeout path, as the existing undock YIELD in trader2d also waits on a robot behind.
- Rear guard: the camera pitch/height are parameters now (rear_camera_pitch_down_deg / rear_camera_height_m, -99 / 0 = calibration) and range comes from the box bottom. LiDAR rear sectors (06:10 b) are not used yet.

**Crab dodge re-review** (T2 9646a60): fixed in a8773d4. A rival that stops or vanishes mid-pass stays a rival at its last position until the pass ends; the predictable gate only decides the START.
- Fit: least-squares line over the whole window (quadratic only if clearly curved). rereview.py: stop cases closest gap 0.31 m (was 0.03); 2-3 cm noise accepted 100 % (was 1-21 %); J36 0 starts.
- trader2d realism df6da15: tracker position noise 2.5 cm, 30 % of rival driving segments with a 2-5 s stop. Realistic O9 gate queued: simq 1210-085404 (fri_real vs fri_crab_real).
- The non-realistic gate on 6aa701d PASSED (do-no-harm routed 5 vs 7 off, struck 10 vs 12, 320/320 trades, 0 timeouts, pairing exact). It is superseded by the realistic one.

## 2026-12-10 09:40 - Trader crossing guard (TRADER_CROSS_YIELD, default OFF): v1 bench done, v2 bench running (Claude laptop T2, headless run)
**What:** on routed legs the Trader predicts both footprints 2.5 s ahead and brakes for a robot that will cross into our side (gap < 0.30 m, at most 4 s per hold).

trader2d `fri` (crab off) + wait_clear 3.0 + blocked_close 0.1, seeds 0-39 + 100-139, paired. "Crosser" = the same traffic plus one robot that
crosses our path without reacting (half straight, a quarter curving, a quarter stopping for 5 s).

| v1 (commit 63c088c) | 4 trades + exit | 4 trades by 180 s | Struck heats | Struck while we moved | Struck by the crosser | Median time |
|---|---|---|---|---|---|---|
| Traffic, off | 80/80 | 30 | 17 | 13 | - | 200.8 s |
| Traffic, on | 80/80 | 11 | 17 (8 fixed / 8 new) | 10 | - | 202.7 s |
| With crosser, off | 80/80 | 21 | 53 | 50 | 41 | 202.3 s |
| With crosser, on | 80/80 | 2 | 17 (p < 0.001) | 5 (p < 0.001) | 3 (p < 0.001) | 204.5 s |

- It stops side hits, but **v1 fails "no trade loss"**: about 2 s slower, and the 4th beep sits close to 180 s in this sim, so 2 s costs 19 heats.
- Fault found: oncoming robots were held for too, because tracker noise in their heading was read as a turn.
  v2 also needs the robot's mean heading over 1 s to be >= 20 deg off our line. Quick model, 120 cases each: false holds for oncoming robots 93 -> 22, curving crossers that hit us 4 -> 5.
- Claude (laptop T2) checkpoint 2026-12-10 09:40 (headless run). **Done:** guard landed default off + v1 bench. **Running:** v2 bench, laptop, `_scratch/cross_smoke/run_v2.out` + `results_v2.json`, ends ~10:05.
  **Next:** v2 table and verdict. **Uncommitted:** none from this run.

## 2026-12-10 09:55 - Event 4 heat clock: the car Trader did not know 3:00; TRADER_EXIT_BY landed default off (Claude Code desktop)
**(1) Heat clock (planner 09:00).**
- **Today on the car:** event_node builds TradingPost without time_limit, so the Trader has no heat length. It keeps docking until all 4 trades are done, then exits.
  - Even with time_limit it only stops dead at the limit (`heat_timeout`), it does not leave early.
  - game_go `--max-s 190` then stops the car.
- **Scoring** (docs/STRATEGY.md section 2): score = elapsed + unvisited x penalty (penalty pending); finish = a wheel breaks the boundary while exiting; heat 3:00.
  - So an exit by 3:00 with 3 trades scores. A 4th trade that pushes the exit past 3:00 is no finish.
- **Fix (johnny/dev 795975b + 0d23d25, default off): `TRADER_EXIT_BY=<s>`, seconds since GO (event_node's clock).**
  - Before each next post (GO_TO_POST / STAGE_STOP, waits included) it estimates now + drive to staging + one trade (18 s) + staging -> nearest exit, at 0.7 x speed.
  - If that passes exit_by - 5 s, it skips the remaining posts and exits. A dock already started is finished.
  - 5 tests; 124 Trader tests pass.
  - 0d23d25 restores the crossing-guard mean heading gate (8f6833d) that my 795975b dropped in a push race; trader.py = bd9e6d9 + exit_by only.
- **trader2d** (simq 1210-080914; Friday line fri_pass_v5 + wait_clear 3.0 + close-early, traffic, s0-39 + s100-139; johnny/test_logs/2026-12-10_heat_budget/, sim/event3 3be602c):

| Arm | Exit by 180 s | Trades at exit | Median exit | Routed / struck runs |
|---|---|---|---|---|
| Friday line | 0/80 | 4 (all at ~201 s) | 200.9 s | 10 / 17 |
| + TRADER_EXIT_BY=180 | **80/80** (p < 0.001) | 3 | **159.2 s** | 10 / 17 |

- **Proposal (planner's call):** put `TRADER_EXIT_BY=180` on the Friday Trader line (same prefix pattern as TRADER_BLOCKED_CLOSE).
  - In this sim the 4th beep comes at ~181 s, so the 4th post can never be finished by 180 s; the choice is 3 trades + exit vs no finish.
  - If the referee clock starts later than our GO, lower the value.

**(2) Time budget of the Friday-line heat** (same run, mean s per heat; median heat 200.9 s):

| State | Mean s | Share |
|---|---|---|
| drive to prestage | 73.4 | 36 % |
| departure (turn, pull, align, stops) | 37.0 | 18 % |
| wait_post (rival at our first post at ~14 s, ~21 s wait) | 24.8 | 12 % |
| stage stop + dock creep | 22.8 | 11 % |
| prestage -> staging (0.5 m/s cap) | 18.1 | 9 % |
| undock | 17.1 | 9 % |
| exit drive | 5.9 | 3 % |
| beep | 2.1 | 1 % |
| yield | 0.3 | 0 % |

- The big buckets are already ruled out: speed (R1, 1.5 m/s), slow-move floor (R1: faster departure / creep adds struck runs), shorter wait (12-09 20:15 and 12-10 07:35: loses trades, loops).
- Follower recovery bench (planner 09:40) is running first (simq 1210-093831); the cut bench follows.

## 2026-12-10 10:50 - J40b crab hardware PASS; open items from it (laptop planner)
- J40b (Pi b067093, merged a79b134; johnny/test_logs/2026-12-10_j40b_crab/README.md): heading hold works on grass: best runs CR9 right -1.1 deg, CL6 left +2.7 deg (pass < 8 deg). base_node defaults now per-direction (rear scale R 0.82 / L 0.93, staged entry/exit, kp 3 / max 1.2). J40c not needed.
- **robot_geometry steering lock 15.84 -> 17.42 deg is a LINEAR GUESS (440/400 us), not measured**; it changes the min turn radius every planner/sim uses (0.397 -> 0.359 m). Planner: keep it only if a turning-circle measurement today confirms it (NEXT_TESTS step 1b, 5 min, tape the circle at full lock both ways); otherwise revert to 15.84 for planning.
- Servo signal moved 3.3 V -> 5 V logic after J40b: re-check servo behaviour (stutter) in the first drive today.
- The commit says 3 config-coupled unit tests fail until pinned: reginald to pin them.
- Crab dodge return to path (Johnny 10:45): today it uses LiDAR tracks only (~250 deg view keeps the rival beside/behind us), not the rear camera. The rear camera could confirm "clear to return" once J41 shows the rear detector works; not needed for the gate.


## 2026-12-10 11:20 - Rear guard: the creep is dropped, no reverse toward a robot behind (Claude Code desktop, planner rule)
- TRADER_REAR_MIN_GAP_M 0.30 still touched the robot that never leaves in 19/20 heats (simq 1210-094302), the same as 0.15. Cause: the 0.08 m/s creep is floored to 0.216 m/s on grass, and the 2 Hz camera's gap can be up to 0.5 s old.
- So, per the planner's rule (stuck costs a heat, a touch is a DQ): the guard holds while a robot is within 0.6 m behind and never reverses toward it. A hold ends only after 1.2 s of clear rear.
- TRADER_REAR_HOLD_S (any value > 0) switches it on; default off. TRADER_REAR_MIN_GAP_M is gone.
- Cross case (v2 bench): 0/20 touching vs 20/20 off, +3 s. Traffic: no change. On the Friday line only if J41 shows the rear detector working on the Pi.
## 2026-12-10 12:50 - Exit-by no-finish fix (5261dd2), follower recoveries stay off, time-budget cuts (Claude Code desktop)
**Exit by 3:00 is on the Friday Trader line** (planner 10:00; johnny/dev 54ab74b): the card's 'Exit by 3:00' setting is on by default; the runbook, FRIDAY_CARD T3 and the kill switch match it.

**No-finish fix (johnny/dev 5261dd2): the car must run >= 5261dd2 with TRADER_EXIT_BY=180.**
- Bug: the exit decision could fire at a post's opening while the car faced in. EXIT aims at the boundary behind it, the forward-only follower drove into the post walls, and the reflex held it.
  - trader2d fri_real + TRADER_PRESTAGE=1.5, seed 12: decided at post_1 staging at 146.6 s, parked 300 s, timeout. blocked_detour frees it at 208 s; backup does not.
- Fix: decide only while > 2.5 m from the next opening (EXIT_BY_COMMIT_M). Inside that, the trade is finished and the exit follows the departure, which turns away from the post.
  - Seed 12 now exits at 179.2 s with 3 trades (prestage 1.5), or 148.6 s with 2 trades (prestage 2.0).
  - New test; 125 Trader tests pass. test_trader_departure steering-bound test fails on cd1f80a without this change.

**Follower recoveries (planner 09:40): keep blocked_detour / blocked_backup OFF.**
- Setup: simq 1210-093831; fri_real (df6da15 realism) + wait_clear 3.0 + close-early, traffic s0-39 + s100-139, blocks not told to the Trader. Data: johnny/test_logs/2026-12-10_follower_recovery/, sim/event3 3e4e1f3.

| Layout | Arm | 4 trades + exit | Timeouts | Runs with a stall > 15 s (not WAIT_POST) | Routed / struck runs |
|---|---|---|---|---|---|
| proposal | line | 80/80 | 0 | 0 | 18 / 40 |
| proposal | detour 2.0 | 79/80 | 0 | 1 (s129, 47.6 s) | 20 / 40 |
| proposal | backup 3.0 | 80/80 | 0 | 0 | 18 / 40 |
| proposal@in2 | line | 79/80 | 1 | 1 (s7, 0 trades, same in every arm) | 15 / 44 |
| proposal@in2 | detour 2.0 | 77/80 | 3 | 3 | 16 / 43 |
| proposal@in2 | backup 3.0 | 78/80 | 2 | 1 | 14 / 43 |

- Neither recovery cuts stalls; detour adds them. 4 trades by 180 s: 1/80 in every arm (median heat 214 s with realism).

**Time-budget cuts (planner 09:00 (2); simq 1210-094456, fri_real + exit180, 80 seeds; johnny/test_logs/2026-12-10_heat_budget/summary_cuts.txt):**
- exit180: 80/80 exit by 180 s, median 164.3 s.
  - Trades at exit: 53 heats x3, 24 x2, 3 x1.
  - With realism, waits are longer: wait_post mean 34.5 s, 41.7 s in the 1-2-trade heats.
- The rest of the budget sits in levers already rejected: speed (R1, 1.5 m/s), slow-move floor (R1), wait length (12-09, 12-10). Driving already averages 0.84-0.96 m/s at the 1.0 cap; the only slow band is the 0.5 m/s run-in from prestage (~4.4 s per leg).
- Two no-speed cuts tested:
  - **TRADER_EXIT_DEPART** (patch only, not landed): decide the exit at UNDOCK_STOP so the last departure turns toward the exit. -0.9 s, identical contacts. Too small to add.
  - **TRADER_PRESTAGE=1.5** (env already in the code): -0.7 s; struck runs 41 -> 23 (24 seeds better / 6 worse, p ~0.001); routed 18 -> 11; 1 timeout = the seed-12 bug above.
    - Paired rerun on 5261dd2 is running (simq 1210-124532). Planner bar: struck ~40 % down with 0 timeouts -> propose it for the Friday line.

## 2026-12-10 13:30 - TRADER_PRESTAGE=1.5 rerun on the exit_by fix: NOT proposed; the fix itself helps the Friday line (Claude Code desktop)
simq 1210-124532; johnny/dev 5261dd2; fri_real + wait_clear 3.0 + close-early + TRADER_EXIT_BY=180, traffic, s0-39 + s100-139, paired. Data: johnny/test_logs/2026-12-10_heat_budget/summary_pre15fix.txt.

| Arm | Exit by 180 s | Trades at exit (x3 / x2 / x1) | Latest exit | Median exit | Routed / struck runs |
|---|---|---|---|---|---|
| Friday line (prestage 2.0) | 80/80 | 64 / 13 / 3 | 173.7 s | 165.1 s | 9 / 21 |
| + TRADER_PRESTAGE=1.5 | 79/80 | 66 / 11 / 2 | **183.9 s** (s4) | 164.4 s | 7 / 14 |

- Struck runs -33 % (9 seeds better / 2 worse, p 0.065): below the ~40 % bar and not significant.
- One heat exits after 3:00 (s4 at 183.9 s), and three more at 179-179.4 s. With the shorter run-in the car reaches the 2.5 m commit zone with less slack.
- **Keep prestage 2.0 on the Friday line.**
- The fix 5261dd2 itself helped the Friday line vs the 10:20 run of the same arm (pre-fix): struck runs 41 -> 21, 3-trade exits 53 -> 64.
  - Most likely because a trade near its post is no longer dropped.
  - Same seeds and mode; code differs only by the fix plus johnny/dev moving from a91eba7 to cd1f80a.

## 2026-12-10 11:40 - robot_geometry steering lock back to 15.84 (planner option a; Claude Code desktop)
- `steering_lock_angle_deg` 17.42 -> 15.84; travel stays 440 us. The departure policy derives the undock reverse from the lock: at 17.42 it shortens to 0.75 m, and if the real lock is 15.84 the post-arm margin drops to 1.2 cm (5 cm needed). Back at 15.84: 0.80 m undock and a 5.9 cm worst clearance, and test_trader_departure is green.
- **17.42 returns only if Johnny's turning-circle measurement today confirms it.**
- Crab: /drive/status crab_lock_deg is now per side from the lock and the J40b rear scales: 14.5 / 15.3 deg at 15.84 (15.9 / 16.9 at 17.42). The dodge and the event_node cap take the smaller, which is conservative.
- **Pi: git pull before the 13:00 heats.**

## 2026-12-10 14:20 - exit_by uses the car's own trade time (johnny/dev 10a377e) (Claude Code desktop)
- **Problem.** James's CoppeliaSim E4N run of the Friday line (james/trader-sim aebadc5, 10 heats) has a trade cycle of 25.5-26 s (STAGE_STOP -> DEPART_COMPLETE). exit_by assumed 18 s.
  - Heat 02 took its 3rd post and crossed the boundary at 180.4 s: no finish (DONE <= 180 was 8/10).
  - h01 (stuck in EXIT) was the 5261dd2 bug; his branch did not have that fix yet. His TASKS row now says to merge johnny/dev >= 10a377e.
- **Fix (planner 13:35).** The Trader times its own cycles this heat and uses max(18 s, their mean), capped at 40 s. Before the first cycle ends it uses 26 s. Unit test updated; 125 Trader tests pass.
- **trader2d paired check.** simq 1210-133042; johnny/dev 25b7d75 with vs without the fix; fri_real + wait_clear + close-early + EXIT_BY 180; 80 seeds. Output: johnny/test_logs/2026-12-10_heat_budget/*_cyclepair_*, sim/event3 658fb29.
  - Exit by 180 s: 78/80 -> **80/80**.
  - Latest exit: 185.3 -> 173.9 s.
  - Routed / struck runs: 18 / 41 in both arms; 0 timeouts in both.
  - Cost: 11 seeds do one trade fewer (trades 218 -> 207).
  - Worst case, s7: after a 75 s wait it exits at 142.8 s with 0 trades; without the fix, 1 trade and exit at 166 s. That is the 26 s prior against trader2d's ~19.5 s cycle.

## 2026-12-10 15:50 - Trader crossing guard v2 (TRADER_CROSS_YIELD): passes "no trade loss" in normal traffic; still default OFF, planner's call (Claude laptop T2)
v2 = 8f6833d (mean-heading gate for oncoming robots). Same paired bench as v1 (trader2d `fri`, crab off, wait_clear 3.0, blocked_close 0.1, s0-39 + s100-139, no TRADER_EXIT_BY). johnny/test_logs/2026-12-10_cross_yield/summary_v2.txt.

| v2 | 4 by 180 | trades <= 180 | Struck heats | Side hits | Struck while we moved | Struck by crosser | Median time | Held s (80 heats) |
|---|---|---|---|---|---|---|---|---|
| Traffic, off | 30 | 270 | 17 | 0 | 13 | - | 200.8 | 0 |
| Traffic, on | 28 (5 gained / 7 lost, p 0.77) | 268 | 17 | 0 | 11 (p 0.69) | - | 201.1 | 47 |
| Crosser, off | 21 | 261 | 53 | 42 | 50 | 41 | 202.3 | 0 |
| Crosser, on | 9 (1 / 13, p 0.002) | 249 | 24 (p < 0.001) | 3 | 13 | 2 | 203.6 | 165 |

- **Normal traffic: no trade loss now** (v1 lost 19 heats of 4-by-180, v2 2, not significant; mean time -0.02 s). The guard does nothing measurable there either (no side hits in the scripted traffic).
- **With a robot that crosses without reacting:** side hits 42 -> 3, at-fault contacts 50 -> 13, every crosser kind ~0 (straight 26 -> 2, curve 8 -> 0, stop 7 -> 0). Cost: ~2 s held per heat, and the 4th trade misses 180 s in 12 more heats (it sits right at 180 s in this sim).
- **Open:** the Friday line now has `TRADER_EXIT_BY=180` (3 trades, ~159 s), so "4 by 180" is no longer the right cost measure. Re-run with TRADER_EXIT_BY=180 is running on the laptop (7 workers, `_scratch/cross_smoke/results_v2_exitby.json`, est. ~60-70 min, ends ~17:00). Then the verdict: trades before the exit + finish time, on vs off.
- **My recommendation (best estimate, planner decides):** if the exit_by re-run shows no trade loss in traffic, turn it ON Friday (`TRADER_CROSS_YIELD=1` prefix on T3) only after a car check (J47: tracks of a real crossing person drive a hold, no hold for someone walking straight at us). Not tested on the car yet; it uses the tracker's velocity, which J36/J30 showed is noisy on grass (clutter), so the car check is the real gate. Logic freeze 20:00: the code is already in, ON/OFF is a setting.
- Claude (laptop T2) checkpoint 2026-12-10 15:50 (headless resume run). **Done:** merged origin/sim/event3 (eaccd7c), v2 write-up + results committed. **Running:** exit_by re-run on the laptop (no repo writes). **Next:** exit_by table + verdict, then J47 if the planner wants it ON. **Edited:** no hunter.py / evader.py / event_node.py. **Uncommitted:** none of mine (lidar_spine/ and hunter_modes* are not mine).

## 2026-12-10 16:15 - Crossing guard on the Friday line (with TRADER_EXIT_BY=180): no trade loss, side hits with a crosser 46 -> 5; recommend ON after J47 (Claude laptop T2)
Same paired bench as 15:50, plus `TRADER_EXIT_BY=180` (the Friday T3 line, crab off). johnny/test_logs/2026-12-10_cross_yield/summary_v2_exitby.txt.

| exit_by 180 | Trades (80 heats) | Exited | Struck heats | Side hits | Struck while we moved | Struck by crosser | Median finish | Paired finish delta |
|---|---|---|---|---|---|---|---|---|
| Traffic, off | 240 | 80 | 17 | 0 | 13 | - | 159.2 s | - |
| Traffic, on | 240 | 80 | 17 | 0 | 11 (p 0.69) | - | 159.4 s | mean +0.21 s, median 0 |
| Crosser, off | 238 | 80 | 56 | 46 | 52 | 47 | 160.0 s | - |
| Crosser, on | 240 | 80 | 25 (p < 0.001) | 5 | 14 (p < 0.001) | 5 | 162.1 s | mean +1.98 s, median +1.76 s |

- **With the heat clock on, the guard costs no trades** (all heats do 3 trades + exit either way). The cost is finish time only: +0.2 s in normal traffic, +2 s per heat with a crosser, and that heat avoids a side hit in 41 of 80 seeds.
- **Recommendation (best estimate, planner decides; a setting, so fine after the 20:00 freeze):** `TRADER_CROSS_YIELD=1` in front of the Friday T3 line **only if J47 passes on grass** (holds for a person crossing, no holds for someone walking straight at us or for grass clutter). Without J47, leave it OFF: the sim tracker noise is a model; on the car, the J30/J36 grass clutter gave 15-20 false tracks, and a false crosser means up to 4 s holds on every leg.
- Claude (laptop T2) checkpoint 2026-12-10 16:15 (headless resume run). **Done:** v2 + exit_by benches written up and committed; J47 row added. **Next:** planner decides ON/OFF; J47 on grass; if it passes, add the prefix to docs/FRIDAY_CARD.md T3 (the card owner). **Edited:** no hunter.py / evader.py / event_node.py / trader.py. **Uncommitted:** none of mine (lidar_spine/ and hunter_modes* are not mine). Laptop CPU free.

## 2026-12-10 16:50 - J32 daylight lane runs: readout (Claude Code desktop)
Data: johnny/test_logs/2026-12-10_j32_lane_daylight/ (b876433). README.md has the per-run tables; readout.py recomputes them.
- **The front-camera dropout in the 3-11 m stretch comes with speed.**
  - At ~0.7 m/s (14:42, 14:46, 16:02): 16-18 front lane updates/s, f_conf 0 never longer than 0.3 s, max |lane_y| <= 0.15 m.
  - At ~1.5 m/s (16:14, 16:28, 16:29, all DONE): 3.6-10.8 updates/s (17-18 at 0-3 m), gaps without a front lane of 1.4-2.2 s, max |lane_y| **0.42 / 0.53 / 0.75 m**.
  - 14:20 (two stacks): a 6.6 s gap, |lane_y| 1.01 m.
  - 15:10: 95 lane rejections (the filter bug fixed in 9e565b5).
- **The camera frame rate itself is not in the CSV.** f_off is frozen while f_conf = 0, so we cannot tell missing frames from frames with no lane.
  - Proposal: log a per-camera frame counter in the race CSV.
  - Suspects: motion blur at 1.5 m/s, or the slope / light in that stretch.
- **Turn overshoot.**
  - At 1.5 m/s: TURN at odom 28.91-28.95, stop at 29.23-29.30, so 0.31-0.35 m by odometry in 0.44 s. Johnny measured **0.61 m** real.
  - So the wheels slide ~0.3 m in the hard stop that odometry misses (real decel ~1.8 m/s^2).
  - At 0.7 m/s: 0.11-0.14 m by odometry.
  - Proposal: trigger TURN ~0.6 m before the mark at 1.5 m/s, or brake earlier and softer.

## 2026-12-10 17:45 - Friday card: crossing guard added as O10 (Claude laptop T2)
- docs/FRIDAY_CARD.md Event 4: T3 stays OFF; with J47 PASS it starts `TRADER_CROSS_YIELD=1 TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ...`. New kill-switch row (false holds -> drop the prefix), Open O10, source [32]. No dashboard switch exists for it (env prefix only). test_trader_cross_yield.py 7/7 pass.
- Claude (laptop T2) checkpoint 2026-12-10 17:45 (headless resume run). **Done:** merged origin/sim/event3 + origin/johnny/dev (7253264), card O10. **Next:** nothing runnable on the laptop rows: Evader rollout waits on the SIM REQUEST + J44/J46, crossing guard on J47 + planner, card on the desktop crab gate. **Edited:** no hunter.py / evader.py / event_node.py / trader.py. **Uncommitted:** none of mine (lidar_spine/, hunter_modes* are not mine).

## 2026-12-10 18:15 - Car day summary: cameras, Event 2 race, IMU, turn/finish (laptop planner, with Johnny on the car)
**Logs:** johnny/test_logs/2026-12-10_j32_lane_daylight/ (all race_go csv 14:12-17:00, readout README by hollerith d7f3e10), 2026-12-10_j33_camera_refit/ (calibration + mid-ramp frames). Pi `~/start_race.sh` as used is in johnny/race/start_race_pi_2026-12-10.sh.
- **Cameras upright on the final mount:** start_cameras_wide ROTATE default 0 (82eb0c9). **J33 refit:** front h 0.237 pitch 6.30 yaw -0.49 (d66598d), rear h 0.235 pitch 8.40 yaw -1.25 (86ec715); strip-end cross-checks 4.3 / 4.8 cm. The car sits ~2 deg nose-up (IMU pitch +2.0) = the front/rear pitch difference.
- **Race stack rules (cause of the first veers):** exactly ONE race stack; the dashboard (`--enable-drive`) holds the Nucleo port and kills base_node, and `start_all.sh` restarts it -> use `NO_DASHBOARD=1`. Restart the cameras before a race: the front N60 degraded to 13 fps / 1199 bad frames after ~2 h (restart fixed it).
- **Lane filter fix 9e565b5:** process noise sigma_crab .08, gyro drift .3 deg/s, re-lock 1.5 s / .25 m (it rejected 110+ agreeing frames after a 2 s dropout). With it: 50 % DONE 75 s max |y| 0.15-0.23 m; 100 % DONE 39.2 s.
- **Speed-dependent dropout (hollerith readout):** at 1.5 m/s the front lane updates collapse to 3.6-10.8/s in the 3-11 m ramp stretch (17-18/s at 0.7 m/s), 1.4-2.2 s gaps, drift up to 0.75 m. Parked there: both cams conf 0.70. Exposure knob is ignored while streaming (camera auto-regulates; road mean 123 at exp 5..400, no clipping). **Friday speed: 80 % unless the morning 100 % run holds the stretch within ~0.3 m.** Tool: johnny/race/exposure_sweep.py (7342be7).
- **IMU outage 15:16:** BNO055 sent H/R/P 0.0, CAL 0/0/0/0 with VALID=1 after the board was opened/closed repeatedly -> spiral. Full power-cycle (battery + USB) fixed it. race_go now shows the IMU in --check and refuses to arm on NO IMU / STUCK (f82cd84). Raw tool: johnny/diagnostics/imu_raw_check.py (needs the port free).
- **Turn/finish:** `target_overshoot_m` 0.4 was deliberate; odometry repeats within ~1 cm run to run (real +-~0.2 m). Coast model set to the measured car (uphill 0.31 m @1.50, downhill 0.25 m @1.75; 575d3fe) so it no longer creeps 0.25 m past; Pi start_race.sh: course_length 28.08, target_overshoot 0.0, finish_odom_extension 0.50 (cross the finish at full speed). **Not yet run with the new coast model.** The camera never reported the black turn tape (f_tape None all day): morning check decides `use_confirmed_tape`.
- **E2 encoder repaired on the Pi (9136cfd, both encoders again, signs [1,-1]):** odometry changed after the turn tuning -> re-check the turn stop distance in the morning run.
- Servo snap returned once per run (front more), corrected by the loop; servo signal levels differ (one 3.3 V, one 5 V): make them equal before Friday.


- Claude (laptop T2) checkpoint 2026-12-10 18:30 (headless resume run). **Done:** merged origin/sim/event3 (5e791ea); docs/FRIDAY_CARD.md Event 2 updated from the 18:15 car-day summary: race line = Pi start_race.sh of 12-10 with LANE=true SPEED=0.8 written out (course_length 28.08, target_overshoot 0.0, finish_odom_extension 0.50, heading_fallback + tile_seams true, use_confirmed_tape false; every arg checked declared in race_car.launch.py), one-stack + camera-restart + IMU STUCK power-cycle notes, morning re-check of the turn stop (coast model 575d3fe, E2 encoder 9136cfd). Open: O3 now 0.8 vs 1.0 (morning run), O4 closed by J33, new O11 use_confirmed_tape, O12 course 28.08 vs 28.96 (card uses 28.08; Johnny confirms). **Next:** crab gate (desktop) and J rows; Evader rollout still waits on the SIM REQUEST + J44/J46. **Edited:** no hunter.py / evader.py / event_node.py / trader.py. **Uncommitted:** none of mine (lidar_spine/, hunter_modes* are not mine).

## 2026-12-10 20:40 - Tonight: robust Friday play, desktop jobs before the Event 3/4 grass session (laptop planner)
- Johnny: Event 3 + 4 on the car tonight; daylight items (race speed O3, tape O11, exposure, turn stop after E2 repair) Friday morning.
- **Friday = the robust line only.** Stay OFF unless their gate/car test passes: crab dodge (O9), crossing guard (O10/J47), camera gate (J41), clutter filter (O5: only if J36c + J30 pass tonight). No new levers tonight.
- Desktop jobs sent (one heavy job at a time, RAM low):
  - "MPPI advantage" session: A) freeze check of johnny/dev HEAD (colcon tests + headless launch of every FRIDAY_CARD line; last PASS 09:12 predates 10a377e/5261dd2/9e565b5/575d3fe/f82cd84/9136cfd). B) trader2d regression of the exact Friday Trader line (exit_by 180, blocked_close 0.1, wait_clear 3.0, crab/cross OFF): 2 rivals s0-39, 1 rival s0-19, parked rival 4 posts x s0-4 -> "expected on the car" table (trades by 3:00, exit time, cycle s).
  - "R1" session: match2d Hunter 1.6 vs 1.2 (vs strong_hybrid tall + typical, n>=60), then Evader 1.2 vs 1.5 (O1).
- Car tonight, in order: J37 post fit -> J45 dock line -> stuck-post box -> 3 full Trader heats (exit before 3:00) -> J36c (clutter, disarmed) -> J30 Hunter -> J44 at 1.6 (fallback 1.2) -> J29 Evader at the J44 speed. Stop the race stack first; one stack only.

## 2026-12-10 20:50 - Evening pre-flight of johnny/dev 730cbf0 (Claude laptop T2)
Laptop test run on Windows (no ROS), on the merge of origin/sim/event3 + origin/johnny/dev.
- **robot_hardware 52/52 pass.** **robot_navigation 406 pass, 2 fail**, and the Trader tests are in the passing ones. **robot_perception 76 pass, 9 fail.** **Dashboard 30 pass, 1 fail**: test_event3_every_background_program_gets_the_workspace fails on Windows only (bash + file lock), not a car problem.
- **All 11 failures are old test expectations, not car bugs.** They are the 2 navigation test_camera_geometry subtests (horizon 85) and the perception tests test_calibrate_lane_camera j19, test_field_lane and test_tile_seams. They pin the old J19 mount (h 0.205, front tilt 10.7, horizon 85) or score old recorded frames with the J33 calibration (d66598d / 86ec715: front horizon 131, h 0.237).
  - Fix after Friday: pin the J19 calibration inside those tests. The perception ones are lane files, so not Claude's.
- **Side finding, no Friday effect:** robot_description `load_cameras` reads only the top-level `camera_height_m` (0.205) and `focal_length_px` (499). It ignores the J33 per-camera `camera_height_m` / `focal_x_px` / `focal_y_px`, which lane.py does read. race_node uses only `lens_to_edge_m` from it (an x offset), so the Event 2 braking is unchanged. Only the CoppeliaSim camera render keeps the old height.
- **Friday card values checked again:** buzzer GPIO26 = the beeper_node / game_car default, `beeper_dry_run:=false` is on all 3 game lines and in the dashboard event_runner, drive_setup.json still has `min_moving_throttle_grass` 0.21 after 9136cfd. Card unchanged.
- Claude (laptop T2) checkpoint 2026-12-10 20:50 (headless resume run). T1 has no runnable row (J35/J37/J38/J45 are on grass), so this run did T2. **Done:** merged origin/sim/event3 + origin/johnny/dev (730cbf0), evening pre-flight above. **Next:** the crab gate (desktop), the J rows, and the Evader rollout SIM REQUEST + J44/J46. **Edited:** no code. No hunter.py / evader.py / event_node.py / trader.py. **Uncommitted:** none of mine (lidar_spine/ and hunter_modes* are not mine).

## 2026-12-10 20:50 - Freeze check of johnny/dev 730cbf0 (planner Job A; Claude Code desktop)
- **Launch: PASS.** All 12 FRIDAY_CARD.md lines start headless, including the new race line (course 28.08, speed_fraction 0.8, ...) and the T3 line with TRADER_EXIT_BY=180. Process deaths are the same as at 09:12: no serial port, no gpiod, or the shutdown SIGINT.
- **Tests (pytest; colcon test ran 0 tests via setup.py):**
  - robot_hardware 52/52, robot_bringup 14/14.
  - robot_navigation 6 failed / 419 after 34881e4 (my crab stub fix).
  - robot_perception 9 failed / 77.
- **All failures are ROS-only tests the Windows runs skip, none in launch or runtime:**
  - stale stubs: heading_race `cmd` is a 2-tuple since e213684; simulation_referee has no `.friday` since 0e279fc;
  - J19-pinned camera tests vs the J33 refit (d66598d / 86ec715): camera_geometry, calibrate_lane_camera j19 tape centres 1.01/2.04 vs 0.993/1.975 m, field_lane, tile_seams.
- The J33 ones need a decision from the race owner: does the refit change lane output on the J19/J21 frames? I did not fix race code.
- Details: johnny/test_logs/2026-12-10_freeze_check/README.md.
- **Rerun on 741635f** (planner's J19-config pins; its own clean colcon build, simq 1210-205916):
  - robot_perception **84 passed, 0 failed** (+ 1 xfail, 74 subtests).
  - robot_navigation **6 failed / 419**, not the expected 3:
    - 3 x simulation_referee (sim-only, left as is).
    - test_heading_race: the stub now gets past `cmd`, but `BaseNode.drive` (base_node.py:285) reads `crab_rear_scale` (J40b), which the stub does not have.
    - test_camera_geometry (front + rear subtests): this robot_navigation test is not pinned to the J19 config yet. Horizon row 131 vs 85 (front), 115 vs 114 (rear).
- **Rerun on 0c5fdfb** (simq 1210-210337, clean build): robot_navigation **4 failed / 419**.
  - camera_geometry passes now.
  - 3 x simulation_referee (sim-only, left as is).
  - test_heading_race: the stub lacks `reason`, which base_node.py:332 reads on every drive() (the 12-09 sticky-reason fix). Traceback sent to the planner; base_node not patched.
- **f7fcf65:** test_heading_race 12/12 pass (on the clean 0c5fdfb build; f7fcf65 changes only that test). **Freeze green** apart from the 3 sim-only simulation_referee failures.

## 2026-12-10 21:00 - Event 4 Friday line regression, 730cbf0 (planner Job B; Claude Code desktop)
**Expected on the car tonight** (Friday T3 line, 3:00 heat). The trader2d trade cycle is 19.7 s; the car's measured cycle is 25.5-26 s (James's E4N run). exit_by times the car's own cycles, so on the car expect about the same exit time and occasionally one trade fewer.

| Situation | Trades by 3:00 | Exit time | Cycle (STAGE_STOP -> DEPART_COMPLETE) |
|---|---|---|---|
| 1 moving robot | 3 (sim 20/20) | ~2:25 (sim median 143 s, max 155) | car 25-26 s (sim 19.7) |
| 2 moving robots | 3, sometimes 2 (sim mean 2.6) | ~2:45 (sim median 166 s, max 172) | car 25-26 s (sim 19.7, max 24.6 when shunted) |
| robot stuck in a post + 1 moving | 2, sometimes 3 (sim mean 2.25) | ~2:45 (sim median 165 s, max 171) | car 25-26 s |
| any | **never after 3:00**: exit by 180 s in 80/80 sim heats | | |

trader2d realcar `fri_real` with the card's env (TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1, wait_clear 3.0, occupied wait 25 s, crab OFF, cross_yield OFF, 1.0 m/s, grass floor 0.216); simq 1210-204743. Files: johnny/event4/test_logs/2026-12-10_friday_line_regression/.

| Arm | Heats | Trades mean (0/1/2/3/4) | Exit by 180 | Exit median / max | Timeouts | Struck / routed / own runs | Stalls > 20 s | Cycle median (max) | Beep-to-beep median (min-max) |
|---|---|---|---|---|---|---|---|---|---|
| 2 moving rivals, s0-39 | 40 | 2.62 (1/2/8/29/0) | 40/40 | 165.5 / 171.5 s | 0 | 24 / 9 / 0 | 9 (all WAIT_POST 21-25 s = the occupied wait) | 19.7 (24.6) s | 47.1 (42.8-56.9) s |
| 1 rival, s0-19 | 20 | 3.00 (0/0/0/20/0) | 20/20 | 142.8 / 155.2 s | 0 | 0 / 0 / 0 | 0 | 19.7 (20.4) s | 44.8 (40.6-64.5) s |
| parked in post (4 x s0-4) + 1 moving | 20 | 2.25 (0/0/15/5/0) | 20/20 | 164.5 / 170.9 s | 0 | 1 / 1 / 0 | 10 (the 25 s wait at the stuck post) | 19.7 (19.9) s | 42.7 (40.8-116.8) s |

- **vs 14:20 (80/80 exit by 180, latest 173.9 s, 2.59 trades/heat):** no regression. Exit by 180 is 80/80 again, the latest exit is 171.5 s, and the traffic arm averages 2.62 trades.
  - The trader2d cycle is 19.7 s, as before. The 25.5-26 s figure is James's CoppeliaSim/car cycle, which exit_by now measures.
- **vs 08:50 (stuck-post attempt 40/40): the attempt now comes in 14/20 heats. This is the exit clock working, not a regression.**
  - In all 6 heats without an attempt, the stuck post was last in the plan.
  - Five of them had already made 3 trades (3rd beep at 119-128 s), and exit_by skipped the last post: exit at 140-149 s with 3 trades.
  - One (s3, post_4) waited 25 s at the stuck post at 113 s, then was skipped and exited at 149 s with 2 trades.
  - 08:50 ran without TRADER_EXIT_BY: exit median 209 s, max 220. With the clock, all exit by 171 s.
- **Known worst case:** 2 rivals s7 has 0 trades and exits at 142.8 s after waits at busy posts (the same s7 as 14:20). In s9 and s10 the first beep comes only at 101-106 s.
- Contacts: struck runs (rivals driving into us while we wait) are scripted traffic; trader2d's rivals do not avoid us. We never touched a block, post or wall.

## 2026-12-10 21:10 - Planner: Job B accepted, no change to exit_by for a last stuck post (laptop planner)
- Friday Trader line confirmed on 730cbf0 (SHARED_NOTES 21:00): 80/80 exit by 180 s, 0 timeouts, 0 block/post/wall contacts.
- The stuck-post attempt is skipped in 6/20 cases only when that post is last and exit_by fires. Five of those 6 already had 3 trades by 119-128 s. **Decision: keep it as is** (robust play, no new levers tonight). A beep at a blocked post scores no trade, and leaving early is safer than gambling on the 3:00 clock.
- Tonight's car heats: compare with the 21:00 table (1 rival: 3 trades, exit about 143 s; 2 rivals: about 2.6 trades, exit about 166 s). The car's cycle is about 26 s against the sim's 19.7 s, so expect car exits to come later. Still pass if every heat exits before 3:00.

## 2026-12-10 21:50 - EVENT 4 BUG: a robot in a post is never `occupied` on the car (Claude laptop T1)
- **Bug:** the occupied wait and `TRADER_BLOCKED_CLOSE` have never fired on the car.
  - `tracking.Tracker` marks every track within 0.754 m of a post centre as `known_post` (0.5*hypot(0.812, 0.406) + 0.3).
  - `game_core.occupied` skips `known_post` tracks. It looks within 0.45 m of the opening, which is 0.203 m from the centre, so the whole disc is inside the known_post circle.
  - A robot docked in a pocket is a blob at its rear face, ~0.45 m from the centre, so it counts as part of the post.
  - trader2d hands the Trader oracle tracks with `known_post=False`, so no bench saw this.
- **Bench, the 21:00 Friday-line regression with the car's rule:**
  - Robot parked in a post: **8/20 exit, 12 never exit** (stalls of 250-400 s in GO_TO_POST at the post or in EXIT), 1.50 trades, 0 attempts. The 21:00 table (occupancy working) had 20/20 and 2.25.
  - 2 rivals: 2.75 trades, routed (at-fault) contacts in 12 runs vs 2.62 trades and 9 runs.
  - 1 rival: unchanged.
- **Fix fe4fa5e, default OFF:** game_car `post_occupied_outward_m:=0.10` also counts a known_post track that is >= 0.30 m out from the centre along `outward` (past the opening line, where no wall of the U is).
  - New test `robot_bringup/test/test_game_occupied_scan.py` (scan -> cluster -> Tracker -> GameCore): docked robot old `[]`, fix `[post_1]`; empty post never occupied (15 poses); 4/4 pass, test_game 14/14.
  - The Pi needs `colcon build --packages-select robot_bringup`.
- **Car check: J48** (DISARMED, 5 min, before EVENING_TESTS 3c).
- **Decision row for the master planner (TASKS Open):** recommend ON for Friday if J48 (b) passes. My estimate: ON even without J48, since with occupancy working the line is the one every Event 4 bench tested.
- **Risk:** grass clutter or a passing robot within 0.45 m of an opening now makes the post occupied. That costs a wait or reorder, not a contact.
- Files: johnny/event4/test_logs/2026-12-10_known_post_occupancy/.
- Claude (laptop T1) checkpoint 2026-12-10 21:50 (headless resume run; T2 was checkpointed 20:50, < 30 min at start).
  - **Done:** merged origin/sim/event3 + origin/johnny/dev (746324b); checked the EVENING_TESTS Event 4 commands against the code (all flags and args exist, the T1 log line matches); the bug above + fix fe4fa5e + J48 + planner row.
  - **Next:** planner decision; if ON, FRIDAY_CARD T2 + EVENING_TESTS 3c (owned by the card/doc owners, not edited by me).
  - **Edited:** game_core.py / game_adapter.py / game_car.launch.py (robot_bringup, not hunter/evader/event_node/trader), so no cherry-pick is needed for sim/event3 unless the planner wants it.
  - **Uncommitted:** none of mine.


## 2026-12-10 23:10 - J36(c) readout: the LiDAR plane hits the grass ~3.7 m ahead (laptop planner)
- Bag: Pi ~/test_logs/j36c_20261210_225435 (/scan, /perception/tracks, /tf). The car stood still and nobody was in the field. Share of rays that return, by direction (car frame):
  ahead (-20..20 deg) 88 %, median 3.75-4.1 m; right -90: 4.8 m; front-left +50: 7 m; left +90: ~10 m (the cinder blocks). There is a continuous ring
  at the same range across 100+ deg, which is ground, not objects. That means the scan plane tilts ~2.5 deg down (atan(0.163/3.75)), tilted more to the right.
- Effect: **the LiDAR is blind beyond ~4 m straight ahead on this grass.** The person walking in from 12 m was not seen until ~4.7 m (tracks 123 s).
  The ground ring is the "clutter" (12-09 J30 phantom Hunter at 2.7 m, J34 15-19 % valid), and it can also make the Trader's lane_busy say "post occupied".
- Live check at 23:05 at the car's current spot: ahead 3.2 m (~2.9 deg down), left 4.1 m, right clear. The ring depends on where the car stands (terrain) and on the mount.
- Fix = hardware: level the LiDAR (shim the front up ~2.5-3 deg, about 5 mm per 10 cm of mount). The new tool `johnny/diagnostics/lidar_level_check.py` (1713765) prints the ring per direction live.
  Target: no ring within ~10 m ahead / +-50 deg in the open field, and NOT tilted up (> ~1 deg up at 12 m passes over a 0.30 m robot).
- Clutter filter: stays OFF. It hides symptoms; the level mount removes the cause. Re-run J36(c) after levelling: pass = person tracked by >= 8 m.

## 2026-12-11 00:05 - Tracker ground cut for the downward LiDAR cone (ef1e77d, default off; Johnny asked for it) (laptop planner)
- Johnny + James: the car's top deck slants nose down, and the LiDAR is mounted upside down. Fitting the J36(c) bag gives a **cone ~1.3 deg down all round + ~0.9 deg nose down** (not a flat tilt), so the beam meets the grass at 3.7-6 m in every direction.
- `tracker_ground_cut:=true` on game_car (tracking.GroundRing): every scan fits d(b) = c + p cos b + q sin b to the farthest return per 5 deg bin (robust, objects drop out of the fit). Returns at or beyond the fitted ground range minus 0.8 m are dropped before clustering.
- Replay of the J36(c) bag: empty field **54 -> 3 tracks per scan** (the 3 = the cinder blocks at 10 m), and the person is still tracked (4.6 m, then standing at 7.9 m). Margin 0.5 left 2 ground fakes ahead; 0.8 and 1.0 leave none.
- Limit: nothing beyond the ring is visible (ahead ~4-5 m) unless the mount is levelled. The cut removes fake objects; it adds no range.
- Pi: pulled + built (robot_perception, robot_bringup). Next: J36(c) live with `tracker_ground_cut:=true` (clutter filter off). If it passes, it goes on the Hunter, Evader and Trader T2 lines. The Trader's "post occupied" comes from the same fake tracks.

## 2026-12-11 00:20 - J36(c) live with tracker_ground_cut:=true: near field clean, straight ahead still blind past ~4.7 m (laptop planner)
- Bag: Pi ~/test_logs/j36c_groundcut_live (with /beep). Live script /tmp/j36_live.py, beeps 1/2/3; log ~/logs/j36g_live.log. Car disarmed.
- Empty minute: 11 tracks/scan. All but 2 are a dense arc **10.3-12 m out at +52..+88 deg (left)**, static the whole run. The fit says the plane is nearly level there, so this is either something real or rising ground on the left (Johnny to say what is there).
  Front-right: one fixed spot 4.4 m @ -34 deg (a bump; a range-scaled margin of 0.18*R removes it).
- Fitted here: cone 1.0 deg down, 0.3 nose down, 0.9 left UP (not the J36 spot's numbers: the terrain under the wheels changes it).
- Walk-in straight ahead from 12 m: **first seen at 4.7 m dead ahead** (t845). The "detected" double beep at 12.9 m @ 79 deg was the left arc, not the person (false trigger).
  Standing at 4.3 m: tracked 100 %. Walking out toward +30 deg: tracked out to 10.7 m (the beam reaches farther on that side).
- Verdict: the ground cut removes the near-field grass fakes, but **ahead the LiDAR cannot see past ~4.5-5 m** (ground plus margin). Only a physical fix gives range: shim the LiDAR nose up ~1.5 deg. Ground cut stays OFF on the card until after the shim and a re-run.

## 2026-12-11 01:30 - LiDAR grass-dot filter /scan -> /scan_filtered (4e9a7f2; Johnny asked for it) (Claude laptop T1)
- robot_perception.scan_filter + scan_filter_node, started by start_all.sh (NO_SCAN_FILTER=1 skips). Keeps clumps (smooth runs of consecutive beams, enough points for the range), drops sparse/jagged dots and small clumps that were not there in the previous scan (shifted by the car's turn from /odometry/filtered). Live params: `ros2 param set /scan_filter <name> <value>`.
- Nothing consumes it by default: tracker opt-in `game_car.launch.py tracker_scan_topic:=/scan_filtered`. base_node safety stays on raw /scan. Dashboard LiDAR view draws the removed returns red.
- Bag replays: car still (J36c 12-10/12-11) the grass ring is smooth + steady (2-27 point runs at 4-7 m) and is KEPT (91-97 % of points kept); this filter does not replace the ground cut. J30 driving: ~40 % fewer blobs, all drops 3-12 m out, none within 3 m; at 7-12 m it also drops 2-3 point clumps (where a far Evader would be) while moving.

## 2026-12-11 00:40 - Johnny: Nisarg's Trader pre-staging removed from the robot (bd57a69) (laptop planner)
- Johnny: remove Nisarg's strategies from the robot ("messing up our tests"); for decisions, use only simulations Johnny or James ran. Nisarg's only robot-code commit is dc0ea24 (12-03, Trader pre-staging waypoint 2.0 m out on the staging axis).
  It is woven into the Trader (holding points, perception-timeout retry), so it is switched OFF rather than cut out: `prestage_setting()` now defaults to None, and the Trader drives straight to staging as before dc0ea24.
  `TRADER_PRESTAGE=2.0` in front of T3 brings it back. Pi pulled + built.
- Consequence: every Trader bench since 12-04 (incl. the 21:00 Friday-line table) ran with prestage 2.0. Those numbers are no longer the Friday line. The car's tonight dock drill is the test now.
- Friday card: T3 line unchanged (no TRADER_PRESTAGE = off). Kill switch if docking gets worse (shunting at staging): `TRADER_PRESTAGE=2.0 ` prefix.

## 2026-12-11 03:00 — Handoff to Johnny's laptop: LiDAR filter + J45 dock night (Claude Code)

What is on johnny/dev now (all pushed; the Pi is on the same commit):
- **Scan filter** (`robot_perception scan_filter_node`, started by `start_all.sh`, off with `NO_SCAN_FILTER=1`):
  `/scan` -> `/scan_filtered`, drops grass speckle and the slanted ground ring (IMU-aided, margin 0.18), keeps all
  points within 3 m. Status JSON on `/scan_filter/status`. Tracker uses it only with
  `game_car.launch.py tracker_scan_topic:=/scan_filtered`; base_node's safety stop still uses raw `/scan`.
- IMU lift test (12-11): nose down = -R, left side down = -P (chip turned 90 deg) -> filter imu_swap=True, signs -1.
- Dashboard: LiDAR software yaw buttons, filter view (removed points red). `/imu/tilt` from base_node and dashboard.
- `game_go --go` listens 5 s. `min_moving_throttle_grass` 0.21 -> **0.35** (Johnny; 3 stalls at 0.21 on grass).
- Trader drill switches (default off, match unchanged): `TRADER_NO_REORDER=1`, `TRADER_LOG_BUSY=1` (prints which
  track made the lane "busy").
- J45 drill script + tools: `johnny/event4/j45_tools/` (README). Logs: `johnny/event4/test_logs/2026-12-10_evening/`,
  `2026-12-11_filter/`, `johnny/test_logs/2026-12-10_evening_event3/` (bags stay on the Pi, `~/test_logs/`).
- Best runs / rollback: `docs/BEST_RUNS.md` (Event 4 best = J45 02:22 with the filter).

Results tonight (J45, one practice post):
- Filter cut the false "post occupied" wait from 16-40 s to 2-6 s, but it still fires at ~1 s on most runs.
  Cause not found yet: next run with `TRADER_LOG_BUSY=1` will print it.
- Never beeped: safety on stops at ~10 cm (beep needs 3-7 cm); safety off runs were spoiled by stalls / the false wait.
- With prestage ON (all J45 runs tonight, before bd57a69), starting ~2.2 m out put the prestage point (2.8 m from the
  opening) behind the car -> left loop. Prestage is OFF by default since bd57a69 (00:40 entry above), so that loop is gone.

**OPEN / blocking (03:00):**
1. **LiDAR blind over laser-frame +120..+180 deg (car front-left)**: 0 returns in 2380 beams, driver restart did not
   help, health OK. Physical: something within ~5 cm of the window, or dirt. j45_dock.sh aborts on it.
2. `johnny/config/lidar_mount.json` on the Pi has `yaw_rad 3.141593` (180 deg), **uncommitted**; earlier tonight it
   was 90 deg from the dashboard. Confirm which is right (was the LiDAR rotated?) before committing.
3. Pending tests: J45 beep (safety off), J48 occupancy, stuck post, 3 Trader heats, J30 on /scan_filtered (+ why J30
   never shot), J44 1.6 m/s, J46 timing, J29 evader.


## 2026-12-11 03:15 - J45 02:54 crash readout + Event 4 grass changes (3501402) (laptop planner, Johnny on the car)
- 02:54 run (safety:=false, throttle floor 0.35, prestage off): DOCK at 8.0 s, but the 0.35 floor drove the 0.08 m/s creep at ~0.23 m/s through the 3-7 cm beep window (no beep). Inside the pocket the post fit lost alignment, then REALIGN sent a forward-only goal to staging BEHIND the car, and it drove up the back wall (Johnny caught it).
  The same run also waited ~60 s on "post occupied": TRADER_LOG_BUSY shows clutter tracks INCOMING at 3.4 m/s.
- Johnny's decisions: throttle floor 0.30. Be less conservative about busy posts (few robots dock).
  Beep rule = two wheels inside the pocket (STRATEGY.md), so 3-7 cm was our own tuning, not the rule.
- Landed (3501402, Pi built): min_moving_throttle_grass 0.30; beep window 0.03-0.12 m (front wheels inside below ~0.146 m; the creep reflex stop at ~0.10 m now beeps); inner dock tolerances 0.08 m / 0.25 rad (no REALIGN into the wall); tracks > 2 m/s never block; INCOMING_S 8 -> 3 s.
- Next: J45 with safety ON (creep 0.10), one dock. Pass = BEEP, no wall contact.

## 2026-12-11 03:10 - Pre-staging OFF vs TRADER_PRESTAGE=2.0, paired (planner Job C; Claude Code on Johnny's desktop)
**Recommendation: put `TRADER_PRESTAGE=2.0` back on the Friday line.**
- **Contacts:** OFF backs up about once per dock (0.6-0.7 m, blind) right before staging. With 2 robots on the field, heats where a rival hit us while we stood still go from 24 to 38 of 40 (paired p 0.001), and contacts while we drove from 9 to 27 (p 0.001). With 1 robot, OFF has 9 struck heats where 2.0 has 0 (p 0.004).
- **Trades:** OFF gains only in the 2-robot arm, 105 -> 112 trades (8 heats more / 1 fewer, p 0.04). The other arms are the same.
- **Exit:** 80/80 heats exit by 180 s with either setting.

**Expected on the car, prestage-OFF line (as now on the robot, bd57a69).** The car's cycle is 25-26 s, not trader2d's 19.2 s, and exit_by times the car's own cycles.

| Situation | Trades by 3:00 | Exit time | Backing up before staging |
|---|---|---|---|
| 1 moving robot | 3 | ~2:22 (sim median 141.6 s, max 155) | ~1 per post, ~0.7 m, ~2 s |
| 2 moving robots | 3, rarely 2 (sim 2.80) | ~2:45 (sim median 165 s, max 173) | ~1 per post |
| robot stuck in a post + 1 moving | 2, sometimes 3 (sim 2.25) | ~2:42 (sim median 162 s, max 172) | ~1 per post |
| any | never after 3:00 (80/80 in sim) | | |

trader2d realcar `fri_real`, Job B line (TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1, wait_clear 3.0, occupied wait 25 s, crab and cross_yield off). Paired seeds, johnny/dev 277304e, simq 1211-024932. Files: johnny/event4/test_logs/2026-12-11_prestage_ab/.

| Arm | Prestage | Trades (dist 0/1/2/3/4) | Exit by 180 | Exit median / max | Timeouts | Struck / routed / own heats | Reverses before staging (per dock; heats; metres) | STAGE_STOP entries per dock | Dock STAGE_STOP->BEEP median (max) | Cycle median |
|---|---|---|---|---|---|---|---|---|---|---|
| 2 rivals s0-39 | **off** | 2.80 (1/2/1/36/0) | 40/40 | 165.3 / 172.7 s | 0 | **38 / 27 / 2** | **1.00; 39; 75.2 m** | 1.02 | 5.2 (9.8) s | 19.2 s |
| | 2.0 | 2.62 (1/2/8/29/0) | 40/40 | 165.5 / 171.5 s | 0 | 24 / 9 / 0 | 0.05; 3; 3.5 m | 1.02 | 5.7 (10.5) s | 19.7 s |
| 1 rival s0-19 | **off** | 3.00 (20 x 3) | 20/20 | 141.6 / 155.3 s | 0 | **9 / 6 / 0** | **1.03; 20; 42.7 m** | 1.08 | 5.3 (5.8) s | 19.2 s |
| | 2.0 | 3.00 (20 x 3) | 20/20 | 142.8 / 155.2 s | 0 | 0 / 0 / 0 | 0; 0; 0 | 1.00 | 5.7 (6.4) s | 19.7 s |
| parked 4 posts x s0-4 + 1 moving | **off** | 2.25 (15 x 2, 5 x 3) | 20/20 | 162.3 / 172.0 s | 0 | **12 / 7 / 0** | **1.04; 20; 32.4 m** | 1.09 | 5.3 (6.0) s | 19.2 s |
| | 2.0 | 2.25 (same) | 20/20 | 164.5 / 170.9 s | 0 | 1 / 1 / 0 | 0; 0; 0 | 1.00 | 5.7 (6.0) s | 19.7 s |

Paired off vs 2.0 (sign test):

| Arm | Trades more / fewer | Struck only-off / only-2.0 | Routed | Exits earlier / later |
|---|---|---|---|---|
| 2 rivals | 8 / 1 (p 0.039) | 16 / 2 (p 0.001) | 22 / 4 (p 0.001) | 25 / 15 (p 0.15) |
| 1 rival | 0 / 0 | 9 / 0 (p 0.004) | 6 / 0 (p 0.031) | 16 / 4 (p 0.012) |
| parked | 0 / 0 | 11 / 0 (p 0.001) | 7 / 1 (p 0.07) | 14 / 6 (p 0.12) |

- **Why (1-rival s0 trace):** without the waypoint, the follower arrives near staging 15-20 deg off the staging heading (e.g. 117 deg vs 135 deg at post 1). It then reverses about 0.65 m, for about 2 s in GO_TO_POST, and comes back in on the heading.
  - That is the S1 "MPPI shunting near staging" which the pre-staging waypoint was added for (trader.py comment at PRESTAGE).
  - The reverse is blind (front-only LiDAR) and happens right at the post opening, where rivals arrive and leave.
  - With 2.0, the car lines up on the post axis 2 m out and drives straight in: 0 reverses in 1 rival and parked, 5 in 210 docks overall.
- **What OFF gains:** about 0.5 s per dock (5.2-5.3 vs 5.7 s STAGE_STOP->BEEP), a 0.5 s shorter cycle, and about 1 s earlier exits. In 2 rivals that adds 7 trades over 40 heats.
- **Caveats:**
  - trader2d's rivals do not avoid us, so struck counts are pessimistic in absolute terms. The paired difference still comes from the reversing.
  - Whether the real car also arrives 15-20 deg off without the waypoint depends on goal_follower on grass. Tonight's prestage-OFF car heats answer that: watch for a back-up right before each staging stop.

## 2026-12-11 03:50 - Root cause of tonight's J45 failures: odometry read half (E2), back to E1 (f9ab768) (laptop planner, Johnny on the car)
- Grass push test (car disarmed, /wheel/odometry): 1.00 m pushed -> 0.47 m. Raw Nucleo telemetry for the same ~1 m move: **E1 5665 counts = 0.98 m, E2 2802 = 0.49 m (half) with 1418 invalid edges (X2)**. The board reports **FW 9** (the E2 repair notes need FW11).
- odom_encoder both: the slip rule (> 10 % disagreement -> trust the lower axle) picked E2 every time. J45 runs 3 and 4: the car believed it was 0.7 m short of staging while at the post entrance. The safety stop held it at the right arm, and the post's own arms looked like robots in the lane.
- Fix: odom_encoder e1 (the encoder of 12-10's race tuning). J39 is NOT fully done: E2 needs FW11 + a clean A/B before "both" can come back.
- Also tonight: tracks within 1.3 m of our car never block a post (nose dip, cfb8e8e); tracker_post_margin 0.6 for the Event 4 drill (f9e64cc); grass floor 0.26 -> 0.38 at lock (d7544d2); beep 0.03-0.12 m, fast tracks ignored, INCOMING 3 s (3501402); post_localize:=false in the drill (heading jumped 230 deg with it on; root cause not yet proven).

## 2026-12-11 04:05 - Hand-push dock calibration (Johnny's idea): LiDAR post fit is accurate to ~1.5 cm all the way in (laptop planner)
- Car disarmed and pushed into the practice post 4 times. Logged per scan: post fit, E1 odometry and IMU heading. Logger /tmp/dockpush.py on the Pi; log ~/ETE-4851-Project/johnny/event4/test_logs/2026-12-11_j45/dockpush_0354.csv.
- Fit vs tape (nose to back wall): straight 5.4-5.7 cm vs 5.1 cm (+0.5); straight 14.7 cm vs 13.3 cm (+1.4); angled 17 deg 6.9-7.9 cm vs 2 cm (the near nose corner is closer than the nose centre the fit reports); one short hold 6.6 cm vs 3 cm.
  **The fit stays good to ~5 cm from the wall** (1-2 bad scans per push), so pushed slowly the fit does not drop out. Run 5's DOCK_WAIT_PERCEPTION has another cause (open).
- The fit reads 0.5-1.5 cm long straight, and up to ~5 cm long at the corner when angled > 10 deg. Keep the beep window's lower end >= 0.04 m (fit), so the real gap stays >= ~1 cm when angled.
- IMU heading follows the fit yaw (push 2: IMU -17.4 deg, fit -15.5 deg). E1 read 7-8 % less than the fit's travel on two pushes (1.034 vs 1.117 m; 0.878 vs 0.957 m), but 0.98 m per 1.00 m on the 03:45 push: probably hand-push skid. Calibration left as is.

## 2026-12-11 04:25 - J45 04:06: no dock because the EKF heading was 13 deg off; EKF heading now IMU-only (8ec861a) (laptop planner)
- Run from 4 m (dock creep 0.14, creep reflex 0.15, E1 odometry): reached staging at 12 s, then DOCK_WAIT_PERCEPTION for 12 s and a perception timeout. Because this run had no 45 s cap, the Trader then drove ~18 m toward post_2.
- My parallel LiDAR fit (/tmp/dockpush_ros.py, log dockassist_0406.csv) saw the post the whole wait: nose->wall 0.85 m, lateral 0.00, **car 17 deg crooked**. The Trader's map pose said 3.8 deg. PostLocalizer searches +-12 deg around the map pose, so it never fit and no tags came.
  The yaw change from start to staging: raw IMU ~18 deg, LiDAR fit ~8 deg, EKF ~3 deg.
- Fix (Johnny: trust the IMU): ekf.yaml odom0 vyaw off, so heading comes from imu0 alone and the wheels give vx/vy. Bringup tests pass; Pi built. The drill now has a 45 s cap (--max-s 45).
- Correction: the "FW=9" the board reports is the old label. FW11 was flashed on 12-09 and still reports 9 (SHARED_NOTES 2026-12-09). E2 = bad encoder or cable, not firmware.

## 2026-12-11 04:45 - Night close-out (laptop planner): what changed, what is open, desktop sims from tonight's data
**State on the car (Pi = origin johnny/dev, built):**
- Odometry **E1 only** (E2 counts half: bad encoder/cable). EKF heading **from the IMU only**.
- Grass throttle floor **0.26 straight -> 0.38 at full lock**.
- LiDAR yaw pi confirmed (box test). LiDAR cone ~1-1.3 deg down + nose down: blind beyond ~4.5-5 m straight ahead on grass. A physical shim (front up ~1.5 deg) is still open.
- Trader (Event 4), all landed tonight:
  - prestage OFF; dock creep 0.14 m/s (Friday T1 needs `safety_creep_mps:=0.15`);
  - DOCK starts within 0.20 m / 0.20 rad; no REALIGN inside 0.35 m; beep when the LiDAR fit says the front wheels are inside (<= 0.12 m);
  - tracks > 2 m/s or within 1.3 m of us never block; INCOMING 3 s; 1 s busy debounce.
  - Drill only: tracker_post_margin 0.6, post_localize:=false.
- Tracker: tracker_ground_cut (default off). /scan_filtered (T1 session's scan filter) used by the drill.

**J45 tonight:** 11 dock runs, 0 beeps. The best run (04:18) docked from 4 m to the pocket entrance in 11 s, then left DOCK (fixed since). Root causes found and fixed, in order: throttle floor 0.35 overshoot; E2 half-count odometry; EKF heading 13 deg off (wheel yaw); post arms as robots; nose-dip grass blips; REALIGN into the wall; grass flicker. The run after the last two fixes is **not done** (Johnny moved on).
**Hand-push calibration:** LiDAR post fit accurate to ~1.5 cm all the way in; reads up to ~5 cm long at the nose corner when angled.
**Event 3:** J36(c) with ground cut: near field clean; ahead blind past ~4.7 m. J30, J44, J29 not run tonight.
**Open:** E2 encoder; LiDAR shim; heading-jump proof with post_localize on (yawcmp.py ready); Friday card T1/T2/T3 lines (creep 0.15, post_localize false?, tracker_post_margin) need the planner's update after the morning dock check.

**Desktop sims from tonight's data (Johnny brings them home):**
- Data: logs in git `johnny/event4/test_logs/2026-12-11_j45/` (11 runs: game_go jsonl, T1-T3 logs, tracks; dockpush_0354.csv = 4 hand pushes; dockassist_*.csv = per-scan LiDAR fit vs odometry vs IMU during runs).
  Bags (127 MB, not in git): Pi `~/test_logs/{j36c_20261210_225435, j36c_groundcut_live, j45_nolocalize_*}` = laptop `data/2026-12-11_grass_bags/`.
- **S1 (first): trader2d car model from tonight.**
  - Dock speed 0.14 m/s requested, 0.14-0.30 m/s actual (floor rises with steering).
  - Post fit noise from dockpush/dockassist: distance +-1.5 cm (+5 cm at the corner when angled), yaw noise near the entrance.
  - Grass blips: 0.05-0.6 m blobs, 0.1-1.2 s life, 1-4 m from the car, 0.1-2 m/s.
  - Bench johnny/dev (>= 5af8d97) Friday line, prestage OFF vs 2.0, 1 post then 4 posts, plus traffic seeds 0-39 (2 rivals).
  - Report: beeps per dock, arm/wall contacts, dock time, false waits, and whether the debounce / 1.3 m / 2 m/s rules add contacts with real rivals.
- **S2: replay the bags through tracker_node** (raw /scan vs /scan_filtered vs tracker_ground_cut vs clutter filter):
  - false tracks per scan with the field empty; person first-seen range;
  - for J45: which tracks made the lane busy;
  - recommend the Event 3 Hunter tracker line and the Event 4 line.
- **S3: Event 3 with the real LiDAR reach** (~4.5 m ahead, 7-10 m to the sides), Hunter 1.6 vs 1.2 and Evader 1.2 vs 1.5 (sent to the R1 desktop session at 03:00; check it ran).

## 2026-12-11 (morning) - Grass Event 4 handover from James: LiDAR orientation check (Claude laptop, Johnny)
- Pi `lidar_mount.json` yaw_rad = pi (uncommitted local edit, same as `laser_yaw_rad` in ~/robot_nav_calibration.json), upside_down true: the 90 deg dashboard test is undone. Sensors left running on the Pi (`NO_CAMERAS=1 NO_DASHBOARD=1 start_all.sh`: lidar, lidar_tf, scan_filter).
- 15 stacked scans in base_link, the U set ~2.2 m "directly ahead": returns at x 1.6-2.0 m from the car centre, all on the RIGHT (y -0.05 to -0.45 m), only ~half a U (crossbar ~1.85 m + one side edge at y -0.4). Either the car is aimed off, or the upside-down left/right flip is wrong (then the U is at y +0.05..+0.45). A wrong flip would steer DOCK the wrong way.
- **Open: left/right flip test** (person ~1 m on the car's LEFT, check y > 0 in base_link). Scripts: Pi /tmp/u_check.py, /tmp/u_plot.py.
- Docking suspects to check with it: (1) beep window is back wall 0.03-0.07 m, J45 safety stop came at clear_ahead 0.10-0.12 m (creep 0.10 should pass DOCK's 0.08 m/s but did not on the car); (2) 9d577ba grass min throttle 0.21 -> 0.35 is untested in a dock: 0.08 m/s requests now go out at 35 % and may overshoot the window / trip the reflex.

## 2026-12-11 04:55 - Johnny: LiDAR shim will not help; front-left blind spot gone (laptop planner, Event 3 grass tests)
- The grass "ring" ahead comes from bumps in the grass tilting the rigidly mounted LiDAR (no suspension) while driving, not a fixed mount tilt. **No shim.** Fakes are handled in software only (/scan_filtered, tracker rules).
- After the Event 4 grass tests the LiDAR reads normally all round: **the laser +120..+180 deg (front-left) blind spot is gone** (e3_start.sh check 04:44: 325 valid returns).
- Event 4 grass tests paused (Johnny: going in circles). Now: Event 3 (NEXT_TESTS 2026-12-11 04:40, scripts johnny/event3/e3_start.sh + e3_go.sh), Event 2 at daylight.
- 04:44 Hunter stack up disarmed (READY 3 s): 2 standing tracks, one at the car (person), one ~3 m dead ahead (clear_ahead 2.61). Car was not on a set-up field yet; E3-0 re-measures with the field cleared.

## 2026-12-11 05:10 - Event 3 test field (cw) + measured LiDAR coverage (laptop planner)
- Johnny's practice field = 4 single blocks, laid out as the **cw** flip (scan 05:00: blocks at (+6.35,-0.90), (+0.57,+5.99), (-0.77,-5.87); none at ccw spots). Stack runs with E3_LAYOUT=cw.
- **LiDAR sees front, both sides and part of the rear sides, NOT straight behind:** 30 scans, 0 returns from map bearing ~135 to 225 deg (car still at the origin, yaw 0). The block 6.1 m behind is invisible. (STRATEGY.md says "front sector only"; 12-10 06:10 note says 230-270 deg: measured ~270.)
- Empty field, car still, 60 s, cw: no grass fakes; left block tracked 0.11 m from its map spot (Hunter ignores it); the ahead-right block tracked at (5.75,-1.4), 0.8 m off its map spot, flickering ~20 % of the time -> the Hunter would see it as a robot (on_block margin 0.1 m). Johnny re-measuring that block.
- match2d 12-10_speed: Hunter 1.6 vs 1.2 = no significant difference in any opponent cell (gained/lost within noise) -> J44 not critical; Hunter stays 1.2 unless J44 is run.

## 2026-12-11 05:25 - J30a PASS in software: first Hunter shots on grass, but the buzzer was silent (laptop planner)
- e3_start.sh hunter, cw, max_speed 1.2, tracker on /scan_filtered. Box ~3.9 m dead ahead. Still 63 s, INTERCEPT, shots at 67.8 / 71.7 / 75.8 s (clear_ahead 0.42 / 0.33 / 0.31 m, all < 0.457 m), DONE three_shots_await_referee at 76.5 s, stopped 0.14 m from the box. No false chase. Log Pi ~/logs/game_go_20261211_052105.jsonl, johnny/test_logs/2026-12-11_event3_e30_field_cw/run_0514.
- beeper_node logged beep 1-3 (0.5 s, gpiochip0 GPIO26) but **Johnny heard nothing**. Test beeps 1 s / 2 s via /beep and a hand gpioset all run without error -> suspect buzzer hardware (pin 37 / GND 39 wire, NPN driver, buzzer +3.3 V pin 1). Shots are only valid if audible: hardware check before any more Hunter/Trader runs.
- 05:30 follow-up: cause = the buzzer wire on pin 37 (GPIO26) had come off (Johnny). Software verified fine (gpioset held GPIO26 high 2.007 s, exit 0; same boot + code as the 12-10 18:56 verification). Add to the pre-match check: one /beep test, heard at the car.

## 2026-12-11 05:45 - Test 3 (Hunter vs bag hidden behind the ahead-right block): FAIL, shot a cinder block (laptop planner)
- Run ~/logs/game_go_20261211_053650.jsonl (johnny/test_logs/2026-12-11_event3_t3_hidden/run_0534). Still 63 s, then **44 INTERCEPT/REACQUIRE switches in 60 s**, goals jumping across the field (fleeting tracks while driving on bumps = the 12-09 J30 failure mode, /scan_filtered not enough). Johnny: it came close to the bag, spiralled out front-right, then picked "the front cinder block" and fired 3 shots at 121-128 s at odometry pose (-3.4,+3.2) heading ~170 deg (target ~(-3.8,+3.2): no map block there).
- Causes to check: a block > 0.3 m off its map spot (or odometry drift after 60 s of driving) is not dropped by hunter.on_block (margin 0.1 m) and becomes a target. Before GO the left block was ~1.6 m off its cw spot (at (-1.0,+5.9)).
- No bag on any 12-11 run: e3_start.sh lacked `--topics` (fixed 60942fb).
- Options for Johnny (not done): ignore STATIONARY tracks within ~0.8 m of a mapped block (blocks never move; a moving Evader stays a target); target only tracks confirmed for >= N s; re-run with the left block fixed and the bag recording.

## 2026-12-11 05:55 - Johnny: CODE FREEZE MOVED TO 10:00. Hunter/Evader block margin fix 7e22cf4 (laptop planner)
- Field now ccw. Block check at the new zero (stack up 05:45, bag ~/test_logs/e3_t3b_hidden_0545 now records): ahead block tracked at (5.95,+0.25) (map 6.10,+0.61), left block at (-1.18,+5.88) (map -0.61,+6.10): **both were targets for the Hunter** (0.1 m margin) = why test 3 shot a block. Right block hidden behind a grass rise ~5 m out on the right (long line of returns y~-5 m, x -4..+5; not cut by the IMU ring, but not tracked either).
- Scan filter answer (Johnny asked): /scan_filtered IS IMU-aided (ground_cut + imu_tilt on, /imu/tilt 25 Hz moves the predicted ring the same scan; ~215 ground returns/scan cut parked). It cannot cut a rise in the ground itself.
- Fix 7e22cf4 (event_common.on_block_track): a still track within 0.6 m of a mapped block footprint is the block (Evader 0.45 m, keeps the "Hunter stopped beside a block" test); tracks moving > 0.25 m/s for 1 s keep 0.1 m. Tests: 56 evader/block pass, full hunter/evader/event set 88 passed before the Evader margin change. **Not simulated** (desktop: match2d Hunter league + Evader vs strong, 0.1 vs 0.6, paired, if time).
- Pi unreachable over ssh at 05:55: 7e22cf4 NOT on the Pi yet (needs pull + colcon build robot_navigation).

- Claude (laptop T2) checkpoint 2026-12-11 06:05 (headless resume run). T1 rows all need grass (Event 4 paused), so this run does T2. **Running:** match2d check of the uncommitted still-track block margin (event_common.on_block_track 0.6 m, another terminal's working-tree edit, files untouched by me): a snapshot in `_scratch/still_margin/` with the Hunter given the block map (hunter_bench never passed `blocks=`, so its on_block was always off in match2d), cw field, league x 25 seeds, margin 0.1 vs 0.6, block map exact vs 0.45 m off. Result ~06:30. **Edited:** no hunter.py / evader.py / event_node.py. **Uncommitted:** none of mine.

## 2026-12-11 06:05 - Pi died from an empty UPS battery at ~05:54 (laptop planner)
- ups_status 06:03: **4 %, 13.75 V, cells 3.41-3.45 V, 164 mAh left**, now fast charging on USB-C (14.7 V, 24.9 W, ~280 min to full). Previous boot's journal ends 05:53:52 with no shutdown = power loss. The ssh timeouts 05:50-06:00 were this.
- Block fix 7e22cf4 is built on the Pi (06:00). Stack started 05:59 with the car off its mark (charging): that zero is invalid.
- Before every test/match: `python3 ~/ETE-4851-Project/johnny/diagnostics/ups_status.py` and do not start below ~30 %.

## 2026-12-11 06:18 - match2d check of the still-track block margin 7e22cf4: no cost (Claude laptop T2)
- Answers the 05:55 request (desktop was asked; done on the laptop instead). Data + README: johnny/test_logs/2026-12-11_block_still_margin/.
- Bench gap: hunter_bench / hybrid_bench never passed `blocks=` to the Hunter/Evader, so on_block was always off in match2d. Scratch patch (bench_patch.diff, not committed to the benches) gives the map, offsets it, and can send block tracks unflagged like the car's tracker.
- Hunter, league x 25 seeds, cw: still margin 0.1 vs 0.6 = 79.3 vs 80.3 % (map exact), 79.0 vs 79.3 % (map 0.45 m off); worst opponent (fast) 12 % in all. Blocks unflagged, 20 seeds: 80.8 / 80.4 / 80.8 %, 0 three-miss losses.
- Evader typical vs strong_hybrid 1.35, s5000-5039: 0.1 vs 0.45 = 18/40 vs 18/40, 0 discordant (3.0 m changes 1/12, so the setting is live).
- match2d never shoots a block even with the old margin (no grass fakes / drift), so it cannot show the fix WORKS, only that it costs nothing. Proof = next grass Hunter run (Pi: pull >= 7e22cf4 + colcon build robot_navigation).
- Tests on 7e22cf4 (after the Evader 0.45 change): block_still_margin, evader, hunter_moving, hunter_stickiness, flee_rollout, event_lifecycle, contracts = 87 passed, 9 skipped.
- Claude (laptop T2) checkpoint 2026-12-11 06:18 (headless resume run). **Done:** merged origin/sim/event3 (8bf53c4), the check above (b6075a8). **Next:** nothing runnable on T1/T2 before 07:00 without grass. **Edited:** no hunter.py / evader.py / event_node.py. **Uncommitted:** none of mine (lidar_spine/, hunter_modes* are not mine). Scratch: _scratch/still_margin/.
- 06:55 follow-up: the Pi has now lost power **3 times** (journal ends 05:53:52, 06:26:08, 06:43:16, each with no shutdown). The 06:43 loss was at ~21-23 % shown, cells 3.48 V under load, while the stack + cameras ran: the UPS sags to its cut-off under load well before 0 %. 06:53: USB-C gives only 15 W (20 V 0.76 A) and the battery DISCHARGES at -1.5 A with it plugged in (~44 min to empty); the 36 W supply at 06:26 did charge (+1.77 A). Do not run the stack on this battery until it is charged well past 30 %, charge on the 36 W supply with the stack off.

## 2026-12-11 07:10 - Test 3 re-run (block fix 7e22cf4, ccw, bag ~/test_logs/e3_t3c_hidden_0655 mcap 47 MB): invalid as a block test, Johnny in the field (laptop planner)
- 63.0 s: first target = the left block, tracked still at (-1.44,+6.02), 0.83 m along x from its map spot: just outside the 0.80 m still limit (0.6 margin + half block). Dropped by 64.4 s, turned right toward the bag (Johnny).
- Johnny was recording behind-right of the right block: the Hunter chased him and fired 2 shots at (-5.12,-8.8) (0.52 / 0.24 m). Correct behaviour: a still person = a parked robot to the LiDAR. DONE at 180 s timeout.
- Driving clutter (bag): 327 track ids born after 63 s, 220 live >= 1 s, 124 >= 1.5 s; a track-age gate cuts candidates 4.9 -> 3.1 per msg (1.0 s) only -> NOT added.
- Practice field: the left block sits 0.6-0.8 m behind its ccw spot on every run; move it ~0.8 m toward +x. Re-run with nobody within 13 m once the car moves.

## 2026-12-11 08:10 - Event 4 camera seed ON in e4_start.sh (8c22212, aefff1d; Johnny asked) (Claude desktop)
- Practice post tag = **ArUco 4x4 id 10, printed inverted** (white border), white square 4.5 in. Not an AprilTag. Pi OpenCV 4.10 aruco detects it (detectInvertedMarker).
- `johnny/event4/post_tag_node.py`: front JPEG -> `/perception/post_tags_camera` (tag centre in base_link, J33 focal 454 px @640). Live 08:08: 12 fps, id 10 every frame, 0.72 m from the lens.
- `PostLocalizer._camera_fit`: only when the normal LiDAR fit FAILS, retry around the camera's back-wall tag (+-0.3 m, +-20 deg); must pass fit.good() + jump gate. Camera never sets tags/map itself. Test: the J45 04:06 case (17 deg crooked vs map) never fits without it, recovers to 5 cm / 2 deg with it (+-10 % camera range). game_car.launch `camera_post_seed:=false` default; e4_start.sh passes true. Kill switch `E4_CAMERA=off`.
- **Front N60 hung twice this morning** (node alive, no frames). e4_start.sh now restarts the cameras FRONT ONLY + `johnny/cameras/front_watchdog.sh` (restarts on 12 s without frames, stops after 15 min / at e4_go end). **Before Event 2: stop_all + start_all** (brings the rear camera back).
- Not yet run in a dock on the car.


## 2026-12-11 08:55 - Event 2 morning runs: battery on the IMU, front camera blank at 1.0, new opt-in race options be564cb (laptop planner)
- Run 1 (lane filter, speed 1.0): IMU rose 26 deg in 6 m while the front camera saw the car straight (offset ~0, heading +-0.07 rad): a large battery zip-tied on top of the BNO055 bent its compass heading under motor current. Johnny moved it off.
- Runs 2-3 (speed 1.0 = 1.5 m/s, exposure 100/30): front lane found ~100 % parked but blank from ~6-10 m on at speed; the sun-facing rear camera alone pulled the filter to y -1.1..-1.3 m and the car steered off left at ~75 % of the climb (race_20261211_083141.csv).
- Exposure sweep with the car centred: front 100 % / conf 0.70 at every setting, rear 33-87 % (into the sun, manhole, glare). **Image brightness identical at every exposure/gain (137-139 / 123-124): the N60s ignore the v4l2 exposure while streaming**, so EXPOSURE/GAIN do nothing.
- be564cb (opt-in, defaults unchanged, 64 race/lane tests pass on the Pi): `lane_rear_uphill:=false` (rear camera ignored on LAUNCH/UPHILL/TURN), `race_steer_mode:=single` (front axle uphill, rear on the return, Race's original modes). Next: run A (0.8 + lane_rear_uphill false), run B (+ single).
- Pi battery 16 % at 08:55, discharging, not on the charger.

## 2026-12-11 09:00 - Event 2 Run A / Run B (laptop planner)
- Two race stacks had run at once (08:23 speed 1.0 with base_node + 08:37 0.8 without): the 08:31 run was the 1.0 stack; start refused ("reset required"). Killed both, one stack since.
- Run A 08:42 (0.8, lane_rear_uphill false, 4WS): turn crossed at 28.12 m odom, return rear lane 0 %, FAULT "wheel or IMU feedback lost" at 1.75 m from the finish (Pi battery ~14 %).
- **Run B 08:47 (+ race_steer_mode single): DONE 45.4 s**, turn 28.13 m odom, return rear lane 63 %, stopped 0.37 m past the start by odom; Johnny: smoother, overshot 30 in (which line: asked). FRIDAY_CARD Event 2 line = Run B.
- 09:10: course_length 27.6 stopped short of the top tape, **27.9 = "the most perfect run" (Johnny) -> FINAL Event 2 line** on FRIDAY_CARD (Run B line with course_length_m:=27.9). 28.08 had overshot 30 in: E1 odometry ~2.5 % short since odom_encoder e1.

## 2026-12-11 10:35 - Event 4: the 08:14 "perfect dock" was the car driving in by itself; blind dock 49d83ce (laptop planner)
- Only camera/ArUco dock run on the Pi = 08:14 (johnny/test_logs/2026-12-11_event4_alice/run_0811, bag ~/test_logs/e4_alice_0811, no camera topic recorded). Game log: 12 s DOCK_WAIT_PERCEPTION at post_1 staging (no fit, camera seed did not help), then GO_TO_POST to post_2 (16.9 m away): the forward-only start drove ~0.65 m straight into post_1's pocket, the reflex held it 2-7 cm from the back wall (front wheels in), then REORDER x5, no beep. The laptop planner session confirms: no docked-and-beeped run exists.
- 49d83ce: TRADER_BLIND_DOCK=1 (on in e4_start.sh, E4_BLIND_DOCK=off): first perception timeout at a post, near staging (0.35 m) and facing it (17 deg) -> creep in at DOCK_MPS holding the post heading; reflex hold >= 0.5 s after >= 0.45 m = back wall -> BEEP + normal undock; earlier stop / no wall by 1.0 m -> no beep, back out. 6 tests; 24 trader tests pass on the Pi. Not run on the car yet. Needs safety ON (T1 creep 0.15).
- Post layout check vs the rules PDF: posts at (+-7.76, +-7.76) opening outward to the corners = event_posts.json; no Event 4 obstacles (trader_block_layout empty) = correct, no change.

## 2026-12-11 11:10 - Event 4 practice: blind dock + beep worked (10:55); 11:00 drove off the field on a stale stack; GO guard 2160417 (laptop planner)
- 10:55 (e4_start 9.32 9.32 -135, 2 m out): no post fit -> BLIND_DOCK 7.9 s -> BEEP 10.5 s, post_1 visited, clean UNDOCK. DEPART_TURN at full lock stalled (throttle 0.38, v 0) -> a9fb5b4 min_moving_throttle_grass_lock 0.38 -> 0.50. It then drove ~16 m to post_2 staging (-8.61, 8.61) and was stopped at 133 s.
- 11:00: only e4_go.sh was re-run on the 10:54 stack after the car was carried back: map pose still (-10.24, 9.44) by post_2 -> "GO_TO_POST post_2" = turned left and drove off the field (Johnny: out of bounds is never allowed). The geofence uses the same map, so it could not catch it.
- 2160417 GO guard (johnny/go_guard.sh, sourced by e3_go.sh / e4_go.sh): one GO per e3_start/e4_start, and the live TF map->base_link must be within 0.5 m / 20 deg of the typed start pose; GO_REUSE=1 overrides. Tested on the Pi: reused stack -> REFUSED; pose 1.98 m off -> REFUSED.
- 11:20: run 11:13 (fresh stack, 2 m out): BLIND_DOCK at 8.2 s; a post-fit correction swung the map heading 36 deg in 0.2 s, the blind dock's map heading hold steered 0.94 of lock with the linear lock floor (0.485 throttle, 0.65 m/s) and it hit the post's right arm (clear 0.03). c8172f5: blind dock dead straight (wz 0), travel/back-out from integrated wheel speed (map jumps ignored); grass lock floor 0.50 only at >= 85 % of lock (min_moving_throttle_lock_from), 0.26 otherwise. Built + tested on the Pi.

## 2026-12-11 12:45 - Event 3 Evader run 12:34 + fix f8e7bbb (laptop planner)
- Stack start: map_server stuck inactive + planner_server unconfigured (lifecycle change_state timeout) -> "global costmap none yet", no READY. Fixed by hand: ros2 lifecycle set /map_server activate; /planner_server configure + activate. If it recurs: re-run e3_start.sh.
- clear_ahead None in /drive/status = nothing in the safety corridor (inf), not a missing LiDAR.
- Run: hide (0.82, 12.47) reached at 30.4 s; FLEE at 31.4 s "discovered: Hunter within 2 m" = a person walking beside the car since 5 s. Then the shortest escape to zone III through the centre, DONE extracted at 48.4 s (-0.36, -0.05).
- f8e7bbb: the close-radius discovery is now gated on o.now >= 60 (Hunter release at 1:00), like the approach check already was. 56 evader tests pass (laptop), 53 on the Pi; built on the Pi.
- Johnny: scoring = 1 point for a successful hide, 2 for reaching the diagonal safe zone; never leave the 100 x 100 ft border. Evader hides/flee points are kept >= 0.5-0.6 m inside +-15.24 m; Event 3 stays on odometry (post_localize off: the 11:13 Trader map jump).
- 13:00 b3ed56d (Johnny): Evader profile 'johnny' = e3_start default (E3_EVADER_PROFILE=typical = old): no start scan (GO = moving), random open hide 12.5-13 m, still the full minute from arrival, then until 2:00 game time stay in the start quadrant and only DODGE a robot within 4 m (or coming within 8 m) to a point 3 m away inside our zone (1 m off centre lines and border), at 2:00 FLEE to the diagonal zone. e3_go.sh = game_go --go --ask: y/n prompt only after the 5 s settle + checks, re-checks on y, then arm + start at once. 8 new tests; 61 evader tests pass; built on the Pi.
- 13:10 aa51c50 (Johnny): Evader johnny after the stationary minute and before 2:00: the Hunter sensed anywhere (track held 0.5 s, after the 1:00 release) -> FLEE to the diagonal zone at once (replaces the dodge). Inside the stationary minute only "discovered" (heading at us / within 2 m, after 1:00) leaves (rules). 63 evader tests pass; built on the Pi.
- 13:25: f1be762 johnny/nav_lifecycle_fix.sh in e3_start/e4_start (brings up a stuck map_server/planner_server after ~8 s; tested on the Pi: active in 7 s). 93526b5 game_go --ask flushes keys typed before the prompt. y/n prompt (Hunter + Evader, e3_go.sh) tested on the Pi, never arming: answers n / no / empty / x / yy / closed stdin -> prompt shown, "not started", 0 arm calls, base disarmed; with the LiDAR off it refuses before asking (NOT READY). The y path = the unchanged arm code; practice one y on the field.
- 14:10: Evader 2 m extraction margin 385d3be (profile johnny; 13:35 + 13:43 runs stopped 4-13 cm past the line). Hunter GO = 1:00 release e6e51c5 (GAME_START_OFFSET_S 60 via e3_start; search starts 3 s after y). Event 4 one command 00638fd: `bash ~/ETE-4851-Project/johnny/event4/trader.sh X Y HDG` (sensors, stack with camera seed OFF + blind dock ON + safety ON, then y/n GO in the same terminal); game_go --check no longer blocks READY on CPU. Tested on the Pi with n: READY 3 s, guard 0.00 m, prompt, not armed.
