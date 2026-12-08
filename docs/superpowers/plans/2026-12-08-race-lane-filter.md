# Event 2 Lane-Centering Race Mode Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An opt-in race mode (`lane_filter:=true`) that fuses wheel speed, IMU heading and both cameras' lane offsets in a small Kalman filter and steers to the lane centre on both legs of Event 2.

**Architecture:** Pure-Python `LaneFilter` (state: lateral offset y, lane direction b in IMU yaw) and `lane_steer()` in robot_navigation; `LaneRace(HeadingRace)` swaps HeadingRace's ±2° camera trim for the filter-based controller and keeps all distance/turn/finish/tape logic. RaceNode/launch/race_go gain the switch and logging; base heading hold is off in this mode.

**Tech Stack:** Python 3 (no numpy in the filter), pytest, ROS 2 Lyrical (rclpy) on the Pi.

**Spec:** `docs/superpowers/specs/2026-12-08-race-lane-filter-design.md`

## Global Constraints

- Default race mode (lane_filter false) must behave exactly as today; existing robot_navigation tests keep passing.
- Lane frame: uphill along the lane; y + = car left of centre facing uphill; psi = wrap(yaw - b), + = CCW (ROS yaw).
- Camera mapping: front y_cam = +offset, psi_m = +heading; rear y_cam = -offset, psi_m = +heading.
- Offsets are at the camera: y = y_cam - x_cam * sin(psi), x_cam = cameras[name]['xyz'][0] (front +0.17, rear -0.11).
- Camera validity = HeadingRace.lane_input checks (confidence >= 0.5, width within 25 % of 1.524, |offset| <= 0.762, |heading| <= 0.35 rad, fresh and newer than the last stamp per camera).
- Gate chi² 11.8 (2 dof); reacquire after 3 gated frames within 0.5 s whose y spread <= 0.10 m.
- Steering: lookahead L = max(0.65, 0.6 |v|); cap = max virtual axle angle 6° (as wz limit |v| * 2 tan(6°) / wheelbase, same form as HeadingRace.steering_trim).
- Camera loss for any length: keep racing on the estimate (no slow-down, no stop).
- Run tests locally: `cd ros2_ws/src/robot_navigation && PYTHONPATH=../robot_description python -m pytest -q test/`.
- Commits: author James Green <JamesGreen2005@users.noreply.github.com>, trailer `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Branch johnny/dev.

## Review Focus

- Race starts with no valid camera frame yet: filter starts at y = 0 with sigma 0.3 m and the first good frame pulls it in (test in Task 1).
- IMU yaw crossing ±π mid-run: psi and the b update must wrap (test in Task 1).
- Camera frame older than the yaw history (or out of order): use the nearest stored yaw, never crash; out-of-order frames rejected by lane_input (test in Task 3).
- Turnaround: v passes through 0 and changes sign; prediction and steering must not divide by zero or flip violently (test in Task 2 closed loop + Task 3).
- Front and rear frames disagreeing at the same time (one camera on the wrong seam): the outlier is gated, the estimate follows the consistent one (test in Task 1).

---

### Task 1: LaneFilter

**Files:**
- Create: `ros2_ws/src/robot_navigation/robot_navigation/lane_filter.py`
- Test: `ros2_ws/src/robot_navigation/test/test_lane_filter.py`

**Interfaces:**
- Produces:
  - `to_lane_frame(camera: str, offset_m: float, heading_rad: float) -> tuple[float, float]` (y_cam, psi_m)
  - `class LaneFilter(sigma_crab=0.03, gyro_drift_rad_s=math.radians(0.5)/60, gate_chi2=11.8, reacquire_n=3, reacquire_window_s=0.5, reacquire_spread_m=0.10)`
  - `.start(yaw: float, y0: float | None = None, psi0: float | None = None) -> None` (y var (0.3)² if y0 None else (0.1)²; b = yaw - (psi0 or 0), var (3°)² )
  - `.predict(v: float, yaw: float, dt: float) -> None` (y += v sin(psi) dt; P grows by q_y = (sigma_crab |v| dt)², q_b = gyro_drift² dt)
  - `.update(camera: str, offset_m: float, heading_rad: float, confidence: float, x_cam: float, yaw: float, stamp: float) -> str` returning 'accepted' | 'rejected' | 'reacquired'. R: sigma_y = 0.05 + 0.10 (1 - confidence), sigma_psi = radians(2 + 4 (1 - confidence)).
  - properties `.y`, `.b`, `.sigma_y`, `.psi(yaw) -> float`, counters `.accepted`, `.rejected`, `.reacquired`; `.started: bool`

- [ ] **Step 1: Write the failing tests** in `test_lane_filter.py`:
  - `test_mapping_front_rear`: `to_lane_frame('front', .2, .1) == (.2, .1)`; `to_lane_frame('rear', .2, .1) == (-.2, .1)`.
  - `test_predict_moves_y_with_heading`: start(yaw=0); predict(v=1, yaw=.1, dt=1) → y ≈ sin(.1); predict(v=-1, yaw=.1, dt=1) → y back ≈ 0.
  - `test_variance_grows_while_coasting`: sigma_y after 10 m of predict > sigma_y after 1 m.
  - `test_first_frame_pulls_estimate`: start(0) (no y0); update('front', .3, 0, .9, .17, 0, 0) == 'accepted'; |y - .3| < .05.
  - `test_camera_offset_corrected_to_base_link`: start(0, y0=0); psi = .1 rad true; update('front', y_cam=.017 (= .17 sin .1), heading .1, ...) → y ≈ 0 within .01.
  - `test_jump_rejected`: converge at y=0 with 10 frames, then update('front', .7, 0, .7, ...) == 'rejected', y stays < .05.
  - `test_reacquire_after_three_consistent`: after convergence at 0, three frames at .5 within .3 s → third returns 'reacquired', y ≈ .5.
  - `test_front_rear_disagree`: alternate front frames at y=.10 and rear frames mapped to y=.60 for 20 frames → |y - .10| < .05 and rejected >= 15.
  - `test_yaw_wraps`: start(yaw=3.1); predict with yaw=-3.1 (0.08 rad CCW past π) → psi ≈ .08; update with heading .08 accepted.
- [ ] **Step 2: Run** `PYTHONPATH=../robot_description python -m pytest -q test/test_lane_filter.py` — Expected: FAIL (module not found).
- [ ] **Step 3: Implement** `lane_filter.py` per Interfaces: 2×2 covariance by hand, measurement z = [y_cam - x_cam sin(psi), psi_m] with H = identity on [y, b] (psi_m maps to b via b_m = wrap(yaw - psi_m)); innovation wrap on the b component; reacquire buffer of (stamp, y_base) from gated frames.
- [ ] **Step 4: Run** the same command — Expected: 9 passed.
- [ ] **Step 5: Commit** `git add …/lane_filter.py …/test_lane_filter.py && git commit -m "lane_filter: 2-state lane Kalman filter (wheels+IMU predict, cameras correct, gating)"`

### Task 2: Lane steering law + closed-loop sim

**Files:**
- Modify: `ros2_ws/src/robot_navigation/robot_navigation/lane_filter.py` (add `lane_steer`)
- Test: `ros2_ws/src/robot_navigation/test/test_lane_steer_sim.py`

**Interfaces:**
- Consumes: Task 1 `LaneFilter`, `to_lane_frame`.
- Produces: `lane_steer(y: float, psi: float, v: float, wheelbase: float, max_axle_rad: float = math.radians(6.)) -> float` (wz). Error on the lead point in the direction of travel: s = sign(v), e = y + s L sin(psi); for v ≥ 0 curvature k = -2 e / L² (today's law); for v < 0 derive k so the reversing car converges (the sim test decides). wz = v k, clipped to ±|v| 2 tan(max_axle_rad)/wheelbase; |v| < 0.05 → 0.

- [ ] **Step 1: Write the failing tests** with an in-test kinematic sim `run_leg(v, steps, lag_s, bias_rad, crab_mps, cam_hz, dropout, jump_p, seed) -> list[y_true]` (dt 0.04; steering lag queue as in test_square_drive.py; steering bias adds bias_rad of curvature-equivalent; true lateral crab crab_mps added to y; cameras emit to_lane_frame-inverted readings of the TRUE pose with noise σ 0.03 m / 1°, dropout fraction, jump_p chance of ±0.6 m jump; filter predict uses wheel v and true yaw + drift; command from lane_steer on the filter estimate):
  - `test_uphill_day_stays_centred`: v=0.84, 35 s, lag .3, bias 2°, crab .01, 15 Hz, dropout .1, jump .05 → max |y_true| < .30 after the first 2 s.
  - `test_downhill_day_stays_centred`: same with v=-0.94 (rear camera) → max |y_true| < .30.
  - `test_full_speed_both_legs`: v=1.53 and v=-1.76, 20 s each → max |y_true| < .30.
  - `test_night_profile_keeps_racing`: dropout .7, jump .2 → completes, max |y_true| < .76 (in lane), filter rejected > 0.
  - `test_no_oscillation_growth`: start y_true=.3, clean cameras: amplitude of y over the last 10 s < amplitude over the first 10 s.
  - `test_cap_and_stop`: lane_steer(1.0, 0., 1.0, .225) == -cap; lane_steer(.3, .1, .0, .225) == 0.
- [ ] **Step 2: Run** `PYTHONPATH=../robot_description python -m pytest -q test/test_lane_steer_sim.py` — Expected: FAIL (lane_steer missing).
- [ ] **Step 3: Implement** `lane_steer`; tune Task 1 noise defaults only if a sim test needs it (record the final values in the docstring).
- [ ] **Step 4: Run** both test files — Expected: all pass.
- [ ] **Step 5: Commit** `git commit -m "lane_steer: lane-centre steering both directions + closed-loop race sim tests"`

### Task 3: LaneRace

**Files:**
- Create: `ros2_ws/src/robot_navigation/robot_navigation/lane_race.py`
- Test: `ros2_ws/src/robot_navigation/test/test_lane_race.py` (reuse make_race/feedback/advance/lane helpers pattern from test_heading_race.py, building `LaneRace`)

**Interfaces:**
- Consumes: Task 1/2; `HeadingRace` (heading_race.py), `Command` (race.py).
- Produces: `class LaneRace(HeadingRace)` with:
  - `imu_input(stamp, received, yaw=None)` — stores yaw history (last 2 s, (stamp, yaw)); predicts the filter with the latest wheel vx and dt since the previous IMU sample (only while racing).
  - `start(now, wall)` — requires a fresh yaw; `filter.start(yaw, y0, psi0)` from the fresh valid camera frames (mean of mapped/base-corrected y and psi; None if none), then super().start.
  - `lane_input(value, now, received)` — calls super().lane_input (validation, rear jump filter, tape) and, when it returns True, `filter.update(camera, …, x_cam, yaw_at(stamp), stamp)`.
  - `steering_trim(camera, speed, now, wall) -> float` — returns `lane_steer(filter.y, filter.psi(yaw_latest), wheel vx, self.wheelbase)` (both cameras, any leg).
  - `tick(now, wall) -> Command` — super().tick; replace reasons beginning 'heading hold' with 'lane centre' or 'lane centre (coasting)' when no frame was accepted in the last 0.5 s.
  - `lane_status() -> dict` with lane_y, lane_psi, lane_sigma_y, lane_accepted, lane_rejected, lane_reacquired.
  - `reset()` — new LaneFilter, empty yaw history.

- [ ] **Step 1: Write the failing tests**:
  - `test_start_requires_yaw`: imu_input without yaw → start fails with message containing 'yaw'.
  - `test_uses_rear_camera_uphill`: after start, rear frames only (offset -.2 = car left .2) → steering wz < 0 (steer right) on the uphill leg.
  - `test_coasting_keeps_speed_and_reason`: no frames for 3 s → vx unchanged from HeadingRace's uphill speed, reason 'lane centre (coasting)'.
  - `test_old_frame_uses_nearest_yaw`: frame stamped 3 s old is rejected by freshness, no exception; frame 0.1 s old uses yaw at that stamp.
  - `test_turnaround_no_spike`: drive state through TURN to RETURN with v crossing 0 → |wz| never exceeds the 6° cap and no exception.
  - `test_status_fields`: lane_status() keys as above.
- [ ] **Step 2: Run** `PYTHONPATH=../robot_description python -m pytest -q test/test_lane_race.py` — Expected: FAIL.
- [ ] **Step 3: Implement** `lane_race.py`.
- [ ] **Step 4: Run** the full suite `PYTHONPATH=../robot_description python -m pytest -q test/` — Expected: all previous tests + new pass (test_heading_race unchanged).
- [ ] **Step 5: Commit** `git commit -m "LaneRace: HeadingRace with lane-filter steering on both cameras"`

### Task 4: ROS wiring, launch, race_go logging

**Files:**
- Modify: `ros2_ws/src/robot_navigation/robot_navigation/race_node.py` (param `lane_filter`, default False; core LaneRace when true (with the heading_fallback options); IMU callback passes yaw = 2 atan2(q.z, q.w) when lane_filter; `heading_drive_ready` requires `heading_hold_blend is False` in lane mode, True otherwise; status JSON adds `lane_filter` and `core.lane_status()` fields in lane mode)
- Modify: `ros2_ws/src/robot_bringup/launch/race_car.launch.py` (arg `lane_filter` default 'false'; when true: race_runner gets heading_fallback True + lane_filter True; base gets heading_hold/heading_hold_blend/heading_hold_keep_target False)
- Modify: `johnny/race/race_go.py` (subscribe /imu/data → yaw column; add race-status lane_y, lane_psi, lane_sigma_y, lane_accepted, lane_rejected columns; `show()` prints `lane y±σ` when present)
- Test: `ros2_ws/src/robot_navigation/test/test_lane_race.py` (add `test_drive_ready_rule`) for the pure readiness rule if extracted as a function `drive_ready(state: dict, lane_filter: bool) -> bool` in race_node.py.

- [ ] **Step 1: Write the failing test** `test_drive_ready_rule`: armed/fw 9/4ws + blend True → ready only when lane_filter False; blend False → ready only when lane_filter True.
- [ ] **Step 2: Run** it — Expected: FAIL.
- [ ] **Step 3: Implement** the three file changes (extract `drive_ready` and use it in RaceNode).
- [ ] **Step 4: Run** full local suite — Expected: pass. Then on the Pi: sync, `colcon build --symlink-install --packages-select robot_navigation robot_bringup`, start `race_car.launch.py … lane_filter:=true` (disarmed), `race_go.py --check` shows `lane y` values and `race IDLE`; `ros2 param get /base_node heading_hold` → False. Also start the default launch once: heading_hold True (default unchanged).
- [ ] **Step 5: Commit** `git commit -m "race: lane_filter launch switch, base hold off in lane mode, race_go logs yaw + lane state"`

### Task 5: Log replay of camera gating + Pi tests + notes

**Files:**
- Create: `johnny/race/replay_lane_gating.py` (reads race_*.csv; per camera row with conf ≥ 0.5 maps to lane frame (psi from the frame's own heading, since old logs have no yaw), runs `LaneFilter.update` with predict(v, yaw=b+psi_frame) between rows; prints per file: frames, accepted, rejected, reacquired, mean |front_mapped - rear_mapped| when both fresh within 0.1 s)
- Modify: `docs/SHARED_NOTES.md` (entry with results), `docs/TASKS.md` (In progress row while building; Done row at the end), `simulation/coppeliasim/RACE.md` (short "Lane-filter mode" section with the launch command)

- [ ] **Step 1: Run** the replay on `johnny/test_logs/2026-12-08_event2_night/*.csv` and the Dec 3 logs (`~/test_logs/race_20261203_14*.csv` on the Pi, copy into `johnny/test_logs/2026-12-03_event2/` if not in the repo). Expected: prints counts; Dec 3 rejected fraction < 10 %, night higher; note front/rear agreement.
- [ ] **Step 2: Run** the full robot_navigation suite on the Pi with ROS sourced: `cd ~/ETE-4851-Project/ros2_ws/src/robot_navigation && python3 -m pytest -q test/` — Expected: no new failures vs. the pre-change baseline (record both counts).
- [ ] **Step 3: Write** the notes/RACE.md/TASKS updates (results, launch command, "daylight only", next: supervised 50 % then 100 %).
- [ ] **Step 4: Commit and push** `git commit -m "Lane-filter race mode: replay results, notes" && git push origin HEAD:johnny/dev`; sync the Pi checkout (`git fetch && git reset --keep origin/johnny/dev`, rebuild robot_navigation + robot_bringup).
