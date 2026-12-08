# Event 2 lane-centering race mode (lane filter) — design

Date: 2026-12-08. Owner: Claude (with James). Branch: johnny/dev.

## Intent

On the ramp speed race (Event 2, 28.96 m up, turn, back down) the car must stay at the lane centre the whole run,
both legs. Today it holds a fixed IMU heading and the cameras may only trim steering by +-2 deg, and only on frames
where they see the lane. Night runs J23 (2026-12-08) drifted left on the descent; even the Dec 3 daylight runs
crossed the right line on the descent. James wants the cameras, wheel encoders and IMU combined so the car keeps
steering toward the centre, including through frames where the cameras miss the lane.

## Goals

- Continuously estimate where the car is across the lane (lateral offset) and its angle to the lane.
- Steer toward the lane centre at all times on both legs, from that estimate.
- Keep racing on wheels + IMU when the cameras lose the lane, for any length of time (James's decision): the
  estimate coasts and the car holds its estimated line; no slow-down, no stop.
- Reject bad camera frames (tonight's +-0.7 m jumps) instead of steering on them.
- Opt-in launch switch; the current heading-fallback mode stays the default and unchanged.

## Non-goals

- No change to how the race measures distance, the turnaround, the finish, creep or tape (all of HeadingRace stays).
- No change to the lane detector (robot_perception/lane.py) or camera settings.
- Not the robot_localization EKF (approach B, not chosen). No LiDAR (open ramp, nothing to see).
- No night operation: the cameras are blind while moving at night (SHARED_NOTES 2026-12-08). Validation is in
  daylight.

## Anti-goals (a failure even if it "works")

- Steering that swings harder or oscillates more than today's heading hold on a clean lane.
- A filter that locks onto a wrong lane line and refuses correct frames forever.
- Anything that makes the default (current) race mode behave differently.

## Constraints and facts

- Lane message /race/lane (JSON per camera): lateral_offset_m (+ = car LEFT of centre as that camera faces),
  heading_err_rad (+ = pointing left of the lane, same convention), lane_width_m, confidence, stamp. Rear camera
  faces backward, so its left is the car's right: parked check 2026-12-07 front +0.15 / rear -0.12 at one spot.
- Coverage while moving (daylight Dec 3): 90-99 % of samples with the active camera; tonight at night 15-39 %.
- /imu/data: orientation only (heading); FW10 gyro-only, relative heading, clockwise-positive H converted to ROS
  CCW yaw by base_node. No gyro rate field (differentiate heading, as circle_slip.py does).
- /wheel/odometry twist.linear.x is reliable on straights (J10 square closed to 3.6 in).
- Wheel/IMU cannot observe sideways crab: only the cameras measure lateral drift. Coasting estimates drift.
- Base node heading hold (heading_hold_blend) would fight a lane controller; this mode runs the base with
  heading hold OFF. RaceNode.heading_drive_ready() currently requires heading_hold_blend True.
- 25 Hz control tick in RaceNode; cameras ~13-18 Hz each with the full stack.
- Pi is loaded (load ~3.9): the filter must be cheap (2-state, plain Python).

## Approaches

- **A. Lane filter inside the race controller (chosen by James).** Small Kalman filter in robot_navigation; wheels +
  IMU predict, both cameras correct, gating rejects jumps; race steers to the estimate. Testable offline in closed
  loop and against logs; straight lane makes the 2-state model exact.
- B. Camera offset as a y-position measurement into the existing robot_localization EKF; race steers on
  /odometry/filtered. Reuses the J10-validated EKF, but assumes the lane is exactly along the start heading, weak
  outlier rejection (Mahalanobis threshold only), extra process and latency, hard to test offline. Not chosen.
- Raising the +-2 deg trim cap alone: does nothing through camera dropouts. Dropped.

## Design

### Lane frame and state

Lane frame = uphill direction along the lane. State x = [y, b]:
- y: lateral offset of the car reference point (base_link) from lane centre, m, + = left when facing uphill.
- b: lane direction in the IMU yaw frame, rad (so the car's angle to the lane is psi = yaw - b).

Initialise at race start: y = mean of fresh valid camera offsets mapped to the lane frame (0 if none, variance
(0.3 m)^2), b = yaw at start minus the mean camera heading error (yaw if none, variance (3 deg)^2).

### Prediction (every control tick, from wheel + IMU)

- psi = wrap(yaw - b); v = wheel vx (signed; negative on the return leg).
- y += v * sin(psi) * dt.
- Process noise: q_y = (sigma_crab * |v| * dt)^2 with sigma_crab ~ 0.03 (m of unseen sideways drift per m
  travelled; tune), q_b = (gyro drift ~0.5 deg/min)^2 * dt. These set how fast confidence decays while coasting.

### Camera update (each fresh frame, either camera, both legs)

- Map to the lane frame: front y_m = +offset_front, psi_m = +heading_front; rear y_m = -offset_rear,
  psi_m = +heading_rear. (Rear faces backward: its left is the car's right, so the offset flips; but turning the
  car CCW also turns the rear camera's view toward its own left, so the heading keeps its sign.) The builder must confirm both signs on a recorded log (parked front
  and rear agree after mapping; during a run the mapped rear and front track each other).
- Camera mount offset: lane.py measures in the camera's own frame (origin at the camera, X along its view), so
  the offset is at the camera, not base_link. Convert: y_base = y_cam - x_cam * sin(psi) in the lane frame, with
  x_cam the camera's signed mount position along base_link x (camera_mounts.json; rear is negative).
- Validity: same checks as HeadingRace.lane_input (confidence >= 0.5, width within 25 %, |offset| <= 0.762,
  |heading| <= 0.35 rad, stamp freshness/ordering).
- Measurement: z = [y_m, psi_m] with psi measured via b (psi_m = yaw(stamp) - b), R from confidence
  (e.g. sigma_y 0.05-0.10 m, sigma_psi 2-4 deg); use the yaw at the frame stamp (short yaw history buffer).
- Gate: reject if the normalised innovation exceeds a 3-sigma-equivalent threshold (chi^2, 2 dof ~ 11.8).
- Reacquire (anti-lock-in): if N >= 3 consecutive gated frames within ~0.5 s agree with each other (spread
  <= 0.10 m), reset y to their mean (and b from their heading) with large variance. Counters per run.

### Steering (both legs, every tick)

- Curvature toward the centre line, same law family as today's steering_trim but on the estimate:
  lookahead L = max(0.65, 0.6 * |v|); error e = y + L * sin(psi); curvature k = -2 e / L^2 (sign per direction of
  travel: on the return leg use the backward-facing geometry so the car still converges; builder derives and tests).
- wz = v * k, capped at max_axle_angle (start 6 deg virtual axle; well below the 0.40 m-radius lock) instead of 2.
- Base heading hold OFF in this mode; the filter's yaw use replaces it.
- Coasting (no accepted frame) keeps steering on the estimate; nothing else changes (James).

### Integration

- New class LaneRace(HeadingRace) in robot_navigation/lane_race.py (filter in lane_filter.py, pure Python, no ROS).
  Overrides lane_input (feed filter; still call observe_tape so tape logic is unchanged), steering in tick
  (replace steering_trim with the lane controller), imu_input (store yaw + stamp; add yaw to the call).
- RaceNode: parameter lane_filter (default false). When true: core = LaneRace, IMU callback passes yaw,
  heading_drive_ready requires heading_hold_blend False instead of True; /race/status adds lane_y, lane_psi,
  lane_sigma_y, accepted/rejected frame counts.
- race_car.launch.py: lane_filter:=false default. Today heading_hold / heading_hold_blend /
  heading_hold_keep_target are all set from heading_fallback; with lane_filter:=true they must be False while the
  race still runs the HeadingRace machinery (lane_filter implies heading_fallback's race logic, not its base hold).
  With hold off, base_node turns the commanded wz into steering through DriveModel directly.
- race_go.py: log yaw and the new status fields every row (future replays need them).

### Testing (before the car moves)

1. Unit tests (lane_filter): prediction geometry, sign mapping front/rear, gating of a 0.7 m jump, reacquire after 3
   consistent frames, variance growth while coasting.
2. Closed-loop offline sim (like test_square_drive): kinematic 4WS car on a 28.96 m lane, steering lag 0.21-0.36 s,
   steering bias (the car pulls left), constant sideways crab, cameras at 15 Hz with dropout rate 10 % (day) and
   70 % (night-like), random jumps, latency. Pass: |y| stays < 0.30 m (day profile) on both legs; no oscillation
   growth; default mode unchanged.
3. Log replay: feed Dec 3 + Dec 8 race CSVs through the filter's camera gating (no yaw in those logs, so gating
   and mapped-offset agreement only); report how many frames are rejected and whether front/rear mapped offsets
   agree.
4. Existing robot_navigation tests still pass.

### On the car (daylight)

- race_go.py --check with lane_filter:=true (parked: mapped front/rear agree, estimate near the true offset).
- Supervised 50 % run, then 100 %. Measure: lane-line crossings, finish distance. Compare to Dec 3.

## Left to the builder

- Exact noise values, gate threshold, reacquire window, steering gains/cap: tune in the offline sim.
- Return-leg steering sign derivation (prove in tests).

## Calls Claude made (James may override)

- Use both cameras on both legs (today: one per leg).
- Steering cap 6 deg virtual axle (today 2 deg) as a starting point.
- Validation only in daylight.
