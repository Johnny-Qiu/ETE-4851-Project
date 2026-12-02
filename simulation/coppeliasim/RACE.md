# Event 2 race simulation — 2026-12-01

The separate AGV_Race_QA.ttt scene contains the calibrated car, 1.524 m lanes,
concrete tile visuals, a continuous physical incline and black start/turn tape.
Its **6 m length and 5 degree grade are QA scenario inputs**, not measured course
facts. Length and grade are required builder arguments; lanes, margins and tape
width are also recorded scenario parameters. The Events 3/4 scene is preserved.

```powershell
python simulation/coppeliasim/build_race_course.py --length-m 6 --grade-deg 5 --output simulation/coppeliasim/scenes/AGV_Race_QA.ttt --report simulation/coppeliasim/reports/race_course_build.json
python simulation/coppeliasim/validate_race_course.py --scene simulation/coppeliasim/scenes/AGV_Race_QA.ttt --output-dir simulation/coppeliasim/reports
```

Use the dedicated stopped simulator on port 23010. Native validation restores
the Events scene when finished; load the race scene again before live ROS work.
The builder does not overwrite the Events scene, robot measurements or URDF.

With AGV-Lyrical sourced and the native pacer idle, run:

```bash
python3 simulation/coppeliasim/runtime/race_probe.py --sim-host 192.168.86.53 --scene simulation/coppeliasim/scenes/AGV_Race_QA.ttt --output /opt/agv-lyrical/runs/race_course_probe
```

The probe sends only zero drive commands while testing topic/rate/mode delivery.
It is not a race run. For manual launch, first load the stopped race scene and
use sim.launch.py with geometry/lidar paths, truth_localization:=true,
native_pacer:=true, race_lane_truth:=true and surface:=pavement. Disable
race_lane_truth when robot_perception/lane_node supplies the same topic.

## Steering and observation contract

The plant honours /drive/steer_mode = front, rear or 4ws. The unused axle centres;
each virtual axle angle respects source J6 = 0.21 s centre to lock. Default 4ws
is opposite phase at equivalent minimum radius 0.39651 m. Single-axle steering
uses L/tan(lock) for longitudinal yaw curvature; the centre path also contains
the L/2 lateral offset, giving ~0.801 m theoretical radius. Native results are
~0.401 m 4ws and 0.803–0.817 m single axle, including signed reverse/rear mode.
Crab remains disabled. Raw wheel odometry keeps the real-car vy=0 approximation;
truth velocities are rotated into the full tilted body frame.

Ground-truth /race/lane is explicitly labelled source=ground_truth and uses the
same JSON/sign convention as the real detector: offset positive LEFT of the
lane in that camera's direction of travel, heading positive pointing LEFT.
Rear offset changes sign; heading error has the same yaw sign. Tape distance
is along the lane from the actual lens, with front targeting the turn tape and
rear targeting the start tape. Native camera/base matrices are sampled with the
rendered frames, including the grade and measured camera mounts.

Visibility uses the shared provisional pinhole model. A close tape disappears
below the camera view; ground truth does not keep publishing an invisible tape.
A race controller must track its last measurement using fresh motion feedback.
The shared lens-to-tire-edge helper is race_braking.py: edge distance = lens
distance minus lens-to-edge gap. Cameras remain provisional pending J19.

## Evidence and limits

- All 55 original native plant calibration checks and 90 navigation unit tests
  passed after steering-mode support. Failed feedback-diagnostic attempts are
  retained; the default 4ws yaw estimator was preserved exactly.
- Native race checks pass: stable 5 degree surface, no road contact counted as
  collision, both tape/line geometries visible, 29.87 Hz native lane snapshots.
- Live probe passes: 30 Hz front/rear lane messages, 100% paired camera stamps
  within nanosecond representation precision, p95 wall delivery ~44 ms, 25 Hz
  wheel/IMU, 10 Hz LiDAR, 30 Hz cameras, ~1.007x pacing, zero contacts. All three
  mode commands read back correctly. Initial probe false failures from exact
  float-set comparison and instantaneous settling yaw are retained separately;
  actual rest displacement is ~0.26 mm, yaw change ~0.00072 rad.

Reports: race_course_build.json, race_course_native.json, race_course_probe.json,
steering_modes.json and upright race_front.png/race_rear.png under reports/.

The real LaneDetector was tested read-only on these native images. Lane offset
and heading are usable, but the front reports a thin transverse tile joint near
0.95 m instead of the turn tape at 3.83 m; rear tape error is ~0.09 m. This is
retained as a perception failure in race_camera_detector.json and requested from
Claude. Thin tile relief/seams were not removed to hide it. The source detector
and its synthetic inverse projection are owned by Claude.

No real-car race or measured hill stopping result is implied. The empirical
drive/J7 coast profile comes from the shared flat-surface calibration; actual
incline load, camera exposure latency and field grade/length remain unmeasured.
Race-runner integration is the next task. No Pi or hardware commands were issued.
