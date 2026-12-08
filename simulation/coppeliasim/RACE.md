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
No Pi or hardware commands were issued.

## Race runner

Standalone launch (wall clock by default, explicit measured/configured course
length required). Supply absolute paths on the machine running ROS:

```bash
ros2 launch robot_navigation race.launch.py \
  geometry_file:=/path/to/repo/johnny/config/robot_geometry.json \
  camera_geometry_file:=/path/to/repo/johnny/config/camera_geometry.json \
  camera_mounts_file:=/path/to/repo/simulation/coppeliasim/config/camera_mounts.json \
  course_length_m:=MEASURED_LENGTH start_edge_gap_m:=MEASURED_GAP speed_fraction:=0.25
ros2 service call /race/start std_srvs/srv/Trigger '{}'
ros2 service call /race/reset std_srvs/srv/Trigger '{}'
```

This starts only race_runner; normal base/lane bringup and manual arming remain
separate. Use one /cmd_vel controller. J12/J8/J19/J20 and the strategy's real-car
staged-speed checks remain pending; this document does not authorize hardware
testing. Set use_sim_time:=true only for simulation, with sim.launch.py
race_lane_truth:=true. The default lane source is /race/lane; lane_topic can
remap it for an isolated dropout relay. /race/status carries state and estimates.

Stage stationary with the leading front tire edge the configured gap behind
start, facing uphill. No automatic start. Reset invalidates all observations,
tape planes and start authority; restage before restarting. IDLE preselects the
front axle without throttle. TURN stops before selecting rear, then waits two
feedback periods before reversing. Modes refresh at 25 Hz. DONE centres in 4ws.

The pure core implements LAUNCH/UPHILL/TURN/RETURN/FINISH, with a 120 s fault
timeout. It uses shared J6=0.21 s and surface J7 coast data; lower-speed stopping
distance scales with speed squared under the same empirical coast law. Steering
lookahead is 0.6 s; launch uses 20% lock, high-speed steering 35%. These are
controller choices. Wheel OR valid-lane source/receipt age >0.2 s commands zero
and straight; wheel feedback gaps >0.2 s require reset because travel is lost.

Camera tape is latched as a fixed plane and tracked with wheel velocity through
the near blind region. Explicit course length rejects candidate planes >0.75 m
from the expected line; absent expected tape causes an early stop. This gate
can reject distant tile joints but does not repair image detection or tolerate
unlimited encoder drift. Lane confidence <0.5 does not refresh its lease.
Turnaround targets 0.10 m overshoot with a one-command-period delay reserve;
if it stops short, a 0.15 m/s creep crosses before another measured stop. Finish
uses a two-feedback-period travel margin, then coasts; there is no separate
active-brake channel in the shared interface.

All 100 unit tests and installed-launch wall-clock/no-/clock probe pass.
First live attempt completed but declared the finish ~4 cm early; retained in
reports/race_initial.json. The corrected centred full-speed 6 m/5 degree oracle
run PASS: truth finish 8.54 s, max centre deviation 0.0382 m, turnaround resting
overshoot 0.1795 m, finish zero-request overshoot 0.1017 m, final coast overshoot
0.6300 m, zero contacts, RTF0.9883. reports/race_full_centre.json. Truth crossing
time is separate from the controller's estimated 8.62 s and 25 Hz sampling gives
40 ms time resolution.

The complete matrix now passes **7/7** in reports/race_matrix.json. Every case
passes independent tire-plane crossing, all-wheels containment, zero contacts,
stopped turnaround, actual steering modes, source sensor rates, wall delivery
gates and real-time pacing. All 101 unit tests pass. Fixed cases, one repeat
each; this is robustness evidence within the configured scenarios.

| Case | Truth finish s | Max centre deviation m | Turn stopped overshoot m | Finish request overshoot m | Final coast overshoot m |
|---|---:|---:|---:|---:|---:|
| 25% speed | 29.84 | 0.0054 | 0.0229 | 0.0215 | 0.0826 |
| 50% speed | 15.70 | 0.0088 | 0.1286 | 0.0577 | 0.1931 |
| 75% speed | 10.86 | 0.0205 | 0.0985 | 0.0418 | 0.3627 |
| Full, centre | 8.46 | 0.0382 | 0.1661 | 0.0883 | 0.6504 |
| Full, +0.25 m/+8 degrees/+31 drift | 8.40 | 0.2978 | 0.0720 | 0.1445 | 0.6731 |
| Full, -0.25 m/-8 degrees/-31 drift | 8.44 | 0.3034 | 0.1931 | 0.0561 | 0.5849 |
| Full, 0.8 s lane dropout | 9.16 | 0.0386 | 0.1817 | 0.0943 | 0.6216 |

Drift units are degrees per 5 m, from the measured envelope. The dropout keeps
clock/odometry/images running, suppresses only the runner's lane relay and
verifies zero/straight after the lease, plus recovery. RTF spans 0.9888–1.0007.
Worst centre deviation plus conservative full wheel-sweep footprint remains
inside the 0.762 m lane halfwidth. A retained initial quarter-speed report
race_matrix_v1.json failed the overly conservative fixed spindle reserve;
the final bound uses actual CAD offset/inner-knuckle sweep and full 3D axes,
with a regression against explicit tire disk supports. The controller was
unchanged by that checker correction; crossing remains a strict requirement.

Reproduce in the isolated Lyrical environment with native pacer already idle:

```bash
python3 simulation/coppeliasim/runtime/race_benchmark.py \
  --sim-host WINDOWS_HOST --scene simulation/coppeliasim/scenes/AGV_Race_QA.ttt \
  --output /opt/agv-lyrical/runs/race_matrix_NEW
```

The harness uses full 3D truth poses, a conservative swept CAD footprint for
lane containment and an independent tire-plane reach lower bound, not the
controller's own tape estimate. Source hashes and prior failures are retained.
These are QA scenario results, not real image, slope-load or field validation.


## 2026-12-02 measured-camera and far-edge refresh (e57e54f)

This section supersedes the older 0.10 m turnaround target above, per Johnny's
newest shared decision. The course remains explicitly configured (saved QA case:
6 m, 5 degrees, 1.524 m lanes, 0.05 m tape). These are scenario dimensions.
The user's open Ramp.ttt is separate and was not changed by this refresh.

The runner converts observed near-edge tape distance to the far edge by adding
`tape_width_m` and the optional early-reading correction `tape_distance_bias_m`.
It targets `target_overshoot_m=0.20` past that far edge on both legs. An early
stop creeps toward that target, then confirms stopped feedback before reversing
or reporting DONE. There is no active brake actuator channel: zero commands
release throttle and the calibrated coast law applies. Finish time is an
independent true tire-plane crossing, separate from the later DONE/stop.

Wall-clock car launch defaults remain `use_sim_time:=false`. New configurable
values are `target_overshoot_m:=0.20 tape_width_m:=0.05 tape_distance_bias_m:=0.05`.
The 0.05 m bias represents J19's approximate early near-edge reading; measure
actual tape width and confirm detector bias on the field. Oracle simulation must
use `tape_distance_bias_m:=0.0`, unless the observation stream injects that bias.
The ROS race_match harness now sets zero correction for unbiased ground truth.
Real-car base/camera/lane bringup and explicit manual arming remain separate.
Use only this runner as /cmd_vel authority during the race.

Cameras now follow J19 height 0.205 m, front/rear X +0.170/-0.110 m, horizons
85/114 and fx/fy 440/499 px. See CAMERAS.md for native image conversion. Native
road/visibility/contact/rate audit passed 14/14. Four independent rendered rays
passed with maximum pixel error 0.596 px. No non-camera physical properties
changed in the saved Events scene. Historical report files remain unchanged.

Fresh offline navigation suite: 107 passed, 15 ROS-dependent skips, 47 subtests
passed. Current Windows WSL executable reports not installed, so ROS launch/DDS
checks could not be rerun here. Historical 7/7 ROS evidence above is retained
with its old source hashes. The new native-only harness exercises production
Race + actual Lua dynamics and the queued sensor samples without ROS.

Fresh eight-case native matrix: all pass independent full-3D tire-plane and
swept-footprint checks, zero contacts, stopped-before-reverse, actual front/rear
mode readback and source schedules (25 Hz wheel/IMU, 10 Hz scan, ~30 Hz images/lane).
Turn/finish columns use the nominal straight tire envelope and the far tape edge;
independent crossing acceptance uses the stricter full-3D tire support bound.
Finish/DONE samples can still have <0.04 m/s residual physical speed under the
controller's stopped-wheel threshold; they are not an independent full-rest audit.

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

Reports: `reports/race_j19/native_matrix.json`, `race_course_native.json` and
`projection/projection.json`. These are simulation-time results. Wall pacing was
requested but rendering limited measured RTF to 0.472-0.739, so this fresh batch
does not validate real-time throughput, ROS delivery or physical hill loads.
The old initial full-centre run at RTF 0.294 is retained separately. Neither
result uses the real camera detector. J12/J8/J20 and physical slope/coast transfer
remain field checks. Nav2/MPPI is not used by Event 2: single-axle front uphill /
rear reverse steering uses the source-derived ~0.801 m centre radius; idle/DONE
4ws remains available with ~0.39651 m opposite-phase equivalent radius, no crab.

Reproduce native-only checks on a dedicated stopped simulator (port 23010):

```powershell
$env:PYTHONPATH="$PWD/ros2_ws/src/robot_navigation;$PWD/ros2_ws/src/robot_description"
python -m pytest -q ros2_ws/src/robot_navigation/test
python simulation/coppeliasim/runtime/race_native.py --port 23010 --output simulation/coppeliasim/reports/race_j19_recheck.json
python simulation/coppeliasim/validate_camera_projection.py --port 23010 --output simulation/coppeliasim/reports/race_j19_projection_recheck
```

When AGV-Lyrical is available, rebuild with runtime/build.sh, rerun
runtime/race_wallclock_probe.py in isolated ROS domain 117, and run the existing
race_benchmark.py against the refreshed saved scene. Keep those results separate
from native-only evidence. No Pi, physical actuator or firmware action occurred.

## 2026-12-02 requested long course: 28.84 m, 6 degrees

Saved scene: `scenes/AGV_Race_28m84_6deg.ttt`; build provenance:
`reports/race_28m84_build.json`. This reproduces the requested scenario; the
later measured physical length is 28.96 m. Lane width is 1.524 m, tape width
is a scenario value of 0.05 m, and the road extends 3 m beyond both tapes.
Measured camera mounts and single-axle front/uphill, rear/reverse modes remain.
No MPPI or crab is used (single-axle centre radius about 0.801 m).

The original 120 s race timeout is too short for a quarter-speed round trip:
even constant 0.4175 m/s requires 138.16 s. `race_timeout_s` is now explicit,
positive and finite, with its original 120 s default. These native tests set
240 s. The standalone `robot_navigation/race.launch.py` exposes this value
and still defaults to wall time. Hardware-owned bringup was not modified.

| Speed | Independent return crossing | Max centre deviation | Turn / terminal result | Acceptance |
|---|---:|---:|---|---|
| 25% | Not reached | 0.00540 m | Never entered TURN; stopped near top with the conservative front tire bound 0.559 m beyond the far edge | FAIL |
| 50% | 73.70 sim s | 0.00908 m | Turn overshoot 0.16386 m; later lane-loss stop 0.76710 m past start far edge; no FINISH/DONE | FAIL |
| 100% | 39.30 sim s | 0.03943 m | Turn overshoot 0.17674 m; settled finish overshoot 0.18002 m; DONE | PASS |

All three had zero contacts, complete swept footprints inside the lane, and
source schedules of 25 Hz wheel/IMU, 10 Hz scan and about 30 Hz camera/lane.
Full-speed final truth speed was 0.000072 m/s. Times are simulated seconds;
the runs were unpaced and measured real-time factors were below one.

Initial release-to-first-physical-rest audit uses a 0.03 m/s truth threshold
and command-tick samples, separately from subsequent creep requests:

| Speed | Uphill initial coast | Uphill first-rest far-edge overshoot | Uphill creep requests | Downhill FINISH coast |
|---|---:|---:|---:|---:|
| 25% | No TURN release | Not applicable | None | No return |
| 50% | 0.13409 m | 0.14490 m | 5 pulses / 0.56 command s | FINISH not entered |
| 100% | 0.42734 m | 0.13314 m | 10 pulses / 1.16 command s | 0.39033 m |

Creep requests are 0.15 m/s velocity targets, not 15% PWM tests. The native
plant drives wheel velocity targets using empirical flat-surface acceleration
and coast laws on a graded rigid-body scene. It has no measured incline
motor-load/minimum-duty/stall law. These results cannot establish real uphill
stall, shorter physical uphill coast, or freewheeling downhill stopping.
There is no active-brake command in the interface; the simulated wheel servo
is also not an independently measured freewheel model.

Quarter-speed diagnostic: estimated course position 27.6436 m versus truth
29.2720 m, 87 rejected tape readings, then front lane loss beyond the rendered
lane visibility margin. Half-speed terminal estimate 4.8852 m versus truth
-0.6256 m, 133 rejected tape readings, then rear lane loss. The 0.75 m tape-plane
plausibility gate was retained. Do not widen it or increase road margin to
reclassify these failures without investigating encoder/physical travel and
the tape-plane estimate. Full speed rejected zero tape readings.

Raw evidence: `reports/race_28m84_native.json` retains the initial quarter run
ending at the 240 s controller timeout. The diagnostic quarter replay uses
`reports/race_28m84_quarter_diagnostic_native.json`; half and full use
`reports/race_28m84_half_native.json` and `reports/race_28m84_full_native.json`.
Each records source and scene hashes. The native audit now ends a stalled
case after no 0.01 m course progress for 15 s, without claiming DONE. On
successful completion it continues zero commands until physical speed is
below 0.005 m/s. The raw legacy `finish_rest_far_edge_overshoot_m` value on
a non-DONE run is only a terminal position calculation, not a completed
finish-stop audit; use the state and `tape_stop_audit` to interpret it.

Reproduce one case at a time on a dedicated stopped CoppeliaSim 23010:

```powershell
python simulation/coppeliasim/runtime/race_native.py --scene simulation/coppeliasim/scenes/AGV_Race_28m84_6deg.ttt --case quarter --timeout-s 240 --unpaced --output "$env:TEMP/race_long_quarter_NEW.json"
```

Use `--case half` or `--case full_centre` for the other cases. This exercises
the production Python core and Lua physics/sensors with geometric lane truth,
not ROS transport or real images. The request to run/report this matrix is
complete; the two failures and physical transfer checks remain unresolved.

## Real-car race with heading hold and camera correction

The real-car launch has an opt-in heading fallback mode. It uses the blind
runner's 4WS heading hold and signed wheel distance for both legs. Fresh
`/race/lane` observations at confidence 0.5 or higher can add steering trim
up to two degrees of virtual axle angle. On low confidence or after 0.2 s
without a fresh observation, trim goes to zero and the original heading
reference stays active. Wheel and IMU feedback are required independently.
Loss of either faults the race. The legacy race mode remains the default.

On the Pi, build the updated `robot_description`, `robot_navigation`,
`robot_hardware`, `robot_perception`, and `robot_bringup` packages from the
same checkout. With the wide cameras running and the drive dashboard closed,
use the normal launch and logger:

```bash
ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 \
  speed_fraction:=0.5 heading_fallback:=true tile_seams:=true \
  target_overshoot_m:=0.4 debug:=false \
  finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true
```

In a second terminal with the same ROS workspace sourced:

```bash
python3 johnny/race/race_go.py --check
```

The check is read-only. To start a supervised track run, use the same script
without `--check` after staging the front tire edge at the start reference
and confirming the site is clear and the motor cutoff is available. The
real-car ramp launch retains the existing LiDAR-disabled configuration.

- Lane width is now a plausibility check within 25% of the 1.524 m reference,
  so moderate variation in smoothed width cannot discard good steering.
- The default turnaround and finish references come from odometry. Tape
  reports need three consistent observations from the active camera within
  a course-length-scaled window (1.74 m on the real ramp). They are recorded
  for validation. Enable `use_confirmed_tape:=true` only after measuring
  real tape at the site. A confirmed plane is frozen when coast begins.
- Uphill release uses the observed 0.43 m coast from 1.53 m/s, scaled by
  squared wheel speed. If the car stops short, one creep attempt uses the
  blind runner's 0.50 m/s request, capped by the selected speed, with a
  no-progress guard. The reverse command follows a stationary hold.
- Downhill release sends zero throttle and waits for rest. The initial
  coast estimate uses about 0.47 m at 1.76 m/s from the logged full-speed
  return. This estimate and the trim gains need track verification. Use a
  longer runner and logger timeout for low-speed runs exceeding 90 seconds.
- For the Dec. 3 ramp setup, add `finish_odom_extension_m:=0.10` to the
  real-car launch to move the wheel-based finish reference 10 cm farther
  downhill. This is an initial field calibration based on stops about
  2.5 and 7.6 cm short at half speed and a slight shortfall at full speed.
  The adjustment only applies to the heading-fallback mode's wheel-based
  finish. An enabled and confirmed tape plane takes precedence. Verify
  the physical stop with the next supervised half-speed run.
- `filter_rear_lane_jumps:=true` screens reverse-camera offset jumps.
  Two coherent images are required to acquire or confirm a shifted
  lane. A suspect sample leaves the previously accepted correction
  available only for its original 0.2 s lease. A low-confidence frame
  clears it immediately. Heading hold covers the gaps at the same speed.

The heading fallback launch also sets `heading_hold_keep_target:=true`
on the base. The first straight command captures the reference. The
turnaround stop clears the integral and outputs zero correction, then
reverse resumes using the same reference. Disarm resets it for the next
run. The base launch exposes the same option for `blind_race.py` when
used with `heading_hold:=true`. Reverse gains are 1.25 proportional and
0.55 integral. Forward gains remain 2.5 and 1.5. See the reverse plant
comparison in `EKF_HEADING_BENCH.md` before transferring this tuning.

## Lane-filter mode (2026-12-08)

Opt-in on the real car: steer to the lane centre from wheels + IMU + both cameras instead of heading hold with a
+-2 deg camera trim. The base heading hold is turned off in this mode; race distance, turnaround, finish, creep
and tape logic are HeadingRace's, unchanged.

    ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 speed_fraction:=0.5 tile_seams:=true \
        target_overshoot_m:=0.4 finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_filter:=true
    # Pi shortcut: LANE=true bash ~/start_race.sh

Daylight only (cameras are blind while moving at night). Design:
`docs/superpowers/specs/2026-12-08-race-lane-filter-design.md`; code `robot_navigation/lane_filter.py`,
`lane_race.py`; sim `test/test_lane_steer_sim.py`; log replay `johnny/race/replay_lane_gating.py`.
