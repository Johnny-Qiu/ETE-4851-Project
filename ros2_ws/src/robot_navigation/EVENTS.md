# Events 3/4 simulation integration — 2026-12-01

Branch: `sim/dev`. Target: ROS 2 Lyrical, Nav2 1.5.2 in the separate AGV-Lyrical
WSL2 runtime. Controller selection passed all 28 repeated grass/pavement cases
with truth localization and native pacing. Live oracle Evader/Hunter pass;
Trader completes trades/exit but fails its reverse cap. No real-car or EKF
transfer result is implied. No hardware access.

`events.py` contains ROS-independent Evader, Hunter and Trading Post strategy
cores. `event_node.py` adapts observations into NavigateToPose goals and short
direct docking/undocking commands. The node accepts wall or simulation time and
requires explicit referee start. `events.launch.py` launches Nav2 with its output remapped
to `/nav2/cmd_vel`; the event node is then the single `/cmd_vel` publisher at
25 Hz. Run `sim.launch.py` and localization separately. Truth localization is
only a bringup option and must not run beside an EKF.

Required launch arguments: `geometry_file`, `geofence_map_file`, `exit_map_file`.
Optional: `role` (`evader`, `hunter`, `trader`) and `surface` (`grass`, `pavement`).
The geometry is the shared JSON. The two generated maps live in
`simulation/coppeliasim/maps/`; they must be readable on the ROS host. The native
scene must be readable on the CoppeliaSim host. Copy paths accordingly when the
hosts differ.

## Inputs and outputs

`/simulation/game_observations` is `std_msgs/String` containing JSON. Simulation
fixtures and the real robot_bringup game_adapter use this same contract. Publish a
heartbeat at 25 Hz; loss for 0.3 s stops forwarding commands and cancels the goal.
All `seen` timestamps below are seconds since the referee start, not Unix time.

| Field | Meaning |
|---|---|
| `start` | Boolean referee start, latched once by the adapter |
| `referee_start_s` | Optional source ROS-clock seconds at explicit start; keeps all relative seen times aligned across nodes. Missing uses receipt time for compatibility. Must be finite, nonnegative and not >0.05 s in the future. |
| `tracks` | List of objects with `id`, `x`, `y`, `vx`, `vy`, `seen`, optional `yaw`, `length`, `width`, `moving_for`, `known_post`, `grey_block` |
| `occupied_posts` | List of post IDs occupied by tracked robots |
| `tags` | Object keyed by post ID; each observation has `seen`, `back_wall_distance_m`, `lateral_m`, `yaw_error_rad`, `lidar_clear` |
| `blocked_for` | Seconds blocked without a path |
| `hit_confirmed` | Referee confirmation; a beep alone is never counted as a hit |

Pose comes from fresh `map -> base_link` TF. Hunter line-of-sight comes from the
fresh global costmap, excluding the two endpoint footprints and treating unknown
space as occluding. `/simulation/game_status` reports state, result, visited and
attempted posts, shots and elapsed time. `/simulation/beep` emits one duration
request per shot/trade. The real robot_hardware beeper adapter consumes these;
event_runner itself controls no GPIO. `/speed_limit` requests
the appropriate Nav2 cruise/approach limit.

`/simulation/encoders` is a diagnostic JSON String from the bridge with time,
front/rear counts, front/rear longitudinal speed and counts-per-metre. This
exposes the injected front launch slip independently from rear odometry for the
future real-car EKF interface. `/wheel/odometry` currently averages the axle
speeds and consequently exhibits that launch error; rear-preference fusion is
Claude's task. Sim IMU remains an ideal raw-frame proxy, not a calibrated FW10
noise model.

## Behavior and limits

- Evader uses a valid observed cover when supplied to its core; otherwise it
  explicitly falls back to an exposed inner-zone location. It respects the
  stationary minute, reacts to discovery, evaluates both side-zone routes and
  reselects at 1 Hz. It reports missed deployment and extraction timeouts.
- Hunter starts at 1:00, ranks tracks, searches on an outward spiral from the
  origin (starting ahead of its heading, then back in toward the centre), keeps
  chasing a lost target's dead-reckoned position for 4 s (REACQUIRE, no shots),
  predicts an intercept and enforces freshness, closing
  gap, line of sight, shot spacing and the three-shot limit. Its search/viewpoint
  and constant-velocity intercept heuristics still need scenario evaluation;
  shadow-region extraction and camera block classification are perception inputs.
- Trading Post evaluates all 24 orders, includes staging/dock/undock/exit costs,
  handles occupied posts and requires tag/LiDAR agreement plus two wheels in
  the pocket throughout the beep. It reverses at 0.08 m/s and requests stop at
  0.235 m, reserving 15 mm for pose/command delivery and coast under the 0.25 m
  physical travel cap. The live 0.245 m cutoff exceeded that cap and was rejected.
  A blocked-post beep is an attempt and never a successful trade.
- The 0.5 m geofence is baked into a separate closed-boundary map. Only Trading
  Post EXIT requests the open map through `map_server/load_map`; motion waits
  for a successful load response. The map extends to +/-16 m so the +/-15.54 m
  exit goals and robot footprint fit inside it. No geofence is disabled for
  Event 3. Runtime map/costmap propagation still needs validation.

Route costs are geometric estimates, not Nav2 ComputePathThroughPoses costs.
Color/tag assignments, tag family/size, organizer penalties/time limits and field
base are unconfirmed. The trader plans from the current start pose; unknown
penalty/time limit do not silently enable post skipping. The core supports
explicit organizer values, but the ROS adapter does not yet expose them.
Real tracking, predicted-obstacle layers, rope detection and tag detection belong
to the real-car/perception side. No successful autonomous event or tuned MPPI
performance is claimed by the offline tests.

## Navigation baseline

The packaged recovery tree is derived from the [Nav2 1.5.2 stock tree](https://github.com/ros-navigation/navigation2/blob/1.5.2/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml),
retaining the 1 Hz planning branch while removing Spin, limiting BackUp to
0.25 m and matching the configured goal-checker ID. `behavior_server` loads only
BackUp and Wait. Blind reverse recovery still needs scenario validation.

MPPI uses the built-in Ackermann plugin, equivalent opposite-phase radius
0.3965098 m, no crab, 25 Hz controller and 0.04 s model timestep. Launch defaults
to config/mppi_tuned.json: 60 steps, 1500 samples, 10 m local map and explicit
critic weights. Symmetric speed caps remain 1.51 m/s grass / 1.67 m/s pavement.
The 28-case report is simulation/coppeliasim/reports/MPPI_TUNING.md. An explicit
empty tuning_file selects the untuned template for comparisons. Names are audited
against the [1.5.2 optimizer declarations](https://github.com/ros-navigation/navigation2/blob/1.5.2/nav2_mppi_controller/src/optimizer.cpp).

Live oracle results: Evader extraction 106.9 s and Hunter shot 72.8 s PASS,
zero contacts. Trader four valid trades plus exit 236 s, zero contacts, but
strict whole-departure 0.25 m reverse-cap validation FAILS (0.77–3.13 m).
See event_* reports and SHARED_NOTES; the cap is not silently relaxed. Event
mode uses a 0.10 m / 0.06 rad stopped staging checker; tag servo accepts bounded
outer offsets while enforcing tighter alignment before entry. It publishes full global grids
at 5 Hz for fresh line of sight. Real EKF and loaded steering remain unvalidated.

Runtime progress: Lyrical WSL2 and full Nav2 activation now pass timing acceptance
(reports/live_probe.json). Sim callback interval is 20 ms; Newton substeps remain
5 ms. All feedback and camera samples are queued. `/simulation/contacts` is a
simulation-only JSON String {time, collision_steps, last_collision_time}: a
latched count from every simulation callback, respondable robot geometry versus
other respondable shapes except FlatGrass, overriding geometric query flags.
It is diagnostic collision evidence, not a hardware sensor. Native clear-space
and deliberately overlapping-box tests verify zero and positive counts.
The goal benchmark requires fresh contact telemetry and no collision steps.
Randomized complete-match and real perception validation remain pending.

## Real-car wall-clock launch

Build robot_navigation and source the same Lyrical/Nav2 1.5.2 environment as the
car. Supply absolute map/geometry paths readable on that host:

```bash
ros2 launch robot_navigation events_car.launch.py \
  geometry_file:=/path/to/repo/johnny/config/robot_geometry.json \
  geofence_map_file:=/path/to/repo/simulation/coppeliasim/maps/events34_geofence.yaml \
  exit_map_file:=/path/to/repo/simulation/coppeliasim/maps/events34.yaml role:=evader
```

This launches Nav2 plus event_runner with use_sim_time=false everywhere and
game_control=true. No simulator, synthetic observations, base, beeper, arming,
localization or start signal is launched. Run the real car/localization and
robot_bringup game_car.launch.py separately, with the car at its known start.
The real /game/start and /game/reset services belong to that game adapter.
Keep one command authority: Nav2 publishes /nav2/cmd_vel, event_runner alone
publishes /cmd_vel after explicit start and fresh observations/pose/odometry.
All existing /simulation/game_* and /simulation/beep names are retained.

events.launch.py retains use_sim_time=true by default for existing simulation
commands, with a typed use_sim_time argument propagated to every nested Nav2
and costmap node. The car wrapper fixes it to false. Safety ticks use a steady
25 Hz timer in both clock modes; mission timestamps remain in the selected ROS
clock. Thus wall receipt leases still stop commands if /clock stalls.

Isolated localhost ROS domain117 installed-launch probe PASS without /clock or
simulator: all five Nav2 nodes activate with synthetic stationary TF/odom/scan,
all nine node/costmap clock parameters false, only event_runner publishes final
/cmd_vel, explicit start forwards fresh Nav2 commands, heartbeat loss stops
straight, reset revokes start, clean SIGINT. reports/events_wallclock_probe.json.
This validates host integration only. No Pi/base/physical movement occurred.
Trading Post still needs real tag detections (car tags={} currently), and its
reverse-cap policy remains unresolved; this launch does not remove those limits.
