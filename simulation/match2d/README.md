# match2d — Event 3 head-to-head 2D simulator

Hunter vs Evader using the **real** strategy classes (`robot_navigation/hunter.py`, `robot_navigation/evader.py`,
constructed the way `event_node.py` constructs them). No ROS, no CoppeliaSim: a full 3-minute match runs in
~0.2 s, so strategies can be tuned over hundreds of seeds, then confirmed in CoppeliaSim / on the car.

Needs: Python 3.10+, `pip install matplotlib imageio imageio-ffmpeg pytest`.

```
python simulation/match2d/match2d.py --seed 0                    # one match, event log (state changes, shots, result)
# opponents (v6): match2d.opponent_config('typical'|'strong'|'twin', seed=..., ...) -> MatchConfig; see OPPONENTS
python simulation/match2d/batch.py --seeds 100                   # win rates over 100 seeds
python simulation/match2d/batch.py --seeds 100 --evader hide_offset=1.0 --evader hide_pick=farthest
python simulation/match2d/scorecard.py                                  # v6 scorecard: 120 layouts x typical/strong opponents
python simulation/match2d/scorecard.py --seeds 60 --first-seed 6000 --compare leave_mode=patient   # paired A/B on tuning seeds
python simulation/match2d/scorecard.py --opponents strong --evader-strong hunter_fov_deg=180.
python simulation/match2d/scorecard.py --suite legacy --seeds 10 --first-seed 2000   # pre-v6 matrix (v0-v5 numbers)
python simulation/match2d/render.py --seed 0 --out event3.mp4    # 10 s sped-up video (1920x1080)
python -m pytest -q simulation/match2d
```

## What is real and what is a stand-in

| Part | In this sim |
|---|---|
| Hunter / Evader state machines | real classes, unchanged interface (`tick(Observation) -> Decision`) |
| Nav2 + MPPI | `GoalFollower`: shortest collision-free Dubins path (min turning radius 0.55 m, forward), one via point around a blocking obstacle, pure pursuit, backup-and-retry when it parks off the goal heading or touches something |
| Car | kinematic, 0.40 x 0.30 m, 1.2 m/s cap, 1 m/s^2 |
| Perception | 360 deg, 10 m range, occluded by posts and cinder blocks (centre-to-centre ray), 3 cm noise, velocity from a 0.5 s window |
| Referee | valid shot = beep with exterior gap < 0.457 m and clear line of sight; extraction = any corner in the diagonally opposite zone; out of bounds; 3:00 |
| Field | 30.48 m square, 4 posts from `config/event_posts.json`, N random cinder blocks 2.5-6.5 m from the origin |

Known optimism / pessimism: the stand-in planner is better than real MPPI on grass; detection is perfect inside
10 m (real LiDAR on a 0.3 m car among clutter is not), which favours the Hunter; the line-of-sight ray is
centre-to-centre, which favours the Evader. `hunter_sees_blocks` is off by default (see SHARED_NOTES 2026-12-04:
the current Hunter parks beside cinder blocks).

## Hunter benchmark

`python simulation/match2d/hunter_bench.py --seeds 40 default ring` scores Hunter variants (search pattern,
`@attr=value` overrides) over LiDAR 6/10 m x 1/3/5 blocks against the real Evader, with `hunter_sees_blocks` on.
`match2d.py --hunter spiral` runs the real default Hunter (the other styles pass fixed tours).
Options: `--opponent ours|diff|diff_post|<league name>|league` (our Evader / a differential-drive opponent / one
hiding at the corner posts / the scripted opponents below), `--sensing scan|points` (realistic LiDAR + real tracker, default / the old optimistic model). Variant
`shadow` = search where our LiDAR has not looked yet (`robot_navigation/search_map.py`), e.g.
`"shadow@search_max_radius=5,shadow_until_s=70"`.

## Opponent league (`opponents.py`, 2026-12-06)

Tuning the Hunter only against our own Evader overfits it to one strategy (that Evader was itself tuned against
our Hunter). `opponents.py` adds scripted, rule-legal Evaders of the kinds other teams are likely to build:
`blind` (never reacts, leaves on a timer, shortest way), `bolter` (leaves as soon as its stationary minute ends),
`edge` (round the outside, away from the Hunter), `freezer` (safety-stops near the Hunter), `juker` (swerves
sideways), `reverser` (backs off), `fast` (1.6-2.0 m/s differential drive). Each draws its hide spot, leave time,
speed, drive and reaction distances per seed and bench cell, and knows the field (posts and blocks).

```
python simulation/match2d/hunter_bench.py --seeds 10 --opponent league default "default@guard_from_s=0"
python simulation/match2d/hunter_bench.py --seeds 10 --opponent fast,edge --losses default
```
`--opponent league` = ours, diff, diff_post and the seven scripted ones; the report gives each opponent's Hunter
win rate, the mean and the worst. Tune for the worst (and read `fast` as a stress test: no chase catches a car
50 % faster than ours, only positioning does). `--losses` lists every lost match to replay.

## Sensing (default `sensing='scan'`, 2026-12-05)

Each car's LiDAR is a simulated RPLIDAR C1 scan (0.72 deg, 10 Hz, 2 cm range noise, 0.14 m ahead of centre, front
180 deg only on our car, 360 deg on the diff opponent) through the real `robot_perception` cluster rules (>= 3
points) and Kalman tracker. A car is seen only when 3+ rays hit it first; a corner glimpse is not enough. Blobs are
labelled car / block / post by the object most points hit (stands in for the camera). Track sizes are the real
tracker's one-face lower bounds. `render.py --variant ... --opponent ...` draws the Hunter's returns and its unseen
cells.

Our Evader's rear camera (v9 step 1, 2026-12-06; off by default because the car has no chaser detector yet):
`MatchConfig(rear_cam=RearCamConfig())` adds a 'rearcam' track when the other car is within the camera's 72 deg
behind us, 5 m, not hidden by a block or post. Range comes from the ground row (lens 0.205 m high, focal 499 px,
camera_geometry.json), so its error grows with range squared: 1.5 px row noise, 0.3 deg own-car pitch (0.5 s
correlation), 2 cm opponent body clearance (reads ~10 % long), 15 Hz, 0.1 s latency, 90 % per-frame detection,
2 frames to confirm, velocity = least-squares slope over 0.5 s. Detector numbers are guesses until the bench test
(EVADER_TUNING_LOG.md v9 step 1).

## Tuning knobs

- `MatchConfig`: seed, `n_blocks`, `lidar_range`, `track_noise`, car sizes/speeds, `evader_kwargs`.
- `Evader(...)` tunables: `hide_offset`, `hide_pick` (`nearest`/`farthest`), `threat_radius`,
  `route_score` (`clearance`/`advantage`), `escape_offsets`. Defaults: hide_offset 1.0, hide_pick farthest (tuned
  here 2026-12-04, Evader 8 % -> 16 % on seeds 100-199); the rest are the original values.
- `GoalFollower` class attributes: tolerances, lookahead, clearance, backoff.

## CoppeliaSim version (`coppelia_match.py`)

Same game logic, but both cars are copies of our CAD car on the Events 3/4 field scene
(`simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt`), driven by the native car plant (`lua/base.lua`:
measured 15.84 deg 4WS lock, speed response, coast). Cinder blocks are added as static boxes. No ROS (runs on
Windows); truth poses stand in for localization and the camera/LiDAR scripts are removed for speed (a full
3-minute match is ~5 min wall, a 73 s match ~2.5 min).

```
& "C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\coppeliaSim.exe" -GzmqRemoteApi.rpcPort=23010
python simulation/match2d/coppelia_match.py --seed 13 --out simulation/match2d/videos/event3_coppelia.mp4
```
A/B of Hunter versions without a video (~45 s a match): `--hunter spiral --hunter-sees-blocks --no-video
--hunter-set close_m=0` (Hunter attribute overrides, as hunter_bench's `@attr=v`).
If it stops with `zmq.error.Again`, CoppeliaSim is showing a dialog: close it or restart that instance.

## Over-the-block camera upper bound (`overblock.py`, 2026-12-07)

`hunter_bench.py ... "default#cam=10:ambush:beh=3.5"`: the Hunter's front camera spots a parked opponent of that
height (inches) showing above a cinder block (>= 4 px strip, 72 deg view, 0.3 m sideways parallax; `par=` to
change), then waits 3.5 m back from the block on its escape line (`ambush`, `beh=`). `#cam=oracle...` = always knows
a block hide (the ceiling). Results: `johnny/test_logs/2026-12-07_overblock_cam/` (ceiling +6.5 points, realistic
+1.5-2.5, 8 in never seen).

## Tall opponents, our cameras + fusion, Evader bench (`evader_bench.py`, 2026-12-07)

- `MatchConfig.hunter_tall`: the Hunter's sensor is above 8 in, so it sees our car over the cinder blocks AND the U posts
  (both 8 in): nothing on the field hides us from it. Johnny's planning assumption: half the teams are tall.
- `MatchConfig.evader_cameras`: our front + rear cameras (`camsim.py`: 72 deg each, ~9 m detection, bearing 0.6 deg,
  range error 0.05 m + 0.01 r^2, 5 Hz, 0.15 s latency; planning guesses until the YOLO detector is measured on the
  car) fused with our LiDAR tracks by the real `robot_perception/fusion.py` (one Kalman filter; a camera detection
  that lines up with a LiDAR blob confirms it, camera-only keeps the track over cover and behind us). Our LiDAR scan
  plane is 7.4 in, so it never sees over a block; our camera lens is 8.07 in, so it sees a tall robot over one.
- `evader_bench.py`: the v8.2 match-day setup on the 20 ft pinwheel (coin flip, random Hunter heading, car facing
  away from a random hide, 9 search styles), every seed in 4 cells: typical / strong x short / tall. `--v10 --cameras`
  = the v10 match-day settings; `--compare [scope:]K=V` is a paired sign test; `--match hunter_range=12.` changes
  the opponent's detection range.
