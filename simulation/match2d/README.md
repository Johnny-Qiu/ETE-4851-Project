# match2d — Event 3 head-to-head 2D simulator

Hunter vs Evader using the **real** strategy classes (`robot_navigation/hunter.py`, `robot_navigation/evader.py`,
constructed the way `event_node.py` constructs them). No ROS, no CoppeliaSim: a full 3-minute match runs in
~0.2 s, so strategies can be tuned over hundreds of seeds, then confirmed in CoppeliaSim / on the car.

Needs: Python 3.10+, `pip install matplotlib imageio imageio-ffmpeg pytest`.

```
python simulation/match2d/match2d.py --seed 0                    # one match, event log (state changes, shots, result)
python simulation/match2d/batch.py --seeds 100                   # win rates over 100 seeds
python simulation/match2d/batch.py --seeds 100 --evader hide_offset=1.0 --evader hide_pick=farthest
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

## Tuning knobs

- `MatchConfig`: seed, `n_blocks`, `lidar_range`, `track_noise`, car sizes/speeds, `evader_kwargs`.
- `Evader(...)` tunables: `hide_offset`, `hide_pick` (`nearest`/`farthest`), `threat_radius`,
  `route_score` (`clearance`/`advantage`), `escape_offsets`. Defaults: hide_offset 1.0, hide_pick farthest (tuned
  here 2026-12-04, Evader 8 % -> 16 % on seeds 100-199); the rest are the original values.
- `GoalFollower` class attributes: tolerances, lookahead, clearance, backoff.
