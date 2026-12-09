# Hunter LiDAR tracker reach vs the CoppeliaSim scripted Evader (desktop worker 93, 2026-12-09)

Planner rows "Hunter late guard" (23:55) and the pivot (00:20). Question: why does our Hunter not see a 0.25-0.4 m
car 10-12 m out in CoppeliaSim?

## Two limits in robot_perception (both also on the real car)
- `tracker_node` **`max_range` = 8.0 m** (default; neither game_car.launch.py nor CoppeliaSim event_match.py overrides
  it). Nothing beyond 8 m becomes a track, although the RPLIDAR C1 and every match2d bench assume 12 m.
- `cluster()` **`min_points` = 3**. CoppeliaSim's LiDAR (lua/sensors.lua) casts 360 rays (1 deg): a 0.4 m side 10-12 m out
  is 1-2 rays. The C1 spec is ~0.72 deg (5 kSa/s at 10 Hz; not measured on our unit: J34 bring-up can print
  `angle_increment`), so it gets 3 points out to ~9-10 m.
- The Tracker's `min_hits` = 3 (3 consecutive scans) remains the false-track guard.

## Ray audit (ray_audit.py, on the CoppeliaSim traces; read-only)
Front 180 deg LiDAR at x = 0.1397 m. Rays hitting the opponent's 0.4 x 0.25 m box first (blocks and posts occlude) at
1 deg and 0.72 deg. First time each gate holds for >= 0.25 s (a confirmed track). Times are referee seconds.
**trace.json `t` and the timelines_1208 CSVs run 2.9-4.5 s AHEAD of the referee clock** (match.log elapsed_s): the
"Evader 11.9 m ahead at 70 s" in the s08 CSV is 66.6 s referee time.
The old gate (8 m, 3 pts, 1 deg) reproduces every actual first INTERCEPT within ~0.3 s, so the audit is valid.

| run (Hunter simple) | result | actual INTERCEPT | 1 deg, 8 m/3 pt (now) | 1 deg, 12 m/2 pt | 0.72 deg (C1), 12 m/3 pt |
|---|---|---|---|---|---|
| 1209a s01/17 | win | 81.3 | (not confirmed) | 80.2 | 80.8 |
| 1209a s01/30 | win | 81.4 | 81.8 | 80.4 | 80.4 |
| 1209a s02/17 | win | 81.6 | 82.0 | 80.5 | 80.9 |
| 1209a s02/30 | win | 80.5 | 80.6 | 80.2 | 80.3 |
| 1209a s03/17 | win | 84.2 | 84.6 | 83.3 | 83.3 |
| 1209a s03/30 | win | 84.3 | 84.4 | 83.2 | 83.5 |
| **1209a s04/17** | **escape** | 83.1 | 83.2 | **79.8** | 80.4 |
| **1209a s04/30** | **escape** | 78.3 | 78.3 | **66.6** (9.4 m, in SEARCH) | 66.7 |
| 1209a s05/17 | win | 80.2 | 80.6 | 76.2 | 79.8 |
| 1209a s05/30 | win | 80.0 | 80.2 | 79.9 | 76.4 |
| 1209a s06/17 | win | 78.6 | 78.7 | 76.2 | 77.6 |
| 1209a s06/30 | win | 76.8 | 76.8 | 76.4 | 76.4 |
| 1208i s07/30 | win | 82.0 | 82.2 | 80.3 | 81.3 |
| **1208i s08/30** | **escape** | 77.5 | (not confirmed) | 76.7 | 76.8 |
| **1208i s09/30** | **escape** | 78.4 | 78.4 | 78.3 | 78.4 |

- s08/s09: the Evader was simply **not in the front half-view** during SEARCH (one 1-ray instant at 66.2 s, 11.9 m, in
  s08). A tracker change gains < 1 s there; those two need search/guard geometry, not perception.
- s04/30: would be seen 12 s earlier, during SEARCH. s04/17 3.4 s earlier. Most wins 0.5-4 s earlier.
- On the car (0.72 deg) **max_range 12 alone** gives most of the gain; min_points 2 beyond 8 m matters mainly in CoppeliaSim.

## Change (defaults unchanged: nothing moves until the CoppeliaSim check)
- tracking.cluster(): `far_min_points` / `far_range` (blob mean range beyond far_range needs far_min_points).
- tracker_node: params `min_points` 3, `far_min_points` 3, `far_range` 8.0 (+ existing `max_range` 8.0).
- game_car.launch.py: `tracker_max_range`, `tracker_far_min_points`, `tracker_far_range` launch args.
- event_match.py / event3_friday_batch.py: `--tracker-param NAME:=VALUE` (repeatable) to tracker_node.
- Candidate: `max_range:=12.0 far_min_points:=2 far_range:=8.0`.

## Risks to check
- False tracks: 2-point clusters beyond 8 m (grass clumps, people or bags outside the field on the real car). Posts
  are flagged known_post; the Hunter ignores tracks on blocks; out-of-field tracks are NOT dropped (hunter.py clamps
  them into the field), so on the real field a spectator 10-12 m away could become a target.
- The Evader uses the same tracker: it will see the Hunter 8-12 m out too (its match2d tuning assumed 12 m already),
  and its block SCAN gets far blocks as tracks.

## match2d guard-start bench (first part, before the pivot)
match2d_twin12_guard_start.txt: guard 75 / 72 / 70 s, r 1.5 / 2.5: all 200/200 on the twin of the CoppeliaSim cases;
match2d (12 m Hunter tracking) sees the Evader at 68-71 s, so the guard start never matters there. The league /
Friday / 10 m-Hunter parts finish in _scratch (planner told to let the job finish, no new guard variants).
