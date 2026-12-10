# 2026-12-09 evening: J30 Event 3 Hunter FAIL (ground clutter) + J36 partial data

## J30 Hunter from the dashboard (19:39, grass, LiDAR checked level by Johnny)
Settings: hunter, blocks ccw (none placed), simple, max speed 1.2, tracker reach 12 (Friday plan). READY after 3 s
(all OK), but `tracker perception/tracks 18 tracks` with nobody in the field. Track snapshot at READY (car frame):
t9 0.7 m @ +87 deg (probably Johnny); then a ring **3.2, 3.2, 3.4, 3.6, 3.6, 3.6 (+50), 3.8, 4.0 (+57), 4.1, 4.3, 5.0,
5.4, 6.2, 6.7 m** at bearings +4 .. -57 deg (lengths 0.13-0.63 m, none known post/block). Shape = scan plane meeting
uneven grass, not objects.

- 0-60 s: START, still, armed (deployment minute) - correct.
- 63 s: straight to INTERCEPT on phantom tracks (never spiralled). **336 goal changes in 63 s (~5/s)**, INTERCEPT <->
  REACQUIRE, goals hopping 2-10 m apart (some (0,0)); drove 29.7 m zig-zag to (8.7, 10.9) (~14 m out, toward the
  geofence), speed sagging to 0.2-0.4 m/s from the dithering. 0 shots, 0 safety stops.
- Stop at 126 s (Claude): `game reset: (True)`, `disarm: (True, 'Disarmed')` - the J29 SIGINT fix works on the car.
- Files: `game_go_20261209_193953.jsonl` (10 Hz: pose, game state/goal, drive), `dashboard_lines_j30.txt`,
  `event_event3.txt` (whole evening's Event 3 log). No /perception/tracks recording for this run (game_go does not log
  tracks) - record one with a bag next time.

## J36 partial (19:15-19:20, car DISARMED and still, 12 m tracker, previous spot on the same grass)
`j36_tracks_car_still.jsonl.gz` = every /perception/tracks message with arrival time (map = car frame, car at 0,0
facing +x). `j36_marks.txt`: t=91.7 s Johnny walked in from ~10 m. Before that (0-90 s) nobody was in the field:
~20 short-lived ids in an arc at ~10 m, bearings +3..+30 deg, plus 2-3 steady tracks at 2.4-3.3 m, -11..-24 deg.
Johnny (walking) first tracked at ~9.3 m, and split into ~6 ids within 15 s. Summarise with
`python3 track_sum.py <dir> [from_s]` (expects tracks.jsonl: gunzip first).

## Result
The Hunter logic is not broken, it has nothing real to chase: this grass gives a constant ring of static false
tracks 3-7 m out (and ~10 m), every scan "new opponents", and INTERCEPT re-picks every tick. CoppeliaSim's ground is
flat, so the sims never showed it. The 8 m tracker fallback does not help (clutter at 3-7 m). Tasks: TASKS.md Open
"Hunter target stickiness" and "Tracker ground-clutter filter".
