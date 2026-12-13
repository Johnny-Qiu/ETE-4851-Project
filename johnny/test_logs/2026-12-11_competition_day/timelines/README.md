# What the robot was thinking: competition heats 2026-12-11

One file per run, made by `johnny/diagnostics/heat_timeline.py` from the 10 Hz run logs. Each has the events (every
decision with the strategy's own reason, beeps/shots, LiDAR safety stops, stalls, map-pose corrections, the other robot
seen/lost) with the **wall clock** (Pi clock, PST) to line up with the videos, then a 1 s table. Rebuild:
`python johnny/diagnostics/heat_timeline.py <game_go_*.jsonl | race_*.csv> --title "..." > file.md`.

## Competition-time heats

| File | GO | What happened, and why (from the log) |
|---|---|---|
| [1210_race_heat](1210_race_heat.md) | 12:10:11 | **Race DONE 43.0 s.** Uphill 22.5 s to the turn (odometry 27.72 m), stopped past the top tape, return 19.3 s, finish crossed. 7.6 s slower than the 08:54 best (35.4 s); the front camera had dropped off USB at 11:59 and was re-plugged. |
| [1233_evader](1233_evader.md) | 12:33:53 | Hid at (0.94, 12.72) at 30 s, **fled at 31.4 s**: "discovered: Hunter within 2 m" = a person walking beside it before the Hunter's release. Shortest escape through the centre, extracted 48 s. Fixed after (f8e7bbb: nothing is the Hunter before 1:00). |
| [1327_hunter](1327_hunter.md) | 13:27:51 | Held still to its release (63 s), **shot 1 at once** at something right beside it at the origin, then **ended itself at 64.2 s: "evader_extracted"**: the target it tracked at the centre already counted as in the Evader's safe zone, so the Hunter gave up. Logic flaw at the origin (zone test ambiguous on the centre lines). |
| [1335_evader](1335_evader.md) | 13:35:42 | Hid in zone III (-13.17, -0.96) at 22 s, **held still to 60 s**, fled at the Hunter's release ("Hunter within 2 m"), extracted at 76 s at (0.07, 0.13): only 7-13 cm into the diagonal zone by its own odometry, likely short for the referee. Fixed after (385d3be: 2 m margin). |
| [1343_evader](1343_evader.md) | 13:43:46 | Same pattern: hid zone III, fled at 60 s, extracted at 84 s at (3.57, 0.04) = 4 cm past the line. |
| [1357_hunter](1357_hunter.md) | 13:57:54 | GO = the 1:00 release (game clock 60). **Car believed it faced -42 deg at GO** (0 at the 13:51 setup: the car was likely turned after setup, rotating its whole block/field map). Shot 1 at 3.6 s at a target ~0.8 m away at the start, then constant target switching (INTERCEPT/REACQUIRE on short-lived tracks), a 28 deg heading correction at 67 s, shot 2 at 9.4 s, shot 3 at 46 s: all three used. |
| [1432_trader](1432_trader.md) | 14:32:58 | From the practice post start: no LiDAR post fit at post_1 (perception timeout), drove to post_2, blind dock there found no back wall (aborted), 107 s, **0 posts**. |
| [1438_trader](1438_trader.md) | 14:38:42 | **Near beeps at post_1 (1.2 s), post_2 (22.0 s), post_4 (43.5 s).** Map heading corrected 37-52 deg in single steps on the way (post localization). Heading for post_3 the **LiDAR safety stop held it at (5.4, -9.6) from 61.7 s** (something 2-9 cm ahead) until the 3:00 clock sent it to EXIT at 134.7 s; post_3 never reached. |

## Earlier runs worth keeping

| File | GO | Why it matters |
|---|---|---|
| [0854_race_best](0854_race_best.md) | 08:54:03 | The perfect race, 35.4 s (course 27.9, speed 0.8, single-axle). |
| [0521_hunter_box_test](0521_hunter_box_test.md) | 05:21:05 | First Hunter shots on grass: parked box, 3/3 within 0.42 m. |
| [0657_hunter_followed_person](0657_hunter_followed_person.md) | 06:57:53 | Hunter locked on a person walking the field and fired; also shows the target switching on grass. |
| [1055_trader_blind_dock_beep](1055_trader_blind_dock_beep.md) | 10:55:48 | The only real dock + beep: blind dock from 2 m, beep at 10.5 s, then the full-lock turn stall. |

## Field figures

Top-down picture of each run (path coloured by what the strategy was doing, beeps/shots numbered, grey = the other
robot as the car saw it): `../figures/<same name>.png`, made by `johnny/diagnostics/heat_plot.py <log> <out.png>`.
Note in 1335_evader.png / 1343_evader.png: the grey "other robot" track follows the car's own path out and back, so the
"Hunter within 2 m" that triggered the flee at the 1:00 release was most likely a person walking with the car.
