# J32 lane runs in daylight, 2026-12-10 (readout: Claude Code desktop, 16:50)

Logs: `race_*.csv` from the Pi (planner pushed b876433); `*_check.csv` = car parked, camera check.
Script: `readout.py` (`python readout.py .`).
- "Front updates/s" = new front lane measurements per second (f_off changes).
- f_off is frozen while f_conf = 0, so f_conf = 0 means no front lane measurement. The CSV has no frame stamp, so it cannot say whether frames stopped coming or came with no lane in them.

Context (planner):
- 14:20 / 14:23 veers: two race stacks were running at once.
- 15:10 veer: the lane filter rejected good frames (fixed in 9e565b5).
- 15:16 spiral: stuck IMU (0.0), fixed by a power-cycle.
- 16:02: 50 % DONE.
- 16:14 and 16:29: 100 % DONE in 39 s.

## Camera dropout stretch (UPHILL, odom 3-11 m)

| Run | End | Mean v | 3-11 m took | Front updates/s (0-3 m -> 3-11 m) | f_conf 0 total / longest | Max \|lane_y\| | Lane acc/rej |
|---|---|---|---|---|---|---|---|
| 14:13 | RETURN | ~0.7 | 11.4 s | 15.2 -> 4.7 | 9.2 / 1.86 s | 0.428 m | 50/8 |
| 14:20 | UPHILL (2 stacks) | | 6.9 s | 11.2 -> 0.3 | 6.9 / 6.55 s | **1.014 m** | 22/0 |
| 14:23 | UPHILL (2 stacks) | | 11.2 s | 15.3 -> 12.0 | 4.4 / 1.57 s | 0.351 m | 152/14 |
| 14:42 | DONE | ~0.7 | 11.2 s | 18.9 -> 15.7 | 2.6 / 0.28 s | 0.153 m | 190/41 |
| 14:46 | DONE | 0.72 | 11.1 s | 17.7 -> 18.0 | 0.7 / 0.12 s | 0.083 m | 276/18 |
| 14:59 | UPHILL | | 4.6 s | 16.5 -> 5.4 | 3.6 / 1.73 s | 0.312 m | 22/4 |
| 15:10 | UPHILL (filter bug) | | 7.8 s | 13.8 -> 5.5 | 5.1 / 3.70 s | 0.365 m | 3/**95** |
| 15:16 | UPHILL (IMU stuck) | | 5.7 s | 13.2 -> 4.4 | 4.3 / 3.04 s | 0.605 m | 20/52 |
| 15:19 | UPHILL | | 11.2 s | 18.3 -> 11.5 | 4.4 / 3.20 s | 0.156 m | 192/11 |
| 16:02 | DONE | ~0.7 | 11.3 s | 17.6 -> 17.2 | 1.0 / 0.20 s | 0.121 m | 338/8 |
| 16:14 | DONE 39 s | 1.53 | 5.2 s | 17.4 -> **3.6** | 4.5 / 2.18 s | **0.745 m** | 6/13 |
| 16:28 | DONE | 1.51 | 5.2 s | 18.1 -> 9.9 | 3.0 / 1.42 s | 0.532 m | 61/25 |
| 16:29 | DONE 39 s | 1.52 | 5.2 s | 17.4 -> 10.8 | 2.7 / 1.77 s | 0.415 m | 74/1 |

15:02-15:05 were short starts (< 2 s in the stretch, or never reached 3 m).

- **The dropout comes with speed.**
  - At ~0.7 m/s (14:42, 14:46, 16:02) the front camera keeps ~16-18 updates/s through 3-11 m; f_conf 0 never lasts more than 0.3 s and |lane_y| stays <= 0.15 m.
  - At race speed ~1.5 m/s (16:14, 16:28, 16:29) the front loses 40-80 % of its updates in 3-11 m, with 1.4-2.2 s gaps without a front lane and |lane_y| up to 0.42-0.75 m.
  - The rear camera also drops in 16:14 (2.3 updates/s against ~9-15 in the other runs).
- **The frame rate itself is not logged.** 0-3 m runs at 17-18 updates/s in every run, so the camera is not slow in general; frames go missing (or come with no lane) at speed in that stretch.
  - Possible causes: motion blur, or the slope / light in that part of the course.
  - To tell them apart, the race CSV needs a per-camera frame counter or stamp.
- **0.745 m off the centre line** in a 100 % run (16:14) leaves little margin to the lane edge. The 3-11 m stretch at 1.5 m/s is the weak point.

## Turn overshoot

| Run | TURN at odom | Stopped at odom (v < 0.02) | Overshoot by odom | Time to stop |
|---|---|---|---|---|
| 14:42 / 14:46 / 16:02 (~0.7 m/s) | 29.25-29.28 | 29.38-29.39 | 0.11-0.14 m | 0.32-0.36 s |
| 16:14 (1.53 m/s) | 28.91 | 29.23 | 0.32 m | 0.44 s |
| 16:28 | 28.95 | 29.30 | 0.35 m | 0.45 s |
| 16:29 | 28.95 | 29.26 | 0.31 m | 0.44 s |

- At 1.5 m/s the wheel odometry stops in 0.44 s (~3.4 m/s^2) and records 0.31-0.35 m. Johnny measured **0.61 m** for real.
  - So during the hard stop the wheels slow faster than the car: it slides ~0.3 m that odometry never sees.
  - The real stop, 0.61 m from 1.5 m/s, is ~1.8 m/s^2.
- The race estimate (estimated_s_m) at the TURN trigger is 0.16-0.20 m behind odometry.
- To stop on the turn mark at 1.5 m/s: trigger TURN ~0.6 m before the mark (not the ~0.3 m odometry suggests), or brake earlier and less hard.
