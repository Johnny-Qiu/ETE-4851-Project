#!/usr/bin/env python3
"""Replay race_go.py CSV logs through LaneFilter's camera gating (no ROS, no car).

    python johnny/race/replay_lane_gating.py johnny/test_logs/2026-12-03_event2/*.csv

Logs before 2026-12-08 have no yaw column, so yaw is taken as b + the heading of the last ACCEPTED frame (a
rejected frame's heading must not steer the coasting estimate): this tests the lateral gating and front/rear
agreement only. A camera frame counts as new when its logged values
change (race_go repeats the latest frame on every 25 Hz row). Prints per file: new frames, accepted, rejected,
reacquired, and the mean |front - rear| lane-frame offset when both cameras had a new frame within 0.1 s.
"""
import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ros2_ws/src/robot_navigation'))
from robot_navigation.lane_filter import LaneFilter, to_lane_frame  # noqa: E402

X_CAM = {'front': .17, 'rear': -.11}     # simulation/coppeliasim/config/camera_mounts.json
MOVING = ('UPHILL', 'TURN', 'RETURN', 'FINISH')


def number(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def replay(path):
    lane = LaneFilter()
    previous = {}               # camera -> logged tuple
    latest = {}                 # camera -> (t, y_base)
    gaps, frames, last_t, psi = [], 0, None, 0.
    with open(path, newline='') as handle:
        for row in csv.DictReader(handle):
            t, v = number(row['t']), number(row['v']) or 0.
            if t is None or row['race_state'] not in MOVING:
                continue
            if not lane.started:
                lane.start(0., y0=0.)
            elif last_t is not None:
                lane.predict(v, lane.b + psi, t - last_t)
            last_t = t
            for camera, p in (('front', 'f_'), ('rear', 'r_')):
                values = tuple(number(row[p + key]) for key in ('conf', 'off', 'head', 'width'))
                conf, offset, heading, width = values
                if None in values or values == previous.get(camera):
                    continue
                previous[camera] = values
                if conf < .5 or abs(width - 1.524) > .38 or abs(offset) > .762 or abs(heading) > .35:
                    continue
                frames += 1
                y, frame_psi = to_lane_frame(camera, offset, heading)
                if lane.update(camera, offset, heading, conf, X_CAM[camera], lane.b + frame_psi, t) != 'rejected':
                    psi = frame_psi
                latest[camera] = (t, y - X_CAM[camera] * math.sin(frame_psi))
                other = latest.get('rear' if camera == 'front' else 'front')
                if other and t - other[0] <= .1:
                    gaps.append(abs(latest[camera][1] - other[1]))
    return dict(frames=frames, accepted=lane.accepted, rejected=lane.rejected, reacquired=lane.reacquired,
                rejected_pct=round(100. * lane.rejected / frames, 1) if frames else None,
                front_rear_gap_m=round(sum(gaps) / len(gaps), 3) if gaps else None, pairs=len(gaps))


def main(paths):
    for path in paths:
        print(Path(path).name, replay(path))


if __name__ == '__main__':
    main(sys.argv[1:])
