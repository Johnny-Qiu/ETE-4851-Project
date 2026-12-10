"""Time one flee_rollout replan (Evader, every 0.5 s in FLEE inside event_node's 25 Hz tick). No motion, no ROS.
Run on the Pi from the repo root, car idle and again with the Event 3 stack running:
  python3 johnny/test_logs/2026-12-10_evader_rollout/pi_timing.py"""
import math
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / 'ros2_ws/src/robot_navigation'))
from robot_navigation.flee_rollout import candidates, simulate  # noqa: E402

home, times = (1, -1), []
for k in range(40):
    pose = (13. - .2 * (k % 20), -.8 - .3 * (k % 17), math.pi + .1 * (k % 5))
    a = pose[2] + .04 * (k - 20)
    hunter = (pose[0] + 7 * math.cos(a), pose[1] + 7 * math.sin(a), a + math.pi, 1.3)
    t = time.perf_counter()
    simulate(pose, 0., hunter, candidates(pose, home), home, 1.5)
    times.append(1e3 * (time.perf_counter() - t))
times = sorted(times[1:])
print(f'SUMMARY flee_rollout replan: median {times[len(times) // 2]:.0f} ms, max {times[-1]:.0f} ms '
      f'({"PASS" if times[-1] < 200 else "FAIL"}: max < 200 ms)')
