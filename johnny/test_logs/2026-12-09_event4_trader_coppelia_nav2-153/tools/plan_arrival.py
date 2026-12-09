"""Check (1) transition time base vs referee beeps, (2) whether the Nav2 plan arrives at the prestage straight,
and how far the car's track deviates from the plan's final run-in. Usage: python3 plan_arrival.py <seed_run_dir>"""
import json, math, sys
from pathlib import Path

run = Path(sys.argv[1])
trace = json.loads((run / 'trace.json').read_text())
result = json.loads((run / 'result.json').read_text())
ref = trace['referee'][-1]
start = ref['referee_start_s']
beeps = [b for b in ref['beeps'] if b.get('role') == 'trader' and b.get('valid') and b.get('completed')]
beep_tr = [tr['elapsed_s'] for tr in result['transitions'] if tr['state'] == 'BEEP']
print('referee beep elapsed:', [round(b['elapsed_s'], 2) for b in beeps])
print('transition BEEP     :', [round(e, 2) for e in beep_tr], '(same base as referee elapsed if these match)')

samples = trace['samples']
for t_ep in [float(x) for x in sys.argv[2:]]:
    plan = max((p for p in trace['plans'] if p['t'] <= t_ep), key=lambda p: p['t'])
    poses = plan['poses']
    goal = poses[-1]
    # plan yaw over the last 1.5 m
    acc = 0.
    tail = []
    for a, b in zip(reversed(poses[:-1]), reversed(poses[1:])):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        tail.append((round(acc, 2), round(math.degrees(math.remainder(a[2] - goal[2], 2 * math.pi)))))
        if acc > 1.5:
            break
    print(f'\n-- episode t={t_ep}: plan made t={plan["t"]:.2f}, length {sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(poses, poses[1:])):.2f} m')
    print('   plan yaw error vs goal yaw at distance-before-goal (m, deg):', tail[::4])
    # car track: lateral offset from the plan polyline and yaw error vs nearest plan pose, last 3 s before episode
    for s in [q for q in samples if t_ep - 3.0 <= q['t'] <= t_ep and abs((q['t'] * 50) % 25) < 1e-6 or (t_ep - 3.0 <= q['t'] <= t_ep and round(q['t'] * 2, 6) == round(q['t'] * 2))]:
        near = min(poses, key=lambda p: math.hypot(p[0] - s['x'], p[1] - s['y']))
        off = math.hypot(near[0] - s['x'], near[1] - s['y'])
        print(f"   t={s['t']:.2f} v={s['v']:+.2f} off_plan={off:.2f} m car-plan yaw={math.degrees(math.remainder(s['yaw'] - near[2], 2 * math.pi)):+.0f}deg "
              f"dist_goal={math.hypot(goal[0] - s['x'], goal[1] - s['y']):.2f}")
