"""who_hit without trace.json: our final_pose at the referee's end time vs each scripted trader's keyframe pose/velocity.
(Contact ends the match, so final_pose ~ the contact pose.)"""
import json, math, sys
from pathlib import Path
def interp(kf, tt):
    if tt <= kf[0][0]: return kf[0]
    for a, b in zip(kf, kf[1:]):
        if a[0] <= tt <= b[0]:
            f = (tt - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0; return [a[i] + (b[i] - a[i]) * f for i in range(len(a))]
    return kf[-1]
for p in sys.argv[1:]:
    d = Path(p); r = json.loads((d / 'result.json').read_text()); sc = r['scenario']
    te = r['referee']['elapsed_s']; x, y, yaw = r['final_pose']
    tr_ = r['transitions'][-3:]
    print(f"== {d.name}  outcome {r['outcome']!r}  contact_steps {r['collision_steps']}  end t {te:.1f}  us ({x:.2f},{y:.2f},{math.degrees(yaw):.0f})")
    print('   last transitions:', [(round(t['elapsed_s'],1), t['state'], t['result']) for t in tr_])
    core = r['referee'].get('core', {})
    print('   core:', {k: core.get(k) for k in ('state', 'result', 'goal', 'visited')})
    for tr in sc['traders']:
        k0 = interp(tr['keyframes'], te - .2); k1 = interp(tr['keyframes'], te)
        vx, vy = (k1[1] - k0[1]) / .2, (k1[2] - k0[2]) / .2
        dx, dy = k1[1] - x, k1[2] - y; dd = math.hypot(dx, dy)
        ahead = dx * math.cos(yaw) + dy * math.sin(yaw); side = -dx * math.sin(yaw) + dy * math.cos(yaw)
        sp = math.hypot(vx, vy)
        rel = round(math.degrees(math.remainder(math.atan2(vy, vx) - yaw, 2 * math.pi))) if sp > .02 else None
        # closing speed: does it move toward us?
        toward = -(vx * dx + vy * dy) / dd if dd > 1e-6 else 0
        print(f"   {tr['id']:8s} {dd:5.2f} m: ahead {ahead:+.2f} side {side:+.2f}  its speed {sp:.2f} heading {rel} deg vs ours, closing {toward:+.2f} m/s")
