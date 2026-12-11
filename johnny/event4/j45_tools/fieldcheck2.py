"""Step 0.2 filter field check: reads what the dashboard draws (car frame, green kept / red removed), buzzer cues."""
import json, math, re, subprocess, time, urllib.request, statistics as S
tok = re.findall(r'token=(\S+)', open('/home/swerve/logs/dashboard.log').read())[-1]
def get():
    req = urllib.request.Request('http://127.0.0.1:8006/scan', headers={'X-Sensor-Token': tok})
    return json.load(urllib.request.urlopen(req, timeout=2))
def beep(k, d=0.25):
    for _ in range(k):
        subprocess.run(['gpioset', '-c', 'gpiochip0', '-t', f'{int(d*1000)}ms,0', 'GPIO26=1']); time.sleep(0.25)
def blobs(pts):
    out, cur = [], []
    for p in pts:
        if math.hypot(*p) < 0.45: continue
        if cur and math.dist(cur[-1], p) > 0.25:
            out.append(cur); cur = []
        cur.append(p)
    if cur: out.append(cur)
    return [(sum(x for x, _ in b) / len(b), sum(y for _, y in b) / len(b), len(b)) for b in out if len(b) >= 2]
log = []
def record(name, secs):
    end = time.time() + secs
    while time.time() < end:
        try:
            d = get()
            if d['fresh']: log.append((name, time.time(), blobs(d['points']), len(d['points']), len(d['removed'] or [])))
        except Exception: pass
        time.sleep(0.2)
time.sleep(15)
beep(1, 1.0); t_empty = time.time(); record('empty', 60)
beep(2); t_walk = time.time(); record('box5', 20)
beep(3, 0.4)
def phase(name, skip=5):
    rows = [r for r in log if r[0] == name]
    return [r for r in rows if r[1] >= rows[0][1] + skip] if rows else []
e = phase('empty')
far = [[b for b in r[2] if math.hypot(b[0], b[1]) > 3.0] for r in e]
print(f"EMPTY 60 s: {len(e)} frames, green blobs beyond 3 m per frame: median {S.median(len(f) for f in far) if far else '-'}, max {max((len(f) for f in far), default='-')}"
      f" | green points median {S.median(r[3] for r in e) if e else '-'}, red {S.median(r[4] for r in e) if e else '-'}")
spots = {}
for f in far:
    for x, y, n in f: spots[(round(x), round(y))] = spots.get((round(x), round(y)), 0) + 1
print('  where (car frame, x ahead / y left, m -> frames):', sorted(spots.items(), key=lambda kv: -kv[1])[:8])
w = []; seen = None; lastp = -9

for name, t, bl, *_ in w:
    c = [b for b in bl if b[0] > 0.5 and abs(b[1]) < 1.5 and b[0] < 13]
    if c and seen is None: seen = (t - t_walk, max(b[0] for b in c))
    if t - lastp >= 2:
        lastp = t; print(f"  {t - t_walk:4.1f}s: " + (" ".join(f"({b[0]:.1f},{b[1]:+.1f})" for b in sorted(c, key=lambda b: -b[0])) or '-'))
0 and print('  first centreline blob:', f'{seen[1]:.1f} m at {seen[0]:.1f} s' if seen else 'never')
for name, X in (('box5', 5.0),):
    rows = phase(name)
    hit = sum(1 for r in rows if any(abs(b[0] - X) < 0.8 and abs(b[1]) < 1.5 for b in r[2]))
    print(f"BOX at {X:.0f} m: seen in {hit}/{len(rows)} frames" + (f" ({100 * hit / len(rows):.0f} %)" if rows else ''))
json.dump(log, open('/tmp/fieldcheck.json', 'w'))
