"""Print new/updated tracks within the last N s, rel. to log start, every 5 s for D s; mark file records phase start."""
import json, math, sys, time
d, dur, label = sys.argv[1], float(sys.argv[2]), sys.argv[3]
rows0 = open(d + "/tracks.jsonl").readline(); t_start = json.loads(rows0)["t"]
mark = time.time() - t_start
open(d + "/marks.txt", "a").write(f"{mark:.1f} {label}\n")
print(f"mark {label} at log t={mark:.1f} s")
end = time.time() + dur
while time.time() < end:
    time.sleep(5)
    seen = {}
    for l in open(d + "/tracks.jsonl"):
        r = json.loads(l); t = r["t"] - t_start
        if t < mark: continue
        for k in r["msg"]["tracks"]:
            rng = math.hypot(k["x"], k["y"]); b = math.degrees(math.atan2(k["y"], k["x"]))
            if abs(rng - 10.0) < 0.6 and 0 < b < 32:   # known clutter arc
                continue
            if 2.2 < rng < 3.5 and -26 < b < -9:      # known near clutter
                continue
            e = seen.setdefault(k["id"], [t, t, rng, rng, b, b]); e[1] = t; e[3] = rng; e[5] = b
    now = time.time() - t_start
    live = {i: e for i, e in seen.items() if now - e[1] < 6}
    print(f"t={now:6.1f}: " + ("; ".join(f"{i} {e[2]:.1f}->{e[3]:.1f} m @ {e[5]:+.0f} deg ({e[1]-e[0]:.0f} s)" for i, e in sorted(live.items(), key=lambda kv: kv[1][3])) or "no tracks outside the clutter zones"))
