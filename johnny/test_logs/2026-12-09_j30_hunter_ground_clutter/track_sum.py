"""Summarize tracks.jsonl: per track id first/last time, range span, bearing, count. Optional window [t0,t1] relative to mark file."""
import json, math, sys
d = sys.argv[1]; since = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
rows = [json.loads(l) for l in open(d + "/tracks.jsonl")]
if not rows: print("no data"); sys.exit()
t0 = rows[0]["t"]; tr = {}
for r in rows:
    t = r["t"] - t0
    if t < since: continue
    for k in r["msg"]["tracks"]:
        rng = math.hypot(k["x"], k["y"]); brg = math.degrees(math.atan2(k["y"], k["x"]))
        e = tr.setdefault(k["id"], {"first": t, "last": t, "n": 0, "rmax": rng, "rmin": rng, "b": [], "post": k.get("known_post"), "len": k.get("length")})
        e["last"] = t; e["n"] += 1; e["rmax"] = max(e["rmax"], rng); e["rmin"] = min(e["rmin"], rng); e["b"].append(brg)
print(f"log span {rows[-1]['t']-t0:.0f} s, window from {since:.0f} s, {len(tr)} track ids")
for i, e in sorted(tr.items(), key=lambda kv: kv[1]["first"]):
    b = e["b"]
    print(f"  {i:>5}: t {e['first']:6.1f}-{e['last']:6.1f} s ({e['n']:4d} msgs)  range {e['rmax']:5.2f}->{e['rmin']:5.2f} m  bearing {b[0]:+6.1f}..{b[-1]:+6.1f} deg  len {e['len']}  post {e['post']}")
