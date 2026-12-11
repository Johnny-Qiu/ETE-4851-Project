#!/bin/bash
# GO guard shared by johnny/event3/e3_go.sh and johnny/event4/e4_go.sh (2026-12-11 11:05). Sourced, not run:
#   . ~/ETE-4851-Project/johnny/go_guard.sh e4   -> returns 1 (caller aborts, nothing armed) if a check fails.
# Why: 12-11 11:00 Event 4: e4_go.sh was run again on the stack of the previous heat. The car had been carried back to the
# practice post, but its map still had it by post 2 (-10.2, 9.4) from the heat before, so it "drove to post 2" = off the
# field. The geofence uses the same map, so it could not stop it. The car's pose is only set by e3_start.sh / e4_start.sh.
# Checks: (1) the stack was started fresh by <event>_start.sh since the last GO (one GO per start);
#         (2) the live map pose (TF map -> base_link) is within 0.5 m / 20 deg of the start pose typed into the start file.
# Override (only if you know the pose is right): GO_REUSE=1 bash e4_go.sh
_gg_pfx=${1:?e3 or e4}
_gg_fail=0
if [ "${GO_REUSE:-0}" != 1 ]; then
  if [ ! -f /tmp/${_gg_pfx}_fresh ]; then
    echo "GO GUARD STOP: this stack already ran a GO (or ${_gg_pfx}_start.sh was not run). Put the car on its start spot and run"
    echo "               ${_gg_pfx}_start.sh again first: the car's position is only set there."
    _gg_fail=1
  elif [ -f /tmp/${_gg_pfx}_pose ]; then
    _gg_out=$(timeout 40 python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 15 2>&1 | grep "TF map -> base_link" | tail -1)
    python3 - "$_gg_out" $(cat /tmp/${_gg_pfx}_pose) <<'PY' || _gg_fail=1
import math, re, sys
line, sx, sy, syaw = sys.argv[1], *map(float, sys.argv[2:5])
m = re.search(r'\(([-+\d.]+), ([-+\d.]+)\) m, ([-+\d.]+) deg', line)
if not m:
    print('GO GUARD STOP: could not read the map pose (TF map -> base_link) from the check:', line or '(no line)'); sys.exit(1)
x, y, h = float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3)))
d = math.hypot(x - sx, y - sy); a = abs(math.degrees(math.atan2(math.sin(h - syaw), math.cos(h - syaw))))
print(f'GO GUARD: map pose ({x:+.2f}, {y:+.2f}) {math.degrees(h):+.0f} deg vs start ({sx:+.2f}, {sy:+.2f}) '
      f'{math.degrees(syaw):+.0f} deg: off by {d:.2f} m, {a:.0f} deg')
if d > 0.5 or a > 20:
    print('GO GUARD STOP: the car is not where the start file put it. Car on its start spot, then run the start file again.')
    sys.exit(1)
PY
  fi
else
  echo "GO GUARD: GO_REUSE=1, checks skipped"
fi
[ $_gg_fail = 0 ] && rm -f /tmp/${_gg_pfx}_fresh
[ $_gg_fail = 0 ]
