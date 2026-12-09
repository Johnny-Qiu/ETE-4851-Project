# Event 4 on the real car: trader2d realcar benches (2026-12-08, Claude laptop)

All runs: `simulation/trader2d/realcar.py`, 20 seeds (0-19), blocks = proposal, code at d5b41cc.
Tools in `tools/` (laptop paths; run from the repo root). `gates.py` / `gates_ph.py` print each failed seed with the
gate it broke (`route` = route_reverse_limit_m 1.60, `far` = reversing > 0.03 m/s farther than
staging_reverse_zone_m 1.10 from the next staging point, `undock` = reverse_limit_m 0.85).

## Window fix (d5b41cc): realcar_20seeds.txt (before) vs realcar_20seeds_window.txt (after)

| Mode | Before | After |
|---|---|---|
| all (Friday car, stand-in nav) | 10/20 passed, 12/20 four trades, 8 timeouts, contacts in 5 | 18/20, 20/20 four trades, 0 contacts |
| all_drift4 | 0/20 (all timeouts) | 13/20, 18/20 four trades |
| car (real goal_follower, controller:=simple) | 0/20, 9/20 four trades, contacts in 10 | 0/20, 20/20 four trades + exit, 0 contacts, 0 restarts |
| all_stall20 | 0/20 timeouts | 0/20 timeouts |

The car-mode contacts are gone. Car mode now fails only the `far` gate.

## Car mode: the far-reverse gate

`tools/rev_trace.py 0` (car mode): on every leg after the first post the car backs up ~0.6 m at the prestage
waypoint, 2.2-2.7 m from staging. The follower calls the prestage reached at up to 0.6 rad heading error
(FollowerConfig.yaw_tol); the Trader captures the prestage only within PRESTAGE_HEADING_RAD = 0.35, so it keeps
asking; event_node re-sends the goal; a re-sent reached goal puts the follower in "tight" mode = reverse
REAR_LIDAR_FREE_M (0.6 m) and re-approach. Not an out-of-bounds risk (BOUND 15.24 m; the reverse ends at |x|,|y| <= 10.6).

| Variant | car | all (stand-in) |
|---|---|---|
| as is | 0/20 | 18/20 |
| `TRADER_PRESTAGE=off` (straight to staging) | 15/20 (route 1.87-3.98 m: staging retries) | 13/20 (3 timeouts, 2 restarts) |
| PRESTAGE_HEADING_RAD 0.6 (`PH=0.6 tools/gates_ph.py`) | 14/20 | 17/20 (1 timeout) |

Heading 0.6, remaining 6 car failures (`tools/rev_trace_ph.py 0`): the follower's own heading retry (arrives 0.62 rad
off at a corner prestage, yaw_tol 0.6, one 0.6 m back-up), once per run. car_all_prestage_heading06.txt.

## all_stall20: why every seed times out

all_stall20 = requests below 0.25 m/s do not move the car, 0.25-0.30 become 0.30. DOCK asks for 0.08 m/s, so the car
never moves and DOCK has no progress check: it sits in DOCK from ~21 s to the 450 s timeout (seed 0).
With every slow request raised to the floor (`tools/floor30.py`, mode floor30 = min_speed 0.30, no stall):
**14/20 passed, 20/20 four trades + exit, 0 invalid beeps, median 154 s** (stall_floor30.txt). Docking at 0.30 m/s
works in trader2d. Failures: 5 x `far` (as above, stand-in nav), seed 19 routed contacts + 1 restart, seed 2 a routed
block contact. So if 15 % throttle stalls on grass, the Trader's slow requests (DOCK 0.08, departure turn 0.08,
tangent 0.2) need a 0.25 m/s request floor. Whether 15 % stalls is a grass question (not measured).
