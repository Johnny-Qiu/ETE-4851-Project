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

## Fixes on johnny/dev (Johnny's choice 2026-12-08 late: heading 0.6 for simple; floor added, off by default)

- trader.py: `prestage_heading_rad` (default PRESTAGE_HEADING_RAD 0.35 = Nav2 unchanged); event_node passes
  PRESTAGE_HEADING_SIMPLE_RAD 0.6 (= FollowerConfig.yaw_tol) when `controller:=simple`; realcar car modes do the same.
- trader.py: `TRADER_MIN_REQUEST` (m/s, env, off by default): nonzero open-loop requests below it are raised to it
  (curvature kept), and so are Decision speed limits (the follower caps at the limit: 0.2 m/s within 0.5 m of staging).
- realcar.py: new mode `car_stall20` = car (goal_follower) + requests below 0.25 m/s stall, 0.25-0.30 -> 0.30.

| Bench (20 seeds) | passed | four trades | file |
|---|---|---|---|
| car, heading fix | 14/20 (was 0/20) | 20/20 | fix_heading_car_all.txt |
| all (stand-in Nav2), heading fix | 18/20 (unchanged) | 20/20 | fix_heading_car_all.txt |
| car_stall20, no floor | 0/20 | 0/20 | car_stall_nofloor.txt |
| car_stall20, floor 0.25 (velocity only) | 1/20 | 1/20 | car_stall_floor.txt |
| car_stall20, floor 0.25 (velocity + speed limit) | **17/20** | 20/20 | car_stall_floor2.txt |
| car (no stall), floor 0.25 | 13/20 | 20/20 | car_stall_floor2.txt |
| all_stall20 (stand-in Nav2), floor 0.25 velocity only | 6/20 | 6/20 | fix_floor.txt (stand-in slows < 0.25 itself; not Friday's controller) |

Every remaining car failure is the `far` gate: the follower's own heading retry at a corner prestage (arrives > 0.6
rad off, backs up 0.6 m once), 2.1-2.7 m from staging, 4+ m inside the field. Johnny chose not to loosen that gate.
Friday: `TRADER_MIN_REQUEST=0.25 ros2 launch robot_navigation events_car.launch.py role:=trader` only if J35 shows
15 % throttle stalls on grass.

## Prestage heading for controller:=simple 0.6 -> 0.8 (laptop 2026-12-09 ~01:05)

The remaining car failures were the follower's own yaw retry (arrives > 0.6 rad off at a corner prestage, backs up once).
Capturing the prestage at a looser heading switches the Trader to the staging goal before that retry
(`PHS=<rad> python tools/gates_phs.py --seeds 20 [--first-seed 20] --modes car,car_drift4`; car_stall20 with
`TRADER_MIN_REQUEST=0.25`). Passed of 20:

| PRESTAGE_HEADING_SIMPLE_RAD | car s0-19 | car s20-39 | car_drift4 s20-39 | car_stall20 + floor 0.25, s20-39 |
|---|---|---|---|---|
| 0.6 (was) | 14 | 12 | 13 | 9 |
| **0.8 (now)** | 18 | 20 | 15 | 20 |
| 1.0 | 20 | 19 | 16 | 20 |

0.8 and 1.0 tie within noise (73 vs 75 / 80); 0.8 = the smaller change and a straighter staging run-in. Four trades + exit
in every run of every variant; car_drift4 failures at 0.8 = `route` 2.02-2.19 m (reverse budget 1.60) and one routed block
contact (seed 34): odometry drift, not the prestage. Files: phs_sweep_seeds0-19.txt, phs_fresh_seeds20-39.txt.

## car_drift4 `route` failures: follower re-approach at staging (laptop 2026-12-09 ~02:00)

Class (seeds 20, 22, 26, 33, 34; `tools/resend_trace.py <seed>` prints every follower set_goal with belief vs truth):
a post-fit pose jump on the run-in leaves the follower ending at staging 0.25-0.35 m / 0.2-0.5 rad off (pass_tol),
outside the Trader's capture corridor; event_node re-sends staging, the follower's re-sent-goal rule (tight) backs up
0.8 m STRAIGHT along the wrong heading, the re-approach from there is a Dubins loop, the 10 s no-progress watchdog
aborts it ~1.8 m out, and the re-send after the ABORT backed up another 0.8 m (done_goal was still set): route reverse
2.0-2.2 m > 1.6 m.

Fix in goal_follower.py (default on, `reverse_axis_m` 2.0; 0 = old straight back-up):
- tight (back up + 0.12 m / 0.15 rad) only when the previous end was SUCCEEDED, not after an ABORT;
- a back-up for a yaw goal steers toward a point on the goal axis 2.0 m behind the goal (reverse pure pursuit,
  lookahead >= 1 m), so the re-approach is ~straight. 1.0 m overshot heading under the test plant's 0.5 s steering delay.

Tried and dropped: Trader re-prestage when the car reverses near staging (forward U-turn hit post_3 on seed 20).

| Bench (PHS 0.8) | before | after | file |
|---|---|---|---|
| car s0-19 | 18/20 | 18/20 | axis_backup_seeds0-39.txt |
| car s20-39 | 20/20 | 20/20 | |
| car_drift4 s20-39 | 15/20 | **19/20** (seed 26 route 2.10 left) | |
| car_drift4 s0-19 | (not run at 0.8) | 18/20 (2 x `far` 1.9-2.0 m) | |
| car_stall20 + floor 0.25, s20-39 | 20/20 | 20/20 | |

Tests: test_goal_follower 26 (2 new), nav suite 293 passed. match2d has its own follower twin (not changed), so the
Evader/Hunter effect needs CoppeliaSim (SIM REQUEST row).

## Prestage capture heading on the axis-back-up follower (laptop 2026-12-09 ~05:30)

The 4 failures left at PHS 0.8 (car s5/s18, car_drift4 s4/s19, seeds 0-19) are the follower's own yaw retry AT the
corner prestage: it arrives 0.9-1.2 rad off, backs up 0.8 m at 1.8-2.3 m from staging (staging reverse zone 1.10 m), so
any back-up there fails `far`. Looser Trader capture (switch to staging inside 0.6 m at a worse heading), cdb2d2c
follower, seeds 0-39 (`PHS=<rad> python tools/gates_phs.py --seeds 40 --modes car,car_drift4`), passed of 40:

| PRESTAGE_HEADING_SIMPLE_RAD | car | car_drift4 | total /80 |
|---|---|---|---|
| 0.8 (now; earlier runs) | 38 | 37 | 75 |
| 1.0 | 38 | 38 | 76 |
| 1.2 | **40** | **39** | **79** |
| 3.2 (any heading) | 39 | 39 | 78 |

drift4 seed 16 (routed block_2 contact at 48 s, pose err 2.3 m, timeout) appears at every value >= 1.0 = drift, not the
capture. 1.2 vs 0.8 = 79 vs 75 (not significant, Fisher p ~0.2): **constant NOT changed**. To change it: fresh seeds
40-79 car + car_drift4 at 0.8 vs 1.2, plus car_stall20 with TRADER_MIN_REQUEST 0.25 at 1.2. File: phs_axis_sweep_seeds0-39.txt.

## Fresh seeds 40-79, PHS 0.8 vs 1.2, incl. the Friday safety path (laptop 2026-12-09 ~06:55)

`PHS=<rad> python tools/gates_phs.py --first-seed 40 --seeds 40 --modes car,car_drift4,car_creep_blk` on johnny/dev abe2ca0
(cdb2d2c follower; car_creep_blk = base_node safety on + creep 0.10 + blocked_for wired, 4a01e6e). Passed of 40:

| PHS | car | car_drift4 | car_creep_blk | total /120 | seeds 0-79 (car + drift4 only, /160) |
|---|---|---|---|---|---|
| 0.8 | 36 | 40 | 36 | 112 | 151 |
| 1.2 | 39 | 39 | 38 | 116 | 157 |

All seeds 0-79 and every mode: 0.8 187/200, 1.2 195/200, Fisher p 0.089: still **not significant**, constant unchanged
(0.8). The 1.2 trend holds on fresh seeds.

**New failure class (car_creep_blk, safety reflex on): s65 at 0.8, s48 + s56 at 1.2 = timeout with ~390 s of safety stop
in GO_TO_POST.** s65: the car stops at (-9.22,-0.45) facing north, block (-8.99,0) 0.25 m ahead (the plan grazes it,
belief pose 0.7 m off); the reflex holds it; follower aborts, event_node re-sends and the Trader's blocked_for reorders
(70) all restart the same forward plan: nothing ever reverses. car_creep and car_safe_all fail s65 the same way.

goal_follower blocked recovery dced78e (**default OFF**, `blocked_backup_s` 3.0 under test: still while DRIVING + base_node
'Safety' reason -> back up 0.5 m straight, 30 s planning box ahead, replan; timer survives re-sends/reorders). With it ON
(`BK=3 python tools/gates_blocked.py ... --modes car_creep_blk_bk`): s65 and s48 un-stick (safety 13 / 7 s) but end
**out_of_bounds** with pose error 8-9 m and route reverse 3.7-4.7 m. NOTE: that run had the other laptop terminal's
uncommitted trader.py PERCEPTION_WAIT_S (on) + post_fit.py in the working tree. Next: trace s65 _bk (where does the pose
jump: a post fit after the back-up?) once the PostLocalizer jump gate lands, then pair car_creep_blk vs _bk on seeds 0-79.
s56 (PHS 1.2) _bk: un-sticks too (safety 389.5 -> 6.5 s) but still times out (stopped 358 s, longest stall 116 s in GO_TO_POST, route reverse 3.79 m, far 9.44 m): same pattern.
