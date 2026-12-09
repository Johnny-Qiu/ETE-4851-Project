# 2026-12-09 — Dumb robots in our path (Event 4, then Event 3), worker 55

Johnny's question: does the simple follower (controller:=simple) cope with opponents that don't react to us
(bug-algorithm / plain A* robots)? The simple follower does not steer around robots. The real car has three
things that matter here:
- base_node's LiDAR SafetyReflex stops us;
- the follower aborts after 10 s with no progress, and event_node then re-sends the goal;
- the Trader re-orders its posts after `blocked_for` > 5 s.

## Finding 0 (Friday blocker, independent of traffic): no dock with LiDAR safety on

`car.launch.py` runs base_node with `safety:=true` by default. The SafetyReflex returns 0 m/s once the corridor
clear distance is at or below its 0.10 m margin, and the post back wall is in that corridor. The Trader beeps only
at back-wall 0.03-0.07 m. So the car stops ~0.12 m short and sits in DOCK until the clock runs out.
trader2d realcar `car_safe_all` seed 0: DOCK from 28 s to the 450 s timeout, 0 trades.

Fix on branch `safety-creep` (75fbfb8), default off:
- base_node `safety_creep_mps`: forward requests 0 < v <= creep pass while the corridor is clear beyond 0.02 m.
  Event 4: `car.launch.py surface:=grass safety_creep_mps:=0.10`.
- `blocked_for` was hard-wired to 0 in game_core, so the Trader's > 5 s re-order never fired on the car. It is now
  wired: continuous base_node `safety_stop` (new drive/status field), or 10 s right after a follower no-progress abort.

## Method

- Event 4: `simulation/trader2d/realcar.py` on 899b965 (safety-creep branch).
  - `car` = the Friday car model: plant, odometry drift, LiDAR post fit, the real goal_follower with
    controller:=simple, prestage heading 0.8. Safety reflex off.
  - `car_safe` = reflex on, sees robots only.
  - `car_safe_all` = reflex on everything (the real car today).
  - `car_creep` = car_safe_all + creep 0.10.
  - `car_creep_blk` = car_creep + blocked_for wired.
  - `--traffic` = rival (docked at our first post) + counter (head-on), scripted from trader_traffic.py.
  - Seeds 0-39, simq light lane, 4 workers. Raw output: `trader_creep_s0-39.txt`, `trader_traffic_s0-39.txt`.
- Event 3: `C:\Users\johnn\Projects\_scratch\dumb_robots\parked.py` (kept as `simulation/match2d/parked_hunter.py`).
  - Our real Evader (typical v10, FLEE 1.5 / else 1.0) on the pinwheel field. The Hunter never moves or beeps.
  - Hunter placement `origin` = stays at its spawn. `route:D` = put broadside on our escape route D m ahead when
    FLEE starts.
  - Drives: `standin` = match2d GoalFollower; `car` = real goal_follower + event_node re-send + SafetyReflex,
    braking at 5 m/s^2.
  - Deadlock = standing still in FLEE for > 15 s.

## Results: Event 4, trader2d realcar, seeds 0-39

No traffic (`trader_creep_s0-39.txt`):

| Mode | passed | 4 trades + exit | median time | in 180 s | stall > 15 s | own contacts |
|---|---|---|---|---|---|---|
| car (safety off) | 35/40 | 40/40 | 174 s | 39/40 | 0 | 0 (1 routed, block) |
| car_creep (safety on, creep 0.10) | 37/40 | 39/40 | 175 s | 39/40 | 1 (seed 20, 402 s) | 0 |
| car_creep_blk (+ blocked_for) | 37/40 | 39/40 | 175 s | 39/40 | 1 (seed 20, 70 re-orders, still stuck) | 0 |

With `--traffic` (`trader_traffic_s0-39.txt`):

| Mode | passed | 4 trades + exit | median time | stopped (median) | deadlock > 15 s | we drove into a robot | robot drove into us |
|---|---|---|---|---|---|---|---|
| car (safety off) | 36/40 | 40/40 | 200 s | 29.5 s | 0 | 30 runs | 11 runs |
| car_safe (reflex sees robots only) | 31/40 | 37/40 | 200 s | 30.0 s | 3 (seeds 11, 28, 30: 269-356 s) | 14 | 23 |
| car_safe_all (real car today) | 0/40 | 0/40 | timeout | 422 s | 40 (all in DOCK) | 0 | 40 |
| car_creep | 35/40 | 38/40 | 201 s | 30.2 s | 2 (seeds 1, 17: 333-381 s) | 18 | 28 |
| car_creep_blk | 35/40 | 38/40 | 201 s | 30.2 s | 2 (same; 120 re-orders, no escape) | 18 | 28 |

In every mode: 0 own (Trader-driven) contacts, 0 restarts, 0 invalid beeps.

What the robots cost us (car_creep, traffic, the 38 heats that finish):
- **Every heat has one long stop: WAIT_POST, 20.96-21.2 s.** The rival is docked at our first post, and the
  Trader waits by design (OCCUPIED_WAIT_S 25 s, then resumes or re-orders). This is a bounded wait, not a
  deadlock. If the planner wants <= 15 s, the knob is OCCUPIED_WAIT_S in trader.py (laptop's file).
- **The safety reflex stops us for robots 0-3.2 s per heat.** blocked_for never passed 5 s because of a robot:
  0 re-orders outside the two deadlock seeds.
- **Heat time is about +26 s with traffic** (median 175 -> 201 s). No traffic heat finishes inside 180 s; without
  traffic 39/40 do.
- **Contacts with robots happen either way, and the reflex halves ours.** The scripted robots never react, and the
  2D sim has no contact physics. We drive into a robot in 30 -> 18 runs; they drive into us in 11 -> 28 runs,
  because we stop more often.

**None of the deadlocks are caused by a robot. All are localization errors.**
- car_safe seed 11: the belief is 1.9 m off at post_1. The Trader thinks it is at staging and waits in
  DOCK_WAIT_PERCEPTION forever, because no tag is visible from the true pose. That state has no timeout. Seeds 28
  and 30 were not traced.
- car_creep seeds 20 (no traffic), 1 and 17 (traffic) share one cause:
- During DEPART_TURN the PostLocalizer accepts a fit that moves map->odom by about +6 deg and 0.76 m (seed 20,
  post_1, ~34 s). There is no fit on the next leg, so the ~7 deg heading error grows to 0.7-0.9 m sideways.
- The planned line between prestages runs 0.9 m outside the announced block on the centreline: (0, 8.99) or
  (8.99, 0) in the proposal layout. With that error, the car really drives into the block.
- The reflex stops it 0.04 m short; without the reflex (car mode) it would hit the block. The follower re-plans
  the same line from its wrong pose forever. blocked_for re-orders, but the next goal is also straight through
  the block.
- Tried in scratch, not proposed: follower `blocked_detour_s` (temporary obstacle where the LiDAR sees the stop,
  back up, re-plan). It gets past the block, but the pose stays 1-3 m wrong, the car stops nose-in at the next
  post, and seed 20 still times out. The fix belongs in localization, not traffic handling.
- On the car `post_localize` defaults to false (static map->odom), but the realcar car modes simulate it ON.
  The jump may not happen on Friday; plain odometry drift over 3 minutes will. That is for the laptop (owner of
  post_fit / realcar).

Scripts (scratch): `C:\Users\johnn\Projects\_scratch\dumb_robots\` (seed_stall.py, seed_traffic.py, drift.py,
parse.py; detour\ = the dropped detour attempt).

## Results: Event 3, our Evader's FLEE with a parked Hunter (match2d, seeds 0-39)

`e3_parked_hunter_s0-39.txt`; paired detour run `e3_detour_off_s0-39.txt` / `e3_detour_on_s0-39.txt`.

| Hunter placement | standin (bench follower) | car (real follower + reflex) | car + blocked_detour_s 2 |
|---|---|---|---|
| origin (where it spawns) | 40/40 extracted | 40/40 | 40/40 |
| on our route 2.5 m ahead | 40/40 | 38/40 (seeds 22, 23 deadlock) | 40/40 |
| on our route 4 m ahead | 40/40 | 38/40 (seeds 29, 33 deadlock) | 40/40 |

- **The Evader itself re-routes round a parked Hunter.** Its escape planner treats it as the threat, and the
  stand-in never stalls.
- **The 4 car deadlocks happen at a post, not at the Hunter**, which is 9 m away by then. When the escape route
  flips back, the car's U-turn leaves its nose 0.10 m off a post. The reflex holds it there; the forward-only
  follower re-plans the same arc, aborts for no progress every 10 s (8 times) and gets the goal re-sent. The car
  sits 84-88 s until the 3:00 timeout (Hunter wins).
- **Candidate fix `blocked_detour_s` (branch `follower-detour` 6b913c1, default 0, NOT landed):**
  - when the safety stop has held a driving goal for 2 s, the follower marks the stop point as a temporary
    obstacle, backs up on full lock with the nose toward the goal (at most 0.8 m), and re-plans;
  - Event 3: 116 -> 120/120, deadlocks 4 -> 0 (all 4 changed runs went its way, sign test p = 0.125);
  - Event 4 (car_detour vs car_creep_blk, with and without traffic): no heat changes, same median times.
- **A first version that backed up 0.5 m straight did not free the post case.** The car needs the turn to swing
  its nose round.
