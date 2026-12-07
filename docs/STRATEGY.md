# Game strategy — Events 3 and 4

Source rules: *Fall 2026 AV Competition rules, Version 3* (rules draft dated 2026-11-29). Strategy agreed with
Johnny 2026-11-30. This file is the spec for the strategy layer that sits **above** Nav2: it decides *where to go
and when*; Nav2 (Smac planner + MPPI) decides *how to drive there*. Codex implements it on `sim/dev`.

Every number marked **(tune)** is a starting value to adjust in sim and on the real car; every item marked
**(pending)** depends on an organizer decision or a real-car measurement.

---

## 0. Field model (both events)

Field frame `map`: origin at the course centre, +X east, +Y north (field-map directions, not magnetic).

| Item | Value |
|---|---|
| Outer boundary | square, ±15.24 m (100 ft); out of bounds = one wheel fully across the line |
| Inner square | ±7.62 m (50 ft); posts sit at its corners |
| Zones | I (+X,+Y), II (−X,+Y), III (−X,−Y), IV (+X,−Y); centerlines are the zone borders |
| Safe-zone pairs | I ↔ III, II ↔ IV (diagonally opposite) |
| Posts | U-shape, 32 × 16 in footprint, 8 in tall; pocket ≈ 16 in wide × 8 in deep; colours red / orange / blue / violet, colour-to-corner assignment changes; opening direction per STL (`simulation/coppeliasim/assets/grass_games_map.stl`) |
| Post tags | 4 ArUco/AprilTags per post: inside face of the back wall (in the pocket), outside back face, outside of each arm. Family/IDs (pending) |
| Cinder blocks | 8 × 16 in footprint, 8 in tall. **Proposed Event 3 layout (2026-12-06, docs/RULES_CHANGES.md):** 4-block pinwheel, one per zone, centre 20 ft (6.10 m) out along each centerline and 2 ft (0.61 m) off it, long face toward the origin, coin flip picks ccw / cw mirror. Config `robot_navigation/config/event_blocks.json`. Event 4 placement pending |
| Our LiDAR | RPLIDAR C1, 12 m max, **front sector only** (INTERFACES.md). Objects under ~7 in tall are invisible to it. Planning assumption (Johnny 2026-12-06): every other team also has a 12 m LiDAR |
| Our speed | **1.64 m/s** at 100 % throttle, flying start, lane run (speed test #1, 2026-11-29). Grass not measured yet; assume 1.15–1.4 m/s (15–30 % loss). Autonomous cruise will be lower (LiDAR/telemetry 10 Hz). Old 0.225 m/s calibration figure was a slow test setting |
| Shape | wheels sit at the corners, little overhang past the axles, so short straight reversing clears obstacles |

Time budget at a conservative 0.6 m/s autonomous cruise on grass: 1 min ≈ 36 m; at 1.0 m/s: 1 min = 60 m. Every
plan below states its distance so the budget can be rechecked once grass speed (J5) is measured.

### Shared building blocks (needed by both events)

1. **Beeper** — software-controlled buzzer. `beep(duration)` = one continuous tone. Used for shots (Event 3) and
   trade confirmation (Event 4). **Hardware not on the car yet.**
2. **Object tracker** — cluster each `/scan` into blobs, drop blobs that match known posts, track the rest over time
   with a constant-velocity Kalman filter (one per blob, in `map`). Output per track: position, velocity, footprint
   size, `moving` flag (speed > 0.05 m/s (tune) for ≥ 1 s), age. This is the planned "LiDAR clustering + tracking"
   task, not a second localization EKF.
3. **Predicted-obstacle costmap layer** — mark each moving track's position predicted 1–2 s ahead (tune) so MPPI
   steers around where other robots *will* be.
4. **Geofence** — keep-out band 0.5 m (tune) inside the outer boundary. **On** for all of Event 3. **On** in Event 4
   except the final exit leg.
5. **Game clock** — starts at the referee start signal; every state below can read elapsed time.

---

## 0A. Event 1 — Tug of War (Friday; program `johnny/tug_of_war/tug.py`)

Car: 50:1 no-encoder motors (187.5:1 with the 30/8 axles, `johnny/config/drivetrain.json`), 8.6 lb + 1.8 lb ballast
= 10.4 lb. Fuses 5 A per driver, 15 A main. Rules details still to confirm: autonomous or driven, rope attachment
rules, weight limit, how a win is decided.

**Physics (2026-12-01, full gearing):** stall would give ~165 N per axle (330 N total), but grip on grass is only
μ·W ≈ 23–37 N (μ 0.5–0.8, 46 N weight). The wheels slip long before the motors work hard: at slip each motor needs
only ~22 kg·mm ≈ **0.35 A**. So "running the motors to failure" never happens; **grip is the only limit**, and pull
grows with weight: every extra pound adds ~2.9 N (μ 0.65). The gearbox continuous rating (100 kg·mm) would only be
reached at ~21 kg of car. The one way to overload the motors: the opponent drags us backwards while we drive forwards
(back-driven current ≈ up to 2× stall ≈ 6 A), which can blow a 5 A fuse.

**Weight placement:** each axle has its own motor, both far stronger than grip, so total pull ≈ μ × total weight
wherever the weight sits. What placement does change:
- **Low.** The rope tension acts at the hitch height and lifts the end of the car away from the rope by F·h/L
  (h 6 cm -> ~8 N, 17 % of the weight moves to the rope-side axle). Low weight and a **low hitch** reduce that.
- **Between the axles, slightly toward the end AWAY from the rope** (~60/40 static), so that under pull both axles
  carry about the same load: both keep grip and both keep steering authority for the heading corrections.
- **Centred left/right.** Never outside the wheelbase or high up.
- **Hitch the rope low and on the centre line**, at or near the rope-side axle. Built (2026-12-04): rope point
  **2.75 in (~70 mm) above the ground, mounted to the chassis** (was 88 mm on the bolt under the plate). A higher
  opponent hook makes the rope slope down onto our car, which adds downforce to us; keep ours low.

**Steering for corrections: opposite phase.** A sideways pull from the rope yaws the car. Opposite phase is the
mode that creates a yaw moment (front and rear axles push the ends opposite ways), so it fixes the heading with a
small angle (max 8° of the 15.84° lock: <1 % thrust loss). Same phase (crab) moves the car sideways without turning
it; we have no sensor for sideways position (no encoders, wheels slipping), so it could not be controlled. Heading
comes from the IMU (gyro-dominated while yawing, J1 analysis), target = heading at the start of the pull.

**Program:** stop the dashboard, `python3 tug.py --check` (board + IMU OK, never arms), then `tug.py` arms, waits for
Enter (or `--countdown N`), ramps 0 -> 100 % in 0.3 s, holds heading (PI, kp 0.8 ki 0.3, ±8°), re-arms itself if the
board drops out, stops on `--duration`, `touch ~/tug_stop` or Ctrl+C, logs to `~/test_logs/tug_*.csv`. It keeps
running if Wi-Fi/SSH drops (unlike the dashboard, which stops after 1 s without the browser).

**Before Friday (bench, ~20 min):**
1. Swap in the 50:1 motors; wheels in the air: `tug.py --check`, then `tug.py --duration 5`: wheels spin the
   pull direction? (if not: `--reverse`, or fix motor signs). Tilt the car by hand: front wheels steer against it?
2. Pull test with a luggage / spring scale tied to the hitch, on grass, 5 s each: 100 %, 75 %, 50 % duty, and
   ballast at the two candidate positions. Keep the best duty: spinning tyres on grass can grip less than ones
   just at the slip limit (kinetic < static friction), so 100 % is not guaranteed to pull hardest.
3. One pull with the scale pulled sideways by hand: heading hold should keep the nose on line (log shows the error).

## 0B. Event 2 — Hill Speed Race (agreed 2026-11-30)

Rules: own lane (60 in / 1.524 m wide, Johnny 2026-12-01: lane lines = edges of 60 x 60 in concrete tiles), drive uphill, break the plane of the
turnaround line (black tape), return to the start line. Leaving the lane = DNF; veering out and colliding = DQ.
Not run through Nav2: a dedicated camera lane-follower steers at camera rate (30 Hz).

```
LAUNCH  at the start signal: 100 % throttle from standstill (Johnny: little to no wheel slip in teleop launches)
        front axle steers only, rear locked; steering capped small for the first 0.5 s (tune) so a bad
        first frame cannot swerve the car
UPHILL  100 % throttle; front-only steering toward the lane centre ~0.6 s ahead (~1 m at 1.64 m/s)
        steering limit shrinks as speed rises; lane lost for > 0.2 s (tune) -> throttle 0, hold straight
TURN    turnaround tape seen by the front camera -> distance to it from its image row
        brake at the last moment that still breaks the plane: brake point = stopping distance (J7) minus
        ~0.1 m overshoot (tune) -> cross the line, stop
RETURN  no U-turn: 100 % reverse; REAR axle steers (it now leads), front locked; rear camera follows the lane
        (mirror image of UPHILL, same code and tuning)
FINISH  start line crossed (rear camera) -> throttle 0, then brake
```

Before any full-throttle autonomous run: fix the 100 %-duty steering lock-ups (signal ground) — a launch is the
largest current surge, so it is the most likely moment for a servo brown-out; J6, J7, J8; step up 25/50/75/100 %.

---

## 1. Event 3 — Search and Destroy

Rules that drive the strategy:
- Evader starts at the origin; 0:00–1:00 deployment; whole robot inside one zone; stationary 1 min from arrival.
- Hunter starts at the origin at 1:00.
- Once discovered (Hunter veers toward it) the Evader may flee immediately. If undiscovered, it must leave within
  1 min after its stationary minute ends. It wins by breaking the plane of the **diagonally opposite** zone before 3:00.
- Hunter: max 3 shots; a valid shot = one continuous beep within 18 in (closest exterior points) with clear line of
  sight. Out of bounds loses the round for either robot. Evader not extracted by 3:00 = Hunter wins.

Key geometry: for any point in a zone, the nearest point of the diagonally opposite zone is the **origin**, so the
shortest escape always heads toward the centre, where the Hunter starts. Both cars have similar speed, so a
straight chase never closes; position beats speed.

### 1A. Evader

Updated 2026-12-05 to the implemented state machine (v4 behaviour + v6 per-opponent modes, v5 stall coded but off; `robot_navigation/evader.py`); history and measured
effect of each change in `docs/EVADER_TUNING_LOG.md`.

```
SCAN    (0:00, 1 s at the origin, stationary)
  collect the cinder blocks the LiDAR tracker reports (position, yaw, length, width); posts are known
DEPLOY
  hide pose H = the pose behind a cover that hides the most of our body from the Hunter's spawn
  (origin + its first 1 m), robust to 7 cm / 0.1 rad parking error, + a little for distance from the origin
  (a farther shadow survives the Hunter's first moves). A block hides us fully only with its 16 in face
  toward the origin. Approach must be clear for the last 1.2 m -> we park nose-in toward the cover.
  on arrival (stopped) record t_arrive
HIDE    (stationary)
  track the Hunter with the LiDAR from 1:00
  discovered = Hunter heading at us (velocity within 30 deg of the bearing to us) for 0.3 s (tune) while
               within 8 m, OR Hunter within 2 m                           -> FLEE at once (rules allow it)
  stationary minute (t_arrive .. +60 s): only "discovered" may end HIDE
  after it: Hunter heading at us for 0.1 s, OR within 4 m, OR a route with >= 1.5 s time margin exists,
            OR Hunter not in view                                          -> FLEE
  v6 per-opponent mode (event_node parameter evader_leave_mode, chosen before the match):
    early   (above; use against the strong front-180 LiDAR + stereo team: patient loses there, 3 % vs 11 % in sim)
    patient after the minute only "discovered" or the leave deadline ends HIDE (Johnny's choice vs the 3 typical
            teams; equal to early in the sim)
    forward-only Hunter (evader_hunter_fov_deg 180): also leave when it drives away from us
  leave deadline: t_arrive + 115 s, and early enough to reach the safe zone before 3:00
FLEE
  if the nose is at the cover: FLEE_BACKOUT = reverse on full lock so the nose swings toward the escape
  route (stops when it points within ~30 deg of the route and the way ahead is clear; <= 1.2 m, 3 s)
  route = grid search (0.5 m) from us into the safe zone, around covers (0.5 m clearance), minimising
          travel time + penalty where the Hunter could get there within 1.5 s of us
          + penalty for every second the Hunter has a clear line of sight to us
  -> it prefers going around the far side of our cover and keeping covers between us and the Hunter
     (no line of sight = no valid shot, and the Hunter must drive around)
  replan every 0.5 s; switch route only if the new one is 0.3 s better
  lead = min over the route of (Hunter's straight-line distance to the point - our distance along the route)
FLEE_STALL (v5, OFF by default: did not beat v4, see EVADER_TUNING_LOG.md v5)  the Hunter blocks the escape
  enter when lead < 0.3 m (tune); hold point = ring 0.8/1.3/2.0 m around a cover within 4 m on the far side
          from the Hunter, or a retreat 2-3 m straight away from it; scored by reaching it before the Hunter,
          cover between us, a little toward the safe zone; switch hold point only if 1 s better
  hold still there only once discovered and while the Hunter is > 3 m away; otherwise go on to the next point
  break -> FLEE when lead >= 1.0 m (tune; it went round the wrong side / is behind us), Hunter unseen 2 s,
          or 180 s - route time - 4 s
DONE    when the safe-zone plane is crossed
```

v7 (2026-12-05): deployment fallback (accept a near-miss park that hides as well; from 45 s park anywhere fully in one
zone). Pocket hide (reverse into a U post, nose out; `pocket_hide`, OFF): never against the strong team; against the
typical teams only if practice shows they check the posts. Numbers in EVADER_TUNING_LOG.md v7.

Hide-spot rules:
- Reachable before 0:55 with margin.
- Escape length ≤ 11 m (tune). Hiding behind posts (escapes 16-22 m) tested worse against a 10 m LiDAR Hunter.
- Hiding needs the Hunter's LiDAR to be below the 8 in block / post height. A 0.41 m block only just covers our
  0.40 m car, so the Hunter usually sees us within its first metre of driving: the escape decides the round.
- Stay ≥ 0.25 m (whole footprint) from both centerlines and ≥ 0.5 m from the boundary so the whole robot is in
  one zone.

### 1B. Hunter

```
START   (1:00, at origin)
  stand still 3 s (tune) scanning; rotate in place is not possible (Ackermann), so do one slow
  forward arc to sweep the front LiDAR + front camera across as much of the field as possible;
  rear camera covers behind
  candidates = tracks not matching known posts
CLASSIFY each candidate
  moving                                  -> EVADER (certain)
  footprint ≈ 0.20 × 0.41 m and grey in camera -> cinder block (low score, keep but de-prioritise)
  anything else not on the map            -> possible evader (high score)
  shadow regions behind posts / blocks (cells the LiDAR cannot see) -> search areas
SEARCH  (no evader confirmed)
  built (hunter.py, 2026-12-04): outward spiral of viewpoints from 1.5 m, 3 m pitch, 4 per turn, to 11 m, first
  point straight ahead, then spiral back in toward the centre. match2d: Hunter 59 % -> 79 % with REACQUIRE below
  REACQUIRE (target lost from view): chase its dead-reckoned position 4 s (no shots), then resume SEARCH
  idea, not built: next target = best of (candidates, shadows) by score / travel time; viewpoint = a pose that sees behind it
  keep returning toward the centre between targets (the Evader's escape converges there)
  never sweep the outer perimeter (122 m ≈ 1.5–3.5 min at 0.6–1.3 m/s = most or all of the 2-min hunt; also
  out-of-bounds risk; and the posts are on the INNER square, not the edge)
INTERCEPT (evader confirmed)
  evader's goal is known: the zone diagonally opposite where it hid
  predict its path to the nearest crossing into that zone; drive to a point on that path that we reach first
  if it is stationary: approach directly, from the side its escape route leaves
  this is the "veering toward it" moment: it will flee now, so commit fully
  close pursuit (< 3 m gap, built): goal at the earliest reachable point ahead of it, replaced every 0.2 s; in a
  tail chase (it runs away from us at >= 0.5 m/s) the goal is kept >= 1.5 m ahead of us so Nav2 never brakes
  toward it (2026-12-06: league 82 -> 85 %)
GUARD   (built, from 1:15 with no Evader in sight): loop a 2 m circle round the centre, front LiDAR sweeping all round
  once a lap (12 m range: most of the inner field). Searching longer or farther out tested worse (74-76 % vs 81 %)
FASTER EVADER (1.6-2.0 m/s, sim 13 %): no chase catches it from behind. What helps: our own top speed (sim 12 / 18 /
  37 % at 1.2 / 1.4 / 1.64 m/s), being central when it runs, and the 3:00 timeout. A diff drive pivots in place, so
  it is only limited to wide turns while running flat out (grip: radius ~ v^2 / 4 m/s^2, 0.6-1 m)
SHOOT   (shot ladder, agreed 2026-11-30: keep firing as the gap closes)
  every shot needs: line of sight clear (no occupied costmap cells between us)
                    AND target track fresh (< 0.3 s) AND we are still closing (gap shrinking)
  shot 1: gap (closest points) < 0.40 m (tune; rule limit 0.457 m)
  shot 2: gap < 0.30 m (tune) AND at least 0.08 m closer than at shot 1
  shot 3: gap < 0.20 m (tune) AND closer than at shot 2  -- a third miss loses the round
  last chance: if the Evader is < 0.5 m from its safe-zone plane, fire the next shot at
               any gap < 0.457 m (if it crosses we lose anyway, so a held shot is worthless)
  one shot = one continuous beep (0.5 s (tune)); any valid hit ends the round
TIMEOUT if the Evader has not crossed by 3:00 we win anyway -> late in the round, guarding the centre
  and the crossings near it is worth more than searching far corners
```

---

## 2. Event 4 — Trading Post

Rules that drive the strategy:
- Start at an assigned base (pending). Visit all four posts; dock = at least two wheels inside the post's block edges,
  then the beep. Finish when one wheel breaks the outer boundary plane while exiting.
- Score = elapsed time + unvisited posts × penalty (penalty pending). Heat time limit pending (originally 3 min).
- Heat 2 has three robots on the field.

```
PLAN    (before the start)
  for each of the 24 post orders: cost = drive time base -> posts (each approached from its opening side)
                                       + dock/undock time + exit time from the last post to the nearest edge
  pick the lowest cost; if the best full route exceeds the time limit, drop the post whose
  removal saves the most time, only if that saving > the missed-post penalty
GO_TO_POST(i)
  Nav2 goal = staging pose 0.8 m (tune) in front of the opening, facing into the pocket
DOCK(i)
  final approach straight in at low speed using the tag on the pocket's back wall (camera) + LiDAR distance
  stop when front axle is inside the pocket: nose 0.05 m (tune) from the back wall
  beep(0.5 s); mark post i visited
UNDOCK(i)
  reverse straight out only until the front wheels clear the pocket (8 in deep): 0.25 m (tune), never more.
  Wheels are at the corners with little overhang, so no extra clearance is needed. Then turn (rear steering
  may join for the sharp first turn). Fixes the long back-up seen in sim
  then hand the next goal to Nav2
EXIT    after the last post
  geofence OFF; goal = point 0.3 m outside the nearest boundary edge on a clear line; full speed
TRAFFIC (all the time)
  other robots come from the object tracker; their predicted positions go into the costmap
  IF our next post is occupied by another robot -> skip ahead to the following post, come back last
  IF blocked > 5 s (tune) with no path -> replan order with that post moved to the end
  IF the post is still occupied when it is the last one left (agreed 2026-11-30):
     drive as close to the opening as is safe (stop 0.3 m (tune) from the other robot), beep, mark
     "attempted", go to EXIT. Under the current rules this does NOT count as a trade (two wheels must
     be inside the post); blocked-post rules are pending, so ask organizers to credit it.
```

Time estimate (2026-11-30, from speed test #1): drive ≈ 67 m (base → first post ~10 m, 3 sides 45.7 m, exit ~7.6 m,
lining up ~4 m) + 4 docks × ~9 s (slow 0.8 m approach, beep, 0.25 m undock, turn) ≈ 36 s.

| Average speed on grass | Total | Margin vs 3 min |
|---|---|---|
| 1.3 m/s (≈ 100 % throttle, 20 % grass loss) | ~1.5 min | ~90 s |
| 1.0 m/s | ~1.7 min | ~75 s |
| 0.6 m/s (conservative autonomy) | ~2.5 min | ~30 s |
| 0.47 m/s | 3.0 min | break-even |

All four posts fit with margin; skip a post only when blocked. Recheck when grass speed and base locations are known.

---

## 3. Open items

| Item | Owner | Blocks |
|---|---|---|
| Beeper hardware + `beep()` | Johnny | All shots and all trades |
| J5 top speed / throttle map | Johnny | Every time budget above |
| J1 lock angle | Johnny | Docking manoeuvre, short undock, MPPI |
| Tag family, size, IDs | Organizers | Docking alignment |
| Missed-post penalty, heat time limit, base locations | Organizers | Event 4 skip decision and route |
| Post opening directions from the STL | Codex | Event 4 staging poses |
| Object tracker + predicted-obstacle layer | Claude | Evader, Hunter, traffic |
| Strategy state machines in sim | Codex (`sim/dev`) | Everything above |
