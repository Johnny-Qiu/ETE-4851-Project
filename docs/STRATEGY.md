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
| Cinder blocks | 8 × 16 in footprint (assume 8 in tall), count and positions unknown until competition day |
| Our LiDAR | RPLIDAR C1, 12 m max, **front sector only** (INTERFACES.md). Objects under ~7 in tall are invisible to it |
| Our speed | last calibration cruise 0.225 m/s (`robot_nav_calibration` 2026-11-06). Max speed unknown → **J5** |

Time budget at 0.225 m/s: 1 min ≈ 13.5 m. Every plan below states its distance so the budget can be rechecked once
J5 gives the real top speed.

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

```
DEPLOY  (0:00)
  choose hide spot H (rules below); drive there; on arrival record t_arrive
  park facing the origin (front LiDAR then watches the Hunter's start), back to the cover
HIDE    (stationary)
  track the Hunter from 1:00
  IF Hunter track is heading toward us (bearing to us within 30° (tune) of its velocity, for ≥ 1 s)
     OR Hunter within 4 m (tune)                       -> FLEE
  IF t_now >= t_arrive + 60 s AND Hunter is far (> 6 m (tune)) and moving away -> FLEE
  IF t_now >= t_arrive + 60 s + 40 s (tune: leave margin to reach the line by 3:00) -> FLEE
FLEE
  two routes: through each of the two side zones (e.g. from I: via II or via IV)
  pick the route whose closest approach to the Hunter's predicted path is largest
  goal = a point 0.3 m inside the safe zone across the chosen border; drive at max speed
  re-pick the route every 1 s if the Hunter moves to block it
DONE    when the safe-zone plane is crossed
```

Hide-spot rules:
- Reachable before 0:55 with margin: radius ≤ ~12 m at current speed.
- Escape length ≤ 8 m (tune) so the run takes < ~35 s at current speed.
- Prefer behind a cinder block or post **relative to the origin** (blocks the Hunter's first look). Note posts are
  only 8 in tall: they hide us only from LiDARs mounted below that.
- Avoid the post corners themselves as a default: they are the first places hunters check, and the escape from a
  post is 10.8 m through the centre.
- Stay ≥ 0.5 m from both centerlines and the boundary so the whole robot is inside one zone.
- Starting choice (sim to confirm): ~4–5 m from the origin, on the side of a cover object away from the origin,
  near the middle of the zone's inner half. On competition day pick the best cinder block that fits these rules.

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
  next target = best of (candidates, shadows) by score / travel time; viewpoint = a pose that sees behind it
  keep returning toward the centre between targets (the Evader's escape converges there)
  never sweep the outer perimeter (122 m ≈ 9 min at current speed; also out-of-bounds risk)
INTERCEPT (evader confirmed)
  evader's goal is known: the zone diagonally opposite where it hid
  predict its path to the nearest crossing into that zone; drive to a point on that path that we reach first
  if it is stationary: approach directly, from the side its escape route leaves
  this is the "veering toward it" moment: it will flee now, so commit fully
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
  reverse straight out only until the next leg is drivable: max 0.4 m (tune), never more
  (fixes the long back-up seen in sim)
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

Distance check at current speed: base → 4 posts around the 15.24 m square → nearest edge ≈ 55–65 m ≈ 4–5 min, so
either the speed goes up (J5) or a post gets skipped. Revisit once J5 and the penalty are known.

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
