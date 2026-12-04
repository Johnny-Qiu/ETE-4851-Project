# Evader state machine: tuning log

Every change to the Event 3 Evader (`ros2_ws/src/robot_navigation/robot_navigation/evader.py`) gets one entry
here: what changed, why, and the measured effect. Newest last. Numbers come from the simulators in
`simulation/match2d/` (README there). They compare versions against each other; the real car and the real
opponent will differ.

## How each version is measured

- **Scorecard** (main number since 2026-12-04): `python simulation/match2d/scorecard.py --seeds 10 --first-seed 2000`
  = 240 matches: 4 sim Hunter search styles (tour, guard, square, shuffle) × LiDAR 6 / 10 m × 1 / 3 / 5 cinder
  blocks × 10 seeds. The Hunter is the real `hunter.py` (unchanged by the Evader work). A car is seen if its centre
  or any footprint corner has a clear ray. Evader rule violations count as losses. 95 % noise band on a 240-match
  win rate around 20 % is about ±5 points: smaller differences are not meaningful.
- **Tuning seeds** 3000+ (6 per cell, 144 matches) are used to choose parameters, so the 2000+ evaluation set is
  not tuned on.
- **CoppeliaSim check**: `python simulation/match2d/coppelia_match.py --seed N` drives both cars with the native car
  plant (speed lag, coast, 15.84 deg 4WS lock). Slower to run; used for single matches and videos.
- Earlier numbers (before the scorecard existed) used `batch.py` with centre-ray visibility and are marked "old sim".

## Summary

| Version | Date | Main change | Evader wins | Measured on |
|---|---|---|---|---|
| v0 | 2026-12-01 | Codex original: hide 0.65 m behind nearest cover facing the origin, flee if Hunter < 4 m or approaching 1 s | 8 % | old sim, seeds 100-199 |
| v1 | 2026-12-04 | hide 1.0 m behind the farthest usable cover | 16 % | old sim, seeds 100-199 |
| v1 | 2026-12-04 | (same code; harder sim: corner visibility, rule referee, 4 Hunter styles) | 12.1 % | scorecard |
| v2 | 2026-12-04 | face-parked hide scored by concealment + distance; rule-correct stationary minute; leave unseen at minute end; time-margin straight routes | 21.2 % | scorecard |
| v3 | 2026-12-04 | SCAN for blocks; hide in the shadow of the Hunter's spawn (Johnny's spec); nose-in park + straight backout | 18.3 % | scorecard |
| v3.1 | 2026-12-04 | flee_reason logged; 1 s approach timer resets when the Hunter is lost | 18.3 % | scorecard |
| v4 | 2026-12-04 | react on 0.3 s of approach; steering backout toward the route; obstacle-aware grid escape planner | 26.7 % | scorecard |

## v0: Codex original (sim/dev, 2026-12-01)

Hide 0.65 m beyond the cover centre that is nearest the origin, facing the origin. FLEE if the Hunter is within
4 m or approaching for 1 s, or 60 s after arrival if it is far and moving away, or at a deadline. Straight
axis-aligned routes to four crossing points scored by closest approach to a constant-velocity Hunter prediction.

- Old sim, seeds 100-199: Evader 8 %. 89/100 matches had the Evader hit its own cover: 0.65 m left the nose
  0.25 m from the block, too close to turn out with a 0.4-0.55 m turning radius.

## v1: hide farther back, farther cover (2026-12-04)

`hide_offset` 0.65 → 1.0 m, `hide_pick` nearest → farthest (escape still ≤ 11 m).

- Old sim seeds 100-199: 8 % → 16 %, cover-contact matches 89 → 6.
- Swept and rejected: threat radius 7 m, time-advantage route scoring (worse than closest-approach).

## Sim made harder (no Evader change)

Corner visibility (was centre ray only, which flattered the Evader), referee checks the Evader rules, four
Hunter search styles, the scorecard. v1 on it: 12.1 %. Found: a 0.41 m block cannot hide a 0.40 m car from a
corner-seeing LiDAR in most poses, so the Hunter usually sees the Evader at 1:00.

## v2: concealment-scored hide, rule-correct timing, time-margin routes (2026-12-04)

- Hide: candidates alongside each cover face, 0.25 m gap (Nav2 inflation 0.45 m), whole robot ≥ 0.25 m inside one
  zone, escape ≤ 11 m; score = concealment from the origin and 1.5 / 3 m rings + 0.08 per m from the origin.
- Rules: in the stationary minute flee only when discovered (approaching ≥ 1 s or < 2 m). v0 also fled at 4 m,
  which could break the rule after a late arrival.
- After the minute: leave at once if the Hunter is not in view; otherwise when the best route has ≥ 1.5 s margin.
- Routes: straight, direct or via a side zone, scored by worst (Hunter time − our time) along the route.
- Scorecard: 12.1 % → 21.2 %. Tried and dropped: hiding behind posts with escapes up to 16-22 m (worse vs a 10 m
  LiDAR Hunter).

## v3: scan and hide in the spawn shadow (2026-12-04, Johnny's spec)

Johnny saw the Evader hide behind a block's 8 in end. Spec: scan the field for the middle cinder blocks and hide
behind the one that covers most of the body from the Hunter when it spawns at 1:00.

- SCAN state (first 1 s at the origin) collects grey-block tracks (x, y, yaw, length, width).
- Hide = pose grid behind each cover, scored by the share of body points hidden from the spawn, worst case over
  parking error (7 cm, 0.1 rad). A 16 in face toward the origin hides the car fully; an 8 in end at best 62 %.
- The last 1.2 m of the approach must be clear, so the car parks nose-in and FLEE starts with a straight reverse
  (FLEE_BACKOUT, 0.7 m at 0.5 m/s).
- Spawn-only scoring: 11.7 % (the shadow of a near block sweeps away at the Hunter's first move). Adding a 1 m ring
  of Hunter positions and the distance term: 18.3 % (vs v2 21.2 %, within noise).
- CoppeliaSim: 8 seeds that escaped in 2D after a "heading at us" trigger all became Hunter wins: the straight
  backout took ~1.7 s with the real speed lag.

## v3.1: flee reason and timer fix (2026-12-04)

`flee_reason` records why HIDE ended; the 1 s approach timer resets when the Hunter drops out of view.
Video: `simulation/match2d/videos/event3_coppelia_lidar_detect_flee.mp4` (LiDAR fan, tracked Hunter heading,
"heading at us 0.1 / 1.0 s" → FLEE). Scorecard 18.3 % (no strategy change).

## v4: react fast, back out toward the escape, plan around obstacles (2026-12-04)

Johnny on the v3.1 video: the Evader had already seen the Hunter coming with its LiDAR and should have started
driving away at once, using the cinder block as an obstacle: in that run, drive out to the left of the block to
avoid the Hunter. Strategy (`STRATEGY.md` 1A) updated to match; the rule basis is unchanged (leaving the
stationary minute is allowed once discovered).

Changes (`evader.py`, all constructor tunables):
- Discovery: Hunter heading at us for `discover_s` 0.3 s (was 1 s) and within `discover_range` 8 m, or within
  2 m. After the stationary minute `react_s` 0.1 s. Fewer false alarms than it sounds: the heading test is the
  velocity within 30 deg of the bearing to us.
- FLEE_BACKOUT: reverse on full lock (`turn_radius` 0.45 m, 0.6 m/s) so the nose swings toward the first route
  waypoint; stop when within ~30 deg of it with 0.8 m clear ahead, ≤ 1.2 m or 3 s. CoppeliaSim seed 17: backout
  1.7 s → 0.6 s, flee 0.6 s earlier.
- Escape planner (`route_mode='grid'`): Dijkstra on a 0.5 m grid from us into the safe zone. Covers are
  impassable with 0.5 m clearance (0.2 m within 1.2 m of the start, so it can leave its own hide). Step cost =
  travel time (+ turning onto the first step) + 3 × (1.5 s − time margin) when the Hunter could reach the spot
  within 1.5 s of us + 2 s per second in the Hunter's clear line of sight + 3 s per step within 1.2 m of the Hunter.
  Path shortened by string-pulling; replanned at 2 Hz, switched only when 0.3 s better.

Tuning (seeds 3000+, 144 matches each), in order:

| Variant | Evader wins | Evader contact matches* |
|---|---|---|
| straight routes + fast reaction + steering backout only | 14.6 % | 13 |
| grid planner, cover clearance 0.35 m | 25.0 % | 43 |
| margin weight 10 / 30 | 20.1 / 25.7 % | 62 |
| clearance 0.5 m everywhere (planner failed at the hide → straight-route fallback) | 16.7 % | 0 |
| 0.5 m, 0.2 m near the start | 27.1 % | 47 |
| + exposure weight 2 (prefer staying behind cover) | 29.2 % | 50 |
| + backout ends with 0.8 m clear ahead | | 2 / 24 Evader |
| + hard 1.2 m keep-out around the Hunter | 16.7 % | |
| keep-out as 3 s penalty instead (final) | 24.3 % | |

*Before the per-car split this counted both cars.

Evaluation (seeds 2000+, 240 matches): **v3.1 18.3 % → v4 26.7 %** (27.5 % without the keep-out penalty, within
noise; kept because without it the planner ended a route 0.3 m from a Hunter parked on the crossing).
By Hunter style 25 / 28 / 32 / 22 %; LiDAR 6 m 38 %, 10 m 15 %.

CoppeliaSim seed 17 (`simulation/match2d/videos/event3_v4_seed17_around_block.mp4`): FLEE at 1:07.0 (was 1:07.6),
backs out and drives left around the block with it between us and the Hunter (no line of sight), then turns
north for the safe zone. The Hunter came from that side and shot at 1:10.0.

What limits v4, next steps:
- When an equal-speed Hunter is already between us and the safe zone, no route arrives first; the planner only
  picks the least bad. Next: a stall mode for that case (keep the cover between us, kite it around the block, break
  for the zone when it commits to the wrong side), scored by the same planner costs.
- Against a 10 m LiDAR the Evader is seen within the Hunter's first metre (15 % wins vs 38 % at 6 m). Hiding
  farther from the centre helps only up to the 11 m escape limit.
- Real car: grey-block tracks need yaw/length/width; FLEE_BACKOUT sends a direct reverse velocity, which
  event_node publishes when the decision has no goal; confirm Nav2 does not fight it.
