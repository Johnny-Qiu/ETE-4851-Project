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
- **Memory Hunter** (since v5): `scorecard.py --hunter-memory` wraps the real Hunter so that when it loses the
  Evader it drives to the last-seen spot (pushed 1.5 s along its last velocity) before resuming its search. The
  real `hunter.py` forgets at once, which flatters any hiding trick; a change has to hold up against both.
- **"Hunter ahead" subset** (since v5): the scorecard also prints wins among matches where, when HIDE ended, the
  Hunter could reach our best route ahead of us (`flee_margin` < 0).
- **v6 scorecard** (main number from v6 on): `python simulation/match2d/scorecard.py` = 120 field layouts
  (seeds 5000+; each seed picks its own Hunter search style and 1 / 3 / 5 blocks) x 2 opponents = 240 matches.
  Tuning seeds 6000+. `--compare KEY=VALUE` runs a variant on the same matches and reports the matches only one side
  won with a sign test (p < 0.05 = a real difference). The old matrix is `--suite legacy` (v0-v5 numbers).
  Why: the legacy suite reused each seed's field in all 24 cells, so 240 matches were only 10 layouts and a bad
  layout counted 24 times (v4 vs v5 on tuning seeds after 48 matches: 21 vs 5 wins; after 144: 35 vs 46).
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
| v5 | 2026-12-05 | FLEE_STALL: hold behind cover / retreat when the Hunter blocks the escape, break when our lead opens. **Not adopted** (`stall=False` default = v4) | 22.9 % (stall on) | scorecard |
| v6 | 2026-12-05 | opponent models (differential drive; typical / strong), new scorecard; per-opponent modes: leave early vs strong (patient significantly worse), early = patient vs typical | typical 27.5 %, strong 10.8 % | v6 scorecard |
| v8 | 2026-12-05 | stealth + wide escape routes, re-hide behind big cover; on vs typical, off vs strong (`evader_v8`) | typical 26.7 -> 40.8 % (p = 0.003), strong 18.3 % (v8 off) | v6 scorecard (+ v7 U posts) |
| v8.1 | 2026-12-06 | v9 step 0: one-face block tracks -> full blocks, 180 deg scan turn at the origin; **re-baselined** on realistic LiDAR + current Hunter (desktop merge) | 28.3 % (typical 40.0, strong 16.7) | v9 scorecard `--match-day`, held-out |
| v8.2 | 2026-12-06 | Event 3 pinwheel field (proposed rules): random hide among the good blocks (`hide_pick='random'`), car placed facing away from it; sim fix: random Hunter spawn heading | 20 ft pinwheel typical 69 %, strong 43 % (= fixed hide; no search style below 39 %) | `rules_experiments` sweep, 252 layouts, coin flip |
| v10 | 2026-12-07 | Tall opponents (see over 8 in blocks and posts; Johnny: half the teams); front + rear cameras fused with the LiDAR (`robot_perception/fusion.py`); open hide 11-13 m out vs typical; stationary-minute discovery cap; strong-tall waits 1 s | held-out 40.9 -> **67.9 %**: typical short 68 -> 93, tall 48 -> 92; strong short 37 -> 39, tall 10 -> 48 (vs a 12 m typical: 28 -> 67) | `evader_bench.py --v10 --cameras`, 126 pinwheel layouts x 4 cells |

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

## v5: stall mode (2026-12-05), not adopted

Goal (Johnny, after the v4 seed 17 video): when the Hunter is already between us and the safe zone, don't race it;
keep cover between us, make it commit to one side, then break for the zone.

What the v4 losses look like (tuning seeds 3000+, 144 matches, `losses.py`-style analysis):
- When v4 leaves HIDE the Hunter is **always** on the safe-zone side of us (it starts at the centre, and every
  escape heads toward the centre).
- 106 of 109 hits were **head-on**: we drove toward the Hunter and were shot a median 4.8 s after leaving.
- Hunter within 4 m when we left: 0 / 23 wins. 4-7 m: 30 / 104. Over 7 m: 5 / 17.
- The v4 time margin (`flee_margin`) was negative in all 144 matches and did not predict the result (the most
  negative bin won most often), so it cannot be the stall trigger.

Built (`evader.py`, all constructor tunables, `self.state` stays 'FLEE', decision label `FLEE_STALL`):
- `route_lead`: min over the escape plan of (Hunter's straight-line distance to a point - our distance along the
  route to it). A chase from behind keeps it near the current gap; a Hunter on the route makes it negative.
- Enter STALL when the Hunter was seen in the last 2 s and lead < `stall_enter_m` 0.3 m. Hold point = rings
  0.8 / 1.3 / 2.0 m around covers within 4 m, on the far side from the Hunter, or a retreat 2-3 m straight away
  from it (`stall_away`); cost = -(time margin to reach it, capped 2 s) + 1.5 x share of our body the Hunter can see
  + 0.15 / m to the safe zone; switch hold point only if 1 s better; points >= 1.5 m inside the boundary.
- Break (back to the escape route) when lead >= `stall_break_m` 1.0 m, the Hunter is unseen for 2 s, or at
  180 s - route time - 4 s.
- Never stop with the Hunter within 3 m. Before being discovered it never parks either (`stall_hold_undiscovered`
  False): the rules want an undiscovered Evader to leave, so parking somewhere else is a grey area for Johnny.

Iterations (tuning seeds 3000+, 144 matches; v4 = 35 wins):

| Variant | Wins / 144 | Notes |
|---|---|---|
| enter on time margin < 0, hold point re-picked every replan | - | seed 17: lost a match v4 wins (the hold point hopped, the car stopped, Hunter 1 m behind) |
| enter/break on lead, never stop with the Hunter close, parks anywhere | 44 | head-on hits 106 -> 55, but 92 hits now during the stall |
| same, stall only after discovery | 31 | most of the gain is from matches that leave on "route open" / "not in view" |
| stall on any exit, never park before discovery | 34 | |
| ... stall_break_m 0.5 / 1.5, stall_enter_m 1.0, stall_moving_m 2, no retreat points | 31 / 30 / 31 / 34 / 35 | all within noise |
| parks anywhere (`stall_hold_undiscovered=True`) | 46 | memory Hunter: 44 (v4 vs memory Hunter: 35) |

Evaluation (seeds 2000+, 240 matches; v4 = 26.7 %):

| Variant | Normal Hunter | Memory Hunter | Out of bounds |
|---|---|---|---|
| v4 (`stall=False`) | 26.7 % | 20.0 % | 0 |
| v5, never park before discovery | 22.5 % | | 17 |
| v5, parks anywhere | 23.3 % | 21.7 % | 8 |
| + hold points >= 1.5 m from the wall (bug fix checked on these seeds) | 22.9 % / 23.8 % (parks) | | 9 / 2 |

The +8 points on the tuning seeds did not carry over: with 144 matches the 95 % band is about +-7 points, so that
was noise plus some fitting to those fields. **v5 stays in the code but off (`stall=False`); the default is v4.**

Why it did not help, from the traces:
- It triggers in 234 of 240 matches: by the lead test the Hunter is almost always in the way when we leave.
- A 0.41 x 0.20 m block is smaller than our turning circle (0.45-0.55 m radius), so circling it does not keep it
  between the cars; the hold point changes side and the car loses speed turning, and an equal-speed Hunter that
  is within ~1.5 m closes the gap. About half the hits in the stall come from behind.
- Retreats straight away from the Hunter run toward the boundary (hides are near the edge), hence the
  out-of-bounds losses before the 1.5 m wall margin.

Next to try (in order):
1. Stall only when it can work: the Hunter > ~4 m away (we have time to reposition) and cover big enough to orbit
   (posts, or two blocks close together); otherwise run the v4 escape at once.
2. Pick the hide for the escape, not only for concealment: prefer hides whose cover sits between the hide and
   the centre-side route, so the first seconds of the flee are already behind cover.
3. Ask Johnny about the rules point: may an Evader that left its hide undiscovered park again elsewhere?
4. CoppeliaSim check of whichever variant wins, then the real car.

## v6: real opponents, better scorecard, per-opponent modes (2026-12-05)

Johnny: all four opposing teams use differential drive robots. Three are a bit slower than us, with a LiDAR like
ours and a slightly smaller robot; one is faster, with a front 180 deg LiDAR and a stereo camera. Plan: against the
weaker-sensing teams stay still until the Hunter actually turns toward us; against the strong one, leave before it
discovers us.

Sim changes (`simulation/match2d`):
- Differential drive car model (`CarConfig.drive='diff'`): pivots in place (2.5 rad/s), yaw rate limited to
  1.5 m/s^2 / speed when fast; `DiffFollower` turns in place when the path is > 0.6 rad off its heading.
- Sensors (`Sensor(range, fov_deg, confirm_s)`): field of view around the heading, and a confirmation time
  (target must stay in view that long before it is reported). Cameras are treated like the LiDAR (no seeing over
  cover).
- `OPPONENTS` profiles (numbers are guesses, change them when the real ones are known):

| Profile | Drive | Top speed (ours 1.2 m/s) | Size | Sensing | Behaviour |
|---|---|---|---|---|---|
| typical (3 teams) | diff | 1.0 m/s | 0.30 x 0.30 m | 360 deg LiDAR 6 m, 0.5 s to confirm | our hunter.py |
| strong | diff | 1.35 m/s | 0.30 x 0.30 m | front 180 deg LiDAR 10 m + 90 deg camera 8 m | hunter.py + chases the last-seen spot |
| twin | = our car | 1.2 m/s | 0.40 x 0.30 m | 360 deg, MatchConfig.lidar_range | hunter.py (pre-v6 sim) |

- The Evader is told the opponent's top speed (`hunter_speed`), as it would be before a real match.

Evader changes (`evader.py`, all defaults = v4 behaviour):
- `leave_mode='early'` (v4) or `'patient'`: after the stationary minute stay hidden until discovered (Hunter heading
  at us within 8 m, or within 2 m) or the leave deadline (arrival + 115 s, and early enough to reach the zone).
- `hunter_fov_deg` (default 360): for a forward-only Hunter, leave once it drives away from us (we are outside its
  view + 20 deg, "Hunter facing away") and do not count route points outside its view as exposed.
- `event_node` parameters `evader_leave_mode`, `evader_hunter_fov_deg`, `evader_opponent_speed_ratio` set these per
  match (not yet run under ROS: check on the car).

Results (v6 scorecard):

| Test | Seeds | Typical | Strong |
|---|---|---|---|
| early (v4) vs patient | tuning 6000-6059 | 20 vs 17 / 60 | 8 vs 4 / 60 |
| early vs early + hunter_fov_deg=180 | tuning 6000-6119, strong only | | 12 vs 14 / 120 (p = 0.63) |
| **early vs patient (evaluation)** | **5000-5119** | **33 vs 36 / 120 (p = 0.69)** | **13 vs 4 / 120 (p = 0.02)** |
| strong, hunter_fov_deg 360 vs 180 | 5000-5119 | | 14 vs 13 / 120 |

Findings:
- **Strong opponent: leave early.** Patient loses significantly (3 % vs 11 %): it finds a parked Evader in almost
  every match, and once a faster Hunter has found us the escape fails. This matches Johnny's plan.
- **Typical opponents: early and patient are even** (53 / 180 each over tuning + evaluation). In the sim the
  Hunter still finds the parked Evader in 235 / 240 matches, because the sim opponent runs our systematic search
  tour. If the real teams search less systematically, patient should gain; watch this in practice matches. Either
  mode is fine against them; patient is Johnny's preference.
- The forward-only-view tricks (`hunter_fov_deg=180`) make no measurable difference (+-1 match): it rarely drives
  directly away from us while we are hidden. Kept (harmless) but not relied on.
- Against the strong opponent the sim gives about 11 %, against the typical ones about 28-30 %.
- Bug found (also in v4): seed 5080 (1 block, square) the Evader never parks at its hide and is DONE at 0:55
  (deployment deadline), a rule loss. It should switch to a reachable hide instead of giving up.

Match-day settings (event_node parameters):

| Opponent | evader_leave_mode | evader_hunter_fov_deg | evader_opponent_speed_ratio |
|---|---|---|---|
| the 3 typical teams | patient (or early: equal in the sim) | 360 | ~0.85 (measure) |
| the strong team | early | 180 | ~1.1 (measure) |

Next:
1. Measure the real opponents if possible (top speed, LiDAR range, how they search) and update `OPPONENTS`.
2. Fix the deployment give-up (seed 5080): fall back to the next reachable hide well before 0:55.
3. Strong opponent: the only lever left in the sim is not being found during the stationary minute (it finds us in
   half the matches before we may move): hide choice against a 10 m front-view searcher, e.g. hides it reaches
   last on its likely tour.
4. Real car: run event_node with the new parameters; CoppeliaSim check of a typical-opponent match.

## v7 part 1: deployment fallback, U-post fix, pocket hide trial (2026-12-05)

**Deployment give-up (seed 5080), fixed.** The hide was 4.5 m away; the Nav2 stand-in reached it at 10 s within 4 cm
but 9 deg (0.16 rad) off the hide yaw. Arrival needed < 0.15 rad, so the follower backed off 1 m and re-approached
~20 times, always slightly off, and at 0:55 the Evader gave up (DONE = not parked = rule loss, and it would never
flee). Fix (`evader.py`): accept a stopped pose within `park_accept_m` 0.3 m that hides at least as well (hidden
share >= goal - 0.05); from `settle_s` 45 s accept any stopped pose fully inside one zone; at 50 s stop if inside
one zone. Seed 5080 now parks at 10.4 s and wins; 0 rule losses in 480 matches (v6: 2).

**Sim bug: posts were turned 90 deg.** `match2d` made each post a box with its 32 in side along the radial line, so
only the 16 in side faced the origin. Now each post is the U from `config/event_posts.json`: back wall (32 in) toward
the origin, 16 x 8 in pocket opening outward, as three boxes (back wall + two arms) so a car can park in it. The
Evader's map keeps each post as one solid box. Baseline after the fix (v6 settings, seeds 5000-5119): typical
29.2 % (was 30.0), strong 18.3 % (was 11.7: more cover near the posts). Real car: `event_node.py` still passes posts
as bare centres (0.45 m squares) - to fix with the car check.

**Pocket hide (Johnny's idea): `pocket_hide=True`.** Reverse into the nearest post pocket (keeps the zone the cover
choice picked), nose out. Deploy: forward to a point 1.0 m beside the U, then a staging pose 1.6 m out on the
pocket axis facing outward, then reverse in on the axis (steer so sin(yaw error) = 3 x lateral error, stop 0.03 m
from the back wall; real car: rear camera on the back-wall tag gives the same errors). Parks by ~27 s, 0.235 m
from the back face, 0 lateral error in the sim. Flee: 0.6 m straight out, then the normal escape planner. Earlier
staging (1.2 m out, no side point) clipped an arm in every match.

New sim-only Hunter style `posts` (`scorecard.py --hunter-style posts`): checks each U from 2.8 m outside its
opening, random order, back through the centre. None of the four v6 styles ever goes past ~7 m, so they can never
look into a pocket (the openings face outward); the organisers expect Evaders "inside a U".

Results, paired on the same 120 layouts x 2 opponents (logs: `johnny/test_logs/2026-12-05_evader_v7_pocket/`):

| Hunter search | Opponent | Cover hide (v6) | Pocket hide | p |
|---|---|---|---|---|
| v6 mix (never checks posts) | typical (patient) | 35 / 120 | 31 / 120 | 0.66 |
| | strong (early) | 22 / 120 | 14 / 120 | 0.20 |
| checks the posts | typical (patient) | 26 / 120 | **57 / 120** | < 0.001 |
| | strong (early) | 38 / 120 | **1 / 120** | < 0.001 |

Findings:
- **Strong opponent: never use the pocket.** If it checks the posts it finds us in a dead end (1 win in 120).
- **Typical opponents: the pocket is no worse when they ignore the posts and much better when they check them**
  (in the sim the slower Hunter is out at the corners when we leave). Plausible but rests on guessed search tours.
- Results are sensitive: an earlier pocket run (before the staging fix) gave strong 35 / 120 and tour-style 64 %
  instead of 6 %. Single-style numbers swing with small timing changes; trust only the paired totals.
- In the pocket the sim Hunter almost never discovers us; the match is decided by where it is when we leave.
- Not checked: our real LiDAR is front-sector only (sim Evader sees 360 deg; walls block most of it in the pocket
  anyway); 5 cm side clearance reversing on grass; whether real teams check the posts.

Default stays `pocket_hide=False`. Not wired into `event_node` yet.

Next:
1. Watch practice matches: do the typical teams drive out to the posts? That decides the pocket for them.
2. If yes: event_node parameter `evader_pocket_hide` + pockets from `event_posts.json`, and a reverse-into-pocket
   test on the real car (rear camera + back-wall tag) on a mock U of cinder blocks.
3. Fix event_node's post covers (bare centres -> real U boxes).

## v8: stealth routes, wide routes, re-hide behind big cover (2026-12-05)

Johnny's points: (1) the Hunter spawns knowing nothing, so it has to search blind; a longer route around the
outside can beat the diagonal through the centre. (2) We keep speed in tight turns, so swing hard around obstacles
to shake off a chasing Hunter. (3) Rules: after the stationary minute the Evader may head for the safe zone without
being discovered, and **it may stop and hide again on the way**. (4) We will not see the other teams' strategies
before match day.

How the v7 losses happen (tuning seeds 6000-6119, early mode, `losses.py`-style, scratch):
- Hit from behind: **3 of 190 losses**. Head-on 124, from the side 63. A juke against a chase from behind has
  almost nothing to fix in the sim.
- Strong opponent: the Hunter was within 4 m when we left the hide in 59 / 120 matches (3 wins): it found us
  while we were parked. Typical: 34 / 120 (8 wins).
- Where we left with the Hunter far away (> 6 m), it was at the centre (median 0.7 m from the origin, it had just
  spawned) and our route still passed within ~3 m of it: the v4 planner assumes the Hunter knows our route and
  races us to every point, so a long route always looks worse.

Built (`evader.py`, all off by default):
- `stealth`: until the Hunter is **chasing** (seen within `chase_range` 8 m with its velocity pointed at us, or
  within 2 m, in the last 2 s), the escape planner prices each step by exposure only: inside the opponent's sensor
  range (`hunter_range`), field of view and line of sight costs `stealth_weight` 6 s per s; no race margin. Once
  it chases, the v4 cost comes back.
- `wide_routes`: the planner searches the whole field (0.8 m inside the boundary), so a route can go round the
  outside and cross into the safe zone far from the centre.
- Juke / re-hide = v5 stall restricted to **big cover** (`stall_min_cover_m` 0.7: the U posts, or blocks within
  0.8 m of each other merged into one box), no open-field retreats, and parking allowed before discovery
  (`stall_hold_undiscovered`, now legal). The v5 finding still holds: a single block (0.41 x 0.20 m) is smaller
  than our turning circle, so we do not orbit lone blocks.
- `hunter_range`: the opponent's sensor range for the exposure test (was our own 10 m for everyone).
- `match2d`: `CarConfig.grip_accel` caps our speed in turns at sqrt(grip / curvature) (None = no cap, as before).
- `event_node`: parameters `evader_v8` (bool) and `evader_opponent_range_m`; posts now go to the Evader as their
  real boxes from `event_posts.json` (were 0.45 m squares, v7 open item).

Results (v6 scorecard; typical opponent given `hunter_range=6`):

| Test | Seeds | Typical | Strong |
|---|---|---|---|
| early vs patient (Johnny's point 3/4) | tuning 6000-6119 | 37 vs 27 / 120 | 13 vs 7 / 120 (all: p = 0.03) |
| wide routes alone | tuning | 37 vs 34 | 13 vs 14 |
| hunter_range 6 (typical) | tuning / eval 5000-5119 | 37 -> 48 / 29 -> 32 (p = 0.58) | |
| + stealth + wide | tuning | 48 -> 55 (p = 0.23) | 13 -> 9 (p = 0.29) |
| + big-cover re-hide | tuning | 55 -> 57 (6 matches differ) | 9 -> 9 |
| **v8 all vs v7 (both typical hunter_range 6)** | **eval 5000-5119** | **32 -> 49 (p = 0.003)** | **22 -> 17 (p = 0.23)** |

Findings:
- **Typical opponents: v8 on.** Significant on the held-out seeds, same direction on the tuning seeds. Most of it is
  the stealth / wide routes; the big-cover re-hide only triggers in ~10 / 120 matches (1-5 random blocks, posts far
  out at the corners), so it rarely matters in this sim. On a real field with more or bigger cover it could matter more.
- **Strong opponent: v8 off.** Worse on both seed sets (not significant). It is faster with a 10 m front view, so
  a longer route gives it more time to come across us.
- **Leave early against everyone** (Johnny's point 4: we cannot tune per team strategy before match day).
- The juke against a chase from behind is not tested in isolation: the sim almost never produces that chase,
  because hunter.py aims at where we will be, so it comes at us head-on. Real teams that chase straight at us
  (pure pursuit) would produce it more often.

Match-day settings (event_node parameters):

| Opponent | evader_leave_mode | evader_v8 | evader_opponent_range_m | evader_hunter_fov_deg | evader_opponent_speed_ratio |
|---|---|---|---|---|---|
| the 3 typical teams | early | true | their LiDAR range (sim 6) | 360 | ~0.85 |
| the strong team | early | false | 10 | 180 | ~1.1 |

Next:
1. Real car: `johnny/diagnostics/circle_slip.py` full-lock circles on grass at 0.4-1.2 m/s (grip vs speed). Put the
   measured sideways limit into `CarConfig.grip_accel` (`lateral_g` x 9.81) and re-run the v8 numbers.
2. Run event_node with `evader_v8:=true` on the car (not yet run under ROS).
3. A juke test that does not depend on hunter.py: a sim Hunter that chases straight at our current position.

## v9 plan: corner break against a chasing Hunter (2026-12-05 plan; revised and started 2026-12-06)

### Update 2026-12-06: desktop Hunter + sim changes merged (sim/event3 -> johnny/dev, 71b1c46)

What the desktop session changed, and what it means for v9:
- **Realistic sensing is now the match2d default** (`sensing='scan'`): simulated RPLIDAR C1 scans (0.72 deg, 10 Hz,
  2 cm noise) through the real `robot_perception` clustering + Kalman tracker. A car is seen only with 3+ returns
  (the old model counted one clear footprint corner). Our car's LiDAR is front 180 deg, 0.14 m ahead of centre.
  So the front-sector half of step 1 is done in the sim; the rear camera is still missing (our Evader is blind
  behind until it is added).
- **Bug for us (step 0 below):** with the real tracker a cinder block arrives as one face (centre pulled ~0.1 m
  toward the viewer, size a lower bound such as 0.16 x 0.05 m, sometimes the wrong axis). `add_scanned_covers`
  uses it as-is, so the hide can overlap the real block: the Evader fails to deploy by 1:00 in 22-27 % of matches
  in the desktop's Hunter bench. Also, in SCAN the front-only LiDAR sees only the blocks ahead.
- **The worst-case Hunter of step 5 already exists in hunter.py:** within `close_m` 3 m of a moving target it chases
  directly, aiming at the earliest point on our line it can reach (cap 2 s, `close_lead_s=-1`, default), new goal
  every 0.2 s. `close_lead_s=0` is pure pursuit of our current position. The search is now an outward spiral
  (`hunter_style='spiral'`) with REACQUIRE (chases our dead-reckoned spot 4 s after losing us). These replace the
  "lead / pursuit" Hunters the plan was going to write.
- **Differential-drive model**: the desktop's version is kept (yaw rate 3 rad/s, yaw accel 10 rad/s^2, wheel-speed
  limit |v| + |w| x track/2 <= max speed, grip |v x w| <= `lat_accel`). Its `lat_accel` is the opponent turn limit
  that step 5 sweeps. The typical / strong profiles keep the v6-v8 numbers (2.5 rad/s, lat_accel 1.5).
- Desktop Hunter win rates in its own bench (our Evader): points sensing 88 % -> scan 76 %. Every v0-v8 Evader number
  above was measured with the optimistic points model and an older Hunter, so **v8 must be re-baselined first**.

Revised order: step 0 (block fix) -> re-baseline v8 (scan sensing, current Hunter, 'spiral' added to the Hunter
style mix) -> step 1 rear camera in the sim -> chase suite + v9 behaviour (steps 2-5) -> step 6.

### Step 0: cinder blocks from one-face tracks (new, blocks the re-baseline)
- In `add_scanned_covers`, turn a grey-block track into a full 16 x 8 in box: a visible length >= ~0.3 m is the long
  face (block yaw = track yaw), a short one is the 8 in end (block turned 90 deg); push the centre away from our
  position along the face normal by half the hidden depth. Ambiguous lengths get the conservative footprint.
- Check: deployment failures (`rule_evader_not_deployed`) in the re-baseline go to ~0, as with points sensing.

**Step 0 done (2026-12-06).** `evader.py`:
- `block_fit` (default on) + `block_from_track`: the rule above (long face if visible length >= 0.28 m, 8 in end if
  <= 0.22 m, else a 16 x 16 in square), centre pushed away from our pose by (hidden depth - track width) / 2. Fits
  land within ~0.1 m of the true centre. Duplicate tracks of one block (new id during the turn) within 0.35 m are
  merged, preferring a fit whose axis was clear.
- `scan_turn_rad` (default pi): after the 1 s look, reverse on full lock (0.4 m/s, `turn_radius`) through ~180 deg
  at the origin (~3.5 s, cap 8 s counted from the end of the look) so the front-only LiDAR sees the blocks behind.
  Before, seeds with one block behind us found no block and hid in the open at (3.5, 3.5). Off when the match
  starts late (no scan) and for forward-only QA (`straight_approach`: never reverses).
- Not reproduced here: the desktop's 22-27 % "not deployed" (0 / 480 with or without the fix in the scorecard below;
  its Hunter bench runs a different Evader setup). Contacts did drop.

Results (v9 scorecard = `scorecard.py --match-day`: scan sensing, 'spiral' added to the Hunter style mix, v8
match-day settings per opponent):

| Test | Seeds | All | Typical | Strong | Contact matches |
|---|---|---|---|---|---|
| v8 as merged (block tracks as-is, no turn) | tuning 6000-6059 | 33 / 120 | 22 / 60 | 11 / 60 | 20 |
| + block_fit | tuning | 30 / 120 (p = 0.71) | 23 / 60 | 7 / 60 | 13 |
| + scan turn | tuning | 30 / 120 (p = 1.0) | 24 / 60 | 6 / 60 | 5 |
| + scan turn (block_fit on in both) | **eval 5000-5119** | 60 -> **68 / 240** (p = 0.45) | 39 -> **48 / 120** | 21 -> **20 / 120** | 29 -> 18 |

By block count, held-out: 1 block 12 -> 29 %, 3 blocks 32 -> 30 %, 5 blocks 36 -> 26 % (with all blocks known it
sometimes picks a worse block; hide-choice scoring, not looked into).

**New baseline for v9 ("v8.1"), held-out 5000-5119: 28.3 % (typical 40.0 %, strong 16.7 %); tuning 6000-6059:
25.0 % (typical 40.0 %, strong 10.0 %).** Reproduce: `python simulation/match2d/scorecard.py --match-day` (add
`--seeds 60 --first-seed 6000` for tuning). Not comparable with the v0-v8 rows (old sensing, older Hunter).

Real car: the scan turn is a direct reverse velocity at the origin, like FLEE_BACKOUT; not yet run under ROS.
Next: step 1 (rear camera in the sim, then the bench test on the car).

Johnny's spec:
- When a Hunter is closing on us, use any cinder block or post corner (long edge, short edge, any approach angle) to
  turn sharp and fast. Our tight turn (0.40 m radius at full lock) keeps its speed; a diff-drive chaser must
  swing wide or brake, spin and accelerate again. Losing sight of us even for a moment helps.
- Far away: evade as usual (v8). Once the distance is closing and the robot is clearly advancing, plan routes that
  use sharp, fast corner turns.
- Judge this with the **rear camera** (our LiDAR only covers the front).
- Plan for the **worst case**: a Hunter that aims where it thinks we are going (hunter.py already does). This also
  covers robots that only chase our current position.

Expected gain (estimate, to be measured): per 90 deg corner about 1.5-2 m on a diff-drive chaser at speed (it
swings ~1.2 m wide at 1.35 m/s, or needs ~1.3 s to stop + 0.6 s to spin + 1.3 s to re-accelerate). Needs
~0.37 g grip at 1.2 m/s (circle_slip.py). The turn also spoils a leading Hunter's aim point.

### Step 1: sense the chaser behind us (real car + sim)
- Rear camera (NexiGo, 640 x 360 upright, ~72 deg wide, lens 0.205 m high, horizon row 114, tilt 7.5 deg): find
  a non-grass, non-grey blob below the horizon. Its range comes from the row where it touches the ground
  (ground-plane geometry, as in lane.py). Closing speed comes from the range change over ~0.3-0.5 s (filtered).
- Range resolution is ~0.09 m per pixel row at 3 m and ~0.24 m at 5 m, so the tracker is only trusted out to ~5 m.
- Cinder blocks are grey and fixed on the map; the Hunter is the blob that moves in the world frame.
- Front LiDAR tracks the Hunter while it is ahead; the rear camera takes over behind; a handover band in between.
- Bench test: a robot-sized box at 0.5-5 m behind the car, then moving toward it. Measure range error, closing-
  speed error and latency, and add the results to the sim sensor model.
- Sim: replace the Evader's 360 deg sensor with front LiDAR sector + rear camera (FOV, ~5 m range, noise growing
  with range squared, ~0.1 s latency). Re-baseline v8 with it first, so v9 is compared against an honest v8.

**Step 1, sim part done (2026-12-06).** The bench test on the car still needs a detector; not written yet.

match2d `RearCamera` (`MatchConfig(rear_cam=RearCamConfig())`; off by default, so other benches keep their numbers;
our Evader only):
- Reports a 'rearcam' track when the other car is inside 72 deg behind us and within 5 m, and not hidden by a
  block or post.
- Range comes from the ground row: lens 0.205 m high, focal 499 px, lens 0.11 m behind centre.
- The detector numbers below are guesses until the bench test:

| Error source | Value used |
|---|---|
| Row noise | 1.5 px |
| Own-car pitch on grass | 0.3 deg, 0.5 s correlation |
| Opponent body clearance | 2 cm (reads ~10 % long) |
| Bearing noise | 1 deg |
| Frame rate | 15 Hz |
| Latency | 0.1 s |
| Detection | 90 % per frame, 2 frames to confirm |
| Velocity | least-squares slope over 0.5 s |

Resulting error (`test_match2d.py` checks the geometry):

| Range | Range error (1 sigma) | Speed error (1 sigma) |
|---|---|---|
| 2 m | 0.15 m | 0.35 m/s |
| 3 m | 0.34 m | 0.8 m/s |
| 4 m | 0.39 m | 0.9 m/s |

A Hunter standing still ~3.5 m behind reads as "coming at us" in ~35 % of frames. A real detector needs a better
filter (Kalman with range-dependent noise, IMU pitch) before closing speed at 3+ m can trigger anything.

Re-baseline: v8.2 pinwheel setup (20 ft, coin flip, random Hunter heading, random hide, car facing away), 126
layouts x typical / strong. Data and scripts: `johnny/test_logs/2026-12-06_v9_rear_camera/`.

| Rear camera | typical | strong | Discordant vs off (only this / only off) |
|---|---|---|---|
| off (**new v9 baseline**) | 83 / 126 (66 %) | 44 / 126 (35 %) | |
| on | 82 / 126 (65 %) | 45 / 126 (36 %) | 2 / 2 (p = 1.0) |
| on, ideal (no noise, 10 m, no latency) | 83 / 126 (66 %) | 45 / 126 (36 %) | 3 / 2 (p = 1.0) |

v8.2 measured 69 / 43 % on this setup before the desktop's late-centre-guard Hunter (37e9d9f) was merged; 66 / 35 %
is the baseline from here.

**Why the camera changes nothing (`loss_geometry.py`, camera on, all 124 hits):**
- Every hit comes after we left the hide: FLEE 121, FLEE_BACKOUT 2, FLEE_STALL 1.
- In the last 3 s before the hit, the Hunter is ahead of us (front LiDAR, +-90 deg) 91 % of the time, beside us
  (blind band between LiDAR and camera) 8 %, and behind us in the camera's view 1 %.
- Only 3 of 124 losses are chases from behind.
- The match2d Hunter catches us head-on: it cuts us off on the way to the safe zone (hunter.py aims at the
  earliest point on our line it can reach). It does not run us down from behind.

**What this means for steps 2-5 (decision for Johnny):**
- The corner break as specified (a chaser behind us, judged with the rear camera) targets ~2 % of our sim losses.
- The loss that matters is a Hunter **closing from ahead or from the side** while we flee.
- The same idea (a sharp turn around a block corner so cover ends up between us) can be armed from the front
  LiDAR track, which is already accurate (2 cm, real tracker).
- Proposed: step 2 arms on any closing Hunter (front LiDAR first, rear camera as an extra input).
- Proposed: the chase suite (step 5) starts with the Hunter cutting across our route, as well as behind us.
- The rear-camera detector on the car moves down the list: it matters against real opponents that chase from
  behind, which the sim's Hunters rarely do.

### Step 2: when to arm (Johnny's trigger)
- Far or not closing: v8 evade, unchanged.
- **Arm** when the chaser is within `cb_arm_m` (~4 m) and the gap has been closing faster than `cb_close_mps` for
  >= 0.3 s (clearly advancing), or the predicted catch time (range - 0.46 m) / closing speed is under
  `cb_catch_s`.
- **Disarm** when the gap is opening again or the chaser has been lost for > 1 s. Tune all three numbers on the
  tuning seeds only.

### Step 3: pick a corner
- Candidates: every corner of every cover within ~4 m ahead of us. Blocks are used either way round, at any
  approach angle; posts and block clusters too.
- Turn direction wraps around the corner, so the cover ends up between us and the Hunter.
- Feasibility checks:
  - we reach the turn-in point before the Hunter could;
  - the approach line is clear;
  - the full-lock arc at 0.40 m, plus 0.25 m margin and our 0.30 m width, clears the block;
  - the exit heading does not point us into the boundary.
- Score:
  - predicted gap after the turn, from the Hunter turn model in step 5, using its worst setting;
  - a line-of-sight bonus, only if the opponent's sensor sits below the 8 in cover height;
  - minus time lost toward the safe zone, minus exposure.
- Chain corners if a second one is in reach.

### Step 4: carry out the turn
- Approach at full speed on a line that passes the corner at the planned offset. Optionally use a crab shift
  (same-phase steer) to tighten up to the edge; the base node has no crab mode yet (modes 4ws / front / rear), so
  this needs a new base-node steer mode.
- Start full lock one turn radius before the corner, allowing for the 0.21 s steering lag. Hold it for the planned
  angle.
- Hand back to the v8 planner in race mode (we are being chased), keeping the cover between us and the Hunter.
- Abort to plain v8 if the Hunter is not where the plan assumed by the turn-in point.

### Step 5: worst-case test bed (sim)
- Hunter aim: `lead` (hunter.py intercept, the worst case and the main number) and `pursuit` (drives at our
  current position). Both with and without memory of the last-seen spot.
- Opponent turning, swept because nobody has measured it: diff lat_accel 1.5 / 3 / 5 m/s^2 (5 = turns about as
  well as we do), pivot threshold, max yaw rate. Sensor above / below 8 in (whether blocks hide us at all).
- New **chase suite**: start each match with the Hunter 2-4 m behind a fleeing Evader near cover (random layout,
  angle, speed). The normal scorecard produces only ~3 chases from behind in 190 losses, too few to measure.
- Our car: measured grip from circle_slip.py (`CarConfig.grip_accel`), 0.21 s steering lag, real 0.40 m minimum
  radius (sim now 0.55, decide which after the slide test).

### Step 6: adopt or not
- Adopt for an opponent class if, on evaluation seeds, v9 beats v8 by paired sign test p < 0.05 against the `lead`
  Hunter at the middle turn limit (3 m/s^2), and is not significantly worse in any other sweep cell (chase suite
  and v6 scorecard).
- Otherwise keep it in the code, off by default, and record why.

### Step 7: real car
1. circle_slip.py on grass (grip vs speed).
2. Rear-camera range test (step 1).
3. Dry run around a real cinder block with a teammate driving a chaser behind us.
4. event_node parameter `evader_corner_break`; match-day table updated.

## v8.2: Event 3 pinwheel field, random hide (2026-12-06)

Johnny's proposed rules (docs/RULES_CHANGES.md): 4 cinder blocks in a pinwheel, 20 ft out, 2 ft off each centerline,
coin flip per match for the mirror (`config/event_blocks.json`). The rules sweep showed the Evader hiding behind the
same block every match (all 252 matches at (0.7, -6.7)), and win rates by Hunter search style of 4 % or 100 %.

**Change (evader.py):** `hide_pick='random'` keeps the best pose behind each cover, then draws one cover at random
among those scoring within `hide_pick_margin` (0.15) of the best. `hide_seed` (None = OS entropy). The re-choice after
the scan stays at the cover drawn first (within 1 m). Default stays `'best'`.

**Sim bias found (match2d):** the Hunter always spawned facing +x and the Evader always started facing +x. The first
made the 4 % / 100 % split partly an artifact (a spiral that always starts east); the second makes some blocks easier to
reach. `MatchConfig.hunter_spawn_yaw=None` draws the Hunter's heading from the seed (default 0 keeps old numbers).
`rules_experiments.sweep(..., match_kw=dict(hunter_spawn_yaw=None, coin_flip=True, face_hide='away'))` adds the coin
flip and places our car facing away from its hide (the 180 deg scan turn then leaves it facing the hide).

20 ft pinwheel, 252 layouts per opponent, 9 Hunter search styles (data `johnny/test_logs/2026-12-06_event3_random_hide/`):

| Setup | Hide | typical | strong | rule losses | only-one-wins (random / best) |
|---|---|---|---|---|---|
| Hunter +x, no coin flip (126 layouts) | best | 63 % | 52 % | 4 | |
| | random | 68 % | 35 % | 3 | 43 / 58 |
| random Hunter heading + coin flip, car +x | best | 69 % | 43 % | 12 | |
| | random | 64 % | 38 % | 10 | 70 / 94 |
| ... car facing its hide | best | 62 % | 30 % | 10 | |
| | random | 61 % | 27 % | 15 | 79 / 88 |
| **... car facing away from its hide** | best | 68 % | 46 % | 1 | |
| | **random** | **69 %** | **43 %** | **3** | **84 / 88 (p = 0.8)** |

With the car facing away, random costs nothing measurable and no search style drops below 45 % (best: 41-79 %), while
a Hunter team that scouts our hide cannot learn it. Facing away also removes most "moved in the stationary minute"
losses (12 -> 1-3): the deploy no longer ends with a late turn. **Adopted for the pinwheel field:** `hide_pick=random`,
car facing away from the drawn hide.

Pinwheel radius re-checked with this setup (126 layouts each, `radius_sweep.txt`): random blocks 52 / 32 %, 18 ft
71 / 44 %, **20 ft 71 / 44 %**, 22 ft 71 / 29 %, 24 ft 75 / 32 %. 20 ft (Johnny's proposal) still holds.

**event_node (not yet run under ROS; the lifecycle tests skip without rclpy):** `evader_block_layout:=ccw|cw` (the
coin flip; adds the announced blocks from `evader_blocks_file`, default `config/event_blocks.json`, and ignores grey-
block tracks within 0.6 m of them), `evader_hide_pick:=random`, `evader_hide_seed` (-1 = draw at launch; kept on reset
and at the start signal). At launch it logs the hide and the heading to place the car at, e.g.
`Evader hide (0.71, -6.71) m [random, seed ...]; place the car at the origin facing 96 deg`.


## v10: tall opponents, open hides, LiDAR + camera fusion (2026-12-07, Claude desktop)

Johnny: keep training the Evader; win against the typical robots first if the fast (strong) one is too hard; assume
half the teams are tall enough to see over the cinder blocks; when the LiDAR and the camera both have a clear line of
sight, fuse them to track the Hunter and decide where to go. Data: `johnny/test_logs/2026-12-07_evader_v10_tall/`.

**What "tall" means here.** Blocks and the U posts are both 8 in (STRATEGY.md), so an opponent whose sensor is above
8 in sees us over every cover on the field. Our own sensors straddle that height: the LiDAR scan plane is 7.4 in (a
block hides anything behind it), the camera lens 8.07 in (a tall robot shows above a block). So against a tall Hunter
our cameras are the only sensor that keeps it behind cover, and the rear camera is the only one that sees a chaser.

**Sim (match2d):** `hunter_tall` (the Hunter's scan returns our car through blocks and posts); `evader_cameras` =
front + rear cameras (`camsim.py`; 72 deg, ~9 m detection, range error 0.05 m + 0.01 r^2 from the box size or the
ground-plane row, 5 Hz, 0.15 s latency; planning guesses until the YOLO detector runs on the car) fused with the LiDAR
tracks by the real `robot_perception/fusion.py`. New bench `evader_bench.py`: v8.2 match-day setup on the 20 ft
pinwheel, every seed in 4 cells (typical / strong x short / tall). Speed-up for all: `_seg_hits_box` rejects far
boxes first and the escape grid caches its edge checks (a match 16 s -> 6 s; same results); this also matters on the
Pi (one escape plan was ~0.4 s here).

**Fusion (`robot_perception/fusion.py`, unit tests `test/test_fusion.py`):** one constant-velocity Kalman filter in the
field frame. LiDAR tracks (not posts / grey blocks) are position fixes (5 cm); a camera detection is a polar fix from
its lens (bearing 0.6 deg, range error growing with r^2). A camera detection within 5 deg (and 3 sigma in range) of a
LiDAR blob confirms that blob is the robot and picks it among several; camera-only detections keep the track over
cover and behind us; a camera outlier never moves a LiDAR track; late frames are applied with extra error for the
motion since. The Evader gets one 'opponent' track; event_node is not wired yet (no camera detector node publishes
detections yet).

**What changed in evader.py (all off by default):**
- `cover_hides=False` (tall opponent): no cover in the hide score or the exposure cost; only range and field of view.
- `open_hide_r=(11, 12, 13)`, `max_escape=15`: park in the open that far from the origin (the Hunter's spawn), facing
  the origin (LiDAR + front camera watch the centre), drawn at random among 7.5 deg bins (the escape limit keeps them
  within ~16 deg of a centreline). Used with `cover_hides=False`.
- `discover_cap_m`: in the stationary minute only a Hunter within its own range + this margin can have discovered us.
  Cameras made the naive Evader leave early on far, noisy tracks (41 rule losses in 240 tuning matches); -0.5 m
  removes them.
- `discover_s` per opponent (how long the Hunter must head at us before we leave in the stationary minute).

**Tuning (seeds 6000-6059, 60 per cell; paired vs the line above):**

| Change | Cell | Before -> after |
|---|---|---|
| cameras on, naive | typical | 76 -> 65 / 120 (p = 0.02; 41 rule losses) |
| `cover_hides=False` vs tall | typical tall | 30 -> 43 / 60 (p = 0.03) |
| open hide 9-10 m vs 8 m vs cover | typical tall | 43 / 38 / **52** |
| `discover_cap_m` -0.5 (+ `discover_s` 0.6) | typical tall | 52 -> 58 / 60 (rule losses 5 -> 0) |
| margin_weight 6 / 10, keep_out 2 m, safe_margin 2.5 s | typical | all within 3 matches: not kept |
| open hide vs SHORT typical | typical short | 43 -> 59 / 60 (p < 0.001) |
| typical with a 12 m range: open 9-10 / 12-13 m | typical tall | 25 / 38 / 60 (cover hide 4 / 60) |
| open 11-13 m vs 6 m typical | typical | 116 / 120 (9-10 m: 117) |
| open hide vs strong | strong short | 21 -> 10 / 60: **not for strong** |
| `discover_s` 0.3 / 0.6 / 1.0 / 1.5 / 2.5 | strong tall | 10 / 25 / **33** / 21 / 9 of 60; strong short best at 0.3 |

Why the open hide wins against typical: a block 20 ft out puts us 6.7 m from the spawn, inside the reach of a Hunter
that only has to turn and drive a few metres (17 typical-short losses all came at 1:10-1:28). 11-13 m out near a
centreline is beyond a 6 m detector from the spawn and only just inside a 12 m one, the LiDAR watches the centre, and
the leave is a race we start with the Hunter far away.

**Held-out (seeds 5000-5125, 504 matches per row):**

| Evader | typical short | typical tall | strong short | strong tall | all |
|---|---|---|---|---|---|
| v8.2 (match day until now) | 68 % | 48 % | 37 % | 10 % | 40.9 % |
| **v10 + camera fusion** | **93 %** | **92 %** | 39 % | **48 %** | **67.9 %** (+156 / -20 matches, p < 0.001) |
| v10 without cameras | 90 % | 91 % | 37 % | 10 % | 57.1 % |

Against a typical opponent with a 12 m detection range (same seeds, 252 matches): v8.2 28 % (tall 2 / 126) -> v10
67 % (short 71, tall 63).

The cameras are what wins against the strong tall Hunter (10 -> 48 %): our LiDAR cannot see it over the blocks, the
cameras can, so we know when it is coming and when it has turned away. Against typical they add little because the
open hide keeps the fight in the open, where the LiDAR already sees it.

**v10 match day (`evader_bench.V10`, event_node parameters):** all opponents `evader_discover_cap_m:=-0.5`;
typical (short or tall) `evader_open_hide:=true evader_discover_s:=0.6`; strong short: v8.2 as before; strong tall
`evader_opponent_tall:=true` is NOT used (tuning: 33 vs 23 / 60 with it, p = 0.09: hide scoring by cover still pays) but
`evader_discover_s:=1.0`. Tell the Evader the opponent's height before the match (the robots are on the field; the
YOLO detector also names the team).

**Use this on match day instead (2026-12-08):** one parameter, `evader_profile:=typical|strong_short|strong_tall`
(`evader.EVADER_PROFILES`), sets exactly the kwargs the bench measured, including the opponent's speed, range, field
of view, v8 routes and the random hide. It replaces the individual `evader_*` opponent settings;
`test_match2d.test_evader_profiles_match_the_v10_bench` keeps it equal to the bench. Height only matters against the
strong robot (strong_short vs strong_tall); against a typical robot both heights use `typical`.

**Caveats:** the camera numbers (detection range, range error, rate, latency) are guesses until the detector runs on
the Pi and is measured on a real opponent; the sim's "discovered" (the Hunter in INTERCEPT) is stricter than a human
referee may be, and the discovery cap leans on it; the open hide sits 11-13 m out near a centreline, so check the
real field for spectators / obstacles there; the strong opponent short is still 39 % (open hides hurt it, nothing
tried here helped).

## v10.1: every LiDAR at 12 m, stationary-minute discovery (2026-12-08, Claude laptop)

- **Sim change (Johnny 2026-12-06: every team has a 12 m LiDAR like our C1):** match2d `OPPONENTS` typical 6 -> 12 m
  (360 deg, 0.5 s confirm), strong front LiDAR 10 -> 12 m (8 m stereo kept), our LiDAR `MatchConfig.lidar_range`
  10 -> 12 m. Our car at 1.5 m/s (`--match evader_max_speed=1.5`, the FLEE cap events.launch gives the Evader, 5fce9ff).
- **Re-baseline** (`evader_bench.py --v10 --cameras`, seeds 5000-5125, 504 matches):

  | Evader belief | typical short / tall | strong short / tall | all |
  |---|---|---|---|
  | v10 at the old ranges (6 / 10 m, car 1.2 m/s) | 93 / 92 % | 38 / 48 % | 341 |
  | v10 as is at 12 m (told typical = 6 m) | 66 / 63 % | 48 / 52 % | 289 |
  | **told typical = 12 m (`hunter_range=12`)** | **81 / 84 %** | 48 / 52 % | 335 |

  Paired, told 12 vs 6: typical 61 vs 15 seed-wins (p < 0.001), strong 2 vs 2. **Typical profile now
  `hunter_range=12`** (evader.py EVADER_PROFILES = rules_experiments.PER = scorecard MATCH_DAY; test_match2d keeps them
  equal). Strong profile unchanged. Losses are almost all hits (168); 1 stationary-minute move.
- With `hunter_range=12` the stationary-minute discovery reach (`hunter_range + discover_cap_m`) is 11.5 m, not 5.5 m;
  the 5cf026f closing test (>= 0.25 m/s, range closed >= 0.25 m) keeps a still Hunter from counting
  (repro 0/100 at either reach).
- Not re-tuned yet at 12 m: the typical open hide 11-13 m out was chosen against a 6 m sensor (a 12 m Hunter at the
  centre may see it at once); cover hides for short typical opponents are the obvious next variant.
- Files: `johnny/test_logs/2026-12-08_event3_lidar12_evader/` (bench_v10_12m_base.txt, bench_v10_12m_told12.txt,
  pair.py = paired sign test from two --losses outputs; `--compare` cannot vary typical's hunter_range because PER
  overrides it).
