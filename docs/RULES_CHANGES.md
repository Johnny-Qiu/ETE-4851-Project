# Proposed rules changes (for the organizer rules document)

Base: *Fall 2026 AV Competition rules, Version 3* (draft 2026-11-29). Proposed by Johnny, 2026-12-06. Evidence:
`docs/SHARED_NOTES.md` 2026-12-06 "Event 3 rules change", script `simulation/match2d/rules_experiments.py`,
data `johnny/test_logs/2026-12-06_event3_block_radius/`.

## Section 4 (Shared grass course): replace "Additional cover and randomly placed fixed obstacles will be determined later"

**Event 3 obstacles.** Four cinder blocks (16 × 8 × 8 in, lying flat), one per zone, in a pinwheel:

- Each block centre is **20 ft from the origin measured along a centerline**, and **2 ft off that centerline**
  (perpendicular), so the whole block lies inside one zone.
- Each block's long 16 in face points toward the origin.
- Before each match the referee flips a coin: heads = counterclockwise layout, tails = mirror (clockwise).

| Zone | Counterclockwise (x, y) ft | Clockwise (x, y) ft | Long side runs |
|---|---|---|---|
| I / IV | I: (+20, +2) | IV: (+20, −2) | north–south |
| II / I | II: (−2, +20) | I: (+2, +20) | east–west |
| III / II | III: (−20, −2) | II: (−20, +2) | north–south |
| IV / III | IV: (+2, −20) | III: (−2, −20) | east–west |

(x = east, y = north, origin at the course centre. Posts are at (±25, ±25) ft.)

**What is fixed and what the coin flip changes.** The 20 ft radius and the 2 ft offset are the same in every match;
they never change. Only the side flips: the coin decides, for all four blocks at once, whether each block sits 2 ft
counterclockwise or 2 ft clockwise of its centerline. Both teams know the two possible layouts in advance (the table
above), not which one they will get. A robot must not assume one fixed layout.

**Event 4 obstacles (proposal, not simulated).** Move each block to its centerline just outside the middle of each
inner-square side, about 29–30 ft from the origin, centred on the line (no 2 ft offset), long side parallel to that
side of the inner square: (0, ±29.5) ft run east–west, (±29.5, 0) ft run north–south.

## Section 5 (Event 3): unchanged

The Hunter still starts at the origin at 1:00 and the Evader's stationary minute stays. A random edge start for the
Hunter was tested and rejected: it made the result depend on the draw, and letting the Hunter team pick the edge
rewards scouting a robot's usual hiding spot on a fixed field.

## Status and assumptions (not part of the proposed rules text)

- **Is 20 ft permanent?** Inside this proposal, yes: one fixed radius for every match, only the coin-flip mirror
  varies. It is still a proposal: it becomes the rule only when the organizers put it in the rules document, and we
  can still change the number before we submit it. Our robots are tuned for 20 ft until then.
- **Why 20 ft.** Closest to an even game for the Evader against both opponent types in the sweeps. First sweep (web):
  20 ft 63 / 52 % Evader wins vs typical / strong Hunters. Re-check with a random Hunter start heading, the coin flip
  and an Evader that picks its hide at random (laptop, v8.2): 18 ft 71 / 44, **20 ft 71 / 44**, 22 ft 71 / 29, 24 ft
  75 / 32, random blocks 52 / 32 %.
- **LiDAR assumption (Johnny, 2026-12-06):** every team has a 12 m maximum-range LiDAR, like our RPLIDAR C1. Earlier
  sweeps gave the opponent Hunters 6 m (typical) and 10 m (strong) LiDARs.
  12 m re-check (all LiDARs 12 m, same setup as the v8.2 re-check, 126 layouts per cell; data
  `johnny/test_logs/2026-12-06_event3_lidar12/`), Evader wins vs typical / strong: random blocks 46 / 29 %, 18 ft
  55 / 40, **20 ft 55 / 39**, 22 ft 56 / 21, 24 ft 57 / 21. Longer LiDARs make the game ~15 points harder for the
  Evader everywhere, but 18–20 ft is still the most even and 22–24 ft hurts it against the strong Hunter. **20 ft
  stands.**
- **Our Hunter on this layout (12 m LiDAR on both cars, coin flip, random start heading):** wins 82 % of matches against
  the match2d opponent league (fresh seeds, after the tail-chase fix: 85 %); the worst opponent is a 1.6–2.0 m/s
  Evader (13 %). See SHARED_NOTES 2026-12-06 "Hunter at 12 m LiDAR".
