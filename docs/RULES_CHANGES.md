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

**Event 4 obstacles (proposal, not simulated).** Move each block to its centerline just outside the middle of each
inner-square side, about 29–30 ft from the origin, centred on the line (no 2 ft offset), long side parallel to that
side of the inner square: (0, ±29.5) ft run east–west, (±29.5, 0) ft run north–south.

## Section 5 (Event 3): unchanged

The Hunter still starts at the origin at 1:00 and the Evader's stationary minute stays. A random edge start for the
Hunter was tested and rejected: it made the result depend on the draw, and letting the Hunter team pick the edge
rewards scouting a robot's usual hiding spot on a fixed field.
