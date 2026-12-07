# Over-the-block camera: sim upper bound (2026-12-07)

Question: if the front camera could spot a parked opponent showing above a cinder block (lens 0.205 m, flat
block 0.194 m), how much would the Hunter gain? Model: `simulation/match2d/overblock.py`. A fix needs the opponent
inside the 72 deg view, a strip of at least 4 px above the block's far top edge, and 0.3 m of sideways lens travel.
It is optimistic: no false alarms, and the track ends exactly when the opponent moves.

Bench: `hunter_bench.py --seeds 20 --first-seed 7000 --opponent league --field pinwheel` (12 m LiDAR, 10
opponents, 200 matches per row, same seeds in every row).

| Hunter | mean | worst (fast) | ours | bolter | fixes |
|---|---|---|---|---|---|
| default (today) | 84.5 % | 15 % | 65 | 80 | - |
| oracle, charge at once | 63.0 % | 0 % | 35 | 95 | 200 (incl. post hides, artefact) |
| oracle (block hides only), wait 3.5 m back on the escape line | **91.0 %** | 25 % | 100 | 95 | 75 |
| oracle, wait 4.5 m | 90.0 % | 20 % | 100 | 90 | 75 |
| camera 12 in, wait 3.5 m | 86.0 % | 15 % | 85 | 80 | 22 |
| camera 10 in, wait 3.5 m | 86.0 % | 15 % | 85 | 80 | 19 |
| camera 10 in, 0.15 m parallax | 87.0 % | 15 % | 90 | 80 | 36 |
| camera 8 in | 84.5 % | 15 % | 65 | 80 | 0 |

Findings
- Charging a known hide spot loses: the opponent sees the Hunter come round the block and gets a head start.
  The fix is worth something only if the Hunter waits on the escape line, in the block's LiDAR shadow
  (0.55 / 1.5 / 2.5 / 3.5 m back: 60 / 73.5 / 76.5 / 82.5 % with the unrestricted oracle, oracle_wait_sweep.txt).
- Ceiling: +6.5 points (84.5 -> 91.0) if we ALWAYS knew which block hides the opponent.
- Realistic camera with today's search path: +1.5 to +2.5 points (3-5 of 200 matches, not significant). It fixes
  only 19-36 of the 75 block hides: the spiral rarely sweeps a block sideways with it in view.
- 8 in or shorter: never seen (8 in shows under 2 px). Below the block top (7 5/8 in) nothing shows at all.
