# 2026-12-11 match2d check of the still-track block margin (7e22cf4)

Claude laptop T2, 06:00-06:15. Tests commit 7e22cf4 (event_common.on_block_track: a STILL track within 0.6 m of a
mapped block footprint is the block; Evader 0.45 m; moving > 0.25 m/s for 1 s keeps 0.1 m), asked for in
SHARED_NOTES 2026-12-11 05:55.

**Bench gap found:** hunter_bench.py / hybrid_bench.py never passed `blocks=` to Hunter/Evader, so on_block was always
off in match2d (event_node does pass the map). `bench_patch.diff` (scratch only, not committed to the benches) adds
`map_blocks=1` (give the map), `block_err=X` (Hunter's map spot X m off the true block, random direction, as measured
on grass: 0.39 and 0.61 m) and `still_margin=` for the Evader.

## Hunter, league (12 opponents) x 25 seeds, cw field, 12 m LiDAR, 1.2 m/s (1200 matches)

| map | still margin 0.1 (old) | 0.6 (7e22cf4) |
|---|---|---|
| exact | 79.3 % (worst fast 12 %) | 80.3 % (worst fast 12 %) |
| 0.45 m off | 79.0 % | 79.3 % |

No loss anywhere (differences = 1-3 of 300, noise; per-opponent within +-8 pts both ways). freezer (stops when the
Hunter is close) 100 % in all four. `python hunter_bench.py --seeds 25 --opponent league --field cw --processes 4
"default@map_blocks=1,block_still_margin_m=0.1" ...` (hunter_league_cw.out).

## Evader typical vs strong_hybrid 1.35, s5000-5039 paired

0.1: 18/40, 0.45: 18/40, 0 discordant (p = 1.0). Sanity: 3.0 m changes 1 of 12 seeds, so the setting is live.
(evader_strong_hybrid.out)

## Limits

match2d's tracker puts block tracks on the true block and marks them grey_block, so it cannot reproduce the grass
failure (a block tracked 0.4-0.6 m off its map spot becoming a target). This bench shows the fix COSTS nothing in
match2d; whether it STOPS block shots is only shown by the unit test (test_block_still_margin.py) and the next grass
run (Pi needs 7e22cf4 + colcon build robot_navigation).

## Follow-up: block tracks as the real car sees them (06:20)

Scratch match2d with `BLOCK_AS_ROBOT=1` (block tracks NOT flagged grey_block, like the car's LiDAR tracker; the
Hunter otherwise drops every grey_block track before on_block), league x 20 seeds, cw (720 matches,
hunter_league_cw_block_as_robot.out):

| map / still margin | Hunter | three-miss losses |
|---|---|---|
| exact / 0.1 | 80.8 % | 0 |
| 0.45 m off / 0.1 | 80.4 % | 0 |
| 0.45 m off / 0.6 | 80.8 % | 0 |

Even with the map 0.45 m off and the old 0.1 m margin, the match2d Hunter never shot a block: a moving Evader
outranks a still track (priority 10 vs 4) and the sim has no grass fakes or odometry drift. So match2d does not
reproduce test 3 (44 target switches in 60 s on bumpy grass, then a block). **Verdict: 7e22cf4 costs nothing in
match2d (Hunter and Evader); its benefit can only be shown on grass.**
