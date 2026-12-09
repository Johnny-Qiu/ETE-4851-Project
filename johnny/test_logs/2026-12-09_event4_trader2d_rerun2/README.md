# Event 4 trader2d held-out sweep on the newest car code — seeds 100-199 (2026-12-09)

TASKS row 22 ("James ... Event 4 held-out sweep"). Source **johnny/dev a508f2c** (contains 4a01e6e: base_node safety
creep, blocked_for wired, prestage 0.8), run from a separate worktree on James's PC, 4 workers, beside the native
E4N batches. Worker 55 covers seeds 0-39 (SHARED_NOTES 2026-12-09 06:30); this is 100-199, blocks `proposal`.

`python simulation/trader2d/realcar.py --first-seed 100 --seeds 100 --workers 4 --modes car,car_drift4,car_creep,car_creep_blk`
`python simulation/trader2d/realcar.py --first-seed 100 --seeds 100 --workers 4 --modes car_creep,car_creep_blk --traffic`

| Mode | passed | 4 trades | exited | timeouts | restarts | own contacts | median time | finished in 180 s |
|---|---|---|---|---|---|---|---|---|
| car | 85/100 | 97 | 99 | 1 | 0 | 0 | 175 s | 84 |
| car_drift4 | 85/100 | 98 | 100 | 0 | 0 | 0 | 177 s | 73 |
| car_creep (Friday car) | 85/100 | 91 | 91 | **9** | 0 | 0 | 176 s | 89 |
| car_creep_blk | 85/100 | 91 | 91 | **9** | 0 | 0 | 176 s | 89 |
| car_creep + traffic | 85/100 | 97 | 97 | 3 | 0 | 0 | 201 s | 0 |
| car_creep_blk + traffic | 85/100 | 97 | 97 | 3 | 0 | 0 | 201 s | 0 |

`passed` = exited + 4 trades + no own contact + no restart + both reverse gates (route ≤1.60 m, fast reverse within the
1.10 m staging zone). With 0 own contacts and 0 restarts everywhere, the non-passes are timeouts, exits with < 4
trades, or a reverse gate, in different mixes per mode (car: 1 timeout, 2 exits with < 4 trades, 12 reverse-gate
fails; car_creep: 9 timeouts, 6 reverse-gate fails). The identical 85 looks like a coincidence; per-seed rows are
in the two .txt files (the trailing list on each row is contacts, not gates).

## car_creep timeouts (9/100 without traffic): the localization/centreline-block deadlock (worker 55's class)

Seeds 127, 133, 135, 140, 151, 157, 161, 172, 198: all stuck in `GO_TO_POST` with the LiDAR safety stop held
230-400 s. In car_creep (no blocked_for): 26-39 follower aborts, 0 reorders. Replay of seed 135 (`-v`): after post_4 the leg to post_2's
prestage runs north along x ≈ -9; the 30 s prestage timeout falls back to staging at (-9.07, -0.46), right at the west
centreline block (-8.99, 0); the safety stop holds it 0.084 m short and the follower re-plans the same line 39 times.
Max pose error 0.86 m, which matches 55's finding (a PostLocalizer fit shifts map->odom, the straight line between
prestages then runs into the announced centreline block).

- **Correction (11:10): blocked_for does fire in car_creep_blk, it just cannot get the car out.** The mode headline
  rows are identical, but the per-seed rows differ. In 6 of the 9 timeouts (127, 135, 157, 161, 172, 198) the car
  makes 49-70 reorders (`blocked 188-280`, 0 follower aborts). Replay `t2d_seed135_blk_v.txt`: from t = 53 s a
  `REORDER` fires every 5.6 s, cycling post_2 -> post_3 -> post_1 -> post_2 ..., and the pose stays at
  (-9.07, -0.46, yaw 1.57) for the whole 400 s. The car's nose is against the west centreline block, and every one of
  the three remaining prestages is ahead of it (bearings within ~±95 deg of the heading). So the simple follower always
  starts the new leg forward, the safety stop holds it, and blocked_for passes 5 s again. Nothing in the
  Trader/follower backs the car off the block.
- The other 3 (133, 140, 151) had 3 trades done, so one post was left: `trader.py:402` only reorders when
  `len(self.order) > 1`, the follower aborts on no progress 31 times and re-sends the same goal.
- Suggested fix (not tried): on a blocked reorder, or when the only post left is blocked, reverse ~0.3-0.5 m
  (or turn in place away from the obstacle) before the next leg starts. Alternatively, make the prestage-timeout
  fallback not pick a staging line that passes within the reflex stop distance of an announced block.
- Without the creep (`car`, `car_drift4`) only 1/200 time out: the deadlock needs the safety stop.
- With traffic only 3/100 time out (different timing changes when fits happen).

## Traffic

0 own contacts in both traffic modes, but scripted robots strike us in 73/100 runs (they never react; no contact
physics in 2D) and our route crosses theirs in 44/100. No traffic heat finishes inside 3:00 (median 201 s, as 55 saw).
Compare the native E4N traffic batch (`../2026-12-09_e4n_traffic_s20261201_n4/`), where with no base_node stop in the
sim we drive into the slower rival in 3/4 runs.
