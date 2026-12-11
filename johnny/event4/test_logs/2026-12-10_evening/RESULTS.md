# 2026-12-10 evening car tests: Event 4 (in progress)

Run over ssh from the laptop (Claude) with the user at the car. Practice post = bricks, U 0.80 x 0.41 m,
pocket 0.40 wide; a brick back wall was added at 0.20 m depth (first layout had a 0.41 m deep pocket).

```
J37 post fit:      ahead -> PARTIAL: shape 10/10 good fits every run (rms 6-9 mm), distance vs tape 2.471 vs 2.457 m (1.4 cm),
                   repeatable to mm; lateral/yaw NOT confirmed (0.14-0.18 m / ~3 deg: hand placement or a ~3 deg LiDAR yaw,
                   wall check skipped: wall below the 16 cm scan plane).   left 0.30 -> not run
J45 dock:          run A (22:23, safety on, the Friday T1): docked centred, no contact, stopped with safety_stop true at
                   clear_ahead 0.09 m (tape: 4 in block -> front of LiDAR); beep N; did not reverse out; slow (0.07-0.16 m/s).
                   = the documented FAIL (safety stop before the 0.03-0.07 m beep).
                   runs B, C (22:32, 22:36, safety:=false = planner fallback): never docked; WAIT_POST "post occupied" all
                   40 s. Not a real occupant: every track within 0.6 m of the opening was known_post (771 rows,
                   j45_tracks.txt run C). The label comes from lane_busy (non-post track within 1.7 m of the opening or an
                   incoming moving track); suspected grass clutter tracks with spurious speed once the car moves (J36).
                   run 0 (22:00, first GO): same "occupied" wait all 40 s.
IMU / servo notes: IMU OK before each run (VALID 1, gyro CAL 3). First launch: EKF yaw started -19.5 deg off (map -156 vs real
                   -134); a T1-T3 restart with the car still fixed it (0.00). Check the TF map line before every GO.
```

## Deviations (for the planner)
- Start pose: the practice post was mapped onto post_1 by computing start_x/y/yaw from a LiDAR post fit at the start spot.
- GO cap `--max-s 40` (one dock, not a heat).
- game_go `--go` refused to arm 3 times (LiDAR 0-4 Hz, game adapter 8 Hz, event_runner/beeper "missing") while
  `--check` said READY: `--go` spins only 1.5 s and then rates /scan over a 2.0 s window (max ~7.5 Hz, minus discovery).
  Runs A-C used a /tmp copy with spin(5.0); repo code unchanged. Friday risk: GO can refuse at the referee signal.
- Runs B, C used `safety:=false` (the doc's last-resort fallback), user watching the post.

## Logs
postfit/ (J37 scans), j45/game_go_*.jsonl (per-run state log), j45/j45_T1-3.log (last run only), j45/j45_tracks.txt.
