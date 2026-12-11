# 2026-12-10 known_post hides docked robots from occupied_posts (laptop T1)

**Bug (car only):** `tracking.Tracker.known_post` flags every track within 0.5*hypot(0.812, 0.406) + 0.3 = 0.754 m of a
post centre. `game_core.GameCore.occupied` skips known_post tracks and looks within 0.45 m of the opening, which is
0.203 m from the centre, so the whole disc (<= 0.653 m) is inside the known_post circle: `occupied_posts` is never set
on the car. trader2d gives the Trader oracle tracks with known_post=False, so every Event 4 bench assumed it works.

**Fix (fe4fa5e, default OFF):** game_car `post_occupied_outward_m:=0.10` counts a known_post track that lies
>= depth/2 + 0.10 m (0.30 m) out from the centre along `outward` (no wall of the U is past the opening line).
Test `ros2_ws/src/robot_bringup/test/test_game_occupied_scan.py`: simulated scan -> cluster -> Tracker -> GameCore;
docked robot: old `[]`, fix `[post_1]`; empty post never occupied (15 poses); robot half out: old `[]`, fix `[post_1]`.

**Bench (`bench_kp.py`, = the 21:00 Friday-line regression, with the car's rule applied to occupied_posts):**

| Arm | Car today (bug) | Occupancy works (21:00 table, = fix ON) |
|---|---|---|
| parked robot in a post + 1 moving, 20 | **exit 8/20, 12 timeouts (never exit)**, 1.50 trades, 0 attempts | exit 20/20, 2.25 trades |
| 2 moving rivals, 40 | exit 40/40, 2.75 trades, struck 24, **routed 12** | exit 40/40, 2.62 trades, struck 24, routed 9 |
| 1 moving rival, 20 | exit 20/20, 3.00 trades | the same |

Timeouts stall 250-400 s in GO_TO_POST at the blocked post or in EXIT. Run:
`python bench_kp.py <repo> --workers 6` (KP=0 env = no patch = the 21:00 bench).
