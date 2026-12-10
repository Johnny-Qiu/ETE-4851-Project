# Event 4 localization deadlocks (laptop T1, 2026-12-09)

`python simulation/trader2d/realcar.py --seeds 40 --modes car_creep_blk_nopw,car_creep_blk,car_creep_turn02,car_creep_gate,car_creep_nav_odom --traffic --workers 7`
-> traffic_s0-39.txt (paired seeds 0-39, Friday stack: safety on + creep 0.10 + blocked_for, two dumb traders).

| mode | four trades + exit | notes |
|---|---|---|
| car_creep_blk_nopw (before: wait for a tag forever) | 37/40 | losses s1, s17, s18: post-fit jump while turning -> reflex deadlock in GO_TO_POST |
| car_creep_blk (+ PERCEPTION_WAIT_S 6 s) | 37/40 | identical to nopw: no DOCK_WAIT case in these seeds; kept (car_safe s11 net, 6 tests) |
| car_creep_turn02 (+ fix_max_turn_rad_s 0.2) | **40/40** | fixes s1/s17/s18, loses none; max pose err 1.40 -> 1.05 m |
| car_creep_gate (0.3 m / 3 deg + drift) | 39/40 | max pose err 3.41 m, 1 invalid beep: not used |
| car_creep_nav_odom (post_localize:=false) | **0/40** | 253 restarts: odometry alone cannot dock |

Decisions: game_car.launch `post_fix_max_turn_rad_s` default 0.2. `post_localize` default stays false because Event 3
uses the same launch; **Event 4 passes post_localize:=true** (TASKS J38). Paired 3-0 only (sign p 0.125), but each of the
three is the named jump class, so the turn guard addresses that class directly.

## Held-out seeds 100-199 on the Friday stack + follower blocked recoveries (laptop T1, 2026-12-09 ~11:50)

`python simulation/trader2d/realcar.py --first-seed 100 --seeds 100 --modes fri,fri_detour,fri_backup --workers 7`
-> recovery_s100-199.txt. `fri` = car_creep_blk + PostLocalizer turn guard 0.2 rad/s (= the game_car.launch default;
`car_creep_blk` alone has no guard, so James's held-out car_creep 85/100 ran WITHOUT it).

| mode | passed | four trades + exit | contacts | median |
|---|---|---|---|---|
| fri (Friday as launched) | 99/100 | 100/100 | 0 | 176 s |
| fri_detour (follower blocked_detour_s 2.0) | 99/100 | 100/100 | 0 | 176 s |
| fri_backup (follower blocked_backup_s 3.0) | 99/100 | 100/100 | 0 | 176 s |

Identical runs: neither recovery ever fires once the turn guard is on (0 blocked reorders, 0 aborts). James's 9
centreline-block deadlocks were the fit-jump-while-turning class -> already fixed by the guard. **Decision: both
follower recoveries stay OFF for Friday** (no gain, untested reversing on the car). 5/100 heats run 182-187 s (s112,
s120, s129, s135, s173; longest single stop <= 0.52 s, i.e. slow legs, not stalls). seeds 0-79 were not re-run (laptop freed for Johnny; covered
at 40/40 traffic above); if wanted, the desktop runs it through simq --light.
