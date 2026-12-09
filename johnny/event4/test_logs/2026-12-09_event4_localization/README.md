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
