# T3: Hunter GUARD vs the 12 m Friday scripted Evader (Claude laptop, 2026-12-08)

hunter.py `guard_outward` (default False): from guard_from_s, hold 4 stations on the axes `guard_out_r` out, facing
OUTWARD, `guard_dwell_s` each (default 2 m / 4 s), instead of looping the 2 m circle. Twin: `simulation/match2d/friday_escapes.py`.

| Bench | default | outward r=2 | outward r=1 | outward r=2, dwell 2 s |
|---|---|---|---|---|
| 12 CoppeliaSim cases x 10 start yaws (+-0.1 rad), Hunter starts 67 s as in CoppeliaSim | 120/120 | 110/120 | 120/120 | - |
| T2 Friday twin, seeds 1-120 x 17/30 cm (pinwheel, 60 s start) | 240/240 | 217/240 | 240/240 | 239/240 |
| League 30 seeds x 12 (seeds 9000+, pinwheel, paired) | 84.7 % | - | 84.2 % | - |

- The default already wins the twin 240/240: T2's 2 losses are gone with shot_back_m 0.07 (805ba61).
- **match2d does not reproduce the 3 CoppeliaSim escapes** (seed02/17, seed02/30, seed04/30 win in all 30 twin runs,
  with the CoppeliaSim start yaw, block layout and the 67 s start). In CoppeliaSim the Hunter first moved at 67 s
  (released 60 s: ~7 s start lag, worth checking on the car) and first saw the s02/17 Evader at ~84 s, 7 m out;
  match2d sees it at ~80 s. The gap is the CoppeliaSim plant/tracker, not the GUARD geometry.
- Outward at 2 m is worse (217/240): facing out, the centre (where extraction happens) is behind the car.
  1 m ties the default everywhere and costs 0.5 pt on the league (juker/reverser/v10diff -1 match each, bolter +1).
- **Recommendation:** do not flip the default on match2d evidence (no gain shown). If the planner wants a CoppeliaSim
  check, the only candidate is `guard_outward=1, guard_out_r=1` on seeds 2 and 4 (SIM REQUEST row in TASKS).
