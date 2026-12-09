# Evader clearance to blocks and posts, Friday stack, CoppeliaSim (2026-12-09, Claude Code worker 55)

## Method

- **Runs audited:** every Evader run in `/opt/agv-lyrical/runs`: event3_friday_planner_1208h_hide13 onward,
  evhits_1208_s1/s5, laptop_earlyflee_1208, and w55_1209_ev_deploy15/125. That is 212 runs: 200 with the simple
  follower, 12 with mppi.
- **Measure:** for each run, the minimum distance from the car footprint to each block and post, in DEPLOY (incl.
  SCAN) and in FLEE.
  - Footprint = CAD costmap box +-0.171 x +-0.140 m about the traced pose.
  - Phases come from the referee's Evader state. For each phase the script also records the speed at the closest
    point, the minimum distance while |v| > 1.2 m/s, and the referee's contact episodes.
  - Check: deploy15 seed 8 comes out at 0.00 m at the referee's contact time.
- **Files:** `clearance_audit.py` (run it in AGV-Lyrical) and `audit_all.txt` (one line per run).

## Results (simple follower)

| phase | runs | closest pass: min / p10 / median | closest pass at > 1.2 m/s: min / p10 / median | contacts |
|---|---|---|---|---|
| DEPLOY | 173 | 0.00 / 0.38 / 0.90 m | 0.00 / 0.22 / 0.83 m (18 runs) | 1: deploy15 seed 8, block, 1.28 m/s |
| FLEE | 113 | 0.00 / 0.38 / 0.93 m | 0.17 / 0.67 / 1.02 m (86 runs) | 2 post: the same corner post, at 0.5-0.8 m/s; 1 'other' (not a block or post): 1209b_ev_latcap seed 5/30 cm |

- **FLEE does not cut inside 0.15 m at speed.** The closest pass above 1.2 m/s is 0.17 m (latcap_s7 seed 8/30 cm,
  corner post); p10 is 0.67 m.
- **The two FLEE contacts are slow cornering, not corner-cutting.** Both are seed 1/30 cm (cap12 and trk12) at the
  corner post (-7.76, 7.76). The car turns hard beside the post at 0.5-0.8 m/s, with the commanded speed already
  dropped, and touches it. There is no speed-dependent pattern, so I propose no follower change for FLEE.
- **DEPLOY: only one high-speed contact, and its cause is speed-dependent tracking lag.**
  - Seed 8's open hide (12.47, -0.82) lies just behind the pinwheel block (6.1, -0.61).
  - At 1.5 the car came out of the start turn swung wide (y -0.90, heading +0.2 rad, toward the block line). The
    follower then commanded the right curvature away (-0.17 to -0.19), but the heading lagged, and the car clipped
    the block corner at 1.28 m/s.
  - Seed 8 margin to that block: 0.35 m at deploy 1.0, 0.22 m at 1.25, contact at 1.5.
  - The other seeds stay at 0.56 m or more at 1.25.

mppi (12 runs): closest DEPLOY pass 0.35 m, no contacts.

## Deploy 1.25, same 10 seeds (Evader simple typical, 17 cm; baseline planner_1209f_ev_detour_on)

| | wins | time to hide, median (mean) | contacts |
|---|---|---|---|
| deploy 1.0 (baseline) | 7/10 | 21.5 s (22.0) | none |
| deploy 1.25 (w55_1209_ev_deploy125, 7ccd4aa) | **7/10, same seeds** | **19.9 s (20.2)**, earlier on all 10 | none |
| deploy 1.5 (w55_1209_ev_deploy15, 498a543) | 5/10 | 18.2 s (20.8) | seed 8 block, stuck 30 s |

- **1.25 passes the planner's rule (>= 7/10, no block contact).**
  - Its tightest pass is seed 8 at 0.22 m, 0.13 m less than at 1.0.
- **On the car:** `evader_deploy_speed:=1.25` does nothing until `max_speed` (events_car 1.0) is raised to >= 1.25.
  The car must also hold that line on grass: CoppeliaSim tracking at 1.25 is good, and the real car's steering lag
  is larger.
