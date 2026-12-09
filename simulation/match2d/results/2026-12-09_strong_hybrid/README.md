# Evader vs Friday's strong opponent ('strong_hybrid'), 2026-12-09 (Claude Code, desktop worker 55)

## Setup

- **Opponent model** (Johnny, via the planner): low front LiDAR, 12 m and 180 deg, blocked by the 8 in blocks; plus
  a high forward stereo camera, 8 m and 90 deg, that sees over the blocks. Both sensors face forward, so its rear
  is blind. Its speed is unknown, so the Hunter ran at 1.35 and 1.5 m/s.
  - In code: match2d `OPPONENTS['strong_hybrid']` (per-Sensor `see_over`, one scan tracker per sensor).
  - Test: test_match2d `test_strong_hybrid_camera_sees_over_a_block_lidar_does_not`.
- **Bench** (`simulation/match2d/hybrid_bench.py`): seeds 5000-5059, setup as evader_bench (pinwheel, coin flip,
  9 Hunter sweep styles, random Hunter heading, our cameras on).
- **Our Evader** runs a dashboard profile (evader.EVADER_PROFILES, as event_node gets it). Every setting plays the
  same seeds, so the sign tests are paired.
- **Deploy speed:**
  - `split` = today's car: FLEE 1.5 m/s, everything else 1.0;
  - `all15` = 1.5 m/s everywhere (Johnny: assume 1.5 is safe on short grass).
- Raw output: hybrid.txt, typical.txt, typvar.txt (same folder).

## Evader wins / 60

| Evader profile | strong_hybrid 1.35 split | 1.35 all15 | strong_hybrid 1.5 split | 1.5 all15 |
|---|---|---|---|---|
| **typical** (open hides at 12.5-13 m) | **26** | **32** | **30** | **35** |
| strong_short | 7 | 14 | 4 | 12 |
| strong_tall | 6 | 13 | 3 | 8 |
| far9 = strong_short, cover hides >= 9 m from the centre | 7 | 10 | 6 | 4 |
| rear0 / rear40 = strong_short, blind_margin_deg 0 / 40 | 7 / 7 | 14 / 14 | 4 / 4 | 12 / 12 |
| typ_fast = typical told the Hunter speed (1.6875) | 16 | 21 | 17 | 20 |
| typ_fast_fov = typ_fast + hunter_fov_deg 180 | 12 | 19 | 12 | 15 |

Typical opponent (12 m, 360 deg, 1.0 m/s, short):

| Evader profile | split | all15 |
|---|---|---|
| typical | 41 | 48 |
| strong_short | 14 | 20 |

## Findings

- **typical is the best "Evader vs" profile against strong_hybrid.**
  - Paired against strong_short, typical wins far more of the changed matches: 21 vs 2 (Hunter 1.35, split),
    28 vs 2 (1.5, split), 24 vs 6 and 27 vs 4 (all15). Every p <= 0.001.
  - Cover hides lose because the camera sees over the block from up to 8 m. The open hides at 12.5-13 m stay
    outside the camera's range for longer.
- **No new profile needed.** Telling the Evader the Hunter's real speed makes it worse (typ_fast: 14 vs 4 and
  16 vs 3 matches lost against plain typical, split). Adding the 180 deg view is worse again. The hunter_speed 1.25
  in typical is an under-estimate that happens to help.
- **Cover hides >= 9 m (far9) do not help:** 6 vs 6 against strong_short (1.35, split). Fewer matches end in
  "discovered", but it still loses on the run home.
- **Blind rear: no effect.** `leave_mode='early'` already uses it in two places:
  - discovery needs the Hunter's velocity within 30 deg of us;
  - after the minute it leaves on "Hunter facing away".
  - Changing the margin changed no match. 41-50 of 60 matches end with "discovered" during the stationary minute,
    before the facing-away check can run.
- **Deploy 1.5 everywhere (all15) beats the split in every cell:**
  - typical profile, paired (split-only vs all15-only wins): strong_hybrid 1.35 11/17, strong_hybrid 1.5 9/14,
    typical opponent 7/14. Pooled 27/45, p = 0.044.
  - strong_short profile: pooled 10/31, p = 0.001.
  - All 6 profile x opponent cells: 37/76, p = 0.0003.
  - Win-rate gain: +5 to +12 points (typical profile).

## Caveats

- 2D sim. The camera model is a scan tracker that sees over cover inside 8 m / 90 deg. There is no detection
  probability, latency or false positive (a strong detector, so pessimistic for us).
- `hunter_tall` is False for strong_hybrid: our own cameras see only its body, not its camera mast.
- all15 assumes the 1.5 m/s car stops and turns on grass as the sim says. It is not checked on the real car here.

## CoppeliaSim check of deploy 1.5 (08:15): FAILS, do not flip the preset yet

Evader simple + typical, 17 cm, seeds 1-10, `EVENT3_EVADER_DEPLOY_SPEED=1.5`. Baseline = planner_1209f_ev_detour_on
(today's stack). Code: Evader `deploy_speed` / launch arg `evader_deploy_speed`, 498a543.

| | wins | time to hide, median (mean) | contacts |
|---|---|---|---|
| baseline (deploy 1.0) | 7/10 | 21.5 s (22.0) | none |
| deploy 1.5 | 5/10 | 18.2 s (20.8) | seed 8: block, stuck 30 s |

- **Hiding is 3-4 s earlier on every seed except 8**, so the faster deploy works as intended.
- **Seed 8 is a real regression.** At 1.4 m/s the simple follower's line toward the open hide ran about 0.3 m closer
  to the 6.1 m pinwheel block. The car clipped the block at about 17 s, spun about 180 deg and sat stuck for 30 s.
  The Hunter saw it parked in the open at 63 s and caught it.
  - match2d does not show this: its stand-in follower tracks the path at any speed.
- **Seed 2 looks like run-to-run variation.** Same hide, same leave time (81.9 s), and the Hunter saw us at about
  74 s in both runs; only the flee route differed, and deploy speed does not change FLEE.
- **Next, if wanted:** deploy at 1.25, or at 1.5 with more block clearance on the deploy route; re-check the same
  10 seeds.
