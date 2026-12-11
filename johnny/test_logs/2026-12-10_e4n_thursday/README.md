# 2026-12-10 Thursday row: native E4N check of the Friday Trader line (James's desktop)

Friday line: `TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1`, controller simple, crab off. E4N: `E4N_THROTTLE_FLOOR=1 E4N_SAFETY_REFLEX=1 E4N_CONTINUE_ON_CONTACT=1 E4N_FLOOR_MPS=0.15`, plus `E4N_GEOMETRY_FILE=simulation/coppeliasim/config/robot_geometry_scene_3d19249.json` (the scene's 15.84 deg lock; see SHARED_NOTES 12:55). Command: `trader_traffic.py --controller simple --no-base-safety --traffic <mode> --seed <s> --n <n>`. Reports: `thu_report.py` writes `summary.txt` in each folder (one JSON row per heat, then totals).

`result.trader_env` in every heat is the TRADER_* environment of the live event_runner. Arm A shows `{"TRADER_EXIT_BY": "180", "TRADER_BLOCKED_CLOSE": "0.1"}`; arm B shows `{}`.

## Step 1: 2 rivals (rival + counter), seed 20261204, n=10, with vs without the two TRADER_ vars

| | A: Friday line (EXIT_BY 180 + BLOCKED_CLOSE 0.1) | B: same, no TRADER_ vars |
|---|---|---|
| Trades (whole heat) | 27/40 (3 in 7 heats, 2 in 3) | 40/40 |
| Trades by 180 s | 27/40 | 30/40 (3 in every heat; the 4th at about 200 s) |
| Exited | 9/10 (heat 01 stuck, see below) | 10/10 |
| DONE by 180 s | **8/10** (134.0 / 177.2 / 180.4 s min/med/max; heat 02 180.4) | **0/10** (224.2-231.5 s) |
| Contact heats | 3: 01 own_traffic 60, 06 struck 32, 07 own_traffic 57 | 2: 01 own_traffic 6, 07 own_traffic 34 |
| Beep gaps | min 0.047, median 0.055 m | min 0.044, median 0.057 m |

- **Contacts.** Every episode is the scripted counter-trader (T1) driving into us at +0.22 to +0.48 m/s while we back out of a post (DEPART_PULL or DEPART_ALIGN) or wait. Our own motion is 0 or away from it. That is the overnight harness artifact (scripted traffic never reacts). C12 labels it `own_traffic` because our |v| > 0.05 while reversing. Details: `step1_episodes.txt`.
- **A, heat 01: FAILURE, stuck in EXIT** (`fail_exit_stuck_thu1b_h01/`).
  - exit_by fired at 146.5 s at post_2's prestage with the car facing the post. The exit goal was behind it.
  - The forward-only goal_follower drove nose-in to the post, and the LiDAR reflex held it there.
  - The follower then logged "no progress for 10 s" and resent the same goal until the 600 s wall limit.
  - Result: 2 trades and no exit.
- **A, heats 06 and 07: early exit.** exit_by sent the car to EXIT at 125.8 and 123.2 s after 2 trades and finished at 134-137 s, leaving about 45 s unused. Its estimate (`too_late`: drive at 0.7 x speed + 18 s trade + exit) judged the next post too far.
- **Reading.** Without the vars the car always finishes 44-52 s late (about 226 s) with 3 trades on the 180 s clock. With them it exits on time in 8/10 heats with 2-3 trades. Remaining risks are the EXIT dead-end (1/10) and an early exit (2/10).

## Step 2: 1 robot per heat (rival on even, counter on odd), Friday line, seed 20261204, n=6, source 4828779 (johnny/dev 10a377e + 5261dd2 merged)

| Heat | Robot | Trades | EXIT / DONE (s) | Contacts |
|---|---|---|---|---|
| 01 | rival | 2 | 118.6 / 127.0 | 0 |
| 02 | counter | 3 | 148.8 / 157.1 | 0 |
| 03 | rival | 2 | 119.3 / 127.7 | 0 |
| 04 | counter | 3 | 150.9 / 158.8 | 25 own_traffic |
| 05 | rival | 2 | 118.2 / 126.1 | 0 |
| 06 | counter | 3 | 152.6 / 160.9 | 72 own_traffic |

- **Totals:** 15/24 trades, 6/6 exited, **6/6 DONE by 180 s** (126-161 s). Beep gaps min 0.045 m.
- **Rival heats (2 trades, exit at about 118 s).** The first post is shared, so the Trader waits at WAIT_POST from 13 to 34 s. After the 2nd departure (118.5 s), exit_by with the measured cycle (about 25.6 s, 10a377e) estimates that a 3rd trade plus the exit would end after 175 s.
  - The real numbers here: leg about 24 s + cycle 25.6 s + EXIT to DONE about 8.4 s comes to about 176-177 s. That is under 180 s, but inside the 5 s margin.
  - So the call is roughly right at the 0.15 floor, and the cost is the 3rd trade.
- **Counter heats:** 3 trades, done at 157-161 s.
- **New contact class: head-on on the outer lane (heats 04 and 06, about 102-108 s, GO_TO_POST).**
  - On the wall lane (y about 9.5-10) we drive toward the oncoming counter-trader at +0.39 to +0.66 m/s while it comes at +0.22 to +0.56 m/s.
  - C12's `own_traffic` label is fair here: unlike step 1, we were moving into it.
  - Neither the Trader's yield nor the front-corridor reflex stopped us before contact.
  - Trace: `fail_headon_thu2_h06/` and `step2_episodes.txt`.

## Step 3: a robot parked (docked) in post_(i+1) all heat, Friday line, seed 20261204, n=4, source 9ce2b44

| Heat | Parked post (its place in our order) | Trades | Close-early beep at the stuck post | EXIT / DONE (s) |
|---|---|---|---|---|
| 01 | post_1 (1st) | 1 | **64.9 s**, `blocked_attempt_not_trade`, gap about 0.40 m | 134.9 / 143.2 |
| 02 | post_2 (3rd) | 2 | none: WAIT_POST from 113.7 s, then exit_by EXIT at 134.1 s | 134.1 / 140.8 |
| 03 | post_3 (4th, last) | 3 | none: exit_by EXIT at 147.8 s, after the 3rd trade and before reaching post_3 | 147.8 / 155.7 |
| 04 | post_4 (1st) | 1 | **64.8 s**, `blocked_attempt_not_trade`, gap about 0.39 m | 135.2 / 143.4 |

- **Totals:** 7/16 trades, 4/4 exited, **4/4 DONE by 180 s** (141-156 s), 0 contacts, beep gaps min 0.052 m. `trader_env` shows both vars in every heat.
- **Close-early happened where the stuck post comes first (heats 01 and 04).** The timeline:
  - WAIT_POST from 11.8 to 36.8 s (25 s);
  - then GO_TO_POST, closing slowly (blocked_close 0.1, raised to the 0.15 floor by E4N), for 28 s;
  - then the attempt beep at 64.9 s, about 0.40 m from the parked robot's rear (centre-to-centre 0.74 m minus two half-lengths of 0.17 m), 9 deg off the post axis.
  - The stuck post costs about 53 s. Afterwards only 1 more trade fits, and exit_by leaves at about 135 s.
- **Where the stuck post is 3rd or 4th, exit_by ends the heat before any attempt.** All 4 heats still exit by 180 s.
- **Gap this run cannot test:** E4N's C10 path does not feed `blocked_for` (reflex stop) to the Trader, so blocked_close's "reflex stopped us" trigger cannot fire in E4N. Here the attempt came from the gap or time trigger. On the car, the reflex may trigger it earlier.

## Step 1 rerun: arm A with the exit_by fixes (5261dd2 stall fix + 10a377e measured trade cycle), 2 rivals, seed 20261204, n=10, source f280c0b

| | A before the fixes (aebadc5 run) | **A after the fixes** | B, no TRADER_ vars |
|---|---|---|---|
| Trades | 27/40 (3 in 7 heats) | **20/40 (2 in every heat)** | 40/40 (30 by 180 s) |
| Exited | 9/10 (1 EXIT stall) | **10/10** | 10/10 |
| DONE by 180 s | 8/10 | **10/10** (125.4 / 129.4 / 135.7 s) | 0/10 |
| EXIT decided at | 123-172 s | 117.4-125.0 s (after the 2nd departure) | n/a |
| Contact heats | 3 | 2: 01 (4 steps), 07 (246 steps) | 2 |

- **The stall is gone.** No heat got stuck in EXIT.
- **Every heat now stops after 2 trades and exits at about 118-125 s, leaving about 45-55 s unused.**
  - With the measured cycle (about 25.6 s) and the 0.7 x speed drive estimate, `too_late` judges a 3rd trade plus the exit past 175 s.
  - The before-fix run shows what a 3rd trade actually costs on the same seed. In the 7 heats that took it, DONE came at 174.9-180.4 s (median 177.2): 6/7 inside 180 s, and 1 at 180.4 s.
  - So the fixed estimate is right about the risk, and the 5 s margin turns a mostly-on-time 3rd trade into a sure 2-trade exit.
- **Contacts.** Both episodes are the scripted counter-trader (T1) driving into us at +0.24 to +0.50 m/s during our departure, while our motion is 0 or away. That is the harness artifact. In heat 07 it shoves us for 7 s (246 steps). See `step1rerun_episodes.txt`.

## TRADER_EXIT_BY sweep: 180 vs 185 vs 190 (Friday line otherwise; 2 rivals, seed 20261204, n=10 each; Trader = 5261dd2 + 10a377e)

| TRADER_EXIT_BY | Trades (3-trade heats) | DONE by 180 s | DONE min / median / max (s) | Contact heats |
|---|---|---|---|---|
| 180 (step 1 rerun, f280c0b) | 20/40 (0) | 10/10 | 125.4 / 129.4 / 135.7 | 2 |
| **185** (eb17449) | **27/40 (7)** | **10/10** | 129.8 / 176.5 / **178.4** | 1 |
| 190 (eb17449) | 29/40 (9) | 9/10 (heat 06 at 182.5; heat 08 at 180.0) | 134.0 / 177.1 / 182.5 | 2 |

- **TRADER_EXIT_BY=185 recovers the 3rd trade in 7/10 heats, and every heat is still done by 178.4 s (1.6 s spare).**
  - The 3 two-trade heats exit at 121-141 s.
  - exit_by's 5 s margin then targets 180 s.
- **190 adds 2 more 3-trade heats but finishes late in 1 heat and exactly at 180.0 s in another.**
  - Heat 06 lost time to a scripted shove at about 121 s, then took the 3rd trade anyway and crossed at 182.5 s.
- **Contacts.** All are the scripted counter-trader driving into our departure at +0.25 to +0.54 m/s; our motion is 0 or away. That is the harness artifact. See `exitby_episodes.txt`.
- **Caveats:**
  - This is one seed, at the 0.15 m/s floor.
  - On the car the margin depends on the real cycle and exit times. exit_by measures the cycle live (10a377e), but not the drive or exit speed.
  - 185 has 1.6 s of slack in sim.

## Step 3 rerun with E4N_DRIVE_STATUS=1 (parked robot in one post, seed 20261204, n=4; Friday line, EXIT_BY 180; harness deac354, Trader 5261dd2 + 10a377e)

Folder: `step3rerun_drivestatus_parked_s20261204_n4/` (`summary.txt` holds the per-heat table).

| Heat (parked post) | Trades | Close-early beep | blocked_for max (s) | Reflex stop ticks | EXIT / DONE (s) |
|---|---|---|---|---|---|
| 01 (post_1) | 1 | 65.0 s, ATTEMPTED `blocked_attempt_not_trade` | 10.0 (6 samples) | 0 | 135.2 / 143.1 |
| 02 (post_2) | 2 | none (WAIT_POST at 114.4 s, exit_by fires first) | 0 | 0 | 133.8 / 140.6 |
| 03 (post_3) | 3 | none (parked post never reached) | 0 | 0 | 146.8 / 154.7 |
| 04 (post_4) | 1 | 64.8 s, ATTEMPTED `blocked_attempt_not_trade` | 10.0 (6 samples) | 0 | 135.8 / 144.2 |

- **Totals:** 7/16 trades, 4/4 DONE by 180 s (140.6-154.7 s), 0 contact heats. Valid beep gaps are 0.052-0.061 m.
- **The outcome is the same as the run without it** (7/16 trades, 4/4, close-early at about 65 s, and only when the parked post is first).
- **blocked_for does reach the Trader now.** It peaks at 10.0 s in heats 01 and 04.
  - It comes only from goal_follower's no-progress abort (counted as 10 s).
  - The reflex never published `safety_stop` (0 ticks). At creep 0.10 m/s the reflex slows the car but never holds it, so there is no held stop to report.
- **The close-early attempt still comes from the gap/wait-time trigger at about 65 s, not from blocked_for.** The attempt time did not change (65.0/64.8 vs 64.9 before).
- **Conclusion:** the drive-status wiring is correct but does not change parked-post behaviour in E4N. Keep it off by default. It matters only if the reflex is set to hold (creep 0).
