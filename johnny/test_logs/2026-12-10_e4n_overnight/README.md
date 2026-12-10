# 2026-12-10 overnight E4N (James's desktop, C10 opt-ins)

Native CoppeliaSim 4.10 Event 4 Trader on grass, `--controller simple`, seed 20261201. Owner: desktop Claude, session 3f29c5ed. Each subfolder has `report.txt` (`e4n_report.py`) and `summary.txt` (`summ.py`).

## Step 2: no traffic, `E4N_THROTTLE_FLOOR=1 E4N_SAFETY_REFLEX=1 E4N_FLOOR_MPS=0.216`, n=20

Folder: `step2_clear_f216_s20261201_n20`. Source 4b49964. Run 03:31-04:35.

The default C10 floor is now `speed_for(0.21)` = 0.3024 m/s, because grass min throttle has been 0.21 since 87253bc. This run pins the 0.216 m/s that the plan assumed. `result.e4n_base.floor_mps` = 0.216 in every heat.

| Metric | Result |
|---|---|
| Trades | **80/80** (4/4 in all 20 heats) |
| Exit | **20/20** exited |
| Contacts | **0** in every heat |
| Heat time (`time_used_s`) | 179.5 / 180.8 / 182.2 s (min / median / max). 15/20 are over 180 s by at most 2.2 s. SECOND (clock) gave the same 179-182 s, so the floor is not the cause. |
| Dock beep gaps (back wall) | 80 beeps: min 0.028, median 0.051, max 0.061 m. 1 below 0.03 (heat 13). |
| DOCK speed | 0.214-0.215 m/s, flat at the floor |
| Max departure reverse | 0.81-0.83 m |

`timing_passed` in result.json checks sensor rate and RTF only. It is not the 180 s heat clock.

Compared with the Friday-line runs at a 0.30 m/s dock (2026-12-09_e4n_fri_*: gaps about 0.023-0.056, one 0.023 beep with a contact), the 0.216 floor gives about 0.01 m more back-wall margin.

Step 2 timing detail: the 4th beep comes at 158.0-160.6 s, Trader EXIT at about 173-175 s and DONE at about 180 s. So all 4 trades fit inside 180 s. The 0-2 s overrun is the drive-out after EXIT.

## Step 3: scripted traffic, C12 harness fix, `E4N_THROTTLE_FLOOR=1 E4N_SAFETY_REFLEX=1 E4N_CONTINUE_ON_CONTACT=1 E4N_FLOOR_MPS=0.216`, n=10

Folder: `step3_traffic_c12_f216_s20261201_n10`. Command: `trader_traffic.py --controller simple --seed 20261201 --n 10 --no-base-safety`, source adc2662 (C12 merged), run 04:35-05:11. I passed `--no-base-safety` so the james/trader-sim bridge reflex stays off and only the C10 `Event4Base` reflex runs. `episodes.txt` is the output of `ep3.py`: each contact episode with our state and speed, plus the touching trader's keyframe pose and closing speed.

### Cause (from the C10 traces, C12 bdd7dc6, confirmed here)

The scripted traders are kinematic keyframe boxes (`lua/trader_opponent.lua`) and never react. In C10, the rival left the shared first post and drove through our stationary Trader at prestage or WAIT_POST. `event_match` then ended every match at the first contact step, so every C10 traffic heat had 0 trades.

**Harness fix (C12):**
- contact aliases for traffic heats;
- `E4N_CONTINUE_ON_CONTACT=1` (the heat keeps running after contact, as trader2d does);
- `contact_classes`.

No Trader change was made, and the defaults are unchanged.

### Results

| Metric | Result |
|---|---|
| Trades (whole heat) | **40/40** (4/4 in all 10 heats). C10 had 0/16. |
| Trades completed by 180 s | **3 in every heat.** The 4th beep comes at 183.0-203.3 s. |
| Exit | 10/10 exited. EXIT at 198.7-218.3 s, DONE at 205.5-224.7 s (**25-45 s past 180 s**). |
| Heats with contact | **5/10** (04, 05, 06, 09, 10). C12 counts them as struck 64 and own_traffic 350 steps. |
| Beep gaps | 40 beeps: min 0.032, median 0.049 m |
| `success` | 5/10. Only the contact-free heats pass, because `success` still requires 0 collisions. |

### Contact classes (from `episodes.txt`)

1. **Counter-trader drives into our departure (all 5 contact heats, referee 108-113 s).**
   - Scripted trader T1 runs at 0.55-0.64 m/s along the wall lane (y ≈ 9.4, or x ≈ -9.4). It hits us while we are in DEPART_PULL, YIELD or DEPART_ALIGN.
   - Its closing speed toward us is +0.3 to +0.5 m/s. Ours is -0.16 to -0.39 m/s (backing away) or 0.
   - In heat 05 it pushes our car about 4 m along the wall (x 5.1 to 9.4) over 7 s. That costs about 15 s and gives the 218 s exit.
   - C12's `own_traffic` label (our |v| > 0.05) over-counts these. We were moving away from the trader, not into it.
   - **This is a harness artifact. A robot with any obstacle stop would not do this.**
2. **Start-zone clip (heats 05 and 09, referee 2.3-2.8 s, 2-16 steps).**
   - Our first turn in place, at (0.89, -0.68), clips a rival still parked on its base at (1.06, -1.06), 0.41 m away. Both are near 0 m/s.
   - The Trader's own footprint swings into a stationary robot. This is the "start contact" class from THIRD and is real-world relevant. The Trader was not changed, per instructions.

Traffic adds about 25 s of waiting and yielding. The 4th trade then lands after 180 s, so on Friday traffic like this means **3 trades, not 4**.

Not done:
- scripted traders that stop for our car (a LiDAR-style hold);
- oracle tracks mirrored from the delayed lua timeline.

That change touches `trader_opponent.lua`, `sensors.lua`, `bridge.py` and `sim_game_inputs`, plus a rebuild. I left it for the planner rather than land it 1.5 h before the 07:00 freeze.

## Step 4: no traffic, `E4N_THROTTLE_FLOOR=1 E4N_SAFETY_REFLEX=1 E4N_FLOOR_MPS=0.15` (J35 real grass speed at throttle 0.21), n=10

Folder: `step4_clear_f150_s20261201_n10`. Source adc2662. Run 05:11-05:47. `result.e4n_base.floor_mps` = 0.15 in every heat.

| Metric | 0.15 m/s (Step 4, n=10) | 0.216 m/s (Step 2, n=20) |
|---|---|---|
| Trades (whole heat) | 40/40 | 80/80 |
| Trades by 180 s | **4 in 7/10, 3 in 3/10** (heats 01, 06, 09) | 4 in 20/20 |
| 4th beep | 177.6-181.3 s | 158.0-160.6 s |
| EXIT / DONE | 196.5-200.2 s / 203.4-206.6 s | about 173-175 s / 179.5-182.2 s |
| Contacts | 0 | 0 |
| Beep gaps | min 0.047, median 0.056 m | min 0.028, median 0.051 m |
| DOCK speed | 0.148-0.149 m/s | 0.214-0.215 m/s |

At the real-car grass floor, every heat runs about 20 s slower. The 4th trade lands right at the 180 s line, and the Trader exits about 17-20 s after the clock. The Trader's clock policy does not compensate, because it plans with the faster speeds. The dock margin gets better (min gap 0.047 m).

If the real car moves at about 0.15 m/s at throttle 0.21, then even with **no traffic** expect 3-4 trades by 180 s and a late exit. With traffic like Step 3 (+25 s), expect about 3 trades.
