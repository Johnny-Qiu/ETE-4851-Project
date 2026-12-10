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
