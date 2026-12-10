# E4N Friday line (TRADER_MIN_REQUEST=0.30), no traffic, seed 20261202 n=4

See SHARED_NOTES 2026-12-09 22:20 for all 3 seeds (11/12, beep gaps at 0.30 m/s docks). Per-run states: `clock_compare.txt` (old = 0.08 requests on the realistic clock).

**Run 01 FAILED: contact (26 steps) at the 3rd post, beep at 0.023 m from the back wall (below the 0.03 floor).**
`dock_speed.py <run dir>` (transition times are ~3.8-4.0 s behind the trace's sim time; it matches them by pose):
every DOCK on this line runs at a flat 0.30 m/s for ~3.6 s and stops on the beep, including the bad one. Nothing odd
happened in that dock. At 0.30 m/s the 4 cm beep window (0.03-0.07 m) takes 0.13 s to cross, so where the car stops
depends on when the beep check fires, and here it fired late.
