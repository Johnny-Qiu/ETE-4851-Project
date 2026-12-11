# Pre-staging OFF (bd57a69 default) vs TRADER_PRESTAGE=2.0, paired (planner Job C, 2026-12-11 02:50)

Johnny's desktop ran this as simq 1211-024932 (862 s, 4 workers) on johnny/dev 277304e (>= bd57a69). trader.py was not changed.

The setup is the Job B Friday line on trader2d realcar `fri_real`:
- `TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1`, with wait_clear 3.0 and the 25 s occupied wait;
- crab OFF, cross_yield OFF.

Arms (the same seeds for off and 2.0):
- two rivals, s0-39;
- one rival (counter), s0-19;
- a robot parked in each post x s0-4, plus the counter.

What the bench measures:
- **Reverse episodes on approach:** car.v < -0.03 m/s while in GO_TO_POST / STAGE_STOP / DOCK / WAIT_POST. UNDOCK is not counted.
- **Dock time:** first STAGE_STOP of a visit -> BEEP.
- **Contacts:** C12 classes (struck = a rival drove into us standing still; routed = contact while we drove; own = we touched a block, post or wall).

Files: `summary.txt`, `results.json.gz`, `bench.py`.

The script's summary step crashed (the function was defined below `__main__`). The 160 heats were saved first, so summary.txt was rebuilt from results.json with the same function.
