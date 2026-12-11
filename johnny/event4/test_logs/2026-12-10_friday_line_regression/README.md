# Event 4 Friday line regression on johnny/dev 730cbf0 (2026-12-10 evening, planner Job B)

This is the trader2d realcar `fri_real` run (tracker noise 2.5 cm, 30 % of rivals stop), set up exactly like FRIDAY_CARD T3:
- `TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1`, with wait_clear 3.0 and the 25 s occupied wait (code defaults);
- crab dodge OFF, cross_yield OFF;
- Trader speed limit 1.0 m/s, grass floor 0.216 m/s.

Run details: simq 1210-204743, 414 s, 4 workers. Files: `bench.py`, `summary.txt`, `results.json.gz` (one record per heat, with beeps, cycles and stalls).

Arms:
- **two**: both scripted rivals (rival + counter), seeds 0-39.
- **one**: the counter (our order reversed) only, seeds 0-19.
- **parked**: a robot docked in each post for the whole heat x seeds 0-4, plus the moving counter.

Contact classes (C12):
- **struck**: a rival drove into us while we stood still.
- **routed**: contact while we drove.
- **own**: we touched a block, post or wall.

See SHARED_NOTES 2026-12-10 21:00 for the tables.
