# E4N: native Trader + simple follower, no traffic — seed 20261204, n=10 (2026-12-09 14:42-15:30)

Same stack and command as `../2026-12-09_e4n_s20261203_n10/` (`--n 10 --seed 20261204`), source james/trader-sim
**822edab**. Supersedes `../2026-12-09_e4n_s20261204_partial/` (the earlier attempt was stopped after run 1).

**10/10 PASS** (acceptance + policy-valid win), 40/40 valid trades + exit, 0 contacts, every run timing-valid,
route-reverse gate passed. Times 270.0-274.2 s (the known 0.08 m/s creep artifact). Max departure reverse
0.795-0.798 m. Back-wall gaps and DOCK speeds per run are in `report.txt`.

Native no-traffic total: **34/34** (seeds 20261201 ×4, 20261202 ×10, 20261203 ×10, 20261204 ×10).
Traces: WSL `/opt/agv-lyrical/runs/event4_e4n_s20261204_n10`.
