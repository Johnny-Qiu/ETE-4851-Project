# E4N: native Trader + simple follower, no traffic — seed 20261204, n=10 STOPPED after run 1 (2026-12-09 11:47-11:53)

Same stack and command as `../2026-12-09_e4n_s20261203_n10/`, with `--seed 20261204`. Stopped on request (to save
credits) during run 02. Run 02 has no result; its logs are partial.

| Run | Result | Time |
|---|---|---|
| 01 | **PASS** (4/4 valid trades + exit, 0 contacts, timing-valid) | 270.3 s |
| 02 | stopped mid-run, not scored | — |

Native no-traffic total: **25/25** (seeds 20261201 ×4, 20261202 ×10, 20261203 ×10, 20261204 ×1).
To resume: rerun seed 20261204 `--n 10`, then more `trader_traffic` seeds (`--controller simple`).
