# Trader block-layout risk sweep (trader2d realcar `fri`, 2026-12-09)

`run_arms.py` (venv-render python, simq light, 4 workers). Mode `fri` = Friday stack; seeds 0-39; traffic on and off; per-run rows in
`results_traffic_{on,off}.json`, tables in `summary.txt` (paired exact sign test vs arm a).

| arm | physical blocks | Trader told | card equivalent |
|---|---|---|---|
| a | proposal | proposal | Known blocks = proposal, layout as announced (baseline) |
| b | proposal | nothing (blind) | none, layout as announced |
| c_in2 / c_rot45 | proposal moved 2 m toward the centre / rotated 45 deg onto the diagonals | proposal (wrong) | proposal, layout different |
| d_in2 / d_rot45 | same two | nothing (blind) | none, layout different |

Result: **no arm differs from a in any measure** (p = 1.0 everywhere). Traffic off: 40/40 passed, 4 trades + exit, 0 contacts, median 175 s in all six.
Traffic on: 4 trades + exit 40/40 in all six, 0 own contacts, 0 timeouts, 0 stuck > 15 s; `passed` 38/40 for a, b, c_in2, d_in2 and 37/40 for the
two rot45 arms (routed contacts 7 vs 10, the scripted dumb traders' cars, same seeds' traffic; not a blocks effect on trades).
Why: every layout here keeps the blocks 6.4-9 m from the centre, away from the four posts' docking lanes, so the Trader's only use of them
(prestage waypoints and departure turn) never triggers. The one case where being told matters is a block beside a post
(`test_trader2d.py::test_blind_trader_still_hits_it`, stress seed 14, `loop` layout): blind hits it on DEPART_PULL.
Not covered: blocks inside the inner square or beside a post other than that stress seed.
