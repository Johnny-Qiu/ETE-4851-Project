# Event 4 Trader, CoppeliaSim, MPPI — rerun after merging sim/event3 (2026-12-09 08:29)

Planner order b74b9d3 step 2: merge origin/sim/event3 (9b190ee `trader_block_layout` fix) and rerun the 2-seed
benchmark. Source james/trader-sim 8f87728. Same machine/stack as
`../2026-12-09_event4_trader_coppelia_nav2-153/` (James's PC, CoppeliaSim 4.10 on Windows, AGV-Lyrical WSL,
**Nav2 1.5.3**, MPPI controller, oracle tags + truth localization, grass).

`event_benchmark.py --sim-host 192.168.1.215 --roles trader --n 2 --seed 20261201`

| Seed run | Valid (timing, RTF) | Time | Trades / contacts | Departures | Extra reverse by leg (≤1.60) | Max reverse distance from target (≤1.10) | Gates |
|---|---|---|---|---|---|---|---|
| trader_01 | yes, 1.00 | 297.5 s | 4 / 0 | ≤0.797 m | 0.001 / 0.194 / 0 / 0 | – / **2.10** / – / – | route_reverse FAIL |
| trader_02 | yes, 1.00 | 297.8 s | 4 / 0 | ≤0.795 m | 0 / 0.205 / 0.013 / 0.019 | – / **2.15** / **1.84** / **6.24** (exit) | route_reverse FAIL |

Same failure class as the pre-merge run (see that README's root-cause section): MPPI reverses ~20 s after a
departure at the **prestage waypoint** (state `GO_TO_POST`/`prestage`, ~2 m from staging), fixing its heading.
New in seed 2: a 0.017 m reverse at −0.09 m/s 0.5 s after the last departure, in `EXIT`, 6.24 m from the exit
target (exit-leg start, not a prestage shunt).

Episodes: `../2026-12-09_event4_trader_coppelia_nav2-153/tools/reverse_episodes.py <seed dir>`.
Traces: WSL `/opt/agv-lyrical/runs/trader_nav2-153_merged.OiRTzX`.
