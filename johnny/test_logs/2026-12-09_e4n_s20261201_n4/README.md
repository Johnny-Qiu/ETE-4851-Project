# E4N: Event 4 Trader in native CoppeliaSim with the car's simple follower — seed 20261201, n=4 (2026-12-09)

Planner order b74b9d3 step 4. Harness = worker 93's 1c848f6 (`event4_trader_job.sh`, Trader with `controller:=simple`,
prestage heading 0.8), source james/trader-sim **a6a7f94** (sim/event3 merged). No traffic, no blocks.
James's PC: CoppeliaSim Edu 4.10 headless on Windows + native pacer, AGV-Lyrical WSL (**Nav2 1.5.3**), oracle tags +
truth localization, grass. One match at a time on one simulator.

`REPO=<this clone> SIM_HOST=192.168.1.215 bash simulation/sim_queue/event4_trader_job.sh e4n_s20261201_n4 --n 4 --seed 20261201`

| Run | Result | Trades | Back-wall gap at each beep (0.03–0.07 m) | Contacts | Restarts | Time | Max departure reverse | RTF |
|---|---|---|---|---|---|---|---|---|
| trader_01 | **PASS** (acceptance + policy) | 4 + exit | 0.064 / 0.065 / 0.059 / 0.065 | 0 | 0 | 273.8 s | 0.805 m | 1.00 |
| trader_02 | **PASS** | 4 + exit | 0.063 / 0.064 / 0.065 / 0.059 | 0 | 0 | 272.1 s | 0.796 m | 1.00 |
| trader_03 | **PASS** | 4 + exit | 0.064 / 0.063 / 0.059 / 0.065 | 0 | 0 | 271.9 s | 0.806 m | 1.00 |
| trader_04 | **PASS** | 4 + exit | 0.064 / 0.063 / 0.064 / 0.064 | 0 | 0 | 270.8 s | 0.795 m | 1.00 |

**4/4 pass, 16/16 valid trades, every beep inside the back-wall window, 0 contacts, 0 restarts.** Native matches
trader2d car mode on outcome. No failures, so no failure.gif. Unlike the MPPI runs (`../2026-12-09_e4n_mppi_rerun_merged/`)
the route-reverse gate passes (likely because under simple the prestage capture heading is 0.8 rad,
`PRESTAGE_HEADING_SIMPLE_RAD`, so there is no yaw shunt at the prestage; not separately traced).

**Time (271–274 s > 3:00) is a harness artifact, confirmed:** mean measured speed during DOCK is **0.078–0.080 m/s** in
every dock of every run, i.e. the CoppeliaSim base drives the 0.08 m/s creep requests literally. The real car's 15 %
throttle floor makes them ~0.2 m/s (worker 93's SHARED_NOTES d0ebf8f hypothesis: DOCK/UNDOCK/DEPART_TURN cost ~19 s
per post). The sim base needs the drive-model floor before native times mean anything against the 3:00 clock.

Back-wall gap = `simulation_fixtures.oracle_tags` formula at the beep start (nose = Nav2 footprint 0.341 m / 2);
`e4n_report.py` here recomputes everything from the traces. Traces: WSL `/opt/agv-lyrical/runs/event4_e4n_s20261201_n4`.
