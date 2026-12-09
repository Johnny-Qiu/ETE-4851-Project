# E4N: native Trader + simple follower, no traffic — seed 20261203, n=10 (2026-12-09 11:00-11:47)

Same stack as `../2026-12-09_e4n_s20261202_n10/` (James's PC, CoppeliaSim 4.10 + native pacer, AGV-Lyrical WSL,
Nav2 1.5.3, oracle tags + truth localization, grass). Source james/trader-sim **97f5e50** (= sim/event3 + results;
no robot code change since 7bd1040). Ran beside a short trader2d replay; RTF 1.000 in every run.

`REPO=<clone> SIM_HOST=192.168.1.215 bash simulation/sim_queue/event4_trader_job.sh e4n_s20261203_n10 --n 10 --seed 20261203`

**10/10 PASS** (acceptance + policy-valid win), 40/40 valid trades + exit, 0 contacts, 0 restarts, every run
timing-valid, route-reverse gate passed in all 10.

| Run | Time | Back-wall gap at each beep (0.03–0.07 m) | Max departure reverse | RTF |
|---|---|---|---|---|
| 01 | 270.8 s | 0.065 / 0.064 / 0.063 / 0.063 | 0.799 m | 1.000 |
| 02 | 269.2 s | 0.060 / 0.064 / 0.064 / 0.063 | 0.797 m | 1.000 |
| 03 | 269.5 s | 0.062 / 0.059 / 0.066 / 0.065 | 0.796 m | 1.000 |
| 04 | 272.3 s | 0.061 / 0.058 / 0.062 / 0.060 | 0.795 m | 1.000 |
| 05 | 270.9 s | 0.062 / 0.060 / 0.067 / 0.064 | 0.804 m | 1.000 |
| 06 | 272.2 s | 0.065 / 0.065 / 0.065 / 0.062 | 0.796 m | 1.000 |
| 07 | 272.1 s | 0.060 / 0.066 / 0.062 / 0.065 | 0.803 m | 1.000 |
| 08 | 270.6 s | 0.064 / 0.065 / 0.064 / 0.065 | 0.797 m | 1.000 |
| 09 | 269.0 s | 0.059 / 0.060 / 0.061 / 0.063 | 0.795 m | 1.000 |
| 10 | 271.4 s | 0.064 / 0.064 / 0.063 / 0.064 | 0.795 m | 1.000 |

DOCK mean speed 0.078-0.080 m/s in every dock. So times > 3:00 are the known harness artifact: the sim base drives
the 0.08 m/s creeps literally, with no throttle floor (see the n=4 README). Native no-traffic total so far:
**24/24** (seeds 20261201 ×4, 20261202 ×10, 20261203 ×10).
Traces: WSL `/opt/agv-lyrical/runs/event4_e4n_s20261203_n10`.
