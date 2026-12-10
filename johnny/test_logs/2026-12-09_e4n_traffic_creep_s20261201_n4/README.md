# E4N traffic with the base_node reflex (claude/e4n-creep) — seeds 20261201 and 20261202, n=4 each (TASKS James FIRST)

James's desktop, CoppeliaSim 4.10 + native pacer, AGV-Lyrical WSL, Nav2 1.5.3, oracle tags + truth localization,
grass, proposal blocks. Source james/trader-sim **3c9ccf2**: johnny/dev 3091241 + origin/claude/e4n-creep 62f8fd6
(the sim base runs robot_hardware.safety with creep 0.10, plus the car's game_core `blocked_for`). The event4 install
was rebuilt incl. robot_hardware. `result.json base_safety = {reflex: true, creep_mps: 0.1, car_blocked_for: true}`.

`trader_traffic.py --sim-host 192.168.1.215 --controller simple --n 4 --seed <s>` (fresh output dirs, 18:44-19:02).
The sibling folder `../2026-12-09_e4n_traffic_creep_s20261202_n4/` has seed 20261202. `who_hit_final.txt` here covers both seeds.

| Seed / run | Before (no reflex) | Now (reflex + blocked_for) | Contact class now |
|---|---|---|---|
| 01 r1 | rear-end on first leg (t ~10 s) | fail, 34 steps, t 35 s, `yield to robot (WAIT_POST)` | we stand still waiting at post (occupied); the rival leaves it at 0.81 m/s head-on (178 deg) into us |
| 01 r2 | rear-end on first leg | fail, 36 steps, t 35 s, `yield to robot (WAIT_POST)` | same: we stepped off the run-in and stopped; rival 0.81 m/s at 145 deg runs into us |
| 01 r3 | counter docks into us while we YIELD | fail, 41 steps, t 130 s, `yield to robot (UNDOCK)` | unchanged: counter trader 0.34 m behind us at 0.12 m/s (from behind, reflex cannot help) |
| 01 r4 | first-leg contact, we drove into the rival (t ~12 s) | fail, 25 steps, t 12 s, `prestage` | first leg: rival crosses from the side (-72 deg, closing 0.74 m/s); front-corridor reflex does not see it |
| 02 r1 | PASS | **PASS** | - |
| 02 r2 | counter docks into us (UNDOCK) | fail, 42 steps, t 132 s, `yield to robot (UNDOCK)` | unchanged: counter 0.35 m behind at 0.12 m/s |
| 02 r3 | `prestage`, 1 contact step at the start | fail, 8 steps, t 2.5 s, `prestage` | start: rival 0.6 m away driving off at 0.85 m/s (contact in the first 2 s, it moves away) |
| 02 r4 | PASS | **PASS** | - |

**Totals: seed 20261201 0/4 (was 0/4), seed 20261202 2/4 (was 2/4).** Route-reverse and timing gates pass in all 8
runs, and RTF is 0.977-1.001.

What changed: the first-leg rear-ends (01 r1/r2) are gone. The reflex now stops us behind the rival, so the car
reaches the post at ~26 s, finds it occupied and waits beside it. The scripted rival then drives out of the post
straight into the waiting car. In the sim, every remaining contact is the scripted robot moving into us: head-on while
we stand still, from behind while we undock or yield, from the side, or at the start. The scripted traders never stop
or steer for anything, so none of these 6 says the car would hit someone. Two of them matter for Friday:

- **WAIT_POST stands where the departing rival drives** (01 r1/r2). Our hold pose / "stepping off the run-in" spot is
  still inside the rival's exit path. A real rival would probably stop too, but this is the case for the yield-lane /
  `TRADER_WAIT_ESTIMATE` levers (functional-hollerith).
- **UNDOCK into a counter-docking trader from behind** (01 r3, 02 r2), as expected. The reflex is front-only; this needs
  the rear camera or the yield lever.
