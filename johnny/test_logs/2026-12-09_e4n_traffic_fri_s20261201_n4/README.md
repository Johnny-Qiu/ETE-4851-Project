# E4N traffic on the Friday line (TRADER_MIN_REQUEST=0.30, reflex + blocked_for + realistic clock) — seeds 20261201-03, n=4 each

Source james/trader-sim ed5a961. `TRADER_MIN_REQUEST=0.30 trader_traffic.py --controller simple --n 4 --seed <s>`.
The other seeds are in sibling folders `../2026-12-09_e4n_traffic_fri_s2026120{2,3}_n4/`; each has `who_hit_final.txt`.

**0/12 PASS** (the lever-off baseline at 0.08 requests was 2/12, `../2026-12-09_e4n_traffic_clock_s20261201_n4/`).

| Contact class | Runs | What happens |
|---|---|---|
| Counter trader docks into us from behind during UNDOCK | s01 r3, s02 r1, s02 r2, s02 r4, s03 r1 | t 168-184 s at a corner post (+-7.8, +-7.8): the counter trader arrives at 0.12 m/s while we back out, 0.31-0.35 m behind us |
| WAIT_POST in the departing rival's path | s01 r1, s01 r2, s03 r2, s03 r3 | t 34-35 s, the rival leaves the occupied post head-on (147-180 deg) into us standing |
| First-leg side crossing | s01 r4, s03 r4 | t 12 s, the rival crosses from the side (-19 to -35 deg), unseen by the front reflex |
| Contact at the start | s02 r3 | t 2.6 s, the rival 0.67 m away drives off |

The two baseline passes (s02 r1, r4) now fail at the last post. We are ~18 s faster, so we are at the last corner post
exactly when the scripted counter trader docks there; it docks into us from behind while we undock. As before, every
contact is a scripted robot that never reacts moving into us. For Friday the counter-dock-from-behind case is the
most frequent (5/12): a real rival would see us, but we cannot see it (front-only reflex).
