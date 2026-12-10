# E4N traffic, lever-OFF baseline for THIRD: reflex + blocked_for + realistic clock — seeds 20261201-03, n=4 each

Source james/trader-sim 0a923b1 (e4n-creep reflex, creep 0.10 + car blocked_for + DriveModel clock 92272a8).
`trader_traffic.py --controller simple --n 4 --seed <s>`, 19:17-19:45. The other seeds are in sibling folders
`../2026-12-09_e4n_traffic_clock_s2026120{2,3}_n4/`. `who_hit_final.txt` in each folder.

**2/12 PASS** (s01 0/4, s02 2/4, s03 0/4). The passes (s02 r1, r4) take 204.6 / 209.9 s with traffic (3:00 = 180 s).

| Contact class | Runs | What happens |
|---|---|---|
| WAIT_POST in the departing rival's path | s01 r1, s01 r2, s03 r2, s03 r3 | we reach our first post at ~25 s, it is occupied, we wait/step off; the rival leaves at 0.8-0.9 m/s head-on (159-178 deg) into the standing car |
| Counter trader at our departure | s01 r3, s02 r2, s02 r3, s03 r1 | t 110-117 s, right after DEPART_COMPLETE, the new GO_TO_POST leg meets the counter trader 0.35-0.47 m ahead, head-on or across (0.5-0.6 m/s, 114-174 deg) |
| First-leg side crossing | s01 r4, s03 r4 | t 12 s, the rival crosses from the side (-34 / -47 deg, closing 0.6-0.7 m/s); the front-corridor reflex does not see it |

Against FIRST (reflex, old clock), the same seeds give the same 0/4 and 2/4. With the faster clock, the counter-trader
contact moves from our UNDOCK (it docked into us from behind) to the start of the next leg, where we meet it head-on.
All 10 contacts are the scripted robots moving into us or across our path; they never react. For THIRD the lever runs
compare against this table: contacts by class and times, not only pass counts.
