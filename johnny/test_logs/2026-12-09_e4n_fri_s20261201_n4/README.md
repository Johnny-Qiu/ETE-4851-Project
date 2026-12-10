# E4N Friday Event 4 line (J35: TRADER_MIN_REQUEST=0.30) + reflex + realistic clock — seed 20261201, n=4, no traffic

Source james/trader-sim ed5a961 (johnny/dev 55da286 merged), `TRADER_MIN_REQUEST=0.30` in the environment of the
match (checked: the trader process has it), DriveModel clock on, base_node reflex off (no traffic run).

**4/4 PASS**, 16/16 trades, 0 contacts, timing and route-reverse gates pass. Referee time_used **161.0-162.8 s**
(realistic clock without the floor change: 179.1-180.7 s, same seed). Per state (`clock_compare.txt`, old = 0.08 requests):
DOCK 19.7 -> 14.4 s, UNDOCK 16.0 -> 11.9, DEPART_TURN 13.1 -> 9.8, DEPART_PULL 14.4 -> 10.7, GO_TO_POST 94 -> 94.

**Back-wall gaps at the beep: 0.030-0.056 m; 0.030, 0.031, 0.033 and 0.034 m are right at the 0.03 m floor.**
In the sim the car docks at 0.299 m/s (the drive table gives 0.30 m/s for the 20.8 % throttle that 0.30 asks).

Caveat, from J35: on real grass 20.8 % moves the car at only ~0.15 m/s. The sim table has no data below ~21 %, so here the
dock is 2x faster than the car. Expect the car to be slower than 161 s (DOCK/UNDOCK/DEPART at half speed: ~+25 s, so
~185 s) and to stop closer to the 0.05 m target. The sim's 0.030 m gaps are the fast-dock bound. They say the dock
stop / beep distance has no margin above 0.25 m/s, so the car's real dock speed matters.
