# 2026-12-09 J35: Event 4 slow (dock) speed on grass - FAIL at 0.08 and 0.25, moves at 0.30

Car on grass (same field as J29/J30), car.launch surface:=grass, safety on, straight 4ws, `j35.py` publishes cmd_vel
(TwistStamped, 20 Hz), arms, always disarms. drive_setup `min_moving_throttle` 0.15.

| Request | Throttle sent | By itself? | Result |
|---|---|---|---|
| 0.08 m/s, 5 s | 0.150 (the floor) | **no** | 0.016 m, wheel speed ~0 (j35_..194837) |
| 0.25 m/s, 5 s | 0.174 | **no** | 0.39 m only because Johnny pushed it (speed crept 0.03 -> 0.17 over 3 s) |
| 0.30 m/s, 3 s | 0.208 | **yes** | wheels turned within 0.2 s, ~0.11-0.19 m/s (avg 0.15), 0.45 m (j35b_..195037) |

Wheels spin freely by hand (Johnny checked; one wheel nut refitted earlier today).
**Breakaway on this grass: between 17.4 % and 20.8 % throttle.** Real speed at the 0.30 request ~0.15 m/s.

## Friday
- The J35 fallback `TRADER_MIN_REQUEST=0.25` is NOT enough (0.174 throttle stalls): use **`TRADER_MIN_REQUEST=0.30`**.
- Alternative (team decision): `min_moving_throttle` 0.15 -> ~0.21 in drive_setup.json; affects every slow move,
  including Event 2 on tiles.
