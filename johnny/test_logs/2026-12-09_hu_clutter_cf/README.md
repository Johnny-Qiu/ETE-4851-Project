# hu_clutter_cf: Hunter, CoppeliaSim, clutter filter on vs off (2026-12-09)

`laptop_1209_hu_cf.txt` = filter ON (12 runs, seeds 1-6 x 17/30 cm, simq 1209-221217); `laptop_1209_hu_cf_off.txt` = filter OFF
on seeds 1-3 x 17/30 cm (simq 1209-224621, same tracker params, `clutter_filter:=false`). Each file: per-run result, then
track_report.py output (tracker coverage of the scripted Evader: first track, tracked fraction, longest gaps with the
opponent's distance to the nearest block).
Seeds 1 and 3: ON = hunter_wins_rule_evader_moved_in_stationary_minute at 25-26 s in 3 of 4 runs (seed 1 opp30 a hit);
OFF = hit at ~92 s (seed 1 opp17, seed 1 opp30, seed 3 opp17) and evader_wins_extracted (seed 3 opp30).
Gaps: the first long track gap starts at 16-18 s with the Evader 7.5-8.6 m from the nearest block, i.e. NOT beside a block.
