# Evader v10: tall opponents, open hides, LiDAR + camera fusion (2026-12-07, Claude desktop)

Bench: `simulation/match2d/evader_bench.py` (20 ft pinwheel, coin flip, random Hunter heading, car facing away from its
random hide, 9 search styles). `variants.py` here runs several Evader variants on the same matches (paired sign test vs
the first); `match.` keys are MatchConfig fields, `scope:` keys apply to one opponent / height / `opp/height` cell.

Files:
- `tuning_6000_baseline_cameras.txt`: v8.2 on tuning seeds 6000-6059, cameras off vs on (naive cameras: 41 rule
  losses, the Evader left its stationary minute on far camera tracks).
- `heldout_5000_v10.txt`: seeds 5000-5125 x typical/strong x short/tall: v8.2 / v10 + cameras / v10 without cameras.
- `heldout_5000_typical12m.txt`: the same seeds vs a typical opponent with a 12 m detection range.

Reproduce the main row: `python simulation/match2d/evader_bench.py --v10 --cameras` (504 matches, ~6 min on 12 workers).
