# trader2d: Event 4 Trading Post 2D simulator

The **real** `robot_navigation.trader.TradingPost` runs a full heat (four posts, then exit) on a field with cinder
blocks. There's no ROS and no CoppeliaSim: a heat takes ~6 s, so Trader changes can be tried over many seeds
before a CoppeliaSim run. It reuses match2d's car and Nav2 stand-in (`simulation/match2d/match2d.py`).

Needs Python 3.10+ and `pytest` (plus `pyyaml`, `pillow` for the robot_navigation suite).

```
python simulation/trader2d/trader2d.py --seed 0 -v                 # one heat: state log + summary
python simulation/trader2d/trader2d.py --seeds 20                  # proposed blocks, 20 start draws
python simulation/trader2d/trader2d.py --seeds 60 --blocks loop    # random stress layout (see below)
python simulation/trader2d/trader2d.py --seeds 60 --blocks loop --blind   # Trader not told about the blocks
python simulation/trader2d/trader2d.py --start 14,0,3.1416 -v      # a chosen base (organizers have not set one)
python simulation/trader2d/trader2d.py --seeds 20 --traffic       # + two scripted dumb traders (below)
python -m pytest -q simulation/trader2d
```

## What is real and what is a stand-in

| Part | In this sim |
|---|---|
| Trader state machine | real `TradingPost`, built as `event_node.py` builds it (departure policy, order re-planned from the start pose); its direct commands (DOCK, UNDOCK, DEPART_*) drive the car |
| Tags | real `simulation_fixtures.oracle_tags` (same oracle as the CoppeliaSim runs), gated by a front LiDAR ray |
| Nav2 (DockApproach / GridBased + MPPI) | `TraderFollower` = match2d `GoalFollower` (Dubins + via points, pure pursuit) with a collision-checked back-off like Nav2's BackUp. Knows every post and block, as the costmap would |
| Car | kinematic, Nav2 footprint 0.341 x 0.280 m, grass cap 1.51 m/s, curvature limited to the 0.3965 m radius |
| Referee | trade = beep with two wheels in the pocket for the whole 0.5 s; finish = one wheel over the boundary in EXIT; contacts counted, not resolved |
| Blocks | `--blocks proposal` = `config/event4_blocks.json` (RULES_CHANGES.md proposal, 29.5 ft on each centerline); `none`; `loop` = random stress layout |

**Contacts are split into two kinds.** *Own* contacts happen while the Trader drives the car itself (docking, undocking, the
departure turn and pull). The sim can judge those, and they count in `passed`. *Routed* contacts happen on Nav2 legs,
where the stand-in planner drives. It cuts corners near clutter, which real MPPI with 0.45 m inflation should not, so
those count only in `clean` and must be judged in CoppeliaSim.
Raising the stand-in's clearance to Nav2's 0.45 m made it worse: it falls back to a colliding path when no
Dubins + via route fits.

Known optimism: no MPPI shunting near staging (the S1 post_4 problem does not show here), so route-reverse numbers
are optimistic. Perfect localization and tags.

## The `loop` stress layout

It is not a rule. Four blocks go at random in the band the post-to-post loop drives through (0–3 m outside the inner
square), each ≥ 1.2 m from every opening and ≥ 0.75 m from each post's docking lane (opening to 1 m past staging).
A block in the docking lane makes the post undockable, which is a blocked-post question for the organizers.
The 2 m prestage waypoint is not protected. The layout tests the Trader's own manoeuvres near blocks. The proposal
layout never comes close: its tightest gap is 0.58 m.

## Results (2026-12-07)

| Trader | Layout | Seeds | passed (Trader gates) | clean | Own contacts |
|---|---|---|---|---|---|
| before (sim/trader 52f848c) | proposal | 0–19 | 20/20 | 20/20 | 0 |
| before | loop | 0–59 | 57/60 | 53/60 | 3 runs (DEPART_PULL / DEPART_ALIGN into a block) |
| after (known blocks) | none / proposal | 0–19 | 20/20 / 20/20 | 20/20 / 20/20 | 0, same times (257.2 s median) |
| after | loop | 0–59 | 60/60 | 56/60 | 0 |
| before | loop (held out) | 100–199 | 99/100 | 89/100 | 1 run |
| after | loop (held out) | 100–199 | 100/100 | 94/100 | 0 |

The old Trader's failures on `loop` were all its own: the departure quarter-turn picks its direction only from where
the next post lies, and its pull or align arc swept into a block beside the post. Prestage waypoints placed next to a
block caused more routed contacts.

## Traffic: other robots doing the same challenge (2026-12-08)

`--traffic` adds the two scripted "dumb" traders from `simulation/coppeliasim/runtime/trader_traffic.py`. Heat 2
has three robots. Each one runs its own four-post heat on a fixed timetable and never reacts to anyone.
- The **rival** follows our post order, a bit faster, so it is usually docked where we arrive.
- The **counter** runs our order reversed, so it meets us head-on.

Their bases are an assumption: 1.5 m from the centre toward their first post. The organizers have not set bases.
The same keyframes drive the moving boxes in CoppeliaSim.

Contacts with them are split by who closes the gap:
- **struck**: they drive into us. Against robots that never look, this is unavoidable. It is reported, not failed.
- **own** or **routed**: we closed the gap.

After a strike the boxes overlap; there is no physics here. Our next move then often logs 1–2 "own" steps.

| Trader | Seeds | pass | clean | runs with own contact |
|---|---|---|---|---|
| 1aa4b4a (immediate REORDER) | 0–19 | 0/20 | – | most (docks at the rival's next post) |
| wait ≤ 25 s beside the lane, yield, destination-behind fix (scratch 2fb7a9f) | 0–19 / 100–199 | 18/20 / 79/100 | – / 64/100 | 2 / 17 |
| + step off the run-in (forward arc), 1 s resume hysteresis (this commit) | 0–19 / 100–199 | 19/20 / 77/100 | 16/20 / 61/100 | 1 / 23 |

The step-aside is **not a measured improvement** in 2D: 77 against 79 on the held-out seeds is within noise.
It was made for a native case where waiting on another robot's run-in led to Nav2 reversing. See
`docs/TRADER_ROADMAP.md` K2. Without `--traffic` every result above is unchanged (proposal 20/20 in 257.2 s,
loop 60/60).
