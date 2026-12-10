# E4N crab plant: same-phase 4WS on the CoppeliaSim base (TASKS James FOURTH, prep) — PASS

FOURTH needs the sim car to do what base_node `allow_crab` does (e213684/a7eeceb). Before this, the sim plant
(`lua/base.lua`) stopped on any /cmd_vel linear.y ('crab disabled'). Commits 84543a4 + 8e2dbc1 (branch james/e4n-crab,
merged into james/trader-sim):
- base.lua: with `cmd.crab` in 4ws, vy != 0 sets the axle targets as `DriveModel.axle_angles`
  (tan front = vy/v + k L/2, tan rear = vy/v - k L/2, each clamped to the 15.84 deg lock). The existing per-wheel
  kinematics (beta = mean of the axle tangents) do the rest. Without crab, vy is still rejected.
- bridge: param `allow_crab` (default false). With it, linear.y goes to the plant with `crab=true`; without it, vy is
  dropped, as base_node does. `sim.launch allow_crab:=`, `event_match --allow-crab`, `trader_traffic --allow-crab`.
- The calibrated scene carries an older base.lua, so `--allow-crab` loads lua/base.lua from the checkout run-only.
  Use `--inject-base-lua` on the crab-off arm of a paired test so both arms use the same plant.

`check_crab.py` (native, grass profile, no drift, v 0.6 m/s, 4 s) on James's desktop CoppeliaSim:

| Command | Forward | Lateral | Ratio (expected vy/v = 0.25) | Heading change | Wheels |
|---|---|---|---|---|---|
| crab, vy +0.15 | 1.457 m | +0.364 m | **0.250** | -0.01 deg | all four 14.04 deg |
| crab, vy -0.15 | 1.458 m | -0.364 m | **-0.250** | +0.01 deg | all four -14.04 deg |
| no crab, vy +0.15 | 0 | 0 | rejected, 'crab disabled' | 0 | centred |

Waiting for fuzzy-dahl's `pass_planner.py` trader2d bench before the paired E4N traffic fri_pass on/off runs.
