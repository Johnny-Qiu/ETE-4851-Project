# Single measured steering source

Branch sim/dev, updated 2026-12-01. `johnny/config/robot_geometry.json` is the
only physical geometry source. `steering_lock_angle_deg` is the measured
turning-circle-equivalent opposite-phase axle angle: 15.84 degrees.

The centre radius is derived as L/(2*tan(lock)) = 0.3965097842 m and feeds both
MPPI Ackermann and Smac Hybrid. Crab is disabled. A null lock still closes the
Nav2 gate and generates zero-range inspection joints. Invalid angles fail.

The ideal rolling model converts the equivalent angle into inner/outer wheel
angles at the CAD steering pivots; URDF joint bounds use the derived inner-wheel
angle (~18.54 degrees), rather than claiming four measured wheel angles. Ideal
per-wheel rolling speeds approximate the measured net turn, not the real axle
mechanism. Native measured radii are approximately 0.402 m in both directions.

J6 remains null. The saved scene explicitly uses a provisional 0.3 s
centre-to-lock setting. See simulation/coppeliasim/CALIBRATION.md and EVENTS.md
for assumptions, acceptance reports and the pending Lyrical/MPPI runtime work.

The Pi smoke test always leaves controller/planner UNCONFIGURED; a measured
lock does not activate navigation or send commands. Canonical JSON fingerprints
avoid false stale-scene failures caused by Windows/Linux newline differences.
