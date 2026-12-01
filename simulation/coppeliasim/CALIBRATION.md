# Measured vehicle profiles — 2026-12-01

Source of physical values: `johnny/config/robot_geometry.json`, with measurements
and provenance in `docs/SHARED_NOTES.md`. No encoder/gearing or tire-size inference
is used. The CAD wheel diameter remains 108 mm pending confirmation.

`build_scene.py` accepts `--surface grass|pavement`, an optional explicit fallback
`--steering-center-to-lock-s` only while J6 is null, and signed
`--drift-deg-per-5m`. The saved grass scene uses 19 degrees/5 m (a scenario value
inside the measured +/-7..31 envelope) and **0.21 s measured steering travel**
from the shared geometry (J6). The equivalent axle angle slews at 75.43 deg/s;
inner/outer knuckle targets and wheel speeds follow that angle. The drift is a
scenario value. Nav2 parameters render separately with the same surface choice.

Profiles interpolate the measured throttle/speed pairs linearly and symmetrically
in reverse. Acceleration is first-order, with 90% response at 0.5 s in the model.
Coast-down uses a finite-duration power curve fitted to both full-speed stopping
distance and time. Lower-speed coast-down is an interpolation and does **not**
fit every lower-speed J7 sample. No active-braking measurements are available.
Zero/stale commands release throttle; the car continues coasting. Command
transport is 25 Hz; a received zero avoids another internal periodic hold.

Front launch slip is an explicit encoder over-read injection: 7 cm extra counts
over 0.15 s above the 75% threshold. It is not a measured tire/contact friction
model. Rear encoder counts are integrated from physical wheel rotation using
5,783 counts/m, with forward negative as observed on the car. The default wheel
odometry exposes an axle-average slip error. Sensor samples remain at 25 Hz;
LiDAR remains 10 Hz, cameras requested at 30 Hz.

The turning-circle-derived 15.84 degree lock is a virtual axle/bicycle angle.
The old equal-knuckle-angle, equal-wheel-speed model measured about 0.489 m
radius despite the 0.3965 m parameter. The updated model derives inner/outer
angles from the CAD steering pivots and uses ideal per-wheel rolling speeds.
URDF knuckle limits use the derived inner-wheel bound (about 18.54 degrees),
not four falsely measured individual wheel limits. The simulation therefore
approximates the net measured 4WS path; it is not a validated model of the real
locked/differential driveline or servo linkage. Front/rear phase is opposite;
crab is disabled. Effective Newton contact coefficients 1.2/1.0 are simulation
settings selected to track the measured response, not measured grass friction.

The bridge uses elapsed steady wall time and the scene physics timestep, with
bounded catch-up, instead of fixed steps per command timer. Hardware insufficient
to keep up can still cause lag and missed ROS sensor publications; live ROS
pacing must be benchmarked. Native pacing at 0.99x wall time is recorded separately
and is not proof of ROS/Tailscale camera throughput.

`validate_scene.py` checks physical geometry, stable motion, turning enabled,
watchdog/coast stop, scan/camera frames and sensor rates. `calibrate.py` measures
the physical body's speed, acceleration, coast, +/-7/31 degree drift and both
full-lock radii, separately from model outputs. Both use the dedicated stopped
CoppeliaSim server (default port 23010), and do not access hardware. They write
reports under `reports/`. The calibration run temporarily overrides profiles
in memory and restores the original configuration; it does not overwrite the
saved scene. `extract_posts.py` derives opening normals from the actual STL;
all four openings face away from the origin in this supplied model. Competition
rotations and tag/color assignments remain external inputs.

Recorded results and limits are in `reports/calibration.json` and
`reports/native_smoke.json`. ROS Lyrical, MPPI, EKF, heading hold, full 30 Hz ROS
camera delivery and full autonomous games require separate runtime reports. J6
is measured with wheels in the air; loaded steering may differ. FW9's stationary NDOF H noise does not establish gyro-only noise;
FW10 requires the unavailable MATLAB toolchain and Johnny's physical tests.

Runtime update: the saved scene now uses 20 ms simulation callbacks and the same
5 ms Newton dynamics substeps. The CAD model's hidden 10 ms startup override is
replaced by lua/physics.lua, which reads simulationOnly.simulationTimeStep.
Measured J6 remains 0.21 s (callback quantization up to 20 ms). The 7 cm launch
fault integrates only the actual overlap with its 0.15 s injection window.
At this interval the 39-check native calibration and 18-check smoke test pass.
Full ROS/Nav2 probe: 0.994x real time, wheel/IMU 25 Hz, LiDAR 10 Hz and both
640x360 bgr8 camera topics 29.99 Hz (reports/live_probe.json). This passes timing;
it does not yet establish successful MPPI goals, EKF or autonomous games.

Direction regression fixed: the Lua sim.setJointTargetForce API defaults to a
SIGNED force, whose positive sign overrode negative wheel velocity targets.
The wheel call now uses signedValue=false: force is a magnitude cap. Earlier
magnitude-only reverse calibration results did not prove reverse direction and
are superseded by the current 55-check report. Every speed run now verifies
signed physical displacement/body speed and signed wheel feedback. Reverse
full speed measures -1.6634 m/s pavement and -1.5001 m/s grass; both coast fits,
turning radii, timing, drift and exact 7 cm slip checks still pass.
