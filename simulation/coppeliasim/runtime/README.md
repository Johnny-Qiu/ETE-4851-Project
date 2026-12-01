# Separate Lyrical runtime (sim/dev)

The new distro is `AGV-Lyrical`, Ubuntu 26.04.1/resolute amd64, installed at
`C:/Users/johnn/AppData/Local/AGVSimulation/WSL/AGV-Lyrical`. `AGV-Nav2` is the
protected Jazzy fallback: do not launch setup scripts against it, convert it,
change its packages/configuration or use global WSL shutdown/default changes.
Every setup/build script checks the new distro name. No script contacts the Pi.

## Verified environment — 2026-12-01

AGV-Lyrical runs under WSL2 with Ubuntu 26.04.1, ROS Lyrical, Python 3.14.4,
and Nav2 1.5.2. `dpkg --audit` is clean. `build.sh` passes colcon for both Codex
packages, the installed-plugin/parameter audit, and a 20 s inactive bringup
(all five nodes UNCONFIGURED, no velocity publishers). AGV-Nav2 remains stopped
and untouched. Source `/opt/agv-lyrical/environment.bash` and
`/opt/agv-lyrical/install/setup.bash` before runtime commands.

`reports/lyrical_versions.json` records installed versions. Bringup and MPPI
upstream versions and build dates match the posted Pi J0 summary; exact arm64
Debian timestamp suffixes were not supplied. No Pi connection was attempted.
Windows CoppeliaSim uses port 23010; under WSL2 pass its default-gateway address
as `--sim-host` (currently 172.25.0.1). No firewall changes were made.

The prior session's live probe achieved only 0.65 real-time factor and 12.5 Hz
feedback/cameras: lifecycle activation alone does not pass timing acceptance.
The current next step is to correct bridge throughput, then benchmark MPPI.

## Prepared live tests (not run yet)

`acceptance.py` launches the simulation bridge, robot state publisher and full
Nav2 lifecycle stack, then measures probe/straight/circle/coast/obstacle/dock
cases. It requires `--output`, supports `--surface`, `--camera-hz`, `--drift` and
an explicit `--tuning-file`. It records JSON and child logs and stops only its
own child process groups. It uses **truth localization**, not an EKF. The code
must be exercised and corrected against the real runtime before claiming live
acceptance. The collision/clearance and sampling measurements also need review
with the first live traces.

The two candidate JSON files are unbenchmarked alternatives; they are not a
tuned production configuration. Geometry/radius/crab/speed overrides are rejected
by the tuning loader, and model_dt must match the 25 Hz controller period.
Critic/acceleration/costmap/tolerance names target the reviewed 1.5.2 declarations.
Steering time comes from robot_geometry.json: J6 is measured at 0.21 s. Bridge IMU mode is `gyro_only` by default,
with optional `relative` or `disabled`; none asserts that FW9 H is gyro-only.

Next: establish 30 Hz camera/25 Hz feedback/real-time pacing; compare candidates
on both surfaces with collision and accuracy criteria; select and rerun the
best configuration; then complete Event 3/4 integration with explicit simulation
perception fixtures and label any unvalidated real sensor behavior. No live MPPI,
EKF, autonomous game or hardware result is implied by the offline tests.
