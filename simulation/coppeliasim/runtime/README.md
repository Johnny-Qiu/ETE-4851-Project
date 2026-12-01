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
Windows CoppeliaSim uses port 23010; under WSL2 pass the desktop LAN address
as `--sim-host` (currently 192.168.86.53). The WSL gateway timed out. No firewall changes were made.

The prior session's live probe achieved only 0.65 real-time factor and 12.5 Hz
feedback/cameras: lifecycle activation alone does not pass timing acceptance.
The current next step is to correct bridge throughput, then benchmark MPPI.

## Live tests and current limit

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

The queued bridge retains all sensor samples during catch-up. A dedicated I/O
thread overlaps stepping with ROS publishing; bounded queue overflow fails the
node. Cameras cross ZMQ as JPEG (lossy, requested quality 90, similar to the real
MJPEG input), then decode to upright 640x360 bgr8. Pixel-identical transport is
not claimed. The sensor rates are now 25/25/10/30/30 Hz, but the best full-stack
probe at 10 ms stepping only reached 0.912x real time, below the required 0.95x.
`reports/live_timing_history.json` records failed trials; early success flags
predate timing gates and do not mean timing passed. The harness now requires
rates and real-time pacing before success. MPPI tuning remains In progress.

Native LiDAR debug drawings are disabled only during ROS runs. Shorter RPC
polling changes server scheduling, not sensor/physics time. Clean SIGINT waits
for the ZMQ request before stopping the simulation. Next: benchmark a 20 ms
simulation callback interval while preserving the dynamics substeps and all
sensor rates, then execute navigation cases. No hardware or Pi access.
## Timing acceptance passed — 2026-12-01

`reports/live_probe.json`: 0.99396x real time (overall 0.99954x), 25 Hz
wheel/IMU, 10 Hz LiDAR and 29.99 Hz on both cameras. Actual readback: 20 ms
simulation callbacks, unchanged 5 ms Newton dynamics integration. The inherited
CAD setup script had silently forced callbacks back to 10 ms; lua/physics.lua
now makes that setting explicit. Physical profiles/radius and native smoke
were rerun and pass at 20 ms. The prior 10 ms failures remain as history.
`acceptance.py` defaults to 20 ms, records applied values and rejects a hidden
reset. Navigation cases now also report final position/yaw, 95th percentile
path error and controller deadline warnings; goal success requires <0.12 m/rad
as needed by the game staging transitions. Next: benchmark controller candidates.

## Clock delivery across WSL2

The first repeated fast goal exposed 160 ms command gaps despite good average
pacing. A single-step clock in the I/O worker eliminated the missed-loop warnings
and reached 2.4 cm error, but per-step WSL round trips limited speed to 0.85x.
Use a local native pacer beside CoppeliaSim to avoid that latency:

Windows (repository root, native Python + requirements.txt):
`python simulation/coppeliasim/runtime/native_pacer.py --port 23010`

WSL: add `--native-pacer` to acceptance.py or benchmark.py, or
`native_pacer:=true` to sim.launch.py. The Windows process opens no additional
listener. It waits for an explicit fresh request in the dedicated scene,
checks its geometry fingerprint, and never restarts an expired/handled run.
Its negative guard tests are in check_native_pacer.py. Stop it with Ctrl+C when
idle. AGV-Nav2 and the Pi are not involved.

The first native-paced straight passed at 1.016x real time, 1.495 m/s peak,
6.1 cm error and zero collision steps. Command wall-gap p95 65 ms; camera p95
44 ms; wheel/IMU p95 67 ms; LiDAR p95 112 ms. Acceptance now requires arrival-gap
bounds as well as stamped rates and real-time factor. The prior fast_track
repeat is retained as a failure in reports/mppi_track_matrix.json; it must not
be treated as a selected tuning. The both-surface matrix must be rerun with
`--native-pacer` and repeated before selection.
