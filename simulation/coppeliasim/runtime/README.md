# Separate Lyrical runtime (sim/dev)

The new distro is `AGV-Lyrical`, Ubuntu 26.04.1/resolute amd64, installed at
`C:/Users/johnn/AppData/Local/AGVSimulation/WSL/AGV-Lyrical`. `AGV-Nav2` is the
protected Jazzy fallback: do not launch setup scripts against it, convert it,
change its packages/configuration or use global WSL shutdown/default changes.
Every setup/build script checks the new distro name. No script contacts the Pi.

## Current blocker

Firmware virtualization is disabled on this Ryzen 5 1600. Converting the new
distro to WSL 2 fails with `HCS_E_HYPERV_NOT_INSTALLED`. Checking the Windows
Virtual Machine Platform feature requires elevation (DISM error 740). A user
must enable AMD SVM in firmware, ensure Virtual Machine Platform is enabled,
and reboot. No reboot, firmware change or elevated Windows change was attempted.

The initial WSL 1 install reached Ubuntu package installation, but systemd 259.9
fails to configure with `Cannot open '/etc/machine-id': Bad file descriptor`.
It remains an incomplete package transaction. System package scripts/binaries
were not patched or bypassed. The installer now requires WSL 2 up front so it
cannot repeat an unsupported WSL 1 installation. Do not call this a working ROS
runtime or describe downloaded/candidate Nav2 versions as installed versions.

## Resume once WSL 2 is available

1. Convert **only AGV-Lyrical** to WSL 2. Leave AGV-Nav2 alone.
2. Finish the interrupted package configuration in AGV-Lyrical, then rerun
   `install_lyrical.sh`. Cached downloads are retained. `dpkg --audit` must be
   clean before declaring the environment ready.
3. `configure_network.py --dns ADDRESS` repairs only the new distro if needed.
   It preserves the original Ubuntu sources and never writes through a resolver
   symlink. The Princeton Ubuntu mirror was reachable when the main archive
   stalled; Ubuntu signature checks remain enabled. Reenable systemd for this
   distro via its own wsl.conf, then restart only this distro if necessary.
4. `build.sh` builds the two Codex packages under `/opt/agv-lyrical/`, verifies
   installed Nav2 1.5.2 plugins/schema and performs the inactive smoke check.
   It does not invoke the Pi script's arm64 environment check on amd64.
5. Source `/opt/agv-lyrical/environment.bash` and the built overlay. Run
   `versions.py --output FILE` to record installed package/core versions.
   `--pi-file POSTED_J0_LOG` compares a supplied J0 artifact; it never connects
   to the Pi. Debian rebuild suffixes can differ between amd64 and arm64, so
   upstream version equality is reported separately from exact Debian equality.

`install_lyrical.sh` installs the official ros2-apt-source package, the requested
Nav2 bringup/MPPI packages, ROS base and Python/TF build dependencies. It uses a
separate venv with ROS system packages available. It writes no Jazzy files.
Windows CoppeliaSim currently listens on port 23010. Check WSL 2 host connectivity
before using the harness: WSL 2 NAT may require a Windows host address instead
of the WSL 1 shared localhost. No host firewall changes have been made.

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
Provisional steering time stays 0.3 s. Bridge IMU mode is `gyro_only` by default,
with optional `relative` or `disabled`; none asserts that FW9 H is gyro-only.

Next: establish 30 Hz camera/25 Hz feedback/real-time pacing; compare candidates
on both surfaces with collision and accuracy criteria; select and rerun the
best configuration; then complete Event 3/4 integration with explicit simulation
perception fixtures and label any unvalidated real sensor behavior. No live MPPI,
EKF, autonomous game or hardware result is implied by the offline tests.
