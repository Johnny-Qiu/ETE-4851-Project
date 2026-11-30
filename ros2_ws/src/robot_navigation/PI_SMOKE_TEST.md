# Pi smoke test (Lyrical / Nav2 1.5.2)

From the cloned repository on the Pi, run:

```bash
bash scripts/pi_smoke_test.sh
```

Expected target: Ubuntu 26.04 resolute arm64; ROS 2 Lyrical at /opt/ros/lyrical;
nav2_bringup and nav2_mppi_controller 1.5.2 (confirmed by the user).
The script prints dpkg and active ROS package versions, builds only robot_description
and robot_navigation, audits every parameter leaf in robot_navigation/config/*.yaml,
then starts map/controller/planner/behavior/BT servers headlessly for approximately 20 seconds.

PASS/FAIL and individual log paths are printed. Default output is an ignored,
timestamped ros2_ws/log/pi_smoke_* directory. Set AGV_SMOKE_LOG_DIR to override.
The build has a ten-minute bound, the runtime check a forty-second outer bound,
and cleanup stops only the child process group created by the checker. No sudo,
dependency installation, serial/CAN/USB access, hardware bringup, goals, velocity
messages, parameter writes to existing nodes, or physical robot commands are used.

The headless check deliberately leaves all five Nav2 nodes UNCONFIGURED. It uses
a private loopback ROS domain, a unique namespace, private remapped topics, and a
temporary free map, with simulated time disabled because no simulator is running.
There is no lifecycle manager and no activation transition. Thus it does not
bypass the unmeasured steering gate or exercise MPPI computation.

The audit uses the reviewed subset of declarations at the upstream **1.5.2 tag**
(links in nav2_schema_152.py), strict YAML types, duplicate-key detection, and the
installed packages' plugin XML exports. It fails unknown parameter names/types,
unknown plugin IDs and mismatched installed Nav2 versions. Adding a new supported
parameter requires reviewing its 1.5.2 declaration and extending the schema.
Placeholder names and intended types are checked, but unknown physical values
are not filled. Source-schema acceptance is not proof of plugin behavior or tuning.
Runtime declaration readback is saved separately; parameters not declared before
configuration are explicitly DEFERRED, never treated as successful runtime tests.
No complete machine-readable schema is exported for every Nav2 plugin.

Local development tests:
```bash
PYTHONPATH=ros2_ws/src/robot_navigation:ros2_ws/src/robot_description \
  python3 -m unittest discover -s ros2_ws/src/robot_navigation/test -p test_pi_smoke.py -v
bash -n scripts/pi_smoke_test.sh
```

The script has not been run on the Pi by Codex. Its offline checker regressions
and shell syntax were tested locally. A full PASS still means startup and
configuration checks, not autonomous-driving, physical timing, or DDS acceptance.
The installed default NavigateToPose replanning/recovery XML is also checked for a 1 Hz planning branch. Production uses that tree; the inactive smoke run does not execute navigation or recoveries.
