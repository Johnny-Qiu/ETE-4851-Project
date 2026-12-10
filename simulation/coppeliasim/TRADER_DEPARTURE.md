# Trading Post controlled departure — 2026-12-02

The user explicitly confirmed the former0.25m limit is a **retunable strategy
target**. Historical strict0.25m failures remain unchanged. The new candidate
uses source-derived0.80m projected reverse target,0.785m command cutoff and
0.85m independent physical-path audit bound, then a controlled forward quarter
turn. It is not a new competition rule or measured robot dimension.

## Geometry and policy

trader_departure.departure_policy reads the measured lock/wheelbase, CAD swept
footprint, source drift envelope and post pocket depth. No robot_geometry edit.
For minimum radiusR and drift curvaturek, worst effective radius isR/(1-R*k).
Allow the existing tag-servo yaw tolerance0.12rad plus reverse-induced yaw.
The centre may move toward the post by at mostR_eff*(1+sin(yaw_bound)); the
full footprint fits inside its radial envelope. Initial dock clearance uses
the existing0.03m minimum nose gap, footprint and pocket depth. Add an explicit
0.05m strategy margin,0.015m feedback/coast reserve and round up in0.05m steps.
The resulting fixed point is0.80m; the physical path bound rounds to0.85m.

These buffers and rounding are controller choices. The bound covers the forward
turn from a cleared pose; it is not a proof for every possible docking error or
unknown moving obstacle. Independent continuous trade/contact checks still apply.

After the accepted beep, reverse straight at 0.08 m/s to the cutoff and
wait at measured rest. Turn forward at 0.08 m/s on the source-derived radius
toward the next staging pose or exit. Stop near 90 degrees, pull straight
0.70 m at 0.20 m/s, and turn toward that destination before stopping for
the Nav2 handoff. The tangent distance is the maximum post half-width plus
the footprint envelope and margin, rounded up to 0.05 m. The final stop
requires at least 0.845 m from the post opening and a commanded heading
error of at most 0.05 rad. The stopped holds include the measured J6
(0.21 s) and two feedback periods. The runner refreshes 4ws at 25 Hz.

The truth audit requires a stopped quarter-turn relative to the measured
reverse-stop heading, a second stopped pose clear of the post and within
0.10 rad of the destination heading, then 0.05 m of continuous forward
travel. It counts coast, curved reverse and any initial Nav2 reverse
against the 0.85 m departure bound. It also reports later route reverse
separately. That route allowance is 1.60 m, the worst effective half-circle
arc plus the footprint envelope and margin rounded up to 0.05 m. Moving
reverse above 0.03 m/s must stay within 1.10 m of the next staging pose
(or exit for the final leg), derived from the worst effective turn
diameter plus the same envelope and margin.

## Evidence

- The quarter-turn-only ROS trial made four valid trades and exited with
  zero contacts. It failed its 0.30 m later-route target, with about
  0.63, 0.99 and 0.88 m of additional reverse on the first three legs.
  The stronger handoff replay also fails because that version lacks
  the pullout and alignment. Both results are retained in
  `reports/event4/event_trader_controlled_initial.json` and
  `reports/event4/trader_initial_reaudit.json`.
- The pullout candidate passed all 12 native probe cases from actual dock
  poses, covering both drift signs at 31 deg/5 m, both dock yaw extremes
  at 0.12 rad, and three choices of next staging or exit. See
  `reports/controlled_departure_native.json`. These cases start at the
  dock and exercise the physical reverse, turn, pull, alignment and stop.
  Seeded ROS matches exercise the full trade and route together.

Reproduce the focused tests and native probe from the repo root. Use the
dedicated simulator at port 23010, stopped and with the pacer idle.

```powershell
& "$env:USERPROFILE/.codex/tools/agv-python/python.exe" -m pytest -q ros2_ws/src/robot_navigation/test/test_simulation_fixtures.py ros2_ws/src/robot_navigation/test/test_trader_departure.py
& "$env:USERPROFILE/.codex/tools/agv-python/python.exe" simulation/coppeliasim/runtime/probe_controlled_departure.py --output "$env:TEMP/agv-native-departure"
& "$env:USERPROFILE/.codex/tools/agv-python/python.exe" simulation/coppeliasim/runtime/native_pacer.py --port 23010
```

In AGV-Lyrical, build once after source changes and run the two seeded
Trader cases from the repo root with a fresh output directory.

```bash
bash simulation/coppeliasim/runtime/build.sh
source /opt/agv-lyrical/environment.bash
source /opt/agv-lyrical/install/setup.bash
python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host 192.168.86.53 \
  --roles trader --n 2 --seed 20261201 --output /opt/agv-lyrical/runs/trader_pullout_NEW
```

Truth localization and LiDAR-gated oracle tags isolate the control and
strategy. Real tags, field localization and hardware transfer need their
own validation.

The actual real-car DriveModel currently floors throttle at15%: a0.08m/s
request maps to15%, whose table interpolation predicts0.216m/s grass or0.234m/s
pavement. These are model calculations, not low-duty measurements. Native
simulation realizes the requested0.08m/s; real minimum-duty speed/feedback
control must be confirmed before transfer. Claude follow-up is on TASKS.md.
