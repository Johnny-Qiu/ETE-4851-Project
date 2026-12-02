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

After the accepted beep: reverse straight at0.08m/s to the cutoff; command zero
and wait at measured rest; turn forward at0.08m/s/source radius toward the next
staging/exit direction; zero near90degrees and wait stopped before handing back
to Nav2. Both stopped holds include measured J6=0.21s plus two feedback periods,
so steering can centre. Event runner refreshes explicit4ws mode at25Hz.
No spin, crab, new hardware channel or arming behavior is introduced.

The independent truth audit waits for the physical quarter-turn and stopped
feedback, then5cm continuous forward travel after handoff. It includes coast,
curved reverse and initial Nav2 reversal. Total reverse until the next trade/end
and additional route reverse are also reported. An initial0.30m additional-route
strategy target is checked separately; full-match evidence will determine if
that target needs adjustment. No long reversal is hidden by the forward turn.

## Evidence

- Source-derived support bound regression and controlled reverse/stop/turn/stop
  transitions pass. Legacy short-undock fixtures remain explicit fixtures only.
-12/12 native quarter-turn cases PASS at0.80m: both turn directions, +/-31deg/5m
  drift, dock yaw errors-0.12/0/+0.12rad, minimum0.03m nose gap, sourceJ6.21s.
  reports/post_departure_retuned_probe.json. Initial reverse poses are propagated
  analytically then teleported for this diagnostic; actual reverse is tested in
  the forthcoming complete ROS match. No global infeasibility claim.
- Whole-trace regression rejects a further0.06m Nav2 reverse after the controlled
  quarter turn even when earlier forward motion exceeds5cm; late route reverse
  remains visible separately. Full controlled ROS match is next.

Reproduce native diagnostic with the dedicated simulator stopped/pacer idle:

```powershell
& 'C:/Users/johnn/.codex/tools/agv-python/python.exe' simulation/coppeliasim/runtime/probe_post_departure.py --output simulation/coppeliasim/reports/post_departure_retuned_probe.json --reverse-offsets .8 --drifts -31 31 --yaw-errors -.12 0 .12 --dock-nose-gap .03
```

Then source AGV-Lyrical and its install, start native_pacer.py on23010, and run:

```bash
python3 simulation/coppeliasim/runtime/event_match.py --sim-host 192.168.86.53 \
  --scenario simulation/coppeliasim/runtime/event_trader.json \
  --output /opt/agv-lyrical/runs/event_trader_controlled_NEW \
  --tuning-file ros2_ws/src/robot_navigation/config/mppi_tuned.json
```

Use fresh output after source changes; one renderer/live acceptance at a time.
Truth localization and LiDAR-gated oracle tags isolate control/strategy. Real
tags, field localization and hardware transfer remain separate validation.

The actual real-car DriveModel currently floors throttle at15%: a0.08m/s
request maps to15%, whose table interpolation predicts0.216m/s grass or0.234m/s
pavement. These are model calculations, not low-duty measurements. Native
simulation realizes the requested0.08m/s; real minimum-duty speed/feedback
control must be confirmed before transfer. Claude follow-up is on TASKS.md.
