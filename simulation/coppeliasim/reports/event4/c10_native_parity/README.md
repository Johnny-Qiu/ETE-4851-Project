# C10 Event 4 native harness parity

The saved baseline in `/opt/agv-lyrical/runs/event4_e4n_smoke/` used the simple controller and the original simulated base. The Event 4 `legs.py` helper showed four DOCK legs totaling 50.6–50.8 s per heat, four UNDOCK legs totaling 41.5–41.6 s, and four DEPART_TURN legs totaling 34.1–34.3 s. The `dock.py` helper identified the trace fields. The per-leg medians below use the measured truth-odometry samples and the actual command stream, with the state windows aligned to `referee_start_s`.

| Stage | Typical request | Range of measured per-leg medians |
|---|---:|---:|
| DOCK | +0.080 m/s | +0.0781 to +0.0794 m/s |
| UNDOCK | −0.080 m/s | −0.0789 to −0.0774 m/s |
| DEPART_TURN | +0.080 m/s | +0.0780 to +0.0816 m/s |

The grass drive calibration and 15% minimum throttle give 0.216 m/s. J35 remains the physical grass check. The harness options are independent and default off. Set `E4N_THROTTLE_FLOOR=1` for the signed grass floor and `E4N_SAFETY_REFLEX=1` for the hardware `SafetyReflex`, with the grass stopping table and 0.10 m/s crawl permission. The reflex sees the requested speed before the throttle model, so a DOCK request of 0.08 m/s can qualify for creep. The bridge gets the remapped, filtered commands only when an option is enabled.

## Smoke method

Seeds 01 and 02 of the Trader draw at seed 20261201, paired with both options off and on. The traffic heats include `trader_traffic.py`'s rival, counter, and proposed block layout. The harness retains truth localization and oracle tags gated by LiDAR. The scripted traders follow fixed timetables. The existing match referee stops scoring a run on contact, exit, out of bounds, or the scenario timeout. The harness also retains its existing `blocked_for=0` simulation input.

`summarize.py` reads each pair of `result.json` and `trace.json` files. Heat time ends at the first DONE state or at the match monitor's terminal timestamp. For each state, stationary time sums truth-odometry intervals with `abs(v) < 0.03 m/s` and `abs(w) < 0.05 rad/s`. Reflex-stop time counts active forward requests rejected below the drive model's motion threshold. Sample gaps contribute at most 0.1 s per sample. Contact counts are physics steps with contact as recorded by the native harness.

## No traffic

| Draw | Both options off | Both options on | Time saved |
|---|---:|---:|---:|
| 01 | 274.46 s | 184.00 s | 90.46 s |
| 02 | 271.66 s | 181.22 s | 90.44 s |

All four heats completed four valid trades and exited with zero contact steps. Both enabled heats passed the simulator timing, delivery, and departure checks. Baseline draw 01 missed the timing gate at 0.844× real time and passed delivery. The durations in the table use the simulation clock. Both enabled heats still exceeded 180 s.

Across the four posts per heat, DOCK fell from 50.6–51.1 s to 19.8–19.9 s, UNDOCK from 41.5–41.6 s to 16.2 s, and DEPART_TURN from 34.2–34.5 s to 13.3–13.4 s. These three states account for approximately 77 of the 90 s saved. Enabled DOCK requests stayed at 0.080 m/s and the harness applied 0.216 m/s. The reflex did not limit either no-traffic heat.

## Scripted traffic

| Draw | Both options | Heat time | Trades | Contact steps | Stationary by state |
|---|---|---:|---:|---:|---|
| 01 | Off | 34.70 s | 0 | 38 | GO_TO_POST 0.30 s, WAIT_POST 17.78 s, YIELD 1.24 s |
| 02 | Off | 9.64 s | 0 | 4 | GO_TO_POST 0.20 s |
| 01 | On | 34.70 s | 0 | 31 | GO_TO_POST 0.30 s, WAIT_POST 17.72 s, YIELD 1.18 s |
| 02 | On | 33.64 s | 0 | 37 | GO_TO_POST 0.68 s, WAIT_POST 17.76 s, YIELD 1.36 s |

All four heats ended on contact before completing a trade or exiting. With both options enabled, draw 02 reached WAIT_POST and YIELD instead of ending on its initial GO_TO_POST. The reflex limited that initial approach for 3.90 s and commanded a stop for 0.54 s. Draw 01 had 0.04 s of reflex limiting and no reflex stop. Both enabled heats reached YIELD with a median applied forward command of 0.00 m/s over the final 0.4 s. Native telemetry recorded contact steps without identifying the contacting body in these heats. All four traffic heats passed the simulator timing and delivery gates.

## Evidence

All eight runs used `6b10cd2` in the desktop simq heavy lane at priority `-1`. [Smoke data](smoke.json) includes the per-state stationary and reflex-stop times for every heat. [Historical baseline](historical_baseline.json) includes the saved traces used for the initial creep-speed comparison. Raw logs and traces are under `/opt/agv-lyrical/runs/` in AGV-Lyrical.

| Runs directory | simq job |
|---|---|
| `event4_c10_clear_off_v2` | `1209-115546-codex-c10-clear_off_v2` |
| `event4_c10_clear_on_v2` | `1209-115546-codex-c10-clear_on_v2` |
| `event4_c10_traffic_off_v2` | `1209-115547-codex-c10-traffic_off_v2` |
| `event4_c10_traffic_on_v2` | `1209-115548-codex-c10-traffic_on_v2` |

Six C10 model tests and 55 existing scenario and hardware-core tests passed.

## James's batch commands

Run in AGV-Lyrical from the checkout containing C10 with `SIM_HOST` set to James's simulator address. Use fresh output names and run one command group at a time on his simulator.

```bash
export E4N_THROTTLE_FLOOR=1 E4N_SAFETY_REFLEX=1
SIM_HOST="$SIM_HOST" REPO="$PWD" bash simulation/sim_queue/event4_trader_job.sh james_c10_clear --seed 20261201 --n 20

source /opt/agv-lyrical/environment.bash
source /opt/agv-lyrical/event4-trader/install/setup.bash
python3 simulation/coppeliasim/runtime/trader_traffic.py --sim-host "$SIM_HOST" \
  --controller simple --seed 20261201 --n 20 \
  --output /opt/agv-lyrical/runs/event4_james_c10_traffic
```
