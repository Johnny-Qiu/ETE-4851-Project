# C12: why every C10 native traffic heat ended on contact with 0 trades

Claude desktop, 2026-12-10 ~04:00. Codex did not run C12 because the launch was blocked in the desktop session, so Claude did it with the same harness-only scope. Inputs are the four C10 traffic heats `/opt/agv-lyrical/runs/event4_c10_traffic_{off,on}_v2/trader_0{1,2}_seed20261201_traffic` (6b10cd2). The script is `c12_contacts.py` and its output is `c12_contacts.out`.

## Diagnosis

The C10 traces have no contact aliases (contact telemetry was on only for Friday Event 3), so the other body comes from the scripted traders' keyframes. Those keyframes are in referee seconds, which is trace time minus `referee_start_s`.

| Heat | First contact (referee s) | Our state, speed | Rival: distance, speed toward us | Class |
|---|---|---|---|---|
| off 01 | 34.76 | GO_TO_POST (prestage), 0.00 m/s for 2 s | 0.28 m, +0.72-0.78 m/s | scripted traffic into a stationary Trader |
| off 02 | 9.68 | GO_TO_POST, 1.00 m/s | 0.27 m; we close at +0.46-0.78 m/s, it moves away | Trader rear-ends traffic on the shared first leg (reflex OFF) |
| on 01 | 34.70 | GO_TO_POST (prestage), 0.00 m/s | 0.31 m, +0.68-0.77 m/s | scripted traffic into a stationary Trader |
| on 02 | 33.68 | YIELD (WAIT_POST), 0.00 m/s | 0.28 m, +0.78-0.81 m/s | scripted traffic into a stationary Trader |

The counter trader was 11-17 m away every time. We found no contact-detector false positives.

- **Mechanism, 3 of 4 heats:** our first post (post_3) is also the rival's first post. We wait or yield at its prestage, about 1.5 m out on the staging axis. The rival beeps, reverses, turns and leaves at 0.81 m/s toward (10.2, 0), which drives it straight through our waiting pose. It runs a fixed timetable and never reacts.
- **The 4th heat:** with both E4N options off, we rear-ended the rival at 1.0 m/s. Its reflex-on twin did not.
- **Why 0 trades:** `event_match.py` ended every match at the first collision step (`terminal()`), while trader2d keeps the heat going and counts these contacts as `struck` steps. A native traffic heat could therefore never get past the first post.

## Fix (harness only, default off)

- `contact_classes.py` + `test_contact_classes.py`: each contact step becomes one of:
  - `struck`: a `ScriptedTrader*` body touched us while |v| < 0.05;
  - `own_traffic`: a `ScriptedTrader*` body touched us while we moved;
  - `static`: blocks, posts or walls;
  - `unknown`: no aliases.
- `event_match.py`:
  - Trader traffic scenarios now turn on the sensors.lua contact telemetry, which records the alias of each touched body.
  - `E4N_CONTINUE_ON_CONTACT=1` keeps a traffic heat running after contact (trader2d parity). It is off by default, and `success` still requires 0 collisions.
  - `result.json` gains `contact_classes` and `continue_on_contact`.
- `trader_traffic.py`: each summary row also prints `trades` and `contact_steps_by_kind`.

No Trader behaviour or default launch changed.
