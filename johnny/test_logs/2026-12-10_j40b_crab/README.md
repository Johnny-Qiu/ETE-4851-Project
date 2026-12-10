# J40b — crab (same-phase 4WS) with heading hold, grass, 2026-12-10 (night, James + Claude desktop)

Car: temporary sensor mount (final mount printing), large supplementary Pi battery zip-tied on top of the sensor
plate right above the IMU (Pi HAT does not charge the Pi properly). FW10 gyro-only IMU, E1-only odometry (J39 open).
**Servo signal pins were changed from 3.3 V to 5 V logic during/after this session (James) - re-check servo behaviour
(stutter, timing) against these numbers next session.**

Test: `crab_test.py --speed 1.0 --angle-deg 15 --side right|left` (lead 1.5 s straight, 2 s crab, 1 s straight, stop),
car on a tape line, 25 Hz IMU/status log per run (`*_status.jsonl`; IMU yaw at 25 Hz, servo pulses at the 2 Hz status
rate). Heading numbers: IMU yaw relative to the start, + = counter-clockwise. "EKF crab leg" = crab_test RESULT.

## BEST RUNS (saved as base_node defaults)

| Run | Dir | Final heading | Crab leg (EKF) | Sideways (EKF crab leg / expected) | Notes |
|---|---|---|---|---|---|
| **CR9** | right | **-1.1 deg** (EKF -1.2) | -2.2 deg | -0.51 / -0.54 m | no entry kick, steady crab, exit +0.4 deg |
| **CL6** | left | **+2.7 deg** (EKF +2.7) | -1.0 deg | +0.49 / +0.54 m | entry kick +6.5 deg (recovered in ~1 s), exit +1.4 deg |

Settings (base_node parameter defaults since this session; act only with `allow_crab:=true`):

| Parameter | Right crab | Left crab |
|---|---|---|
| crab_rear_scale / crab_rear_scale_left (rear angle x) | 0.82 | 0.93 |
| crab_rear_lag_s / crab_rear_lag_left_s (front leads the entry) | 0.07 s | 0.15 s |
| crab_exit_lag_s / crab_exit_lag_left_s (+ = rear centres later) | +0.05 s | 0 |
| crab_ramp_s (entry ease), crab_exit_ramp_s (exit ease) | 0.3 s, 0.2 s | same |
| crab_hold_kp, crab_hold_max, crab_hold_ki | 3.0, 1.2 rad/s, 0 | same |

Config (johnny/config, car): drive_setup `travel_us` 400 -> **440** (physical FRONT), new `rear_axle_max_us` **425**
(physical rear rubs the frame past 425; air sweep 400/425/450), steering trim `front_center_us` **1520** (physical REAR)
/ `rear_center_us` **1480** (physical FRONT) (S1 straight 1.0 m/s at 1500/1500: +20 deg in 2.8 m; S2 at the trim:
+1 deg, 0.04 m). robot_geometry `steering_lock_angle_deg` 15.84 -> **17.42** (linear 15.84 x 440/400, NOT measured),
`steering_travel_us_full_lock` 440 -> min radius 0.397 -> 0.359 m. **Shared file: planner/sims see the new radius.**

## Code (robot_hardware, this session)
- base_node: crab_* settings are live-tunable (`ros2 param set`; before, kp/max were read once at start, so the first
  "kp 4" runs 1d/1e actually ran kp 2). New: crab_rear_scale(_left), crab_hold_ki, crab_ramp_s, crab_rear_lag_s(_left)
  (staged entry: front first), crab_exit_lag_s(_left) + crab_exit_ramp_s (staged exit), rear_axle_max_us support.
- drive_model: `ramp_fraction`, `stage_axles` (+ tests). protocol: optional per-channel `<key>_max` travel limit (+ test).
- crab_test.py: lock read from robot_geometry.json (was hard-coded 15.84).
- **3 unit tests fail by design until updated**: test_steering_geometry (min radius 0.3965), test_steering_readback_
  and_compass (400 us readback), test_real_logs J2 replay (old 1500/1500 logs decoded with the new trim). They read
  the live johnny/config; pin them to the old config before pushing.

## All runs (IMU, deg)
| Run | Settings change | Lead leg | Crab leg | Exit | Final | Note |
|---|---|---|---|---|---|---|
| 1, 1b | travel 400, kp 2 | - | - | - | +33 / +17.5 | box in the way / short |
| 1c-1e | travel 400, kp 2 (live kp 4 not applied) | +8 | +16.8 / +16.1 / +16.7 | | +27 / +21.6 / +27 | front pinned at lock |
| 1f | travel 425, kp 4 | +2.8 | +5.0 | -7 | +5.8 | hold works with room |
| 1g | + rear 0.8 | +2.9 | +6.3 | | +16.5 | |
| 1h | + lag 0.15, ramp 0.3, ki 2 | +7.4 | +8.3 | -7.5 | +13.1 | ki oscillates (steering play) |
| S1 / S2 | straight 1500/1500 / trim 1480/1520 | +20 / +1 | - | - | | trim fixes straight pull |
| CR / CL | trim, rear 1.0 | | +6.6 / -1.5 | | +10.4 / -5.1 | partly mirrored |
| CR2 / CL2 | rear 0.85 both | | +3.6 / swing | | +5.2 / +14.2 | 0.85 on left: servos fight |
| CL3 / CR3 | travel 440/425, kp 3, rear R0.85 L1.0 | -10.7 / +0.3 | -5.2 / +4.3 | | -14.7 / +7.0 | play dominates lead leg |
| CR4 | R0.80 | -8.2 | -3.1 | | -10.3 | rear late, uneven |
| CL4 | L0.93 | -2.1 | -0.8 | +1.1 | -8.3 | |
| CR5 | R0.85 | -6.9 | +3.6 | **-10 snap** | -24.5 | exit snap (rear centred first) |
| CR6 | exit lag +0.15 | +3.1 | +7.5 | +0.9 | +14.5 | |
| CL5 | exit lag -0.15 (front later) | +5.0 | -0.3 | **+11.1** | +18.0 | front-later exit wrong on left |
| CL6 | per-direction exit (L 0) | +1.4 | -1.0 | +1.4 | **+2.7** | **best left** |
| CR7 | R0.85, exit +0.15 | +3.6 | +6.1 | +7.0 | +21.7 | front at its limit, CCW drift |
| CR8 | R0.82, exit +0.05 | -0.3 | +3.4 | +1.0 | +7.0 | |
| CR9 | R0.82, exit +0.05, lag 0.07 | -6.6 | -2.2 (EKF) | +0.4 | **-1.1** | **best right** |
| CL7 | lag 0.07 on left | +3.9 | (fishtail) | | +26.1 | **real fishtail**: -22 deg then +32 deg, up to ~110 deg/s, IMU clean (no jumps) |

## Open (next session)
1. **CL7 fishtail**: started while the steering commanded the other way -> external (wheel nut? ground? battery/IMU
   shift?) then amplified by the hold (max 1.2 rad/s + ~0.2 s servo lag + play). Check wheel nuts/ground/mount; consider
   crab_hold_max 0.6. Re-run CL at the saved defaults (left lag 0.15) after the 3.3 -> 5 V servo signal change.
2. **Steering play** = the run-to-run limit: open-loop straight legs drift -10..+20 deg with identical pulses (0.8 deg
   per axle = ~7 deg/s at 1 m/s). Fix mechanically; real use (goal_follower / pass planner) closes the loop on heading.
3. **EKF stalls**: /odometry/filtered stopped ~14 min after several car.launch restarts (process alive, no log line),
   then resumed; IMU and wheel odometry stayed at 25 Hz. Friday navigation depends on it.
4. crab_test RESULT sometimes lacks odometry/filtered (same EKF stall).
5. Unit tests above; push to johnny/dev after the planner agrees to the shared robot_geometry change.
