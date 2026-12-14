# Notes

## 2026-11-27 — BNO055 magnetometer vs. LiDAR in new mount position

Setup: dashboard `Updated Files/start_dashboard.sh` in receive-only mode (no `--drive`,
ARM=0 in every sample), logger `imu_mag_log.py` from PR #3 branch
`claude/project-thread-f3ebdz` (copied to `~/imu_mag_log.py` on the Pi via `git show`;
Pi repo left on `main`, unmodified). Car stationary on tape marks, CAL=3/3/3/3 before A.

| Phase | Samples | Valid | Heading mean | Std | Drift | Min mag CAL |
|---|---|---|---|---|---|---|
| A LiDAR off | 593 / 60.0 s | 0.997 | 196.80° | 0.00° | +0.00° | 3 |
| B LiDAR on (/scan 10.0 Hz) | 576 / 59.9 s | 0.995 | 196.80° | 0.00° | +0.00° | 3 |
| C LiDAR off again | 593 / 60.0 s | 0.998 | 196.80° | 0.00° | +0.00° | 3 |

Shift A→B +0.00°, A→C +0.00°. All proposed limits passed (shift ≤ 2°, std ≤ 0.5°, mag stays 3).
Result: no measurable LiDAR interference in the new position, at the stream's 0.1° heading resolution.

Caveats / follow-ups:
- Heading is reported to 0.1°, so std 0.00 means "below 0.1°", not zero noise.
- ERR=7 appears intermittently (2/3/1 samples in A/B/C), with LiDAR off as well as on, so it is
  not LiDAR-related. Meaning of code 7 in the firmware not yet checked.
- Pitch reads ~±179°: IMU appears mounted upside down. Fine for heading if intentional; confirm.
- Heading moved 194.4° → 196.8° (LiDAR off) while the LiDAR USB was re-plugged. Cause unknown
  (car bump or cable near IMU). A was re-recorded after; the earlier run is
  `~/imu_logs/A_off_before_replug.csv`.
- Motors were not run; this does not test drive-motor interference.
- Logs on the Pi: `~/imu_logs/{A_off,B_on,C_off2}.csv`.

## 2026-11-27 — End of session / open items

- Power: INA219 (R100, 3.2 A max) was spliced into main power with DuPont wires -> intermittent
  contact (log never above 9.4 V). User bypassed the sensor; battery voltage now unmonitored.
  Plan: external shunt (e.g. 75 mV/50 A) with thin sense wires, then `--shunt-ohms`. INA219 26 V limit vs 25.2 V 6S.
- NexiGo N60 ignores exposure/gain (firmware AE). Only brightness works.
- LiDAR mounted upside down at front: dashboard Mirror on; /scan itself still mirrored (static TF later).
  Car body appears 5-7 cm behind sensor -> mask that sector for autonomy.
- Steering: front servo slower than rear; brief wrong-way flicks and one-servo max-out under rapid A/D.
  steer_log showed commands/readback always correct and simultaneous -> physical (overshoot, power dip,
  binding, front load). Next: release-vs-press test, lower lock, cap across servo rail, check grounds,
  maybe a steering sweep/ramp option. Ask for servo + UBEC ratings.
- Last setup: motor1 -1, motor2 +1, front +1, rear -1, travel 430 (resets on dashboard restart).

## 2026-11-27 — Cameras for CV (`johnny/cameras/`)

- NexiGo N60: max 30 fps in every mode. Old script (YUYV 640x480 @15) measured 13.7 fps.
  Auto exposure dropped YUYV @30 to ~25 fps in room light; manual exposure held ~29.
- New `start_cameras_fast.sh`: raw YUYV (`pixel_format=yuyv`, topic encoding yuv422_yuy2)
  640x480 @30, manual exposure 10 ms, gain 30, brightness 128 (old script used 255).
  Measured over ROS: front 29.8, rear 29.7 fps; whole Pi 7% busy (cameras ~4% of a core each).
- MJPEG (`mjpeg2rgb`, usb_cam 0.8.1) REJECTED: half of every frame green/corrupted on both cameras
  (verified from saved frames). `yuyv2rgb` is clean but ~75% of a core per camera.
- Two YUYV 640x480 @30 streams ran on one USB 2 bus (bus 4, shared with LiDAR adapter) without errors.
- Field of view: 640x480 (and 800x600) is a center crop of the sensor. Headboard width as a share of
  frame: 640x480 ~52%, 1024x576 ~42%, 1920x1080 ~37% -> 640x480 sees ~72% of the 1080p width.
  Dashboard shows the whole ROS frame (preview ~5 fps; ROS topic 30 fps).
- Dashboard camera sliders (exposure/gain/brightness, auto toggle) via v4l2-ctl. Manual exposure
  capped at 330 (33 ms): at 330 both cameras measured 30.2 / 29.5 fps.
- Rear usb_cam segfaulted once on the first MJPEG start; 3 restarts after were fine. Not seen with YUYV yet.

## 2026-11-27 — Combined drive + sensor dashboard

- `Updated Files/start_dashboard.sh --drive` already combined the two. On the car, W/S worked;
  steering and setup changes appeared to do nothing.
- Findings: the Bridge steers and accepts `configure` correctly (demo test, and a live HTTP
  configure returned 200). After the user's session the live server still had default settings,
  so the page's Apply never reached the server, leaving travel at ±25 µs (a few degrees). Exact
  browser-side cause not proven (no Node / browser access to run the page).
- Decision: new dashboard in `johnny/drive_dashboard/` (branch johnny/dev), reusing the unchanged
  Bridge from `Updated Files/wasd_demo`. Page rewritten: serialized drive commands, persistent
  error/confirmation messages, server-confirmed setup with labeled options and centers, Center
  steering ('steer' action added), steering position bar, servo readback S1/S2, encoders, battery.
  Default power 10%. Travel default left at 25 µs on purpose; raise from the page.
- Steering mode: default is now "snap" (A/D command a fixed position = angle slider × travel;
  release returns to center), chosen by the user as easier to drive. "Progressive" (original
  hold-to-keep-turning) kept as an option. Manual mode only; autonomy will command absolute
  steering positions directly, so this choice does not affect path planning.
- `--demo` mode added for testing without hardware. 4 Bridge-level tests pass on the Pi;
  page JS not yet run in a browser.

## 2026-11-27 — One-command start/stop (`johnny/start_all.sh`, `johnny/stop_all.sh`)

- start_all launches cameras, LiDAR and drive dashboard each in its own `setsid` session
  (survives SSH drops), logs + PID (= process group) in `~/logs`, prints the token URL.
  Passes `--demo` / `--sensors` / extra args to the dashboard; `NO_CAMERAS=1`, `NO_LIDAR=1` skip parts.
  Refuses to double-start anything already running (pidfile or pgrep).
- stop_all stops dashboard first (motors before sensors): SIGINT to the group, then TERM, then KILL;
  also pkills copies started by hand.
- Added `.gitattributes` (`*.sh eol=lf`) because Windows `core.autocrlf=true` would break scripts on the Pi.
- Not yet run on the Pi (robot off). Process patterns assumed: drive_dashboard.py, sllidar_node, usb_cam_node_exe.

## 2026-11-27 — TEMPORARY dashboard preview boost (REVERT LATER)

- User asked for faster/fuller previews and to be reminded to put them back.
- `drive_dashboard.py`: camera JPEG preview 5 -> 10 fps (`CAMERA_PREVIEW_INTERVAL_S` .2 -> .1),
  LiDAR draw cutoff 4.5 m removed (`LIDAR_DRAW_MAX_M` 4.5 -> None), new `/scan` endpoint.
- `page.html`: LiDAR polled on its own at 100 ms (~10 Hz), cameras at 100 ms (were one 300 ms loop);
  Range button 4.5 / 8 / 12 m (default 12, saved in browser).
- Display only; ROS topics unchanged. Cost: roughly 2x Wi-Fi traffic and JPEG CPU for cameras.
- Revert: search both files for "PREVIEW BOOST" and restore the "was" values.

## 2026-11-27 — Servo lock-up test #1 (`servo_dip_log.py`)

- User drove at 100% duty; twice both axles locked to one side; disarmed right after.
- Commanded == readback S1/S2 in every flagged sample, always within ±travel (max seen 1100/1900
  once at higher lock). During lock-up #2 the board alternated 1500 <-> 1680/1320 eight times in 2 s
  while the axles stayed locked -> servos ignoring a valid signal. Not software.
- No telemetry gaps (max age 0.1 s), no board errors -> Nucleo/Pi supply fine; any dip is servo rail only.
- "volts 0.88" is the bypassed INA219 (meaningless). vcgencmd failed (n/a) — logger now says why.
- Logger v1 flagged every snap step as a "jump" (threshold 150 µs < snap step); v2 flags only
  readback != command for 3+ samples, adds a duty/steering timeline per disarm.
- Next: rapid A/D with wheels up and zero throttle (servo/UBEC alone vs. motor-induced dip),
  repeat at travel ~250 (end-stop binding). Hardware: 1000–2200 µF cap on servo rail, check ground,
  get servo model + UBEC amp rating.

## 2026-11-27 — Pi 5 fan vs. BNO055 magnetometer

- Pi 5 Rev 1.1, ~47 °C idle, pwm-fan = /sys/class/thermal/cooling_device1 (was at state 1/4).
- User forced the fan off and to full (state 4, 60 s) via user_space thermal policy: heading unchanged
  and mag CAL stayed 3 in both (watched on dashboard, not logged). Fan ruled out; the earlier mag CAL=2
  was likely normal calibration drift.
- Restore: `echo step_wise | sudo tee /sys/class/thermal/thermal_zone0/policy` (or reboot).

## 2026-11-28 — Grass servo test (servo_dip_log)

- Two logger copies ran at once on the same CSV (setsid re-run after a dropout): second 'w' open wiped
  the first's data 23:22–23:52 (3 MB of NUL bytes). Surviving 23:52–00:04 (12 min, 164 s armed).
- Readback always matched commands (72 changes, lag median 100 ms, max 165 ms = 10 Hz telemetry);
  no out-of-range pulses, no CMDERR, no telemetry gaps. Max duty 100% but only 2.8 s at >=90%.
  2 "Browser connection lost" stops; Pi<->Nucleo side perfect -> dropouts are laptop<->Pi Wi-Fi.
- Whether a lock-up happened outside: asked user (not in surviving data).
- Logger fixed (172e29c): single-instance flock, refuses to overwrite --out, 0.3 s lag rule,
  undervoltage via rpi_volt hwmon (vcgencmd fails on Ubuntu: /dev/vcio).

## 2026-11-28 — Steering lock-up: leading hypothesis = missing signal ground reference

- Hardware: 2x PowerHobby 190MG (6.0–8.4 V), UBEC-8A set to 6.0 V (8 A cont / 16 A peak) — capacity OK.
  Pi on its own 21700 battery hat; Nucleo-F767ZI signals CH7 / CH8 blocks (opposite board sides).
  Servo power+ground straight from UBEC; signal from Nucleo; no direct Nucleo GND <-> servo ground.
- Hypothesis: servo signal return goes via battery negative / motor-driver ground -> ground offset under
  high motor current corrupts the 3.3 V pulse. Fits: board readback always correct, only under 100% load.
- Plan: KEEP UBEC ground to servos; ADD thin wire Nucleo GND (plain GND pin near signal pin) -> servo
  black wire. One wire enough if both UBEC outputs share ground (check continuity); second optional.
  Not to 3.3/5 V bus strips, not to UBEC switch/IN wires. Power fully off (XT60 unplugged) to splice.
- Then retest: hard floor, 100% throttle + rapid A/D, servo_dip_log with a new --out name.
- Hotspot profile 'hotspot' added on Pi (never activated); user to delete. Old 'phone' profile prio 10 exists.

## 2026-11-29 — Pi battery hat = Waveshare UPS HAT (E); monitor script

- Pi died overnight: hat left switched on while Pi was shut down drained the 4x 21700 pack.
- Hat has I2C at 0x2D (BQ4050 fuel gauge + IP2368 charger). New `johnny/diagnostics/ups_status.py`
  prints %, pack/cell volts, current, time left, USB-C input (`-w 5` to repeat). Not yet run on the Pi.
- Register map: https://www.waveshare.com/wiki/UPS_HAT_(E)_Register
- Dashboard: Pi battery pill in header + "Pi battery (UPS HAT)" card (polls 0x2D every 2 s in a thread;
  shows error text if smbus/I2C missing, never blocks the rest). Old header "Battery" pill renamed
  "Drive battery" (it is the INA219 main-pack reading). Untested on the Pi (Pi off, charging).
- Fixed LiDAR "▲ front" label never drawn (its draw code had been joined onto a // comment line).
- Gain slider: left as is. N60 firmware ignores gain/exposure (2026-11-27 measurement); not re-tested.

## 2026-11-29 — Field map from STL (`Grass Games Map.stl`)

- STL is in inches (binary, 236 triangles). Rope border inner edge = ±600.000 in -> 100 ft square (verified).
  Inner square ±300 in = 50 ft, centered. Map frame: origin at field center, STL x/y axes.
- Model also has a CENTER CROSS (x=0 and y=0 lines, edge to edge, joined to the border) — not
  mentioned by user; asked whether it is real rope. Modeled rope widths 10 / 3 / 5 mm (real rope 4 mm).
- Only things taller than rope: 4 U-shaped objects, 8 in tall, ~32 in across, one at each inner-square
  corner. Top-right one is rotated differently and sits ~5.7 in farther out than the others — asked
  whether that is real or a modeling slip, and what the objects are.
- Consequence: LiDAR (RPLIDAR C1, 12 m max) can only localize off those 4 objects, and only if mounted
  below 8 in. Ropes are invisible to LiDAR -> cameras. Field corner to nearest object ≈ 10.8 m.
- Draft ROS maps (5 cm, map_server trinary) in session scratchpad, not yet in repo:
  grass_games_lidar (objects only) and grass_games_all (objects + rope lines).

## 2026-11-29 — Field map, updated STL (answers from user)

- Center cross rope is real; all ropes are 4 mm rope lying on the grass. Blocks fixed in the STL: all four
  identical, each = 3 concrete cinder blocks in a U, centered at (+/-307.06, +/-307.06) in. Modeled 7.992 in tall
  (nominal 8 in; real blocks are usually 7 5/8 in — to be measured).
- Maps + converter now in `johnny/maps/` (stl_to_map.py, grass_games_lidar / grass_games_all, 5 cm, 613x613,
  origin -15.325 m). Re-run the script after any STL change. Pixel output identical to the checked draft.
- LiDAR (C1, mounted upside down): window 7.0-7.75 in above ground -> scan plane ~7.4 in, only ~0.2-0.6 in
  below the block tops. Raised with user: blocks will be missed with tiny pitch (0.2 deg at 2 m).
  Recommended remount with scan plane ~4 in (block mid-height). Decision pending.

## 2026-11-29 — Localization constraints (user)

- No new sensors. LiDAR front-only (no rear view), can drop at most 0.5 in (scan plane ~6.9 in vs block top
  ~7.6 in). Camera angles fixed. Field flat, no tilt compensation needed.
- Course is hand-laid: ropes not perfectly straight, block U's may be rotated up to +/-20 deg.
  -> Treat STL as an approximate prior only; plan: ground-plane camera calibration, camera visual odometry
  + rope detection (both cameras), blocks as landmarks with uncertain pose, rope-relative control.
- Existing code to reuse: autonomous_testing/.../motion_observer.py already does ground-plane optical-flow
  odometry per camera, disabled until a verified intrinsics + ground homography calibration exists.


## 2026-11-29 — Camera USB layout + N60 modes (wider FOV)

- Cameras moved to the blue ports: one camera per xHCI controller (bus 1: camera + Nucleo ST-Link 12M;
  bus 4: camera + LiDAR cp210x 12M). Cameras are USB 2 (480M) even in blue ports.
- N60 modes: MJPEG 320x240 .. 1920x1080 (incl. 1024x576, 1280x720, 1440x1080) all @30/25/15.
  YUYV: up to 800x600 @30, 1024x576 @20/15/10, 1280x720 @10/5 only.
- Only ~8 in above ground needed -> 16:9 height loss acceptable (user). Wide-FOV candidates:
  YUYV 1280x720 @10 (no code), YUYV 1024x576 @20, or MJPEG 1280x720 @30 decoded at 1/2 scale (needs own node).
- Measured (one camera per controller): YUYV 1280x720 @10 -> 8.7 / 8.8 fps, Pi 18% busy;
  YUYV 1024x576 @20 -> 15.6 / 13.5 fps, Pi 23% busy. Both short of target. 1024x576 height OK (user).
- Use case that sets the requirement: speed race, lane = two black lines (concrete panel edges), black tape
  return line, drive back in reverse (rear camera). Frame rate/latency matter most -> raw wide modes too slow;
  next step = MJPEG @30 with reduced-scale grayscale decode.
- More camera uses (user): obstacle avoidance + game of tag (chase/avoid other robots). -> capture node should
  publish color (not gray-only), e.g. MJPEG 1024x576 @30 decoded at 1/2 scale to 512x288 bgr8; consumers make
  gray themselves. Any robot detector (esp. a neural net) will cost far more CPU than capture.
- Events (user): race and tag are separate. Field: green grass, yellow rope (100x100 ft border, 50x50 ft inner
  line), cinder blocks red/orange/violet/blue. Other robots: 4-wheel ground robots, <= 1x1x1 ft.
  Speed: user will measure on pavement and grass. Goal: use the Pi 5 (8 GB) compute fully (an advantage vs
  a Jetson Nano team; ours: dual Ackermann).
- Wrote `johnny/cameras/mjpeg_camera.py` + `start_cameras_wide.sh` (not yet run on the Pi): MJPEG @30, raw JPEG
  -> cv2.imdecode with IMREAD_REDUCED_COLOR_N, 1-frame buffer, drops/counts truncated or undecodable JPEGs.
  NEW topics /camera_wide/{front,rear}/image_raw (bgr8) + /compressed (camera's JPEG, free). Old topics and
  start_cameras_fast.sh untouched. `WIDE=1 bash measure_cameras.sh` measures the new topics.

## 2026-11-29 — Hide and seek + steering modes (user)

- Hide and seek: robots likely parked inside a cinder block U. User asked if LiDAR map mismatch alone is enough.
  Answer: only partly. Scan plane (~6.9-7.4 in) is below the block tops (~7.6 in), so the U walls hide the inside
  except through the open side, and robots shorter than the scan plane are invisible to LiDAR anywhere.
  Plan: LiDAR check through each U's opening (return closer than the expected back wall) + camera check
  (non-grass, non-rope, non-block-color blob in the U). Test with a tall and a short (<7 in) stand-in.
- Spare compute -> maneuvering: same-phase (crab) steering to sidestep obstacles while holding heading,
  opposite-phase for tight turns. Candidate: sampling planner (MPPI-style) over a 4WS kinematic model.
- Files for the wide cameras were only on the laptop (not committed) -> "No such file" on the Pi.

## 2026-11-29 — First wide-camera test (mjpeg_camera.py, MJPEG 1024x576 -> 512x288)

- Worked, no crash, no green frames: decode 4-5 ms/frame, JPEG 100-155 KB, bad frames ~1 per 5-10 s (dropped).
  But only ~15 fps (ROS 15.3 / 15.2), Pi 11% busy, ~12% of a core per camera. Likely cause: CAP_PROP_BUFFERSIZE=1
  (driver has no free buffer while we decode -> every other frame lost). Fixed: `buffers` param, default 4.
- 1280x720 / 1920x1080 runs failed "cannot open": first script was still running (devices busy). Start script
  now checks with fuser and says so. Not a mode problem; re-test pending.
- Fix confirmed (test_wide_cameras.sh, ~/logs/wide_camera_test_20261129_033544.txt on the Pi), ROS fps front/rear:
  1024x576->512x288: 30.0/29.9, ~21% core per camera, Pi 19% busy.
  1280x720->640x360: 29.5/29.4, ~25% core per camera, Pi 20% busy, decode ~5 ms.
  1920x1080->960x540: node 30 but ROS 23.0/26.4 (1.5 MB msgs), ~42% core per camera, Pi 34% busy, decode ~10 ms.
- Decision: default start_cameras_wide.sh -> 1280x720 (decoded 640x360). 1080p only if snapshot_sizes.py shows it
  is actually wider than 720p (FOV not yet compared).
- FOV compared (snapshot_sizes.py): 1280x720 = 1920x1080 (same view), 1024x576 nearly the same, 640x480 a narrower
  crop. -> 1280x720 final.
- Both cameras are mounted upside down (snapshot came out rotated 180). Dashboard only rotates its preview in the
  browser (page.html data-rot, front 180 by default). mjpeg_camera.py now has `rotate` (start script ROTATE=180
  default) so /camera_wide/*/image_raw is upright for CV; /compressed stays raw camera orientation.
- Dashboard switched to wide cameras: subscribes /camera_wide/*/image_raw/compressed, decodes 1/2 (640x360), re-encodes
  q70 at 10 fps (raw orientation, so page Rotate settings still apply). Falls back to old /camera topics when no wide
  frame for 1 s. start_all.sh now starts start_cameras_wide.sh (OLD_CAMERAS=1 for the old one); stop_all.sh stops both.
- FOV gain: 1280x720 shows ~1.39x the width of 640x480 (~39% more; 640x480 = ~72% of full width, confirmed by
  suitcase size in fov_compare.jpg). Height about the same (~+4%).

## 2026-11-29 — LiDAR mount transform (car centre) + IMU upside down

- LiDAR is 5.5 in (0.1397 m) ahead of the car's geometric centre (user). New `johnny/config/lidar_mount.json`
  (x 0.1397, z 0.188 = scan plane ~7.4 in, upside_down -> roll 180, yaw null = old laser_yaw_rad from
  ~/robot_nav_calibration.json if present, else 0) read by `johnny/lidar_mount.py`.
- Dashboard draws /scan in the car frame (dot = car centre, ring = LiDAR); Mirror/Rotate hidden in car frame
  (the flip is now done on the server). `start_lidar_tf.sh` publishes static TF base_link -> laser; start_all /
  stop_all run it. Conflicts with explore.launch.py's own base_link -> laser (old calibration: laser_x 0) -
  don't run both; that calibration needs laser_x_m 0.1397 before autonomy uses it.
- Unverified: whether laser 0 deg faces the car's front (box-in-front test pending).
- IMU (BNO055) confirmed mounted upside down (user). Firmware (fw7) has no axis remap. To do: BNO055 axis remap
  (placement setting) or handle yaw sign/roll in software; imu_link TF currently identity.
- IMU firmware change (source only, NOT built or flashed): `Updated Files/firmware/motor_imu/bno055_controller.m`
  (+ identical copy in autonomous_testing/firmware/motor_imu) writes BNO055 axis remap in CONFIG mode before NDOF:
  AXIS_MAP_CONFIG 0x24, AXIS_MAP_SIGN 0x03 (placement P4, flipped about sensor X). If heading is 180 deg off a
  compass -> P7 (0x24 / 0x05). test_motor_imu.m updated; PASS in MATLAB R2025b batch on the laptop.
- Blockers to flash: (1) unknown which firmware the Nucleo runs (repo README says neither ina219_diagnostic FW=2
  nor fw7_reference FW=7 is confirmed) -> read FW= from telemetry; (2) laptop has no STM32 Simulink support package
  and no STM32CubeProgrammer (Upload_Vehicle.ps1 looks under C:\ST); (3) MATLAB license on laptop expires
  2026-11-30. After a remap the old imu_yaw_sign (-1) in robot_nav_calibration.json may need to become +1.
- IMU remap build/flash handed to a teammate (user, 2026-11-29). Next test: speed (pavement + grass).

## 2026-11-29 — Hotspot + damaged telemetry line

- Pi on phone hotspot: saved NM connection `hotspot` (priority 10 > home 0). Phone SSID uses a CURLY apostrophe
  (<phone hotspot SSID>); the saved one had a straight ' -> never matched. Fixed; Pi got <IP>.
  Static <IP> on the hotspot profile suggested (user to run). Windows did not resolve <pi-hostname>.local.
- Dashboard error "motor-test firmware without DRIVE=1": board is FW=7, not reflashed (user). The received line
  was missing everything from P= to T2= (~80 bytes lost mid-line). Bridge raised on any single line without
  DRIVE=1. Changed `Updated Files/wasd_demo/vehicle_control.py`: lines with none of DRIVE=1 / SERVO=1 / FW= are
  skipped (counted in damaged_total); 5 in a row still raises. Test added; wasd_demo tests pass.
  autonomous_testing's copy of vehicle_control.py NOT changed. Cause of the byte loss unknown.

## 2026-11-29 — Open items at end of day

- Speed test (pavement + grass, 50/100 %, reverse on grass) -> steering-mode tests -> hide-and-seek box-in-U test.
- Steering lock-up: signal ground between Nucleo and servos.
- Re-attach the current sensor (INA219, 0x40) (user).
- IMU remap flash: teammate.
- Preview boost (11-27): user keeps it if Pi-compute-free. It is not fully free: dashboard decodes + re-encodes
  camera previews whether or not a browser is watching (~13% of one core total for the dashboard at 10 fps).
  Option: encode only while the page is polling -> ~0 when nobody watches.
- Decision: KEEP the preview boost (user). Dashboard now decodes/encodes a camera preview only while a page polled
  that camera in the last 2 s (CAMERA_VIEWER_HOLD_S) -> no preview CPU when nobody watches. Not yet run on the Pi.

## 2026-11-29 — Speed test #1 (lane run, 8.6 lb / 3.9 kg robot)

- Lane length 540-570 cm (taken as 555 +/- 15 cm, +/-2.7%). One direction slightly uphill. Throttle, surface,
  stopwatch vs. log, standing vs. flying start, and which encoder: not yet recorded (asked user).
- Uphill: 10000 counts, 3.42 s -> 1.62 m/s avg (1.58-1.67), 2924 counts/s.
  Downhill: 10200 counts, 3.35 s -> 1.66 m/s avg (1.61-1.70), 3045 counts/s.
  Mean ~1.64 m/s (~3.7 mph, ~5.9 km/h). Uphill/downhill gap ~2% = within hand-timing error (~0.1-0.2 s).
- Counts per metre: ~1800 (uphill) / ~1840 (downhill), mean ~1820 +/- 3% (limited by the lane length).
  Same distance, 2% more counts downhill -> start/stop position or wheel slip; needs a measured distance to separate.
- For slam_explorer calibration (counts_per_meter, measured_speed_mps): use ~1820 and ~1.6 m/s only as provisional;
  re-measure over a taped, known distance.
- Answers (user): 100% throttle, flying start (so ~1.64 m/s ~= top speed at 100% on that surface), encoder counts
  read by eye off the dashboard while driving -> counts/metre (~1820) is rough; speed from the times is the better number.
- Camera at 30 fps: ~5.5 cm travelled per frame, ~18 frames per metre, ~100 frames per lane length. Steering commands /
  telemetry run at ~10 Hz (~16 cm per update), so the control loop, not the camera, is likely the limit.
  CORRECTED same day (checked code): commands are NOT 10 Hz. drive_dashboard sends every 20 ms (50 Hz), firmware step
  is 1 ms, servo PWM 50 Hz -> ~3.3 cm per steering update at 1.64 m/s. Only TELEMETRY (encoders, IMU, readback) is
  10 Hz (Simulink 'Telemetry 10 Hz' pulse, period 100 steps); the 100 ms 'readback lag' was that sampling.
  No camera fps trade needed (cameras on USB, commands on ST-Link serial, Pi ~20% busy).
- Fusing (advised, not yet done): main 15 A blade fuse (32 V DC rated) on battery + within a few cm of the battery,
  before any split; UBEC input 5 A. Servo stall current is on the 6 V side (~1/4 at the battery side). Fuses protect
  wiring, not stalled motors -> add software stall cut-off (high duty + ~0 counts/s for ~0.5 s). 190MG stall: user to check.

## 2026-11-29 — Rates for EKF / MPPI / LiDAR clustering + fuse with current sensor

- Telemetry 10 Hz is the real limit for EKF/MPPI feedback. Line is ~209-254 bytes; at 115200 baud one line takes
  ~22 ms -> ~25 Hz max without changing baud or shortening the line. Firmware change, not yet made: needs rebuild +
  flash (teammate; laptop MATLAB licence ends 2026-11-30). Note fw7 generated C has fields build_vehicle.m won't rebuild.
- LiDAR C1 ~10 Hz (16 cm per scan at 1.64 m/s) -> clustering should track obstacles over scans, not rely on one scan.
- Fuse order: battery + -> 15 A fuse (within a few cm) -> current sensor -> splitter. INA219 module's own 0.1 ohm shunt
  is 3.2 A max: must NOT carry the main current (~11 A worst case); use the planned external shunt.
- INA219 debug (user): continuity OK on every joint (doesn't rule out contacts of a few tenths of an ohm). UBEC red LED
  went constant/flickering while wires were moved -> intermittent contact upstream of the UBEC. If that path also feeds the
  servo rail, the dips could explain the steering lock-ups. Next: meter checks with UBEC on (servo load) + wiggle test.

## 2026-11-30 — Fuse vs. current sensor; camera preview rate

- User rewired current sensor, added 15 A main fuse; says sensor "limits at 2.2" (A). Fuse sizing stays 15 A (protects
  wiring); the sensor's range is only a measuring limit. Asked: does main current flow through the module's own shunt?
- Preview boost still in code (Pi 10 fps per camera, page polls 100 ms). But camLoop waited for BOTH fetches + 100 ms
  -> real rate 1/(slowest fetch + 0.1 s), a few fps over hotspot/SSH. page.html changed (uncommitted): each camera polls on
  its own fixed 100 ms cadence; status shows measured preview fps. Unit tests pass; page JS not run (no node/browser).
- Wiring as built (user): battery + -> 15 A fuse -> INA219 VIN+ -> (module's onboard shunt) -> VIN- -> XT60 -> splitters
  (UBEC, both motor drivers). => ALL robot current goes through the module's small shunt (rated ~2-3 A). My earlier
  "fuse -> current sensor -> splitter" was ambiguous. Advised: low throttle only until fixed; fix = external shunt in the
  main + wire, module only senses it (remove onboard R100), start dashboard with --shunt-ohms. Likely also explains the
  old 9.4 V readings and the UBEC LED dimming (main current through DuPont + 0.1 ohm).
- Camera preview fix (2ae4623) pulled + restarted on the Pi: ~8 fps per camera (was ~3-5). That is the Pi-side cap: with a
  0.1 s interval on 30 fps frames it waits for the 4th frame (0.133 s) -> ~8-8.6 fps. Interval .09 would give a true 10.

## 2026-11-30 — Signal ground: UBEC OUT- is an equal attach point

- User asked about wiring Nucleo GND to the UBEC's OUTPUT negative instead of the servo black wire. Answer: same fix (same
  node as the servo black wires), as long as it is OUT-, not IN-/battery side. Check continuity UBEC OUT- <-> both servo
  black wires first. Do it with power off (XT60 out + Nucleo USB unplugged); no other wires need to be undone.

## 2026-11-30 — Tug of war: Pololu 37D 24 V 50:1 (#4683, no encoder) stall protection

- Datasheet (24 V): stall 3.1 A / 230 kg*mm (extrapolated); at 12 V 1.7 A / 130 kg*mm. Current ~= 0.055 + 0.013*torque.
  Gearbox: 100 kg*mm continuous (~1.4 A), 250 kg*mm instantaneous. Pololu: stall can burn windings in seconds; keep
  continuous current <= 25% of stall (~0.8 A). On 6S full (25.2 V) stall ~3.3 A, ~80 W heat per motor.
- No encoders -> current is the only direct stall signal; corrected user's belief that current monitoring is no longer
  needed (earlier advice was only: module's 0.1 ohm shunt must not carry the WHOLE robot current).
- INA219 module (3.2 A max) is OK per motor (in one driver's V+ feed), not in the main line. 26 V bus limit vs 25.2 V 6S = thin margin.
- Sensor-free protection proposed: duty cap (stall current ~ duty * 3.3 A) + 100% boost limited to a few seconds, then
  back down to ~25-40%. Wheels may slip before motors stall (3.9 kg robot) -> depends on wheel radius / added weight.
- User's attached "B0FV278YQJ" PDF is a Talentcell 12 V power bank (6 A DC max), not a current sensor. Asked what it is for.
- Open: motor driver model (may have a current-sense pin), wheel radius, number of drive motors on the tug robot.
- Answers (user): drivers BTS7960 (43 A class, onboard IS current-sense pins), 2 drive motors (front axle, rear axle),
  wheel radius 4.25 in (0.108 m). User accepts sacrificing motors; wants max pull, rest of the robot protected. INA219 being removed.
- Numbers: stall ~2.35 N*m per motor at 25.2 V -> ~22 N per axle, ~43 N total at the wheels. Traction for 3.9 kg robot:
  ~20-30 N on grass (mu 0.5-0.8), ~30-38 N on pavement -> wheels likely slip before full stall; pull is traction-limited,
  so ballast (if rules allow) raises pull, a higher gear ratio would not. Slipping at ~30 N still ~2.2 A per motor.
- Protecting the rest: BTS7960 and 15 A main fuse fine (2 x 3.3 A + servos). Advised: per-driver 5 A fuse (motor that
  burns shorted can't hit the main line), solid joints where the INA219 was removed (no DuPont), check motor mounts are
  not PLA (stalled can >60 C softens PLA). Duty cap not wanted.

## 2026-11-30 — SSH "connection reset" on home Wi-Fi

- After IMU SCL re-plug (IMU SCL -> D1/PG14), dashboard gave "write failed errno 19": stale serial handle after Nucleo USB
  unplug. stop_all + start_all fixed IMU and LiDAR.
- Then SSH reset on home Wi-Fi (connection "<home Wi-Fi>", not hotspot). Wi-Fi power_save was ON; NetworkManager logged nothing
  in 30 min (link never fully dropped). Fix given: iw power_save off now + /etc/NetworkManager/conf.d/wifi-powersave-off.conf
  (wifi.powersave = 2) for reboots. Not yet confirmed whether drops stop.

## 2026-11-30 — Drive-battery readout removed from dashboard (INA219 removed from robot)

- drive_dashboard.py: removed board_values(), --shunt-ohms, `current`/`shunt_ohms` from /state. page.html: removed
  "Drive battery" pill and "Shared battery supply" card; board serial error line moved into the IMU card.
  9 unit tests pass; page JS not run in a browser. Uncommitted on johnny/dev.
- johnny/diagnostics/battery_log.py (INA219 logger) now fails (reads s['current']); asked user before deleting.
  servo_dip_log.py still works (volts just blank; --no-volts exists).
- Drive pack (6S) now unmonitored -> recommended a plug-in LiPo cell alarm on the balance lead.
- Committed + pushed 4b0c072 (johnny/dev): dashboard change, battery_log.py deleted (user OK), new
  diagnostics/lidar_front_check.py (raw /scan angle of nearest object, for LiDAR yaw) and config/robot_geometry.json
  (shared measured facts for real car + CoppeliaSim model).

## 2026-11-30 — Wheel size correction + sensor forward axes

- Wheel DIAMETER is 108 mm (4.25 in), radius 0.054 m (earlier "radius 4.25 in" was wrong). Tug-of-war redone: stall
  ~43.5 N per axle, ~87 N total >> traction 20-38 N -> wheels slip long before stall; slipping at ~30 N needs only
  ~0.8 N*m (~83 kg*mm, ~1.1 A) per motor, under the 100 kg*mm gearbox continuous limit. Ballast pays off up to ~12 kg.
- IMU: firmware remap (P4, 0x24/0x03, unflashed) assumes BNO055 X axis -> car front. Not verified against the mount.
- LiDAR: 0 deg direction unverified; lidar_front_check.py box test (front, then left) will set yaw_rad.
- Sim: professor requires CoppeliaSim; ChatGPT Codex (school account) does sim + Nav2 MPPI. Proposed split: Codex =
  sim side, Claude = real car side, contract = robot_geometry.json + ROS topics/frames, git branches, NOTES.md.
- Pushed 13f91f0 (johnny/dev): INTERFACES.md (frames/topics//cmd_vel for 4WS/timing/ownership), AGENTS.md (Codex rules,
  branch sim/dev), docs/SHARED_NOTES.md (in-repo shared log: this NOTES.md is outside the repo, Codex can't see it;
  it also holds network names, so not copied wholesale). ROS 2 distro on Pi = Lyrical. Existing stack already uses
  robot_localization ekf_node (wheel/odometry + imu/data -> odometry/filtered), cmd_vel TwistStamped.
- Ownership: Codex = sim + Nav2/MPPI + URDF; Claude = real car + EKF + perception. EKF stays with Claude, can start
  at 10 Hz; 25 Hz telemetry needs teammate firmware rebuild.

## 2026-11-30 — Geometry measured, LiDAR confirmed
- Wheelbase 225 mm, track 195 mm, full-lock travel 400 us (user). Turning radius / lock angle not measured.
- LiDAR box test done by user on dashboard car-frame view (front + 90 deg right correct) -> mount accepted; lidar_front_check.py not needed.
- Pushed (johnny/dev). IMU nose-lift test next.
- IMU nose-lift test (user): nose up -> roll 0 -> -20; left up -> pitch 179 -> 150. Sensor X along car length, Y across:
  remap 0x24 confirmed. X fwd vs back (P4 0x03 vs P7 0x05) decided post-flash by compass check. Pushed to SHARED_NOTES.
- Heading test: nose CCW -> heading decreases (correct). Corrects my earlier "imu_yaw_sign likely +1": it stays -1.
  Remaining: north check (heading ~0 vs ~180 -> imu_yaw_offset_rad 0 or pi). IMU remap flash now optional (roll/pitch only).

## 2026-11-30 — Pi Nav2 version, sim handoff
- Pi: ros-lyrical-nav2-bringup + nav2-mppi-controller 1.5.2 (Ubuntu "resolute" = 26.04, arm64). Codex had this as unverified.
- Desktop is Windows only (no Ubuntu/Lyrical sim host yet). Codex sim work merged into repo branch sim/dev from the desktop.
- Codex (10% budget left, resets 2026-12-01 01:00) asked to write scripts/pi_smoke_test.sh + single lock-angle source in robot_geometry.json.
- Codex open gaps: Lyrical build/runtime/DDS untested; lock angle unmeasured (MPPI gated); events 3/4 pursuit, hiding, docking, scoring not ported.

## 2026-11-30 — Claude/Codex sync is manual
- No automatic exchange: both agents only see each other's work via git (push/pull by user). Codex auto-loads
  AGENTS.md; Claude's CLAUDE.md (outside repo) now says git pull + read SHARED_NOTES at session start.
- AGENTS.md step 0 added: git pull first; ask if prompt branch != sim/dev. Pushed. (My earlier Codex prompts said
  johnny/dev by mistake; Codex committed 4d59ec1 and 565d4c7 straight to johnny/dev.)
- 565d4c7 (Codex): global costmap obstacle layer + periodic replanning — config gap closed.
- docs/TASKS.md task board added (Open / In progress / Waiting on Johnny J0-J10 / Done). Claim-then-push rule,
  own rows only. AGENTS.md step 4 + CLAUDE.md point to it. Pushed.

## 2026-11-30 — Game strategy agreed
- Johnny approved the Events 3/4 strategy in ETE-4851-Project/docs/STRATEGY.md (commit 89d0afb): no Hunter perimeter
  sweep, intercept instead of chase, Evader picks escape side away from Hunter, Trading Post 24-order planner +
  short undock. Beeper hardware (J11) and top speed (J5) are now the top real-car blockers.
- 2026-11-30: Johnny added Hunter shot ladder (re-fire as gap closes) and blocked-post fallback (beep at entrance). In STRATEGY.md, c1ee555. Beeper hardware coming soon.
- 2026-11-30: Corrected strategy timing with speed test #1 (1.64 m/s, not 0.225). All 4 posts fit (~1.5-2.5 min). Undock 0.25 m (wheels at corners). Grass speed still to measure.
- 2026-11-30: Wheel confirmed 4.25 in = 108 mm DIAMETER (all repo files already correct). Event 2 plan added to STRATEGY.md: 100 % launch (user: little slip in teleop), camera lane-follow front-steer uphill, brake to just cross tape, reverse return with rear-axle steering. Open: 1.64 m/s at 108 mm needs ~290 RPM > 200 RPM rated 50:1 -> check gear ratio label.
- 2026-11-30: Drive motors on the competition car are 37D 24V 10:1 WITH encoders (640 counts/wheel rev, ~1886 counts/m). 50:1 no-encoder only for Tug of War. Resolves the 290-RPM mismatch. README, INTERFACES, SHARED_NOTES updated; robot_geometry.json left alone (fingerprint -> sim rebuild), deferred to the lock-angle rebuild. Open: 1.64 m/s is ~29 % of the ~5.7 m/s no-load speed -> is '100 %' really full duty?
- 2026-11-30: Wheels-off 100 % test: front 10,500 / rear 10,400 counts/s = ~984 / 975 RPM (rated ~1000 no-load) -> full duty and full no-load voltage reach both motors. On ground 1.64 m/s = ~3,000 counts/s (29 %) -> loss appears only under load: voltage sag under current OR drivetrain/tire drag. Next: multimeter on-ground runs (battery / driver B+ / motor M+) + luggage-scale tow test.

## 2026-11-30 — Tailscale set up (Pi has a fixed address on any network)

- Campus DHCP keeps changing the Pi's IP (seen <IP>, <IP>, <IP>, <IP> on eduroam).
  Decision: use Tailscale instead of looking up the IP each time.
- Pi = <PI_TAILSCALE_IP>, laptop `<laptop>` = <LAPTOP_TAILSCALE_IP>, both on Johnny's Tailscale (GitHub login).
  Pi is Ubuntu 26.04.1. Teammates get access by Share from the admin console (not by sharing the login).
- Start command: ssh -t -L 8006:127.0.0.1:8006 <pi-user>@<PI_TAILSCALE_IP> "bash ~/ETE-4851-Project/johnny/start_all.sh; exec bash -l"
- Laptop key ~/.ssh/id_ed25519 (<user>@<laptop>) is in Pi authorized_keys -> no password for SSH (sudo still asks).
  Note: Claude's Bash HOME is <bash home>, so pass -i ~/.ssh/id_ed25519 there.

## 2026-11-30 — FW9 drops Pi commands at 50 Hz -> dashboard now sends at 25 Hz

- Symptom: dashboard "Arming at zero" then immediate disarm. Board kept ARM=0; CMDERR 003 (CRC) / 008 (UART RX
  error) on ~60 % of lines even while disarmed. FW9 (Codex, 25 Hz telemetry + IMU remap) was never tested with arm/drive.
- Test (disarm-only frames, dashboard stopped): 50 Hz -> errors on every line; 25 Hz and 10 Hz -> 0 errors.
  Likely FW9's slower loop can't drain 24-byte frames at 50 Hz (FW7 could). Frame TTL 250 ms, so 40 ms is fine.
- Fix: command_interval .02 -> .04 in johnny/drive_dashboard/drive_dashboard.py and Updated Files/sensor_viewer/all_sensors.py.
  Copied to the Pi by scp (uncommitted on both laptop and Pi). After restart: CMDERR 000 on 119/119 samples.
- Open: robot_geometry.json command_rate_hz 50 -> 25 for the ROS bridge (asked Codex; geometry fingerprint).
- Also seen: start_all.sh prints "travel 430" defaults; the page re-applies its saved setup (was 350). J1 at 400.

## 2026-12-01 — Notes shared to the repo for the desktop (redacted copy)

- `sync_notes.sh` (outside the repo, holds the private patterns) writes redacted copies of NOTES.md and CLAUDE.md to
  ETE-4851-Project/docs/claude_context/. Removed: IPs (127.0.0.1 kept), Tailscale IPs, Wi-Fi/hotspot names, laptop
  name, Windows user paths, Pi user/hostname. This file stays the master; run the script + push at the end of a session.
- Desktop needs its own Tailscale login (same GitHub account) and its own SSH key on the Pi.

## 2026-12-01 — Overnight autonomous session (Claude, Pi on charger via Tailscale)

- J0 Pi smoke test PASS (Lyrical, Nav2 1.5.2). Codex's tuning target version matches the car.
- Built `ros2_ws/src/robot_hardware` (real-car base node: cmd_vel -> measured throttle map + 0.3 s ramp, 4WS steering,
  odometry, IMU, 0.5 s watchdog, LiDAR safety reflex, heading hold), `robot_bringup` (EKF + launch + replay tool),
  `robot_perception` (LiDAR tracker). All run on the Pi DISARMED: /scan 10 Hz, odom/IMU/EKF 25 Hz. Nothing was armed.
- Decision: EKF fuses IMU yaw differentially (turn rate), variance 0.001. Evidence: J1 circles show H turns at a
  constant rate per metre in all directions (+-5-10 %), so H is mostly gyro while driving; J3's error was the compass
  dragging it while standing still. FW10 (gyro-only) is now "better", not blocking.
- Decision: heading hold kp 2.5 ki 1.5 (offline plant with measured drift; settles even at 0.5 s steering lag).
  Dashboard toggle added, off by default. Revisit after J6.
- Data confirms D (+1) = right turn -> steer_left_sign -1 correct. LiDAR mount on the Pi = roll pi + yaw pi
  (yaw from ~/robot_nav_calibration.json); base node, dashboard and TF agree.
- Cameras are not a bottleneck: 28.6 fps, 9 ms frame age, 1.5 ms line step. Rear camera missing on USB (J17).
- Test recordings copied into the repo (johnny/test_logs/2026-11-30_outdoor, gzip). J2 replay through the new
  odometry: within 0.15 % of the tape.
- start_all.sh: NO_DASHBOARD=1 (frees the serial port for ROS). Morning checklist: docs/NEXT_TESTS.md.
- Process note: copy code to the Pi with git push/pull only (scp from Windows gave CRLF -> merge conflict).

## 2026-12-01 — Drivetrain recorded; tug of war (Event 1, Friday)

- Johnny: tire OD 0.108 m (measured), 30T/8T axles front+rear, 10:1 motors (50:1 for tug). Recorded in
  johnny/config/drivetrain.json so he doesn't have to repeat it. Corrected the record: measured 5,783 counts/m is
  reliable, but parts predict 7,074 (unexplained 0.82x) -> J15 10-turn count. Not "normal/settled".
- Tug: traction-limited by ~10x (0.35 A per motor at slip), so "run motors to failure" is moot; weight is the lever.
  Decision: opposite-phase heading corrections (yaw), not crab. Weight low, centred, slight bias away from the rope;
  low hitch. Program johnny/tug_of_war/tug.py runs standalone (dashboard's encoder stall stop and browser lease would
  kill a 50:1 pull). Pushed a broken tug.py once (344e354, fixed 91c25aa): only push after tests pass.
- Desktop does not need Pi access for sim work; SVM/VM Platform were for WSL (Codex's Lyrical env).

## 2026-12-01 — Game adapter, beeper, J10 tools (Claude, overnight part 2)

- Codex's event_runner refuses to run without sim time -> asked Codex (TASKS) for a wall-clock real-car mode. On our
  side: robot_bringup game_adapter + game_car.launch (map->odom from start pose, tracker in map, 25 Hz observations,
  /game/start + /game/hit_confirmed services). Full chain run on the Pi disarmed: OK after fixing the tracker's TF
  timing (EKF pose lags the scan stamp -> newest pose if <= 0.15 s old).
- Beeper: beeper_node via gpioset on GPIO17 (physical pin 11); dry run by default until J11 wiring.
- J10: car drives the square itself on EKF only (square_drive.py); tape distance to the mark = EKF error. Chosen over
  teleop_twist_keyboard (key-repeat delay > 0.5 s watchdog -> stutter).
- Event 2 lanes are 60 in (1.524 m) concrete tiles, camera 8 in high (Johnny). Lane follower not started: plan is a
  self-calibration from one frame of a straight lane (known width + height). STRATEGY says 4 ft -> needs fixing.
- Process: killing background ROS launches from SSH needs the launch's own process group (kill -TERM -- -PGID);
  pkill patterns must not match the SSH command line itself.
- Installed numpy + opencv-python-headless into the laptop's user Python for offline tests.

## 2026-12-01 — IMU pull test, race contract
- j4c turn-hold: no compass pull (drift <= 0.5 deg per 2 min hold, mag CAL 0). FW10 IMU part dropped.
- Event 2 split: Codex = sim course + race_runner; Claude = /race/lane detector + /drive/steer_mode. Contract in INTERFACES.md.
- Pi SSH from Claude: `ssh swerve` alias (Git Bash HOME differs from the Windows home; alias uses the Windows key).
- Lane detector (b374a1e): ground-mapped dark pixels + direction search; tests synthetic only. Finding: focal length
  scales tape distance/heading but not lateral offset -> J19 needed for the brake point. Steer modes in base_node:
  single axle = half the yaw rate per angle; reset to 4ws on disarm. Pi went unreachable (SSH timeout) right after.

## 2026-12-02 — Front = LiDAR end
- Cameras were labelled backwards; swapped devices everywhere in johnny/ (Updated Files/start_cameras_640.sh left as legacy).
- Dashboard loads drive_setup.json at start (no more hand-flipping motors). J19 front: f 499 px, tilt 10.7, horizon 85.
- Mock lane measured ~1.3 m wide vs 60 in intended: re-measure. S1 servo physical end unverified.

## 2026-12-02 — Event 2 demo day
- Field: 19 tiles x 59.5-60 in, 10 ft rise -> course ~28.84 m (assumed tapes at tile ends), ~6 deg.
- Race on the real car runs with LiDAR safety OFF (reverse cap 0.4 m/s + slope = obstacle); human on Ctrl+C.
- race_car.launch.py + johnny/race/race_go.py (2857302); staged speed_fraction 0.25 -> 0.5 -> 0.75 -> 1.0.
- Night: tile seams invisible to the lane detector (contrast, not brightness). Blind runner (43b673d) completed
  50 % 75.8 s and 100 % 37.8 s. J12 closed (no shift at 100 %), J13/FW10 dropped.
- Camera integration + race finishing handed to Johnny's teammate's Codex (sim/dev), incl. robot_perception
  lane.py (Johnny authorised). Claude stays off lane.py meanwhile. Frames first: J21 capture_lane_frames.py.

## 2026-12-03 — Motor mount FEA setup (V5 Motor Mount, ASA)

- Johnny: drivetrain is motor D-shaft -> driveshaft -> double cardan -> differential. Torque reacted through the 6 motor
  face screws into the mount. Mount is 3D-printed ASA, slots onto the top + side faces of the 20x20 chassis extrusion,
  motor diagonally offset. Size for the 50:1 tug motor (worst case).
- Read from V5 Motor Mount.stl (STL frame, mm): flange 2.0 mm thick, tilted 15 deg; 6x M3 clearance (3.5-3.6) on a 31 mm
  bolt circle (Pololu 37D pattern), centre ~(17.2, 6.7, 18.5); motor axis dir (-0.259, 0.966, 0), body on +dir side.
  Extrusion occupies x[-20,0] z[-20.8,-0.8]. Chassis bolts: 2x M5 (5.4) top at (-9.7,-25.2), (-10.0,9.0); 1x M5 side at
  y 11.1 z -10.8. Top plate 2.8 mm. Motor body clears extrusion top by ~0.8 mm. Part volume 17.3 cm3.
- Load cases: A stall 2.45 N*m about motor axis (gearbox 250 kg*mm instantaneous cap); B shock 10 g on ~0.19 kg motor at
  CG ~30 mm from face (~19 N, ~0.56 N*m bending on the 2 mm flange); C = A+B. Hand check: 26 N per M3 screw, ~4 MPa
  bearing -> torque case is mild; shock/bending of the thin flange is the likely governing case.
- Pending: G-code (layer direction, walls, infill), motor mass check, which FEA tool, whether the motor rear is supported.
- 2026-12-03 FEA RESULT (own voxel hex8 FEA, 0.5 mm, files in ETE-4851-Project/hardware/mechanical/fea_motor_mount/): STL flange is 2.00 mm, not 3 mm as Johnny
  remembered; G-code infill paths agree. Printed on the big diagonal rib face (build dir in STL frame (0,0.683,-0.731)),
  PolyMaker ASA, 3 walls, 15 % adaptive cubic, 0.2 mm, 10.8 g (model 11.7 g with walls solid + infill at 5 % stiffness).
  BCs: M5 washer rings fixed, rest of extrusion contact compression-only (iterated); load via 6 screw zones (RBE3).
  Worst case (2.45 N*m stall + 10 g bump), averaged over 1 mm: von Mises ~13 MPa, across-layer tension ~6 MPa;
  single-voxel corner peaks ~20 MPa. Hot spot: flange lower edge under the lower screws where it meets the block.
  Motor CG moves <= 0.4 mm, flange tilt <= 0.6 deg. Verdict: SF ~3 vs typical ASA (~40 MPa XY / ~20 MPa Z), ~1.5 if
  the coarse mesh under-reads bending by 2x. Normal driving loads are ~1/8 of this. Design left unchanged (user's call).

## 2026-12-04 — Tug test: 15 lbf pull before slip
- Johnny: robot pulled ~15 lbf (66.7 N) before the wheels slipped. Split evenly over 2 axles: 33 N per axle -> 1.80 N*m
  at the axle -> 0.48 N*m (~49 kg*mm) per 50:1 motor, ~0.53 N*m / 54 kg*mm allowing ~90 % axle-gear efficiency.
  Current ~0.7-0.8 A per motor. Motors at ~20 % of stall and ~half the 100 kg*mm gearbox continuous rating.
- Traction-limited, not motor-limited. 66.7 N at 3.9 kg would need mu ~1.7 -> robot was probably heavier (ballast)
  or the scale caught a jerk; weight during the test unknown.
- Headroom: 25 %-of-stall-current guideline ~17-18 lbf sustained; gearbox continuous ~30 lbf (short bouts, ~1.4 A);
  stall ~70 lbf (seconds only, burns motors). Getting more pull needs weight or grip. 30 lbf at mu ~1 needs ~13.6 kg.
  Motor mount at 15 lbf sees ~20 % of its FEA stall case; at 30 lbf ~40 % -> fine.

## 2026-12-04 — Event 3 2D sim (laptop = Evader, desktop = Hunter)
- simulation/match2d: ROS-free head-to-head of the real Hunter/Evader classes; batch win rates; render.py 10 s video.
- Evader defaults changed: hide_offset 1.0 m, hide_pick farthest (sim: 8 -> 16 % wins, contacts 89 -> 6 /100).
- Hunter issues handed to desktop via SHARED_NOTES + TASKS Open row; hunter.py untouched here.
- 2026-12-04 overnight: Evader v2 committed (3251cc6): sim scorecard 12.1 -> 21.2 %. Rule decision: in the
  stationary minute flee only when discovered (Hunter approaching >= 1 s or < 2 m). Hide gap 0.25 m from cover
  because Nav2 inflation is 0.45 m. Next: LiDAR-at-front sim + hide poses that keep the approach in view.

## 2026-12-04 — Ballast case (side of car), preview v3 before SolidCraft
- Files: OneDrive .../Mech Hardware/Ballast Case/preview_v1-3.html (low-poly three.js previews). Photos/sketches in
  .../Mech Hardware/Pictures/Ballast.
- Weights: 16 oz = 31 dia, 12 end, 108 with eyelets (body ~92). 12 oz = 30 dia, 10 end, 93 with eyelets, body 74.
- Layout: weights lie side by side across the case. A = 16|16 (68 W), B = 16|16|12 (12 oz in a 3rd lane, ~99 W).
  Width limit 68 dropped for B; M5 holes stay at x=0, 88 apart, in both.
- M5 socket-head bolts go through the case and the rail, with a nut behind. The bolts sit in the centre posts, in a
  10 mm bore down to a 5 mm seat. Bed 256x256x260.
- Height minimised (~31 mm): cover is a frame with windows so weights rest on the rail; roof has 16 mm windows.
  Posts have 1 mm chamfers, drop 1.5 mm into cover sockets, and are tied by roof bridges + gussets. Outer edges
  chamfered 3 mm.
- v4 (compact): the weights are 0.2 apart (16 oz centres x=+-15.5, 12 oz at x=46.2). The outer wall tapers from
  y=37 to the ends, and the end tops slope down from y=37. The B footprint gets large cut corners on the 12 oz side.
  The 12 oz now has 16-style supports: a post on each side at its taper, joined by a roof bridge arching over it, at
  y=+-28. The separate end-stop wall is gone. Sizes: A 67 x 113 x 31.3, B 97.2 x 113 x 31.3.
- 2026-12-04 final CAD (SolidCraft, not parametric). Built from v4 with these changes:
  - B gets 2 more M5 holes between the 16 oz and 12 oz lanes at (32.5, +-44), each in a 16 mm round post.
  - All 4 bores are 11 mm, from the top down to a 5 mm floor, with a 5.1 mm through-hole.
  - The end slope now starts at y=+-40 (was 37) so the 3 mm chamfers build.
  - The kernel's chamfer tool failed on the sloped faces, so the outer chamfers are 45 deg planar cuts.
  - Files: OneDrive .../Mech Hardware/Ballast Case/print/ (STL, 3MF laid on print faces, STEP, .sc).
  - Hood prints roof-down and needs supports under the sloped ends; the cover prints flat.
- 2026-12-04 rev 2 (hide the weights): no openings. The underside of the top is recessed to leave a 1 mm skin over
  each weight, and the cover top is recessed 2 mm to leave a 1 mm floor under each weight. Height 31.3 -> 33.3.
  A 3 mm wire hole goes through the -y left angled corner wall at z=8. The print/ files are overwritten with rev 2.
- 2026-12-04 Evader v4 (9ed250e): Johnny wants the Evader to react on the first clear sighting of an approaching
  Hunter and use cover as an obstacle (drive around the far side of the block). Implemented as 0.3 s discovery +
  steering backout + grid escape planner; scorecard 26.7 %. All Evader versions + numbers: docs/EVADER_TUNING_LOG.md.
- 2026-12-05 Evader v5 stall mode: built and measured, NOT adopted (stall=False default = v4, 26.7 %; v5 22.9-23.8 %).
  Open rules question for Johnny: may an Evader that left its hide undiscovered park again elsewhere?
  (stall_hold_undiscovered knob). Details: docs/EVADER_TUNING_LOG.md v5.
- 2026-12-05 Evader v6: opponents are all differential drive (3 slower with LiDAR like ours, 1 faster with front
  180 LiDAR + stereo). Match-day: vs the strong team evader_leave_mode=early (patient significantly worse in sim);
  vs the 3 typical teams patient (Johnny's preference; equal to early in sim). Opponent numbers in match2d
  OPPONENTS are guesses until measured. Details: docs/EVADER_TUNING_LOG.md v6.
- 2026-12-05 Evader v7 part 1 (4564e94): deployment give-up fixed. Johnny's U-pocket hide (reverse in, nose out)
  built as pocket_hide, OFF by default: never vs the strong team (1/120 when it checks posts); vs the typical teams
  only if practice shows they drive out to the posts (57 vs 26/120 in sim). match2d posts were turned 90 deg, fixed.
- 2026-12-05 Evader v8 (3d0eb5a). Johnny's rule answers: after the stationary minute the Evader may go undiscovered,
  and it MAY stop and hide again on the way to the safe zone (closes the v5 stall_hold_undiscovered question).
  We won't see other teams' strategies before match day. Decisions: leave early vs everyone; evader_v8 on vs the
  3 typical teams (held-out sim 32 -> 49/120, p = 0.003), off vs the strong team (22 -> 17, n.s.). Sim: only 3/190
  losses are from behind, so the juke rarely applies; the gain is stealth/wide routes. Next: circle_slip.py on grass.
- 2026-12-05 v9 corner-break PLAN (not started, Johnny: "update the plans but don't execute"): rear camera judges
  the chaser's range/closing; normal v8 evade when far, arm the sharp turn when it is clearly advancing; any block
  or post corner, any edge/angle; test against the worst case = a Hunter that leads its aim (covers pure pursuit).
  Plan: EVADER_TUNING_LOG.md "v9 plan"; Open row in TASKS.md.

## 2026-12-06 — Tug scaling to a 20 lb robot
- Johnny: at ~9 lb the robot towed 4 cinder blocks + a wooden caster dolly (with the earlier 15 lbf before slip).
  Implied starting resistance ~15 lbf / ~160 lb load ~ 0.09 (plausible for small casters).
- Traction scales with weight: 20/9 = 2.2x -> ~33 lbf, ~9 blocks + dolly (robust to block 28-37 lb, dolly 10-20 lb).
- At 33 lbf each 50:1 motor needs ~1.07 N*m (~109 kg*mm, ~1.5 A): just over the 100 kg*mm gearbox continuous
  rating, well under 250 instantaneous -> at 20 lb the robot becomes motor-limited, not traction-limited. More weight
  won't buy more pull. Short bouts only; mount at ~45 % of its FEA worst case.
- 2026-12-06 Evader v9 started. Merged desktop's sim/event3 (Hunter close pursuit + realistic scan LiDAR in match2d)
  into johnny/dev (71b1c46). Decisions: keep desktop diff-drive model; v9 "lead"/"pursuit" Hunters = hunter.py
  close_lead_s -1 / 0 (no new Hunter needed). Step 0: block_fit + 180 deg scan turn at the origin (default on; off
  for forward-only QA). New baseline "v8.1" held-out 28.3 % (typical 40.0, strong 16.7) on `scorecard.py --match-day`;
  old v0-v8 numbers not comparable. Next: rear camera sim model (step 1), chase suite.
- 2026-12-06 Evader v8.2 (36aee0f): Johnny's pinwheel rules (20 ft, coin flip). Decision: hide_pick=random (draw
  among good blocks) + place car facing AWAY from the drawn hide (scan turn turns it round) = same win rate as the
  fixed hide (69/43 %), unpredictable, rule losses 12 -> 3. Found sim bias: Hunter always spawned facing +x
  (hunter_spawn_yaw=None now randomises). 20 ft radius still best with the fixed sim. event_node params not ROS-tested.
- 2026-12-06 Evader v9 step 1, sim part (d46c332). Merged desktop's sim/event3 pinwheel Hunter work (9bd570f).
  match2d RearCamera (rear_cam=RearCamConfig(), off by default; detector numbers guessed until a bench test).
  New pinwheel baseline 66 / 35 % (was 69 / 43 % before the desktop's late centre guard). Camera on / ideal: no
  change (p = 1.0). Reason: 121/124 hits have the Hunter ahead or beside us (cut-off intercepts); 3 are from behind.
  Open question for Johnny: arm the corner break on a Hunter closing from ahead / the side (front LiDAR), and give
  the chase suite cut-across starts? Rear-camera detector for the car moved down the list.

## 2026-12-07 — Tug of war demo
- Tug demo: physical rear (rope end) locked, physical front steers = `--steer-mode rear` (board S1 = physical rear).
  Only in the tug programs; dashboard WASD / ROS unchanged.
- Servo centres stay 1500/1500 (Johnny: no trim saved). "Front not turning / rear slanted" was swapped signal cables.
- Result: heavy config 20.4 lb pulled 515 lb = 5 cinder blocks + teammate + iHerb green automation robot (johnny/test_logs/2026-12-07_tug_heavy, 34e35d5).
- Dashboard `start_all.sh --tug` shows heading from ~/tug_status.json. Windows PowerShell has no `swerve` ssh alias:
  tunnel = ssh -L 8006:127.0.0.1:8006 <pi-user>@<PI_TAILSCALE_IP>

## 2026-12-07 Lidar plate stiffness: box-section spine concept
- Lidar Plate.stl is only 3 mm thick (65 x 160, z 110-113). It sags because the plate overhangs the front posts out to the plywood bolts at y=+/-70.
- Concept: one printed spine (4 mm deck, two 3.2 mm webs 30 mm tall at 30 mm spacing, 10 mm top flanges) replaces the plate and the plywood. Sockets are reused unchanged. Cameras go on end walls, raised 1 in, rear one moved 1 in back. Lidar hangs under the deck on the old 43 mm M2.5 square. Two zip-tied red braces run from the front tubes to the deck.
- Viewer: ETE-4851-Project/hardware/mechanical/lidar_spine/ (index.html + lidar_plate.json), artifact https://claude.ai/artifact/PTuNtobd2jdsTffHVHcvbR. Not committed yet.
- Update 2026-12-07 (v2): the real failure is the sockets rocking (scissoring) about X, so the plate flexes between the posts. Fix with minimum filament: a keel on each side under the plate (2.4 mm web plus a 5 mm square rod along its bottom edge, 16 mm deep, at x = +/-24.1 from the centreline, y +/-33), joining front and rear sockets. About 70x stiffer for ~9 g. The cameras mount by their single top screw (dia 5.4 hole in a 12x8 boss), so they hang under raised pads (+25.4 mm), and the rear camera moved 1 in back. Ribs only on the front and rear arms. End walls dropped.
- Update 2026-12-07 (v3): added cross keels between the left and right sockets at y = +/-36 (max 16 mm deep, since the sockets have no wall below z = 94 on that line). Keel ends now follow the socket wall measured from the mesh (wall exit minus 0.8 mm), and every keel end was verified inside the socket solid. The lidar hangs on M2.5 brass standoffs (slider, default 15 mm). Front gussets tie the arm to the tubes with a zip-tie saddle (Johnny's green sketch), replacing the separate red braces.
- Update 2026-12-08 (v4): Johnny chose cameras upside down on top of the arm tips (rotate the image 180 deg in software) so the part prints deck-top-down with no supports; nothing rises above the deck. Camera tabs: 26 wide, 6 thick, R8 corners, 4.1 mm through-hole for an M4 into the camera's top insert, 12.6x8.4x2.5 pocket for the boss. Camera centre about 33 mm higher than before. Gussets: flat 2.4 mm plates in the plane through the front tube axis, parallel to y. They sit 0.3 mm off the tube with two 5.5x2.2 zip-tie slots (no sleeve), meet the deck at x = +/-19.5, and lean 20 deg from vertical when printed. Top ribs and raised pads removed; shallow ribs (standoff - 2 mm) under the deck over the lidar instead.
- Update 2026-12-08 (v5):
  - Keels are now flat 4 x 16 rectangles with a C0.8 chamfer on the bottom edges, about 67x stiffer vs 71x for web + rod. The side keels get inspection windows (R2 corners, sides at 45 deg so they print without supports, 6 mm strip below), still about 57x.
  - Ribs over the lidar kept: without them a 5 g bump tilts the scan plane about 1 deg, with them about 0.03 deg, for about 7 g.
  - Gusset window has R4 fillets. The rear corners taper from y = -52 to the camera tab.
  - Camera mounts: just a 4.1 mm hole for an M4 into the camera's thread, no pocket or thickening. They tilt 20 deg down. Open choice: an upside-down camera on a tilted tab (needs small supports under the tabs, about +31 mm height) or an upright camera under a 20 deg wedge (no supports, no image flip, about -4 mm height).

## 2026-12-08 — 12 V COB LED accent strips
- Strips: FreeBeam 12 V COB 5 mm 400 LED/m, cut to 2 x ~8 in (~0.4 m total, ~3-5 W, ~0.35 A at 12 V, <0.25 A from 6S).
  Colour advice: golden yellow over cold blue for daylight (eye sensitivity ~0.76 at 590 nm vs ~0.1 at 470 nm).
- Power: Johnny wants them on whenever the battery is plugged in (no switch). Plan: tap the 6S on a motor-driver branch
  after its fuse, own 1-2 A inline fuse right at the tap, LM2596 CC/CV module (7-35 V in) set to 12.0 V before the
  strips are connected, CC pot at max, pots sealed. Load is ~2 % of a motor branch; only risk to the motor is an
  unfused short in the LED branch blowing the motor fuse.
- Reminder: always-on means a parked car with the XT60 plugged in slowly drains the pack. Unplug after runs.
- Update same day: INA219 is no longer in the system. LM2596 input must be on the supply side (parallel to a driver's
  B+/B- or the UBEC input, best at a splitter port), never on a driver's motor output (PWM, reverses) and never after
  the 6 V UBEC (buck can't step up). The 15 A main fuse protects the main harness, not thin LED wire, and an LED-side
  fault would blow it and stop the whole car, so keep the 1-2 A fuse at the tap.
- Update 2026-12-08 (v6):
  - Keels have a bottom flange again: 2.4 mm wall, 8 x 2.5 flange, 45 deg chamfer from wall to flange so there's no overhang printed upside down, C0.8 on the flange edges.
  - Keel ends are traced through 1 mm mesh slices (keel_ends.py in lidar_spine/). An end stops 0.8 mm before the bore inside the socket wall, 2 mm from the tube in open air, and never passes out the far side. This fixes the cross keel grazing the tube; min clearance to the exposed tubes is 1.6 mm (box-sampled).
  - Cross keels moved from 36 to 40 mm from the post centre, where the socket has wall over the full keel depth.
  - Plate cut-outs: centre, front (behind the gussets) and rear, kept 4 mm+ away from the socket tops and keels.
  - Gusset window corner radius (default R10) and size are adjustable. Lidar holes are 4 x 2.8 mm on the 43 mm square.
- Update 2026-12-08 (v7):
  - Gusset window now uses true circular fillets of one radius (R10 default, clamped to fit) and an even rim (7 mm, 9.5 mm along the tube for the zip-tie slots).
  - The keel flange chamfer is drawn as a real 45 deg slope; the earlier stepped look was only the viewer.
  - Old centre holes kept: 4 x 2.8 on the 43 mm square and 4 x 2.3 (opened from 2.1) on the 12 x 20 pattern. Lidar Plate.stl has no centre slot. The centre cut-out is now a slot between the small holes (+/-16.9 x +/-5.85).
- Update 2026-12-08 (v8):
  - Buzzer mount (12 dia x 9.5 buzzer, pins 7.6 apart) on the centreline at y = -77 from the post centre: 12.2 mm press-fit hole through the deck, opening up and flush with the deck top. A 2 mm sleeve runs 8.1 mm below the deck, with a 4 x 1.6 mm bar across the bottom (left-right) for the buzzer to sit on; the pins pass either side for the wires.
  - Dropped the 43 mm square of 2.8 mm holes; kept the 12 x 20 pattern at 2.3 mm and the centre slot.
- Update 2026-12-08 (v9):
  - Johnny says the browser settings are essentially final. The page now has a "Save for Claude" button that writes them to the artifact db at settings/final (read with db_get) and a Copy settings fallback. Once read, bake them in as DEF and write lidar_spine/final_settings.json.
  - Front camera moved onto a V-fold in the arm over the lidar: 20 deg down for 16 mm, then back up, deck thickness throughout. Camera upside down on the down leg, M4 through a 4.1 mm hole 5 mm from the leg start. Mount it before the lidar. The front tab is gone, so the arm now ends just past the lidar.
  - Gusset window is now a triangle (three long edges, even rim) with a correct uniform-radius limit (about R12 max at the defaults). The slider label shows the radius that actually fits.
- Update 2026-12-08 (v10-v13):
  - The real camera case (Camera Case Front.stl) has a 12.1 x 7.9 mm foot at its bottom, tilted 10 deg, with a 5.4 mm M4 insert hole square to it. The cameras sit upright (no image flip). The 20 deg mount minus the 10 deg foot tilt makes the lens look 10 deg down. The viewer places the decimated case (camera_case.json) and checks every vertex against the ramp, deck, wall and tab; it sits flush on both mounts with nothing interfering.
  - Front pocket per Johnny's sketch: 16 mm wide (only the foot, +/-6 mm, dips below the deck top). Ramp 12 mm at 20 deg, 3 mm floor, wall at 60 deg. Ramp, floor and wall are one deck-thickness plate with side walls, so the underside at the bolt is parallel to the ramp. Bolt hole 4.2 mm square to both faces, M4 x 8.
  - Front camera bolt moved to +7 mm ahead of the lidar centre (was -8): the pocket ends 3 mm inside the arm front edge, the case clears the front lidar screw heads by about 6 mm, and the arm edge is about 73 deg below the view centre, out of frame. The narrow pocket passes between the lidar standoffs.
  - Rear camera upright on the 20 deg tab; the under-wedge option was removed.
  - Settings still not saved by Johnny (db settings/final empty). SolidCraft build pending: the headless session is empty, and the app wasn't running.
- 2026-12-08 FINAL: built in SolidCraft (headless) from the saved settings (db settings/final, copied to lidar_spine/final_settings.json; front corner fillets R3 per Johnny).
  - Files: lidar_spine/cad/ (sensor_plate.sc/.step/.3mf/.stl, assembly-position STL, build_solidcraft.py, README).
  - Sockets rebuilt as loft (pad ellipse 21.1x31.3 at z 110.5 -> measured 15.8x24.8 at z 106 -> dia 12.8 ring) plus a dia 12.7 boss and a dia 8.5 bore; within 2% of the original socket volume.
  - Checks: watertight, 67.2 cm3 (~85 g PETG solid); tubes clear; camera case flush on both mounts with zero overlap.
  - Not committed yet.
- 2026-12-08 evening (laptop, rows from the desktop master planner):
  - Evader stationary minute: "Hunter heading at us" now also needs >= 0.25 m/s and >= 0.25 m of range closing (5cf026f); a still Hunter's track picked up our odometry creep as velocity. League neutral.
  - Every LiDAR assumed 12 m in match2d; Evader typical profile told hunter_range=12 (81/84 % vs 66/63 %), strong left as is (56f76ff). Open: typical open hide 11-13 m was chosen vs a 6 m sensor.
  - Event 4: LiDAR U-post fit gives the Trader its tags on the real car (bd95111); post_localize (fits move map->odom) default OFF until a grass test. Fit window grows with odometry travel (d5b41cc). New LiDAR Wednesday -> re-check the fit on a real scan.
- 2026-12-09 sensor plate V3: Johnny edited holes in `Sensor Plate V3.stl` (OneDrive 3D Model folder); V3 mesh is now the master, the SolidCraft build is outdated.
  - Only the lidar mount, front camera mount and gussets may move (Johnny). Set 25.4 mm forward: yL 145.4, cbo 7.5 (camera rides with the lidar), yP 120.4.
  - lidar_spine/cad/v3_offsets.py edits the V3 mesh -> sensor_plate_v3_moved.stl / _print.stl (263 mm long, 74.0 cm3). The slider page now shows V3 with only these three sliders; saves go to db settings/v3.
  - When the plate is fitted: re-measure lidar x (johnny/config/lidar_mount.json x_m, now 0.1397) and the front camera geometry.
  - lidar_spine/ still not committed.

## 2026-12-10 03:30 — laptop planner (Johnny home)
- Today's grass logs (crab with James's Claude) NOT pushed yet; Pi offline. Asked James to push first (TASKS row 9e9e38e).
- reginald (desktop "MPPI advantage") = R1 Event 4 heat time (DOCK-only 0.21 floor, faster other slow moves), R2 read pass planner v5 bench 1210-032213 + Evader s6000 comparison, R3 J40b/J40c crab logs when pushed.
- Codex C10 done (sim/dev 4d8e5b6): floor+reflex E4N no traffic 274 -> ~183 s; traffic 4/4 heats contact, 0 trades -> James overnight.
- Codex C11 ended out of credits, left unowned (not Friday).
- Local johnny/dev has 2c5b7b2 (same TASKS row) + staged WIP from another session; pushed via a scratch worktree instead.
- 03:40: Codex (~9 % credits) -> C12 (C10 native traffic contact cause, harness-only, sim/dev; TASKS 6b0868c), started by reginald; reginald takes C12 over when Codex runs out.
- 03:50: resumer checkpoint 93298f0/3239899 on sim/event3: Evader typical stays best vs strong_hybrid (s6000 35/60, s5000 27/60); cam-cone lever no effect. v5 bench output -> johnny/test_logs/2026-12-09_pass_planner/summary_v5.txt (reginald reads). Resumer safe to /clear.
- 04:00: Johnny: crab dodge v5 ON for the Friday Trader (sim/event3 3dbe418: SHARED_NOTES + TASKS row; old 'stays OFF / J42 cancelled' superseded). reginald: launch arg trader_crab_dodge (default false), bench do-no-harm gate, runbook line, J42b. The decision itself was not in the repo before 04:00 (only v5's scope).
- 04:15: Johnny: crab safe to switch on (car holds heading on grass) -> Friday E4 line trader_crab_dodge:=true allow_crab:=true; arg default false = kill switch. Laptop T2 (new terminal, autonomous-ground-vehicle-18?) = docs/FRIDAY_CARD.md + review crab diff. Asked hollerith to checkpoint before /clear.
- 04:45: merged sim/event3 -> johnny/dev bb6cd5e (crab dodge 8e55f46 reviewed at merge level, 20 tests). Johnny's 7 ground rules -> SHARED_NOTES 04:45 + TASKS (f9dd20b): rear-camera reverse guard (reginald, default off, 3 s max hold), stuck-post bench (hollerith). Laptop T2 session -18 not reachable (ended?).
- 05:10: confirmed 25 s wait + wait_clear 3 m best (wait_estimate failed); rear guard = sim-trained detector on rear cam w/ ground-plane range; race already fuses rear cam (lane_filter); over-block camera bench re-run with raised cameras queued; Thursday test day plan NEXT_TESTS (961fa0b), Johnny on campus 10:00-sundown.
- 05:30: Johnny asks 25 s vs 8 s at 1.5 m/s -> hollerith bench (65cc302); T-bone/crossing guard row for laptop T2 (default off). Reminder: 12-09 wait bench ran Trader at 1.0 m/s; J31 peak 1.65 was at max_speed 1.5 setting; 1.5 turn failed 0.37 m (nut?), J44 retests.
- 05:45: T2 review of crab dodge 247aa6e: 5 faults (heat clock resets per leg, grass clutter triggers, can fail to end, no allow_crab check, card default ON breaks J38 test) -> reginald fixes first; crab OFF on car until fixed+benched; card default OFF meanwhile. Asked Johnny O2 Hunter max speed, O7 Trader --max-s.
- 05:55: hollerith: v5 bench 1210-032213 unpaired (rng2 shared tracker/LiDAR noise) -> paired rerun 1210-041329; raw: contacts off 9/v5 16/v5d 18, v5dn 6 timeouts (never without hold). Stuck-post beep NEVER fires (parks 0.49 m > 0.35 gate) -> TRADER_BLOCKED_CLOSE fix (default off). rng fix lands via reginald with clock fix.
- 06:00: crab dodge Friday gate set (planner): paired bench on reginald's fixed code, v5d routed contacts <= off (do-no-harm) AND struck runs <= off, no lost trades/timeouts; else OFF Friday. Told T2 (O9 = unpaired, rerun pending).
- 06:10: hardware final; crab re-tuned on Pi (per-axle/per-direction locks + trims, NOT in git -> push first Thu); LiDAR 230-270 deg; collision rule: DQ only if at fault, braking/evading = not at fault -> crossing guard always brakes (bf16ee3). Sent to reginald + T2.
- 06:20: Johnny: Hunter max 1.6 (J44 at 1.6, fallback 1.2), E4 heat 3:00 -> --max-s 190 (6f20b1b); T2 updates card/presets.
- 06:30: Johnny: crab dodge only on predictable rivals (all differential drive; CTRV/unicycle prediction, confirmed moving track), else brake (e87c117). Johnny's intent crab ON; paired gate still decides. Sent to reginald.
- 06:40: hollerith stuck-post fix TRADER_BLOCKED_CLOSE (scratch, default off): creep -> beep at 0.35 gate/first reflex stop -> normal undock+depart; old path also stalled in EXIT. Smoke: 3 trades + beep + exit 261 s vs baseline timeout. A/B 1210-043022 queued; paired v5 rerun 1210-041716. RNG patch -> reginald.
- 07:00: reginald: crab faults 1-5 + CTRV rule on johnny/dev 6aa701d (card OFF 621de3e); gate O9 running simq 1210-043718 (fri vs fri_crab); R1 NO arm passes (faster slow moves add struck runs) -> floor stays; rear guard bf06814 default off, A/B 1210-041014 running. T2 to re-review 6aa701d (check game_status elapsed_s exists on the real car).
- 07:40: hollerith DONE: TRADER_BLOCKED_CLOSE 3fc77c9 (default off) 39/40 vs 0/40, but beep median 234 s > 180 s heat -> next: attempt right after the wait if the blocker stayed still, then add to Friday line. Paired v5 diag (old code): v5d 8 vs 7 contacts, 15 vs 12 struck (narrow miss, n.s.); real gate = reginald 1210-043718. Occupied wait: keep 25 s; Trader stays 1.0 (1.5 = contacts 16->39). R1: no arm passes.
- 07:55: close-early stuck-post LANDED + ON in Friday line (1ef2f2f; 40/40, attempt median 121 s, exit 209 s; kill switch = card setting). hollerith next: Trader heat clock 180 s on the real car + time budget (sim traffic heat ~201 s > 180).
- 08:05: T2 re-review 9646a60: faults 1-5 fixed; NEW: stopped rival dropped mid-dodge (gap 3-4 cm), CTRV fit rejects noisy real tracks (21%/1% at 2/3 cm). Gate 043718 unrealistic (no noise, no stopping rivals) -> reginald fixes + re-gate with noise. Crab OFF. game_status elapsed_s exists on real car. Crossing guard now with session ete-4851-project-b2.
- 09:05: crab faults fixed a8773d4, realistic bench df6da15 (2.5 cm noise, 30% stopping rivals), realistic gate simq 1210-085404 (old gate passed: 5 vs 7, 10 vs 12). Card launch rerun 1210-085427. Rear guard A/B: contacts 4x fewer but 3 s cap -> backs into robot 15/20; planner decision: hold 10 s then reverse only while gap > 0.15 m (never back into a robot).
- 09:15: card headless launch clean, all 12 lines (01f1c36); rear guard v2 cf39999 (10 s hold, creep only > 0.15 m, 1.2 s clear to end hold); A/B 1210-090127 + realistic crab gate 1210-090136 waiting on desktop RAM.
- 09:35: realistic crab gate: passed except seed 103 (dodge toward an unknown block -> reflex stop -> follower never recovers, 333 s). Fix 90be57b (still tracks = obstacles), re-gate 1210-093201. Follower stall in front of still objects = Friday risk (recoveries OFF on car) -> hollerith A/B blocked_detour/backup on Trader line.
- 10:00: car Trader did not know 3:00 -> TRADER_EXIT_BY (795975b/0d23d25): 80/80 exit by 180 s (3 trades, median 159 s) vs 0/80. Planner DECISION: EXIT_BY=180 ON Friday line (hollerith adds to card/runbook/dashboard). Time budget: drive to prestage 73, departure 37, wait 25, dock 23, prestage->staging 18, undock 17. Recovery bench 1210-093831 running.
- 10:10: EXIT_BY=180 on Friday line (54ab74b): dashboard 'Exit by 3:00' default on; clock counts from our GO.
- 10:20: rear guard v2 A/B (445fc39): leaves -> 0/20 touches (was 20/20); never-leaves 19/20 still touch (creep, stale 2 Hz gap). Decision: MIN_GAP 0.30 if 0 touches, else no creep at all. Rear guard on Friday only if J41 rear detector works on Pi.
- 10:50: J40b crab PASS in git (b067093): CR9 -1.1, CL6 +2.7 deg. robot_geometry lock 17.42 = unmeasured guess -> measure turning circle today or revert. 5 V servo logic change -> recheck. James overnight done (steps 2-4: no traffic 4 trades ~180 s; traffic contacts = harness counter-trader); James prompt for Thursday native check given (cd1f80a).
- 11:00: EXIT_BY risk: exit decided nose-in at a post -> stuck (pre15 s12); hollerith fixing (decide only >2.5 m from opening) by 12:45. Recoveries (detour/backup) no gain -> off. Time cuts: xdep -0.9 s (no), pre15 struck 41->23 (rerun after fix). Realism exit180: 53x3, 24x2, 3x1 trades.
- 11:20: exit_by no-finish fix LANDED 5261dd2 (decide exit only >2.5 m from post opening). Car needs johnny/dev >= 5261dd2 for 13:00. test_trader_departure bound test fails since cd1f80a (likely lock 17.42) -> reginald.
- 11:35: crab gate re-run FAILED (5 timeouts, 10 trades lost: dodge plans on believed pose 0.1-0.4 m off, hits known block). Fix: inflate boxes 0.15 m, re-gate. Crab OFF for 11:45 slot. Rear guard: 0.30 still touches -> creep dropped (hold only).
- 13:35: decision (a): robot_geometry lock back to 15.84 (17.42 unmeasured; undock margin 5 cm vs 1.2 cm) until turning circle measured. Rear guard: no creep, hold while robot < 0.6 m behind (71046bc). Crab lock per direction 15.94 R / 16.85 L (dd91a7e). pre15 fails -> prestage 2.0 stays; Friday line 80/80 exit by 180 s, 64x3 trades. hollerith now reads car logs as pushed.
- 13:45: robot_geometry lock 15.84 restored ca43fce (undock 0.80 m, 5.9 cm clearance); crab locks 14.5 R / 15.3 L.
- 12:00: crab box-margin fix committed dbea64e (unbenched, crab OFF); 8-seed check waits on Johnny's go-ahead in reginald's session (desktop low memory). J33 frames: ROS subscriber on Pi gets no data, dashboard jpg needs auth -> asked Johnny to save front/rear.jpg from Chrome to Downloads.
- 12:30: cameras upright -> ROTATE default 0 (82eb0c9), Pi pulled + cameras restarted rotate 0 (Pi has a local merge af1298f to push). J33 rear: marks 1 m (345.1,220.2) 2 m (360.2,168.0); current cal error 7.6/21 cm; refit h 0.226 pitch 7.93 yaw -4.36 -> 2.1/5.6 cm, rejected (>5 cm). Need measured lens height + tape alignment. Frames in scratchpad; Pi /tmp/j33_rear_keep.png. NOTE: pkill -f pattern killed my own ssh — don't pkill by script name via ssh.
- 13:40: exit_by measured-cycle fix 10a377e (26 s prior, max(18, measured), cap 40): exit by 180 78/80 -> 80/80, cost 11 seeds -1 trade. Car's real trade cycle from today's full heats decides the prior.
- 13:50: J33 front refit INSTALLED on Pi (h 0.223 pitch 5.95 yaw -0.48, intrinsics kept 440/499; centre marks 0.06/0.12 cm; old cal was 35/96 cm off). Not committed yet (Pi camera_geometry.json M). Rear: yaw -4.4 deg, strip-end markers disagree ~10 cm (wide-lens edges / tape not square) -> not installed; asked Johnny to check rear tape alignment.
- 14:05: J33 front INSTALLED with measured h 0.237 (pitch 6.30 yaw -0.49 fx/fy 454/444, cross-check 4.3 cm), committed on Pi d66598d + merge bc7aea8, NOT pushed (Pi push needs Johnny's credentials). Strip ends: left 0.533 m, right 0.457 m. Rear best fit pitch 8.15 yaw -4.06, cross-check 5.3 cm (fails by 0.3) -> asked Johnny to turn car so rear faces the square tape.
- 14:25: J33 DONE: rear refit installed (h 0.235, pitch 8.40, yaw -1.25, cross 4.8 cm; earlier 4 deg = car angle). Pi commits (beeper GPIO26 ee40634, J33 front d66598d, rear 86ec715) pushed to origin from the laptop via ssh fetch (Pi has no GitHub creds non-interactively). IMU is gyro-only (FW10) -> no tilt; base_node not running anyway. Front pitch 6.3 vs rear 8.4.
- 14:40: J32 prep done on Pi: code at 86ec715, greps OK, both N60 names unchanged, ~/start_race.sh + lane_lookahead_per_mps:=${LOOKAHEAD:-1.4} (backup start_race.sh.bak_1210), colcon build 5 pkgs OK.
- 14:50: J32 50% run PASS with ONE race stack: DONE 75.6 s, max |lane_y| 0.15 m, steer <= 0.11, front conf 94% / rear 53%, 1899 accepted. Earlier veers = 2 race stacks (2 lane_nodes at 100% CPU) + dashboard --enable-drive holding ttyACM0 (start_all restarts it). Calibration OK (offline detector conf 0.7 mid-ramp).
- 15:15: J32 run 2 veer = lane filter overconfident: front dropped 2 s, then 110+ agreeing frames rejected (no re-lock). Fix 9e565b5: sigma_crab .08, gyro drift .3 deg/s, re-lock window 1.5 s spread .25 m; 46 lane tests pass; Pi pulled + built.
- 15:25: J32 run 3 spiral: IMU dead - yaw 0.0 entire run, /imu/data identity + zero rates. base_node publishes yaw only when board telemetry VALID=1 and ERR=000 -> Nucleo reports IMU invalid (FW 9). Asked Johnny to check IMU wiring on the new mount + power-cycle the board.
- 15:55: IMU back after full power-cycle (H 83.7, CAL 0/3/3/0, pitch +2.0 = car sits nose-up, explains cam pitch diff). No Event 4 car tests yet today; E4 is LiDAR-only -> can run after dark.
- 16:30: J32 100% PASS-ish: DONE 39.2 s, no weave, but both cams blind 3-11 m for ~5 s -> drift up to 0.69-0.75 m (touched line), re-locked after. 50% only 0.23 m. Noon sun risk: detector fails closed >2% clipped road. Built johnny/race/exposure_sweep.py (7342be7, on Pi): live exposure/gain sweep with the real detector, restores settings. Camera exposure today 100 (10 ms) gain 30. Pi power OK (no undervoltage). Drive batt 23.24 V.
- 16:40: race_go f82cd84: IMU line in --check + refuses to arm on NO IMU / STUCK (0.0 for 2 s). On Pi.
- 16:35: exposure knob ignored while streaming (camera auto-regulates, mean 123 at exp 5..400; clip 0%). Front cam had degraded to 13 fps / 1199 bad frames -> restarted cams. Parked in blind stretch both cams conf 0.70. Dusk conf 0.1-0.3 at top -> stop race tests. Turn: TURN at odom 28.95 (course 28.96), coasted to odom 29.25, real overshoot 61 cm; tape never detected (f_tape None). Race logs pushed b876433.
- 16:55: Pi ~/start_race.sh (backup .bak_1210b): course_length 28.96->28.81, target_overshoot 0.4->0.0 (cause of the 61 cm: deliberate 0.4 m target + ~0.21 model error; creep-once if short), finish_odom_extension 0.10->0.50 (max; cross finish at speed). Untested; verify tomorrow at Friday speed.
- 17:00: turn overshoot runs 16:45 (heading, 80 cm) and 16:50 (lane, 102 cm): odom repeatable (stop 28.90/28.89 after creep), real line ~27.99 odom; model plane ~28.87 -> course_length 28.81 -> 28.08 (0.15 m margin). Expect stop ~0.15 m past +-0.2.
- 17:10: coast model -> measured (uphill .31@1.50, downhill .25@1.75), pushed + built on Pi; course_length 28.08 stays. Expect turn stop ~0.15 m past with no creep.
- 17:15: coast fix pushed as 575d3fe (after T2's 6f97383). Pi unreachable over SSH (timeout) -> Johnny pulls + builds himself.

## 2026-12-11 night (laptop planner, Johnny + James on grass) - decisions
- Nisarg's Trader pre-staging (dc0ea24) OFF by default (Johnny). Desktop paired sim says 2.0 is better (struck 38->24); Johnny kept it off for the drills.
- Odometry E1 only (E2 counts half, bad encoder or cable; board label FW=9 is the old label). EKF heading from the IMU only (Johnny: trust the IMU).
- Grass throttle floor 0.26 straight, 0.38 at lock (Johnny). Dock creep 0.14 m/s; Friday T1 safety_creep_mps 0.15.
- Docking: +-10 deg in the pocket counts (Johnny). Beep window to 0.12 m; never REALIGN inside the pocket.
- Be less conservative about busy posts (few robots dock): 2 m/s / 1.3 m self / 1 s debounce / INCOMING 3 s.
- J45 0/11 beeps tonight; Johnny paused docking to do Event 3 next. Close-out + desktop sims S1-S3: SHARED_NOTES 04:45 (962b197).
- Never pkill -f over ssh: twice tonight a pattern matched my own ssh command. Use PID files and scripts.

## 2026-12-11 competition day -> 2026-12-13 wrap-up
- **Result: 2nd place overall.** Robot taken apart after the event; the project is complete as Johnny's senior project.
- Record for reports/interviews: `ETE-4851-Project/docs/COMPETITION_2026-12-11.md` (final setup per event, best runs,
  problems found + fixes with commits, unfinished items, where every log is).
- Run index (match to Johnny's videos by start time): `johnny/test_logs/2026-12-11_competition_day/RUNS.md`.
- Afternoon competition runs, tug logs and LiDAR bags are still on the Pi (off on 12-13): power it on and run
  `bash johnny/diagnostics/fetch_day_logs.sh 2026-12-11` from the repo root (small logs into the repo, bags to data/).
- Final changes of the day: Evader 'johnny' timeline + 2 m extraction, Hunter GO = 1:00 release, Trader near beep 1.0 m,
  y/n GO prompts, GO guard, Nav2 self-fix, decimal start pose. Known bug: trader.sh single-run guard false-positive
  (matches its own subshell) - use e4_start.sh + e4_go.sh.
- 2026-12-13 archive + analysis: Pi logs pushed (421331d); 45 bags reindexed + zstd-compressed on the Pi (975 MB, 17x),
  copied + checksum-verified to data/2026-12-11_competition_archive/bags_zst/ (USB copy by the desktop pending);
  per-heat timelines + field figures (johnny/test_logs/2026-12-11_competition_day/timelines, figures), grass-filter
  side-by-side video (media/, raw 36 -> filtered 3.5 fake robots), RUNS.md heats, docs/REPORT_OUTLINE.md (dcf75f4).
  Findings: Hunter 13:27 ended itself (evader_extracted at the origin); Hunter 13:57 started at -42 deg; Trader 14:38
  held 70 s by the safety stop near post 3; Evader flee at 1:00 triggered by a person-like track following the car.
  Pending: delete laptop list A (bags/ 1.1 GB raw, grass_bags 127 MB) once the USB checksums match; _scratch/grass_video
  (extracted bags, ~370 MB) to clean up.
