# Next in-person tests (written 2026-12-01 overnight by Claude Code)

Order matters: each step makes the next one safe. Results go in `docs/SHARED_NOTES.md` (Claude can write them up
if you paste the output). Pi address over Tailscale: see the start command in your notes.

## 0. FIRST: Event 1 tug of war is Friday (J18, ~20 min, 50:1 motors fitted)

    bash ~/ETE-4851-Project/johnny/stop_all.sh
    python3 ~/ETE-4851-Project/johnny/tug_of_war/tug.py --check          # never arms
    python3 ~/ETE-4851-Project/johnny/tug_of_war/tug.py --duration 5     # WHEELS IN THE AIR first

1. Wheels in the air: do they spin in the pulling direction? (else `--reverse`). Twist the car by hand while it
   runs: the wheels should steer against the twist.
2. On grass with a luggage scale on the hitch, 5 s each: `--duty 100`, `--duty 75`, `--duty 50`; ballast in the
   two candidate spots (STRATEGY.md 0A). Note the scale peaks; keep the best.
3. One pull while someone drags the scale sideways: the nose should stay on line. Send Claude the
   `~/test_logs/tug_*.csv` file names.

## 1. Hardware fixes (no software)

- **J17 rear camera**: only the front NexiGo shows up on USB. Reseat the rear camera's cable, then on the Pi:
  `ls /dev/v4l/by-id/` must list two different N60 serials.
- **J12 front servo ground**: power OFF (XT60 unplugged). Wire Nucleo GND -> FRONT servo black wire, like the rear.
- **J15**: wheels in the air, mark a tire, turn it exactly 10 turns by hand while the dashboard shows E1; note the
  count change (~24,000 or ~19,600, see `johnny/config/drivetrain.json`).

## 2. Dashboard drive (as before): J12 check + heading hold

1. Start normally (`start_all.sh` from the laptop SSH command), open the dashboard.
2. 100 % straight on pavement, steering centred: does the front still shift right? (J12 result)
3. Tick **Heading hold** on the page (under the power slider). Hold W only, no A/D: the label shows
   `holding NNN deg`. The car should now stay straight instead of drifting 7-31 deg per 5 m. Try 50 % and 100 %.
   If it wobbles side to side, untick it and tell Claude (gains are provisional until J6).

## 3. J16 + J8: first ROS drive, WHEELS IN THE AIR (about 10 min)

On the Pi (one SSH terminal):

    bash ~/ETE-4851-Project/johnny/stop_all.sh
    NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
    cd ~/ETE-4851-Project && git pull && cd ros2_ws && source /opt/ros/lyrical/setup.bash
    colcon build --packages-select robot_hardware robot_bringup robot_perception && source install/setup.bash
    ros2 launch robot_bringup car.launch.py safety:=false

Second SSH terminal:

    source /opt/ros/lyrical/setup.bash && source ~/ETE-4851-Project/ros2_ws/install/setup.bash
    python3 ~/ETE-4851-Project/johnny/diagnostics/ros_drive_check.py

It asks you to confirm the wheels are off the ground, arms, spins the wheels forward at 0.3 m/s, then turns left,
then stops sending commands and measures the watchdog. Answer its questions; paste the `RESULTS` line to Claude.
`safety:=false` is ONLY for this wheels-up test (the LiDAR would otherwise see the table and refuse to move).

## 4. J6 steering speed (phone slow-mo, 5 min, can be indoors)

Wheels in the air, dashboard armed, Snap mode, lock slider at max. Film the front wheels from above at 240 fps with
the keyboard in frame. Tap and hold D, release, tap and hold A, release; 3 times. Count frames from key press to the
wheel stopping (240 fps: 1 frame = 4.2 ms). Paste the counts to Claude.

## 5. Later, after 3 and 4 pass (outdoors, Claude assists live)

- **J10 EKF square** (needs ~3 x 3 m clear, pavement then grass). Car on a taped start mark, nose along the first
  side. Terminal 1: `ros2 launch robot_bringup car.launch.py` (safety on). Terminal 2:
  `python3 ~/ETE-4851-Project/johnny/diagnostics/ekf_square.py --name pavement_1`. Terminal 3:
  `python3 ~/ETE-4851-Project/johnny/diagnostics/square_drive.py` -> the car arms, drives a 2 m square with 0.6 m
  rounded corners at 0.4 m/s using only the EKF, stops where the EKF thinks the start is, disarms. Ctrl+C in
  terminal 2. Tape-measure from the start mark to the car (= EKF error) and send it with the printed numbers.
  Pass: < 3 % of the ~11.8 m path (~0.35 m) on pavement, < 5 % (~0.6 m) on grass.
- **J9 first Nav2 goals**: 3 m straight, then with a box in the way (needs Codex's Nav2 launch for the real car).
- **J14 footage** for the rope / black-line detector: record both cameras over the lines, posts and a robot-sized box.
