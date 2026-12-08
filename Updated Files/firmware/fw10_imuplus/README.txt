STM32 NUCLEO-F767ZI - FW10: FW9 with gyro-only IMU fusion (BNO055 IMUPLUS)
Built and flashed 2026-12-07 by Claude Code.

WHY
J10 grass_4 (2026-12-07): once the BNO055 reached CAL 3/3/3/1, its NDOF heading snapped
+90..+165 deg in single 40-80 ms frames every ~2 s while driving (wheel odometry smooth).
The EKF integrates IMU yaw changes, so the square drive steered off course. This car's
compass is ~90 deg off (heading_north/west captures), so NDOF compass fusion is harmful.

CHANGE (one byte)
BNO055 OPR_MODE write at init: 12 (NDOF) -> 8 (IMUPLUS = gyro + accelerometer, no compass).
  Vehicle_Drive_generated.c  g[5] = {170, 0, 61, 1, 8}
  bno055_controller.m        stage 8 write, comments
  test_motor_imu.m           expected init sequence
Result: a one-byte diff from FW9 at 0x080022CE (0x0C -> 0x08).
SHA256 Vehicle_FW10.bin: 274216f9f11ec91cb5c6e2e75e00f887b57a73e53e5c19008a2ac76e3b0bbb0f
(on the Pi as ~/firmware/Vehicle_FW10.bin; rebuilt from these sources byte-identical)
Heading direction is the same as FW9 (clockwise-positive H), so no Pi code changes.

HEADING MIRROR: TRIED AND REVERTED (2026-12-07)
A hand test read a 90 deg left turn as right, so a mirror (h = 360 - h) was added and flashed
(SHA a44ea551..., kept in mirrored_do_not_use/ and on the Pi as ~/firmware/Vehicle_FW10_mirrored_DO_NOT_USE.bin).
It was WRONG: on the J10 grass_6_fw10 square the wheel odometry turned +88 deg (left, as
commanded) while the IMU said -94 deg, and the car oscillated around -90 deg. The hand test was
most likely turned the other way. The mirror was removed; grass_7_fw10 then closed the 3x3 m
square to 3.6 in of EKF error with IMU and wheel yaw turning the same way.
Check heading direction against wheel odometry WHILE DRIVING, not by hand turns.

KEPT ON PURPOSE
Telemetry still says FW=9: tug.py, high_school_demo.py, watchdog/ros_drive checks and the
race scripts all require FW == '9'. Frame layout, motor/servo/safety/CRC code are unchanged.

BEHAVIOUR DIFFERENCES
- H is relative: ~0 deg at power-on / board reset, not compass north. Still clockwise-positive. CAL shows mag 0
  (and sys 0) permanently; VALID does not depend on calibration, so it stays 1.
- No compass pull or snaps. Slow gyro drift only.

BUILD / TEST
MATLAB R2026a: test_motor_imu, test_vehicle_protocol PASSED (matlab -batch).
Build_FW10.ps1 (same as Build_FW9.ps1 except output names and ErrorActionPreference
'Continue' so Windows PowerShell 5.1 does not abort on gcc warnings on stderr).

FLASH (done from the Pi, motor power XT60 unplugged)
The ST-LINK appears on the Pi as USB drive NODE_F767ZI (/dev/sda):
  sudo mount /dev/sda /mnt/nucleo && sudo cp ~/firmware/Vehicle_FW10.bin /mnt/nucleo/ && sync
  sudo umount /mnt/nucleo     (no FAIL.TXT afterwards = accepted)
Stop car.launch.py / dashboards first. ROLLBACK: same with ~/firmware/Vehicle_FW9.bin.
After flashing, telemetry showed CMDERR=008 (UART receive error latched by the USB
replug); it cleared to 000 as soon as base_node sent its first frames.

VERIFIED AFTER FLASH
25 Hz telemetry, VALID=1, ERR=000, CMDERR=000 with base_node, CAL 0/3/1/0,
heading 0.1 deg after 20 s standing still, no jumps.
