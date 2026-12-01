STM32 NUCLEO-F767ZI — FW9, 25 Hz telemetry and upside-down IMU
Updated 2026-11-30, America/Los_Angeles

DEPLOYMENT
Vehicle_FW9.bin is the complete firmware image, flashed through ST-LINK and
verified by STM32CubeProgrammer. The board reports FW=9 at 115200 baud, 8N1.
See flash.log, build_verification.json and the telemetry JSON/JSONL captures.
The original 2 MiB flash is preserved in before_full_flash.bin and matches
the GitHub FW7 reference over the complete original firmware image.

CHANGES
- Telemetry period: 100 -> 40 MCU ticks, each 1 ms (10 -> 25 Hz).
- BNO055: enter CONFIG, page 0, normal power, degree units, then write
  AXIS_MAP_CONFIG=0x24 and AXIS_MAP_SIGN=0x05 before NDOF fusion.
  This is Bosch placement P7, a proper 180-degree rotation about sensor Y.
  It preserves axis order and negates X/Z for the upside-down mounting.
- Euler angles through CALIB_STAT are read in one 28-byte UART transaction
  from 0x1a to 0x35. An 8 ms pause follows each complete transaction.
  This replaces separate Euler/calibration requests, which produced
  repeated BUS_OVER_RUN_ERROR replies during the faster polling trials.
- Preserves the complete FW7 encoder IRQ implementation and diagnostics:
  P2/A2/B2/X2/G2/C2, E1/E2, servo, INA219, command/error and arm fields.
- Motor, steering, CRC/session/replay, watchdog, reversal and disarm logic
  are unchanged. No motor-arm or drive commands were transmitted.

IMPORTANT BUILD INFORMATION
The canonical build for this release is Build_FW9.ps1. It recompiles the
preserved FW7 C implementation, parameter data, encoder/actuator I/O and
INA219 source with the installed MATLAB R2026a ARM toolchain, then links
the existing unchanged Simulink runtime, startup and peripheral objects.
It does not require regenerating those objects or a new Simulink build.
The script uses the original local outputs/vehicle_drive/Vehicle_Drive_ert_rtw
support objects and outputs/pi_motor_imu/hardware project on this laptop.
This folder is therefore not a standalone STM32Cube project.

Vehicle_Drive.slx is an editable model copy with a 40-tick telemetry period,
explicit 1 ms fixed step and this folder on its initialization path.
MATLAB source/test files track the remap, burst read and FW9 marker.
The inherited model does NOT regenerate the FW7 encoder diagnostic insertion.
Do not run the older build_vehicle.m and flash its output: that would lose
those diagnostics. Use Build_FW9.ps1 and verify_sources.py for this release.
prepare_firmware.py regenerates this folder's sources from pinned Git commits
in the existing local repository cache plus the original support headers.

VALIDATION
- MATLAB test_motor_imu and test_vehicle_protocol passed. Tests cover remap
  writes, initialization/mode delays, burst decoding/calibration, timeouts,
  malformed frames, reconnection, motor bounds/reversal, CRC/session/replay,
  command timeout/disarm and independent servo targets.
- verify_sources.py checks the change scope, original motor/safety/I/O code,
  firmware vectors, encoder IRQ vectors, period, image and FW7 flash backup.
- Physical telemetry and encoder hand-movement observations are captured.
- The heading test needs a calibrated magnetometer for absolute north.
  Calibration was 0/3 during the initial north/west hand checks; the final
  status and measured headings are recorded in VALIDATION.txt.
- No Pi deployment, EKF/MPPI run, or powered driving was performed.
  Keep imu_yaw_sign=-1: compass CW-positive heading -> ROS CCW-positive yaw.
  Pi yaw offset and any IMU mounting transform must be checked against this
  firmware before autonomous operation; do not apply the upside-down flip twice.

REFERENCE SOURCES
https://github.com/Johnny-Qiu/ETE-4851-Project
FW7 source commit: 02e43d01f3827ea36f4e0830cab4dff1249aac4e
IMU remap starting source: c3a70646b0eb42dd4840cb3a754975f013e42b05
Bosch BNO055 datasheet, sections 3.4, 3.11 and 4.7:
https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf
