# Firmware references

The dashboard uses protocol v5 and requires DRIVE=1 and FW >= 2 telemetry.
It reads BNO055 fields H/R/P/VALID/CAL/ERR and INA219 INA/ST1/SH1/BV1.

- ina219_diagnostic: the diagnostic build programmed and verified on November 4,
  plus its Simulink model, generated C, custom sources, tests and uploader.
  See VALIDATION.txt for the observed sensor communication checks.
- fw7_reference: the independent encoder diagnostic reference already archived
  in autonomous_testing/firmware/fw7. Its own START_HERE.txt explains limitations.
- motor_imu and pi_motor_imu: the existing repository's BNO055 MATLAB source,
  base Simulink models and CubeMX project needed by the relative paths in
  build_vehicle.m. These support files are preserved from the prior handoff.

Neither image is claimed to be the exact image currently flashed on the Pi's
Nucleo. There was no firmware change in the November 23 dashboard work. The
Pi was unreachable during this upload, so its current firmware was not read
back. Keep the working firmware unless a deliberate firmware update is needed.
The original uploader text mentions two sensor addresses; the current physical
setup has one shared-supply INA219 at 0x40, and the dashboard displays only it.

These are project firmware artifacts, not a complete standalone STM32 toolchain
or all Simulink-generated support code. Rebuilding requires the original MATLAB
and STM32 support environment. No flashing was performed for this GitHub update.

## FW9 — flashed November 30, 2026

See [fw9_25hz_imu](fw9_25hz_imu/README.md) for the complete new firmware, editable model, MATLAB/C sources, build/uploader scripts, original full flash backup and measured validation records. Telemetry was verified at **25.00 Hz**, and the upside-down IMU correction and FW7 encoder diagnostics are included.

Absolute compass alignment remains unresolved (nose north read about 179 degrees with magnetometer calibration 0/3), and rare recovered BNO055 UART overruns were recorded. Read its validation report before navigation. The older images above remain historical references; FW9 is the image flashed in the November 30 laptop session.

## FW10 - flashed December 7, 2026 (current)

See [fw10_imuplus](fw10_imuplus/README.txt). FW9 with one byte changed: the BNO055 runs IMUPLUS
(gyro + accelerometer) instead of NDOF, so there are no compass snaps or compass pull. H is relative
(about 0 at power-on), clockwise-positive like FW9, and telemetry still reports FW=9 on purpose.
Vehicle_FW10.bin SHA256 274216f9...; rebuilt from the folder's sources byte-identical; MATLAB tests pass.
A heading-mirror variant was tried the same night and reverted (see its README). Validated by J10 grass_7_fw10.
