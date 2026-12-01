# FW9: 25 Hz telemetry and upside-down IMU

**Built, flashed and readback-verified on the NUCLEO-F767ZI on November 30, 2026.** Telemetry measured **25.00 Hz** at 115200 baud. The existing FW7 encoder diagnostics and actuator safety code are preserved.

**Absolute compass heading remains unresolved.** The nose-north check read about 179 degrees, with magnetometer calibration 0/3. Occasional recovered BNO055 UART overruns were also recorded. Do not treat this as a validated autonomous-driving release.

- [Complete downloadable package](STM32_FW9_25Hz_UpsideDown_IMU.zip)
- [Flashable firmware](Vehicle_FW9.bin), [ELF](Vehicle_FW9.elf), [HEX](Vehicle_FW9.hex)
- [Build and deployment instructions](README.txt)
- [Measured results and limitations](VALIDATION.txt)
- [Build verification and firmware digest](build_verification.json)
- [Original complete FW7 flash backup](before_full_flash.bin)
- [File checksums](SHA256SUMS.txt)

The final image uses BNO055 placement P7 (`AXIS_MAP_CONFIG=0x24`, `AXIS_MAP_SIGN=0x05`) and reads Euler angles through calibration in one 28-byte transaction. The supplied model records a 40-tick telemetry period and 1 ms fixed step. Its inherited model does not regenerate the FW7 encoder diagnostic insertion: use `Build_FW9.ps1` for the preserved C implementation.

The build scripts retain paths to the original MATLAB R2026a support objects and hardware project on the development laptop. This archive contains all new firmware sources and validation artifacts, but is **not a standalone replacement for the MATLAB/STM32 toolchain and unchanged generated runtime**. Read `README.txt` before rebuilding or uploading.

Raw captures include intermediate candidates and failed strict checks; `VALIDATION.txt` identifies the final-image evidence and describes the failures. The ZIP preserves the original laptop delivery, with its own internal checksums; this folder also includes this GitHub index and publication metadata.

No Pi settings or ROS runtime were changed, and no powered actuator test was performed. Keep the existing compass-heading-to-ROS-yaw sign of -1; verify calibration, mounting alignment and Pi yaw offset before navigation.
