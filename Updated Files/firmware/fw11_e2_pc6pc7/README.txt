STM32 NUCLEO-F767ZI - FW11: FW10 with encoder 2 (E2, rear axle) moved from PC8/PC9 to PC6/PC7
Built 2026-12-09 by Claude Code.

WHY
J25 (2026-12-09): the car drove but odometry stayed 0. E2 telemetry: A2 ~= B2 ~= X2 (almost every
edge "invalid"), P2 only ever 0 or 3. A and B on PC8/PC9 switched together. Encoder 5 V power was OK.
Swap test (front/rear encoder wires swapped at the Nucleo header): the rear encoder counted fine on E1,
and the front encoder failed on E2. So the fault is at the PC8/PC9 pins (board/MCU side), not the
encoders or harness. Water damage on 2026-12-08 is the suspected cause.

CHANGE (vehicle_io.c only)
E2 A = PC6 (was PC8), E2 B = PC7 (was PC9). Same port C, EXTI6/7 (EXTICR[1] = 0x2200 for lines 6/7),
same EXTI9_5_IRQHandler, same both-edge quadrature decode, same A/B order, so direction sign is unchanged.
Diagnostics (P2/A2/B2/X2/G2/C2) now read PC6/PC7; telemetry format unchanged; still reports FW=9.
PC6/PC7 are unused by CubeMX (pi_motor_imu/hardware/motortest.ioc), Simulink and the custom code.
Binary diff vs FW10: 305 bytes, only in EXTI9_5_IRQHandler, vehicle_io (inlined encoder2_init) and
vehicle_encoder_diag.
SHA256 Vehicle_FW11.bin: 62F29F327E62D481D4B14665D902F72051BCB09CD0A41AADEB755D032595B1D4

WIRING (NUCLEO-F767ZI, Zio connector CN7; confirm the labels on the board / UM1974)
  Rear encoder yellow (A): PC8 (CN8 D43) -> PC6 (CN7 D16)
  Rear encoder white  (B): PC9 (CN8 D44) -> PC7 (CN7 D21)
  Blue (5 V) and green (GND) unchanged. PC6/PC7 are 5 V tolerant (FT) inputs.

FLASH / ROLLBACK: same as FW10 (Pi, ST-LINK drive /dev/sda, XT60 unplugged, car.launch stopped).
  ~/firmware/Vehicle_FW11.bin ; rollback ~/firmware/Vehicle_FW10.bin
Build: Build_FW11.ps1 (copy of Build_FW10.ps1, output names changed).
