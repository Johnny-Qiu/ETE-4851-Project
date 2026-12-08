/*
 * Vehicle_Drive.h
 *
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * Code generation for model "Vehicle_Drive".
 *
 * Model version              : 18.12
 * Simulink Coder version : 26.1 (R2026a) 20-Nov-2025
 * C source code generated on : Tue Nov  3 19:03:45 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Vehicle_Drive_h_
#define Vehicle_Drive_h_
#ifndef Vehicle_Drive_COMMON_INCLUDES_
#define Vehicle_Drive_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "rt_nonfinite.h"
#include "math.h"
#include "stm_uart.h"
#endif                                 /* Vehicle_Drive_COMMON_INCLUDES_ */

#include "Vehicle_Drive_types.h"
#include "rtGetNaN.h"
#include <stddef.h>
#include <string.h>
#include "MW_target_hardware_resources.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  stm32cube_blocks_UARTWrite_f_T obj;  /* '<S11>/UART Write' */
  swBdsDwVG8V2oFOAPakgRyD_Vehic_T s;   /* '<Root>/Pi Motor Command' */
  stm32cube_blocks_UARTWrite_Ve_T obj_g;/* '<S5>/UART Write' */
  stm32cube_blocks_UARTRead_Veh_T obj_f;/* '<Root>/UART//USART Read' */
  stm32cube_blocks_UARTRead_Veh_T obj_h;/* '<Root>/Pi Commands USB' */
  seBeCUOhjLsbh84shXJyK7B_Vehic_T s_l; /* '<Root>/BNO055 Controller' */
  stm32cube_blocks_DigitalPortW_T obj_f5;/* '<S17>/Digital Port Write' */
  stm32cube_blocks_DigitalPortW_T obj_j;/* '<S15>/Digital Port Write' */
  stm32cube_blocks_DigitalPortW_T obj_fr;/* '<S13>/Digital Port Write' */
  stm32cube_blocks_PWMOutput_Ve_T obj_a;/* '<S19>/PWM Output' */
  int32_T clockTickCounter;            /* '<Root>/Telemetry 10 Hz' */
} DW_Vehicle_Drive_T;

/* Parameters (default storage) */
struct P_Vehicle_Drive_T_ {
  real_T Telemetry10Hz_Amp;            /* Expression: 1
                                        * Referenced by: '<Root>/Telemetry 10 Hz'
                                        */
  real_T Telemetry10Hz_Period;         /* Expression: 40
                                        * Referenced by: '<Root>/Telemetry 10 Hz'
                                        */
  real_T Telemetry10Hz_Duty;           /* Expression: 1
                                        * Referenced by: '<Root>/Telemetry 10 Hz'
                                        */
  real_T Telemetry10Hz_PhaseDelay;     /* Expression: 0
                                        * Referenced by: '<Root>/Telemetry 10 Hz'
                                        */
};

/* Real-time Model Data Structure */
struct tag_RTM_Vehicle_Drive_T {
  const char_T * volatile errorStatus;
};

/* Block parameters (default storage) */
extern P_Vehicle_Drive_T Vehicle_Drive_P;

/* Block states (default storage) */
extern DW_Vehicle_Drive_T Vehicle_Drive_DW;

/* Model entry point functions */
extern void Vehicle_Drive_initialize(void);
extern void Vehicle_Drive_step(void);
extern void Vehicle_Drive_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Vehicle_Drive_T *const Vehicle_Drive_M;
extern volatile boolean_T stopRequested;
extern volatile boolean_T runModel;

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'Vehicle_Drive'
 * '<S1>'   : 'Vehicle_Drive/BNO055 Controller'
 * '<S2>'   : 'Vehicle_Drive/Digital Port Write'
 * '<S3>'   : 'Vehicle_Drive/Digital Port Write1'
 * '<S4>'   : 'Vehicle_Drive/IMU Fresh Data LED'
 * '<S5>'   : 'Vehicle_Drive/IMU Send'
 * '<S6>'   : 'Vehicle_Drive/Motor 1 Direction'
 * '<S7>'   : 'Vehicle_Drive/Motor 2 and Encoders'
 * '<S8>'   : 'Vehicle_Drive/PWM Output'
 * '<S9>'   : 'Vehicle_Drive/Pi Motor Command'
 * '<S10>'  : 'Vehicle_Drive/Readable Angles'
 * '<S11>'  : 'Vehicle_Drive/USB Telemetry Send'
 * '<S12>'  : 'Vehicle_Drive/Digital Port Write/ECSoC'
 * '<S13>'  : 'Vehicle_Drive/Digital Port Write/ECSoC/ECSimCodegen'
 * '<S14>'  : 'Vehicle_Drive/Digital Port Write1/ECSoC'
 * '<S15>'  : 'Vehicle_Drive/Digital Port Write1/ECSoC/ECSimCodegen'
 * '<S16>'  : 'Vehicle_Drive/IMU Fresh Data LED/ECSoC'
 * '<S17>'  : 'Vehicle_Drive/IMU Fresh Data LED/ECSoC/ECSimCodegen'
 * '<S18>'  : 'Vehicle_Drive/PWM Output/ECSoC'
 * '<S19>'  : 'Vehicle_Drive/PWM Output/ECSoC/ECSimCodegen'
 */
#endif                                 /* Vehicle_Drive_h_ */
