/*
 * Vehicle_Drive_types.h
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

#ifndef Vehicle_Drive_types_h_
#define Vehicle_Drive_types_h_
#include "rtwtypes.h"
#include "stm_timer_ll.h"
#include "stm_uart.h"
#ifndef struct_tag_92DzsjXuaF7c99tFkgTmuB
#define struct_tag_92DzsjXuaF7c99tFkgTmuB

struct tag_92DzsjXuaF7c99tFkgTmuB
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
};

#endif                                 /* struct_tag_92DzsjXuaF7c99tFkgTmuB */

#ifndef typedef_stm32cube_blocks_DigitalPortW_T
#define typedef_stm32cube_blocks_DigitalPortW_T

typedef struct tag_92DzsjXuaF7c99tFkgTmuB stm32cube_blocks_DigitalPortW_T;

#endif                             /* typedef_stm32cube_blocks_DigitalPortW_T */

#ifndef struct_tag_PnW2khnhiLqjt9NYp6vkRF
#define struct_tag_PnW2khnhiLqjt9NYp6vkRF

struct tag_PnW2khnhiLqjt9NYp6vkRF
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  TIM_Type_T* TimerHandle;
};

#endif                                 /* struct_tag_PnW2khnhiLqjt9NYp6vkRF */

#ifndef typedef_stm32cube_blocks_PWMOutput_Ve_T
#define typedef_stm32cube_blocks_PWMOutput_Ve_T

typedef struct tag_PnW2khnhiLqjt9NYp6vkRF stm32cube_blocks_PWMOutput_Ve_T;

#endif                             /* typedef_stm32cube_blocks_PWMOutput_Ve_T */

/* Custom Type definition for MATLAB Function: '<Root>/BNO055 Controller' */
#ifndef struct_tag_seBeCUOhjLsbh84shXJyK7B
#define struct_tag_seBeCUOhjLsbh84shXJyK7B

struct tag_seBeCUOhjLsbh84shXJyK7B
{
  real_T delay;
  real_T stage;
  boolean_T waiting;
  real_T timeout;
  real_T parse;
  real_T b_index;
  real_T need;
  uint8_T payload[28];
  real_T attempts;
  real_T h;
  real_T r;
  real_T p;
  uint8_T cal;
  uint8_T err;
  real_T age;
  boolean_T configured;
};

#endif                                 /* struct_tag_seBeCUOhjLsbh84shXJyK7B */

#ifndef typedef_seBeCUOhjLsbh84shXJyK7B_Vehic_T
#define typedef_seBeCUOhjLsbh84shXJyK7B_Vehic_T

typedef struct tag_seBeCUOhjLsbh84shXJyK7B seBeCUOhjLsbh84shXJyK7B_Vehic_T;

#endif                             /* typedef_seBeCUOhjLsbh84shXJyK7B_Vehic_T */

#ifndef struct_tag_UWiUFL6u6fEuvB20MURA3B
#define struct_tag_UWiUFL6u6fEuvB20MURA3B

struct tag_UWiUFL6u6fEuvB20MURA3B
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  UART_Type_T* UARTHandle;
  uint8_T UARTInternalBuffer[128];
};

#endif                                 /* struct_tag_UWiUFL6u6fEuvB20MURA3B */

#ifndef typedef_stm32cube_blocks_UARTWrite_Ve_T
#define typedef_stm32cube_blocks_UARTWrite_Ve_T

typedef struct tag_UWiUFL6u6fEuvB20MURA3B stm32cube_blocks_UARTWrite_Ve_T;

#endif                             /* typedef_stm32cube_blocks_UARTWrite_Ve_T */

#ifndef struct_tag_nL3p1P4iKmIW6TbnWzyg1E
#define struct_tag_nL3p1P4iKmIW6TbnWzyg1E

struct tag_nL3p1P4iKmIW6TbnWzyg1E
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  UART_Type_T* UARTHandle;
  uint8_T UARTInternalBuffer[128];
};

#endif                                 /* struct_tag_nL3p1P4iKmIW6TbnWzyg1E */

#ifndef typedef_stm32cube_blocks_UARTRead_Veh_T
#define typedef_stm32cube_blocks_UARTRead_Veh_T

typedef struct tag_nL3p1P4iKmIW6TbnWzyg1E stm32cube_blocks_UARTRead_Veh_T;

#endif                             /* typedef_stm32cube_blocks_UARTRead_Veh_T */

/* Custom Type definition for MATLAB Function: '<Root>/Pi Motor Command' */
#ifndef struct_tag_swBdsDwVG8V2oFOAPakgRyD
#define struct_tag_swBdsDwVG8V2oFOAPakgRyD

struct tag_swBdsDwVG8V2oFOAPakgRyD
{
  uint8_T bytes[24];
  uint32_T session;
  real_T seq;
  boolean_T armed;
  boolean_T permit;
  real_T remaining;
  real_T target[2];
  real_T actual[2];
  uint8_T err;
  real_T lastSign[2];
  real_T zeroTicks[2];
  real_T servo[2];
};

#endif                                 /* struct_tag_swBdsDwVG8V2oFOAPakgRyD */

#ifndef typedef_swBdsDwVG8V2oFOAPakgRyD_Vehic_T
#define typedef_swBdsDwVG8V2oFOAPakgRyD_Vehic_T

typedef struct tag_swBdsDwVG8V2oFOAPakgRyD swBdsDwVG8V2oFOAPakgRyD_Vehic_T;

#endif                             /* typedef_swBdsDwVG8V2oFOAPakgRyD_Vehic_T */

#ifndef struct_tag_yNwUKvFYHb8aWs3vi3lRC
#define struct_tag_yNwUKvFYHb8aWs3vi3lRC

struct tag_yNwUKvFYHb8aWs3vi3lRC
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  UART_Type_T* UARTHandle;
  uint8_T UARTInternalBuffer[256];
};

#endif                                 /* struct_tag_yNwUKvFYHb8aWs3vi3lRC */

#ifndef typedef_stm32cube_blocks_UARTWrite_f_T
#define typedef_stm32cube_blocks_UARTWrite_f_T

typedef struct tag_yNwUKvFYHb8aWs3vi3lRC stm32cube_blocks_UARTWrite_f_T;

#endif                              /* typedef_stm32cube_blocks_UARTWrite_f_T */

/* Parameters (default storage) */
typedef struct P_Vehicle_Drive_T_ P_Vehicle_Drive_T;

/* Forward declaration for rtModel */
typedef struct tag_RTM_Vehicle_Drive_T RT_MODEL_Vehicle_Drive_T;

#endif                                 /* Vehicle_Drive_types_h_ */
