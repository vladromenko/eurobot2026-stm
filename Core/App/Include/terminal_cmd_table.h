/**
  ******************************************************************************
  * @file    	functions.h
  * @brief   HAL configuration file.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2016 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TERMINAL_CMD_TABLE_H
#define __TERMINAL_CMD_TABLE_H

#ifdef __cplusplus
 extern "C" {
#endif
	 



#define BOARD_Ping            	            0X00    /* Command Description  */
#define BOARD_AX_GetAngle            	      0X02    /* Command Description  */
#define BOARD_AX_SetAngle                   0X03    /* Command Description  */

#define BOARD_SetSpeed            	        0X04    /* Command Description  */
#define BOARD_GetSpeed                      0X05    /* Command Description  */
#define BOARD_SetCoord            	        0X06    /* Command Description  */
#define BOARD_GetCoord                      0X07    /* Command Description  */
#define BOARD_GetBatteryState               0X08    /* Command Description  */
#define BOARD_Set_BMS_CalibrationValue      0X09    /* Command Description  */

#define BOARD_TOGGLE_GRIPPER                0X0A    /* Command Description  */
#define BOARD_POWER_ON_PUMP                 0X0B  /* Turn on demo pumps 1..3 (PO1/3/5) */
#define BOARD_POWER_OFF_PUMP                0X0C  /* Turn off all pumps (PO1/3/5/7) */

#define BOARD_IMPELLER_ON                   0x0D  /* Turn the impeller on and optionally set PWM duty, % */
#define BOARD_IMPELLER_OFF                  0x0E  /* Turn the impeller off (PWM duty 0) */
#define BOARD_IMPELLER_GET_STATE            0x0F  /* Read the impeller state and PWM duty */
#define BOARD_IMPELLER_SET_DUTY             0x10  /* Set PWM duty, %, without changing the on/off state */

#define BOARD_TOGGLE_GRAIL_PICK_GRIPPER     0x11  /* Toggle the PWM5 servo between closed and open */
#define BOARD_TOGGLE_GRAIL_SHELF_GRIPPER    0x12  /* Toggle the PWM6 servo between closed and open */
#define BOARD_GRAIL_LIFT_UP                 0x13  /* Raise the grail lift (Stepper 2) by N mm */
#define BOARD_GRAIL_LIFT_DOWN               0x14  /* Lower the grail lift (Stepper 2) by N mm */

#define BOARD_GRIPPER_VERTICAL              0x15  /* Gripper height (Stepper 1), mm from the power-on position */
#define BOARD_TOGGLE_CURSOR                 0x16  /* Cursor dynamixel: 1 horizontal, 0 vertical */
#define BOARD_GRIPPER_SLIDE                 0x17  /* Slide the gripper along the rack (pinion dynamixel), int32 mm */

/* lymunt-2026 vacuum commands: [gripper 1 or 2, four-bit channel mask]. */
#define BOARD_TOGGLE_PUMPS                 0x21  /* [gripper 1/2, mask 0..15]: pumps on PO1/3/5/7 */
#define BOARD_TOGGLE_VALVES                0x22  /* [gripper 1/2, mask 0..15]: valves on PO2/4/6/8 */

/* Explicit, asynchronous single-device bench commands. */
#define BOARD_BENCH_STATUS                0x70 /* EBT1 signature, version, readiness, last test state */
#define BOARD_BENCH_RUN                   0x71 /* device u8, value i32, duration_ms u16; status u8 */
#define BOARD_BENCH_HEARTBEAT             0x72 /* keep an active test alive, no device is enabled */
#define BOARD_BENCH_STOP                  0x73 /* cancel test and turn all actuators off */
#define BOARD_BENCH_READ                  0x74 /* device u8; status u8, value i32, extra i32 */

#define BOARD_BENCH_JOG                   0x75 /* device u8, value i32; lease 180 ms per real key event */

#define BOARD_BENCH_PROBE                 0x76 /* bus 1=Maxon USART6/2=DXL USART3, id; status, bus error */
#define BOARD_BENCH_OUTPUTS               0x77 /* six output numbers: pumps 1..3, valves 1..3; idle only */

/* Independent manual control, EBM1 v1. Existing bench protocol remains available. */
#define BOARD_CONTROL_STATUS             0x78 /* signature/version, ready, active/fault masks, last result, stopping */
#define BOARD_CONTROL_SET                0x79 /* device u8, value i32; mechanisms hold until STOP/heartbeat loss */
#define BOARD_CONTROL_JOG                0x7A /* individual Maxon: device u8, TPM i32; real-key lease */
#define BOARD_CONTROL_DRIVE              0x7B /* forward/left mm/s, rotate mrad/s: three i16; real-key lease */
#define BOARD_CONTROL_STOP               0x7C /* device u8, 0=all, 17..19=base */

/*  Do not forget to update the table size with the last one command! */
#define TERMINAL_CMD_TABLE_SIZE             (BOARD_CONTROL_STOP + 1)


#ifdef __cplusplus
}
#endif

#endif 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
