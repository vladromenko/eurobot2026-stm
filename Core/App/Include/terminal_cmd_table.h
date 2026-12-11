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
	 



#define BOARD_PING                          0x00    /* [0]  Link check, empty response */
#define BOARD_AX_GET_ANGLE                  0x02    /* [2]  AX dynamixel on USART3: id -> bus error, angle deg (uint16) */
#define BOARD_AX_SET_ANGLE                  0x03    /* [3]  AX dynamixel on USART3: id, angle deg (uint16); enables torque */

#define BOARD_SET_SPEED                     0x04    /* [4]  Robot speed: dx, dy m/s, dphi rad/s (3 x float) */
#define BOARD_GET_SPEED                     0x05    /* [5]  Robot speed from the wheel encoders: dx, dy, dphi (3 x float) */
#define BOARD_SET_COORD                     0x06    /* [6]  Odometry coordinates: x, y m, phi rad (3 x float) */
#define BOARD_GET_COORD                     0x07    /* [7]  Odometry coordinates: x, y, phi (3 x float) */
#define BOARD_GET_BATTERY_STATE             0x08    /* [8]  BMS state, 18 bytes: power, cell voltages, voltage, current, charge, cells */
#define BOARD_SET_BMS_CALIBRATION_VALUE     0x09    /* [9]  BMS calibration: index, value (uint16) */

#define BOARD_TOGGLE_GRIPPER                0x0A    /* [10] Top and bottom gripper dynamixels: 0 close, 1 open-close cycle */
#define BOARD_POWER_ON_PUMP                 0x0B    /* [11] Turn on demo pumps 1-3 (power outputs 1/3/5) */
#define BOARD_POWER_OFF_PUMP                0x0C    /* [12] Turn off all pumps (power outputs 1/3/5/7) */

#define BOARD_IMPELLER_ON                   0x0D    /* [13] Turn the impeller on and optionally set its PWM duty, % */
#define BOARD_IMPELLER_OFF                  0x0E    /* [14] Turn the impeller off (PWM duty 0) */
#define BOARD_IMPELLER_GET_STATE            0x0F    /* [15] Read the impeller state and duty */
#define BOARD_IMPELLER_SET_DUTY             0x10    /* [16] Set the impeller PWM duty, %, the state is unchanged */

#define BOARD_TOGGLE_GRAIL_PICK_GRIPPER     0x11    /* [17] Toggle the PWM6 servo between its closed and open angles */
#define BOARD_TOGGLE_GRAIL_SHELF_GRIPPER    0x12    /* [18] Toggle the PWM5 servo between its closed and open angles */
#define BOARD_GRAIL_LIFT_UP                 0x13    /* [19] Raise the grail lift (Stepper 2) by N mm */
#define BOARD_GRAIL_LIFT_DOWN               0x14    /* [20] Lower the grail lift (Stepper 2) by N mm */

#define BOARD_GRIPPER_VERTICAL              0x15    /* [21] Gripper height (Stepper 1), mm from the power-on position */
#define BOARD_TOGGLE_CURSOR                 0x16    /* [22] Cursor dynamixel: 1 horizontal, 0 vertical */
#define BOARD_GRIPPER_SLIDE                 0x17    /* [23] Slide the gripper along the rack (pinion dynamixel), int32 mm */

#define BOARD_GET_IMU                       0x18    /* [24] Last MPU-6050 sample: accel g, gyro deg/s, temperature */

/*  Vacuum: [gripper 1 or 2, four-bit channel mask]  */
#define BOARD_TOGGLE_PUMPS                  0x21    /* [33] Pumps on power outputs 1/3/5/7 */
#define BOARD_TOGGLE_VALVES                 0x22    /* [34] Valves on power outputs 2/4/6/8 */

/*  Bench: one explicitly requested device at a time (bench_task.c)  */
#define BOARD_BENCH_STATUS                  0x70    /* [112] EBT1 signature, version, readiness, last test state */
#define BOARD_BENCH_RUN                     0x71    /* [113] device u8, value i32, duration_ms u16 -> status u8 */
#define BOARD_BENCH_HEARTBEAT               0x72    /* [114] Keep an active test alive, no device is enabled */
#define BOARD_BENCH_STOP                    0x73    /* [115] Cancel the test and turn all actuators off */
#define BOARD_BENCH_READ                    0x74    /* [116] device u8 -> status u8, value i32, extra i32 */
#define BOARD_BENCH_JOG                     0x75    /* [117] device u8, value i32; 180 ms lease per real key event */
#define BOARD_BENCH_PROBE                   0x76    /* [118] bus 1 Maxon USART6 / 2 DXL USART3, id -> status, bus error */
#define BOARD_BENCH_OUTPUTS                 0x77    /* [119] Six output numbers: pumps 1-3, valves 1-3; idle only */

/*  Independent manual control, EBM1 v2  */
#define BOARD_CONTROL_STATUS                0x78    /* [120] Signature/version, ready, active/fault masks, last result, stopping */
#define BOARD_CONTROL_SET                   0x79    /* [121] device u8, value i32; mechanisms hold until STOP or heartbeat loss */
#define BOARD_CONTROL_JOG                   0x7A    /* [122] Single Maxon: device u8, TPM i32; real-key lease */
#define BOARD_CONTROL_DRIVE                 0x7B    /* [123] forward, left mm/s, rotate mrad/s (3 x int16); real-key lease */
#define BOARD_CONTROL_STOP                  0x7C    /* [124] device u8: 0 all, 17-19 base */

/*  Do not forget to update the table size with the last one command! */
#define TERMINAL_CMD_TABLE_SIZE             (BOARD_CONTROL_STOP + 1)


#ifdef __cplusplus
}
#endif

#endif 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
