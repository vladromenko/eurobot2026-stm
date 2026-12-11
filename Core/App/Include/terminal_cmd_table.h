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
#define BOARD_POWER_ON_PUMP                 0x0B    /* [11] [mask 0..15] Turn on pumps, bits 0-3 = power outputs 1/3/5/7; no data - pumps 1-3 */
#define BOARD_POWER_OFF_PUMP                0x0C    /* [12] [mask 0..15] Turn off pumps; no data - all four */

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

#define BOARD_POWER_ON_VALVES               0x19    /* [25] [mask 0..15] Turn on valves, bits 0-3 = power outputs 2/4/6/8; no data - valves 1-3 */
#define BOARD_POWER_OFF_VALVES              0x1A    /* [26] [mask 0..15] Turn off valves; no data - all four */

/*  Gun: the impeller is 0x0D..0x10, the ball magazine is Dynamixel ID 8 (gun_task.c)  */
#define BOARD_MAGAZINE_SET_ANGLE            0x1B    /* [27] Magazine angle, deg (uint16, 0..300); answers after the move: 1 reached, 0 timeout/error/busy */
#define BOARD_MAGAZINE_GET_ANGLE            0x1C    /* [28] Read the magazine: status (0 ok), angle deg (uint16) */
#define BOARD_MAGAZINE_RELEASE              0x1D    /* [29] Magazine torque off */

/*  Do not forget to update the table size with the last one command! */
#define TERMINAL_CMD_TABLE_SIZE             (BOARD_MAGAZINE_RELEASE + 1)


#ifdef __cplusplus
}
#endif

#endif 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
