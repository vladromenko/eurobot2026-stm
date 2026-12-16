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
	 
#define BOARD_PING                          0x00    /* [0]   Link check, empty response */
#define BOARD_EMERGENCY_STOP                0x01    /* [1]   StopAllActuators(): wheels, steppers, power outputs, servos, Dynamixel torque, impeller */
#define BOARD_AX_GET_ANGLE                  0x02    /* [2]   AX dynamixel on USART3: id -> bus error, angle deg (uint16) */
#define BOARD_AX_SET_ANGLE                  0x03    /* [3]   AX dynamixel on USART3: id, angle deg (uint16); enables torque */

/* Maxon motors */
#define BOARD_SET_SPEED                     0x04    /* [4]   Robot speed: dx, dy m/s, dphi rad/s (3 x float) */
#define BOARD_GET_SPEED                     0x05    /* [5]   Robot speed from the wheel encoders: dx, dy, dphi (3 x float) */
#define BOARD_SET_COORD                     0x06    /* [6]   Odometry coordinates: x, y m, phi rad (3 x float) */
#define BOARD_GET_COORD                     0x07    /* [7]   Odometry coordinates: x, y, phi (3 x float) */

/* Battery */
#define BOARD_GET_BATTERY_STATE             0x08    /* [8]   BMS state, 18 bytes: power, cell voltages, voltage, current, charge, cells */
#define BOARD_SET_BMS_CALIBRATION_VALUE     0x09    /* [9]   BMS calibration: index, value (uint16) */

/*  Box gripper  */
#define BOARD_BOX_GRIPPER_GET_WALL          0x0A    /* [10] Pumps on, 5 cm forward, 1 s hold, gripper up; answers after the sequence */
#define BOARD_BOX_GRIPPER_PUT_WALL          0x0B    /* [11] Gripper down, pumps off, valves released, back off, up; answers after the sequence */
#define BOARD_BOX_GRIPPER_TURN_ON_PUMPS     0x0C    /* [12] pump mask 0..7 (bit i = pump i, left to right): valves closed, then pumps on */
#define BOARD_BOX_GRIPPER_TURN_OFF_PUMPS    0x0D    /* [13] pump mask 0..7: pumps off, then valves open and stay open */
#define BOARD_BOX_GRIPPER_ROTATE            0x0E    /* [14] pos: 0 vertical, 1 horizontal (cursor dynamixel); answers after the move: status, bus error, angle */
#define BOARD_BOX_GRIPPER_BUILD_DOOR        0x0F    /* [15] Two vertical towers and a box across them; answers after the sequence */
#define BOARD_BOX_GRIPPER_UP                0x10    /* [16] Stepper 1 up until the boxes can rotate clear of the ground; answers after the move */
#define BOARD_BOX_GRIPPER_DOWN              0x11    /* [17] Stepper 1 down until the boxes touch the ground; answers after the move */

/*  Gun: impeller and ball magazine  */
#define BOARD_GUN_FIRE                      0x12    /* [18] Impeller on, 8 s spin-up, magazine opens, balls fall out, magazine closes; answers 1 at once */

/*  Grail gripper: pick (PWM5), table (PWM6) and lift (PWM7) servos, stepper lift on Stepper 2  */
#define BOARD_GRAIL_GRIPPER_PLACE_GRAIL     0x13    /* [19] Pick open, table up, lifts down, grab, table down + lifts up 10 cm, release; answers status, last step (1..6, 0 not homed, 0xFF busy) */

/* Imu sensor */
#define BOARD_GET_IMU                       0x14    /* [20] Last MPU-6050 sample: accel g, gyro deg/s, temperature */

/*  Wall gripper  */
#define BOARD_WALL_GRIPPER_GET_WALL         0x15    /* [21] Servos PWM1/PWM2 open, 2 cm forward, servos closed; answers after the sequence */
#define BOARD_WALL_GRIPPER_PUT_WALL         0x16    /* [22] Sequence, not implemented yet: answers 0 */

/*  Debug commands: the API before the sequences above, kept for tools/teleop.py  */
#define BOARD_TOGGLE_GRIPPER                0x17    /* [23] Top and bottom gripper dynamixels: 0 close, 1 open-close cycle */
#define BOARD_POWER_ON_PUMPS                0x18    /* [24] [mask 0..15] Turn on pumps, bits 0-3 = power outputs 1/3/5/7; no data - pumps 1-3 */
#define BOARD_POWER_OFF_PUMPS               0x19    /* [25] [mask 0..15] Turn off pumps; no data - all four */
#define BOARD_IMPELLER_ON                   0x1A    /* [26] Turn the impeller on and optionally set its PWM duty, % */
#define BOARD_IMPELLER_OFF                  0x1B    /* [27] Turn the impeller off (PWM duty 0) */
#define BOARD_IMPELLER_GET_STATE            0x1C    /* [28] Read the impeller state and duty */
#define BOARD_IMPELLER_SET_DUTY             0x1D    /* [29] Set the impeller PWM duty, %, the state is unchanged */
#define BOARD_TOGGLE_GRAIL_PICK_GRIPPER     0x1E    /* [30] Toggle the grail pick servo (PWM5) between its closed and open angles */
#define BOARD_TOGGLE_GRAIL_SHELF_GRIPPER    0x1F    /* [31] Toggle the grail table servo (PWM6) between away and under the grail */
#define BOARD_GRAIL_LIFT_UP                 0x20    /* [32] Raise the grail lift (Stepper 2) by N mm */
#define BOARD_GRAIL_LIFT_DOWN               0x21    /* [33] Lower the grail lift (Stepper 2) by N mm */
#define BOARD_GRIPPER_VERTICAL              0x22    /* [34] Gripper height (Stepper 1), mm above the floor (uint16) */
#define BOARD_TOGGLE_CURSOR                 0x23    /* [35] Cursor dynamixel: 1 horizontal, 0 vertical; answers status, bus error, angle */
#define BOARD_GRIPPER_SLIDE                 0x24    /* [36] Gripper along the rack (pinion), int32 mm from the middle, +-75, between the end angles */
#define BOARD_POWER_ON_VALVES               0x25    /* [37] [mask 0..15] Valve outputs on (normally open valves: closed), bits 0-3 = outputs 2/4/6/8; no data - 1-3 */
#define BOARD_POWER_OFF_VALVES              0x26    /* [38] [mask 0..15] Valve outputs off (valves open); no data - all four */
#define BOARD_MAGAZINE_SET_ANGLE            0x27    /* [39] Magazine servo (PWM4) angle, deg (uint16, 0..180); answers after 0.5 s: 1 done, 0 bad angle/busy firing */
#define BOARD_MAGAZINE_GET_ANGLE            0x28    /* [40] Magazine: 0, the last angle sent, deg (uint16) */
#define BOARD_MAGAZINE_RELEASE              0x29    /* [41] Magazine servo pulses off */
#define BOARD_BOX_GRIPPER_HOME              0x2A    /* [42] Home the height by the upper limit switch, then the start height; answers after */
#define BOARD_BOX_GRIPPER_GET_STATE         0x2B    /* [43] Upper switch, homed, height mm above the floor (int16), rack switch, rack homed */

#define BOARD_GET_LIMIT_SWITCHES            0x2C    /* [44] Which switches are enabled, all limit switch inputs as they are, homed flags */
#define BOARD_RACK_JOG                      0x2D    /* [45] Slider: slowly by int16 pinion deg, no rack limits; answers status + BOARD_RACK_GET data */
#define BOARD_RACK_GET                      0x2E    /* [46] Slider: status, pinion angle, left end angle, right end angle (int32), angle (uint16) */
#define BOARD_RACK_SET_LIMIT                0x2F    /* [47] Slider: the pinion angle here is the left (0) or the right (1) end of the rack */
#define BOARD_GRAIL_SERVO_SET_ANGLE         0x30    /* [48] [servo 0 pick / 1 table / 2 lift, angle 0..255 deg, no limit]; answers status, the three last angles */
#define BOARD_PCA9685_SCAN                  0x31    /* [49] PCA9685 bus (I2C1 for now) reset, PCA9685 init again; answers int8 init status, count, the 7-bit addresses that answer */

/*  Do not forget to update the table size with the last one command! */
#define TERMINAL_CMD_TABLE_SIZE             (BOARD_PCA9685_SCAN + 1)

#ifdef __cplusplus
}
#endif

#endif 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
