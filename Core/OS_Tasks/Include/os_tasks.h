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
#ifndef __OS_TASKS_H
#define __OS_TASKS_H

#ifdef __cplusplus
 extern "C" {
#endif
	 
#include "std_def.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"


struct os_task_base_s{
    void (*CreateTask)(UBaseType_t uxPriority);
    TaskHandle_t (*GetTaskHandle)(void);
};

extern const struct os_task_base_s ButtonsCallbackTask;
extern const struct os_task_base_s ButtonsPollTask;
extern const struct os_task_base_s DemoTask;
extern const struct os_task_base_s GameTask;
extern const struct os_task_base_s OdometryTask;
extern const struct os_task_base_s TerminalTask;
extern const struct os_task_base_s BoxGripperTask;
extern const struct os_task_base_s WallGripperTask;
extern const struct os_task_base_s GunTask;
extern const struct os_task_base_s GrailGripperTask;
extern const struct os_task_base_s ImuTask;

/* Last MPU-6050 sample (imu_task.c), returns 1 if the sensor answers */
struct mpu6050_data_s;
uint8_t IMU_GetData(struct mpu6050_data_s* data);
/* Last I2C_MASTER_ERROR_* code and the address that answered (0 if none) */
void IMU_GetDiag(int8_t* last_error, uint8_t* addr);

/* grail_lift_cmd values */
#define GRAIL_LIFT_UP               1
#define GRAIL_LIFT_DOWN             2

/* grail_cmd values (grail_gripper_task.c) */
#define GRAIL_CMD_NONE              0
#define GRAIL_CMD_PLACE             1
#define GRAIL_CMD_SERVO             2       // BOARD_GRAIL_SERVO_SET_ANGLE: grail_servo_index to grail_servo_target
/* grail_servo_index values */
#define GRAIL_SERVO_PICK            0
#define GRAIL_SERVO_TABLE           1
#define GRAIL_SERVO_LIFT            2
#define GRAIL_SERVOS                3

/* gripper_cmd values */
#define GRIPPER_CMD_NONE            0
#define GRIPPER_CMD_TOGGLE          1
#define GRIPPER_CMD_VERTICAL        2
#define GRIPPER_CMD_CURSOR          3
#define GRIPPER_CMD_SLIDE           4
#define GRIPPER_CMD_GET_WALL        5
#define GRIPPER_CMD_PUT_WALL        6
#define GRIPPER_CMD_BUILD_DOOR      7
#define GRIPPER_CMD_HOME            8
#define GRIPPER_CMD_RACK_JOG        9
#define GRIPPER_CMD_RACK_READ       10
#define GRIPPER_CMD_RACK_SET_LIMIT  11

/* Box gripper, shared by the terminal commands and the box_gripper_task.c sequences */
/* Stepper 1 heights of the gripper, mm above the floor, measured on the robot. The top (BOX_GRIPPER_TOP_MM)
   is the upper switch, or without it the power-on position. The gripper never goes below BOX_GRIPPER_DOWN_MM */
#define BOX_GRIPPER_TOP_MM          330     // the upper switch / the power-on position
#define BOX_GRIPPER_START_MM        BOX_GRIPPER_UP_MM   // the height after homing, before the match
#define BOX_GRIPPER_UP_MM           270     // working height: the boxes are lifted and can rotate
#define BOX_GRIPPER_DOWN_MM         210     // the boxes touch the floor
/* Three pumps, 0 to 2 from left to right: pump / valve pairs PO1/PO2, PO3/PO4, PO5/PO6 */
#define BOX_GRIPPER_PUMPS           3
/* A pump that is turned off opens its valve, which then stays open; the vacuum is released in this time */
#define BOX_VALVE_RELEASE_MS        300
/* The valves are normally open: a valve is closed while its power output is on (0 - the other way round).
   Every open / close of a box gripper valve goes through these two */
#define BOX_VALVES_NORMALLY_OPEN    1
#define BOX_VALVES_OPEN(spi_gpo, pins)  do { if (BOX_VALVES_NORMALLY_OPEN) (spi_gpo)->ResetOutputPin(pins); \
                                             else (spi_gpo)->SetOutputPin(pins); } while (0)
#define BOX_VALVES_CLOSE(spi_gpo, pins) do { if (BOX_VALVES_NORMALLY_OPEN) (spi_gpo)->SetOutputPin(pins); \
                                             else (spi_gpo)->ResetOutputPin(pins); } while (0)

/* wall_gripper_cmd values (wall_gripper_task.c) */
#define WALL_GRIPPER_CMD_NONE       0
#define WALL_GRIPPER_CMD_GET_WALL   1
#define WALL_GRIPPER_CMD_PUT_WALL   2

/* magazine_cmd values (gun_task.c) */
#define MAGAZINE_CMD_NONE           0
#define MAGAZINE_CMD_MOVE           1
#define MAGAZINE_CMD_RELEASE        2
#define MAGAZINE_MAX_ANGLE          180     // RC servo on PWM4
/* BOARD_GUN_FIRE magazine angles, deg: calibrated with teleop keys 6/7 (BOARD_MAGAZINE_SET_ANGLE) */
#define GUN_MAGAZINE_CLOSED_ANGLE   80      // the start position: the balls are held
#define GUN_MAGAZINE_OPEN_ANGLE     120     // turned down to the end: the balls fall out

/* Grail servos (grail_gripper_task.c): the last angles sent, GRAIL_SERVO_PICK / TABLE / LIFT */
void GrailServoAngles(uint8_t angles[GRAIL_SERVOS]);
int GrailPca9685Init(void);

/* Box gripper height (box_gripper_task.c) */
uint8_t BoxGripperTopSwitchPressed(void);
uint8_t BoxGripperHomed(void);
uint8_t BoxGripperSlideSwitchPressed(void);
uint8_t BoxGripperSlideHomed(void);
/* Rack (slider) counted position and its ends, pinion deg, 0 - the middle; the last angle read */
void BoxGripperRackState(int32_t* pos, int32_t* left, int32_t* right, uint16_t* raw);
/* Grail lift switches as they are and the servo lift homing (grail_gripper_task.c) */
uint8_t GrailTopSwitchPressed(void);
uint8_t GrailServoLiftSwitchPressed(void);
uint8_t GrailServoLiftHomed(void);
int16_t BoxGripperHeightMm(void);
/* Drive along the robot x axis by the odometry, speed > 0 forward; 1 - the distance is reached (box_gripper_task.c) */
uint8_t DriveAlongX(float distance_m, float speed_ms, uint32_t timeout_ms);

void Dbg(const char* s);

#ifdef __cplusplus
}
#endif

#endif 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
