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
extern const struct os_task_base_s GripperTask;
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

/* gripper_cmd values */
#define GRIPPER_CMD_NONE            0
#define GRIPPER_CMD_TOGGLE          1
#define GRIPPER_CMD_VERTICAL        2
#define GRIPPER_CMD_CURSOR          3
#define GRIPPER_CMD_SLIDE           4

/* magazine_cmd values (gun_task.c) */
#define MAGAZINE_CMD_NONE           0
#define MAGAZINE_CMD_MOVE           1
#define MAGAZINE_CMD_RELEASE        2
#define MAGAZINE_MAX_ANGLE          300

void Dbg(const char* s);

#ifdef __cplusplus
}
#endif

#endif 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
