/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         functions.c
  * @brief        This file provides code for the MSP Initialization
  *               and de-Initialization codes.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "bus_device.h"


/*  Wheels 1 and 2 differ only in the sign of dx in kinematics.c: swapping their IDs swaps
    forward and backward (55b23dd had 0x22/0x21 and W drove the robot backward)  */
const struct bus_device_s bus_devices[BUS_DEVICES_NUMBER] = {[ MAXON_MOTOR_1] = {USART6, 0x21},
                                                             [ MAXON_MOTOR_2] = {USART6, 0x22},
                                                             [ MAXON_MOTOR_3] = {USART6, 0x23},
                                                             [     BMS_BOARD] = { UART4, 0x11},
                                                             [   GRIPPER_TOP] = {USART3,  103},
                                                             [GRIPPER_BOTTOM] = {USART3,  102},
                                                             [  GRIPPER_CURSOR] = {USART3,   13},
                                                             [  GRIPPER_PINION] = {USART3,  106},
                                                             [   DXL_MAGAZINE] = {USART3,    8}};

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
