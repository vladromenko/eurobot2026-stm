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
#include "stm32f4xx_ll_gpio.h"
#include "robot_gpio_defines.h"
#include "robot_gpio_config.h"


void Robot_GPIO_Config(void)
{
	LL_GPIO_InitTypeDef GPIO_Struct;

	/*	Common Robot Pins ------------------------------------------------------------------*/

	/*	STARTING_CORD_BTN_GPIO14_PC15	*/
	GPIO_Struct.Pin = STARTING_CORD_BTN_GPIO14_PC15;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOC, &GPIO_Struct);
	
	/*	PLAYGROUND_SIDE_BTN_GPIO13_PE6	*/
	GPIO_Struct.Pin = PLAYGROUND_SIDE_BTN_GPIO13_PE6;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOE, &GPIO_Struct);
	
	/*	STRATEGY_BTN_GPIO12_PE5	*/
	GPIO_Struct.Pin = STRATEGY_BTN_GPIO12_PE5;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOE, &GPIO_Struct);
	
	/*	MAXON_ENABLE_BTN_GPIO11_PE2	*/
	GPIO_Struct.Pin = MAXON_ENABLE_BTN_GPIO11_PE2;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOE, &GPIO_Struct);

	/*	GRAIL_TOP_SWITCH_GPIO8_PD0	*/
	GPIO_Struct.Pin = GRAIL_TOP_SWITCH_GPIO8_PD0;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_UP;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;

	LL_GPIO_Init(GRAIL_TOP_SWITCH_GPIO_PORT, &GPIO_Struct);

	/*	GRAIL_SERVO_LIFT_SWITCH_GPIO6_PC11	*/
	GPIO_Struct.Pin = GRAIL_SERVO_LIFT_SWITCH_GPIO6_PC11;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_UP;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;

	LL_GPIO_Init(GRAIL_SERVO_LIFT_SWITCH_GPIO_PORT, &GPIO_Struct);

	/*	BOX_GRIPPER_TOP_SWITCH_GPIO28_PC14	*/
	GPIO_Struct.Pin = BOX_GRIPPER_TOP_SWITCH_GPIO28_PC14;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_UP;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;

	LL_GPIO_Init(BOX_GRIPPER_TOP_SWITCH_GPIO_PORT, &GPIO_Struct);

	/*	BOX_GRIPPER_SLIDE_SWITCH_GPIO7_PD1	*/
	GPIO_Struct.Pin = BOX_GRIPPER_SLIDE_SWITCH_GPIO7_PD1;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_UP;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;

	LL_GPIO_Init(BOX_GRIPPER_SLIDE_SWITCH_GPIO_PORT, &GPIO_Struct);
	

	/*	Specific Robot Pins ------------------------------------------------------------------*/

	/*  Specific Robot GUIDO Pins  */
	#if defined (ROBOT_GUIDO)

	/*	CART_FRONT_BTN_GPIOD_PIN4	*/
	GPIO_Struct.Pin = CART_FRONT_BTN_GPIOD_PIN4;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOD, &GPIO_Struct);
	
	/*	CART_BACK_BTN_GPIOD_PIN3	*/
	GPIO_Struct.Pin = CART_BACK_BTN_GPIOD_PIN3;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOD, &GPIO_Struct);
	
	/*	STATUE_BTN_GPIOD_PIN7	*/
	GPIO_Struct.Pin = STATUE_BTN_GPIOD_PIN7;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOD, &GPIO_Struct);
	
	#endif
	

	/*  Specific Robot BIG Pins  */
	#if defined (ROBOT_BIG)

	/*	STEPPER_LEFT_BTN_GPIOD_PIN4	*/
	GPIO_Struct.Pin = STEPPER_LEFT_BTN_GPIOD_PIN4;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOD, &GPIO_Struct);
	
	/*	STEPPER_RIGHT_BTN_GPIOD_PIN3	*/
	GPIO_Struct.Pin = STEPPER_RIGHT_BTN_GPIOD_PIN3;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOD, &GPIO_Struct);
	
	/*	GRIPPER_BTN_GPIOD_PIN7	*/
	GPIO_Struct.Pin = GRIPPER_BTN_GPIOD_PIN7;
	GPIO_Struct.Mode = LL_GPIO_MODE_INPUT;
	GPIO_Struct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
	GPIO_Struct.Pull = LL_GPIO_PULL_DOWN;
	GPIO_Struct.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
	
	LL_GPIO_Init(GPIOD, &GPIO_Struct);
	
	#endif
	
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
