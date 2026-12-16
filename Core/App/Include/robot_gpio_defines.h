/**
  ******************************************************************************
  * @file    	GPIOs_Defines.h
  * @brief   HAL configuration file.
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPIO_ROBOT_DEFINES_H
#define __GPIO_ROBOT_DEFINES_H

#ifdef __cplusplus
 extern "C" {
#endif

#include "board_gpio_defines.h"


/*  Common Robot Pins  */
#define	STARTING_CORD_BTN_GPIO14_PC15			GPIO27_PC15
#define	PLAYGROUND_SIDE_BTN_GPIO13_PE6	  GPIO25_PE6
#define	STRATEGY_BTN_GPIO12_PE5				    GPIO23_PE5
#define	MAXON_ENABLE_BTN_GPIO11_PE2				GPIO21_PE2

/* Impeller from lymunt-2026: direct 1 kHz PWM, PA3 / TIM9 CH2. */
#define IMPELLER_SPEED_GPIO_PORT        GPIOA
#define IMPELLER_SPEED_PWM8_PA3         PWM8_PA3

/* Which limit switches below are connected: 0 - not yet. Then nothing drives towards that switch and
   the mechanism is assumed at its top at power-on (the rack - in its middle, PINION_START_ANGLE).
   The inputs are read in any case for BOARD_GET_LIMIT_SWITCHES (./start.sh --switches) */
#define	BOX_GRIPPER_TOP_SWITCH_ENABLED		0		// box gripper height. TODO: 1 once the switch reads pressed
#define	BOX_GRIPPER_SLIDE_SWITCH_ENABLED	0		// TODO: 1 once the rack switch is connected
#define	GRAIL_SWITCHES_ENABLED				0		// TODO: 1 once both grail lift switches are connected

/* Grail lift upper limit switch: homing of Stepper 2. TODO: the input and its level are not confirmed */
#define	GRAIL_TOP_SWITCH_GPIO_PORT			GPIOD
#define	GRAIL_TOP_SWITCH_GPIO8_PD0			GPIO8_PD0
#define	GRAIL_TOP_SWITCH_PRESSED			0		// input level while pressed: 0 - the switch closes to GND

/* Grail servo lift (PWM7) upper limit switch. TODO: the input and its level are not confirmed */
#define	GRAIL_SERVO_LIFT_SWITCH_GPIO_PORT	GPIOC
#define	GRAIL_SERVO_LIFT_SWITCH_GPIO6_PC11	GPIO6_PC11
#define	GRAIL_SERVO_LIFT_SWITCH_PRESSED		0		// input level while pressed: 0 - the switch closes to GND


/* Box gripper upper limit switch: homing of Stepper 1. TODO: the input and its level are not confirmed */
#define	BOX_GRIPPER_TOP_SWITCH_GPIO_PORT	GPIOC
#define	BOX_GRIPPER_TOP_SWITCH_GPIO28_PC14	GPIO28_PC14
#define	BOX_GRIPPER_TOP_SWITCH_PRESSED		0		// input level while pressed: 0 - the switch closes to GND

/* Box gripper rack (slide) limit switch at one end: homing of the pinion. TODO: the input and its level are not confirmed */
#define	BOX_GRIPPER_SLIDE_SWITCH_GPIO_PORT	GPIOD
#define	BOX_GRIPPER_SLIDE_SWITCH_GPIO7_PD1	GPIO7_PD1
#define	BOX_GRIPPER_SLIDE_SWITCH_PRESSED	0		// input level while pressed: 0 - the switch closes to GND


/*  Specific Robot GUIDO Pins  */
#if defined (ROBOT_GUIDO)

#define	CART_FRONT_BTN_GPIOD_PIN4			LL_GPIO_PIN_4
#define	CART_BACK_BTN_GPIOD_PIN3			LL_GPIO_PIN_3
#define	STATUE_BTN_GPIOD_PIN7				  LL_GPIO_PIN_7

#endif

/*  Specified Robot BIG Pins  */
#if defined (ROBOT_BIG)

#define	STEPPER_LEFT_BTN_GPIOD_PIN4			LL_GPIO_PIN_4
#define	STEPPER_RIGHT_BTN_GPIOD_PIN3		LL_GPIO_PIN_3
#define	GRIPPER_BTN_GPIOD_PIN7				  LL_GPIO_PIN_7

#endif


#ifdef __cplusplus
}
#endif

#endif

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
