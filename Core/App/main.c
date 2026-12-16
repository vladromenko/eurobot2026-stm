/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "board_hw_config.h"
#include "spi_gpo.h" 
#include "spi_gpo_defines.h"
#include "board_gpio_defines.h"
#include "board_gpio_config.h"
#include "robot_gpio_config.h"
#include "maxon.h" 
#include "stepper.h" 
#include "rc_servo.h" 
#include "byte2word.h"
#include "pwm.h"

#include "dynamixel_master.h"
#include "dynamixel_ax.h" 
#include "usartx_communication.h" 


#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

#include "os_tasks.h" 
#include "hl_rtu.h"
#include "serial.h"
#include "hw_instance.h"
#include "impeller.h"
#include "pca9685.h"
#include "robot_gpio_defines.h"
#include "stm32f4xx_ll_usart.h"


volatile int PCA9685_InitStatus;

/**
  * @brief  The application entry point.
  * @retval int
  */
void Dbg(const char* s)
{
  while(*s){
    while(!LL_USART_IsActiveFlag_TXE(USART1));
    LL_USART_TransmitData8(USART1, (uint8_t)(*s++));
  }
  while(!LL_USART_IsActiveFlag_TC(USART1));
}

int main(void)
{
  const struct hw_instance_s* hw = GetHwInstance();
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
	SYSCFG_PWR_Init();
	SystemClockConfig();
	
	/*	IT IS IMPORTANT FOR FreeRTOS	*/
	NVIC_SetPriorityGrouping(0);
	
	HW_ClockConfig();
	Board_GPIO_Config();
	Robot_GPIO_Config();

	I2C1_Init();
	I2C2_Init();
	/* Cup servos use PWM5/6. Do not initialize unused PCA9685 outputs. */

	SPI1_Board_HW_Init();
	hw->spi_gpo->ResetOutputPin(SPI_GPO_ALL);

	

	USART1_TerminalInit();
	Dbg("[init] USART1 ok\r\n");
	USART3_DynamixelInit();
	UART4_RS485_Init();
  UART5_SerialInit();
	USART6_RS485_Init();
	Dbg("[init] all USARTs ok\r\n");

	
	
	TIM1_Steppers_PWM_Init();
	TIM4_PWM_Group1234_Init();
	TIM5_PWM_Group5678_Init();
	Impeller.Init(); /* PWM8 / TIM9, duty 0 at startup. */
	PWM.SetGroupFrequency(PWM_GROUP_5678, 50);
  /* No servo pulses until an explicit command: PWM1/2 wall gripper (TIM4 is 50 Hz), PWM4 gun magazine,
     PWM5/6/7 grail gripper. */
  PWM.SetOutput_CC(PWM_OUTPUT_1, 0);
  PWM.SetOutput_CC(PWM_OUTPUT_2, 0);
  PWM.SetOutput_CC(PWM_OUTPUT_4, 0);
  PWM.SetOutput_CC(PWM_OUTPUT_5, 0);
  PWM.SetOutput_CC(PWM_OUTPUT_6, 0);
  PWM.SetOutput_CC(PWM_OUTPUT_7, 0);

  TIM8_WS2812B_Init();
	TIM14_USARTx_TimeoutInit();
	Dbg("[init] timers ok\r\n");

	#if defined (ROBOT_BIG)

		

	#endif

	#if defined (ROBOT_GUIDO)

		

	#endif

	#if defined (ROBOT_BIG)

		

	#endif

  
  /*  Binding USART ports with protocols  */
  hw->usartx->BindProtocol(USART3, hw->dynamixel_master->GetProtocol());
  hw->usartx->BindProtocol(USART6, hw->dynamixel_master->GetProtocol());
  hw->usartx->BindProtocol(UART4, hw->dynamixel_master->GetProtocol());
  hw->usartx->BindProtocol(UART5, hw->serial->GetProtocol());
  hw->usartx->BindProtocol(USART1, hw->hl_rtu->GetProtocol());
  Dbg("[init] protocols bound\r\n");

  /*  Creating tasks  */
#if EUROBOT_MECHANISM_ONLY
  TerminalTask.CreateTask(1);
  GunTask.CreateTask(1);
  GrailGripperTask.CreateTask(1);
#else
	ButtonsPollTask.CreateTask(3);
  ButtonsCallbackTask.CreateTask(2);
	OdometryTask.CreateTask(1);
	TerminalTask.CreateTask(1);
  GameTask.CreateTask(1);
  // DemoTask.CreateTask(3);

  BoxGripperTask.CreateTask(1);
  WallGripperTask.CreateTask(1);
  GunTask.CreateTask(1);
  GrailGripperTask.CreateTask(1);
#if !GRAIL_PCA9685_ON_I2C1
  ImuTask.CreateTask(1);    // I2C1 is taken by the PCA9685 expansion board for now
#endif
#endif
  Dbg("[init] tasks created\r\n");
  // Experimental_Task_1.CreateTask(1);


  /*  Run scheduler  */
  Dbg("[init] starting scheduler\r\n");
  vTaskStartScheduler();
	
  while (1);
}
	



/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
