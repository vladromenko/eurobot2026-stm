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
#include "main.h"
#include "board_gpio_config.h"
#include "board_hw_config.h"
#include "hw_instance.h"
#include "os_tasks.h"
#include "spi_gpo_defines.h"
#include "odom_bench.h"

int main(void)
{
    const struct hw_instance_s *hw = GetHwInstance();
    SYSCFG_PWR_Init();
    SystemClockConfig();
    NVIC_SetPriorityGrouping(0);
    HW_ClockConfig();
    Board_GPIO_Config();
    SPI1_Board_HW_Init();
    hw->spi_gpo->ResetOutputPin(SPI_GPO_ALL);
    USART1_TerminalInit();
    USART6_RS485_Init();
    UART4_RS485_Init();
    TIM14_USARTx_TimeoutInit();
    I2C1_Init();

    hw->usartx->BindProtocol(USART1, hw->hl_rtu->GetProtocol());
    hw->usartx->BindProtocol(USART6, hw->dynamixel_master->GetProtocol());
    hw->usartx->BindProtocol(UART4, hw->dynamixel_master->GetProtocol());
    OdomBenchStart();
    ImuTask.CreateTask(1);
    vTaskStartScheduler();
    for (;;) {}
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {}
}
