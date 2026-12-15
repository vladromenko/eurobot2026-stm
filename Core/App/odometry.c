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

#include "odometry.h" 
#include "stm32f4xx_ll_gpio.h"
#include "board_gpio_defines.h"
#include "byte2word.h" 
#include "maxon.h" 

#include "kinematics.h"
#include "bus_device.h"
#include "hw_instance.h"
#include <string.h>
#include <stdbool.h>




struct coord_s path;
static int32_t previous_ticks[3];
static TickType_t previous_time;
static bool have_reference;

static void Init(void)
{
  /* Maxon counters may already be running when the STM32 restarts. */
  have_reference = false;
  path.x = 0;
  path.y = 0;
  path.phi = 0;
}

static void SetCoord(struct coord_s* coord)
{
  path.x = coord->x;
  path.y = coord->y;
  path.phi = coord->phi;
}

static void GetCoord(struct coord_s* coord)
{
  coord->x = path.x;
  coord->y = path.y;
  coord->phi = path.phi;
}

/* Only correct outgoing setpoints. Preserve raw encoder and speed feedback. */
static int32_t DriveCommand(int32_t ideal)
{
  uint32_t magnitude = ideal < 0 ? 0U - (uint32_t)ideal : (uint32_t)ideal;
  if (magnitude <= 200000U)
    return ideal;
  /* Subtract 14.5% of the excess, rounded without overflowing 32 bits. */
  uint32_t excess = magnitude - 200000U;
  magnitude -= (excess / 200U) * 29U + ((excess % 200U) * 29U + 100U) / 200U;
  return ideal < 0 ? -(int32_t)magnitude : (int32_t)magnitude;
}

static void SetSpeed(struct speed_s* speed)
{
  const struct hw_instance_s* hw = GetHwInstance();
  int32_t tpm[3];

  Kinematics.SpeedTo_TPM(speed,tpm);
  for (unsigned i = 0; i < 3; ++i)
    tpm[i] = DriveCommand(tpm[i]);

  hw->maxon->Set_TPM(hw->bus_devices[MAXON_MOTOR_1].usart, hw->bus_devices[MAXON_MOTOR_1].id, tpm[0]);
  hw->maxon->Set_TPM(hw->bus_devices[MAXON_MOTOR_2].usart, hw->bus_devices[MAXON_MOTOR_2].id, tpm[1]);
  hw->maxon->Set_TPM(hw->bus_devices[MAXON_MOTOR_3].usart, hw->bus_devices[MAXON_MOTOR_3].id, tpm[2]);
}

static void GetSpeed(struct speed_s* speed)
{
  const struct hw_instance_s* hw = GetHwInstance();
  int32_t tpm[3] = {0}; /* Failed reads leave their output unchanged. */

  hw->maxon->Get_TPM(hw->bus_devices[MAXON_MOTOR_1].usart, hw->bus_devices[MAXON_MOTOR_1].id, tpm);
  hw->maxon->Get_TPM(hw->bus_devices[MAXON_MOTOR_2].usart, hw->bus_devices[MAXON_MOTOR_2].id, tpm+1);
  hw->maxon->Get_TPM(hw->bus_devices[MAXON_MOTOR_3].usart, hw->bus_devices[MAXON_MOTOR_3].id, tpm+2);

  Kinematics.TPM_ToSpeed(tpm,speed);
}

static void UpdatePath(void)
{
  const struct hw_instance_s* hw = GetHwInstance();

  int32_t ticks_new[3];
  int32_t d_ticks[3];
  uint8_t error = 0;

  error |= hw->maxon->GetTotalTicks(hw->bus_devices[MAXON_MOTOR_1].usart, hw->bus_devices[MAXON_MOTOR_1].id, ticks_new);
  error |= hw->maxon->GetTotalTicks(hw->bus_devices[MAXON_MOTOR_2].usart, hw->bus_devices[MAXON_MOTOR_2].id, ticks_new+1);
  error |= hw->maxon->GetTotalTicks(hw->bus_devices[MAXON_MOTOR_3].usart, hw->bus_devices[MAXON_MOTOR_3].id, ticks_new+2);

  if(error)
    return;

  TickType_t now = xTaskGetTickCount();
  if (have_reference)
  {
    for (unsigned i = 0; i < 3; ++i)
    {
      uint32_t delta = (uint32_t)ticks_new[i] - (uint32_t)previous_ticks[i];
      d_ticks[i] = delta <= INT32_MAX ? (int32_t)delta : -1 - (int32_t)(UINT32_MAX - delta);
    }
    uint32_t dt_ms = (now - previous_time) * portTICK_PERIOD_MS;
    if (KinematicsDeltaPlausible(d_ticks, dt_ms))
      Kinematics.UpdatePath(d_ticks, &path);
    else
    {
      /* Discard an outlier and rebase on the next complete read. */
      have_reference = false;
      return;
    }
  }
  memcpy(previous_ticks, ticks_new, sizeof(previous_ticks));
  previous_time = now;
  have_reference = true;
}

const struct odometry_s Odometry = {.Init = Init,
                                    .SetCoord = SetCoord,
                                    .GetCoord = GetCoord,
                                    .SetSpeed = SetSpeed,
                                    .GetSpeed = GetSpeed,
                                    .UpdatePath = UpdatePath};

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
