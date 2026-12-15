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
#include "kinematics.h"
#include "arm_math.h"
#include <math.h>
#include "robot_behavior_routine.h" 
#include "stm32f4xx_ll_tim.h"
#include "board_gpio_defines.h"



/* Physical dimensions and rolling calibration are kept separate. */
#define WHEEL_RADIUS_M           0.030f
#define WHEEL_ARM_M              0.1217f
#define GEAR_RATIO               28.0f
#define ENCODER_TICKS_PER_TURN   4096.0f
#define NOMINAL_M_PER_TICK       (2.0f * PI * WHEEL_RADIUS_M / (GEAR_RATIO * ENCODER_TICKS_PER_TURN))
#define EFFECTIVE_ARM_M          (WHEEL_ARM_M - 0.0013f)

/* Maxon IDs 34, 33, 35 respectively. Each currently rolls 1.567 um/tick. */
static const float meters_per_tick[3] = {
    NOMINAL_M_PER_TICK * 0.9534235f,
    NOMINAL_M_PER_TICK * 0.9534235f,
    NOMINAL_M_PER_TICK * 0.9534235f
};

#define cos30 	0.8660254f
#define cos60 	0.5f

/*	Every wheel turns opposite to the original geometry (checked on the robot: forward, left and
	counter-clockwise were all reversed), so all columns of the direct matrix and all rows of the
	inverse have the opposite sign. The rotation column / row is set in MatrixInit().	*/
float direct_matrix[9] = { 	-cos30, -cos60, -1,
							cos30, -cos60, -1,
							0,		1,		-1	};

float inverse_matrix[9] = {	-1/(2.0f*cos30), 1/(2.0f*cos30), 0,
							-0.3333333f, -0.3333333f,	0.6666666f,
							-0.3333333f, -0.3333333f, -0.3333333f	};

														

arm_matrix_instance_f32 arm_direct_matrix;
arm_matrix_instance_f32 arm_inverse_matrix;



static void MatrixInit(void)
{
	arm_mat_init_f32(&arm_direct_matrix, 3, 3, direct_matrix);
	arm_mat_init_f32(&arm_inverse_matrix, 3, 3, inverse_matrix);
	
	/* Assign the geometry directly: repeated initialization must not multiply it again. */
	direct_matrix[2] = direct_matrix[5] = direct_matrix[8] = -EFFECTIVE_ARM_M;
	inverse_matrix[6] = inverse_matrix[7] = inverse_matrix[8] = -0.3333333f / EFFECTIVE_ARM_M;

}

static void SpeedTo_TPM(struct speed_s* speed, int32_t* tpm)
{
	arm_matrix_instance_f32 speed_matrix;
	arm_matrix_instance_f32 ms_matrix;
	float ms[3];
	
	arm_mat_init_f32(&speed_matrix, 3, 1, (float*)speed);
	arm_mat_init_f32(&ms_matrix, 3, 1, ms);
											
	arm_mat_mult_f32(&arm_direct_matrix, &speed_matrix, &ms_matrix);

	tpm[0] = (int32_t)(60.0f * ms[0] / meters_per_tick[0]);
	tpm[1] = (int32_t)(60.0f * ms[1] / meters_per_tick[1]);
	tpm[2] = (int32_t)(60.0f * ms[2] / meters_per_tick[2]);
}

static void TPM_ToSpeed(int32_t* tpm, struct speed_s* speed)
{
	arm_matrix_instance_f32 speed_matrix;
	arm_matrix_instance_f32 ms_matrix;
	float ms[3];

	ms[0] = tpm[0] * meters_per_tick[0] / 60.0f;
	ms[1] = tpm[1] * meters_per_tick[1] / 60.0f;
	ms[2] = tpm[2] * meters_per_tick[2] / 60.0f;
	
	arm_mat_init_f32(&speed_matrix, 3, 1, (float*)speed);
	arm_mat_init_f32(&ms_matrix, 3, 1, ms);
											
	arm_mat_mult_f32(&arm_inverse_matrix, &ms_matrix, &speed_matrix);
}

static void UpdatePath(int32_t* d_ticks, struct coord_s* path)
{
	float d_m[3];
	struct coord_s d_coord;

	d_m[0] = d_ticks[0] * meters_per_tick[0];
	d_m[1] = d_ticks[1] * meters_per_tick[1];
	d_m[2] = d_ticks[2] * meters_per_tick[2];

	arm_matrix_instance_f32 d_ms_matrix;
	arm_matrix_instance_f32 d_coord_matrix;
	
	arm_mat_init_f32(&d_ms_matrix, 3, 1, d_m);
	arm_mat_init_f32(&d_coord_matrix, 3, 1, (float*)&d_coord);
											
	arm_mat_mult_f32(&arm_inverse_matrix, &d_ms_matrix, &d_coord_matrix);

    /* SE(2) exponential for a constant body twist over this encoder interval. */
    const float half = 0.5f * d_coord.phi;
    const float heading = path->phi + half;
    const float scale = fabsf(half) > 1e-4f ? sinf(half) / half : 1.0f;
    const float c = cosf(heading), sn = sinf(heading);
    path->x += scale * (c * d_coord.x - sn * d_coord.y);
    path->y += scale * (sn * d_coord.x + c * d_coord.y);
    path->phi += d_coord.phi;
    if (fabsf(path->phi) > 2.0f * PI)
        path->phi = fmodf(path->phi, 2.0f * PI);
}

int KinematicsDeltaPlausible(const int32_t ticks[3], uint32_t dt_ms)
{
    if (dt_ms == 0 || dt_ms > 250)
        return 0;
    /* Allow 2 m/s per wheel plus 3 mm for read skew and clock quantization. */
    for (unsigned i = 0; i < 3; ++i)
        if (fabsf((float)ticks[i]) * meters_per_tick[i] > 0.003f + 0.002f * dt_ms)
            return 0;
    return 1;
}

void SpeedTo_TPM_2(struct speed_s* speed, int32_t* tpm)
{
    SpeedTo_TPM(speed, tpm);
    LL_GPIO_SetOutputPin(GPIOA, PWM7_PA2);
}

const struct kinematics_s Kinematics = {.MatrixInit = MatrixInit,
										.SpeedTo_TPM = SpeedTo_TPM,
										.TPM_ToSpeed = TPM_ToSpeed,
										.UpdatePath = UpdatePath};

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
