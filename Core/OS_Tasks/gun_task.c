/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         gun_task.c
  * @brief        Gun: impeller PWM (applied every 10 ms) and the ball magazine
  *               (Dynamixel ID 8 on USART3, absolute angle 0..300 deg).
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "os_tasks.h"
#include "impeller.h"
#include "dynamixel_ax.h"
#include "bus_device.h"
#include "hw_instance.h"

/* Set by the terminal commands, magazine_cmd is cleared by the task when done */
volatile uint8_t magazine_cmd = MAGAZINE_CMD_NONE;
volatile uint8_t magazine_cmd_status = 0;   // 1 - reached, 0 - timeout or bus error
volatile uint16_t magazine_target;          // deg, 0..MAGAZINE_MAX_ANGLE


#define TASK_STACK_SIZE             512
#define GUN_TASK_PERIOD_MS          10

/* Same as the magazine bench test on fix/demo-release */
#define MAGAZINE_SPEED              150     // 0..1023
#define MAGAZINE_TOLERANCE          3       // deg
#define MAGAZINE_POLL_MS            50
#define MAGAZINE_TIMEOUT_MS         4000    // a full 300 deg sweep, the terminal handler waits a bit longer


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;

static uint8_t moving;
static TickType_t move_start, last_poll;


static void FinishMagazine(uint8_t status)
{
    moving = 0;
    magazine_cmd_status = status;
    magazine_cmd = MAGAZINE_CMD_NONE;
}

/* Never blocks for the whole move, so the impeller keeps its 10 ms period */
static void MagazineUpdate(const struct hw_instance_s* hw)
{
    const struct bus_device_s* d = &hw->bus_devices[DXL_MAGAZINE];
    TickType_t now = xTaskGetTickCount();
    uint16_t angle;

    if (!moving) {
        if (magazine_cmd == MAGAZINE_CMD_MOVE) {
            hw->dynamixel_ax->SetMovingSpeed(d->usart, d->id, MAGAZINE_SPEED);
            hw->dynamixel_ax->SetAngle(d->usart, d->id, magazine_target);
            hw->dynamixel_ax->TorqueEnable(d->usart, d->id);
            moving = 1;
            move_start = last_poll = now;
        }
        else if (magazine_cmd == MAGAZINE_CMD_RELEASE) {
            hw->dynamixel_ax->TorqueDisable(d->usart, d->id);
            FinishMagazine(1);
        }
        return;
    }

    if (now - last_poll < pdMS_TO_TICKS(MAGAZINE_POLL_MS)) return;
    last_poll = now;
    if (hw->dynamixel_ax->GetAngle(d->usart, d->id, &angle) != 0) {
        FinishMagazine(0);
        return;
    }
    int32_t diff = (int32_t)angle - (int32_t)magazine_target;
    if (diff >= -MAGAZINE_TOLERANCE && diff <= MAGAZINE_TOLERANCE) {
        FinishMagazine(1);  // torque stays on, the magazine holds the angle
    }
    else if (now - move_start >= pdMS_TO_TICKS(MAGAZINE_TIMEOUT_MS)) {
        FinishMagazine(0);
    }
}

static void Task(void *arg)
{
  const struct hw_instance_s* hw = GetHwInstance();
  (void)arg;

	while(1)
	{
    Impeller.Update();
    MagazineUpdate(hw);
    vTaskDelay(pdMS_TO_TICKS(GUN_TASK_PERIOD_MS));
	}
}

static TaskHandle_t GetTaskHandle(void)
{
    return task_handle;
}

static void CreateTask(UBaseType_t uxPriority)
{
    task_handle = xTaskCreateStatic(Task, "GunTask", TASK_STACK_SIZE,
                              NULL, uxPriority, stack_buffer, &task_buffer);
}


const struct os_task_base_s GunTask = { .CreateTask = CreateTask,
                                        .GetTaskHandle = GetTaskHandle};




/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
