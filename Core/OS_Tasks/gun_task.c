/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         gun_task.c
  * @brief        Gun: impeller PWM (applied every 10 ms) and the ball magazine
  *               (RC servo on PWM4, 0..180 deg, no position feedback).
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "os_tasks.h"
#include "impeller.h"
#include "rc_servo.h"

/* Set by the terminal commands, magazine_cmd is cleared by the task when done */
volatile uint8_t magazine_cmd = MAGAZINE_CMD_NONE;
volatile uint8_t magazine_cmd_status = 0;   // 1 - done, 0 - busy firing
volatile uint16_t magazine_target;          // deg, 0..MAGAZINE_MAX_ANGLE
volatile uint8_t gun_fire_request = 0;      // BOARD_GUN_FIRE, cleared by the task
volatile uint16_t magazine_angle = GUN_MAGAZINE_CLOSED_ANGLE;  // the last angle sent: no position feedback


#define TASK_STACK_SIZE             512
#define GUN_TASK_PERIOD_MS          10

/* No servo pulses until a command moves it: main.c keeps PWM4 at 0 after reset.
   TODO: the pulse range is not calibrated */
#define MAGAZINE_SERVO_CH           RC_SERVO_4      // PWM4, PD12
#define MAGAZINE_SERVO_MIN_US       500
#define MAGAZINE_SERVO_MAX_US       8000
#define MAGAZINE_MOVE_MS            500     // no position feedback: the time for a full move

/* BOARD_GUN_FIRE. TODO: duty and the dump time are not set yet; the angles are in os_tasks.h */
#define GUN_IMPELLER_DUTY_PCT       75      // impeller duty while firing
#define GUN_SPIN_UP_MS              8000    // impeller spin-up before the magazine opens
#define GUN_DUMP_MS                 2000    // the magazine stays open while the balls fall out


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;

static uint8_t moving;
static TickType_t move_start;

static enum { GUN_IDLE, GUN_SPIN_UP, GUN_DUMPING } gun_state = GUN_IDLE;
static TickType_t gun_state_start;


static void SetMagazine(uint16_t angle)
{
    RC_Servo.SetServoAngle(MAGAZINE_SERVO_CH, MAGAZINE_SERVO_MIN_US, MAGAZINE_SERVO_MAX_US, MAGAZINE_MAX_ANGLE, angle);
    RC_Servo.Enable(MAGAZINE_SERVO_CH);
    magazine_angle = angle;
}

static void FinishMagazine(uint8_t status)
{
    moving = 0;
    magazine_cmd_status = status;
    magazine_cmd = MAGAZINE_CMD_NONE;
}

/* Never blocks for the whole move, so the impeller keeps its 10 ms period */
static void MagazineUpdate(void)
{
    TickType_t now = xTaskGetTickCount();

    if (!moving) {
        if (gun_state != GUN_IDLE && magazine_cmd != MAGAZINE_CMD_NONE) {
            FinishMagazine(0);  // the magazine is busy firing
        }
        else if (magazine_cmd == MAGAZINE_CMD_MOVE) {
            SetMagazine(magazine_target);
            moving = 1;
            move_start = now;
        }
        else if (magazine_cmd == MAGAZINE_CMD_RELEASE) {
            RC_Servo.Disable(MAGAZINE_SERVO_CH);    // no pulses: the servo does not hold
            FinishMagazine(1);
        }
        return;
    }
    if (now - move_start >= pdMS_TO_TICKS(MAGAZINE_MOVE_MS))
        FinishMagazine(1);      // the servo holds the angle
}

/* Gun: impeller on, spin-up pause, then the magazine opens, the balls fall out and it closes again.
   The impeller stays on until the match timer, BOARD_EMERGENCY_STOP or IMPELLER_OFF */
static void GunUpdate(void)
{
    TickType_t now = xTaskGetTickCount();

    if (gun_fire_request) {
        gun_fire_request = 0;
        if (gun_state == GUN_IDLE) {
            if (moving)
                FinishMagazine(0);  // firing takes over a positioning move
            Impeller.SetDuty(GUN_IMPELLER_DUTY_PCT);
            Impeller.TurnOn();      // applied by Impeller.Update() on the next cycle
            gun_state_start = now;
            gun_state = GUN_SPIN_UP;
        }
        return;
    }
    if (gun_state == GUN_IDLE)
        return;

    if (Impeller.GetState() != IMPELLER_ON) {
        gun_state = GUN_IDLE;   // stopped: the magazine is not moved (an emergency stop turned its pulses off)
        return;
    }
    if (gun_state == GUN_SPIN_UP && now - gun_state_start >= pdMS_TO_TICKS(GUN_SPIN_UP_MS)) {
        SetMagazine(GUN_MAGAZINE_OPEN_ANGLE);       // open: the balls fall out
        gun_state_start = now;
        gun_state = GUN_DUMPING;
    }
    else if (gun_state == GUN_DUMPING && now - gun_state_start >= pdMS_TO_TICKS(GUN_DUMP_MS)) {
        SetMagazine(GUN_MAGAZINE_CLOSED_ANGLE);     // back to the start position
        gun_state = GUN_IDLE;
    }
}

static void Task(void *arg)
{
  (void)arg;

	while(1)
	{
    Impeller.Update();
    MagazineUpdate();
    GunUpdate();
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
