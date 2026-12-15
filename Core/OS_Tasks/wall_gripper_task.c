/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         wall_gripper_task.c
  * @brief        Wall gripper on two RC servos: PWM1 and PWM2 (TIM4, 50 Hz).
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "os_tasks.h"
#include "rc_servo.h"

/* Set by the terminal commands, cleared by the task */
volatile uint8_t wall_gripper_cmd = WALL_GRIPPER_CMD_NONE;
volatile uint8_t wall_gripper_cmd_status = 0;   // 1 - done, 0 - a step failed or not implemented


#define TASK_STACK_SIZE             512

/* No servo pulses until a sequence moves them: main.c keeps PWM1/2 at 0 after reset.
   TODO: the pulse range and the angles are not calibrated, the servos are assumed mirrored */
#define WALL_SERVO_1_CH             RC_SERVO_1      // PWM1, PD15
#define WALL_SERVO_2_CH             RC_SERVO_2      // PWM2, PD14
#define WALL_SERVO_MIN_US           500
#define WALL_SERVO_MAX_US           2500
#define WALL_SERVO_ANGLE_RANGE      180
#define WALL_SERVO_1_OPEN_ANGLE     0
#define WALL_SERVO_1_CLOSED_ANGLE   90
#define WALL_SERVO_2_OPEN_ANGLE     180
#define WALL_SERVO_2_CLOSED_ANGLE   90
#define WALL_SERVO_MOVE_MS          500     // no position feedback: the time for a full move

/* BOARD_WALL_GRIPPER_GET_WALL: the approach to the boxes. TODO: the distance is not measured */
#define WALL_APPROACH_M             0.02f   // "a couple of centimetres" forward along the robot x axis
#define WALL_APPROACH_SPEED_MS      0.03f   // slow
#define WALL_APPROACH_TIMEOUT_MS    3000    // 0.02 m at 0.03 m/s takes ~0.7 s


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;


/* Both servos to their angles, then the time to get there */
static void SetServos(uint8_t angle_1, uint8_t angle_2)
{
    RC_Servo.SetServoAngle(WALL_SERVO_1_CH, WALL_SERVO_MIN_US, WALL_SERVO_MAX_US, WALL_SERVO_ANGLE_RANGE, angle_1);
    RC_Servo.SetServoAngle(WALL_SERVO_2_CH, WALL_SERVO_MIN_US, WALL_SERVO_MAX_US, WALL_SERVO_ANGLE_RANGE, angle_2);
    RC_Servo.Enable(WALL_SERVO_1_CH);
    RC_Servo.Enable(WALL_SERVO_2_CH);
    vTaskDelay(pdMS_TO_TICKS(WALL_SERVO_MOVE_MS));
}

/* BOARD_WALL_GRIPPER_GET_WALL. Stops at the first failed step: the servos stay open if the base did not get there */
static uint8_t GetWall(void)
{
    SetServos(WALL_SERVO_1_OPEN_ANGLE, WALL_SERVO_2_OPEN_ANGLE);              // 1. both servos open
    if (!DriveAlongX(WALL_APPROACH_M, WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                                           // 2. a couple of cm forward
    SetServos(WALL_SERVO_1_CLOSED_ANGLE, WALL_SERVO_2_CLOSED_ANGLE);          // 3. close: grab the boxes
    return 1;
}

/* BOARD_WALL_GRIPPER_PUT_WALL. TODO: the sequence is not described yet, nothing moves */
static uint8_t PutWall(void)
{
    return 0;
}

static void Task(void *arg)
{
    uint8_t cmd;

    (void)arg;
    vTaskDelay(50);

    while(1)
    {
        vTaskDelay(10);

        // Cleared only after a command is handled: a command set meanwhile is not lost
        cmd = wall_gripper_cmd;
        if (cmd == WALL_GRIPPER_CMD_NONE)
            continue;

        switch (cmd)
        {
          case WALL_GRIPPER_CMD_GET_WALL:
            wall_gripper_cmd_status = GetWall();
            break;
          case WALL_GRIPPER_CMD_PUT_WALL:
            wall_gripper_cmd_status = PutWall();
            break;
          default:
            wall_gripper_cmd_status = 0;
            break;
        }
        wall_gripper_cmd = WALL_GRIPPER_CMD_NONE;
    }
}

static TaskHandle_t GetTaskHandle(void)
{
    return task_handle;
}

static void CreateTask(UBaseType_t uxPriority)
{
    task_handle = xTaskCreateStatic(Task, "WallGripperTask", TASK_STACK_SIZE,
                              NULL, uxPriority, stack_buffer, &task_buffer);
}


const struct os_task_base_s WallGripperTask = { .CreateTask = CreateTask,
                                          .GetTaskHandle = GetTaskHandle};




/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
