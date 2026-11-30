/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         grail_gripper_task.c
  * @brief        Grail pick (PWM5) and shelf (PWM6) servo grippers,
  *               grail lift on Stepper 3.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "os_tasks.h"
#include "rc_servo.h"
#include "stepper.h"
#include "robot_gpio_defines.h"
#include "stm32f4xx_ll_gpio.h"

/* Set by the terminal commands, cleared by the task */
volatile uint8_t grail_pick_toggle = 0;
volatile uint8_t grail_shelf_toggle = 0;
volatile uint8_t grail_lift_cmd = 0;     // GRAIL_LIFT_UP or GRAIL_LIFT_DOWN
volatile uint8_t grail_lift_step = 0;    // mm
volatile uint8_t grail_lift_status = 0;  // 1 - reached the target, 0 - timeout or busy
volatile uint8_t grail_lift_ready = 0;   // set after driver initialization, no homing required
// No bottom switch is installed on the cup mechanism.
#if 0
volatile uint8_t grail_lift_homed = 0;   // 1 - the zero is at the bottom switch, 0 - the switch was not reached
#endif


#define TASK_STACK_SIZE             512

/* Direct RC servo outputs, disabled at startup, 50 Hz is configured in main.c.
   Pulse endpoints are retained from the previous PCA9685 configuration;
   calibrate them to the actual servos and mechanical travel. */
#define GRAIL_PICK_SERVO_CH         RC_SERVO_5
#define GRAIL_SHELF_SERVO_CH        RC_SERVO_6
#define GRAIL_SERVO_MIN_US          500
#define GRAIL_SERVO_MAX_US          2500
#define GRAIL_SERVO_ANGLE_RANGE     180
#define GRAIL_SERVO_START_ANGLE     90

#define GRAIL_PICK_CLOSED_ANGLE     0
#define GRAIL_PICK_OPEN_ANGLE       180
#define GRAIL_SHELF_CLOSED_ANGLE    0
#define GRAIL_SHELF_OPEN_ANGLE      180

/* Stepper 3 runs at 1/16 microstep and 1100 mA both ways (StepperMotor_3_Init): in full step its motor
   stalls and whines after the first turn. 25 full steps per mm, NOT CALIBRATED for the grail lift */
#define GRAIL_MM_TO_STEPS           (25 * 16)
#define GRAIL_STEPPER_EDGE_DIV      32
#define GRAIL_STEPPER_WORKING_DIV   8       // 19200 Hz / 8 = 2400 microsteps/s = 6 mm/s
#define GRAIL_STEPPER_RAMP_MS       300
#define GRAIL_LIFT_TIMEOUT_MS       10000   // ~60 mm, the terminal handler waits a bit longer
#if 0 /* Cup has no limit switch: startup homing is disabled. */
#define GRAIL_HOMING_MAX_MM         150     // homing gives up after this travel or the timeout
#define GRAIL_HOMING_TIMEOUT_MS     30000
#endif


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;


/* First command opens the selected gripper; the next closes it.
   This is commanded position only, there is no servo position feedback. */
static void ToggleServo(enum rc_servo_e channel, uint8_t closed_angle, uint8_t open_angle, uint8_t *angle)
{
    uint8_t new_angle = (*angle == open_angle) ? closed_angle : open_angle;
    RC_Servo.SetServoAngle(channel, GRAIL_SERVO_MIN_US, GRAIL_SERVO_MAX_US,
                           GRAIL_SERVO_ANGLE_RANGE, new_angle);
    RC_Servo.Enable(channel); /* Explicit command only; main leaves PWM5/6 off. */
    *angle = new_angle;
}

#if 0 /* No cup limit switch is installed. Keep the old logic for reference. */
/* Normally closed switch to GND: released keeps the input low, pressed opens it and the pull-up
   sets it high. A broken wire also reads as pressed, so the lift does not drive down into the end */
static uint8_t BottomSwitchPressed(void)
{
    return LL_GPIO_IsInputPinSet(GRAIL_BOTTOM_SWITCH_GPIO_PORT, GRAIL_BOTTOM_SWITCH_GPIO8_PD0);
}

/* The zero is where the bottom switch is pressed, it is set again every time the switch is pressed.
   Once calibrated (grail_lift_homed), the lift never goes below the zero. */
static void SetBottomZero(void)
{
    Stepper.SetZeroPosisition(STEPPER_MOTOR_3);
    grail_lift_homed = 1;
}

#endif

/* The driver is disabled after the move, as on the gripper vertical.
   Moves relative to the current position in either direction, including below the startup zero.
   Returns 1 if the commanded step count was reached; 0 on timeout. */
static uint8_t MoveLift(uint8_t direction, uint8_t step_mm)
{
    int32_t step = (int32_t)step_mm * GRAIL_MM_TO_STEPS;
    int32_t target_position = Stepper.GetPresentPosisition(STEPPER_MOTOR_3) + ((direction == GRAIL_LIFT_UP) ? step : -step);
    TickType_t start_time;
    uint8_t reached;

#if 0 /* No bottom switch or lower software limit on this mechanism. */
    uint8_t moving_down = (direction == GRAIL_LIFT_DOWN);
    if (moving_down && BottomSwitchPressed()) {
        SetBottomZero();
        return 1;
    }
    if (moving_down && grail_lift_homed && target_position < 0) {
        target_position = 0;
    }
#endif
    if (target_position == Stepper.GetPresentPosisition(STEPPER_MOTOR_3)) {
        return 1;
    }

    // Every L6474 reset latches UVLO: without GetStatus the ENABLE command is ignored
    L6474H.GetStatus(STEPPER_MOTOR_3);
    Stepper.Enable(STEPPER_MOTOR_3);
    vTaskDelay(10);
    Stepper.StepToPosisition(STEPPER_MOTOR_3, target_position, GRAIL_STEPPER_EDGE_DIV,
                             GRAIL_STEPPER_WORKING_DIV, GRAIL_STEPPER_RAMP_MS);

    start_time = xTaskGetTickCount();
    while (Stepper.GetPresentPosisition(STEPPER_MOTOR_3) != target_position &&
           xTaskGetTickCount() - start_time < pdMS_TO_TICKS(GRAIL_LIFT_TIMEOUT_MS)) {
        vTaskDelay(1);
    }
    reached = (Stepper.GetPresentPosisition(STEPPER_MOTOR_3) == target_position);

    Stepper.StopMotor(STEPPER_MOTOR_3);
#if 0 /* No limit-switch zero correction. */
    if (moving_down && BottomSwitchPressed()) {
        SetBottomZero();
        reached = 1;
    }
#endif
    Stepper.Disable(STEPPER_MOTOR_3);
    return reached;
}

#if 0 /* Startup homing disabled: no switch, no automatic startup movement. */
/* Startup calibration: down until the bottom switch closes, the zero is set there.
   Without the switch the lift stops after GRAIL_HOMING_MAX_MM or the timeout and stays not calibrated. */
static uint8_t HomeLift(void)
{
    int32_t target_position = -(int32_t)GRAIL_HOMING_MAX_MM * GRAIL_MM_TO_STEPS;
    TickType_t start_time;

    if (!BottomSwitchPressed()) {
        L6474H.GetStatus(STEPPER_MOTOR_3);
        Stepper.Enable(STEPPER_MOTOR_3);
        vTaskDelay(10);
        Stepper.StepToPosisition(STEPPER_MOTOR_3, target_position, GRAIL_STEPPER_EDGE_DIV,
                                 GRAIL_STEPPER_WORKING_DIV, GRAIL_STEPPER_RAMP_MS);

        start_time = xTaskGetTickCount();
        while (!BottomSwitchPressed() &&
               Stepper.GetPresentPosisition(STEPPER_MOTOR_3) != target_position &&
               xTaskGetTickCount() - start_time < pdMS_TO_TICKS(GRAIL_HOMING_TIMEOUT_MS)) {
            vTaskDelay(1);
        }
        Stepper.StopMotor(STEPPER_MOTOR_3);
        Stepper.Disable(STEPPER_MOTOR_3);
    }
    if (BottomSwitchPressed()) {
        SetBottomZero();
    }
    return grail_lift_homed;
}

#endif

static void Task(void *arg)
{
    uint8_t pick_angle = GRAIL_SERVO_START_ANGLE;
    uint8_t shelf_angle = GRAIL_SERVO_START_ANGLE;

    vTaskDelay(50);
    Stepper.Init(STEPPER_MOTOR_3);
    L6474H.GetStatus(STEPPER_MOTOR_3);
    Stepper.SetZeroPosisition(STEPPER_MOTOR_3);
    Stepper.Disable(STEPPER_MOTOR_3);

#if 0 /* Do not wait for a homing move. */
    // Stepper 4 does not move at startup, the lock only keeps the rule
    while (!Stepper.TryLock(STEPPER_MOTOR_3)) {
        vTaskDelay(10);
    }
    HomeLift();
    Stepper.Unlock(STEPPER_MOTOR_3);
#endif
    grail_lift_ready = 1;

    while(1)
    {
        vTaskDelay(10);

#if 0 /* Do not read an unconnected input or reset the current position. */
        // The lift can slip onto the switch while the driver is off: keep the zero at the switch
        if (!grail_lift_cmd && BottomSwitchPressed()) {
            SetBottomZero();
        }

#endif

        if (grail_lift_cmd) {
            // Busy while the gripper vertical (Stepper 4) is moving
            grail_lift_status = 0;
            if (Stepper.TryLock(STEPPER_MOTOR_3)) {
                grail_lift_status = MoveLift(grail_lift_cmd, grail_lift_step);
                Stepper.Unlock(STEPPER_MOTOR_3);
            }
            grail_lift_cmd = 0;
        }

        if (grail_pick_toggle) {
            grail_pick_toggle = 0;
            ToggleServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_CLOSED_ANGLE, GRAIL_PICK_OPEN_ANGLE, &pick_angle);
        }

        if (grail_shelf_toggle) {
            grail_shelf_toggle = 0;
            ToggleServo(GRAIL_SHELF_SERVO_CH, GRAIL_SHELF_CLOSED_ANGLE, GRAIL_SHELF_OPEN_ANGLE, &shelf_angle);
        }
    }
}

static TaskHandle_t GetTaskHandle(void)
{
    return task_handle;
}

static void CreateTask(UBaseType_t uxPriority)
{
    task_handle = xTaskCreateStatic(Task, "GrailGripperTask", TASK_STACK_SIZE,
                              NULL, uxPriority, stack_buffer, &task_buffer);
}


const struct os_task_base_s GrailGripperTask = { .CreateTask = CreateTask,
                                          .GetTaskHandle = GetTaskHandle};




/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
