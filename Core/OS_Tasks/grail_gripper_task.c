/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         grail_gripper_task.c
  * @brief        Grail gripper: pick servo (PWM5), table servo (PWM6) that turns under the grail,
  *               servo lift (PWM7) and stepper lift (Stepper 2) of the whole gripper.
  *               Both lifts are homed up to their upper limit switches at startup.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "os_tasks.h"
#include "rc_servo.h"
#include "stepper.h"
#include "robot_gpio_defines.h"
#include "stm32f4xx_ll_gpio.h"

#if !defined(GRAIL_SWITCHES_ENABLED)
#error "GRAIL_SWITCHES_ENABLED is not defined (robot_gpio_defines.h)"
#endif

/* Set by the terminal commands, cleared by the task */
volatile uint8_t grail_pick_toggle = 0;
volatile uint8_t grail_shelf_toggle = 0;
volatile uint8_t grail_lift_cmd = 0;     // GRAIL_LIFT_UP or GRAIL_LIFT_DOWN
volatile uint8_t grail_lift_step = 0;    // mm
volatile uint8_t grail_lift_status = 0;  // 1 - reached the target, 0 - timeout or busy
volatile uint8_t grail_lift_ready = 0;   // set after the startup homing, whatever its result
volatile uint8_t grail_lift_homed = 0;   // 1 - the zero is at the upper switch, 0 - the switch was not reached
volatile uint8_t grail_cmd = GRAIL_CMD_NONE;
volatile uint8_t grail_cmd_status = 0;   // 1 - done, 0 - a step failed, not homed or busy
static uint8_t servo_lift_homed;         // 1 - servo_lift_top_angle is where the servo lift switch closed


#define TASK_STACK_SIZE             512

/* Direct RC servo outputs, 50 Hz is configured in main.c. Pulse endpoints are retained from the previous
   PCA9685 configuration. TODO: the angles are not calibrated to the actual servos and mechanical travel */
#define GRAIL_PICK_SERVO_CH         RC_SERVO_5      // PWM5: grabs the grail
#define GRAIL_TABLE_SERVO_CH        RC_SERVO_6      // PWM6: the table that turns under the grail
#define GRAIL_SERVO_LIFT_CH         RC_SERVO_7      // PWM7: the extra lift to the needed height
#define GRAIL_SERVO_MIN_US          500
#define GRAIL_SERVO_MAX_US          2500
#define GRAIL_SERVO_ANGLE_RANGE     180
#define GRAIL_SERVO_START_ANGLE     90
#define GRAIL_SERVO_MOVE_MS         500     // no position feedback: the time for a full move

#define GRAIL_PICK_CLOSED_ANGLE     0
#define GRAIL_PICK_OPEN_ANGLE       180
#define GRAIL_TABLE_AWAY_ANGLE      0       // out of the way of the lifts
#define GRAIL_TABLE_UNDER_ANGLE     180     // under the grail

/* Servo lift: up is a bigger angle. Homing goes slowly up from the bottom until its switch closes */
#define SERVO_LIFT_BOTTOM_ANGLE     0
#define SERVO_LIFT_MAX_ANGLE        180     // gives up here without the switch
#define SERVO_LIFT_STEP_DEG         1       // the slow move up: 1 deg every SERVO_LIFT_STEP_MS
#define SERVO_LIFT_STEP_MS          20      // 180 deg take 3.6 s
#define SERVO_LIFT_TOP_ANGLE        180     // the top without the switch (GRAIL_SWITCHES_ENABLED 0)

/* Stepper 2 runs at 1/16 microstep and 1100 mA both ways (StepperMotor_2_Init): in full step its motor
   stalls and whines after the first turn. 25 full steps per mm, NOT CALIBRATED for the grail lift */
#define GRAIL_MM_TO_STEPS           (25 * 16)
#define GRAIL_STEPPER_EDGE_DIV      32
#define GRAIL_STEPPER_WORKING_DIV   6       // 19200 Hz / 6 = 3200 microsteps/s = 8 mm/s
#define GRAIL_LIFT_SPEED_MM_S       8
#define GRAIL_STEPPER_RAMP_MS       300
#define GRAIL_LIFT_TIMEOUT_MS       10000   // ~60 mm, the terminal handler waits a bit longer

/* Startup homing up to the upper limit switch (as the box gripper height in box_gripper_task.c) */
#define GRAIL_HOMING_MAX_MM         150     // gives up after this travel up without the switch
#define GRAIL_HOMING_CLEAR_MM       5       // moves down first if the switch is already pressed
#define GRAIL_HOMING_TIMEOUT_MS     20000   // 150 mm at 8 mm/s takes ~19 s
#define GRAIL_HOMING_LOCK_WAIT_MS   40000   // the box gripper homes Stepper 1 at startup too
/* Travel limit: Stepper 2 never goes above the upper switch (position 0) or more than this below it.
   Without homing the power-on position is taken for the switch. TODO: not measured */
#define GRAIL_LIFT_TRAVEL_MM        120

/* BOARD_GRAIL_GRIPPER_PLACE_GRAIL: stepper lift heights, mm below the upper switch. TODO: not measured */
#define PLACE_BOTTOM_MM             100     // step 2: the pick down to the grail
#define PLACE_CARRY_MM              60      // step 4: the grail lifted clear of the table
#define PLACE_DROP_MM               10      // step 7: from the top down onto the table
#define PLACE_RAISE_TIMEOUT_MS      15000   // step 6: both lifts up to the switches


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;


static uint8_t pick_angle = GRAIL_SERVO_START_ANGLE;
static uint8_t table_angle = GRAIL_SERVO_START_ANGLE;
static uint8_t servo_lift_angle = SERVO_LIFT_BOTTOM_ANGLE;
static uint8_t servo_lift_top_angle = SERVO_LIFT_MAX_ANGLE;


/* Commanded position only, there is no servo position feedback */
static void SetServo(enum rc_servo_e channel, uint8_t angle)
{
    RC_Servo.SetServoAngle(channel, GRAIL_SERVO_MIN_US, GRAIL_SERVO_MAX_US, GRAIL_SERVO_ANGLE_RANGE, angle);
    RC_Servo.Enable(channel);
}

/* First command opens the selected gripper; the next closes it */
static void ToggleServo(enum rc_servo_e channel, uint8_t closed_angle, uint8_t open_angle, uint8_t *angle)
{
    uint8_t new_angle = (*angle == open_angle) ? closed_angle : open_angle;
    SetServo(channel, new_angle);
    *angle = new_angle;
}

/* Pick or table to an angle, then the time to get there */
static void MoveServo(enum rc_servo_e channel, uint8_t angle, uint8_t *present)
{
    SetServo(channel, angle);
    *present = angle;
    vTaskDelay(pdMS_TO_TICKS(GRAIL_SERVO_MOVE_MS));
}

static uint8_t ServoLiftSwitchPressed(void)
{
    return GRAIL_SWITCHES_ENABLED && GrailServoLiftSwitchPressed();
}

/* Servo lift travel limit: SERVO_LIFT_BOTTOM_ANGLE .. the angle of its switch (before homing - SERVO_LIFT_MAX_ANGLE) */
static uint8_t ServoLiftMaxAngle(void)
{
    return servo_lift_homed ? servo_lift_top_angle : SERVO_LIFT_MAX_ANGLE;
}

static void SetServoLift(int32_t angle)
{
    if (angle < SERVO_LIFT_BOTTOM_ANGLE) angle = SERVO_LIFT_BOTTOM_ANGLE;
    if (angle > ServoLiftMaxAngle()) angle = ServoLiftMaxAngle();
    SetServo(GRAIL_SERVO_LIFT_CH, (uint8_t)angle);
    servo_lift_angle = (uint8_t)angle;
}

/* Servo lift startup calibration: to the bottom, then slowly up until its switch closes; that angle is the top.
   A switch pressed at the bottom is stuck or a wrong input: not homed */
static uint8_t HomeServoLift(void)
{
    servo_lift_homed = 0;
    if (!GRAIL_SWITCHES_ENABLED)
        return 0;   // no switch: never drive towards one
    SetServoLift(SERVO_LIFT_BOTTOM_ANGLE);
    vTaskDelay(pdMS_TO_TICKS(GRAIL_SERVO_MOVE_MS));
    if (ServoLiftSwitchPressed())
        return 0;
    while (!ServoLiftSwitchPressed()) {
        if (servo_lift_angle >= SERVO_LIFT_MAX_ANGLE)
            return 0;
        SetServoLift(servo_lift_angle + SERVO_LIFT_STEP_DEG);
        vTaskDelay(pdMS_TO_TICKS(SERVO_LIFT_STEP_MS));
    }
    servo_lift_top_angle = servo_lift_angle;
    servo_lift_homed = 1;
    return 1;
}

/* The inputs as they are, whatever GRAIL_SWITCHES_ENABLED is: for BOARD_GET_LIMIT_SWITCHES */
uint8_t GrailTopSwitchPressed(void)
{
    return (LL_GPIO_IsInputPinSet(GRAIL_TOP_SWITCH_GPIO_PORT, GRAIL_TOP_SWITCH_GPIO8_PD0) ? 1 : 0)
           == GRAIL_TOP_SWITCH_PRESSED;
}

uint8_t GrailServoLiftSwitchPressed(void)
{
    return (LL_GPIO_IsInputPinSet(GRAIL_SERVO_LIFT_SWITCH_GPIO_PORT, GRAIL_SERVO_LIFT_SWITCH_GPIO6_PC11) ? 1 : 0)
           == GRAIL_SERVO_LIFT_SWITCH_PRESSED;
}

uint8_t GrailServoLiftHomed(void)
{
    return servo_lift_homed;
}

/* The moves use the switches only when they are connected */
static uint8_t TopSwitchPressed(void)
{
    return GRAIL_SWITCHES_ENABLED && GrailTopSwitchPressed();
}

/* Stepper 2 to an absolute position, the driver is disabled after the move, as on the gripper vertical.
   Moving up stops at the upper switch. Returns 1 if the target (or the switch on the way up) was reached */
static uint8_t MoveLiftToRaw(int32_t target_position, uint32_t timeout_ms)
{
    uint8_t moving_up = (target_position > Stepper.GetPresentPosisition(STEPPER_MOTOR_2));
    TickType_t start_time;
    uint8_t reached;

    if (target_position == Stepper.GetPresentPosisition(STEPPER_MOTOR_2)) {
        return 1;
    }
    if (moving_up && TopSwitchPressed()) {
        return 0;
    }

    // Every L6474 reset latches UVLO: without GetStatus the ENABLE command is ignored
    L6474H.GetStatus(STEPPER_MOTOR_2);
    Stepper.Enable(STEPPER_MOTOR_2);
    vTaskDelay(10);
    Stepper.StepToPosisition(STEPPER_MOTOR_2, target_position, GRAIL_STEPPER_EDGE_DIV,
                             GRAIL_STEPPER_WORKING_DIV, GRAIL_STEPPER_RAMP_MS);

    start_time = xTaskGetTickCount();
    reached = 0;
    while (xTaskGetTickCount() - start_time < pdMS_TO_TICKS(timeout_ms)) {
        if (Stepper.GetPresentPosisition(STEPPER_MOTOR_2) == target_position) {
            reached = 1;
            break;
        }
        if (moving_up && TopSwitchPressed()) {
            reached = 2;    // the switch is the end of the travel
            break;
        }
        vTaskDelay(1);
    }

    Stepper.StopMotor(STEPPER_MOTOR_2);
    Stepper.Disable(STEPPER_MOTOR_2);
    return reached;
}

/* Every move of Stepper 2 except the homing search goes through here: the target is kept within
   [-GRAIL_LIFT_TRAVEL_MM, 0] from the upper switch */
static uint8_t MoveLiftTo(int32_t target_position, uint32_t timeout_ms)
{
    if (target_position > 0)
        target_position = 0;
    if (target_position < -GRAIL_LIFT_TRAVEL_MM * GRAIL_MM_TO_STEPS)
        target_position = -GRAIL_LIFT_TRAVEL_MM * GRAIL_MM_TO_STEPS;
    return MoveLiftToRaw(target_position, timeout_ms);
}

/* Stepper lift to a height in mm below the upper switch (homed: position 0 is the switch).
   The timeout follows the travel: 8 mm/s plus 2 s for the ramps */
static uint8_t MoveLiftBelowTop(uint16_t below_mm)
{
    int32_t target = -(int32_t)below_mm * GRAIL_MM_TO_STEPS;
    int32_t travel_mm = (Stepper.GetPresentPosisition(STEPPER_MOTOR_2) - target) / GRAIL_MM_TO_STEPS;

    if (travel_mm < 0)
        travel_mm = -travel_mm;
    return MoveLiftTo(target, (uint32_t)travel_mm * 1000 / GRAIL_LIFT_SPEED_MM_S + 2000) != 0;
}

/* Relative move by step_mm, within the travel limit */
static uint8_t MoveLift(uint8_t direction, uint8_t step_mm)
{
    int32_t step = (int32_t)step_mm * GRAIL_MM_TO_STEPS;
    int32_t target_position = Stepper.GetPresentPosisition(STEPPER_MOTOR_2) + ((direction == GRAIL_LIFT_UP) ? step : -step);

    return MoveLiftTo(target_position, GRAIL_LIFT_TIMEOUT_MS) != 0;
}

/* Startup calibration: up until the upper switch closes, position 0 is set there.
   Without the switch the lift stops after GRAIL_HOMING_MAX_MM or the timeout and stays not homed.
   Stepper 2 must be locked by the caller */
static uint8_t HomeLift(void)
{
    grail_lift_homed = 0;
    if (!GRAIL_SWITCHES_ENABLED)
        return 0;   // no switch: never drive towards one
    if (TopSwitchPressed()) {
        MoveLiftToRaw(Stepper.GetPresentPosisition(STEPPER_MOTOR_2) - GRAIL_HOMING_CLEAR_MM * GRAIL_MM_TO_STEPS,
                   GRAIL_LIFT_TIMEOUT_MS);
        if (TopSwitchPressed())
            return 0;   // stuck or a wrong input: never home on it
    }
    if (MoveLiftToRaw(Stepper.GetPresentPosisition(STEPPER_MOTOR_2) + GRAIL_HOMING_MAX_MM * GRAIL_MM_TO_STEPS,
                   GRAIL_HOMING_TIMEOUT_MS) != 2)
        return 0;
    Stepper.SetZeroPosisition(STEPPER_MOTOR_2);
    grail_lift_homed = 1;
    return 1;
}

/* Step 6 of PLACE_GRAIL: both lifts up at the same time, each until its upper switch.
   The stepper zero is set again at its switch. Returns 1 if both switches closed */
static uint8_t RaiseLiftsToSwitches(void)
{
    if (!GRAIL_SWITCHES_ENABLED) {
        // No switches: the tops are the power-on position of the stepper and SERVO_LIFT_TOP_ANGLE
        SetServoLift(servo_lift_top_angle);
        return MoveLiftTo(0, PLACE_RAISE_TIMEOUT_MS) != 0;
    }

    int32_t target = GRAIL_HOMING_CLEAR_MM * GRAIL_MM_TO_STEPS;     // above 0: the switch stops it before
    TickType_t start_time = xTaskGetTickCount();
    TickType_t servo_time = start_time;
    uint8_t stepper_done = TopSwitchPressed();
    uint8_t servo_done = ServoLiftSwitchPressed();
    uint8_t stepper_ok = stepper_done;

    if (!stepper_done) {
        L6474H.GetStatus(STEPPER_MOTOR_2);
        Stepper.Enable(STEPPER_MOTOR_2);
        vTaskDelay(10);
        Stepper.StepToPosisition(STEPPER_MOTOR_2, target, GRAIL_STEPPER_EDGE_DIV,
                                 GRAIL_STEPPER_WORKING_DIV, GRAIL_STEPPER_RAMP_MS);
    }
    while (!(stepper_done && servo_done) &&
           xTaskGetTickCount() - start_time < pdMS_TO_TICKS(PLACE_RAISE_TIMEOUT_MS)) {
        if (!stepper_done && (TopSwitchPressed() || Stepper.GetPresentPosisition(STEPPER_MOTOR_2) == target)) {
            stepper_ok = TopSwitchPressed();
            Stepper.StopMotor(STEPPER_MOTOR_2);
            stepper_done = 1;
        }
        if (!servo_done && xTaskGetTickCount() - servo_time >= pdMS_TO_TICKS(SERVO_LIFT_STEP_MS)) {
            servo_time = xTaskGetTickCount();
            if (ServoLiftSwitchPressed() || servo_lift_angle >= ServoLiftMaxAngle())
                servo_done = 1;
            else
                SetServoLift(servo_lift_angle + SERVO_LIFT_STEP_DEG);
        }
        vTaskDelay(1);
    }
    Stepper.StopMotor(STEPPER_MOTOR_2);
    Stepper.Disable(STEPPER_MOTOR_2);
    if (stepper_ok)
        Stepper.SetZeroPosisition(STEPPER_MOTOR_2);
    return stepper_ok && ServoLiftSwitchPressed();
}

/* BOARD_GRAIL_GRIPPER_PLACE_GRAIL: lift the grail to the maximum height and put it on the table.
   Needs both lifts homed; stops at the first failed step. Stepper 2 must be locked by the caller */
static uint8_t PlaceGrail(void)
{
    if (!grail_lift_homed || !servo_lift_homed)
        return 0;
    MoveServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_OPEN_ANGLE, &pick_angle);      // 1. pick open
    SetServoLift(SERVO_LIFT_BOTTOM_ANGLE);                                  // 2. both lifts down
    if (!MoveLiftBelowTop(PLACE_BOTTOM_MM))
        return 0;
    MoveServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_CLOSED_ANGLE, &pick_angle);    // 3. grab the grail
    if (!MoveLiftBelowTop(PLACE_CARRY_MM))                                  // 4. stepper lift up
        return 0;
    MoveServo(GRAIL_TABLE_SERVO_CH, GRAIL_TABLE_UNDER_ANGLE, &table_angle);  // 5. table under the grail
    if (!RaiseLiftsToSwitches())                                            // 6. both lifts to the top
        return 0;
    if (!MoveLiftBelowTop(PLACE_DROP_MM))                                   // 7. down onto the table,
        return 0;
    MoveServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_OPEN_ANGLE, &pick_angle);      //    release
    return MoveLiftTo(0, GRAIL_LIFT_TIMEOUT_MS) != 0;                       //    back up
}

static void Task(void *arg)
{
    TickType_t start_time;

    vTaskDelay(50);
    Stepper.Init(STEPPER_MOTOR_2);
    L6474H.GetStatus(STEPPER_MOTOR_2);
    Stepper.SetZeroPosisition(STEPPER_MOTOR_2);
    Stepper.Disable(STEPPER_MOTOR_2);

    // The table out of the way first, then both lifts up to their switches
    MoveServo(GRAIL_TABLE_SERVO_CH, GRAIL_TABLE_AWAY_ANGLE, &table_angle);
    if (GRAIL_SWITCHES_ENABLED) {
        HomeServoLift();

        // The box gripper homes Stepper 1 at startup too: the two never move at the same time
        start_time = xTaskGetTickCount();
        while (!Stepper.TryLock(STEPPER_MOTOR_2) &&
               xTaskGetTickCount() - start_time < pdMS_TO_TICKS(GRAIL_HOMING_LOCK_WAIT_MS)) {
            vTaskDelay(10);
        }
        if (Stepper.TryLock(STEPPER_MOTOR_2)) {
            HomeLift();
            Stepper.Unlock(STEPPER_MOTOR_2);
        }
    } else {
        // No switches: both lifts are assumed at their tops at power-on, PLACE_GRAIL works from there
        servo_lift_top_angle = SERVO_LIFT_TOP_ANGLE;
        servo_lift_homed = 1;
        SetServoLift(servo_lift_top_angle);
        grail_lift_homed = 1;
    }
    grail_lift_ready = 1;

    while(1)
    {
        vTaskDelay(10);

        if (grail_cmd != GRAIL_CMD_NONE) {
            // Busy while the gripper vertical (Stepper 1) is moving
            grail_cmd_status = 0;
            if (grail_cmd == GRAIL_CMD_PLACE && Stepper.TryLock(STEPPER_MOTOR_2)) {
                grail_cmd_status = PlaceGrail();
                Stepper.Unlock(STEPPER_MOTOR_2);
            }
            grail_cmd = GRAIL_CMD_NONE;
        }

        if (grail_lift_cmd) {
            // Busy while the gripper vertical (Stepper 1) is moving
            grail_lift_status = 0;
            if (Stepper.TryLock(STEPPER_MOTOR_2)) {
                grail_lift_status = MoveLift(grail_lift_cmd, grail_lift_step);
                Stepper.Unlock(STEPPER_MOTOR_2);
            }
            grail_lift_cmd = 0;
        }

        if (grail_pick_toggle) {
            grail_pick_toggle = 0;
            ToggleServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_CLOSED_ANGLE, GRAIL_PICK_OPEN_ANGLE, &pick_angle);
        }

        if (grail_shelf_toggle) {
            grail_shelf_toggle = 0;
            ToggleServo(GRAIL_TABLE_SERVO_CH, GRAIL_TABLE_AWAY_ANGLE, GRAIL_TABLE_UNDER_ANGLE, &table_angle);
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
