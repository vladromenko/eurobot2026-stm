/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         grail_gripper_task.c
  * @brief        Grail gripper: pick servo, table servo that turns under the grail, servo lift
  *               (PWM5 / PWM6 / PWM7 or PCA9685 channels, GRAIL_SERVOS_ON_PCA9685)
  *               and stepper lift (Stepper 2) of the whole gripper.
  *               Both lifts are homed up to their upper limit switches at startup.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "os_tasks.h"
#include "rc_servo.h"
#include "pca9685.h"
#include "stepper.h"
#include "robot_gpio_defines.h"
#include "stm32f4xx_ll_gpio.h"

#if !defined(GRAIL_TOP_SWITCH_ENABLED) || !defined(GRAIL_SERVO_LIFT_SWITCH_ENABLED)
#error "GRAIL_TOP_SWITCH_ENABLED / GRAIL_SERVO_LIFT_SWITCH_ENABLED are not defined (robot_gpio_defines.h)"
#endif

/* Set by the terminal commands, cleared by the task */
extern volatile int PCA9685_InitStatus;  // main.c
volatile uint8_t grail_pick_toggle = 0;
volatile uint8_t grail_shelf_toggle = 0;
volatile uint8_t grail_lift_cmd = 0;     // GRAIL_LIFT_UP or GRAIL_LIFT_DOWN
volatile uint8_t grail_lift_step = 0;    // mm
volatile uint8_t grail_lift_status = 0;  // 1 - reached the target, 0 - timeout or busy
volatile uint8_t grail_lift_ready = 0;   // set after the startup homing, whatever its result
volatile uint8_t grail_lift_homed = 0;   // 1 - the zero is at the upper switch, 0 - the switch was not reached
volatile uint8_t grail_cmd = GRAIL_CMD_NONE;
volatile uint8_t grail_cmd_status = 0;
volatile uint8_t grail_place_step = 0;  // PLACE_GRAIL: the last step started (1..6), 0 - not homed, 0xFF - Stepper 2 busy
volatile uint8_t grail_servo_index;      // GRAIL_CMD_SERVO: GRAIL_SERVO_PICK / TABLE / LIFT
volatile uint8_t grail_servo_target;     // GRAIL_CMD_SERVO: deg, 0..255   // 1 - done, 0 - a step failed, not homed or busy
static uint8_t servo_lift_homed;         // 1 - servo_lift_top_angle is where the servo lift switch closed


#define TASK_STACK_SIZE             512

/* The servos are on the board outputs (50 Hz is configured in main.c) or on the PCA9685 expansion board,
   GRAIL_SERVOS_ON_PCA9685 in robot_gpio_defines.h. TODO: the angles are not calibrated to the actual servos */
#if GRAIL_SERVOS_ON_PCA9685
typedef enum pca9685_channel_e grail_servo_t;
#define GRAIL_PICK_SERVO_CH         PCA9685_CH13     // grabs the grail
#define GRAIL_TABLE_SERVO_CH        PCA9685_CH14     // the table that turns under the grail
#define GRAIL_SERVO_LIFT_CH         PCA9685_CH15     // the extra lift to the needed height
#else
typedef enum rc_servo_e grail_servo_t;
#define GRAIL_PICK_SERVO_CH         RC_SERVO_5      // PWM5: grabs the grail
#define GRAIL_TABLE_SERVO_CH        RC_SERVO_6      // PWM6: the table that turns under the grail
#define GRAIL_SERVO_LIFT_CH         RC_SERVO_7      // PWM7: the extra lift to the needed height
#endif
#define GRAIL_PCA9685_FREQ_HZ       50.0f
#define GRAIL_SERVO_MIN_US          500
#define GRAIL_SERVO_MAX_US          2500
#define GRAIL_SERVO_ANGLE_RANGE     180
#define GRAIL_SERVO_START_ANGLE     90
#define GRAIL_SERVO_MOVE_MS         500     // no position feedback: the time for a full move

#define GRAIL_PICK_CLOSED_ANGLE     152     // calibrated (./calibrate_grail.sh)
#define GRAIL_PICK_OPEN_ANGLE       195     // past 180 deg: the pulse is ~2670 us
#define GRAIL_TABLE_AWAY_ANGLE      40      // lowered: out of the way of the lifts. Calibrated
#define GRAIL_TABLE_UNDER_ANGLE     196     // raised: under the grail. Calibrated, past 180 deg

/* Servo lift: up is a bigger angle. Homing goes slowly up from the bottom until its switch closes */
#define SERVO_LIFT_BOTTOM_ANGLE     0       // calibrated
#define SERVO_LIFT_MAX_ANGLE        196     // the calibrated top end: never above it, homing gives up here without the switch
#define SERVO_LIFT_STEP_DEG         1       // the slow move up: 1 deg every SERVO_LIFT_STEP_MS
#define SERVO_LIFT_STEP_MS          20      // 196 deg take ~3.9 s
#define SERVO_LIFT_TOP_ANGLE        196     // the top without the switch (GRAIL_SERVO_LIFT_SWITCH_ENABLED 0), calibrated

/* Stepper 2 runs at 1/16 microstep and 1100 mA both ways (StepperMotor_2_Init): in full step its motor
   stalls and whines after the first turn. 25 full steps per mm, NOT CALIBRATED for the grail lift */
#define GRAIL_MM_TO_STEPS           (25 * 16)
#define GRAIL_STEPPER_EDGE_DIV      32
#define GRAIL_STEPPER_WORKING_DIV   1       // 19200 Hz / 1 = 19200 microsteps/s = 48 mm/s: the fastest at 1/16 microstep
#define GRAIL_LIFT_SPEED_MM_S       48      // the box gripper height (full step) runs at ~77 mm/s
#define GRAIL_STEPPER_RAMP_MS       300
#define GRAIL_LIFT_TIMEOUT_MS       10000   // ~60 mm, the terminal handler waits a bit longer

/* Stepper lift heights, mm above the floor, measured on the robot: the top is at the upper switch */
#define GRAIL_LIFT_TOP_MM           310
#define GRAIL_LIFT_BOTTOM_MM        155
#define GRAIL_LIFT_MIDDLE_MM        ((GRAIL_LIFT_TOP_MM + GRAIL_LIFT_BOTTOM_MM) / 2)   // after the startup homing
#define GRAIL_LIFT_TRAVEL_MM        (GRAIL_LIFT_TOP_MM - GRAIL_LIFT_BOTTOM_MM)

/* Startup homing up to the upper limit switch (as the box gripper height in box_gripper_task.c) */
#define GRAIL_HOMING_MAX_MM         (GRAIL_LIFT_TRAVEL_MM + 10)    // gives up after this travel up without the switch
#define GRAIL_HOMING_CLEAR_MM       5       // moves down first if the switch is already pressed
#define GRAIL_HOMING_TIMEOUT_MS     (GRAIL_HOMING_MAX_MM * 1000 / GRAIL_LIFT_SPEED_MM_S + 2000)
#define GRAIL_HOMING_LOCK_WAIT_MS   40000   // the box gripper homes Stepper 1 at startup too
/* 1 - no homing: the power-on height is taken for the middle (GRAIL_LIFT_MIDDLE_MM);
   0 - homed by the upper switch (GRAIL_TOP_SWITCH_ENABLED, without it the power-on height is the top), then the middle.
   Stepper 2 position 0 is the top, or the middle with GRAIL_LIFT_FROM_START */
#ifndef GRAIL_LIFT_FROM_START
#define GRAIL_LIFT_FROM_START       0
#endif
#if GRAIL_LIFT_FROM_START
#define LIFT_TOP_POSITION           ((GRAIL_LIFT_TOP_MM - GRAIL_LIFT_MIDDLE_MM) * GRAIL_MM_TO_STEPS)
#else
#define LIFT_TOP_POSITION           0                                       // the upper switch
#endif
#define LIFT_BOTTOM_POSITION        (LIFT_TOP_POSITION - GRAIL_LIFT_TRAVEL_MM * GRAIL_MM_TO_STEPS)

/* BOARD_GRAIL_GRIPPER_PLACE_GRAIL: down to the bottom (GRAIL_LIFT_BOTTOM_MM), then the grail lifted by this */
#define PLACE_RAISE_MM              100     // step 5: mm up from the bottom, to 265 mm above the floor


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;


static uint8_t pick_angle = GRAIL_SERVO_START_ANGLE;
static uint8_t table_angle = GRAIL_SERVO_START_ANGLE;
static uint8_t servo_lift_angle = SERVO_LIFT_BOTTOM_ANGLE;
static uint8_t servo_lift_top_angle = SERVO_LIFT_MAX_ANGLE;
/* PLACE_GRAIL step 5: the table goes down when the stepper lift moving up passes this position (NO_TABLE_DOWN - never) */
#define NO_TABLE_DOWN               INT32_MAX
static int32_t table_down_position = NO_TABLE_DOWN;


/* The PCA9685 at 50 Hz with the grail pulse range, all its outputs off. 0 - ok, I2C_MASTER_ERROR_* otherwise.
   Also BOARD_PCA9685_SCAN: the expansion board may get its power after the STM32 has started */
int GrailPca9685Init(void)
{
#if GRAIL_SERVOS_ON_PCA9685
    vTaskSuspendAll();      // StopAllActuators() writes the PCA9685 from other tasks
    PCA9685_InitStatus = PCA9685.Init(GRAIL_PCA9685_ADDR, GRAIL_PCA9685_FREQ_HZ, GRAIL_SERVO_MIN_US,
                                      GRAIL_SERVO_MAX_US, GRAIL_SERVO_ANGLE_RANGE);
    xTaskResumeAll();
#endif
    return PCA9685_InitStatus;
}

/* Commanded position only, there is no servo position feedback */
static void SetServo(grail_servo_t channel, uint8_t angle)
{
#if GRAIL_SERVOS_ON_PCA9685
    if (PCA9685_InitStatus != 0 && GrailPca9685Init() != 0)
        return;             // still no answer from the expansion board
    /* The pulse straight from the angle: past GRAIL_SERVO_ANGLE_RANGE it keeps growing (PCA9685.SetServoAngle
       would stop at the range), the calibration may need that */
    uint32_t pulse_us = GRAIL_SERVO_MIN_US + (uint32_t)angle * (GRAIL_SERVO_MAX_US - GRAIL_SERVO_MIN_US)
                                             / GRAIL_SERVO_ANGLE_RANGE;
    uint16_t ticks = (uint16_t)((pulse_us * 4096U * (uint32_t)GRAIL_PCA9685_FREQ_HZ + 500000U) / 1000000U);
    vTaskSuspendAll();
    if (PCA9685.SetPWM(channel, 0, ticks) != 0)
        PCA9685_InitStatus = -1;    // initialized again before the next command
    xTaskResumeAll();
#else
    RC_Servo.SetServoAngle(channel, GRAIL_SERVO_MIN_US, GRAIL_SERVO_MAX_US, GRAIL_SERVO_ANGLE_RANGE, angle);
    RC_Servo.Enable(channel);
#endif
}

/* First command opens the selected gripper; the next closes it */
static void ToggleServo(grail_servo_t channel, uint8_t closed_angle, uint8_t open_angle, uint8_t *angle)
{
    uint8_t new_angle = (*angle == open_angle) ? closed_angle : open_angle;
    SetServo(channel, new_angle);
    *angle = new_angle;
}

/* Pick or table to an angle, then the time to get there */
static void MoveServo(grail_servo_t channel, uint8_t angle, uint8_t *present)
{
    SetServo(channel, angle);
    *present = angle;
    vTaskDelay(pdMS_TO_TICKS(GRAIL_SERVO_MOVE_MS));
}

/* GRAIL_CMD_SERVO, for the calibration: any grail servo to any angle, the servo lift without its limits */
static uint8_t SetGrailServo(uint8_t index, uint8_t angle)
{
    if (index == GRAIL_SERVO_PICK)
        MoveServo(GRAIL_PICK_SERVO_CH, angle, &pick_angle);
    else if (index == GRAIL_SERVO_TABLE)
        MoveServo(GRAIL_TABLE_SERVO_CH, angle, &table_angle);
    else if (index == GRAIL_SERVO_LIFT)
        MoveServo(GRAIL_SERVO_LIFT_CH, angle, &servo_lift_angle);
    else
        return 0;
    return 1;
}

void GrailServoAngles(uint8_t angles[GRAIL_SERVOS])
{
    angles[GRAIL_SERVO_PICK] = pick_angle;
    angles[GRAIL_SERVO_TABLE] = table_angle;
    angles[GRAIL_SERVO_LIFT] = servo_lift_angle;
}

static uint8_t ServoLiftSwitchPressed(void)
{
    return GRAIL_SERVO_LIFT_SWITCH_ENABLED && GrailServoLiftSwitchPressed();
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
    if (!GRAIL_SERVO_LIFT_SWITCH_ENABLED)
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

/* The inputs as they are, whatever the GRAIL_*_SWITCH_ENABLED flags are: for BOARD_GET_LIMIT_SWITCHES */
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
    return GRAIL_TOP_SWITCH_ENABLED && GrailTopSwitchPressed();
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
        if (moving_up && Stepper.GetPresentPosisition(STEPPER_MOTOR_2) >= table_down_position) {
            SetServo(GRAIL_TABLE_SERVO_CH, GRAIL_TABLE_AWAY_ANGLE);     // the lift keeps moving
            table_angle = GRAIL_TABLE_AWAY_ANGLE;
            table_down_position = NO_TABLE_DOWN;
        }
        vTaskDelay(1);
    }

    Stepper.StopMotor(STEPPER_MOTOR_2);
    Stepper.Disable(STEPPER_MOTOR_2);
    return reached;
}

/* Every move of Stepper 2 except the homing search goes through here: the target is kept within
   [LIFT_BOTTOM_POSITION, LIFT_TOP_POSITION] */
static uint8_t MoveLiftTo(int32_t target_position, uint32_t timeout_ms)
{
    if (target_position > LIFT_TOP_POSITION)
        target_position = LIFT_TOP_POSITION;
    if (target_position < LIFT_BOTTOM_POSITION)
        target_position = LIFT_BOTTOM_POSITION;
    return MoveLiftToRaw(target_position, timeout_ms);
}

/* Stepper lift to a height in mm above the floor, GRAIL_LIFT_BOTTOM_MM..GRAIL_LIFT_TOP_MM.
   The timeout follows the travel at GRAIL_LIFT_SPEED_MM_S plus 2 s for the ramps */
static int32_t HeightToPosition(int16_t height_mm)
{
    return LIFT_TOP_POSITION - (int32_t)(GRAIL_LIFT_TOP_MM - height_mm) * GRAIL_MM_TO_STEPS;
}

static uint8_t MoveLiftToHeight(int16_t height_mm)
{
    int32_t target = HeightToPosition(height_mm);
    int32_t travel_mm = (Stepper.GetPresentPosisition(STEPPER_MOTOR_2) - target) / GRAIL_MM_TO_STEPS;

    if (travel_mm < 0)
        travel_mm = -travel_mm;
    return MoveLiftTo(target, (uint32_t)travel_mm * 1000 / GRAIL_LIFT_SPEED_MM_S + 2000) != 0;
}

/* Relative move by mm (> 0 up), within the travel limit; the timeout follows the travel as in MoveLiftToHeight */
static uint8_t MoveLiftByMm(int16_t mm)
{
    uint32_t travel_mm = (uint32_t)(mm < 0 ? -mm : mm);

    return MoveLiftTo(Stepper.GetPresentPosisition(STEPPER_MOTOR_2) + (int32_t)mm * GRAIL_MM_TO_STEPS,
                      travel_mm * 1000 / GRAIL_LIFT_SPEED_MM_S + 2000) != 0;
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
    if (!GRAIL_TOP_SWITCH_ENABLED)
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

/* BOARD_GRAIL_GRIPPER_PLACE_GRAIL: grab the grail at the bottom and lift it by PLACE_RAISE_MM.
   Needs both lifts homed (or taken at their start positions); stops at the first failed step, the step started last
   is in grail_place_step. Stepper 2 must be locked by the caller */
static uint8_t PlaceGrail(void)
{
    uint8_t raised;

    grail_place_step = 0;
    if (!grail_lift_homed || !servo_lift_homed)
        return 0;
    grail_place_step = 1;
    MoveServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_OPEN_ANGLE, &pick_angle);      // 1. pick open
    grail_place_step = 2;
    MoveServo(GRAIL_TABLE_SERVO_CH, GRAIL_TABLE_UNDER_ANGLE, &table_angle);  // 2. table up
    grail_place_step = 3;
    SetServoLift(SERVO_LIFT_BOTTOM_ANGLE);                                  // 3. both lifts down
    if (!MoveLiftToHeight(GRAIL_LIFT_BOTTOM_MM))
        return 0;
    grail_place_step = 4;
    MoveServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_CLOSED_ANGLE, &pick_angle);    // 4. grab the grail
    grail_place_step = 5;
    SetServoLift(servo_lift_top_angle);                                     // 5. both lifts up,
    table_down_position = HeightToPosition(GRAIL_LIFT_MIDDLE_MM);           //    the table down at the middle
    raised = MoveLiftByMm(PLACE_RAISE_MM);
    table_down_position = NO_TABLE_DOWN;
    if (!raised)
        return 0;
    grail_place_step = 6;
    MoveServo(GRAIL_PICK_SERVO_CH, GRAIL_PICK_OPEN_ANGLE, &pick_angle);      // 6. let the grail go
    return 1;
}

static void Task(void *arg)
{
    TickType_t start_time;

    vTaskDelay(50);
    GrailPca9685Init();
    Stepper.Init(STEPPER_MOTOR_2);
    L6474H.GetStatus(STEPPER_MOTOR_2);
    Stepper.SetZeroPosisition(STEPPER_MOTOR_2);
    Stepper.Disable(STEPPER_MOTOR_2);

    // The table raised first, then both lifts up to their switches
    MoveServo(GRAIL_TABLE_SERVO_CH, GRAIL_TABLE_UNDER_ANGLE, &table_angle);
    if (GRAIL_SERVO_LIFT_SWITCH_ENABLED) {
        HomeServoLift();
    } else {
        // No switch: the servo lift is taken to its top angle, PLACE_GRAIL works from there
        servo_lift_top_angle = SERVO_LIFT_TOP_ANGLE;
        servo_lift_homed = 1;
        SetServoLift(servo_lift_top_angle);
    }
    if (GRAIL_LIFT_FROM_START) {
        grail_lift_homed = 1;   // no stepper homing: the power-on height is the middle
    } else {
        // The box gripper homes Stepper 1 at startup too: the two never move at the same time
        start_time = xTaskGetTickCount();
        while (!Stepper.TryLock(STEPPER_MOTOR_2) &&
               xTaskGetTickCount() - start_time < pdMS_TO_TICKS(GRAIL_HOMING_LOCK_WAIT_MS)) {
            vTaskDelay(10);
        }
        if (Stepper.TryLock(STEPPER_MOTOR_2)) {
            if (GRAIL_TOP_SWITCH_ENABLED)
                HomeLift();
            else
                grail_lift_homed = 1;   // no switch: the power-on height is taken for the top
            if (grail_lift_homed)
                MoveLiftToHeight(GRAIL_LIFT_MIDDLE_MM);     // then down to the middle of the travel
            Stepper.Unlock(STEPPER_MOTOR_2);
        }
    }
    grail_lift_ready = 1;

    while(1)
    {
        vTaskDelay(10);

        if (grail_cmd != GRAIL_CMD_NONE) {
            // Busy while the gripper vertical (Stepper 1) is moving
            grail_cmd_status = 0;
            if (grail_cmd == GRAIL_CMD_PLACE) {
                grail_place_step = 0xFF;    // the box gripper holds the shared stepper driver
                if (Stepper.TryLock(STEPPER_MOTOR_2)) {
                    grail_cmd_status = PlaceGrail();
                    Stepper.Unlock(STEPPER_MOTOR_2);
                }
            }
            else if (grail_cmd == GRAIL_CMD_SERVO)
                grail_cmd_status = SetGrailServo(grail_servo_index, grail_servo_target);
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
