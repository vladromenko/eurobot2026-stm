/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         box_gripper_task.c
  * @brief        Box gripper: height on Stepper 1 with the upper limit switch, cursor and rack
  *               Dynamixels, three pump / valve pairs; the box gripper sequences.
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

#include "os_tasks.h"

#include "dynamixel_ax.h" 
#include "bus_device.h"
#include "hw_instance.h"
#include "stepper.h"
#include "l6474_drvr.h"
#include "odometry.h"
#include "spi_gpo_defines.h"
#include "robot_gpio_defines.h"
#include "stm32f4xx_ll_gpio.h"

#if !defined(BOX_GRIPPER_TOP_SWITCH_ENABLED)
#error "BOX_GRIPPER_TOP_SWITCH_ENABLED is not defined (robot_gpio_defines.h)"
#endif
#if !defined(BOX_GRIPPER_SLIDE_SWITCH_ENABLED)
#error "BOX_GRIPPER_SLIDE_SWITCH_ENABLED is not defined (robot_gpio_defines.h)"
#endif

/* Set by the terminal commands, gripper_cmd is cleared by the task when done */
uint8_t gripper_state;                      // BOARD_TOGGLE_GRIPPER: 0 - close, 1 - cycle
volatile uint8_t gripper_cmd = GRIPPER_CMD_NONE;
volatile uint8_t gripper_cmd_status = 0;    // 1 - reached, 0 - timeout, bus error or the other stepper is moving
uint16_t gripper_height;                    // BOARD_GRIPPER_VERTICAL: mm above the floor
uint8_t cursor_pos;                         // 1 - horizontal, otherwise vertical
int32_t rack_distance_mm;                   // from the middle of the rack (before its homing - from PINION_START_ANGLE)

#define TASK_STACK_SIZE             512

/* Calibrated on lymunt-2026. Stepper 1 runs in full step (StepperMotor_1_Init) */
#define VERTICAL_MM_TO_STEPS        25
#define VERTICAL_NORMAL_CURRENT_MA  1100.0f
#define VERTICAL_DOWN_CURRENT_MA    320.0f
#define VERTICAL_EDGE_DIV           64
#define VERTICAL_WORKING_DIV        10
#define VERTICAL_RAMP_MS            200
#define VERTICAL_TIMEOUT_MS         6000    // the whole 240 mm rail takes ~3.5 s; the terminal handler waits longer
/* 0 - Stepper 1 does not move at all: every height move and the homing answer 0 at once,
   the start only rotates the gripper */
#ifndef BOX_GRIPPER_STEPPER_ENABLED
#define BOX_GRIPPER_STEPPER_ENABLED 1
#endif
/* Travel limit: Stepper 1 never goes above the upper switch (position 0) or more than the rail below it.
   Without the switch the power-on position is the top */
#define VERTICAL_TRAVEL_MM          (BOX_GRIPPER_TOP_MM - BOX_GRIPPER_DOWN_MM)

#define CURSOR_SPEED                200     // AX moving speed, 0.111 rpm per unit: 90 deg in ~0.7 s
#define CURSOR_HOR_ANGLE            43
#define CURSOR_VERT_ANGLE           133

#define PINION_SPEED                800
#define PINION_START_ANGLE          148     // the middle of the rack until it is homed
#define PINION_MM_TO_DEG            3.979f
#define PINION_MAX_ANGLE            300

/* Rack homing by its limit switch at one end, then the middle of the rack. The pinion stays in joint mode:
   the whole travel fits in its 0..300 deg (75 mm). TODO: the switch side and the rack length are not set */
#define RACK_LENGTH_MM              60      // the travel from the switch to the other end; the middle is half of it
#define RACK_SWITCH_SIDE_ANGLE      0       // the pinion angle towards the switch: 0 - smaller angles (left), 300 - right
#define RACK_HOMING_SPEED           150     // slow, AX moving speed units
#define RACK_HOMING_CLEAR_MM        5       // moves away first if the switch is already pressed
#define RACK_HOMING_TIMEOUT_MS      8000    // 300 deg at the homing speed takes ~6 s

#define ANGLE_TIMEOUT_MS            1500
#define ANGLE_TOLERANCE             10

/* Homing of the box gripper height by the upper limit switch (as stepper_task.cpp on cpp-experiment) */
#define HOMING_MAX_MM               250     // gives up after this travel up without the switch
#define HOMING_CLEAR_MM             5       // moves down first if the switch is already pressed
#define HOMING_WORKING_DIV          20      // slower than a normal move
#define HOMING_TIMEOUT_MS           20000
#define HOMING_LOCK_WAIT_MS         30000   // the grail lift homes at startup too (up to ~22 s)

/* BOARD_BOX_GRIPPER_GET_WALL / PUT_WALL heights, mm above the floor */
#define WALL_PICK_HEIGHT_MM         BOX_GRIPPER_DOWN_MM     // get, step 1: the height of the boxes
#define WALL_LIFT_HEIGHT_MM         BOX_GRIPPER_UP_MM       // get, step 6: the height the wall is lifted to
#define WALL_PUT_HEIGHT_MM          BOX_GRIPPER_DOWN_MM     // put, step 1: the height of the boxes
#define WALL_APPROACH_M             0.05f   // get step 4 forward, put step 5 backward, along the robot x axis
#define WALL_APPROACH_SPEED_MS      0.03f   // slow
#define WALL_APPROACH_TIMEOUT_MS    4000    // 0.05 m at 0.03 m/s takes ~1.7 s
#define WALL_HOLD_MS                1000    // get step 5, put step 4

/* BOARD_BOX_GRIPPER_BUILD_DOOR. TODO: the values are not set yet */
#define DOOR_SLIDE_MM               20      // step 6: the rack to the right, mm (the sign sets the direction)
#define DOOR_TOP_HEIGHT_MM          (BOX_GRIPPER_DOWN_MM + 20)  // step 12: the height to bring the top box to the towers
#define DOOR_TOP_PLACE_HEIGHT_MM    (BOX_GRIPPER_DOWN_MM + 15)  // the height the top box is put down on the towers
#define DOOR_END_HEIGHT_MM          BOX_GRIPPER_DOWN_MM  // step 16: the height after the door is built

/* Pump / valve pairs of the box gripper from left to right (checked on the robot: the left one is PO5/PO6),
   as box_pump_outputs / box_valve_outputs in terminal_cmd_handlers.c */
static const uint32_t box_pumps[BOX_GRIPPER_PUMPS] = {SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_1};
static const uint32_t box_valves[BOX_GRIPPER_PUMPS] = {SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_2};
#define BOX_ALL_PUMPS   (SPI_POWER_OUTPUT_1 | SPI_POWER_OUTPUT_3 | SPI_POWER_OUTPUT_5)
#define BOX_ALL_VALVES  (SPI_POWER_OUTPUT_2 | SPI_POWER_OUTPUT_4 | SPI_POWER_OUTPUT_6)
enum box_e { BOX_LEFT, BOX_MIDDLE, BOX_RIGHT };


static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;

static volatile uint8_t homed;  // 1 - the stepper position is tied to the upper limit switch
static volatile uint8_t rack_homed;                         // 1 - pinion_middle_angle is measured from the switch
static int32_t pinion_middle_angle = PINION_START_ANGLE;   // the pinion angle in the middle of the rack

/* Rack travel limit: the pinion 0..300 deg.
   TODO: the limit of RACK_LENGTH_MM / 2 each way from the middle (from the rack homing) is off for now */
static int32_t RackLimit(int32_t angle)
{
    // int32_t half = (int32_t)((float)(RACK_LENGTH_MM / 2) * PINION_MM_TO_DEG);
    //
    // if (angle < pinion_middle_angle - half) angle = pinion_middle_angle - half;
    // if (angle > pinion_middle_angle + half) angle = pinion_middle_angle + half;
    if (angle < 0) angle = 0;
    if (angle > PINION_MAX_ANGLE) angle = PINION_MAX_ANGLE;
    return angle;
}


/* The switch inputs are read whatever the *_SWITCH_ENABLED flags are, so they can be checked by hand:
   with 0 Home() and HomeRack() return before reading them */
uint8_t BoxGripperTopSwitchPressed(void)
{
    return (LL_GPIO_IsInputPinSet(BOX_GRIPPER_TOP_SWITCH_GPIO_PORT, BOX_GRIPPER_TOP_SWITCH_GPIO28_PC14) ? 1 : 0)
           == BOX_GRIPPER_TOP_SWITCH_PRESSED;
}

uint8_t BoxGripperHomed(void)
{
    return homed;
}

uint8_t BoxGripperSlideSwitchPressed(void)
{
    return (LL_GPIO_IsInputPinSet(BOX_GRIPPER_SLIDE_SWITCH_GPIO_PORT, BOX_GRIPPER_SLIDE_SWITCH_GPIO7_PD1) ? 1 : 0)
           == BOX_GRIPPER_SLIDE_SWITCH_PRESSED;
}

uint8_t BoxGripperSlideHomed(void)
{
    return rack_homed;
}

/* Position 0 of Stepper 1 is the upper limit switch (after homing) or the power-on position (before it) */
static int32_t HeightToSteps(int32_t height_mm)
{
    return (height_mm - BOX_GRIPPER_TOP_MM) * VERTICAL_MM_TO_STEPS;
}

int16_t BoxGripperHeightMm(void)
{
    return (int16_t)(BOX_GRIPPER_TOP_MM + Stepper.GetPresentPosisition(STEPPER_MOTOR_1) / VERTICAL_MM_TO_STEPS);
}


static uint8_t WaitDynamixelAngle(const struct hw_instance_s* hw, enum bus_devices_e dev, uint16_t target_angle)
{
    TickType_t start_time = xTaskGetTickCount();
    uint16_t angle;

    while (xTaskGetTickCount() - start_time < pdMS_TO_TICKS(ANGLE_TIMEOUT_MS)) {
        if (hw->dynamixel_ax->GetAngle(hw->bus_devices[dev].usart, hw->bus_devices[dev].id, &angle) == 0) {
            int32_t diff = (int32_t)angle - (int32_t)target_angle;
            if (diff < ANGLE_TOLERANCE && diff > -ANGLE_TOLERANCE) {
                return 1;
            }
        }
        vTaskDelay(20);
    }
    return 0;
}

static void StartDynamixel(const struct hw_instance_s* hw, enum bus_devices_e dev, int16_t speed)
{
    hw->dynamixel_ax->SetMovingSpeed(hw->bus_devices[dev].usart, hw->bus_devices[dev].id, speed);
    hw->dynamixel_ax->TorqueEnable(hw->bus_devices[dev].usart, hw->bus_devices[dev].id);
}

static uint8_t SetDynamixelAngle(const struct hw_instance_s* hw, enum bus_devices_e dev, int16_t speed, uint16_t angle)
{
    StartDynamixel(hw, dev, speed);
    hw->dynamixel_ax->SetAngle(hw->bus_devices[dev].usart, hw->bus_devices[dev].id, angle);
    vTaskDelay(50);
    return WaitDynamixelAngle(hw, dev, angle);
}

/* Lowering uses a lower current, the driver is disabled after the move */
/* Every move of Stepper 1 except the homing search goes through here: the target is kept within
   [-VERTICAL_TRAVEL_MM, 0] from the top (the upper switch or the power-on position) */
static uint8_t MoveVerticalTo(const struct hw_instance_s* hw, int32_t target_position)
{
    int32_t current_position = hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1);
    TickType_t start_time;
    uint8_t reached;

    if (!BOX_GRIPPER_STEPPER_ENABLED)
        return 0;
    if (target_position > 0)
        target_position = 0;
    if (target_position < -VERTICAL_TRAVEL_MM * VERTICAL_MM_TO_STEPS)
        target_position = -VERTICAL_TRAVEL_MM * VERTICAL_MM_TO_STEPS;
    if (target_position == current_position) {
        return 1;
    }

    hw->l6474h->SetCurrentLimit_mA(STEPPER_MOTOR_1, (target_position < current_position)
                                   ? VERTICAL_DOWN_CURRENT_MA : VERTICAL_NORMAL_CURRENT_MA);
    // Every L6474 reset latches UVLO: without GetStatus the ENABLE command is ignored
    hw->l6474h->GetStatus(STEPPER_MOTOR_1);
    hw->stepper->Enable(STEPPER_MOTOR_1);
    vTaskDelay(10);
    hw->stepper->StepToPosisition(STEPPER_MOTOR_1, target_position, VERTICAL_EDGE_DIV,
                                  VERTICAL_WORKING_DIV, VERTICAL_RAMP_MS);

    start_time = xTaskGetTickCount();
    while (hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1) != target_position &&
           xTaskGetTickCount() - start_time < pdMS_TO_TICKS(VERTICAL_TIMEOUT_MS)) {
        vTaskDelay(20);
    }
    reached = (hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1) == target_position);

    hw->stepper->StopMotor(STEPPER_MOTOR_1);
    hw->stepper->Disable(STEPPER_MOTOR_1);
    hw->l6474h->SetCurrentLimit_mA(STEPPER_MOTOR_1, VERTICAL_NORMAL_CURRENT_MA);
    return reached;
}

static uint8_t MoveVertical(const struct hw_instance_s* hw, uint16_t height_mm)
{
    return MoveVerticalTo(hw, HeightToSteps(height_mm));
}

/* Up to the upper limit switch, then position 0 = the switch. Stepper 1 must be locked by the caller */
static uint8_t Home(const struct hw_instance_s* hw)
{
    TickType_t start_time;
    int32_t target;
    uint8_t found = 0;

    homed = 0;
    if (!BOX_GRIPPER_STEPPER_ENABLED)
        return 0;
    if (!BOX_GRIPPER_TOP_SWITCH_ENABLED)
        return 0;   // no switch: never drive towards one
    if (BoxGripperTopSwitchPressed()) {
        MoveVerticalTo(hw, hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1) - HOMING_CLEAR_MM * VERTICAL_MM_TO_STEPS);
        if (BoxGripperTopSwitchPressed())
            return 0;   // stuck or a wrong input: never home on it
    }

    hw->l6474h->SetCurrentLimit_mA(STEPPER_MOTOR_1, VERTICAL_NORMAL_CURRENT_MA);
    hw->l6474h->GetStatus(STEPPER_MOTOR_1);
    hw->stepper->Enable(STEPPER_MOTOR_1);
    vTaskDelay(10);
    target = hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1) + HOMING_MAX_MM * VERTICAL_MM_TO_STEPS;
    hw->stepper->StepToPosisition(STEPPER_MOTOR_1, target, VERTICAL_EDGE_DIV, HOMING_WORKING_DIV, VERTICAL_RAMP_MS);

    start_time = xTaskGetTickCount();
    while (xTaskGetTickCount() - start_time < pdMS_TO_TICKS(HOMING_TIMEOUT_MS) &&
           hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1) != target) {
        if (BoxGripperTopSwitchPressed()) {
            found = 1;
            break;
        }
        vTaskDelay(2);
    }
    hw->stepper->StopMotor(STEPPER_MOTOR_1);
    if (found)
        hw->stepper->SetZeroPosisition(STEPPER_MOTOR_1);    // here is BOX_GRIPPER_TOP_MM
    hw->stepper->Disable(STEPPER_MOTOR_1);
    homed = found;
    return found;
}

static uint8_t RotateGripper(const struct hw_instance_s* hw, uint8_t horizontal);

/* Homing, optionally the horizontal position at the top (the boxes clear the floor there), then the start
   height. Waits for Stepper 1 while the grail lift moves */
static uint8_t HomeAndPark(const struct hw_instance_s* hw, uint8_t rotate_horizontal)
{
    TickType_t start_time = xTaskGetTickCount();
    uint8_t done;

    while (!hw->stepper->TryLock(STEPPER_MOTOR_1)) {
        if (xTaskGetTickCount() - start_time >= pdMS_TO_TICKS(HOMING_LOCK_WAIT_MS))
            return 0;
        vTaskDelay(20);
    }
    done = Home(hw);
    if (done && rotate_horizontal)
        done = RotateGripper(hw, 1);
    if (done)
        done = MoveVerticalTo(hw, HeightToSteps(BOX_GRIPPER_START_MM));
    hw->stepper->Unlock(STEPPER_MOTOR_1);
    return done;
}

static uint8_t SlideGripper(const struct hw_instance_s* hw, int32_t distance_mm)
{
    int32_t angle = RackLimit(pinion_middle_angle + (int32_t)((float)distance_mm * PINION_MM_TO_DEG));

    return SetDynamixelAngle(hw, GRIPPER_PINION, PINION_SPEED, (uint16_t)angle);
}

/* Initialize the disabled stepper. Position zero is the power-on position until the homing */
static void InitPositions(const struct hw_instance_s* hw)
{
    hw->stepper->Init(STEPPER_MOTOR_1);
    hw->l6474h->GetStatus(STEPPER_MOTOR_1);
    hw->stepper->SetZeroPosisition(STEPPER_MOTOR_1);
    hw->stepper->Disable(STEPPER_MOTOR_1);
}

/* Stepper 1 is shared with the grail lift: busy while the other one moves */
static uint8_t MoveVerticalStepsLocked(const struct hw_instance_s* hw, int32_t target_position)
{
    uint8_t reached = 0;

    if (hw->stepper->TryLock(STEPPER_MOTOR_1)) {
        reached = MoveVerticalTo(hw, target_position);
        hw->stepper->Unlock(STEPPER_MOTOR_1);
    }
    return reached;
}

static uint8_t MoveVerticalLocked(const struct hw_instance_s* hw, uint16_t height_mm)
{
    return MoveVerticalStepsLocked(hw, HeightToSteps(height_mm));
}

/* Rack: shift the gripper by distance_mm from the measured pinion angle */
static uint8_t SlideGripperBy(const struct hw_instance_s* hw, int32_t distance_mm)
{
    uint16_t angle;
    int32_t target;

    if (hw->dynamixel_ax->GetAngle(hw->bus_devices[GRIPPER_PINION].usart, hw->bus_devices[GRIPPER_PINION].id, &angle) != 0)
        return 0;
    target = RackLimit((int32_t)angle + (int32_t)((float)distance_mm * PINION_MM_TO_DEG));
    return SetDynamixelAngle(hw, GRIPPER_PINION, PINION_SPEED, (uint16_t)target);
}

/* The pinion slowly towards the switch side until the switch closes, then to the middle of the rack:
   RACK_LENGTH_MM / 2 away from the switch. Without the switch the pinion stops where it is, not homed */
static uint8_t HomeRack(const struct hw_instance_s* hw)
{
    const struct bus_device_s* pinion = &hw->bus_devices[GRIPPER_PINION];
    int32_t away = (RACK_SWITCH_SIDE_ANGLE == 0) ? 1 : -1;     // the angle sign away from the switch
    TickType_t start_time;
    uint16_t angle;
    uint8_t found = 0;

    rack_homed = 0;
    if (!BOX_GRIPPER_SLIDE_SWITCH_ENABLED)
        return 0;   // no switch: the middle stays at PINION_START_ANGLE
    if (BoxGripperSlideSwitchPressed()) {
        SlideGripperBy(hw, away * RACK_HOMING_CLEAR_MM);
        if (BoxGripperSlideSwitchPressed())
            return 0;   // stuck or a wrong input: never home on it
    }

    StartDynamixel(hw, GRIPPER_PINION, RACK_HOMING_SPEED);
    hw->dynamixel_ax->SetAngle(pinion->usart, pinion->id, RACK_SWITCH_SIDE_ANGLE);
    start_time = xTaskGetTickCount();
    while (xTaskGetTickCount() - start_time < pdMS_TO_TICKS(RACK_HOMING_TIMEOUT_MS)) {
        if (BoxGripperSlideSwitchPressed()) {
            found = 1;
            break;
        }
        vTaskDelay(2);
    }
    // Stop at the present angle: on the switch, or wherever the pinion is without it
    if (hw->dynamixel_ax->GetAngle(pinion->usart, pinion->id, &angle) != 0)
        return 0;
    hw->dynamixel_ax->SetAngle(pinion->usart, pinion->id, angle);
    if (!found)
        return 0;

    int32_t middle = (int32_t)angle + away * (int32_t)((float)(RACK_LENGTH_MM / 2) * PINION_MM_TO_DEG);
    if (middle < 0 || middle > PINION_MAX_ANGLE)
        return 0;       // RACK_LENGTH_MM does not fit the pinion travel
    pinion_middle_angle = middle;
    rack_homed = 1;
    return SetDynamixelAngle(hw, GRIPPER_PINION, PINION_SPEED, (uint16_t)middle);
}

static uint8_t RotateGripper(const struct hw_instance_s* hw, uint8_t horizontal)
{
    return SetDynamixelAngle(hw, GRIPPER_CURSOR, CURSOR_SPEED, horizontal ? CURSOR_HOR_ANGLE : CURSOR_VERT_ANGLE);
}

/* Let one box go: its pump off, its valve open for BOX_VALVE_RELEASE_MS, then closed */
static void ReleaseBox(const struct hw_instance_s* hw, enum box_e box)
{
    hw->spi_gpo->ResetOutputPin(box_pumps[box]);
    BOX_VALVES_OPEN(hw->spi_gpo, box_valves[box]);
    vTaskDelay(pdMS_TO_TICKS(BOX_VALVE_RELEASE_MS));
    BOX_VALVES_CLOSE(hw->spi_gpo, box_valves[box]);
}

/* Drive straight along the robot x axis by the odometry: speed > 0 forward, < 0 backward.
   The base is stopped in any case. Used by wall_gripper_task.c too */
uint8_t DriveAlongX(float distance_m, float speed_ms, uint32_t timeout_ms)
{
    struct speed_s speed = {speed_ms, 0.0f, 0.0f};
    struct speed_s stop = {0.0f, 0.0f, 0.0f};
    struct coord_s start, now;
    TickType_t start_time = xTaskGetTickCount();
    uint8_t reached = 0;

    Odometry.GetCoord(&start);
    Odometry.SetSpeed(&speed);
    while (xTaskGetTickCount() - start_time < pdMS_TO_TICKS(timeout_ms)) {
        vTaskDelay(10);
        Odometry.GetCoord(&now);
        float dx = now.x - start.x;
        float dy = now.y - start.y;
        if (dx * dx + dy * dy >= distance_m * distance_m) {
            reached = 1;
            break;
        }
    }
    Odometry.SetSpeed(&stop);
    return reached;
}

/* BOARD_BOX_GRIPPER_GET_WALL. Stops at the first failed step; the pumps stay on once they are started */
static uint8_t GetWall(const struct hw_instance_s* hw)
{
    if (!MoveVerticalLocked(hw, WALL_PICK_HEIGHT_MM))   // 1. gripper to the boxes
        return 0;
    BOX_VALVES_CLOSE(hw->spi_gpo, BOX_ALL_VALVES);      // 2. all valves closed
    hw->spi_gpo->SetOutputPin(BOX_ALL_PUMPS);           // 3. all pumps on
    if (!DriveAlongX(WALL_APPROACH_M, WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                       // 4. slowly 5 cm forward
    vTaskDelay(pdMS_TO_TICKS(WALL_HOLD_MS));            // 5. let the suction hold
    return MoveVerticalLocked(hw, WALL_LIFT_HEIGHT_MM); // 6. lift the wall
}

/* BOARD_BOX_GRIPPER_BUILD_DOOR: two vertical towers (left and middle box) and the right box across them.
   The robot starts with three horizontal boxes. Stops at the first failed step (the base is always stopped) */
static uint8_t BuildDoor(const struct hw_instance_s* hw)
{
    /* 0. The boxes at the working height first, wherever the gripper is; steps 4 and 9 come back to it */
    if (hw->stepper->GetPresentPosisition(STEPPER_MOTOR_1) != HeightToSteps(BOX_GRIPPER_UP_MM) &&
        !MoveVerticalLocked(hw, BOX_GRIPPER_UP_MM))
        return 0;
    if (!RotateGripper(hw, 0)) return 0;                                    // 1. vertical
    if (!MoveVerticalLocked(hw, BOX_GRIPPER_DOWN_MM)) return 0;             // 2. boxes on the floor
    ReleaseBox(hw, BOX_LEFT);                                               // 3. left box stays
    if (!MoveVerticalLocked(hw, BOX_GRIPPER_UP_MM)) return 0;               // 4. back up
    if (!DriveAlongX(WALL_APPROACH_M, -WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                                           // 5. 5 cm backward
    if (!SlideGripperBy(hw, DOOR_SLIDE_MM)) return 0;                       // 6. rack to the right
    if (!DriveAlongX(WALL_APPROACH_M, WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                                           // 7. 5 cm forward
    if (!MoveVerticalLocked(hw, BOX_GRIPPER_DOWN_MM)) return 0;             // 8. down,
    ReleaseBox(hw, BOX_MIDDLE);                                             //    middle box stays
    if (!MoveVerticalLocked(hw, BOX_GRIPPER_UP_MM)) return 0;               // 9. back up
    if (!DriveAlongX(WALL_APPROACH_M, -WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                                           // 10. 5 cm backward
    if (!RotateGripper(hw, 1)) return 0;                                    // 11. horizontal
    if (!MoveVerticalLocked(hw, DOOR_TOP_HEIGHT_MM)) return 0;              // 12. height over the towers
    if (!DriveAlongX(WALL_APPROACH_M, WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                                           // 13. 5 cm forward
    if (!MoveVerticalLocked(hw, DOOR_TOP_PLACE_HEIGHT_MM)) return 0;        // 14. down onto the towers,
    ReleaseBox(hw, BOX_RIGHT);                                              //     right box stays on top
    if (!DriveAlongX(WALL_APPROACH_M, -WALL_APPROACH_SPEED_MS, WALL_APPROACH_TIMEOUT_MS))
        return 0;                                                           // 15. 5 cm backward
    if (!RotateGripper(hw, 1)) return 0;                                    // 16. horizontal
    return MoveVerticalLocked(hw, DOOR_END_HEIGHT_MM);                      //     and down
}

/* BOARD_BOX_GRIPPER_PUT_WALL. Stops at the first failed step; once opened, the valves are closed at the end */
static uint8_t PutWall(const struct hw_instance_s* hw)
{
    uint8_t moved;

    if (!MoveVerticalLocked(hw, WALL_PUT_HEIGHT_MM))    // 1. gripper down to the boxes
        return 0;
    hw->spi_gpo->ResetOutputPin(BOX_ALL_PUMPS);         // 2. all pumps off
    BOX_VALVES_OPEN(hw->spi_gpo, BOX_ALL_VALVES);       // 3. all valves open: the vacuum is released
    vTaskDelay(pdMS_TO_TICKS(WALL_HOLD_MS));            // 4. let the wall go
    moved = DriveAlongX(WALL_APPROACH_M, -WALL_APPROACH_SPEED_MS,
                        WALL_APPROACH_TIMEOUT_MS);      // 5. slowly 5 cm backward
    BOX_VALVES_CLOSE(hw->spi_gpo, BOX_ALL_VALVES);      // 6. valves closed again
    return moved;
}

/* Before the match: valves closed, pumps off, the rack homed by its switch and in the middle,
   height homed by the upper limit switch, box gripper horizontal and at the start height.
   The rack goes first: it does not wait for Stepper 1. The Maxons are enabled by GameTask */
static void PrepareBeforeMatch(const struct hw_instance_s* hw)
{
    BOX_VALVES_CLOSE(hw->spi_gpo, BOX_ALL_VALVES);
    hw->spi_gpo->ResetOutputPin(BOX_ALL_PUMPS);
    if (BOX_GRIPPER_SLIDE_SWITCH_ENABLED)
        HomeRack(hw);
    if (BOX_GRIPPER_TOP_SWITCH_ENABLED && BOX_GRIPPER_STEPPER_ENABLED)
        HomeAndPark(hw, 1);
    else
        RotateGripper(hw, 1);   // no switch or no stepper: the gripper is assumed at the top at power-on
}

static void ToggleGripper(const struct hw_instance_s* hw)
{
    switch (gripper_state)
    {
      case 0:
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_TOP].usart, hw->bus_devices[GRIPPER_TOP].id, 0);
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_BOTTOM].usart, hw->bus_devices[GRIPPER_BOTTOM].id, 0);
        break;
      case 1:
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_TOP].usart, hw->bus_devices[GRIPPER_TOP].id, 100);
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_BOTTOM].usart, hw->bus_devices[GRIPPER_BOTTOM].id, 100);
        vTaskDelay(1000);
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_TOP].usart, hw->bus_devices[GRIPPER_TOP].id, 50);
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_BOTTOM].usart, hw->bus_devices[GRIPPER_BOTTOM].id, 50);
        vTaskDelay(1000);
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_TOP].usart, hw->bus_devices[GRIPPER_TOP].id, 0);
        hw->dynamixel_ax->SetAngle(hw->bus_devices[GRIPPER_BOTTOM].usart, hw->bus_devices[GRIPPER_BOTTOM].id, 0);
        break;
    }
}

static void Task(void *arg)
{
  const struct hw_instance_s* hw = GetHwInstance();
  vTaskDelay(50);

  InitPositions(hw);
  PrepareBeforeMatch(hw);

	while(1)
	{
    vTaskDelay(10);

    switch (gripper_cmd)
    {
      case GRIPPER_CMD_TOGGLE:
        ToggleGripper(hw);
        break;
      case GRIPPER_CMD_VERTICAL:
        gripper_cmd_status = MoveVerticalLocked(hw, gripper_height);
        break;
      case GRIPPER_CMD_GET_WALL:
        gripper_cmd_status = GetWall(hw);
        break;
      case GRIPPER_CMD_PUT_WALL:
        gripper_cmd_status = PutWall(hw);
        break;
      case GRIPPER_CMD_BUILD_DOOR:
        gripper_cmd_status = BuildDoor(hw);
        break;
      case GRIPPER_CMD_HOME:
        gripper_cmd_status = HomeAndPark(hw, 0);
        break;
      case GRIPPER_CMD_CURSOR:
        gripper_cmd_status = RotateGripper(hw, cursor_pos == 1);
        break;
      case GRIPPER_CMD_SLIDE:
        gripper_cmd_status = SlideGripper(hw, rack_distance_mm);
        break;
      default:
        continue;
    }
    gripper_cmd = GRIPPER_CMD_NONE;
	}
}

static TaskHandle_t GetTaskHandle(void)
{
    return task_handle;
}

static void CreateTask(UBaseType_t uxPriority)
{
    task_handle = xTaskCreateStatic(Task, "BoxGripperTask", TASK_STACK_SIZE,
                              NULL, uxPriority, stack_buffer, &task_buffer);
}


const struct os_task_base_s BoxGripperTask = { .CreateTask = CreateTask,
                                          .GetTaskHandle = GetTaskHandle};




/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
