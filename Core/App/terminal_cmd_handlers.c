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

#include "terminal_cmd_handlers.h" 
#include "dynamixel_master.h"
#include "byte2word.h"

#include "board_gpio_defines.h"
#include "stm32f4xx_ll_gpio.h"
#include "terminal.h"

#include "dynamixel_ax.h" 
#include "dynamixel_mx.h" 
#include "stm32f4xx_ll_usart.h"
#include "os_tasks.h"
#include "kinematics.h"
#include "odometry.h" 
#include "bms_board.h"
#include "bus_device.h"
#include "spi_gpo.h"
#include "spi_gpo_defines.h"
#include "hw_instance.h"
#include "stepper.h"
#include "impeller.h"
#include "mpu6050.h"
#include "robot_gpio_defines.h"
#include "robot_behavior_routine.h"
#include "board_hw_config.h"
#include "i2c_master.h"

extern uint8_t gripper_state;
extern volatile uint8_t gripper_cmd;
extern volatile uint8_t gripper_cmd_status;
extern volatile uint8_t wall_gripper_cmd;
extern volatile uint8_t wall_gripper_cmd_status;
extern volatile uint8_t grail_cmd;
extern volatile uint8_t grail_cmd_status;
extern volatile uint8_t grail_place_step;
extern volatile uint8_t grail_servo_index;
extern volatile uint8_t grail_servo_target;
extern uint16_t gripper_height;
extern uint8_t cursor_pos;
extern int32_t rack_distance_mm;
extern int16_t rack_jog_deg;
extern uint8_t rack_limit_side;
extern volatile uint8_t grail_pick_toggle;
extern volatile uint8_t grail_shelf_toggle;
extern volatile uint8_t grail_lift_cmd;
extern volatile uint8_t grail_lift_step;
extern volatile uint8_t grail_lift_status;
extern volatile uint8_t grail_lift_ready;
extern volatile uint8_t grail_lift_homed;
extern volatile uint8_t magazine_cmd;
extern volatile uint8_t magazine_cmd_status;
extern volatile uint16_t magazine_target;
extern volatile uint16_t magazine_angle;
extern volatile uint8_t gun_fire_request;


static void Ping(uint8_t* data, uint8_t data_length)
{
  /* Ping must not toggle any actuator output. */

  struct terminal_response_s terminal_response;

  terminal_response.cmd = BOARD_PING;
  terminal_response.data_length = 0;

  Terminal.SendResponse(&terminal_response);
}

static void EmergencyStop(uint8_t* data, uint8_t data_length)
{
  /*  Response: [1] after every actuator got its stop command  */
  struct terminal_response_s terminal_response;

  (void)data;
  (void)data_length;

  StopAllActuators();

  terminal_response.cmd = BOARD_EMERGENCY_STOP;
  terminal_response.data[0] = 0x01;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void AX_GetAngle(uint8_t* data, uint8_t data_length)
{
  const struct hw_instance_s* hw = GetHwInstance();
  uint16_t angle;
  struct terminal_response_s terminal_response;

  terminal_response.cmd = BOARD_AX_GET_ANGLE;
  terminal_response.data[0] = hw->dynamixel_ax->GetAngle(USART3, data[0], &angle);
  Word16_ToByte(&angle, &terminal_response.data[1]);
  terminal_response.data_length = 3;

  Terminal.SendResponse(&terminal_response);
}

static void AX_SetAngle(uint8_t* data, uint8_t data_length)
{
  const struct hw_instance_s* hw = GetHwInstance();
//  LL_GPIO_TogglePin(GPIOD, PWM1_PD15);
  uint8_t id = data[0];
  uint16_t angle;
  
  ByteTo_Word16(data+1,&angle);

  hw->dynamixel_ax->TorqueEnable(USART3,id);
  hw->dynamixel_ax->SetAngle(USART3,id,angle);

  struct terminal_response_s terminal_response;

  terminal_response.cmd = BOARD_AX_SET_ANGLE;
  terminal_response.data_length = 0;

  Terminal.SendResponse(&terminal_response);
}

static void SetRobotSpeed(uint8_t* data, uint8_t data_length)
{
  struct terminal_response_s terminal_response;

  struct speed_s speed;
  
  ByteTo_Word32(data,&speed.dx);
  ByteTo_Word32(data+4,&speed.dy);
  ByteTo_Word32(data+8,&speed.dphi);

  Odometry.SetSpeed(&speed);

  terminal_response.cmd = BOARD_SET_SPEED;
  terminal_response.data_length = 0;

  Terminal.SendResponse(&terminal_response);
}

static void GetRobotSpeed(uint8_t* data, uint8_t data_length)
{
  struct terminal_response_s terminal_response;

  struct speed_s speed;

  Odometry.GetSpeed(&speed);

  Word32_ToByte(&speed.dx,terminal_response.data);
  Word32_ToByte(&speed.dy,terminal_response.data+4);
  Word32_ToByte(&speed.dphi,terminal_response.data+8);

  terminal_response.cmd = BOARD_GET_SPEED;
  terminal_response.data_length = 12;

  Terminal.SendResponse(&terminal_response);
}

static void SetRobotCoord(uint8_t* data, uint8_t data_length)
{
  struct terminal_response_s terminal_response;

  struct coord_s coord;
  
  ByteTo_Word32(data,&coord.x);
  ByteTo_Word32(data+4,&coord.y);
  ByteTo_Word32(data+8,&coord.phi);

  Odometry.SetCoord(&coord);

  terminal_response.cmd = BOARD_SET_COORD;
  terminal_response.data_length = 0;

  Terminal.SendResponse(&terminal_response);
}

static void GetRobotCoord(uint8_t* data, uint8_t data_length)
{
  struct terminal_response_s terminal_response;

  struct coord_s coord;

  Odometry.GetCoord(&coord);

  Word32_ToByte(&coord.x,terminal_response.data);
  Word32_ToByte(&coord.y,terminal_response.data+4);
  Word32_ToByte(&coord.phi,terminal_response.data+8);

  terminal_response.cmd = BOARD_GET_COORD;
  terminal_response.data_length = 12;
  
  Terminal.SendResponse(&terminal_response);
}

static void GetBatteryState(uint8_t* data, uint8_t data_length)
{
  const struct hw_instance_s* hw = GetHwInstance();
  struct terminal_response_s terminal_response;

  struct bms_battery_state_s battery_state;
  hw->bms->GetBatteryState(hw->bus_devices[BMS_BOARD].usart, hw->bus_devices[BMS_BOARD].id, &battery_state);
  memcpy(terminal_response.data, &battery_state, 18);

  terminal_response.cmd = BOARD_GET_BATTERY_STATE;
  terminal_response.data_length = 18;
  
  Terminal.SendResponse(&terminal_response);
}

static void Set_BMS_CalibrationValue(uint8_t* data, uint8_t data_length)
{
  const struct hw_instance_s* hw = GetHwInstance();
  struct terminal_response_s terminal_response;

  uint16_t calibration_value;
  ByteTo_Word16(data+1, &calibration_value);

  hw->bms->SetCalibrationValue(hw->bus_devices[BMS_BOARD].usart, hw->bus_devices[BMS_BOARD].id, data[0], calibration_value);
  
  terminal_response.cmd = BOARD_SET_BMS_CALIBRATION_VALUE;
  terminal_response.data_length = 0;
  
  Terminal.SendResponse(&terminal_response);
}

/* Runs one task request and waits for it; cmd 0 (none) - invalid data.
   Returns 1 - done, 0 - invalid data, failed, timeout or busy; RunTaskCmd sends it as the response */
static uint8_t WaitTaskCmd(volatile uint8_t* task_cmd, volatile uint8_t* task_status, uint8_t cmd, uint32_t timeout_ms)
{
  uint8_t status = 0;

  if(cmd != 0 && *task_cmd == 0){
    *task_cmd = cmd;

    TickType_t start_time = xTaskGetTickCount();
    while(*task_cmd != 0 && (xTaskGetTickCount() - start_time) < pdMS_TO_TICKS(timeout_ms)){
      vTaskDelay(10);
    }
    if(*task_cmd == 0){
      status = *task_status;
    }
  }
  return status;
}

static void RunTaskCmd(volatile uint8_t* task_cmd, volatile uint8_t* task_status, uint8_t terminal_cmd,
                       uint8_t cmd, uint32_t timeout_ms)
{
  struct terminal_response_s terminal_response;
  terminal_response.cmd = terminal_cmd;
  terminal_response.data[0] = WaitTaskCmd(task_cmd, task_status, cmd, timeout_ms);
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

/* box_gripper_task.c request */
static void RunGripperCmd(uint8_t terminal_cmd, uint8_t cmd, uint32_t timeout_ms)
{
  RunTaskCmd(&gripper_cmd, &gripper_cmd_status, terminal_cmd, cmd, timeout_ms);
}

/* Box gripper rotation (cursor Dynamixel), then its angle read back, so the horizontal and vertical angles
   can be checked on the robot. Response: [status, bus error (0 - ok), angle deg (uint16)] */
static void RunCursorCmd(uint8_t terminal_cmd, uint8_t cmd)
{
  const struct hw_instance_s* hw = GetHwInstance();
  struct terminal_response_s terminal_response;
  uint16_t angle = 0;

  terminal_response.cmd = terminal_cmd;
  terminal_response.data[0] = WaitTaskCmd(&gripper_cmd, &gripper_cmd_status, cmd, 2000);
  terminal_response.data[1] = hw->dynamixel_ax->GetAngle(hw->bus_devices[GRIPPER_CURSOR].usart,
                                                          hw->bus_devices[GRIPPER_CURSOR].id, &angle);
  Word16_ToByte(&angle, &terminal_response.data[2]);
  terminal_response.data_length = 4;
  Terminal.SendResponse(&terminal_response);
}

/* wall_gripper_task.c request */
static void RunWallGripperCmd(uint8_t terminal_cmd, uint8_t cmd, uint32_t timeout_ms)
{
  RunTaskCmd(&wall_gripper_cmd, &wall_gripper_cmd_status, terminal_cmd, cmd, timeout_ms);
}

/*  Box gripper  ------------------------------------------------------------*/

/* BOX_GRIPPER_UP_MM / DOWN_MM, BOX_GRIPPER_PUMPS and BOX_VALVE_RELEASE_MS are in os_tasks.h:
   the sequences of box_gripper_task.c use them too */

/* Same output assignment and mask bit order as lymunt-2026: pump i and valve i form a pair.
   The fourth pair (PO7/PO8) is used only by the debug pump / valve commands */
static const uint32_t pump_outputs[4] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3,
                                         SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_7};
static const uint32_t valve_outputs[4] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4,
                                          SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_8};
/* The box gripper pairs from left to right, as box_pumps / box_valves in box_gripper_task.c:
   on the robot the left pump is PO5/PO6 and the right one PO1/PO2 */
static const uint32_t box_pump_outputs[BOX_GRIPPER_PUMPS] = {SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_1};
static const uint32_t box_valve_outputs[BOX_GRIPPER_PUMPS] = {SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_2};

static void BoxGripperPumps(uint8_t cmd, uint8_t on, uint8_t* data, uint8_t data_length)
{
  /*
   *  data[0] - pump mask 0..7, bit i = pump i (0 - left, 2 - right) and its valve.
   *  On: the valves are closed, then the pumps are turned on.
   *  Off: the pumps are turned off, the valves are opened and stay open (answer after BOX_VALVE_RELEASE_MS).
   *  Only the selected pairs change. Response: [status] - 1 accepted, 0 bad request (nothing changed).
   *  The valves are opened and closed by BOX_VALVES_OPEN / CLOSE (os_tasks.h): they are normally open.
   */
  const struct spi_gpo_s* spi_gpo = GetHwInstance()->spi_gpo;
  struct terminal_response_s response;
  uint8_t valid = (data_length == 1 && data[0] < (1U << BOX_GRIPPER_PUMPS));
  uint32_t pumps = 0, valves = 0;

  for(uint8_t i = 0; valid && i < BOX_GRIPPER_PUMPS; ++i){
    if(data[0] & (1U << i)){
      pumps |= box_pump_outputs[i];
      valves |= box_valve_outputs[i];
    }
  }
  /* Touches only these loads, never the L6474 reset bits. */
  if(valid && pumps){
    if(on){
      BOX_VALVES_CLOSE(spi_gpo, valves);
      spi_gpo->SetOutputPin(pumps);
    }
    else{
      spi_gpo->ResetOutputPin(pumps);
      BOX_VALVES_OPEN(spi_gpo, valves);
      vTaskDelay(pdMS_TO_TICKS(BOX_VALVE_RELEASE_MS));
    }
  }

  response.cmd = cmd;
  response.data[0] = valid;
  response.data_length = 1;
  Terminal.SendResponse(&response);
}

static void BoxGripperGetWall(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. BoxGripperTask: gripper to the boxes, valves closed, pumps on, 5 cm slowly forward,
   *  1 s pause, gripper up. Answers after the sequence: 1 - done, 0 - a step failed, timeout or busy.
   */
  (void)data;
  (void)data_length;
  RunGripperCmd(BOARD_BOX_GRIPPER_GET_WALL, GRIPPER_CMD_GET_WALL, 15000);
}

static void BoxGripperPutWall(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. BoxGripperTask: gripper down to the boxes, pumps off, valves open, 1 s pause,
   *  5 cm slowly backward, valves closed. Answers after the sequence: 1 - done, 0 - a step failed, timeout or busy.
   */
  (void)data;
  (void)data_length;
  RunGripperCmd(BOARD_BOX_GRIPPER_PUT_WALL, GRIPPER_CMD_PUT_WALL, 15000);
}

static void BoxGripperTurnOnPumps(uint8_t* data, uint8_t data_length)
{
  BoxGripperPumps(BOARD_BOX_GRIPPER_TURN_ON_PUMPS, 1, data, data_length);
}

static void BoxGripperTurnOffPumps(uint8_t* data, uint8_t data_length)
{
  BoxGripperPumps(BOARD_BOX_GRIPPER_TURN_OFF_PUMPS, 0, data, data_length);
}

static void BoxGripperRotate(uint8_t* data, uint8_t data_length)
{
  /*  data[0] - 0 vertical, 1 horizontal (cursor dynamixel). Response: [status, bus error, angle deg (uint16)]  */
  uint8_t valid = (data_length >= 1 && data[0] <= 1);

  if(valid && gripper_cmd == GRIPPER_CMD_NONE)
    cursor_pos = data[0];
  RunCursorCmd(BOARD_BOX_GRIPPER_ROTATE, valid ? GRIPPER_CMD_CURSOR : GRIPPER_CMD_NONE);
}

static void BoxGripperBuildDoor(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. BoxGripperTask builds the door from the three horizontal boxes: the left and the middle box
   *  as two vertical towers, the right one across them (box_gripper_task.c, BuildDoor()).
   *  Answers after the sequence: 1 - done, 0 - a step failed, timeout or busy.
   */
  (void)data;
  (void)data_length;
  RunGripperCmd(BOARD_BOX_GRIPPER_BUILD_DOOR, GRIPPER_CMD_BUILD_DOOR, 60000);
}

static void BoxGripperUp(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;
  if(gripper_cmd == GRIPPER_CMD_NONE)
    gripper_height = BOX_GRIPPER_UP_MM;
  RunGripperCmd(BOARD_BOX_GRIPPER_UP, GRIPPER_CMD_VERTICAL, 7000);
}

static void BoxGripperDown(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;
  if(gripper_cmd == GRIPPER_CMD_NONE)
    gripper_height = BOX_GRIPPER_DOWN_MM;
  RunGripperCmd(BOARD_BOX_GRIPPER_DOWN, GRIPPER_CMD_VERTICAL, 7000);
}

/*  Gun and grail sequences  -----------------------------------------------*/

static void GunFire(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. GunTask: impeller on, 8 s spin-up, the magazine opens, the balls fall out, it closes again.
   *  Answers 1 at once; the impeller stays on until the match end or an emergency stop.
   */
  struct terminal_response_s terminal_response;

  (void)data;
  (void)data_length;

  gun_fire_request = 1;

  terminal_response.cmd = BOARD_GUN_FIRE;
  terminal_response.data[0] = 0x01;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void GrailGripperPlaceGrail(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. GrailGripperTask: pick open, table up, both lifts down, grab, the table down while both lifts
   *  go up by 10 cm, release.
   *  Answers after the sequence: [status: 1 - done, 0 - not done; the last step started: 1..6,
   *  0 - lifts not homed, 0xFF - Stepper 2 busy (the box gripper moves)]. A step that fails stops it there.
   */
  struct terminal_response_s terminal_response;

  (void)data;
  (void)data_length;
  terminal_response.cmd = BOARD_GRAIL_GRIPPER_PLACE_GRAIL;
  terminal_response.data[0] = WaitTaskCmd(&grail_cmd, &grail_cmd_status, GRAIL_CMD_PLACE, 60000);
  terminal_response.data[1] = grail_place_step;
  terminal_response.data_length = 2;
  Terminal.SendResponse(&terminal_response);
}

static void GrailServoSetAngle(uint8_t* data, uint8_t data_length)
{
  /*
   *  data[0] - servo: 0 pick, 1 table, 2 servo lift (no limits); data[1] - angle, deg 0..180.
   *  No data - only the angles. For the calibration: answers after the move (0.5 s, no feedback).
   *  Response: [status (1 - moved, 0 - bad request, busy or no data), pick, table, lift - the last angles sent]
   */
  struct terminal_response_s terminal_response;
  uint8_t angles[GRAIL_SERVOS];
  uint8_t valid = (data_length >= 2 && data[0] < GRAIL_SERVOS);     // any angle 0..255: no limit for the calibration

  if(valid && grail_cmd == GRAIL_CMD_NONE){
    grail_servo_index = data[0];
    grail_servo_target = data[1];
  }
  terminal_response.cmd = BOARD_GRAIL_SERVO_SET_ANGLE;
  terminal_response.data[0] = valid ? WaitTaskCmd(&grail_cmd, &grail_cmd_status, GRAIL_CMD_SERVO, 2000) : 0;
  GrailServoAngles(angles);
  for(uint8_t i = 0; i < GRAIL_SERVOS; ++i)
    terminal_response.data[1 + i] = angles[i];
  terminal_response.data_length = 1 + GRAIL_SERVOS;
  Terminal.SendResponse(&terminal_response);
}

static void PCA9685Scan(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. Checks the PCA9685 expansion board: its bus (GRAIL_PCA9685_I2C, I2C1 for now) is reset, the PCA9685
   *  initialized again, then every
   *  7-bit address 0x08..0x77 is probed by a one-byte register read.
   *  Response: [PCA9685 init status (int8: 0 ok, -2 timeout, -3 no answer, -4 bus error), count, addresses...]
   */
  struct terminal_response_s terminal_response;
  uint8_t value, count = 0;
  int status;

  (void)data;
  (void)data_length;

  vTaskSuspendAll();
  GRAIL_PCA9685_I2C_INIT();     // clears a bus left busy by a cut transfer
  xTaskResumeAll();
  status = GrailPca9685Init();
  for(uint8_t address = 0x08; address <= 0x77 && 2U + count < TERMINAL_MAX_DATA_LENGTH; ++address){
    vTaskSuspendAll();
    if(I2C_Master_Read(GRAIL_PCA9685_I2C, address, 0x00, &value, 1) == I2C_MASTER_OK)
      terminal_response.data[2 + count++] = address;
    xTaskResumeAll();
  }

  terminal_response.cmd = BOARD_PCA9685_SCAN;
  terminal_response.data[0] = (uint8_t)(int8_t)status;
  terminal_response.data[1] = count;
  terminal_response.data_length = 2 + count;
  Terminal.SendResponse(&terminal_response);
}

static void GetImu(uint8_t* data, uint8_t data_length)
{
  /*
   *  Response: [status, ax, ay, az, gx, gy, gz, temp, error, addr] - status 1 if the sensor answers,
   *  then float32 little-endian: acceleration g, angular rate deg/s, temperature deg C,
   *  then int8 last I2C_MASTER_ERROR_* code and the 7-bit address that answered (0 if none).
   */
  struct terminal_response_s terminal_response;
  struct mpu6050_data_s imu;
  float values[7];
  int8_t last_error;
  uint8_t addr;

  (void)data;
  (void)data_length;

  terminal_response.data[0] = IMU_GetData(&imu);
  values[0] = imu.ax;
  values[1] = imu.ay;
  values[2] = imu.az;
  values[3] = imu.gx;
  values[4] = imu.gy;
  values[5] = imu.gz;
  values[6] = imu.temp_c;
  for(uint8_t i = 0; i < 7; i++)
    Word32_ToByte(&values[i], terminal_response.data + 1 + 4*i);
  IMU_GetDiag(&last_error, &addr);
  terminal_response.data[29] = (uint8_t)last_error;
  terminal_response.data[30] = addr;

  terminal_response.cmd = BOARD_GET_IMU;
  terminal_response.data_length = 1 + 4*7 + 2;
  Terminal.SendResponse(&terminal_response);
}

/*  Wall gripper  ------------------------------------------------------------*/

static void WallGripperGetWall(uint8_t* data, uint8_t data_length)
{
  /*
   *  No data. WallGripperTask: both servos (PWM1 / PWM2) open, 2 cm slowly forward, servos closed.
   *  Answers after the sequence: 1 - done, 0 - the base did not get there, timeout or busy.
   */
  (void)data;
  (void)data_length;
  RunWallGripperCmd(BOARD_WALL_GRIPPER_GET_WALL, WALL_GRIPPER_CMD_GET_WALL, 10000);
}

static void WallGripperPutWall(uint8_t* data, uint8_t data_length)
{
  /*  No data. WallGripperTask (PWM1 / PWM2 servos); the sequence is not described yet: answers 0  */
  (void)data;
  (void)data_length;
  RunWallGripperCmd(BOARD_WALL_GRIPPER_PUT_WALL, WALL_GRIPPER_CMD_PUT_WALL, 10000);
}

/*  Debug commands: the API before the box gripper / gun / grail sequences, kept for teleop.py  ---*/

static void ToggleGripper(uint8_t* data, uint8_t data_length)
{
  struct terminal_response_s terminal_response;

  if(data_length >= 1 && gripper_cmd == GRIPPER_CMD_NONE){
    gripper_state = data[0];
    gripper_cmd = GRIPPER_CMD_TOGGLE;
  }

  terminal_response.cmd = BOARD_TOGGLE_GRIPPER;
  terminal_response.data_length = 0;
  
  Terminal.SendResponse(&terminal_response);
}

static void PowerVacuum(uint8_t cmd, const uint32_t outputs[4], uint8_t on, uint8_t default_mask,
                        uint8_t* data, uint8_t data_length)
{
  /*
   *  data[0] - optional mask 0..15, bit i = outputs[i]; no data - default_mask.
   *  Only the selected outputs change, the others keep their state.
   *  Response: [status] - 1 accepted, 0 bad request (nothing changed).
   */
  struct terminal_response_s response;
  uint8_t valid = (data_length == 0) || (data_length == 1 && data[0] <= 0x0F);
  uint8_t mask = data_length ? data[0] : default_mask;
  uint32_t pins = 0;

  for(uint8_t i = 0; valid && i < 4; ++i)
    if(mask & (1U << i)) pins |= outputs[i];
  /* Touches only these loads, never the L6474 reset bits. */
  if(valid && pins){
    if(on) GetHwInstance()->spi_gpo->SetOutputPin(pins);
    else GetHwInstance()->spi_gpo->ResetOutputPin(pins);
  }

  response.cmd = cmd;
  response.data[0] = valid;
  response.data_length = 1;
  Terminal.SendResponse(&response);
}

static void PumpOn(uint8_t* data, uint8_t data_length)
{
  PowerVacuum(BOARD_POWER_ON_PUMPS, pump_outputs, 1, 0x07, data, data_length);
}

static void PumpOff(uint8_t* data, uint8_t data_length)
{
  PowerVacuum(BOARD_POWER_OFF_PUMPS, pump_outputs, 0, 0x0F, data, data_length);
}

static void ValvesOn(uint8_t* data, uint8_t data_length)
{
  PowerVacuum(BOARD_POWER_ON_VALVES, valve_outputs, 1, 0x07, data, data_length);
}

static void ValvesOff(uint8_t* data, uint8_t data_length)
{
  PowerVacuum(BOARD_POWER_OFF_VALVES, valve_outputs, 0, 0x0F, data, data_length);
}

static void SendImpellerResponse(uint8_t cmd, uint8_t status)
{
  struct terminal_response_s terminal_response;

  terminal_response.cmd = cmd;
  terminal_response.data[0] = status;
  terminal_response.data[1] = (uint8_t)Impeller.GetState();
  terminal_response.data[2] = Impeller.GetDuty();
  terminal_response.data[3] = Impeller.GetTargetDuty();
  terminal_response.data_length = 4;
  Terminal.SendResponse(&terminal_response);
}

static void ImpellerOn(uint8_t* data, uint8_t data_length)
{
  /*
   *  data[0] - PWM duty, 0..100 %; no data - keep the set duty.
   *  Turns the impeller on if it is off, otherwise only changes the duty.
   *  Response: [status, state, duty on the pin %, set duty %].
   */
  uint8_t status = 0;

  if((data_length == 0) || (data[0] <= 100)){
    if(data_length >= 1)
      Impeller.SetDuty(data[0]);
    Impeller.TurnOn();
    status = 1;
  }

  SendImpellerResponse(BOARD_IMPELLER_ON, status);
}

static void ImpellerOff(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;

  Impeller.TurnOff();
  SendImpellerResponse(BOARD_IMPELLER_OFF, 1);
}

static void ImpellerGetState(uint8_t* data, uint8_t data_length)
{
  /*  Response: [1, state, duty on the pin %, set duty %]  */
  (void)data;
  (void)data_length;

  SendImpellerResponse(BOARD_IMPELLER_GET_STATE, 1);
}

static void ImpellerSetDuty(uint8_t* data, uint8_t data_length)
{
  /*
   *  data[0] - PWM duty, 0..100 %.
   *  Applied at once while starting or on, otherwise used by the next turn on. No press.
   *  Response: [status, state, duty on the pin %, set duty %].
   */
  uint8_t status = 0;

  if((data_length >= 1) && (data[0] <= 100)){
    Impeller.SetDuty(data[0]);
    status = 1;
  }

  SendImpellerResponse(BOARD_IMPELLER_SET_DUTY, status);
}

static void GrailLiftStep(uint8_t cmd, uint8_t direction, uint8_t* data, uint8_t data_length)
{
  uint8_t status = 0;
  // Rejected only before driver initialization or while a command is pending
  if(data_length == 1 && grail_lift_ready && !grail_lift_cmd){
    grail_lift_step = data[0];
    grail_lift_cmd = direction;

    // grail_gripper_task gives up after 10 s, so the loop ends before this limit
    TickType_t start_time = xTaskGetTickCount();
    while(grail_lift_cmd && (xTaskGetTickCount() - start_time) < pdMS_TO_TICKS(11000)){
      vTaskDelay(10);
    }
    if(!grail_lift_cmd){
      status = grail_lift_status;
    }
  }

  struct terminal_response_s terminal_response;
  terminal_response.cmd = cmd;
  terminal_response.data[0] = status;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void GrailLiftUp(uint8_t* data, uint8_t data_length)
{
  GrailLiftStep(BOARD_GRAIL_LIFT_UP, GRAIL_LIFT_UP, data, data_length);
}

static void GrailLiftDown(uint8_t* data, uint8_t data_length)
{
  GrailLiftStep(BOARD_GRAIL_LIFT_DOWN, GRAIL_LIFT_DOWN, data, data_length);
}

static void ToggleGrailPickGripper(uint8_t* data, uint8_t data_length)
{
  grail_pick_toggle = 1;

  struct terminal_response_s terminal_response;
  terminal_response.cmd = BOARD_TOGGLE_GRAIL_PICK_GRIPPER;
  terminal_response.data[0] = 0x01;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void ToggleGrailShelfGripper(uint8_t* data, uint8_t data_length)
{
  grail_shelf_toggle = 1;

  struct terminal_response_s terminal_response;
  terminal_response.cmd = BOARD_TOGGLE_GRAIL_SHELF_GRIPPER;
  terminal_response.data[0] = 0x01;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void GripperVertical(uint8_t* data, uint8_t data_length)
{
  /*  Height of the box gripper (Stepper 1), mm above the floor: uint16 (or 1 byte from the older tools)  */
  if(data_length >= 1 && gripper_cmd == GRIPPER_CMD_NONE){
    if(data_length >= 2)
      ByteTo_Word16(data, &gripper_height);
    else
      gripper_height = data[0];
  }
  RunGripperCmd(BOARD_GRIPPER_VERTICAL, (data_length >= 1) ? GRIPPER_CMD_VERTICAL : GRIPPER_CMD_NONE, 7000);
}

static void ToggleCursor(uint8_t* data, uint8_t data_length)
{
  /*  data[0] - 1 horizontal, 0 vertical  */
  if(data_length >= 1 && gripper_cmd == GRIPPER_CMD_NONE)
    cursor_pos = data[0];
  RunCursorCmd(BOARD_TOGGLE_CURSOR, (data_length >= 1) ? GRIPPER_CMD_CURSOR : GRIPPER_CMD_NONE);
}

static void SlideGripper(uint8_t* data, uint8_t data_length)
{
  /*  data[0..3] - position along the rack, mm (int32) from its middle, within +-75 mm  */
  if(data_length >= 4 && gripper_cmd == GRIPPER_CMD_NONE)
    ByteTo_Word32(data, &rack_distance_mm);
  RunGripperCmd(BOARD_GRIPPER_SLIDE, (data_length >= 4) ? GRIPPER_CMD_SLIDE : GRIPPER_CMD_NONE, 8000);
}

static void RunMagazineCmd(uint8_t terminal_cmd, uint8_t cmd, uint32_t timeout_ms)
{
  uint8_t status = 0;

  if(cmd != MAGAZINE_CMD_NONE && magazine_cmd == MAGAZINE_CMD_NONE){
    magazine_cmd = cmd;

    TickType_t start_time = xTaskGetTickCount();
    while(magazine_cmd != MAGAZINE_CMD_NONE && (xTaskGetTickCount() - start_time) < pdMS_TO_TICKS(timeout_ms)){
      vTaskDelay(10);
    }
    if(magazine_cmd == MAGAZINE_CMD_NONE){
      status = magazine_cmd_status;
    }
  }

  struct terminal_response_s terminal_response;
  terminal_response.cmd = terminal_cmd;
  terminal_response.data[0] = status;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void MagazineSetAngle(uint8_t* data, uint8_t data_length)
{
  /*  data[0..1] - angle, deg (uint16, 0..180)  */
  uint16_t angle = 0;
  uint8_t valid = 0;

  if(data_length >= 2){
    ByteTo_Word16(data, &angle);
    valid = (angle <= MAGAZINE_MAX_ANGLE);
  }
  if(valid && magazine_cmd == MAGAZINE_CMD_NONE)
    magazine_target = angle;
  RunMagazineCmd(BOARD_MAGAZINE_SET_ANGLE, valid ? MAGAZINE_CMD_MOVE : MAGAZINE_CMD_NONE, 4500);
}

static void MagazineGetAngle(uint8_t* data, uint8_t data_length)
{
  /*  Response: [0, angle deg (uint16)] - the last angle sent to the servo, it has no position feedback  */
  uint16_t angle = magazine_angle;
  struct terminal_response_s terminal_response;

  (void)data;
  (void)data_length;

  terminal_response.cmd = BOARD_MAGAZINE_GET_ANGLE;
  terminal_response.data[0] = 0;
  Word16_ToByte(&angle, &terminal_response.data[1]);
  terminal_response.data_length = 3;
  Terminal.SendResponse(&terminal_response);
}

static void MagazineRelease(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;
  RunMagazineCmd(BOARD_MAGAZINE_RELEASE, MAGAZINE_CMD_RELEASE, 500);
}

static void BoxGripperHome(uint8_t* data, uint8_t data_length)
{
  /*  No data. Up to the upper limit switch, then the start height. Answers after: 1 - done, 0 - not found, busy  */
  (void)data;
  (void)data_length;
  RunGripperCmd(BOARD_BOX_GRIPPER_HOME, GRIPPER_CMD_HOME, 30000);
}

static void BoxGripperGetState(uint8_t* data, uint8_t data_length)
{
  /*  Response: [upper switch pressed, height homed, height mm above the floor (int16),
   *  rack switch pressed, rack homed]. Nothing moves  */
  struct terminal_response_s terminal_response;
  int16_t height = BoxGripperHeightMm();

  (void)data;
  (void)data_length;

  terminal_response.cmd = BOARD_BOX_GRIPPER_GET_STATE;
  terminal_response.data[0] = BoxGripperTopSwitchPressed();
  terminal_response.data[1] = BoxGripperHomed();
  Word16_ToByte(&height, &terminal_response.data[2]);
  terminal_response.data[4] = BoxGripperSlideSwitchPressed();
  terminal_response.data[5] = BoxGripperSlideHomed();
  terminal_response.data_length = 6;
  Terminal.SendResponse(&terminal_response);
}

static void GetLimitSwitches(uint8_t* data, uint8_t data_length)
{
  /*
   *  Response: [enabled mask: bit 0 box gripper top, 1 rack, 2 grail lifts; box gripper top, rack,
   *  grail stepper lift top, grail servo lift top,
   *  box height homed, rack homed, grail stepper lift homed, grail servo lift homed]. 1 - pressed / homed.
   *  The inputs are read whatever the *_SWITCH_ENABLED flags are; nothing moves
   */
  struct terminal_response_s terminal_response;

  (void)data;
  (void)data_length;

  terminal_response.cmd = BOARD_GET_LIMIT_SWITCHES;
  terminal_response.data[0] = (BOX_GRIPPER_TOP_SWITCH_ENABLED ? 1 : 0) | (BOX_GRIPPER_SLIDE_SWITCH_ENABLED ? 2 : 0)
                              | (GRAIL_TOP_SWITCH_ENABLED ? 4 : 0) | (GRAIL_SERVO_LIFT_SWITCH_ENABLED ? 8 : 0);
  terminal_response.data[1] = BoxGripperTopSwitchPressed();
  terminal_response.data[2] = BoxGripperSlideSwitchPressed();
  terminal_response.data[3] = GrailTopSwitchPressed();
  terminal_response.data[4] = GrailServoLiftSwitchPressed();
  terminal_response.data[5] = BoxGripperHomed();
  terminal_response.data[6] = BoxGripperSlideHomed();
  terminal_response.data[7] = grail_lift_homed;
  terminal_response.data[8] = GrailServoLiftHomed();
  terminal_response.data_length = 9;
  Terminal.SendResponse(&terminal_response);
}

/* Slider calibration (./calibrate_slider.sh): runs one rack request in BoxGripperTask, then answers
   [status, pinion angle, left end angle, right end angle (int32 deg), last angle read (uint16)] */
static void RackAnswer(uint8_t terminal_cmd, uint8_t cmd)
{
  struct terminal_response_s terminal_response;
  int32_t position, left, right;
  uint16_t raw;

  terminal_response.cmd = terminal_cmd;
  terminal_response.data[0] = WaitTaskCmd(&gripper_cmd, &gripper_cmd_status, cmd, 6000);
  BoxGripperRackState(&position, &left, &right, &raw);
  Word32_ToByte(&position, &terminal_response.data[1]);
  Word32_ToByte(&left, &terminal_response.data[5]);
  Word32_ToByte(&right, &terminal_response.data[9]);
  Word16_ToByte(&raw, &terminal_response.data[13]);
  terminal_response.data_length = 15;
  Terminal.SendResponse(&terminal_response);
}

static void RackJog(uint8_t* data, uint8_t data_length)
{
  /*  data[0..1] - int16 pinion deg, the sign as the pinion angle  */
  if(data_length >= 2 && gripper_cmd == GRIPPER_CMD_NONE)
    ByteTo_Word16(data, &rack_jog_deg);
  RackAnswer(BOARD_RACK_JOG, (data_length >= 2) ? GRIPPER_CMD_RACK_JOG : GRIPPER_CMD_NONE);
}

static void RackGet(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;
  RackAnswer(BOARD_RACK_GET, GRIPPER_CMD_RACK_READ);
}

static void RackSetLimit(uint8_t* data, uint8_t data_length)
{
  /*  data[0] - 0: the pinion angle here is the left end, 1: the right end  */
  if(data_length >= 1 && gripper_cmd == GRIPPER_CMD_NONE)
    rack_limit_side = data[0];
  RackAnswer(BOARD_RACK_SET_LIMIT, (data_length >= 1) ? GRIPPER_CMD_RACK_SET_LIMIT : GRIPPER_CMD_NONE);
}

void (*terminal_cmd_handlers[TERMINAL_CMD_TABLE_SIZE])(uint8_t* data, uint8_t data_length) = {[BOARD_PING] = Ping,
                                                                                              [BOARD_EMERGENCY_STOP] = EmergencyStop,
                                                                                              [BOARD_AX_GET_ANGLE] = AX_GetAngle,
                                                                                              [BOARD_AX_SET_ANGLE] = AX_SetAngle,
                                                                                              [BOARD_SET_SPEED] = SetRobotSpeed,
                                                                                              [BOARD_GET_SPEED] = GetRobotSpeed,
                                                                                              [BOARD_SET_COORD] = SetRobotCoord,
                                                                                              [BOARD_GET_COORD] = GetRobotCoord,
                                                                                              [BOARD_GET_BATTERY_STATE] = GetBatteryState,
                                                                                              [BOARD_SET_BMS_CALIBRATION_VALUE] = Set_BMS_CalibrationValue,
                                                                                              [BOARD_BOX_GRIPPER_GET_WALL] = BoxGripperGetWall,
                                                                                              [BOARD_BOX_GRIPPER_PUT_WALL] = BoxGripperPutWall,
                                                                                              [BOARD_BOX_GRIPPER_TURN_ON_PUMPS] = BoxGripperTurnOnPumps,
                                                                                              [BOARD_BOX_GRIPPER_TURN_OFF_PUMPS] = BoxGripperTurnOffPumps,
                                                                                              [BOARD_BOX_GRIPPER_ROTATE] = BoxGripperRotate,
                                                                                              [BOARD_BOX_GRIPPER_BUILD_DOOR] = BoxGripperBuildDoor,
                                                                                              [BOARD_BOX_GRIPPER_UP] = BoxGripperUp,
                                                                                              [BOARD_BOX_GRIPPER_DOWN] = BoxGripperDown,
                                                                                              [BOARD_GUN_FIRE] = GunFire,
                                                                                              [BOARD_GRAIL_GRIPPER_PLACE_GRAIL] = GrailGripperPlaceGrail,
                                                                                              [BOARD_GET_IMU] = GetImu,
                                                                                              [BOARD_WALL_GRIPPER_GET_WALL] = WallGripperGetWall,
                                                                                              [BOARD_WALL_GRIPPER_PUT_WALL] = WallGripperPutWall,
                                                                                              [BOARD_TOGGLE_GRIPPER] = ToggleGripper,
                                                                                              [BOARD_POWER_ON_PUMPS] = PumpOn,
                                                                                              [BOARD_POWER_OFF_PUMPS] = PumpOff,
                                                                                              [BOARD_IMPELLER_ON] = ImpellerOn,
                                                                                              [BOARD_IMPELLER_OFF] = ImpellerOff,
                                                                                              [BOARD_IMPELLER_GET_STATE] = ImpellerGetState,
                                                                                              [BOARD_IMPELLER_SET_DUTY] = ImpellerSetDuty,
                                                                                              [BOARD_TOGGLE_GRAIL_PICK_GRIPPER] = ToggleGrailPickGripper,
                                                                                              [BOARD_TOGGLE_GRAIL_SHELF_GRIPPER] = ToggleGrailShelfGripper,
                                                                                              [BOARD_GRAIL_LIFT_UP] = GrailLiftUp,
                                                                                              [BOARD_GRAIL_LIFT_DOWN] = GrailLiftDown,
                                                                                              [BOARD_GRIPPER_VERTICAL] = GripperVertical,
                                                                                              [BOARD_TOGGLE_CURSOR] = ToggleCursor,
                                                                                              [BOARD_GRIPPER_SLIDE] = SlideGripper,
                                                                                              [BOARD_POWER_ON_VALVES] = ValvesOn,
                                                                                              [BOARD_POWER_OFF_VALVES] = ValvesOff,
                                                                                              [BOARD_MAGAZINE_SET_ANGLE] = MagazineSetAngle,
                                                                                              [BOARD_MAGAZINE_GET_ANGLE] = MagazineGetAngle,
                                                                                              [BOARD_MAGAZINE_RELEASE] = MagazineRelease,
                                                                                              [BOARD_BOX_GRIPPER_HOME] = BoxGripperHome,
                                                                                              [BOARD_BOX_GRIPPER_GET_STATE] = BoxGripperGetState,
                                                                                              [BOARD_GET_LIMIT_SWITCHES] = GetLimitSwitches,
                                                                                              [BOARD_RACK_JOG] = RackJog,
                                                                                              [BOARD_RACK_GET] = RackGet,
                                                                                              [BOARD_RACK_SET_LIMIT] = RackSetLimit,
                                                                                              [BOARD_GRAIL_SERVO_SET_ANGLE] = GrailServoSetAngle,
                                                                                              [BOARD_PCA9685_SCAN] = PCA9685Scan
                                                                                            };

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
