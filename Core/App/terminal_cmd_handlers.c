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
#include "bench_control.h"

extern uint8_t gripper_state;
extern volatile uint8_t gripper_cmd;
extern volatile uint8_t gripper_cmd_status;
extern uint8_t gripper_height;
extern uint8_t cursor_pos;
extern int32_t rack_distance_mm;
extern volatile uint8_t grail_pick_toggle;
extern volatile uint8_t grail_shelf_toggle;
extern volatile uint8_t grail_lift_cmd;
extern volatile uint8_t grail_lift_step;
extern volatile uint8_t grail_lift_status;
extern volatile uint8_t grail_lift_ready;


static void Ping(uint8_t* data, uint8_t data_length)
{
  /* Ping must not toggle any actuator output. */

  struct terminal_response_s terminal_response;

  terminal_response.cmd = BOARD_PING;
  terminal_response.data_length = 0;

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

/* Same output assignment and mask bit order as lymunt-2026.
   Both historical gripper IDs refer to the same physical vacuum outputs. */
static void SetVacuumMask(uint8_t mask, uint8_t valves)
{
  const uint32_t pumps[4] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3,
                             SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_7};
  const uint32_t valve_pins[4] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4,
                                 SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_8};
  const uint32_t* pins = valves ? valve_pins : pumps;
  uint32_t selected = 0, unselected = 0;
  for(uint8_t i = 0; i < 4; ++i){
    if(mask & (1U << i)) selected |= pins[i];
    else unselected |= pins[i];
  }
  /* Do not briefly energize unselected loads, or touch L6474 reset bits. */
  GetHwInstance()->spi_gpo->ResetOutputPin(unselected);
  GetHwInstance()->spi_gpo->SetOutputPin(selected);
}

static void PumpOn(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;
  SetVacuumMask(0x07, 0);  /* Three demo pumps: PO1, PO3, PO5. */
  struct terminal_response_s response;
  response.cmd = BOARD_POWER_ON_PUMP;
  response.data_length = 0;
  Terminal.SendResponse(&response);
}

static void PumpOff(uint8_t* data, uint8_t data_length)
{
  (void)data;
  (void)data_length;
  SetVacuumMask(0, 0);
  struct terminal_response_s response;
  response.cmd = BOARD_POWER_OFF_PUMP;
  response.data_length = 0;
  Terminal.SendResponse(&response);
}

static void SetVacuum(uint8_t cmd, uint8_t valves, uint8_t* data, uint8_t data_length)
{
  uint8_t valid = data_length == 2 && (data[0] == 1 || data[0] == 2) && data[1] <= 0x0F;
  if(valid) SetVacuumMask(data[1], valves);
  struct terminal_response_s response;
  response.cmd = cmd;
  response.data[0] = valid;
  response.data_length = 1;
  Terminal.SendResponse(&response);
}

static void TogglePumps(uint8_t* data, uint8_t data_length)
{
  SetVacuum(BOARD_TOGGLE_PUMPS, 0, data, data_length);
}

static void ToggleValves(uint8_t* data, uint8_t data_length)
{
  SetVacuum(BOARD_TOGGLE_VALVES, 1, data, data_length);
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

/* data[0] - travel, mm. Response after the move: 1 - moved, 0 - fault, timeout or busy */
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

/* Runs one gripper_task request and waits for it. Response: 1 - done, 0 - failed, timeout or busy */
static void RunGripperCmd(uint8_t terminal_cmd, uint8_t cmd, uint32_t timeout_ms)
{
  uint8_t status = 0;

  if(gripper_cmd == GRIPPER_CMD_NONE){
    gripper_cmd = cmd;

    TickType_t start_time = xTaskGetTickCount();
    while(gripper_cmd != GRIPPER_CMD_NONE && (xTaskGetTickCount() - start_time) < pdMS_TO_TICKS(timeout_ms)){
      vTaskDelay(10);
    }
    if(gripper_cmd == GRIPPER_CMD_NONE){
      status = gripper_cmd_status;
    }
  }

  struct terminal_response_s terminal_response;
  terminal_response.cmd = terminal_cmd;
  terminal_response.data[0] = status;
  terminal_response.data_length = 1;
  Terminal.SendResponse(&terminal_response);
}

static void GripperVertical(uint8_t* data, uint8_t data_length)
{
  /*  data[0] - height, mm from the power-on position (Stepper 1)  */
  if(data_length >= 1 && gripper_cmd == GRIPPER_CMD_NONE)
    gripper_height = data[0];
  RunGripperCmd(BOARD_GRIPPER_VERTICAL, (data_length >= 1) ? GRIPPER_CMD_VERTICAL : GRIPPER_CMD_NONE, 5000);
}

static void ToggleCursor(uint8_t* data, uint8_t data_length)
{
  /*  data[0] - 1 horizontal, 0 vertical  */
  if(data_length >= 1 && gripper_cmd == GRIPPER_CMD_NONE)
    cursor_pos = data[0];
  RunGripperCmd(BOARD_TOGGLE_CURSOR, (data_length >= 1) ? GRIPPER_CMD_CURSOR : GRIPPER_CMD_NONE, 2000);
}

static void SlideGripper(uint8_t* data, uint8_t data_length)
{
  /*  data[0..3] - distance along the rack, mm (int32) from the start position  */
  if(data_length >= 4 && gripper_cmd == GRIPPER_CMD_NONE)
    ByteTo_Word32(data, &rack_distance_mm);
  RunGripperCmd(BOARD_GRIPPER_SLIDE, (data_length >= 4) ? GRIPPER_CMD_SLIDE : GRIPPER_CMD_NONE, 2000);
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

static void BenchReply(uint8_t cmd, uint8_t result)
{
  struct terminal_response_s response;
  response.cmd = cmd;
  response.data[0] = result;
  response.data_length = 1;
  Terminal.SendResponse(&response);
}

static void BenchStatusCmd(uint8_t* data, uint8_t length)
{
  (void)data;
  if (length != 0) { BenchReply(BOARD_BENCH_STATUS, BENCH_INVALID); return; }
  struct bench_state_s state;
  BenchGetState(&state);
  struct terminal_response_s response;
  response.cmd = BOARD_BENCH_STATUS;
  memcpy(response.data, "EBT1", 4);
  response.data[4] = 4;
  response.data[5] = state.ready;
  response.data[6] = state.device;
  response.data[7] = state.phase;
  response.data[8] = state.result;
  Word32_ToByte(&state.value, response.data + 9);
  Word16_ToByte(&state.sequence, response.data + 13);
  response.data_length = 15;
  Terminal.SendResponse(&response);
}

static void BenchRunCmd(uint8_t* data, uint8_t length)
{
  int32_t value;
  uint16_t duration;
  if (length != 7) { BenchReply(BOARD_BENCH_RUN, BENCH_INVALID); return; }
  ByteTo_Word32(data + 1, &value);
  ByteTo_Word16(data + 5, &duration);
  BenchReply(BOARD_BENCH_RUN, BenchSubmit(data[0], value, duration));
}

static void BenchJogCmd(uint8_t* data, uint8_t length)
{
  int32_t value;
  if (length != 5) { BenchReply(BOARD_BENCH_JOG, BENCH_INVALID); return; }
  ByteTo_Word32(data + 1, &value);
  BenchReply(BOARD_BENCH_JOG, BenchJog(data[0], value));
}

static void BenchProbeCmd(uint8_t* data, uint8_t length)
{
  if (length != 2) { BenchReply(BOARD_BENCH_PROBE, BENCH_INVALID); return; }
  struct terminal_response_s response;
  response.cmd = BOARD_BENCH_PROBE;
  response.data[0] = BenchProbe(data[0], data[1], &response.data[1]);
  response.data_length = 2;
  Terminal.SendResponse(&response);
}

static void BenchOutputsCmd(uint8_t* data, uint8_t length)
{
  BenchReply(BOARD_BENCH_OUTPUTS, length == 6 ? BenchSetOutputs(data) : BENCH_INVALID);
}

static void BenchHeartbeatCmd(uint8_t* data, uint8_t length)
{
  (void)data;
  if (length != 0) { BenchReply(BOARD_BENCH_HEARTBEAT, BENCH_INVALID); return; }
  BenchHeartbeat();
  BenchReply(BOARD_BENCH_HEARTBEAT, BENCH_OK);
}

static void BenchStopCmd(uint8_t* data, uint8_t length)
{
  (void)data;
  if (length != 0) { BenchReply(BOARD_BENCH_STOP, BENCH_INVALID); return; }
  BenchStop();
  BenchReply(BOARD_BENCH_STOP, BENCH_OK); /* scheduled, status confirms completion */
}

static void BenchReadCmd(uint8_t* data, uint8_t length)
{
  if (length != 1) { BenchReply(BOARD_BENCH_READ, BENCH_INVALID); return; }
  struct terminal_response_s response;
  int32_t value = 0, extra = 0;
  response.cmd = BOARD_BENCH_READ;
  response.data[0] = BenchRead(data[0], &value, &extra);
  Word32_ToByte(&value, response.data + 1);
  Word32_ToByte(&extra, response.data + 5);
  response.data_length = 9;
  Terminal.SendResponse(&response);
}

static void ControlStatusCmd(uint8_t* data, uint8_t length)
{
  (void)data;
  if (length) { BenchReply(BOARD_CONTROL_STATUS, BENCH_INVALID); return; }
  struct control_state_s state;
  ControlGetState(&state);
  struct terminal_response_s response;
  response.cmd = BOARD_CONTROL_STATUS;
  memcpy(response.data, "EBM1", 4);
  response.data[4] = 2; response.data[5] = state.ready;
  Word32_ToByte(&state.active, response.data + 6);
  Word32_ToByte(&state.faults, response.data + 10);
  response.data[14] = state.last_device; response.data[15] = state.result;
  response.data[16] = state.stopping; response.data_length = 17;
  Terminal.SendResponse(&response);
}

static void ControlSetCmd(uint8_t* data, uint8_t length)
{
  int32_t value;
  if (length != 5) { BenchReply(BOARD_CONTROL_SET, BENCH_INVALID); return; }
  ByteTo_Word32(data + 1, &value);
  BenchReply(BOARD_CONTROL_SET, ControlSet(data[0], value));
}

static void ControlJogCmd(uint8_t* data, uint8_t length)
{
  int32_t value;
  if (length != 5) { BenchReply(BOARD_CONTROL_JOG, BENCH_INVALID); return; }
  ByteTo_Word32(data + 1, &value);
  BenchReply(BOARD_CONTROL_JOG, ControlJog(data[0], value));
}

static void ControlDriveCmd(uint8_t* data, uint8_t length)
{
  int16_t forward, left, rotate;
  if (length != 6) { BenchReply(BOARD_CONTROL_DRIVE, BENCH_INVALID); return; }
  ByteTo_Word16(data, &forward); ByteTo_Word16(data + 2, &left); ByteTo_Word16(data + 4, &rotate);
  BenchReply(BOARD_CONTROL_DRIVE, ControlDrive(forward, left, rotate));
}

static void ControlStopCmd(uint8_t* data, uint8_t length)
{
  if (length != 1) { BenchReply(BOARD_CONTROL_STOP, BENCH_INVALID); return; }
  if (!data[0]) { BenchStop(); BenchReply(BOARD_CONTROL_STOP, BENCH_OK); }
  else BenchReply(BOARD_CONTROL_STOP, ControlStop(data[0]));
}

void (*terminal_cmd_handlers[TERMINAL_CMD_TABLE_SIZE])(uint8_t* data, uint8_t data_length) = {[BOARD_PING] = Ping,
                                                                                              [BOARD_AX_GET_ANGLE] = AX_GetAngle,
                                                                                              [BOARD_AX_SET_ANGLE] = AX_SetAngle,
                                                                                              [BOARD_SET_SPEED] = SetRobotSpeed,
                                                                                              [BOARD_GET_SPEED] = GetRobotSpeed,
                                                                                              [BOARD_SET_COORD] = SetRobotCoord,
                                                                                              [BOARD_GET_COORD] = GetRobotCoord,
                                                                                              [BOARD_GET_BATTERY_STATE] = GetBatteryState,
                                                                                              [BOARD_SET_BMS_CALIBRATION_VALUE] = Set_BMS_CalibrationValue,
                                                                                              [BOARD_TOGGLE_GRIPPER] = ToggleGripper,
                                                                                              [BOARD_TOGGLE_PUMPS] = TogglePumps,
                                                                                              [BOARD_TOGGLE_VALVES] = ToggleValves,
                                                                                              [BOARD_POWER_ON_PUMP] = PumpOn,
                                                                                              [BOARD_POWER_OFF_PUMP] = PumpOff,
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
                                                                                              [BOARD_GET_IMU] = GetImu,
                                                                                              [BOARD_BENCH_STATUS] = BenchStatusCmd,
                                                                                              [BOARD_BENCH_RUN] = BenchRunCmd,
                                                                                              [BOARD_BENCH_HEARTBEAT] = BenchHeartbeatCmd,
                                                                                              [BOARD_BENCH_STOP] = BenchStopCmd,
                                                                                              [BOARD_BENCH_READ] = BenchReadCmd,
                                                                                              [BOARD_BENCH_JOG] = BenchJogCmd,
                                                                                              [BOARD_BENCH_PROBE] = BenchProbeCmd,
                                                                                              [BOARD_BENCH_OUTPUTS] = BenchOutputsCmd,
                                                                                              [BOARD_CONTROL_STATUS] = ControlStatusCmd,
                                                                                              [BOARD_CONTROL_SET] = ControlSetCmd,
                                                                                              [BOARD_CONTROL_JOG] = ControlJogCmd,
                                                                                              [BOARD_CONTROL_DRIVE] = ControlDriveCmd,
                                                                                              [BOARD_CONTROL_STOP] = ControlStopCmd
                                                                                            };

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
