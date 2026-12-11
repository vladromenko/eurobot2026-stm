#!/usr/bin/env python3
"""Compile the actual bench controller on the host; all hardware IO is simulated."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
STUBS = r'''
#ifndef BENCH_TEST_STUBS
#define BENCH_TEST_STUBS
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <setjmp.h>
#include <string.h>
#include "bench_control.h"
#include "spi_gpo_defines.h"
typedef uint32_t TickType_t;
typedef uint32_t StackType_t;
typedef uint32_t UBaseType_t;
typedef void* TaskHandle_t;
typedef int StaticTask_t;
struct os_task_base_s {void(*CreateTask)(UBaseType_t);TaskHandle_t(*GetTaskHandle)(void);};
#define pdMS_TO_TICKS(x) (x)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
static TickType_t ticks;
static uint8_t boot_probe, delay_count, stall, bus_error, ping_error, cancel_on_ping;
static uint8_t cancel_on_speed, cancel_on_goal;
static uint8_t concurrent_mode, blower_duty, blower_state;
static uint32_t physical_mask;
static uint32_t enabled_device, enable_calls, stop_calls, reads, goal_writes, base_mode;
static int32_t positions[4], motor_speed[3], angles[3];
static int lock_owner=-1;
static jmp_buf boot_exit;
static TickType_t xTaskGetTickCount(void){return ticks;}
static void vTaskDelay(uint32_t ms){ticks+=ms;if(boot_probe && ++delay_count==2)longjmp(boot_exit,1);}
static TaskHandle_t xTaskCreateStatic(void(*fn)(void*),const char* name,uint32_t stack,void* arg,UBaseType_t priority,StackType_t* buffer,StaticTask_t* control){
 (void)fn;(void)name;(void)stack;(void)arg;(void)priority;(void)buffer;(void)control;return (void*)1;
}
typedef int USART_TypeDef;
static int usart3,usart6;
#define USART3 (&usart3)
#define USART6 (&usart6)
#include "bus_device.h"
static const struct bus_device_s devices[]={{USART6,0x22},{USART6,0x21},{USART6,0x23},{0,0x11},{USART3,103},{USART3,102},{USART3,13},{USART3,106},{USART3,8}};
enum l6474h_motor_s{STEPPER_MOTOR_1,STEPPER_MOTOR_2,STEPPER_MOTOR_3,STEPPER_MOTOR_4};
enum pwm_output_e{PWM_OUTPUT_1,PWM_OUTPUT_2,PWM_OUTPUT_3,PWM_OUTPUT_4,PWM_OUTPUT_5,PWM_OUTPUT_6};
uint32_t SPI_GPO_REG;
static void activate(uint32_t device){if(base_mode && device<=3)device=base_mode;if(!concurrent_mode)assert(enabled_device==0 || enabled_device==base_mode);enabled_device=device;physical_mask|=1u<<(device-1);enable_calls++;}
static void deactivate(uint32_t device){physical_mask&=~(1u<<(device-1));if(enabled_device==device)enabled_device=0;}
static void StopAllActuators(void){SPI_GPO_REG=0;enabled_device=0;physical_mask=0;blower_state=0;stop_calls++;}
static int maxon_index(uint8_t id){return id==0x22?0:id==0x21?1:2;}
static uint8_t ping(USART_TypeDef* u,uint8_t id){(void)id;assert(u==USART3||u==USART6);reads++;if(cancel_on_ping)BenchStop();return bus_error|ping_error;}
static void maxon_enable(USART_TypeDef* u,uint8_t id){assert(u==USART6);activate(1+maxon_index(id));}
static void set_tpm(USART_TypeDef* u,uint8_t id,int32_t v){assert(u==USART6);motor_speed[maxon_index(id)]=v;}
static void maxon_disable(USART_TypeDef* u,uint8_t id){assert(u==USART6);deactivate(1+maxon_index(id));}
static void MaxonsStop(void){for(int i=0;i<3;i++)set_tpm(USART6,devices[i].id,0);}
static void MaxonsDisable(void){for(int i=0;i<3;i++)maxon_disable(USART6,devices[i].id);}
static void MaxonsEnable(void){for(int i=0;i<3;i++)maxon_enable(USART6,devices[i].id);}
struct speed_s{float dx,dy,dphi;};
static struct speed_s base_speed;
static void base_set(struct speed_s* s){base_speed=*s;}
static const struct {void(*SetSpeed)(struct speed_s*);} Odometry={base_set};
static void matrix_init(void){}
static const struct {void(*MatrixInit)(void);} Kinematics={matrix_init};
static uint8_t get_tpm(USART_TypeDef* u,uint8_t id,int32_t* v){assert(u==USART6);*v=motor_speed[maxon_index(id)];reads++;return bus_error;}
static uint8_t get_ticks(USART_TypeDef* u,uint8_t id,int32_t* v){(void)id;assert(u==USART6);*v=123;reads++;return bus_error;}
static void set_pin(uint32_t pin){
 const uint32_t pins[]={SPI_POWER_OUTPUT_1,SPI_POWER_OUTPUT_3,SPI_POWER_OUTPUT_5,SPI_POWER_OUTPUT_2,SPI_POWER_OUTPUT_4,SPI_POWER_OUTPUT_6};
 unsigned i;for(i=0;i<6;i++)if(pins[i]==pin)break;if(pin==SPI_POWER_OUTPUT_9)i=2;assert(i<6);SPI_GPO_REG|=pin;activate(4+i);
}
static void reset_pin(uint32_t pin){
 const uint32_t pins[]={SPI_POWER_OUTPUT_1,SPI_POWER_OUTPUT_3,SPI_POWER_OUTPUT_5,SPI_POWER_OUTPUT_2,SPI_POWER_OUTPUT_4,SPI_POWER_OUTPUT_6};
 SPI_GPO_REG&=~pin;for(unsigned i=0;i<6;i++)if(pin==pins[i])deactivate(4+i);
}
static uint32_t pulse[2];
static void set_pulse(enum pwm_output_e out,uint32_t v){assert(out==PWM_OUTPUT_5||out==PWM_OUTPUT_6);pulse[out-PWM_OUTPUT_5]=v;}
static void pwm_enable(enum pwm_output_e out){assert(pulse[out-PWM_OUTPUT_5]>=(out==PWM_OUTPUT_6?500:1));activate(out==PWM_OUTPUT_6?11:12);}
static void pwm_disable(enum pwm_output_e out){deactivate(out==PWM_OUTPUT_6?11:12);}
#define GPIOA 1
#define PWM5_PA0 1
#define PWM6_PA1 2
static void LL_GPIO_ResetOutputPin(int port,uint32_t pins){assert(port==GPIOA && (pins==1||pins==2));}
static uint8_t lock(enum l6474h_motor_s m){if(lock_owner>=0)return 0;lock_owner=m;return 1;}
static void unlock(enum l6474h_motor_s m){assert(lock_owner==(int)m);lock_owner=-1;}
static void motor_init(enum l6474h_motor_s m){assert(m==STEPPER_MOTOR_1||m==STEPPER_MOTOR_2);}
static int32_t position(enum l6474h_motor_s m){return positions[m];}
static void stepper_enable(enum l6474h_motor_s m){activate(m==STEPPER_MOTOR_1?13:14);}
static void stepper_off(enum l6474h_motor_s m){deactivate(m==STEPPER_MOTOR_1?13:14);}
static void move(enum l6474h_motor_s m,int32_t target,uint32_t edge,uint32_t work,uint32_t ramp){assert(edge==32 && work==(m==STEPPER_MOTOR_1?10:6) && ramp==300);if(!stall)positions[m]=target;}
static uint32_t motor_status(enum l6474h_motor_s m){(void)m;return 0;}
static void current(enum l6474h_motor_s m,float value){assert(m==STEPPER_MOTOR_1&&(value==320||value==1100));}
static int dx_index(uint8_t id){assert(id==13||id==106||id==8);return id==13?0:id==106?1:2;}
static void dx_speed(USART_TypeDef* u,uint8_t id,int16_t speed){assert(u==USART3 && dx_index(id)>=0 && speed==150);goal_writes=0;if(cancel_on_speed)BenchStop();}
static void dx_goal(USART_TypeDef* u,uint8_t id,uint16_t goal){assert(u==USART3);if(!stall)angles[dx_index(id)]=goal;goal_writes++;if(cancel_on_goal)BenchStop();}
static void dx_enable(USART_TypeDef* u,uint8_t id){assert(u==USART3 && goal_writes==1);activate(id==13?15:id==106?16:20);}
static void dx_disable(USART_TypeDef* u,uint8_t id){assert(u==USART3);deactivate(id==13?15:id==106?16:20);}
static uint8_t dx_angle(USART_TypeDef* u,uint8_t id,uint16_t* value){assert(u==USART3);*value=angles[dx_index(id)];reads++;return bus_error;}
static uint8_t dx_load(USART_TypeDef* u,uint8_t id,int16_t* value){assert(u==USART3 && dx_index(id)>=0);*value=0;reads++;return bus_error;}
static const struct {uint8_t(*Ping)(USART_TypeDef*,uint8_t);void(*Set_TPM)(USART_TypeDef*,uint8_t,int32_t);void(*Enable)(USART_TypeDef*,uint8_t);uint8_t(*Get_TPM)(USART_TypeDef*,uint8_t,int32_t*);uint8_t(*GetTotalTicks)(USART_TypeDef*,uint8_t,int32_t*);void(*Disable)(USART_TypeDef*,uint8_t);} maxon={ping,set_tpm,maxon_enable,get_tpm,get_ticks,maxon_disable};
static const struct {void(*SetOutputPin)(uint32_t);void(*ResetOutputPin)(uint32_t);} spi={set_pin,reset_pin};
static const struct {void(*SetOutput_CC)(enum pwm_output_e,uint32_t);void(*Enable)(enum pwm_output_e);void(*Disable)(enum pwm_output_e);} pwm={set_pulse,pwm_enable,pwm_disable};
static const struct {uint32_t(*GetStatus)(enum l6474h_motor_s);void(*SetCurrentLimit_mA)(enum l6474h_motor_s,float);} l6474={motor_status,current};
static const struct {uint8_t(*Ping)(USART_TypeDef*,uint8_t);void(*SetMovingSpeed)(USART_TypeDef*,uint8_t,int16_t);void(*SetAngle)(USART_TypeDef*,uint8_t,uint16_t);void(*TorqueEnable)(USART_TypeDef*,uint8_t);uint8_t(*GetAngle)(USART_TypeDef*,uint8_t,uint16_t*);uint8_t(*GetPresentLoad)(USART_TypeDef*,uint8_t,int16_t*);void(*TorqueDisable)(USART_TypeDef*,uint8_t);} dx={ping,dx_speed,dx_goal,dx_enable,dx_angle,dx_load,dx_disable};
struct hw_instance_s{const typeof(maxon)* maxon;const typeof(spi)* spi_gpo;const typeof(pwm)* pwm;const typeof(l6474)* l6474h;const typeof(dx)* dynamixel_ax;const struct bus_device_s* bus_devices;};
static const struct hw_instance_s hw={&maxon,&spi,&pwm,&l6474,&dx,devices};
static const struct hw_instance_s* GetHwInstance(void){return &hw;}
static const struct {uint8_t(*TryLock)(enum l6474h_motor_s);void(*Unlock)(enum l6474h_motor_s);void(*Init)(enum l6474h_motor_s);int32_t(*GetPresentPosisition)(enum l6474h_motor_s);void(*Enable)(enum l6474h_motor_s);void(*StepToPosisition)(enum l6474h_motor_s,int32_t,uint32_t,uint32_t,uint32_t);void(*StopMotor)(enum l6474h_motor_s);void(*Disable)(enum l6474h_motor_s);} Stepper={lock,unlock,motor_init,position,stepper_enable,move,stepper_off,stepper_off};
static void blower_set(uint8_t duty){blower_duty=duty;}
static void blower_on(void){blower_state=2;activate(10);}
static void blower_off(void){blower_state=0;deactivate(10);}
static uint8_t blower_get(void){return blower_state?blower_duty:0;}
static uint8_t blower_get_state(void){return blower_state;}
static const struct {void(*SetDuty)(uint8_t);void(*TurnOn)(void);uint8_t(*GetDuty)(void);uint8_t(*GetState)(void);void(*TurnOff)(void);} Impeller={blower_set,blower_on,blower_get,blower_get_state,blower_off};
#endif
'''
HARNESS = r'''
#include BENCH_SOURCE
#include "terminal_cmd_table.h"
struct terminal_response_s {uint8_t cmd, data_length, data[32];};
static struct terminal_response_s reply;
static void send_reply(struct terminal_response_s* response){reply=*response;}
static const struct {void(*SendResponse)(struct terminal_response_s*);} Terminal={send_reply};
static void Word32_ToByte(const void* value,uint8_t* data){memcpy(data,value,4);}
static void ByteTo_Word32(const uint8_t* data,void* value){memcpy(value,data,4);}
static void ByteTo_Word16(const uint8_t* data,void* value){memcpy(value,data,2);}
static void BenchReply(uint8_t command,uint8_t result){reply.cmd=command;reply.data[0]=result;reply.data_length=1;}
#include CONTROL_COMMAND_SOURCE
int main(void){
 assert(BenchSubmit(4,1,100)==BENCH_NOT_READY && enable_calls==0);
 assert(ControlSet(10,75)==BENCH_NOT_READY && ControlDrive(50,0,0)==BENCH_NOT_READY);
 boot_probe=1;if(setjmp(boot_exit)==0)Task(0);boot_probe=0;
 assert(state.ready==1 && state.phase==BENCH_IDLE && enable_calls==0 && enabled_device==0);
 puts("PASS: application task startup does not enable or move devices");
 for(uint8_t device=1;device<=20;device++){
  base_mode=device>=17 && device<=19?device:0;
  int32_t value=device<=3?10000:device<=9?1:device==10?25:device<=12?1500:device<=14?-100:90;
  assert(BenchSubmit(device,value,500)==BENCH_OK);
  assert(BenchSubmit(device,value,500)==BENCH_BUSY);
  Update();assert(state.phase==BENCH_RUNNING && enabled_device==device);
  ticks+=500;BenchHeartbeat();Update();
  assert(state.phase==BENCH_DONE && state.result==BENCH_OK && enabled_device==0 && lock_owner==-1);
 }
 puts("PASS: all 20 device/motion selections are selected individually, auto-stop, motion feedback, stepper lock cleanup");
 base_mode=0;
 const uint8_t invalid_devices[]={0,21,255};
 for(unsigned i=0;i<sizeof(invalid_devices);i++)assert(BenchSubmit(invalid_devices[i],1,500)==BENCH_INVALID);
 assert(BenchSubmit(4,2,500)==BENCH_INVALID && BenchSubmit(4,1,99)==BENCH_INVALID);
 assert(BenchSubmit(1,0,500)==BENCH_INVALID && BenchSubmit(1,200001,500)==BENCH_INVALID);
 assert(BenchSubmit(11,499,500)==BENCH_INVALID && BenchSubmit(15,301,500)==BENCH_INVALID);
 assert(BenchSubmit(12,0,500)==BENCH_INVALID && BenchSubmit(12,2501,500)==BENCH_INVALID);
 assert(BenchSubmit(12,450,500)==BENCH_OK);Update();assert(pulse[0]==450 && enabled_device==12);
 BenchStop();Update();
 unsigned before=enable_calls;
 assert(BenchSubmit(4,1,500)==BENCH_OK);BenchStop();Update();
 assert(enable_calls==before && state.phase==BENCH_STOPPED);
 assert(BenchSubmit(1,1000,5000)==BENCH_OK);Update();ticks+=1001;Update();
 assert(state.result==BENCH_LINK_LOST && enabled_device==0);
 stall=1;assert(BenchSubmit(14,100,200)==BENCH_OK);Update();ticks+=200;BenchHeartbeat();Update();
 assert(state.result==BENCH_TIMEOUT && lock_owner==-1 && enabled_device==0);stall=0;
 bus_error=1;before=enable_calls;assert(BenchSubmit(15,90,500)==BENCH_OK);Update();
 assert(state.result==BENCH_BUS_ERROR && enable_calls==before);bus_error=0;
 cancel_on_ping=1;before=enable_calls;assert(BenchSubmit(1,1000,500)==BENCH_OK);Update();Update();
 assert(enable_calls==before && state.result==BENCH_CANCELLED);cancel_on_ping=0;
 positions[STEPPER_MOTOR_2]=INT32_MAX;before=enable_calls;
 assert(BenchSubmit(14,1,500)==BENCH_OK);Update();assert(state.result==BENCH_INVALID && enable_calls==before);
 base_mode=17;
 assert(BenchJog(17,50)==BENCH_OK);Update();assert(enabled_device==17 && base_speed.dx>0 && base_speed.dy==0);
 before=enable_calls;ticks+=100;assert(BenchJog(17,50)==BENCH_OK);Update();assert(enable_calls==before);
 ticks+=179;BenchHeartbeat();Update();assert(enabled_device==17);
 ticks++;BenchHeartbeat();Update();assert(state.phase==BENCH_DONE && enabled_device==0);
 assert(BenchJog(17,50)==BENCH_OK);Update();base_mode=18;assert(BenchJog(18,-50)==BENCH_OK);Update();
 assert(enabled_device==18 && base_speed.dy<0 && base_speed.dx==0);
 BenchStop();Update();base_mode=0;
 positions[STEPPER_MOTOR_2]=0;
 assert(BenchJog(14,80)==BENCH_OK);Update();assert(positions[STEPPER_MOTOR_2]==80);
 assert(BenchJog(14,80)==BENCH_OK);Update();assert(positions[STEPPER_MOTOR_2]==160);
 BenchStop();Update();assert(lock_owner==-1);
 assert(BenchSubmit(4,1,500)==BENCH_OK);assert(BenchJog(17,50)==BENCH_BUSY);BenchStop();Update();
 puts("PASS: jog expires 180 ms after last key even with heartbeat, no restart on speed repeats, base direction, incremental stepper jog");
 const uint8_t remap[]={1,3,9,2,4,6}, defaults[]={1,3,5,2,4,6}, duplicates[]={1,1,5,2,4,6};
 before=enable_calls;assert(BenchSetOutputs(duplicates)==BENCH_INVALID);
 assert(BenchSetOutputs(remap)==BENCH_OK && enable_calls==before);
 assert(BenchSubmit(6,1,0)==BENCH_OK);Update();assert(SPI_GPO_REG==SPI_POWER_OUTPUT_9);
 assert(BenchSetOutputs(defaults)==BENCH_BUSY);ticks+=500;BenchHeartbeat();Update();assert(enabled_device==6);
 ticks+=1001;Update();assert(state.result==BENCH_LINK_LOST && enabled_device==0);
 assert(BenchSetOutputs(defaults)==BENCH_OK);
 ping_error=1;assert(BenchSubmit(1,1000,500)==BENCH_OK);Update();assert(enabled_device==1);
 BenchStop();Update();ping_error=0;
 uint8_t error;assert(BenchProbe(0,33,&error)==BENCH_INVALID);
 assert(BenchProbe(1,33,&error)==BENCH_OK && error==0);
 before=enable_calls;ping_error=1;
 assert(BenchProbe(1,33,&error)==BENCH_OK && error==0 && enable_calls==before);
 bus_error=1;
 assert(BenchProbe(1,33,&error)==BENCH_BUS_ERROR && error!=0 && enable_calls==before);
 bus_error=ping_error=0;
 puts("PASS: idle-only atomic PO remap, duplicate rejection, continuous ON/OFF lease, register READ fallback for Maxon without PING");
 int32_t value,extra;before=enable_calls;
 for(uint8_t d=1;d<=20;d++)assert(BenchRead(d,&value,&extra)==BENCH_OK);
 assert(enable_calls==before);
 puts("PASS: validation, queued cancel, link loss, stalled move, bus failure, cancel during ping, overflow, read-only queries");

 assert(BENCH_MAGAZINE==20 && DynamixelDevice(20)==DXL_MAGAZINE);
 assert(DynamixelDevice(15)==GRIPPER_CURSOR && DynamixelDevice(16)==GRIPPER_PINION);
 assert(!IsDynamixel(10) && !IsDynamixel(19) && !IsDynamixel(21));
 assert(BenchSubmit(20,-1,500)==BENCH_INVALID && BenchSubmit(20,301,500)==BENCH_INVALID);
 assert(BenchSubmit(20,100,99)==BENCH_INVALID && BenchSubmit(20,100,60001)==BENCH_INVALID);
 assert(BenchSubmit(20,0,500)==BENCH_OK);BenchStop();Update();
 assert(BenchSubmit(20,300,500)==BENCH_OK);BenchStop();Update();
 angles[0]=11;angles[1]=22;angles[2]=33;
 assert(BenchRead(20,&value,&extra)==BENCH_OK && value==33);
 assert(BenchSubmit(20,41,500)==BENCH_OK);Update();
 assert(enabled_device==20 && angles[0]==11 && angles[1]==22 && angles[2]==41);
 before=reads;ticks+=49;BenchHeartbeat();Update();assert(reads==before && enabled_device==20);
 ticks++;Update();assert(state.phase==BENCH_DONE && state.result==BENCH_OK && state.value==41 && enabled_device==0);
 stall=1;
 assert(BenchSubmit(20,100,200)==BENCH_OK);Update();ticks+=200;BenchHeartbeat();Update();
 assert(state.phase==BENCH_FAULT && state.result==BENCH_TIMEOUT && enabled_device==0);
 assert(BenchSubmit(20,100,5000)==BENCH_OK);Update();ticks+=1000;Update();
 assert(state.phase==BENCH_STOPPED && state.result==BENCH_LINK_LOST && enabled_device==0);
 assert(BenchSubmit(20,100,500)==BENCH_OK);Update();bus_error=1;ticks+=50;BenchHeartbeat();Update();
 assert(state.phase==BENCH_FAULT && state.result==BENCH_BUS_ERROR && enabled_device==0);
 before=enable_calls;assert(BenchSubmit(20,100,500)==BENCH_OK);Update();
 assert(state.result==BENCH_BUS_ERROR && enable_calls==before);bus_error=0;
 assert(BenchSubmit(20,100,500)==BENCH_OK);BenchStop();Update();
 assert(state.result==BENCH_CANCELLED && enable_calls==before);
 assert(BenchSubmit(20,100,500)==BENCH_OK);Update();BenchStop();Update();
 assert(state.phase==BENCH_STOPPED && enabled_device==0);
 cancel_on_ping=1;before=enable_calls;assert(BenchSubmit(20,100,500)==BENCH_OK);Update();Update();
 assert(state.result==BENCH_CANCELLED && enable_calls==before);cancel_on_ping=0;
 cancel_on_speed=1;assert(BenchSubmit(20,100,500)==BENCH_OK);Update();Update();
 assert(state.result==BENCH_CANCELLED && enable_calls==before && goal_writes==0);cancel_on_speed=0;
 cancel_on_goal=1;assert(BenchSubmit(20,100,500)==BENCH_OK);Update();Update();
 assert(state.result==BENCH_CANCELLED && enable_calls==before);cancel_on_goal=0;
 assert(BenchJog(20,100)==BENCH_OK);Update();ticks+=180;BenchHeartbeat();Update();
 assert(state.phase==BENCH_DONE && enabled_device==0);
 stall=0;assert(BenchSubmit(20,50,0)==BENCH_OK);Update();ticks+=50;BenchHeartbeat();Update();
 assert(state.phase==BENCH_RUNNING && state.result==BENCH_OK && enabled_device==20);
 BenchStop();Update();assert(enabled_device==0);
 puts("PASS: magazine ID 8 isolated from cursor/rack; bounds, 50 ms polling, timeout, lost link, bus failure, queued/running STOP, cancelled startup, jog lease and explicit hold");

 assert(BenchSubmit(10,0,500)==BENCH_INVALID && BenchSubmit(10,101,500)==BENCH_INVALID);
 const uint8_t duties[]={1,50,100};
 for(unsigned i=0;i<sizeof(duties);i++){
  assert(BenchSubmit(10,duties[i],500)==BENCH_OK);Update();
  assert(enabled_device==10 && blower_duty==duties[i]);BenchStop();Update();
  assert(enabled_device==0);
 }
 puts("PASS: blower accepts independent 1..100 percent PWM commands with STOP");

 concurrent_mode=1;base_mode=0;
 assert(ControlSet(1,1000)==BENCH_INVALID && ControlJog(20,90)==BENCH_INVALID);
 assert(ControlSet(0,1)==BENCH_INVALID && ControlSet(21,1)==BENCH_INVALID);
 assert(ControlSet(20,-1)==BENCH_INVALID && ControlSet(20,301)==BENCH_INVALID);
 assert(ControlDrive(201,0,0)==BENCH_INVALID && ControlDrive(0,-201,0)==BENCH_INVALID);
 assert(ControlDrive(0,0,501)==BENCH_INVALID && ControlStop(21)==BENCH_INVALID);
 assert(ControlSet(10,75)==BENCH_OK && ControlSet(4,1)==BENCH_OK && ControlSet(7,1)==BENCH_OK);
 assert(ControlSet(11,1700)==BENCH_OK && ControlSet(15,80)==BENCH_OK);
 assert(ControlSet(16,148)==BENCH_OK && ControlSet(20,120)==BENCH_OK);
 assert(ControlDrive(50,-50,200)==BENCH_OK);
 before=stop_calls;Update();assert(stop_calls==before);
 uint32_t auxiliary=ControlBit(4)|ControlBit(7)|ControlBit(10)|ControlBit(11)|ControlBit(15)|ControlBit(16)|ControlBit(20);
 assert(physical_mask==(auxiliary|7) && blower_duty==75 && pulse[1]==1700);
 assert(ControlSet(11,450)==BENCH_INVALID && ControlSet(12,0)==BENCH_INVALID);
 assert(ControlSet(12,450)==BENCH_OK);Update();
 assert(pulse[0]==450 && pulse[1]==1700 && (physical_mask&ControlBit(12)));
 assert(ControlStop(12)==BENCH_OK);Update();
 assert(pulse[0]==0 && pulse[1]==1700 && physical_mask==(auxiliary|7));
 assert(base_speed.dx>0 && base_speed.dy<0 && base_speed.dphi>0);
 struct control_state_s manual;ControlGetState(&manual);
 assert(manual.active==(auxiliary|ControlBit(17)) && manual.faults==0);
 assert(BenchSubmit(4,1,500)==BENCH_BUSY && BenchJog(1,1000)==BENCH_BUSY);
 assert(BenchSetOutputs(defaults)==BENCH_BUSY && ControlJog(1,1000)==BENCH_BUSY);
 before=enable_calls;assert(ControlDrive(50,-50,200)==BENCH_OK);Update();assert(enable_calls==before);
 before=stop_calls;assert(ControlSet(10,100)==BENCH_OK);Update();
 assert(physical_mask==(auxiliary|7) && blower_duty==100 && stop_calls==before);
 ticks+=179;BenchHeartbeat();Update();assert(physical_mask==(auxiliary|7));
 ticks++;BenchHeartbeat();Update();assert(physical_mask==auxiliary);
 assert(BenchRead(17,&value,&extra)==BENCH_OK && value==0);
 assert(ControlStop(4)==BENCH_OK);Update();auxiliary&=~ControlBit(4);
 assert(physical_mask==auxiliary && blower_duty==100 && control_slots[20].active);
 assert(ControlSet(20,240)==BENCH_OK);Update();assert(angles[2]==240 && physical_mask==auxiliary);
 ticks+=50;BenchHeartbeat();Update();assert(control_slots[20].arrived && control_slots[20].active);
 puts("PASS: concurrent base, blower, pump, valve, RC and three DXL; independent changes/STOP; drive key lease is not renewed by heartbeat");

 BenchStop();Update();assert(!ControlBusy() && physical_mask==0 && lock_owner==-1);
 assert(ControlSet(10,75)==BENCH_OK && ControlJog(1,1000)==BENCH_OK);Update();
 assert(ControlDrive(50,0,0)==BENCH_BUSY);
 ticks+=180;BenchHeartbeat();Update();assert(physical_mask==ControlBit(10));
 assert(ControlDrive(50,0,0)==BENCH_OK);Update();
 bus_error=1;ticks+=100;BenchHeartbeat();Update();bus_error=0;
 assert(physical_mask==ControlBit(10) && (control_faults&ControlBit(17)));
 assert(ControlDrive(50,0,0)==BENCH_OK);Update();assert((physical_mask&7)==7);
 assert(ControlStop(19)==BENCH_OK);Update();assert(physical_mask==ControlBit(10));
 ticks+=1000;Update();ControlGetState(&manual);
 assert(physical_mask==0 && manual.active==0 && manual.result==BENCH_LINK_LOST && (manual.faults&ControlBit(10)));
 BenchStop();Update();
 puts("PASS: wheel/base mutual exclusion, individual-wheel lease, base bus failure isolation, base STOP alias, all-channel heartbeat loss");

 stall=1;
 angles[2]=0;
 assert(ControlSet(10,75)==BENCH_OK && ControlSet(20,300)==BENCH_OK);Update();
 for(int i=0;i<6;i++){ticks+=500;BenchHeartbeat();Update();}
 assert(control_slots[20].active && !control_slots[20].arrived);
 angles[2]=300;
 ticks+=50;BenchHeartbeat();Update();
 assert(control_slots[20].active && control_slots[20].arrived);
 assert(ControlStop(20)==BENCH_OK);Update();
 assert(ControlSet(20,0)==BENCH_OK);Update();
 TickType_t original_start=control_slots[20].started;
 for(int i=0;i<8;i++){
  ticks+=500;assert(ControlSet(20,0)==BENCH_OK);Update();
  assert(control_slots[20].started==original_start);
  if(i<7)assert(control_slots[20].active);
 }
 assert(physical_mask==ControlBit(10) && (control_faults&ControlBit(20)) && control_result==BENCH_TIMEOUT);
 positions[0]=positions[1]=0;
 assert(ControlSet(13,100)==BENCH_OK && ControlSet(14,100)==BENCH_OK);Update();
 assert(lock_owner==STEPPER_MOTOR_1 && control_slots[13].active && !control_slots[14].active);
 assert(ControlSet(13,100)==BENCH_BUSY && (control_faults&ControlBit(14)));
 for(int i=0;i<10;i++){ticks+=500;BenchHeartbeat();Update();}
 assert(lock_owner==-1 && physical_mask==ControlBit(10) && (control_faults&ControlBit(13)));
 stall=0;assert(ControlSet(14,100)==BENCH_OK);Update();
 assert(positions[1]==100 && lock_owner==-1 && physical_mask==ControlBit(10));
 positions[1]=INT32_MAX;assert(ControlSet(14,1)==BENCH_OK);Update();
 assert(lock_owner==-1 && physical_mask==ControlBit(10) && control_result==BENCH_INVALID);
 BenchStop();Update();
 puts("PASS: stalled magazine timeout cannot be renewed by duplicate goals; stepper lock, completion, timeout and overflow isolated from blower");

 before=enable_calls;assert(ControlSet(20,90)==BENCH_OK);ControlStop(20);Update();
 assert(enable_calls==before && physical_mask==0);
 cancel_on_ping=1;assert(ControlSet(20,90)==BENCH_OK);Update();Update();cancel_on_ping=0;
 assert(enable_calls==before && !ControlBusy() && physical_mask==0);
 cancel_on_speed=1;assert(ControlSet(20,90)==BENCH_OK);Update();Update();cancel_on_speed=0;
 assert(enable_calls==before && !ControlBusy() && physical_mask==0);
 cancel_on_goal=1;assert(ControlSet(20,90)==BENCH_OK);Update();Update();cancel_on_goal=0;
 assert(enable_calls==before && !ControlBusy() && physical_mask==0);
 assert(BenchSubmit(4,1,500)==BENCH_OK && ControlSet(10,75)==BENCH_BUSY);
 BenchStop();Update();
 puts("PASS: normal/bench exclusion, queued STOP and STOP during DXL setup never enable torque");

 uint8_t payload[7]={20,90,0,0,0,0,0};
 for(uint8_t length=0;length<=7;length++){
  if(length!=5){ControlSetCmd(payload,length);assert(reply.data[0]==BENCH_INVALID && !ControlBusy());
                ControlJogCmd(payload,length);assert(reply.data[0]==BENCH_INVALID && !ControlBusy());}
  if(length!=6){ControlDriveCmd(payload,length);assert(reply.data[0]==BENCH_INVALID && !ControlBusy());}
  if(length!=1){ControlStopCmd(payload,length);assert(reply.data[0]==BENCH_INVALID && !ControlBusy());}
  if(length!=0){ControlStatusCmd(payload,length);assert(reply.data[0]==BENCH_INVALID && !ControlBusy());}
 }
 ControlSetCmd(payload,5);assert(reply.cmd==BOARD_CONTROL_SET && reply.data_length==1 && reply.data[0]==BENCH_OK);
 Update();assert(angles[2]==90 && physical_mask==ControlBit(20));
 ControlStatusCmd(payload,0);assert(reply.data_length==17 && memcmp(reply.data,"EBM1\2\1",6)==0);
 uint32_t mask;memcpy(&mask,reply.data+6,4);assert(mask==ControlBit(20));
 assert(reply.data[14]==20 && reply.data[15]==BENCH_OK && reply.data[16]==0);
 ControlStopCmd(payload,1);Update();assert(physical_mask==0);
 payload[0]=1;int32_t negative=-10000;memcpy(payload+1,&negative,4);
 ControlJogCmd(payload,5);Update();assert(motor_speed[0]==-10000 && physical_mask==1);
 payload[0]=0;ControlStopCmd(payload,1);Update();assert(physical_mask==0);
 int16_t vector[3]={-50,100,-200};memcpy(payload,vector,6);
 ControlDriveCmd(payload,6);Update();assert(reply.data[0]==BENCH_OK && base_speed.dx<0 && base_speed.dy>0 && base_speed.dphi<0);
 payload[0]=0;ControlStopCmd(payload,1);Update();assert(physical_mask==0);
 puts("PASS: actual EBM1 wire handlers reject malformed lengths before acting; status layout, signed SET/JOG/DRIVE and STOP match SSH client");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-bench-fw-') as tmp:
    folder = Path(tmp)
    (folder / 'bus_device.h').write_text((ROOT / 'Core/App/Include/bus_device.h').read_text())
    (folder / 'test_stubs.h').write_text(STUBS)
    for name in ['os_tasks.h','hw_instance.h','robot_behavior_routine.h','impeller.h','board_gpio_defines.h','stm32f4xx_ll_gpio.h','stm32f4xx_ll_usart.h','std_def.h','odometry.h']:
        (folder / name).write_text('#include "test_stubs.h"\n')
    (folder / 'test.c').write_text(HARNESS)
    handlers = (ROOT / 'Core/App/terminal_cmd_handlers.c').read_text()
    (folder / 'control_commands.c').write_text(handlers[handlers.index('static void ControlStatusCmd'):handlers.index('void (*terminal_cmd_handlers')])
    binary = folder / 'test'
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=gnu99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(folder), '-I', str(ROOT / 'Core/App/Include'), '-I', str(ROOT / 'Core/BSP/Include'),
                    f'-DBENCH_SOURCE="{ROOT / "Core/OS_Tasks/bench_task.c"}"',
                    f'-DCONTROL_COMMAND_SOURCE="{folder / "control_commands.c"}"', str(folder / 'test.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)

# The actual startup call sites must also remain passive.
main = (ROOT / 'Core/App/main.c').read_text()
assert not re.search(r'PWM\.Enable\(PWM_OUTPUT_[56]\)', main)
assert 'PWM.SetOutput_CC(PWM_OUTPUT_5, 0)' in main and 'PWM.SetOutput_CC(PWM_OUTPUT_6, 0)' in main
assert not re.search(r'\bMaxonsEnable\s*\(', (ROOT / 'Core/OS_Tasks/game_task.c').read_text())
gripper = (ROOT / 'Core/OS_Tasks/gripper_task.c').read_text()
startup = gripper.split('static void InitPositions', 1)[1].split('static void ToggleGripper', 1)[0]
assert 'TorqueEnable(' not in startup and 'SetAngle(' not in startup and 'StartDynamixel(' not in startup
startup = gripper.split('static void Task(void *arg)', 1)[1].split('while(1)', 1)[0]
assert 'TorqueEnable(' not in startup and 'SetAngle(' not in startup
print('PASS: main PWM startup, game task and Dynamixel startup call sites stay passive')
