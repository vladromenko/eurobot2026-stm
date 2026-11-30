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
static uint32_t enabled_device, enable_calls, stop_calls, reads, goal_writes, base_mode;
static int32_t positions[4], motor_speed[3], angles[2];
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
enum bus_devices_e{MAXON_MOTOR_1,MAXON_MOTOR_2,MAXON_MOTOR_3,BMS_BOARD,GRIPPER_TOP,GRIPPER_BOTTOM,GRIPPER_CURSOR,GRIPPER_PINION};
struct bus_device_s{USART_TypeDef* usart;uint8_t id;};
static const struct bus_device_s devices[]={{USART6,0x22},{USART6,0x21},{USART6,0x23},{0,0x11},{USART3,103},{USART3,102},{USART3,13},{USART3,106}};
enum l6474h_motor_s{STEPPER_MOTOR_1,STEPPER_MOTOR_2,STEPPER_MOTOR_3,STEPPER_MOTOR_4};
enum pwm_output_e{PWM_OUTPUT_1,PWM_OUTPUT_2,PWM_OUTPUT_3,PWM_OUTPUT_4,PWM_OUTPUT_5,PWM_OUTPUT_6};
uint32_t SPI_GPO_REG;
static void activate(uint32_t device){if(base_mode && device<=3)device=base_mode;assert(enabled_device==0 || enabled_device==base_mode);enabled_device=device;enable_calls++;}
static void StopAllActuators(void){SPI_GPO_REG=0;enabled_device=0;stop_calls++;}
static int maxon_index(uint8_t id){return id==0x22?0:id==0x21?1:2;}
static uint8_t ping(USART_TypeDef* u,uint8_t id){(void)id;assert(u==USART3||u==USART6);reads++;if(cancel_on_ping)BenchStop();return bus_error|ping_error;}
static void maxon_enable(USART_TypeDef* u,uint8_t id){assert(u==USART6);activate(1+maxon_index(id));}
static void set_tpm(USART_TypeDef* u,uint8_t id,int32_t v){assert(u==USART6);motor_speed[maxon_index(id)]=v;}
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
static uint32_t pulse[2];
static void set_pulse(enum pwm_output_e out,uint32_t v){assert(out==PWM_OUTPUT_5||out==PWM_OUTPUT_6);pulse[out-PWM_OUTPUT_5]=v;}
static void pwm_enable(enum pwm_output_e out){assert(pulse[out-PWM_OUTPUT_5]>=500);activate(11+out-PWM_OUTPUT_5);}
static uint8_t lock(enum l6474h_motor_s m){if(lock_owner>=0)return 0;lock_owner=m;return 1;}
static void unlock(enum l6474h_motor_s m){assert(lock_owner==(int)m);lock_owner=-1;}
static void motor_init(enum l6474h_motor_s m){assert(m==STEPPER_MOTOR_1||m==STEPPER_MOTOR_2);}
static int32_t position(enum l6474h_motor_s m){return positions[m];}
static void stepper_enable(enum l6474h_motor_s m){activate(m==STEPPER_MOTOR_1?13:14);}
static void move(enum l6474h_motor_s m,int32_t target,uint32_t edge,uint32_t work,uint32_t ramp){assert(edge==32 && (work==8||work==10) && ramp==300);if(!stall)positions[m]=target;}
static uint32_t motor_status(enum l6474h_motor_s m){(void)m;return 0;}
static void current(enum l6474h_motor_s m,float value){assert(m==STEPPER_MOTOR_1&&(value==320||value==1100));}
static void dx_speed(USART_TypeDef* u,uint8_t id,int16_t speed){assert(u==USART3 && (id==13||id==106)&&speed==150);goal_writes=0;}
static void dx_goal(USART_TypeDef* u,uint8_t id,uint16_t goal){assert(u==USART3);if(!stall)angles[id==13?0:1]=goal;goal_writes++;}
static void dx_enable(USART_TypeDef* u,uint8_t id){assert(u==USART3 && goal_writes==1);activate(id==13?15:16);}
static uint8_t dx_angle(USART_TypeDef* u,uint8_t id,uint16_t* value){assert(u==USART3);*value=angles[id==13?0:1];reads++;return bus_error;}
static uint8_t dx_load(USART_TypeDef* u,uint8_t id,int16_t* value){(void)id;assert(u==USART3);*value=0;reads++;return bus_error;}
static const struct {uint8_t(*Ping)(USART_TypeDef*,uint8_t);void(*Set_TPM)(USART_TypeDef*,uint8_t,int32_t);void(*Enable)(USART_TypeDef*,uint8_t);uint8_t(*Get_TPM)(USART_TypeDef*,uint8_t,int32_t*);uint8_t(*GetTotalTicks)(USART_TypeDef*,uint8_t,int32_t*);} maxon={ping,set_tpm,maxon_enable,get_tpm,get_ticks};
static const struct {void(*SetOutputPin)(uint32_t);} spi={set_pin};
static const struct {void(*SetOutput_CC)(enum pwm_output_e,uint32_t);void(*Enable)(enum pwm_output_e);} pwm={set_pulse,pwm_enable};
static const struct {uint32_t(*GetStatus)(enum l6474h_motor_s);void(*SetCurrentLimit_mA)(enum l6474h_motor_s,float);} l6474={motor_status,current};
static const struct {uint8_t(*Ping)(USART_TypeDef*,uint8_t);void(*SetMovingSpeed)(USART_TypeDef*,uint8_t,int16_t);void(*SetAngle)(USART_TypeDef*,uint8_t,uint16_t);void(*TorqueEnable)(USART_TypeDef*,uint8_t);uint8_t(*GetAngle)(USART_TypeDef*,uint8_t,uint16_t*);uint8_t(*GetPresentLoad)(USART_TypeDef*,uint8_t,int16_t*);} dx={ping,dx_speed,dx_goal,dx_enable,dx_angle,dx_load};
struct hw_instance_s{const typeof(maxon)* maxon;const typeof(spi)* spi_gpo;const typeof(pwm)* pwm;const typeof(l6474)* l6474h;const typeof(dx)* dynamixel_ax;const struct bus_device_s* bus_devices;};
static const struct hw_instance_s hw={&maxon,&spi,&pwm,&l6474,&dx,devices};
static const struct hw_instance_s* GetHwInstance(void){return &hw;}
static const struct {uint8_t(*TryLock)(enum l6474h_motor_s);void(*Unlock)(enum l6474h_motor_s);void(*Init)(enum l6474h_motor_s);int32_t(*GetPresentPosisition)(enum l6474h_motor_s);void(*Enable)(enum l6474h_motor_s);void(*StepToPosisition)(enum l6474h_motor_s,int32_t,uint32_t,uint32_t,uint32_t);} Stepper={lock,unlock,motor_init,position,stepper_enable,move};
static uint8_t blower_duty,blower_state;
static void blower_set(uint8_t duty){blower_duty=duty;}
static void blower_on(void){blower_state=2;activate(10);}
static uint8_t blower_get(void){return blower_duty;}
static uint8_t blower_get_state(void){return blower_state;}
static const struct {void(*SetDuty)(uint8_t);void(*TurnOn)(void);uint8_t(*GetDuty)(void);uint8_t(*GetState)(void);} Impeller={blower_set,blower_on,blower_get,blower_get_state};
#endif
'''
HARNESS = r'''
#include BENCH_SOURCE
int main(void){
 assert(BenchSubmit(4,1,100)==BENCH_NOT_READY && enable_calls==0);
 boot_probe=1;if(setjmp(boot_exit)==0)Task(0);boot_probe=0;
 assert(state.ready==1 && state.phase==BENCH_IDLE && enable_calls==0 && enabled_device==0);
 puts("PASS: application task startup does not enable or move devices");
 for(uint8_t device=1;device<=19;device++){
  base_mode=device>=17?device:0;
  int32_t value=device<=3?10000:device<=9?1:device==10?25:device<=12?1500:device<=14?-100:90;
  assert(BenchSubmit(device,value,500)==BENCH_OK);
  assert(BenchSubmit(device,value,500)==BENCH_BUSY);
  Update();assert(state.phase==BENCH_RUNNING && enabled_device==device);
  ticks+=500;BenchHeartbeat();Update();
  assert(state.phase==BENCH_DONE && state.result==BENCH_OK && enabled_device==0 && lock_owner==-1);
 }
 puts("PASS: all 19 device/motion selections are selected individually, auto-stop, motion feedback, stepper lock cleanup");
 base_mode=0;
 const uint8_t invalid_devices[]={0,20,255};
 for(unsigned i=0;i<sizeof(invalid_devices);i++)assert(BenchSubmit(invalid_devices[i],1,500)==BENCH_INVALID);
 assert(BenchSubmit(4,2,500)==BENCH_INVALID && BenchSubmit(4,1,99)==BENCH_INVALID);
 assert(BenchSubmit(1,0,500)==BENCH_INVALID && BenchSubmit(1,200001,500)==BENCH_INVALID);
 assert(BenchSubmit(11,499,500)==BENCH_INVALID && BenchSubmit(15,301,500)==BENCH_INVALID);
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
 puts("PASS: idle-only atomic PO remap, duplicate rejection, continuous ON/OFF lease, register READ fallback for Maxon without PING");
 int32_t value,extra;before=enable_calls;
 for(uint8_t d=1;d<=19;d++)assert(BenchRead(d,&value,&extra)==BENCH_OK);
 assert(enable_calls==before);
 puts("PASS: validation, queued cancel, link loss, stalled move, bus failure, cancel during ping, overflow, read-only queries");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-bench-fw-') as tmp:
    folder = Path(tmp)
    (folder / 'test_stubs.h').write_text(STUBS)
    for name in ['os_tasks.h','hw_instance.h','robot_behavior_routine.h','impeller.h','board_gpio_defines.h','stm32f4xx_ll_gpio.h','std_def.h','odometry.h']:
        (folder / name).write_text('#include "test_stubs.h"\n')
    (folder / 'test.c').write_text(HARNESS)
    binary = folder / 'test'
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=gnu99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(folder), '-I', str(ROOT / 'Core/App/Include'), '-I', str(ROOT / 'Core/BSP/Include'),
                    f'-DBENCH_SOURCE="{ROOT / "Core/OS_Tasks/bench_task.c"}"', str(folder / 'test.c'), '-o', str(binary)], check=True)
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
