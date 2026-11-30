#!/usr/bin/env python3
"""Exercise the real global stop and bus map with simulated outputs."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / 'Core/App/robot_behavior_routine.c').read_text()
functions = 'void MaxonsEnable' + source.split('void MaxonsEnable', 1)[1].split('void ButtonsCallback', 1)[0]
bus = (ROOT / 'Core/App/bus_device.c').read_text().split('const struct bus_device_s', 1)[1].split('/************************', 1)[0]
pre = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "spi_gpo_defines.h"
typedef int USART_TypeDef;
static int port3,port4,port6;
#define USART3 (&port3)
#define UART4 (&port4)
#define USART6 (&port6)
enum bus_devices_e{MAXON_MOTOR_1,MAXON_MOTOR_2,MAXON_MOTOR_3,BMS_BOARD,GRIPPER_TOP,GRIPPER_BOTTOM,GRIPPER_CURSOR,GRIPPER_PINION,BUS_DEVICES_NUMBER};
struct bus_device_s{USART_TypeDef* usart;uint8_t id;};
enum {STEPPER_MOTOR_3=2,STEPPER_MOTOR_4=3,PWM_OUTPUT_5=4,PWM_OUTPUT_6=5};
#define GPIOA 1
#define PWM5_PA0 1
#define PWM6_PA1 2
static uint32_t outputs=0xFFFFFF,stopped,disabled,pwm_disabled,gpio_low,maxon_zero,maxon_disabled,dx_disabled,blower_off;
static int index_of(uint8_t id){return id==0x22?0:id==0x21?1:2;}
static void maxon_enable(USART_TypeDef* u,uint8_t id){(void)u;(void)id;assert(!"stop enables a motor");}
static void maxon_disable(USART_TypeDef* u,uint8_t id){assert(u==USART6);maxon_disabled|=1u<<index_of(id);}
static void maxon_speed(USART_TypeDef* u,uint8_t id,int32_t value){assert(u==USART6 && value==0);maxon_zero|=1u<<index_of(id);}
static void dx_disable(USART_TypeDef* u,uint8_t id){assert(u==USART3);dx_disabled|=id==103?1:id==102?2:id==13?4:id==106?8:0;}
static void reset(uint32_t pins){outputs&=~pins;}
static void stop_step(int m){stopped|=1u<<m;}
static void disable_step(int m){disabled|=1u<<m;}
static void set_cc(int out,uint32_t value){assert((out==4||out==5) && value==0);}
static void disable_pwm(int out){assert(gpio_low==3);pwm_disabled|=1u<<out;}
static void LL_GPIO_ResetOutputPin(int port,uint32_t pins){assert(port==GPIOA);gpio_low|=pins;}
static void turn_off(void){blower_off++;}
static const struct{void(*Enable)(USART_TypeDef*,uint8_t);void(*Disable)(USART_TypeDef*,uint8_t);void(*Set_TPM)(USART_TypeDef*,uint8_t,int32_t);} maxon={maxon_enable,maxon_disable,maxon_speed};
static const struct{void(*TorqueDisable)(USART_TypeDef*,uint8_t);} dx={dx_disable};
static const struct{void(*ResetOutputPin)(uint32_t);} spi={reset};
static const struct{void(*StopMotor)(int);void(*Disable)(int);} Stepper={stop_step,disable_step};
static const struct{void(*SetOutput_CC)(int,uint32_t);void(*Disable)(int);} PWM={set_cc,disable_pwm};
static const struct{void(*TurnOff)(void);} Impeller={turn_off};
'''
mid = r'''
struct hw_instance_s{const typeof(maxon)* maxon;const typeof(dx)* dynamixel_ax;const typeof(spi)* spi_gpo;const struct bus_device_s* bus_devices;};
static const struct hw_instance_s hw={&maxon,&dx,&spi,bus_devices};
static const struct hw_instance_s* GetHwInstance(void){return &hw;}
'''
post = r'''
int main(void){
 StopAllActuators();
 uint32_t vacuum=SPI_POWER_OUTPUT_1|SPI_POWER_OUTPUT_2|SPI_POWER_OUTPUT_3|SPI_POWER_OUTPUT_4|SPI_POWER_OUTPUT_5|SPI_POWER_OUTPUT_6|SPI_POWER_OUTPUT_7|SPI_POWER_OUTPUT_8;
 assert(outputs==(0xFFFFFF & ~vacuum));
 assert(stopped==12 && disabled==12 && pwm_disabled==48 && gpio_low==3);
 assert(maxon_zero==7 && maxon_disabled==7 && dx_disabled==15 && blower_off==1);
 puts("PASS: actual global stop zeroes/disables all Maxons, stepper 3/4, PWM5/6, vacuum outputs, Dynamixel torque and blower");
}
'''
with tempfile.TemporaryDirectory(prefix='eurobot-stop-') as tmp:
    folder = Path(tmp)
    (folder / 'std_def.h').write_text('#include <stdint.h>\n')
    (folder / 'test.c').write_text(pre + 'const struct bus_device_s' + bus + mid + functions + post)
    binary = folder / 'test'
    subprocess.run(['cc','-std=gnu99','-Wall','-Wextra','-Werror','-I',str(folder),'-I',str(ROOT / 'Core/BSP/Include'),str(folder / 'test.c'),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
