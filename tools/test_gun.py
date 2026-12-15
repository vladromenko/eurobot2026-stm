#!/usr/bin/env python3
"""Run the actual gun_task.c magazine and firing logic with a simulated Dynamixel, impeller and tick counter."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
os_tasks = (ROOT / 'Core/OS_Tasks/Include/os_tasks.h').read_text()
magazine_defines = '\n'.join(re.findall(r'#define MAGAZINE_\w+\s+\d+', os_tasks))

stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef uint32_t StackType_t;
typedef int StaticTask_t;
typedef uint32_t UBaseType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
static TickType_t ticks;
static TickType_t xTaskGetTickCount(void) { return ticks; }
static void vTaskDelay(TickType_t t) { ticks += t; }
static TaskHandle_t xTaskCreateStatic(void (*f)(void*), const char* n, uint32_t s, void* a, UBaseType_t p, StackType_t* b, StaticTask_t* t)
{ (void)f; (void)n; (void)s; (void)a; (void)p; (void)b; (void)t; return 0; }
struct os_task_base_s { void (*CreateTask)(UBaseType_t); TaskHandle_t (*GetTaskHandle)(void); };
''' + magazine_defines + r'''
typedef int USART_TypeDef;
static USART_TypeDef usart3;
enum bus_devices_e { DXL_MAGAZINE, BUS_DEVICES_NUMBER };
struct bus_device_s { USART_TypeDef* usart; uint8_t id; };
static const struct bus_device_s bus_devices[BUS_DEVICES_NUMBER] = {[DXL_MAGAZINE] = {&usart3, 8}};

static int speed_set, torque_on, torque_off, reads, wheel_mode, joint_mode;
static int16_t last_speed;
static uint16_t goal, present = 0;
static uint8_t read_error;
static void SetMovingSpeed(USART_TypeDef* u, uint8_t id, int16_t s) { assert(u == &usart3 && id == 8); last_speed = s; speed_set++; }
static void SetWheelMode(USART_TypeDef* u, uint8_t id) { assert(u == &usart3 && id == 8); wheel_mode++; }
static void SetJointMode(USART_TypeDef* u, uint8_t id) { assert(u == &usart3 && id == 8); joint_mode++; }
static void SetAngle(USART_TypeDef* u, uint8_t id, uint16_t a) { assert(u == &usart3 && id == 8); goal = a; }
static void TorqueEnable(USART_TypeDef* u, uint8_t id) { assert(u == &usart3 && id == 8); torque_on++; }
static void TorqueDisable(USART_TypeDef* u, uint8_t id) { assert(u == &usart3 && id == 8); torque_off++; }
static uint8_t GetAngle(USART_TypeDef* u, uint8_t id, uint16_t* a) { assert(u == &usart3 && id == 8); reads++; *a = present; return read_error; }
struct dynamixel_ax_s {
  void (*SetMovingSpeed)(USART_TypeDef*, uint8_t, int16_t);
  void (*SetAngle)(USART_TypeDef*, uint8_t, uint16_t);
  void (*TorqueEnable)(USART_TypeDef*, uint8_t);
  void (*TorqueDisable)(USART_TypeDef*, uint8_t);
  uint8_t (*GetAngle)(USART_TypeDef*, uint8_t, uint16_t*);
  void (*SetWheelMode)(USART_TypeDef*, uint8_t);
  void (*SetJointMode)(USART_TypeDef*, uint8_t);
};
static const struct dynamixel_ax_s ax = {SetMovingSpeed, SetAngle, TorqueEnable, TorqueDisable, GetAngle, SetWheelMode, SetJointMode};
struct hw_instance_s { const struct dynamixel_ax_s* dynamixel_ax; const struct bus_device_s* bus_devices; };
static const struct hw_instance_s hw = {&ax, bus_devices};
static const struct hw_instance_s* GetHwInstance(void) { return &hw; }
/* Impeller: a request is applied by Update(), as in impeller.c */
enum impeller_state_e { IMPELLER_OFF = 0, IMPELLER_ON = 2 };
static enum impeller_state_e requested, applied;
static uint8_t duty;
static void Update(void) { applied = requested; }
static void TurnOn(void) { requested = IMPELLER_ON; }
static void TurnOff(void) { requested = IMPELLER_OFF; }
static void SetDuty(uint8_t percent) { duty = percent; }
static enum impeller_state_e GetState(void) { return applied; }
static const struct { void (*Update)(void); void (*TurnOn)(void); void (*TurnOff)(void);
                      void (*SetDuty)(uint8_t); enum impeller_state_e (*GetState)(void); }
    Impeller = {Update, TurnOn, TurnOff, SetDuty, GetState};
'''

harness = r'''
/* One GunTask cycle per 10 ms, in the order of Task() */
static void run(int ms) { for (int i = 0; i < ms / 10; ++i) { Impeller.Update(); MagazineUpdate(&hw); GunUpdate(&hw); ticks += 10; } }

int main(void) {
    /* Move: speed, goal and torque are sent once, then the angle is polled every 50 ms */
    magazine_target = 200; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(10);
    assert(speed_set == 1 && last_speed == MAGAZINE_SPEED && goal == 200 && torque_on == 1 && reads == 0);
    present = 120;
    run(40);
    assert(reads == 0 && magazine_cmd == MAGAZINE_CMD_MOVE);
    run(10);
    assert(reads == 1 && magazine_cmd == MAGAZINE_CMD_MOVE);
    present = 197;  /* within 3 deg */
    run(50);
    assert(magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 1 && torque_off == 0);

    /* Timeout after 4 s when the angle is never reached */
    present = 0; magazine_target = 300; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(3990);
    assert(magazine_cmd == MAGAZINE_CMD_MOVE);
    run(100);
    assert(magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 0);

    /* A failed read ends the move with an error */
    read_error = 1; magazine_target = 10; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(100);
    assert(magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 0);
    read_error = 0;

    /* Release turns the torque off */
    magazine_cmd = MAGAZINE_CMD_RELEASE;
    run(10);
    assert(torque_off == 1 && magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 1);

    /* Idle: nothing is sent */
    int before = reads + speed_set + torque_on + torque_off;
    run(500);
    assert(reads + speed_set + torque_on + torque_off == before);

    /* Fire: impeller on at once, the magazine waits for the spin-up, then turns in wheel mode */
    speed_set = torque_on = torque_off = 0;
    gun_fire_request = 1;
    run(10);
    assert(!gun_fire_request && requested == IMPELLER_ON && duty == GUN_IMPELLER_DUTY_PCT && wheel_mode == 0);
    run(GUN_SPIN_UP_MS - 20);
    assert(applied == IMPELLER_ON && wheel_mode == 0 && speed_set == 0);
    run(20);
    assert(wheel_mode == 1 && last_speed == GUN_MAGAZINE_SPEED && torque_on == 1);

    /* While firing: a second fire request changes nothing, angle commands are refused */
    gun_fire_request = 1;
    magazine_cmd = MAGAZINE_CMD_MOVE;
    run(1000);
    assert(wheel_mode == 1 && speed_set == 1 && magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 0);

    /* Impeller off (match end / emergency stop): magazine stopped, back to joint mode, torque off */
    Impeller.TurnOff();
    run(20);
    assert(last_speed == 0 && torque_off == 1 && joint_mode == 1);
    run(1000);
    assert(joint_mode == 1 && wheel_mode == 1);

    /* Stopped during the spin-up: the magazine never turns */
    gun_fire_request = 1;
    run(500);
    Impeller.TurnOff();
    run(GUN_SPIN_UP_MS);
    assert(wheel_mode == 1 && joint_mode == 1);

    /* Angle commands work again after firing */
    present = 50; magazine_target = 50; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(100);
    assert(magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 1);

    puts("PASS: magazine move/hold, polling, timeout, read error, release; gun fire spin-up, wheel mode, stop, refusals");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-gun-') as tmp:
    folder = Path(tmp)
    for name in ('os_tasks.h', 'impeller.h', 'dynamixel_ax.h', 'bus_device.h', 'hw_instance.h'):
        (folder / name).write_text('')
    source = (ROOT / 'Core/OS_Tasks/gun_task.c').read_text()
    (folder / 'test.c').write_text(stubs + source + harness)
    binary = folder / 'test'
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function',
                    '-I', str(folder), str(folder / 'test.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
