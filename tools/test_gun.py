#!/usr/bin/env python3
"""Run the actual gun_task.c magazine logic with a simulated Dynamixel and tick counter; no hardware access."""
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

static int speed_set, torque_on, torque_off, reads;
static uint16_t goal, present = 0;
static uint8_t read_error;
static void SetMovingSpeed(USART_TypeDef* u, uint8_t id, int16_t s) { assert(u == &usart3 && id == 8 && s == 150); speed_set++; }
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
};
static const struct dynamixel_ax_s ax = {SetMovingSpeed, SetAngle, TorqueEnable, TorqueDisable, GetAngle};
struct hw_instance_s { const struct dynamixel_ax_s* dynamixel_ax; const struct bus_device_s* bus_devices; };
static const struct hw_instance_s hw = {&ax, bus_devices};
static const struct hw_instance_s* GetHwInstance(void) { return &hw; }
static int impeller_updates;
static void Update(void) { impeller_updates++; }
static const struct { void (*Update)(void); } Impeller = {Update};
'''

harness = r'''
static void run(int ms) { for (int i = 0; i < ms / 10; ++i) { MagazineUpdate(&hw); ticks += 10; } }

int main(void) {
    /* Move: speed, goal and torque are sent once, then the angle is polled every 50 ms */
    magazine_target = 200; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(10);
    assert(speed_set == 1 && goal == 200 && torque_on == 1 && reads == 0);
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
    puts("PASS: magazine move/hold, 50 ms polling, 4 s timeout, read error, release, idle");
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
