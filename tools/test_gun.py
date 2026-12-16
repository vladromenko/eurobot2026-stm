#!/usr/bin/env python3
"""Run the actual gun_task.c magazine and firing logic with a simulated RC servo, impeller and tick counter."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
os_tasks = (ROOT / 'Core/OS_Tasks/Include/os_tasks.h').read_text()
magazine_defines = '\n'.join(re.findall(r'#define (?:GUN_)?MAGAZINE_\w+\s+\d+', os_tasks))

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
/* RC servo on PWM4: the last pulse angle, whether pulses are on */
enum rc_servo_e { RC_SERVO_1, RC_SERVO_2, RC_SERVO_3, RC_SERVO_4 };
static int servo_angle = -1, servo_on, servo_sets;
static void SetServoAngle(enum rc_servo_e ch, uint32_t min_us, uint32_t max_us, uint32_t range, uint32_t angle)
{ assert(ch == RC_SERVO_4 && min_us < max_us && range == MAGAZINE_MAX_ANGLE && angle <= range); servo_angle = (int)angle; servo_sets++; }
static void ServoEnable(enum rc_servo_e ch) { assert(ch == RC_SERVO_4); servo_on = 1; }
static void ServoDisable(enum rc_servo_e ch) { assert(ch == RC_SERVO_4); servo_on = 0; }
static const struct { void (*SetServoAngle)(enum rc_servo_e, uint32_t, uint32_t, uint32_t, uint32_t);
                      void (*Enable)(enum rc_servo_e); void (*Disable)(enum rc_servo_e); }
    RC_Servo = {SetServoAngle, ServoEnable, ServoDisable};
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
static void run(int ms) { for (int i = 0; i < ms / 10; ++i) { Impeller.Update(); MagazineUpdate(); GunUpdate(); ticks += 10; } }

int main(void) {
    /* Nothing is sent before a command; the reported angle is the closed one */
    run(500);
    assert(servo_sets == 0 && !servo_on && magazine_angle == GUN_MAGAZINE_CLOSED_ANGLE);

    /* Move: the angle is sent at once, the answer after MAGAZINE_MOVE_MS (no feedback) */
    magazine_target = 120; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(10);
    assert(servo_angle == 120 && servo_on && magazine_angle == 120 && magazine_cmd == MAGAZINE_CMD_MOVE);
    run(MAGAZINE_MOVE_MS - 20);
    assert(magazine_cmd == MAGAZINE_CMD_MOVE);
    run(20);
    assert(magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 1 && servo_sets == 1);

    /* Release turns the pulses off, the last angle is kept */
    magazine_cmd = MAGAZINE_CMD_RELEASE;
    run(10);
    assert(!servo_on && magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 1 && magazine_angle == 120);

    /* Fire: impeller on at once, the magazine opens after the spin-up, closes after the dump */
    servo_sets = 0;
    gun_fire_request = 1;
    run(10);
    assert(!gun_fire_request && requested == IMPELLER_ON && duty == GUN_IMPELLER_DUTY_PCT && servo_sets == 0);
    run(GUN_SPIN_UP_MS - 20);
    assert(applied == IMPELLER_ON && servo_sets == 0);
    run(20);
    assert(servo_sets == 1 && servo_angle == GUN_MAGAZINE_OPEN_ANGLE && servo_on);

    /* While dumping: a second fire request changes nothing, angle commands are refused */
    gun_fire_request = 1;
    magazine_target = 30; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(GUN_DUMP_MS - 30);
    assert(servo_sets == 1 && servo_angle == GUN_MAGAZINE_OPEN_ANGLE && magazine_cmd == MAGAZINE_CMD_NONE
           && magazine_cmd_status == 0);
    run(30);
    assert(servo_sets == 2 && servo_angle == GUN_MAGAZINE_CLOSED_ANGLE && magazine_angle == GUN_MAGAZINE_CLOSED_ANGLE);

    /* Closed again: the impeller stays on, the magazine is not moved any more, angle commands work */
    run(1000);
    assert(applied == IMPELLER_ON && servo_sets == 2);
    magazine_target = 30; magazine_cmd = MAGAZINE_CMD_MOVE;
    run(MAGAZINE_MOVE_MS + 10);
    assert(magazine_cmd == MAGAZINE_CMD_NONE && magazine_cmd_status == 1 && servo_angle == 30);
    Impeller.TurnOff();
    run(20);

    /* Stopped during the spin-up: the magazine never opens */
    servo_sets = 0;
    gun_fire_request = 1;
    run(500);
    Impeller.TurnOff();
    run(GUN_SPIN_UP_MS + GUN_DUMP_MS);
    assert(servo_sets == 0);

    /* Stopped while open (match end, emergency stop): the magazine is not moved afterwards */
    gun_fire_request = 1;
    run(GUN_SPIN_UP_MS + 100);
    assert(servo_sets == 1 && servo_angle == GUN_MAGAZINE_OPEN_ANGLE);
    Impeller.TurnOff();
    run(GUN_DUMP_MS + 100);
    assert(servo_sets == 1);

    puts("PASS: magazine servo move/release, gun fire spin-up, open, dump, close, stop, refusals");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-gun-') as tmp:
    folder = Path(tmp)
    for name in ('os_tasks.h', 'impeller.h', 'rc_servo.h'):
        (folder / name).write_text('')
    source = (ROOT / 'Core/OS_Tasks/gun_task.c').read_text()
    (folder / 'test.c').write_text(stubs + source + harness)
    binary = folder / 'test'
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function',
                    '-I', str(folder), str(folder / 'test.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
