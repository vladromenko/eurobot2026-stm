#!/usr/bin/env python3
"""Run the actual wall_gripper_task.c sequences with simulated RC servos and base; no hardware access."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
os_tasks = (ROOT / 'Core/OS_Tasks/Include/os_tasks.h').read_text()
wall_defines = '\n'.join(re.findall(r'#define WALL_GRIPPER_CMD_\w+\s+\d+', os_tasks))

stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef uint32_t StackType_t;
typedef int StaticTask_t;
typedef uint32_t UBaseType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
static TickType_t ticks;
static void vTaskDelay(TickType_t t) { ticks += t; }
static TaskHandle_t xTaskCreateStatic(void (*f)(void*), const char* n, uint32_t s, void* a, UBaseType_t p, StackType_t* b, StaticTask_t* t)
{ (void)f; (void)n; (void)s; (void)a; (void)p; (void)b; (void)t; return 0; }
struct os_task_base_s { void (*CreateTask)(UBaseType_t); TaskHandle_t (*GetTaskHandle)(void); };
''' + wall_defines + r'''
enum rc_servo_e { RC_SERVO_1, RC_SERVO_2, RC_SERVO_3, RC_SERVO_4, RC_SERVO_5, RC_SERVO_6, RC_SERVO_7, RC_SERVO_8 };

/* Log of the actions: servo angles, enables, base moves, in order */
static char log_text[512];
static void add(const char* text) { strcat(log_text, text); strcat(log_text, ";"); }
static uint32_t angle_of[8], enabled;
static TickType_t set_at;
static void SetServoAngle(enum rc_servo_e s, uint32_t min_us, uint32_t max_us, uint32_t range, uint32_t angle)
{
    char text[32];
    assert(s == RC_SERVO_1 || s == RC_SERVO_2);
    assert(min_us == 500 && max_us == 2500 && range == 180 && angle <= range);
    angle_of[s] = angle; set_at = ticks;
    snprintf(text, sizeof(text), "servo%d %u", s + 1, (unsigned)angle); add(text);
}
static void Enable(enum rc_servo_e s) { enabled |= 1u << s; }
static void Disable(enum rc_servo_e s) { enabled &= ~(1u << s); }
static struct { void (*SetServoAngle)(enum rc_servo_e, uint32_t, uint32_t, uint32_t, uint32_t);
                void (*Enable)(enum rc_servo_e); void (*Disable)(enum rc_servo_e); } RC_Servo = {SetServoAngle, Enable, Disable};

static uint8_t drive_ok = 1;
static float drive_distance, drive_speed;
static TickType_t servo_wait;
static uint8_t DriveAlongX(float distance_m, float speed_ms, uint32_t timeout_ms)
{
    assert(timeout_ms > 0);
    servo_wait = ticks - set_at;
    drive_distance = distance_m; drive_speed = speed_ms;
    add("drive");
    return drive_ok;
}
'''

harness = r'''
int main(void) {
    /* GET_WALL: open both, then a couple of cm slowly forward, then close both */
    uint8_t done = GetWall();
    char expected[128];
    snprintf(expected, sizeof(expected), "servo1 %d;servo2 %d;drive;servo1 %d;servo2 %d;",
             WALL_SERVO_1_OPEN_ANGLE, WALL_SERVO_2_OPEN_ANGLE, WALL_SERVO_1_CLOSED_ANGLE, WALL_SERVO_2_CLOSED_ANGLE);
    assert(done == 1 && strcmp(log_text, expected) == 0);
    assert(enabled == 3 && servo_wait >= WALL_SERVO_MOVE_MS);      /* the servos had the time to open */
    assert(drive_distance > 0.005f && drive_distance < 0.05f && drive_speed > 0);   /* forward, centimetres */
    assert(WALL_SERVO_1_OPEN_ANGLE != WALL_SERVO_1_CLOSED_ANGLE && WALL_SERVO_2_OPEN_ANGLE != WALL_SERVO_2_CLOSED_ANGLE);

    /* The base did not get there: the servos stay open, the answer is 0 */
    log_text[0] = 0; drive_ok = 0;
    assert(GetWall() == 0);
    assert(angle_of[0] == WALL_SERVO_1_OPEN_ANGLE && angle_of[1] == WALL_SERVO_2_OPEN_ANGLE);
    assert(strstr(log_text, "drive;") && !strstr(strstr(log_text, "drive;"), "servo"));

    /* PUT_WALL is not described yet: nothing moves */
    log_text[0] = 0;
    assert(PutWall() == 0 && log_text[0] == 0);

    puts("PASS: wall GET_WALL open PWM1/PWM2, 2 cm forward, close; stops if the base fails; PUT_WALL empty");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-wall-gripper-') as tmp:
    folder = Path(tmp)
    for name in ('os_tasks.h', 'rc_servo.h'):
        (folder / name).write_text('')
    source = (ROOT / 'Core/OS_Tasks/wall_gripper_task.c').read_text()
    (folder / 'test.c').write_text(stubs + source + harness)
    binary = folder / 'test'
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function',
                    '-I', str(folder), str(folder / 'test.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
